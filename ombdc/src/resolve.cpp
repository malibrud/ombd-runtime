// resolve.cpp -- loading: merging texts and resolving names (Specification.md §3.1–§3.3).
//
// Five passes over the parsed units, each stopping at the first error:
//
//   1. tryMerge     unite namespaces, take `gravity` and `simulation`, find the root
//   2. tryDeclare   walk the systems: flatten sections, enter every name in its scope
//   3. tryClassify  with every name known, say what each `=` and `:` statement is
//   4. tryResolve   look up every remaining name in the space its position selects,
//                   then check every `use` (D202)
//   5. tryRequire   check that every element sets its required properties (§4),
//                   and that the model states `gravity` (D184)
//
// Declarations are order-independent (§0), which is why declaring comes first.
//
// A component's `case:` block becomes a body of its own (D61), named by its
// path, as `engine.case`. No user name holds a dot, so it can't collide.
//
// Not implemented yet, each with its own error: comprehensions, open signals
// with a unit basis and other unit bases, and
// the later segments of a path. Only a path's first name is resolved, except
// in an assembly line, where a path goes into nested systems (D181, D182).

#include "resolve.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Lookup spaces (§3.2, D144) are sets of symbol kinds.
#define SYM_BIT( kind ) ( 1u << (kind) )

static const uint32_t SPACE_USER = SYM_BIT( SYM_VALUE ) | SYM_BIT( SYM_DEFINITION ) | SYM_BIT( SYM_INSTANCE )
                                 | SYM_BIT( SYM_BODY ) | SYM_BIT( SYM_SYSTEM ) | SYM_BIT( SYM_OPEN );

// A system is included only so that reading one can be reported (D2).
static const uint32_t SPACE_EXPRESSION = SPACE_USER | SYM_BIT( SYM_BUILTIN_VALUE );

static const uint32_t SPACE_HEAD     = SYM_BIT( SYM_BUILTIN_TYPE ) | SYM_BIT( SYM_DEFINITION );
static const uint32_t SPACE_FUNCTION = SYM_BIT( SYM_BUILTIN_FUNCTION );

// How far a `name = …;` statement has got in pass 3. A refinement classifies
// its base first (D200), so the order of the text doesn't matter.
enum ClassifyState
{
    CLASSIFY_PENDING,
    CLASSIFY_RUNNING,
    CLASSIFY_DONE,
};

// The loader's state. It lives on tryLoadModel's stack.
struct Loader
{
    Model     *model;
    LoadError *error;
    uint8_t   *classifyState;    // parallel to model->symbols during pass 3: a ClassifyState
};

// What a bare block means depends on where it stands (§2.3, §3.2).
enum BlockContext
{
    CONTEXT_SYSTEM,              // directly in a system: a section
    CONTEXT_SECTION,             // in a section: no bare blocks
    CONTEXT_BODIES,              // in `bodies`: a body
    CONTEXT_BODY,                // directly in a body: `points` or `frames`
    CONTEXT_SIMULATION,          // directly in `simulation`: one of its sections (D36)
    CONTEXT_OUTPUTS,             // in its `outputs`: `update:` and the paths to record (D82)
};

// How strictly an element's properties are checked (D152).
enum BindMode
{
    BIND_ANY,                    // an instance of a built-in type, or a scope's own properties
    BIND_DEFINITION,             // a shared definition: law only
    BIND_OF_DEFINITION,          // an instance of a definition: placement only
};

// Which of an element's properties have been set: the setting node of each.
struct SeenProperties
{
    uint32_t node[ CATALOG_MAX_PROPERTIES ];
};

//////////////////////////////////////////////////////////////////////////////
// Errors
//////////////////////////////////////////////////////////////////////////////

// Record an error at a token and return false, for `return Loader_failAt(...)`.
static bool Loader_failAt( Loader *l, uint32_t unit, uint32_t token, const char *format, ... )
{
    const Token *t = &l->model->units[ unit ].tokens.data[ token ];
    LoadError   *e = l->error;
    e->unit = unit;
    e->line = t->line;
    e->col  = t->col;

    va_list args;
    va_start( args, format );
    vsnprintf( e->message, sizeof( e->message ), format, args );
    va_end( args );
    return false;
}

//////////////////////////////////////////////////////////////////////////////
// Tree access
//////////////////////////////////////////////////////////////////////////////

static const Node *Loader_node( const Loader *l, uint32_t unit, uint32_t node )
{
    return &l->model->units[ unit ].ast.nodes[ node ];
}

static NodeKind Loader_kind( const Loader *l, uint32_t unit, uint32_t node )
{
    return Loader_node( l, unit, node )->kind;
}

static uint32_t Loader_child( const Loader *l, uint32_t unit, uint32_t node )
{
    return Loader_node( l, unit, node )->child;
}

static uint32_t Loader_next( const Loader *l, uint32_t unit, uint32_t node )
{
    return Loader_node( l, unit, node )->next;
}

// The node's first token, where an error about it is reported.
static uint32_t Loader_at( const Loader *l, uint32_t unit, uint32_t node )
{
    return Loader_node( l, unit, node )->firstToken;
}

static NodeInfo *Loader_info( Loader *l, uint32_t unit, uint32_t node )
{
    return &l->model->units[ unit ].info[ node ];
}

// A token's text, as a view of the source.
static const char *Loader_text( const Loader *l, uint32_t unit, uint32_t token, uint32_t *length )
{
    const Unit  *u = &l->model->units[ unit ];
    const Token *t = &u->tokens.data[ token ];
    *length = t->len;
    return u->source.text + t->offset;
}

// Is the token's text exactly `word`?
static bool Loader_tokenIs( const Loader *l, uint32_t unit, uint32_t token, const char *word )
{
    uint32_t    length;
    const char *text = Loader_text( l, unit, token, &length );
    return length == strlen( word ) && memcmp( text, word, length ) == 0;
}

// The last child of `node`, or 0.
static uint32_t Loader_lastChild( const Loader *l, uint32_t unit, uint32_t node )
{
    uint32_t last = 0;
    for ( uint32_t c = Loader_child( l, unit, node ) ; c != 0 ; c = Loader_next( l, unit, c ) ) last = c;
    return last;
}

//////////////////////////////////////////////////////////////////////////////
// Scopes and symbols
//////////////////////////////////////////////////////////////////////////////

static uint32_t Model_addScope( Model *m, ScopeKind kind, uint32_t parent, uint32_t owner, const ElementInfo *element )
{
    if ( m->scopeCount == m->scopeCapacity )
    {
        uint32_t capacity = m->scopeCapacity * 2;
        Scope   *scopes   = (Scope *)realloc( m->scopes, sizeof( Scope ) * capacity );
        if ( scopes == NULL )
        {
            fprintf( stderr, "ombdc: out of memory\n" );
            exit( 1 );
        }
        m->scopes        = scopes;
        m->scopeCapacity = capacity;
    }

    uint32_t index = m->scopeCount++;
    Scope   *s     = &m->scopes[ index ];
    s->kind        = kind;
    s->parent      = parent;
    s->firstSymbol = 0;
    s->lastSymbol  = 0;
    s->owner       = owner;
    s->element     = element;
    return index;
}

// Add a symbol at the end of its scope and return its index. Indices stay
// valid as the array grows; pointers into it do not.
static uint32_t Model_addSymbol( Model *m, SymbolKind kind, const char *name, uint32_t length,
                                 uint32_t unit, uint32_t token, uint32_t node, uint32_t scope )
{
    if ( m->symbolCount == m->symbolCapacity )
    {
        uint32_t capacity = m->symbolCapacity * 2;
        Symbol  *symbols  = (Symbol *)realloc( m->symbols, sizeof( Symbol ) * capacity );
        if ( symbols == NULL )
        {
            fprintf( stderr, "ombdc: out of memory\n" );
            exit( 1 );
        }
        m->symbols        = symbols;
        m->symbolCapacity = capacity;
    }

    uint32_t index = m->symbolCount++;
    Symbol  *s     = &m->symbols[ index ];
    s->kind     = kind;
    s->name     = name;
    s->length   = length;
    s->unit     = unit;
    s->token    = token;
    s->node     = node;
    s->scope    = scope;
    s->next     = 0;
    s->ownScope = 0;
    s->type     = NULL;
    s->base     = 0;
    s->provided = false;
    s->caseBody = 0;

    Scope *owner = &m->scopes[ scope ];
    if ( owner->lastSymbol == 0 ) owner->firstSymbol = index;
    else                          m->symbols[ owner->lastSymbol ].next = index;
    owner->lastSymbol = index;
    return index;
}

static bool Symbol_isNamed( const Symbol *s, const char *name, uint32_t length )
{
    return s->length == length && memcmp( s->name, name, length ) == 0;
}

// The symbol with this name and one of the kinds in `space`, in this one scope.
static uint32_t Model_findInScope( const Model *m, uint32_t scope, const char *name, uint32_t length, uint32_t space )
{
    for ( uint32_t s = m->scopes[ scope ].firstSymbol ; s != 0 ; s = m->symbols[ s ].next )
    {
        const Symbol *symbol = &m->symbols[ s ];
        if ( ( SYM_BIT( symbol->kind ) & space ) != 0 && Symbol_isNamed( symbol, name, length ) ) return s;
    }
    return 0;
}

// Look a name up from `scope` outward. A system is self-contained, so the
// search goes from a system straight to the built-ins (D169). `simulation`'s
// parent is the root system, so its search ends the same way (D176).
static uint32_t Model_lookup( const Model *m, uint32_t scope, const char *name, uint32_t length, uint32_t space )
{
    while ( scope != 0 )
    {
        uint32_t found = Model_findInScope( m, scope, name, length, space );
        if ( found != 0 ) return found;

        const Scope *s = &m->scopes[ scope ];
        scope = s->kind == SCOPE_SYSTEM ? (uint32_t)SCOPE_INDEX_BUILTIN : s->parent;
    }
    return 0;
}

// Enter a user name in `scope`: it must not reuse a built-in value or
// function (D141, D144), and it must be new in that scope.
static bool tryDeclareName( Loader *l, uint32_t unit, uint32_t token, uint32_t node, SymbolKind kind, uint32_t scope, uint32_t *symbol )
{
    Model      *m = l->model;
    uint32_t    length;
    const char *name = Loader_text( l, unit, token, &length );

    uint32_t builtin = Model_findInScope( m, SCOPE_INDEX_BUILTIN, name, length,
                                          SYM_BIT( SYM_BUILTIN_VALUE ) | SYM_BIT( SYM_BUILTIN_FUNCTION ) );
    if ( builtin != 0 )
    {
        return Loader_failAt( l, unit, token, "'%.*s' is a built-in %s; a user name may not reuse it (D141, D144)",
                              (int)length, name,
                              m->symbols[ builtin ].kind == SYM_BUILTIN_VALUE ? "value" : "function" );
    }

    uint32_t earlier = Model_findInScope( m, scope, name, length, SPACE_USER | SYM_BIT( SYM_NAMESPACE ) );
    if ( earlier != 0 )
    {
        const Symbol *e     = &m->symbols[ earlier ];
        const Token  *first = &m->units[ e->unit ].tokens.data[ e->token ];
        if ( e->unit == unit )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is already declared in this scope, at %u:%u (§3.2)",
                                  (int)length, name, first->line, first->col );
        }
        return Loader_failAt( l, unit, token, "'%.*s' is already declared in this scope, at %s:%u:%u (§3.2)",
                              (int)length, name, m->units[ e->unit ].source.path, first->line, first->col );
    }

    // `simulation` may not reuse a name of the root system's scope (D176).
    if ( m->scopes[ scope ].kind == SCOPE_SIMULATION )
    {
        uint32_t root = Model_findInScope( m, m->scopes[ scope ].parent, name, length, SPACE_USER );
        if ( root != 0 )
        {
            const Symbol *r     = &m->symbols[ root ];
            const Symbol *owner = &m->symbols[ m->rootSystem ];
            const Token  *first = &m->units[ r->unit ].tokens.data[ r->token ];
            return Loader_failAt( l, unit, token, "'%.*s' is already declared in the root system '%.*s', at %s:%u:%u; "
                                                  "'simulation' may not reuse its names (D176)",
                                  (int)length, name, (int)owner->length, owner->name,
                                  m->units[ r->unit ].source.path, first->line, first->col );
        }
    }

    *symbol = Model_addSymbol( m, kind, name, length, unit, token, node, scope );
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Properties
//////////////////////////////////////////////////////////////////////////////

// `item` sets the property named by `keyToken` on `element`: check that it
// exists, that the mode allows it and that it is set only once (§3.3).
static bool tryBindProperty( Loader *l, uint32_t unit, uint32_t item, uint32_t keyToken, const ElementInfo *element,
                             BindMode mode, SeenProperties *seen, uint32_t *lawCount )
{
    uint32_t    length;
    const char *key      = Loader_text( l, unit, keyToken, &length );
    const PropertyInfo *property = ElementInfo_findProperty( element, key, length );
    if ( property == NULL && length == 5 && memcmp( key, "units", 5 ) == 0 )
    {
        return Loader_failAt( l, unit, keyToken, "'units:' is stated only in a system or in 'simulation'; "
                                                 "a %s uses its system's units (D203)", element->name );
    }
    if ( property == NULL && length == 4 && memcmp( key, "axes", 4 ) == 0 )
    {
        return Loader_failAt( l, unit, keyToken, "'axes:' is stated only directly in a system; "
                                                 "a %s uses its system's axes (D219)", element->name );
    }
    if ( property == NULL && element == &Catalog_surface && length == 4 && memcmp( key, "soil", 4 ) == 0 )
    {
        return Loader_failAt( l, unit, keyToken, "not implemented yet: soil; a surface is rigid, with 'z:' and 'mu:' (§4.10)" );
    }
    if ( property == NULL && element == &Catalog_tread && length == 2 && memcmp( key, "mu", 2 ) == 0 )
    {
        return Loader_failAt( l, unit, keyToken, "'mu' belongs to the ground, in its body's 'surface:'; a tread that grips more or less "
                                                 "than usual on pavement says how many times as much, with 'mu_scale:' (§4.9, D239)" );
    }
    if ( property == NULL && element == &Catalog_tire && length == 2 && memcmp( key, "mu", 2 ) == 0 )
    {
        return Loader_failAt( l, unit, keyToken, "'mu' belongs to the ground, in its body's 'surface:'; a tire whose numbers were measured "
                                                 "on a road with another says so with 'test_mu:' (§4.9, D239, D257)" );
    }
    if ( property == NULL && element == &Catalog_tire && ElementInfo_findProperty( &Catalog_tireOmbd, key, length ) != NULL )
    {
        return Loader_failAt( l, unit, keyToken, "'%.*s' is a property of 'tire_ombd', OMBD's detailed tire, and 'tire' is the basic one; "
                                                 "for the detailed one, write 'tire_ombd' (§4.9, D251)", (int)length, key );
    }
    if ( property == NULL && element == &Catalog_tireOmbd && ElementInfo_findProperty( &Catalog_tire, key, length ) != NULL )
    {
        return Loader_failAt( l, unit, keyToken, "'%.*s' is a property of 'tire', the basic tire, and 'tire_ombd' is OMBD's detailed one "
                                                 "(§4.9, D251)", (int)length, key );
    }
    if ( property == NULL )
    {
        return Loader_failAt( l, unit, keyToken, "'%.*s' is not a property of %s (§4)", (int)length, key, element->name );
    }
    if ( mode == BIND_DEFINITION && !property->law )
    {
        return Loader_failAt( l, unit, keyToken, "'%.*s' is placement; a definition holds law properties only (D152)",
                              (int)length, key );
    }
    if ( mode == BIND_OF_DEFINITION && property->law )
    {
        return Loader_failAt( l, unit, keyToken, "'%.*s' belongs to the definition's law; "
                                                 "an instance of a definition must not restate it (D152)",
                              (int)length, key );
    }

    uint32_t index = (uint32_t)( property - element->properties );
    if ( seen->node[ index ] != 0 )
    {
        const Token *first = &l->model->units[ unit ].tokens.data[ Loader_at( l, unit, seen->node[ index ] ) ];
        return Loader_failAt( l, unit, keyToken, "property '%.*s' is set twice; it was first set at %u:%u (§3.3)",
                              (int)length, key, first->line, first->col );
    }
    seen->node[ index ] = item;

    NodeInfo *info = Loader_info( l, unit, item );
    info->role     = ROLE_PROPERTY;
    info->property = property;

    if ( property->law && lawCount != NULL ) ( *lawCount )++;
    return true;
}

// A property statement `key: value;` has a value list, no `for`, and, unless
// its value is a list of units, exactly one plain value.
static bool tryCheckPropertyShape( Loader *l, uint32_t unit, uint32_t statement, const PropertyInfo *property )
{
    uint32_t key   = Loader_child( l, unit, statement );
    uint32_t value = Loader_next( l, unit, key );

    const BlockInfo *own = PropertyInfo_block( property );
    if ( own != NULL )
    {
        if ( Loader_kind( l, unit, value ) == NODE_BLOCK ) return true;
        return Loader_failAt( l, unit, Loader_at( l, unit, value ), "'%s' takes a block, as in '%s: %s' (%s)", property->name, property->name,
                              own->example, own->section );
    }
    if ( property->space == VALUE_BODY || property->space == VALUE_RATIOS )
    {
        if ( Loader_kind( l, unit, value ) == NODE_BLOCK ) return true;
        return Loader_failAt( l, unit, Loader_at( l, unit, value ), property->space == VALUE_BODY
                              ? "'%s' takes a block, as in '%s: { mass: 50 kg; cg: p; inertia: diag(2, 2, 2) kg-m2; }' (§4.5, D61)"
                              : "'%s' takes a block, as in '%s: { 1: 3.5; 2: 2.1; R: -3.3; }' (§4.5, D59)", property->name, property->name );
    }
    if ( property->type == TYPE_MAP && Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, value ), "not implemented yet: a map written inline; name it with '=' and give its name" );
    }
    if ( Loader_kind( l, unit, value ) != NODE_ITEMS )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, value ), "property '%s' takes a value, not a block", property->name );
    }
    if ( Loader_next( l, unit, value ) != 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "not implemented yet: a comprehension ('for')" );
    }
    if ( property->space != VALUE_UNIT )
    {
        uint32_t first = Loader_child( l, unit, value );
        if ( Loader_next( l, unit, first ) != 0 || Loader_kind( l, unit, first ) == NODE_PROPERTY )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, value ), "property '%s' takes one value", property->name );
        }
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Pass 1: merge (§3.1)
//////////////////////////////////////////////////////////////////////////////

static bool tryDeclareSystemSymbol( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope )
{
    uint32_t nameNode = Loader_child( l, unit, statement );
    uint32_t symbol   = 0;
    if ( !tryDeclareName( l, unit, Loader_node( l, unit, nameNode )->token, statement, SYM_SYSTEM, scope, &symbol ) ) return false;

    uint32_t own = Model_addScope( l->model, SCOPE_SYSTEM, scope, symbol, &Catalog_system );
    l->model->symbols[ symbol ].ownScope = own;

    NodeInfo *info = Loader_info( l, unit, statement );
    info->role   = ROLE_SYSTEM;
    info->symbol = symbol;
    return true;
}

// Find or open the namespace named by the NAME at `token` inside `parent`.
static bool tryEnterNamespaceName( Loader *l, uint32_t unit, uint32_t token, uint32_t statement, uint32_t parent, uint32_t *scope )
{
    Model      *m = l->model;
    uint32_t    length;
    const char *name = Loader_text( l, unit, token, &length );

    uint32_t symbol = Model_findInScope( m, parent, name, length, SYM_BIT( SYM_NAMESPACE ) );
    if ( symbol == 0 )
    {
        if ( !tryDeclareName( l, unit, token, statement, SYM_NAMESPACE, parent, &symbol ) ) return false;
        uint32_t own = Model_addScope( m, SCOPE_NAMESPACE, parent, symbol, NULL );
        m->symbols[ symbol ].ownScope = own;
    }
    *scope = m->symbols[ symbol ].ownScope;
    return true;
}

// Walk a namespace's dotted name, opening each segment (D11).
static bool tryEnterNamespacePath( Loader *l, uint32_t unit, uint32_t path, uint32_t statement, uint32_t parent, uint32_t *scope )
{
    if ( Loader_kind( l, unit, path ) == NODE_ACCESS )
    {
        uint32_t base = Loader_child( l, unit, path );
        uint32_t name = Loader_next( l, unit, base );
        uint32_t outer = 0;
        if ( !tryEnterNamespacePath( l, unit, base, statement, parent, &outer ) ) return false;
        return tryEnterNamespaceName( l, unit, Loader_node( l, unit, name )->token, statement, outer, scope );
    }
    return tryEnterNamespaceName( l, unit, Loader_node( l, unit, path )->token, statement, parent, scope );
}

static bool tryMergeGravity( Loader *l, uint32_t unit, uint32_t statement )
{
    uint32_t key   = Loader_child( l, unit, statement );
    uint32_t token = Loader_node( l, unit, key )->token;
    if ( l->model->gravityNode != 0 )
    {
        return Loader_failAt( l, unit, token, "gravity is set more than once (§4.11)" );
    }
    l->model->gravityNode = statement;

    SeenProperties seen = {};
    if ( !tryBindProperty( l, unit, statement, token, &Catalog_topLevel, BIND_ANY, &seen, NULL ) ) return false;
    return tryCheckPropertyShape( l, unit, statement, Loader_info( l, unit, statement )->property );
}

static bool tryMergeStatement( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope )
{
    switch ( Loader_kind( l, unit, statement ) )
    {
    case NODE_DECLARATION:
        return tryMergeGravity( l, unit, statement );            // the parser allows no other here

    case NODE_SYSTEM:
        return tryDeclareSystemSymbol( l, unit, statement, scope );

    case NODE_SIMULATION:
        if ( l->model->simulationNode != 0 )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "more than one 'simulation' block (D139)" );
        }
        l->model->simulationUnit = unit;
        l->model->simulationNode = statement;
        return true;

    case NODE_NAMESPACE:
    {
        uint32_t first = Loader_child( l, unit, statement );
        uint32_t block = first;
        uint32_t inner = scope;
        if ( Loader_kind( l, unit, first ) != NODE_BLOCK )       // a named namespace
        {
            if ( !tryEnterNamespacePath( l, unit, first, statement, scope, &inner ) ) return false;
            block = Loader_next( l, unit, first );

            NodeInfo *info = Loader_info( l, unit, statement );
            info->role   = ROLE_NAMESPACE;
            info->symbol = l->model->scopes[ inner ].owner;
        }
        for ( uint32_t s = Loader_child( l, unit, block ) ; s != 0 ; s = Loader_next( l, unit, s ) )
        {
            if ( !tryMergeStatement( l, unit, s, inner ) ) return false;
        }
        return true;
    }

    default:
        return true;                                             // `use` and `provides` wait for pass 4
    }
}

// After merging, the top level holds exactly one system (D139).
static bool tryFindRoot( Loader *l )
{
    Model   *m      = l->model;
    uint32_t count  = 0;
    uint32_t first  = 0;
    uint32_t second = 0;
    for ( uint32_t s = m->scopes[ SCOPE_INDEX_TOP ].firstSymbol ; s != 0 ; s = m->symbols[ s ].next )
    {
        if ( m->symbols[ s ].kind != SYM_SYSTEM ) continue;
        count++;
        if ( first == 0 )       first  = s;
        else if ( second == 0 ) second = s;
    }

    if ( count >= 2 )
    {
        const Symbol *a = &m->symbols[ first ];
        const Symbol *b = &m->symbols[ second ];
        return Loader_failAt( l, b->unit, b->token, "the top level holds %u systems, including '%.*s' and '%.*s'; "
                                                    "it must hold exactly one (D139)",
                              count, (int)a->length, a->name, (int)b->length, b->name );
    }
    m->rootSystem = first;
    return true;
}

static bool tryMerge( Loader *l )
{
    Model *m = l->model;
    for ( uint32_t unit = 0 ; unit < m->unitCount ; unit++ )
    {
        for ( uint32_t s = Loader_child( l, unit, 0 ) ; s != 0 ; s = Loader_next( l, unit, s ) )
        {
            if ( !tryMergeStatement( l, unit, s, SCOPE_INDEX_TOP ) ) return false;
        }
    }
    return tryFindRoot( l );
}

//////////////////////////////////////////////////////////////////////////////
// Pass 2: declare (§3.2)
//////////////////////////////////////////////////////////////////////////////

static bool tryDeclareBlock( Loader *l, uint32_t unit, uint32_t block, uint32_t scope, BlockContext context, SeenProperties *seen );
static bool tryBindOwnBlock( Loader *l, uint32_t unit, uint32_t statement );

static bool tryDeclareBareBlock( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope, BlockContext context, SeenProperties *seen )
{
    uint32_t    nameNode = Loader_child( l, unit, statement );
    uint32_t    block    = Loader_next( l, unit, nameNode );
    uint32_t    token    = Loader_node( l, unit, nameNode )->token;
    uint32_t    length;
    const char *name     = Loader_text( l, unit, token, &length );
    NodeInfo   *info     = Loader_info( l, unit, statement );

    switch ( context )
    {
    case CONTEXT_BODIES:
    {
        uint32_t symbol = 0;
        if ( !tryDeclareName( l, unit, token, statement, SYM_BODY, scope, &symbol ) ) return false;
        uint32_t own = Model_addScope( l->model, SCOPE_BODY, scope, symbol, &Catalog_body );
        l->model->symbols[ symbol ].ownScope = own;

        info = Loader_info( l, unit, statement );
        info->role   = ROLE_BODY;
        info->symbol = symbol;

        SeenProperties bodySeen = {};
        return tryDeclareBlock( l, unit, block, own, CONTEXT_BODY, &bodySeen );
    }

    case CONTEXT_SYSTEM:
    {
        if ( !Catalog_isSystemSection( name, length ) )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is not a section of a system (§3.2)", (int)length, name );
        }
        info->role = ROLE_SECTION;
        bool isBodies = length == 6 && memcmp( name, "bodies", 6 ) == 0;
        return tryDeclareBlock( l, unit, block, scope, isBodies ? CONTEXT_BODIES : CONTEXT_SECTION, seen );
    }

    case CONTEXT_BODY:
        if ( !Catalog_isBodySection( name, length ) )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is not a section of a body; "
                                                  "a body may hold 'points' and 'frames' (§3.2)", (int)length, name );
        }
        info->role = ROLE_SECTION;
        return tryDeclareBlock( l, unit, block, scope, CONTEXT_SECTION, seen );

    case CONTEXT_SIMULATION:
    {
        if ( !Catalog_isSimulationSection( name, length ) )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is not a section of 'simulation'; it may hold 'controls', 'signals', "
                                                  "'drivers' and 'outputs' (§3.2, D36)", (int)length, name );
        }
        info->role = ROLE_SECTION;
        bool isOutputs = length == 7 && memcmp( name, "outputs", 7 ) == 0;
        if ( !isOutputs ) return tryDeclareBlock( l, unit, block, scope, CONTEXT_SECTION, seen );

        SeenProperties outputsSeen = {};
        return tryDeclareBlock( l, unit, block, scope, CONTEXT_OUTPUTS, &outputsSeen );
    }

    case CONTEXT_SECTION:
    case CONTEXT_OUTPUTS:
        break;
    }
    return Loader_failAt( l, unit, token, "a bare block '%.*s' is misplaced inside a section (§3.2, D138)", (int)length, name );
}

// `name = …;`. The statement is a value until pass 3 finds a type at its head.
static bool tryDeclareDefinition( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope )
{
    uint32_t key = Loader_child( l, unit, statement );
    if ( Loader_kind( l, unit, key ) != NODE_NAME || Loader_kind( l, unit, Loader_lastChild( l, unit, statement ) ) == NODE_FOR )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "not implemented yet: a comprehension ('for')" );
    }

    uint32_t symbol = 0;
    if ( !tryDeclareName( l, unit, Loader_node( l, unit, key )->token, statement, SYM_VALUE, scope, &symbol ) ) return false;
    Loader_info( l, unit, statement )->symbol = symbol;
    return true;
}

// `key: …;`. A key that is a property of the enclosing element sets it (§3.3).
// Any other declares a name, and pass 3 looks at its head.
static bool tryDeclareDeclaration( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope, SeenProperties *seen )
{
    uint32_t key = Loader_child( l, unit, statement );
    if ( Loader_kind( l, unit, key ) != NODE_NAME )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "not implemented yet: an indexed or numbered key" );
    }

    uint32_t           token   = Loader_node( l, unit, key )->token;
    const ElementInfo *element = l->model->scopes[ scope ].element;
    uint32_t           length;
    const char        *name    = Loader_text( l, unit, token, &length );

    const PropertyInfo *property = ElementInfo_findProperty( element, name, length );
    if ( property != NULL )
    {
        if ( !tryBindProperty( l, unit, statement, token, element, BIND_ANY, seen, NULL ) ) return false;
        if ( !tryCheckPropertyShape( l, unit, statement, property ) ) return false;
        return property->space != VALUE_BLOCK || tryBindOwnBlock( l, unit, statement );
    }

    if ( length == 7 && memcmp( name, "gravity", 7 ) == 0 )
    {
        return Loader_failAt( l, unit, token, "gravity is set only at the top level (D31)" );
    }
    if ( length == 5 && memcmp( name, "units", 5 ) == 0 )
    {
        return Loader_failAt( l, unit, token, "'units:' is stated only in a system or in 'simulation'; "
                                              "%s uses its system's units (D203)", element->name );
    }
    if ( length == 4 && memcmp( name, "axes", 4 ) == 0 )
    {
        return Loader_failAt( l, unit, token, "'axes:' is stated only directly in a system; "
                                              "%s uses its system's axes (D219)", element->name );
    }
    if ( Loader_kind( l, unit, Loader_lastChild( l, unit, statement ) ) == NODE_FOR )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "not implemented yet: a comprehension ('for')" );
    }

    uint32_t symbol = 0;
    if ( !tryDeclareName( l, unit, token, statement, SYM_INSTANCE, scope, &symbol ) ) return false;
    Loader_info( l, unit, statement )->symbol = symbol;
    return true;
}

// `simulation`'s `outputs { update: 10 ms; path; … }` declares nothing: it sets
// its own `update:` and lists the paths to record (§4.11, D82).
static bool tryDeclareOutputsStatement( Loader *l, uint32_t unit, uint32_t statement, SeenProperties *seen )
{
    NodeKind kind = Loader_kind( l, unit, statement );
    if ( kind == NODE_REFERENCE ) return true;

    uint32_t key = Loader_child( l, unit, statement );
    if ( kind == NODE_DECLARATION && Loader_kind( l, unit, key ) == NODE_NAME )
    {
        uint32_t    token = Loader_node( l, unit, key )->token;
        uint32_t    length;
        const char *name  = Loader_text( l, unit, token, &length );
        if ( ElementInfo_findProperty( &Catalog_outputs, name, length ) != NULL )
        {
            if ( !tryBindProperty( l, unit, statement, token, &Catalog_outputs, BIND_ANY, seen, NULL ) ) return false;
            return tryCheckPropertyShape( l, unit, statement, Loader_info( l, unit, statement )->property );
        }
    }
    return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "an 'outputs' block holds 'update:' and the paths to record, "
                                                                    "as in 'outputs { update: 10 ms; x; }' (§4.11)" );
}

// Enter the names of a block in `scope`. Sections are not scopes (D22), so
// their contents land in the same scope, and `seen` runs across them.
static bool tryDeclareBlock( Loader *l, uint32_t unit, uint32_t block, uint32_t scope, BlockContext context, SeenProperties *seen )
{
    for ( uint32_t s = Loader_child( l, unit, block ) ; s != 0 ; s = Loader_next( l, unit, s ) )
    {
        if ( context == CONTEXT_OUTPUTS )
        {
            if ( !tryDeclareOutputsStatement( l, unit, s, seen ) ) return false;
            continue;
        }

        bool declared = true;
        switch ( Loader_kind( l, unit, s ) )
        {
        case NODE_SYSTEM:
            if ( context == CONTEXT_BODY )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, s ), "a system may not be declared inside a body (D138)" );
            }
            if ( l->model->scopes[ scope ].kind == SCOPE_SIMULATION )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, s ), "a system may not be declared inside 'simulation' (§2.1, D138)" );
            }
            declared = tryDeclareSystemSymbol( l, unit, s, scope );
            break;

        case NODE_SCOPE:
            declared = tryDeclareBareBlock( l, unit, s, scope, context, seen );
            break;

        case NODE_DEFINITION:
            declared = tryDeclareDefinition( l, unit, s, scope );
            break;

        case NODE_DECLARATION:
            declared = tryDeclareDeclaration( l, unit, s, scope, seen );
            break;

        default:
            break;                                               // drives, references and chains declare nothing
        }
        if ( !declared ) return false;
    }
    return true;
}

// `simulation { }` is a scope whose parent is the root system, wherever it is
// written (D176). It is declared after every system, so that the root's names
// are known when its own are checked against them.
static bool tryDeclareSimulation( Loader *l )
{
    Model   *m     = l->model;
    uint32_t unit  = m->simulationUnit;
    uint32_t block = Loader_child( l, unit, m->simulationNode );
    if ( m->rootSystem == 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, m->simulationNode ),
                              "a 'simulation' block needs a model, and the top level holds no system (D139, D176)" );
    }

    uint32_t rootScope = m->symbols[ m->rootSystem ].ownScope;
    m->simulationScope = Model_addScope( m, SCOPE_SIMULATION, rootScope, 0, &Catalog_simulation );

    SeenProperties seen = {};
    return tryDeclareBlock( l, unit, block, m->simulationScope, CONTEXT_SIMULATION, &seen );
}

static bool tryDeclare( Loader *l )
{
    Model *m = l->model;

    // Declaring a system can add nested systems, which this loop then reaches.
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        if ( m->symbols[ s ].kind != SYM_SYSTEM ) continue;

        uint32_t unit  = m->symbols[ s ].unit;
        uint32_t scope = m->symbols[ s ].ownScope;
        uint32_t name  = Loader_child( l, unit, m->symbols[ s ].node );
        uint32_t block = Loader_next( l, unit, name );

        SeenProperties seen = {};
        if ( !tryDeclareBlock( l, unit, block, scope, CONTEXT_SYSTEM, &seen ) ) return false;
    }

    if ( m->simulationNode != 0 ) return tryDeclareSimulation( l );
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Pass 3: classify (§3.3)
//////////////////////////////////////////////////////////////////////////////

static bool Loader_sameText( const Loader *l, uint32_t unit, uint32_t a, uint32_t b )
{
    uint32_t    lengthA;
    uint32_t    lengthB;
    const char *textA = Loader_text( l, unit, a, &lengthA );
    const char *textB = Loader_text( l, unit, b, &lengthB );
    return lengthA == lengthB && memcmp( textA, textB, lengthA ) == 0;
}

// An axis line of a map, `in name: grid [, edges: e];` or `out name: grid;`
// (§4.6). Axis and output names are the map's own space (§3.2), so a name
// may appear once among them. The value grid is checked by type.
static bool tryBindAxis( Loader *l, uint32_t unit, uint32_t block, uint32_t statement )
{
    uint32_t name  = Loader_child( l, unit, statement );
    uint32_t items = Loader_next( l, unit, name );
    uint32_t token = Loader_node( l, unit, name )->token;
    bool     isIn  = Loader_tokenIs( l, unit, Loader_node( l, unit, statement )->token, "in" );

    for ( uint32_t s = Loader_child( l, unit, block ) ; s != statement ; s = Loader_next( l, unit, s ) )
    {
        if ( Loader_kind( l, unit, s ) != NODE_AXIS ) continue;
        uint32_t earlier = Loader_node( l, unit, Loader_child( l, unit, s ) )->token;
        if ( Loader_sameText( l, unit, earlier, token ) )
        {
            const Token *first = &l->model->units[ unit ].tokens.data[ earlier ];
            uint32_t     length;
            const char  *text  = Loader_text( l, unit, token, &length );
            return Loader_failAt( l, unit, token, "this map already has an axis or output named '%.*s', at %u:%u (§3.2, §4.6)",
                                  (int)length, text, first->line, first->col );
        }
        if ( !isIn && !Loader_tokenIs( l, unit, Loader_node( l, unit, s )->token, "in" ) )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, statement ), "a map has exactly one 'out' line (§4.6)" );
        }
    }

    uint32_t first = Loader_child( l, unit, items );
    if ( Loader_kind( l, unit, first ) == NODE_PROPERTY )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, first ), "an axis line's first item is its grid, not a property (§4.6)" );
    }
    const PropertyInfo *edges = ElementInfo_findProperty( &Catalog_map, "edges", 5 );
    for ( uint32_t item = Loader_next( l, unit, first ) ; item != 0 ; item = Loader_next( l, unit, item ) )
    {
        uint32_t key = Loader_kind( l, unit, item ) == NODE_PROPERTY ? Loader_child( l, unit, item ) : 0;
        if ( !isIn || key == 0 || !Loader_tokenIs( l, unit, Loader_node( l, unit, key )->token, "edges" ) )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, item ), isIn ? "an 'in' line takes its grid, then optionally 'edges:' (§4.6)"
                                                                             : "an 'out' line takes only its grid (§4.6)" );
        }
        if ( item != Loader_next( l, unit, first ) )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, item ), "an 'in' line sets 'edges:' once (§4.6)" );
        }
        NodeInfo *info = Loader_info( l, unit, item );
        info->role     = ROLE_PROPERTY;
        info->property = edges;
    }
    return true;
}

// The axis lines of a map (§4.6): one or more `in`, and exactly one `out`.
// Only a block headed `map` holds axis lines (§2.4), so a refinement of a
// map (D200) keeps its base's and sets only labels.
static bool tryCheckMapAxes( Loader *l, uint32_t symbol, uint32_t value )
{
    const Symbol *s    = &l->model->symbols[ symbol ];
    uint32_t      unit = s->unit;
    uint32_t      ins  = 0;
    uint32_t      outs = 0;
    if ( Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK )
    {
        uint32_t block = Loader_next( l, unit, Loader_child( l, unit, value ) );
        for ( uint32_t a = Loader_child( l, unit, block ) ; a != 0 ; a = Loader_next( l, unit, a ) )
        {
            if ( Loader_kind( l, unit, a ) != NODE_AXIS ) continue;
            if ( Loader_tokenIs( l, unit, Loader_node( l, unit, a )->token, "in" ) ) ins++;
            else                                                                 outs++;
        }
    }
    if ( ins == 0 )
    {
        return Loader_failAt( l, unit, s->token, "map '%.*s' needs at least one 'in' line (§4.6)", (int)s->length, s->name );
    }
    if ( outs == 0 )
    {
        return Loader_failAt( l, unit, s->token, "map '%.*s' needs an 'out' line (§4.6)", (int)s->length, s->name );
    }
    return true;
}

// Are two labels the same? Integers compare by value, so `1` and `01` do.
static bool Model_sameLabel( const Model *m, uint32_t unitA, uint32_t a, uint32_t unitB, uint32_t b )
{
    const Unit  *ua = &m->units[ unitA ];
    const Unit  *ub = &m->units[ unitB ];
    const Token *ta = &ua->tokens.data[ a ];
    const Token *tb = &ub->tokens.data[ b ];
    if ( ta->kind != tb->kind ) return false;

    const char *textA   = ua->source.text + ta->offset;
    const char *textB   = ub->source.text + tb->offset;
    uint32_t    lengthA = ta->len;
    uint32_t    lengthB = tb->len;
    if ( ta->kind == TOK_NUMBER )
    {
        for ( ; lengthA > 1 && textA[0] == '0' ; lengthA-- ) textA++;
        for ( ; lengthB > 1 && textB[0] == '0' ; lengthB-- ) textB++;
    }
    return lengthA == lengthB && memcmp( textA, textB, lengthA ) == 0;
}

// `ratios: { 1: 3.5; R: -3.3; }` (§4.5, D59, D134): each label is an integer
// or an identifier other than `N`, used once. Labels are no names (§3.2).
static bool tryBindRatios( Loader *l, uint32_t unit, uint32_t statement )
{
    uint32_t block = Loader_next( l, unit, Loader_child( l, unit, statement ) );
    uint32_t first = Loader_child( l, unit, block );
    if ( first == 0 ) return Loader_failAt( l, unit, Loader_at( l, unit, block ), "'ratios' needs at least one gear (§4.5, D59)" );

    for ( uint32_t s = first ; s != 0 ; s = Loader_next( l, unit, s ) )
    {
        uint32_t key   = Loader_child( l, unit, s );
        uint32_t value = key != 0 ? Loader_next( l, unit, key ) : 0;
        NodeKind kind  = key != 0 ? Loader_kind( l, unit, key ) : NODE_BLOCK;
        if ( Loader_kind( l, unit, s ) != NODE_DECLARATION || ( kind != NODE_NAME && kind != NODE_NUMBER )
             || Loader_kind( l, unit, value ) != NODE_ITEMS )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, s ), "a gear is written 'label: ratio;', as in '2: 2.1;' (§4.5, D59)" );
        }
        uint32_t ratio = Loader_child( l, unit, value );
        if ( Loader_next( l, unit, ratio ) != 0 || Loader_kind( l, unit, ratio ) == NODE_PROPERTY || Loader_next( l, unit, value ) != 0 )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, value ), "a gear takes one ratio (§4.5, D59)" );
        }

        uint32_t    token = Loader_node( l, unit, key )->token;
        uint32_t    length;
        const char *label = Loader_text( l, unit, token, &length );
        if ( kind == NODE_NAME && length == 1 && label[0] == 'N' )
        {
            return Loader_failAt( l, unit, token, "'N' is neutral in every transmission, so no ratio takes it as a label (§4.5, D59)" );
        }
        for ( uint32_t i = 0 ; kind == NODE_NUMBER && i < length ; i++ )
        {
            if ( label[i] >= '0' && label[i] <= '9' ) continue;
            return Loader_failAt( l, unit, token, "a gear's label is an integer or a name, and this is '%.*s' (§4.5, D59)", (int)length, label );
        }
        for ( uint32_t e = first ; e != s ; e = Loader_next( l, unit, e ) )
        {
            uint32_t earlier = Loader_node( l, unit, Loader_child( l, unit, e ) )->token;
            if ( !Model_sameLabel( l->model, unit, earlier, unit, token ) ) continue;
            const Token *at = &l->model->units[ unit ].tokens.data[ earlier ];
            return Loader_failAt( l, unit, token, "gear '%.*s' already has a ratio, at %u:%u (§4.5, D59)", (int)length, label, at->line, at->col );
        }
    }
    return true;
}

static bool tryBindBlock( Loader *l, uint32_t unit, uint32_t block, const ElementInfo *type, BindMode mode,
                          SeenProperties *seen, uint32_t *lawCount );

// A property whose value is a block of properties of its own, as in
// `lockup: { capacity: 400 N-m; }` (§4.5, D74) and a tire's `belt:` (§4.9, D93).
static bool tryBindOwnBlock( Loader *l, uint32_t unit, uint32_t statement )
{
    const BlockInfo *block = PropertyInfo_block( Loader_info( l, unit, statement )->property );
    SeenProperties   seen  = {};
    uint32_t         key   = Loader_child( l, unit, statement );
    if ( !tryBindBlock( l, unit, Loader_next( l, unit, key ), block->element, BIND_ANY, &seen, NULL ) ) return false;
    for ( uint32_t i = 0 ; i < block->element->propertyCount ; i++ )
    {
        const PropertyInfo *property = &block->element->properties[i];
        if ( property->requirement != REQ_REQUIRED || seen.node[i] != 0 ) continue;
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%s' is missing the required property '%s' (%s)", block->property,
                              property->name, block->section );
    }
    return true;
}

// Bind the properties of a typed block: each statement is `key: value;`,
// except a map's axis lines.
static bool tryBindBlock( Loader *l, uint32_t unit, uint32_t block, const ElementInfo *type, BindMode mode,
                          SeenProperties *seen, uint32_t *lawCount )
{
    for ( uint32_t s = Loader_child( l, unit, block ) ; s != 0 ; s = Loader_next( l, unit, s ) )
    {
        uint32_t key = Loader_child( l, unit, s );
        if ( Loader_kind( l, unit, s ) == NODE_AXIS && type == &Catalog_map )
        {
            if ( !tryBindAxis( l, unit, block, s ) ) return false;
            if ( lawCount != NULL ) ( *lawCount )++;             // the axis lines are the map's law
            continue;
        }
        if ( Loader_kind( l, unit, s ) == NODE_SCOPE && ElementInfo_isFsm( type ) ) continue;    // for tryBindFsm
        if ( Loader_kind( l, unit, s ) != NODE_DECLARATION || Loader_kind( l, unit, key ) != NODE_NAME )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, s ), "not implemented yet: a statement other than "
                                                                    "'key: value;' in the block of '%s'", type->name );
        }
        if ( !tryBindProperty( l, unit, s, Loader_node( l, unit, key )->token, type, mode, seen, lawCount ) ) return false;
        if ( !tryCheckPropertyShape( l, unit, s, Loader_info( l, unit, s )->property ) ) return false;
        if ( Loader_info( l, unit, s )->property->space == VALUE_RATIOS && !tryBindRatios( l, unit, s ) ) return false;
        if ( Loader_info( l, unit, s )->property->space == VALUE_BLOCK && !tryBindOwnBlock( l, unit, s ) ) return false;
    }
    return true;
}

// Bind the items after an element's head: each is `name: value`, unless the
// type takes positional points, as `universal` does (§4.3, D209). Where that
// form stands in for a property, exactly one of the two is used; where it
// stands in for none, as for `distance`, the points are required.
static bool tryBindItems( Loader *l, uint32_t unit, uint32_t head, const ElementInfo *type, BindMode mode,
                          SeenProperties *seen, uint32_t *lawCount )
{
    uint32_t positional = 0;
    uint32_t firstPositional = 0;
    for ( uint32_t item = Loader_next( l, unit, head ) ; item != 0 ; item = Loader_next( l, unit, item ) )
    {
        if ( Loader_kind( l, unit, item ) != NODE_PROPERTY )
        {
            if ( type->positionalPoints == 0 )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, item ), "'%s' takes no positional items (§4)", type->name );
            }
            if ( firstPositional == 0 ) firstPositional = item;
            positional++;
            continue;
        }
        uint32_t key = Loader_child( l, unit, item );
        if ( !tryBindProperty( l, unit, item, Loader_node( l, unit, key )->token, type, mode, seen, lawCount ) ) return false;
    }
    if ( positional == 0 && type->positionalPoints > 0 && type->positionalReplaces == NULL )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, head ), "'%s' takes %u positional points, and this has none (§4.3)",
                              type->name, type->positionalPoints );
    }
    if ( positional == 0 ) return true;

    if ( positional != type->positionalPoints )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, firstPositional ), "'%s' takes %u positional points, and this has %u (§4.3)",
                              type->name, type->positionalPoints, positional );
    }
    if ( type->positionalReplaces != NULL )
    {
        const PropertyInfo *replaced = ElementInfo_findProperty( type, type->positionalReplaces, (uint32_t)strlen( type->positionalReplaces ) );
        uint32_t            setBy    = seen->node[ replaced - type->properties ];
        if ( setBy != 0 )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, setBy ), "a %s takes '%s:' or %u positional points, never both (§4.3, D209)",
                                  type->name, replaced->name, type->positionalPoints );
        }
    }
    return true;
}

// A statement's value is a typed block or an item list: find its head NAME
// node, or 0 if the head is something else.
static uint32_t Loader_headName( const Loader *l, uint32_t unit, uint32_t value )
{
    uint32_t first = Loader_child( l, unit, value );            // the type NAME, or the first item
    return Loader_kind( l, unit, first ) == NODE_NAME ? first : 0;
}

// Bind whatever follows the head, in either shape (D152).
static bool tryBindValue( Loader *l, uint32_t unit, uint32_t value, const ElementInfo *type, BindMode mode, uint32_t *lawCount )
{
    SeenProperties seen = {};
    uint32_t       head = Loader_child( l, unit, value );
    uint32_t       rest = Loader_next( l, unit, head );
    if ( Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK )
    {
        if ( type->positionalPoints > 0 && type->positionalReplaces == NULL )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, head ), "'%s' takes %u positional points, which only the line form has, "
                                  "so it has no block form (§4.3, D152)", type->name, type->positionalPoints );
        }
        return tryBindBlock( l, unit, rest, type, mode, &seen, lawCount );
    }
    return tryBindItems( l, unit, head, type, mode, &seen, lawCount );
}

static void Loader_markHead( Loader *l, uint32_t unit, uint32_t head, uint32_t symbol )
{
    NodeInfo *info = Loader_info( l, unit, head );
    info->role   = ROLE_TYPE_HEAD;
    info->symbol = symbol;
}

// The user name that the bare head of symbol `s`'s `=` statement names, or 0.
static uint32_t Loader_headSymbol( const Loader *l, uint32_t s )
{
    const Model *m     = l->model;
    uint32_t     unit  = m->symbols[ s ].unit;
    uint32_t     key   = Loader_child( l, unit, m->symbols[ s ].node );
    uint32_t     head  = Loader_headName( l, unit, Loader_next( l, unit, key ) );
    if ( head == 0 ) return 0;

    uint32_t    length;
    const char *name = Loader_text( l, unit, Loader_node( l, unit, head )->token, &length );
    return Model_lookup( m, m->symbols[ s ].scope, name, length, SPACE_USER );
}

// Write the chain of refinements from `start` back round to it: "a -> b -> a".
static void Loader_formatCycle( const Loader *l, uint32_t start, char *out, uint32_t size )
{
    const Model *m    = l->model;
    uint32_t     used = 0;
    uint32_t     at   = start;
    out[0] = '\0';
    for ( uint32_t step = 0 ; step <= m->symbolCount && at != 0 ; step++ )
    {
        const Symbol *s = &m->symbols[ at ];
        int n = snprintf( out + used, size - used, "%s%.*s", step > 0 ? " -> " : "", (int)s->length, s->name );
        if ( n < 0 || used + (uint32_t)n >= size ) return;
        used += (uint32_t)n;
        if ( step > 0 && at == start ) return;
        at = Loader_headSymbol( l, at );
    }
}

static bool tryClassifyEquals( Loader *l, uint32_t s );

// The head of `name = head, …;` is no built-in type: it may be a user
// definition, which this refines (D200). Classify that name first, whatever
// the order of the text. Sets `base` to the definition, or 0.
static bool tryFindBase( Loader *l, uint32_t s, uint32_t head, bool refines, uint32_t *base )
{
    Model      *m    = l->model;
    uint32_t    unit = m->symbols[ s ].unit;
    uint32_t    length;
    const char *name = Loader_text( l, unit, Loader_node( l, unit, head )->token, &length );
    uint32_t    user = Model_lookup( m, m->symbols[ s ].scope, name, length, SPACE_USER );

    *base = 0;
    if ( user == 0 ) return true;
    if ( m->symbols[ user ].kind == SYM_VALUE )
    {
        if ( l->classifyState[ user ] == CLASSIFY_RUNNING )
        {
            // Every name in the loop has a user name as its head, so none
            // reaches a type. Values that only name each other are left to
            // the type check, which reports a value defined in terms of itself.
            if ( !refines ) return true;

            char cycle[200];
            Loader_formatCycle( l, s, cycle, sizeof( cycle ) );
            return Loader_failAt( l, unit, Loader_at( l, unit, head ), "these definitions refine each other in a cycle: %s (D200)", cycle );
        }
        if ( !tryClassifyEquals( l, user ) ) return false;
    }
    if ( m->symbols[ user ].kind == SYM_DEFINITION ) *base = user;
    return true;
}

// What follows a value, `name = expr, default: v;`: nothing, or `default:` once (§3.8, D73).
static bool tryBindValueDefault( Loader *l, uint32_t unit, uint32_t item )
{
    if ( item == 0 ) return true;
    uint32_t key = Loader_kind( l, unit, item ) == NODE_PROPERTY ? Loader_child( l, unit, item ) : 0;
    if ( key == 0 || !Loader_tokenIs( l, unit, Loader_node( l, unit, key )->token, "default" ) )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, item ), "a value takes only 'default:' after it, as in 'sr = a / b, default: 0;' (§3.8, D73)" );
    }
    if ( Loader_next( l, unit, item ) != 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, Loader_next( l, unit, item ) ), "'default:' is the last item after a value, and is set once (§3.8, D73)" );
    }
    NodeInfo *info = Loader_info( l, unit, item );
    info->role     = ROLE_PROPERTY;
    info->property = &Catalog_valueDefault;
    return true;
}

// `name = …;`: a shared definition when its head is a built-in type or a user
// definition (D200), and otherwise a value (§3.3).
static bool tryClassifyEquals( Loader *l, uint32_t s )
{
    if ( l->classifyState[ s ] == CLASSIFY_DONE ) return true;
    l->classifyState[ s ] = CLASSIFY_RUNNING;

    Model      *m         = l->model;
    uint32_t    unit      = m->symbols[ s ].unit;
    uint32_t    statement = m->symbols[ s ].node;
    uint32_t    scope     = m->symbols[ s ].scope;
    uint32_t    key       = Loader_child( l, unit, statement );
    uint32_t    value     = Loader_next( l, unit, key );
    uint32_t    head      = Loader_headName( l, unit, value );
    bool        isBlock   = Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK;
    bool        refines   = isBlock || ( head != 0 && Loader_next( l, unit, head ) != 0 );   // a head, then properties

    uint32_t type = 0;
    uint32_t base = 0;
    if ( head != 0 )
    {
        uint32_t    length;
        const char *name = Loader_text( l, unit, Loader_node( l, unit, head )->token, &length );
        type = Model_findInScope( m, SCOPE_INDEX_BUILTIN, name, length, SYM_BIT( SYM_BUILTIN_TYPE ) );

        if ( type != 0 )
        {
            uint32_t user = Model_lookup( m, scope, name, length, SPACE_USER );
            if ( user != 0 && user != s )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, head ), "'%.*s' is both a user name and a built-in type, "
                                      "so this '=' could copy the value or define a '%.*s' (D199)",
                                      (int)length, name, (int)length, name );
            }
            if ( ElementInfo_isController( m->symbols[ type ].type ) )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, head ), "not implemented yet: a shared definition of a controller; "
                                      "declare each one with ':'" );
            }
        }
        else
        {
            if ( !tryFindBase( l, s, head, refines, &base ) ) return false;
            if ( base == 0 && isBlock )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, head ), "unknown type '%.*s' (§4)", (int)length, name );
            }
        }
    }

    NodeInfo *info = Loader_info( l, unit, statement );
    if ( type == 0 && base == 0 )
    {
        l->classifyState[ s ] = CLASSIFY_DONE;
        info->role = ROLE_VALUE;

        uint32_t first = Loader_child( l, unit, value );
        if ( Loader_kind( l, unit, first ) == NODE_PROPERTY )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, first ), "the first item after '=' is the value, not a property" );
        }
        return tryBindValueDefault( l, unit, Loader_next( l, unit, first ) );
    }

    // A shared definition, or a refinement of one, which has its base's type (D200).
    const ElementInfo *element = base != 0 ? m->symbols[ base ].type : m->symbols[ type ].type;
    info->role = ROLE_DEFINITION;
    m->symbols[ s ].kind = SYM_DEFINITION;
    m->symbols[ s ].type = element;
    m->symbols[ s ].base = base;
    l->classifyState[ s ] = CLASSIFY_DONE;
    Loader_markHead( l, unit, head, base != 0 ? base : type );

    uint32_t    length;
    const char *own = Loader_text( l, unit, Loader_node( l, unit, key )->token, &length );
    if ( Model_findInScope( m, SCOPE_INDEX_BUILTIN, own, length, SYM_BIT( SYM_BUILTIN_TYPE ) ) != 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%.*s' is a built-in type; "
                                                                  "a shared definition may not reuse its name (D144)", (int)length, own );
    }
    if ( Units_isUnitName( own, length ) )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%.*s' is the name of a unit (§3.5), "
                                                                  "and a shared definition may not take one (D177)", (int)length, own );
    }
    if ( !ElementInfo_hasLaw( element ) )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, head ), "'%s' has no law to share, so it can't be a shared definition (D152)",
                              element->name );
    }

    uint32_t lawCount = 0;
    if ( !tryBindValue( l, unit, value, element, BIND_DEFINITION, &lawCount ) ) return false;
    if ( element == &Catalog_map && base == 0 && !tryCheckMapAxes( l, s, value ) ) return false;
    if ( lawCount == 0 && base != 0 )
    {
        const Symbol *b = &m->symbols[ base ];
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "a refinement must set at least one law property; "
                                                                  "this would only rename '%.*s' (D200)", (int)b->length, b->name );
    }
    if ( lawCount == 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "a shared definition must give at least one law property (D152)" );
    }
    return true;
}

// Make the body that a component's `case:` block describes (§4.5, D61). It
// belongs to the component's system, and its name is its path, `engine.case`.
static bool tryDeclareCase( Loader *l, uint32_t s )
{
    Model   *m     = l->model;
    uint32_t unit  = m->symbols[ s ].unit;
    uint32_t value = Loader_next( l, unit, Loader_child( l, unit, m->symbols[ s ].node ) );
    if ( Loader_kind( l, unit, value ) != NODE_TYPED_BLOCK ) return true;    // the line form can't give one: a missing property

    uint32_t found = 0;
    uint32_t block = Loader_next( l, unit, Loader_child( l, unit, value ) );
    for ( uint32_t p = Loader_child( l, unit, block ) ; p != 0 ; p = Loader_next( l, unit, p ) )
    {
        const NodeInfo *info = Loader_info( l, unit, p );
        if ( info->role == ROLE_PROPERTY && info->property->space == VALUE_BODY ) found = p;
    }
    if ( found == 0 ) return true;                               // pass 5 reports it

    uint32_t length = m->symbols[ s ].length + 5;
    char    *name   = (char *)malloc( (size_t)length + 1 );
    if ( name == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }
    snprintf( name, (size_t)length + 1, "%.*s.case", (int)m->symbols[ s ].length, m->symbols[ s ].name );

    uint32_t key   = Loader_child( l, unit, found );
    uint32_t scope = m->symbols[ s ].scope;
    uint32_t body  = Model_addSymbol( m, SYM_BODY, name, length, unit, Loader_node( l, unit, key )->token, found, scope );
    uint32_t own   = Model_addScope( m, SCOPE_BODY, scope, body, &Catalog_body );
    m->symbols[ body ].ownScope = own;
    m->symbols[ s ].caseBody    = body;
    Loader_info( l, unit, found )->symbol = body;

    // It is a body like any other, so it may hold `points` and `frames` too.
    // What it declares comes after every name that pass 3 began with: its
    // values are classified here, and its instances when tryClassify gets there.
    uint32_t       before = m->symbolCount;
    SeenProperties seen   = {};
    if ( !tryDeclareBlock( l, unit, Loader_next( l, unit, key ), own, CONTEXT_BODY, &seen ) ) return false;

    uint8_t *state = (uint8_t *)realloc( l->classifyState, m->symbolCount );
    if ( state == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }
    memset( state + before - 1, 0, m->symbolCount - before + 1 );  // the body's own symbol, too
    l->classifyState = state;
    for ( uint32_t v = before ; v < m->symbolCount ; v++ )
    {
        if ( m->symbols[ v ].kind == SYM_VALUE && !tryClassifyEquals( l, v ) ) return false;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Controllers (§4.7)
//////////////////////////////////////////////////////////////////////////////

// Give controller `s` a copy of its type's entry, with `count` ports. The
// copy, its ports and their names are one allocation, which Model_free frees.
static void Loader_setPorts( Loader *l, uint32_t s, const PortInfo *ports, const uint32_t *lengths, uint32_t count )
{
    Symbol *symbol = &l->model->symbols[ s ];
    size_t  bytes  = sizeof( ElementInfo ) + count * sizeof( PortInfo );
    size_t  size   = bytes;
    for ( uint32_t i = 0 ; i < count ; i++ ) size += (size_t)lengths[i] + 1;

    ElementInfo *element = (ElementInfo *)malloc( size );
    if ( element == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }
    PortInfo *copy = (PortInfo *)( element + 1 );
    char     *name = (char *)element + bytes;
    for ( uint32_t i = 0 ; i < count ; i++ )
    {
        copy[i]      = ports[i];
        copy[i].name = name;
        memcpy( name, ports[i].name, lengths[i] );
        name[ lengths[i] ] = '\0';
        name += lengths[i] + 1;
    }
    *element           = *symbol->type;
    element->ports     = copy;
    element->portCount = count;
    symbol->type       = element;
}

// Is this expression a run of units, as `rad/s` or `N-m`? What the names are
// is checked with the other units (§3.5).
static bool Loader_isBasis( const Loader *l, uint32_t unit, uint32_t node )
{
    const Token *tokens = l->model->units[ unit ].tokens.data;
    uint32_t     last   = Loader_node( l, unit, node )->lastToken;
    uint32_t     i      = Loader_at( l, unit, node );
    for ( ;; )
    {
        if ( i > last || tokens[i].kind != TOK_IDENT ) return false;
        i++;
        if ( i <= last && tokens[i].kind == TOK_CARET )
        {
            if ( i + 1 > last || tokens[ i + 1 ].kind != TOK_NUMBER ) return false;
            i += 2;
        }
        if ( i > last ) return true;
        if ( tokens[i].kind != TOK_MINUS && tokens[i].kind != TOK_SLASH ) return false;
        i++;
    }
}

// One statement `name: value;` in an fsm: its value, or 0 when it isn't one plain value.
static uint32_t Loader_plainValue( const Loader *l, uint32_t unit, uint32_t statement )
{
    uint32_t items = Loader_next( l, unit, Loader_child( l, unit, statement ) );
    if ( Loader_kind( l, unit, items ) != NODE_ITEMS || Loader_next( l, unit, items ) != 0 ) return 0;
    uint32_t first = Loader_child( l, unit, items );
    if ( Loader_next( l, unit, first ) != 0 || Loader_kind( l, unit, first ) == NODE_PROPERTY ) return 0;
    return first;
}

static bool Loader_isBoolLabel( const Loader *l, uint32_t unit, uint32_t node )
{
    if ( Loader_kind( l, unit, node ) != NODE_NAME ) return false;
    uint32_t token = Loader_node( l, unit, node )->token;
    return Loader_tokenIs( l, unit, token, "true" ) || Loader_tokenIs( l, unit, token, "false" );
}

// The ports that an fsm's `inputs` and `outputs` declare (D78, D79, D234).
static bool tryDeclarePorts( Loader *l, uint32_t s, const uint32_t blocks[2] )
{
    uint32_t unit  = l->model->symbols[ s ].unit;
    uint32_t count = 0;
    for ( uint32_t b = 0 ; b < 2 ; b++ )
    {
        for ( uint32_t e = blocks[b] != 0 ? Loader_child( l, unit, blocks[b] ) : 0 ; e != 0 ; e = Loader_next( l, unit, e ) ) count++;
    }
    PortInfo *ports   = (PortInfo *)calloc( (size_t)count + 1, sizeof( PortInfo ) );
    uint32_t *lengths = (uint32_t *)calloc( (size_t)count + 1, sizeof( uint32_t ) );
    if ( ports == NULL || lengths == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }

    bool     ok   = true;
    uint32_t made = 0;
    for ( uint32_t b = 0 ; ok && b < 2 ; b++ )
    {
        const char *what = b == 0 ? "input" : "output";
        for ( uint32_t e = blocks[b] != 0 ? Loader_child( l, unit, blocks[b] ) : 0 ; ok && e != 0 ; e = Loader_next( l, unit, e ) )
        {
            uint32_t key   = Loader_child( l, unit, e );
            NodeKind kind  = Loader_kind( l, unit, e );
            uint32_t basis = kind == NODE_DECLARATION ? Loader_plainValue( l, unit, e ) : 0;
            if ( ( kind != NODE_REFERENCE && basis == 0 ) || Loader_kind( l, unit, key ) != NODE_NAME )
            {
                ok = Loader_failAt( l, unit, Loader_at( l, unit, e ), "an fsm's %s is written 'name;', 'name: rpm;' or 'name: bool;' (§4.7, D78)", what );
                break;
            }
            bool isBool = basis != 0 && Loader_kind( l, unit, basis ) == NODE_NAME
                          && Loader_tokenIs( l, unit, Loader_node( l, unit, basis )->token, "bool" );
            if ( basis != 0 && !isBool && !Loader_isBasis( l, unit, basis ) )
            {
                ok = Loader_failAt( l, unit, Loader_at( l, unit, basis ), "an fsm's %s takes units, as in 'speed: rpm;', or 'bool' (§4.7, D79)", what );
                break;
            }

            uint32_t token = Loader_node( l, unit, key )->token;
            PortInfo *port = &ports[ made ];
            port->name = Loader_text( l, unit, token, &lengths[ made ] );
            port->kind = b == 0 ? ( isBool ? PORT_BOOL : PORT_SIGNAL ) : ( isBool ? PORT_BOOL_OUTPUT : PORT_OUTPUT );
            port->node = isBool ? 0 : basis;
            if ( Loader_isBoolLabel( l, unit, key ) )
            {
                ok = Loader_failAt( l, unit, token, "'%.*s' is a label of 'bool', so no port takes it as a name (D124)", (int)lengths[ made ], port->name );
                break;
            }
            for ( uint32_t i = 0 ; ok && i < made ; i++ )
            {
                if ( lengths[i] != lengths[ made ] || memcmp( ports[i].name, port->name, lengths[i] ) != 0 ) continue;
                ok = Loader_failAt( l, unit, token, "the fsm already has a port '%.*s'; its inputs and outputs share one set of names (§4.7)",
                                    (int)lengths[i], port->name );
            }
            Loader_info( l, unit, e )->role = ROLE_PORT;
            made++;
        }
    }
    if ( ok ) Loader_setPorts( l, s, ports, lengths, made );
    free( ports );
    free( lengths );
    return ok;
}

// The names in a guard, which reads only the fsm's inputs (D78).
static bool tryResolveGuard( Loader *l, uint32_t s, uint32_t node )
{
    const Symbol *symbol = &l->model->symbols[ s ];
    uint32_t      unit   = symbol->unit;
    NodeKind      kind   = Loader_kind( l, unit, node );
    if ( kind == NODE_NUMBER || kind == NODE_QUANTITY ) return true;
    if ( kind == NODE_UNARY || kind == NODE_BINARY )
    {
        for ( uint32_t c = Loader_child( l, unit, node ) ; c != 0 ; c = Loader_next( l, unit, c ) )
        {
            if ( !tryResolveGuard( l, s, c ) ) return false;
        }
        return true;
    }
    if ( kind != NODE_NAME && kind != NODE_ACCESS )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, node ), "not implemented yet: this form in a guard; "
                              "a guard compares inputs and numbers, joined by 'and', 'or' and 'not' (§4.7, D78)" );
    }

    uint32_t        length = 0;
    const char     *text   = Loader_text( l, unit, Loader_at( l, unit, node ), &length );
    const PortInfo *port   = kind == NODE_NAME ? ElementInfo_findPort( symbol->type, text, length ) : NULL;
    if ( port != NULL && ( port->kind == PORT_SIGNAL || port->kind == PORT_BOOL ) )
    {
        Loader_info( l, unit, node )->role = ROLE_PORT;
        return true;
    }
    if ( port == NULL && Loader_isBoolLabel( l, unit, node ) )
    {
        Loader_info( l, unit, node )->role = ROLE_LABEL;
        return true;
    }
    if ( port != NULL )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, node ), "'%.*s' is an output of '%.*s'; a guard reads only the fsm's inputs (§4.7, D78)",
                              (int)length, text, (int)symbol->length, symbol->name );
    }
    return Loader_failAt( l, unit, Loader_at( l, unit, node ), "'%.*s' is not an input of '%.*s'; a guard reads only the fsm's inputs, "
                          "so list it in 'inputs' and bind it with '<-' (§4.7, D78)", (int)length, text, (int)symbol->length, symbol->name );
}

// A name that must be one of the fsm's states: `initial:`, or a transition's target.
static bool tryResolveState( Loader *l, uint32_t s, uint32_t node )
{
    uint32_t unit = l->model->symbols[ s ].unit;
    uint32_t at   = Loader_at( l, unit, node );
    if ( Loader_kind( l, unit, node ) != NODE_NAME ) return Loader_failAt( l, unit, at, "this takes the name of a state (§4.7)" );
    if ( Model_findState( l->model, s, at ) == 0 )
    {
        uint32_t    length;
        const char *text = Loader_text( l, unit, at, &length );
        return Loader_failAt( l, unit, at, "'%.*s' has no state '%.*s' (§4.7, D150)", (int)l->model->symbols[ s ].length, l->model->symbols[ s ].name,
                              (int)length, text );
    }
    Loader_info( l, unit, node )->role = ROLE_STATE;
    return true;
}

// One state: `name { output: value; when guard -> next; }` (§4.7).
static bool tryBindState( Loader *l, uint32_t s, uint32_t state )
{
    const Symbol *symbol = &l->model->symbols[ s ];
    uint32_t      unit   = symbol->unit;
    uint32_t      name   = Loader_child( l, unit, state );
    uint32_t      block  = Loader_next( l, unit, name );
    uint32_t      token  = Loader_node( l, unit, name )->token;
    uint32_t      length;
    const char   *text   = Loader_text( l, unit, token, &length );
    if ( Model_findState( l->model, s, token ) != state )
    {
        return Loader_failAt( l, unit, token, "'%.*s' already has a state '%.*s' (§4.7, D150)", (int)symbol->length, symbol->name, (int)length, text );
    }
    Loader_info( l, unit, state )->role = ROLE_STATE;

    for ( uint32_t e = Loader_child( l, unit, block ) ; e != 0 ; e = Loader_next( l, unit, e ) )
    {
        uint32_t first = Loader_child( l, unit, e );
        if ( Loader_kind( l, unit, e ) == NODE_WHEN )
        {
            if ( !tryResolveGuard( l, s, first ) || !tryResolveState( l, s, Loader_next( l, unit, first ) ) ) return false;
            continue;
        }
        if ( Loader_kind( l, unit, e ) != NODE_DECLARATION || Loader_kind( l, unit, first ) != NODE_NAME )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, e ), "a state holds its outputs, as 'locked: true;', and transitions, "
                                                                    "as 'when sr < 0.85 -> open;' (§4.7, D167)" );
        }

        uint32_t        at = Loader_node( l, unit, first )->token;
        uint32_t        outputLength;
        const char     *output = Loader_text( l, unit, at, &outputLength );
        const PortInfo *port   = ElementInfo_findPort( symbol->type, output, outputLength );
        if ( port == NULL || ( port->kind != PORT_OUTPUT && port->kind != PORT_BOOL_OUTPUT ) )
        {
            return Loader_failAt( l, unit, at, "'%.*s' is not an output of '%.*s'; a state sets the fsm's outputs (§4.7, D167)",
                                  (int)outputLength, output, (int)symbol->length, symbol->name );
        }
        for ( uint32_t p = Loader_child( l, unit, block ) ; p != e ; p = Loader_next( l, unit, p ) )
        {
            if ( Loader_info( l, unit, p )->role != ROLE_SETTING || !Loader_tokenIs( l, unit, Loader_at( l, unit, p ), port->name ) ) continue;
            return Loader_failAt( l, unit, at, "the state '%.*s' sets '%s' twice (§4.7, D157)", (int)length, text, port->name );
        }
        uint32_t value = Loader_plainValue( l, unit, e );
        if ( value == 0 ) return Loader_failAt( l, unit, at, "the output '%s' takes one value (§4.7, D167)", port->name );
        if ( port->kind == PORT_BOOL_OUTPUT )
        {
            if ( !Loader_isBoolLabel( l, unit, value ) )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, value ), "'%s' is a 'bool', so it takes 'true' or 'false' (§4.7, D124)", port->name );
            }
            Loader_info( l, unit, value )->role = ROLE_LABEL;
        }
        Loader_info( l, unit, e )->role = ROLE_SETTING;
    }

    for ( uint32_t p = 0 ; p < symbol->type->portCount ; p++ )
    {
        const PortInfo *port = &symbol->type->ports[p];
        if ( port->kind != PORT_OUTPUT && port->kind != PORT_BOOL_OUTPUT ) continue;
        bool set = false;
        for ( uint32_t e = Loader_child( l, unit, block ) ; e != 0 ; e = Loader_next( l, unit, e ) )
        {
            if ( Loader_info( l, unit, e )->role == ROLE_SETTING && Loader_tokenIs( l, unit, Loader_at( l, unit, e ), port->name ) ) set = true;
        }
        if ( !set )
        {
            return Loader_failAt( l, unit, token, "the state '%.*s' doesn't set '%s'; every state sets every output (§4.7, D157)", (int)length, text, port->name );
        }
    }
    return true;
}

// An fsm's `inputs`, `outputs` and `states`. Its properties are bound already.
static bool tryBindFsm( Loader *l, uint32_t s, uint32_t value )
{
    static const char *names[3] = { "inputs", "outputs", "states" };

    uint32_t unit      = l->model->symbols[ s ].unit;
    uint32_t at        = l->model->symbols[ s ].token;
    uint32_t blocks[3] = { 0, 0, 0 };
    if ( Loader_kind( l, unit, value ) != NODE_TYPED_BLOCK )
    {
        return Loader_failAt( l, unit, at, "an fsm has 'inputs', 'outputs' and 'states' blocks, so it is written in block form (§4.7)" );
    }
    uint32_t body = Loader_next( l, unit, Loader_child( l, unit, value ) );
    for ( uint32_t e = Loader_child( l, unit, body ) ; e != 0 ; e = Loader_next( l, unit, e ) )
    {
        if ( Loader_kind( l, unit, e ) != NODE_SCOPE ) continue;
        uint32_t name  = Loader_node( l, unit, Loader_child( l, unit, e ) )->token;
        uint32_t which = 0;
        while ( which < 3 && !Loader_tokenIs( l, unit, name, names[ which ] ) ) which++;
        uint32_t    length;
        const char *text = Loader_text( l, unit, name, &length );
        if ( which == 3 )
        {
            return Loader_failAt( l, unit, name, "'%.*s' is not a block of an fsm, which has 'inputs', 'outputs' and 'states' (§4.7)", (int)length, text );
        }
        if ( blocks[ which ] != 0 ) return Loader_failAt( l, unit, name, "this fsm has two '%s' blocks (§4.7)", names[ which ] );
        blocks[ which ] = Loader_next( l, unit, Loader_child( l, unit, e ) );
        Loader_info( l, unit, e )->role = ROLE_SECTION;
    }
    if ( blocks[1] == 0 || Loader_child( l, unit, blocks[1] ) == 0 ) return Loader_failAt( l, unit, at, "an fsm needs at least one output (§4.7)" );
    if ( blocks[2] == 0 || Loader_child( l, unit, blocks[2] ) == 0 ) return Loader_failAt( l, unit, at, "an fsm needs at least one state (§4.7)" );
    if ( !tryDeclarePorts( l, s, blocks ) ) return false;

    for ( uint32_t state = Loader_child( l, unit, blocks[2] ) ; state != 0 ; state = Loader_next( l, unit, state ) )
    {
        if ( !tryBindState( l, s, state ) ) return false;
    }
    for ( uint32_t e = Loader_child( l, unit, body ) ; e != 0 ; e = Loader_next( l, unit, e ) )
    {
        const NodeInfo *info = Loader_info( l, unit, e );
        if ( info->role != ROLE_PROPERTY || info->property->space != VALUE_STATE ) continue;
        if ( !tryResolveState( l, s, Loader_plainValue( l, unit, e ) ) ) return false;
    }
    return true;
}

// The unit basis that a controller's property `name` states, or 0 when it has
// none (§3.9, D79). `example` shows how one is written.
static bool tryFindBasis( Loader *l, uint32_t unit, uint32_t value, const char *name, const char *example, uint32_t *basis )
{
    uint32_t rest  = Loader_next( l, unit, Loader_child( l, unit, value ) );
    bool     block = Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK;
    *basis = 0;
    for ( uint32_t p = block ? Loader_child( l, unit, rest ) : rest ; p != 0 ; p = Loader_next( l, unit, p ) )
    {
        const NodeInfo *info = Loader_info( l, unit, p );
        if ( info->role != ROLE_PROPERTY || info->property->space != VALUE_BASIS || strcmp( info->property->name, name ) != 0 ) continue;
        *basis = block ? Loader_plainValue( l, unit, p ) : Loader_next( l, unit, Loader_child( l, unit, p ) );
        if ( Loader_isBasis( l, unit, *basis ) ) continue;
        return Loader_failAt( l, unit, Loader_at( l, unit, *basis ), "'%s:' takes %s (§4.7, D79)", name, example );
    }
    return true;
}

// A shift_logic's ports: the speed it reads, in its `speed:` basis, and the gear it picks (§4.7).
static bool tryBindShiftLogic( Loader *l, uint32_t s, uint32_t value )
{
    PortInfo       ports[2]   = {};
    const uint32_t lengths[2] = { 5, 4 };
    if ( !tryFindBasis( l, l->model->symbols[ s ].unit, value, "speed", "the units of the speed it reads, as in 'speed: rpm;'", &ports[0].node ) ) return false;
    ports[0].name = "speed";
    ports[0].kind = PORT_SIGNAL;
    ports[1].name = "gear";
    ports[1].kind = PORT_GEAR_OUTPUT;
    Loader_setPorts( l, s, ports, lengths, 2 );
    return true;
}

// A pid's ports: `input` and `setpoint` share one basis, and `output` has its own (§4.7, D79).
static bool tryBindPid( Loader *l, uint32_t s, uint32_t value )
{
    uint32_t       unit       = l->model->symbols[ s ].unit;
    PortInfo       ports[3]   = {};
    const uint32_t lengths[3] = { 5, 8, 6 };
    if ( !tryFindBasis( l, unit, value, "input", "units, as in 'input: rpm;'; leave it out for a dimensionless one", &ports[0].node ) ) return false;
    if ( !tryFindBasis( l, unit, value, "output", "units, as in 'output: N;'; leave it out for a dimensionless one", &ports[2].node ) ) return false;
    ports[0].name = "input";
    ports[0].kind = PORT_SIGNAL;
    ports[1].name = "setpoint";
    ports[1].kind = PORT_SIGNAL;
    ports[1].node = ports[0].node;
    ports[2].name = "output";
    ports[2].kind = PORT_OUTPUT;
    Loader_setPorts( l, s, ports, lengths, 3 );
    return true;
}

// `key: head, …;` where `key` is no property: its head must be a built-in
// type, a user definition or a unit basis (§3.3).
static bool tryClassifyColon( Loader *l, uint32_t s )
{
    Model      *m         = l->model;
    uint32_t    unit      = m->symbols[ s ].unit;
    uint32_t    statement = m->symbols[ s ].node;
    uint32_t    scope     = m->symbols[ s ].scope;
    uint32_t    key       = Loader_child( l, unit, statement );
    uint32_t    value     = Loader_next( l, unit, key );
    const char *elementName = m->scopes[ scope ].element->name;

    uint32_t    keyLength;
    const char *keyText = Loader_text( l, unit, Loader_node( l, unit, key )->token, &keyLength );

    if ( Loader_kind( l, unit, value ) == NODE_BLOCK )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%.*s' is not a property of %s, and a bare block has no type (§3.3)",
                              (int)keyLength, keyText, elementName );
    }

    uint32_t head = Loader_headName( l, unit, value );
    if ( head == 0 )
    {
        uint32_t first = Loader_child( l, unit, value );
        if ( Loader_kind( l, unit, first ) == NODE_NUMBER )
        {
            uint32_t    length;
            const char *number = Loader_text( l, unit, Loader_node( l, unit, first )->token, &length );
            if ( length == 1 && number[0] == '1' )
            {
                return Loader_failAt( l, unit, Loader_at( l, unit, key ), "not implemented yet: a typed open signal or port" );
            }
        }
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%.*s' is not a property of %s, and its head is not a type, "
                              "a definition or a unit basis; use '=' to name a value (§3.3)", (int)keyLength, keyText, elementName );
    }

    uint32_t    length;
    const char *name = Loader_text( l, unit, Loader_node( l, unit, head )->token, &length );
    uint32_t    type = Model_lookup( m, scope, name, length, SPACE_HEAD );
    if ( type == 0 && length == 4 && memcmp( name, "open", 4 ) == 0
         && Loader_kind( l, unit, value ) == NODE_ITEMS && Loader_next( l, unit, head ) == 0 )
    {
        m->symbols[ s ].kind = SYM_OPEN;                         // `throttle: open;`, a dimensionless open signal (D217)
        Loader_info( l, unit, statement )->role = ROLE_OPEN;
        return true;
    }
    if ( type == 0 )
    {
        if ( Model_lookup( m, scope, name, length, SPACE_EXPRESSION ) != 0 )
        {
            return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%.*s' is not a property of %s, and its head '%.*s' is a value; "
                                  "use '=' to name a value (§3.3)", (int)keyLength, keyText, elementName, (int)length, name );
        }
        return Loader_failAt( l, unit, Loader_at( l, unit, head ), "unknown type '%.*s' (§3.3; unit bases are not implemented yet)",
                              (int)length, name );
    }

    const ElementInfo *element = m->symbols[ type ].type;
    BindMode           mode    = m->symbols[ type ].kind == SYM_DEFINITION ? BIND_OF_DEFINITION : BIND_ANY;

    // A map has no placement, so nothing is an instance of one (§4.6).
    if ( element == &Catalog_map )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "a map is defined with '=', as in '%.*s = map { ... }', "
                              "or written inline as a property's value (§4.6)", (int)keyLength, keyText );
    }

    // A connector joins two bodies, so it belongs to the system (D183).
    if ( m->scopes[ scope ].kind == SCOPE_BODY && element->endpointCount > 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "'%.*s' is a %s, a connector; "
                                                                  "a connector is declared in the system, not in a body (D183)",
                              (int)keyLength, keyText, element->name );
    }

    // A component's housing is a body, and a body stands in a system (§3.2).
    // A controller has none, so an experiment may have its own (D36, D71).
    ScopeKind where = m->scopes[ scope ].kind;
    if ( ( element->portCount > 0 || ElementInfo_isController( element ) ) && where != SCOPE_SYSTEM
         && !( where == SCOPE_SIMULATION && ElementInfo_isController( element ) ) )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, key ), "not implemented yet: a component declared anywhere but in a system" );
    }

    m->symbols[ s ].type = element;
    Loader_info( l, unit, statement )->role = ROLE_INSTANCE;
    Loader_markHead( l, unit, head, type );

    if ( !tryBindValue( l, unit, value, element, mode, NULL ) ) return false;
    if ( ElementInfo_isFsm( element ) )        return tryBindFsm( l, s, value );
    if ( ElementInfo_isShiftLogic( element ) ) return tryBindShiftLogic( l, s, value );
    if ( ElementInfo_isPid( element ) )        return tryBindPid( l, s, value );
    return element->portCount == 0 || tryDeclareCase( l, s );
}

static bool tryClassify( Loader *l )
{
    Model *m = l->model;
    l->classifyState = (uint8_t *)calloc( m->symbolCount, sizeof( uint8_t ) );
    if ( l->classifyState == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }

    // Every `=` first, so that every definition is known when the heads of
    // `:` statements are looked up, whatever the order in the text.
    bool ok = true;
    for ( uint32_t s = 1 ; ok && s < m->symbolCount ; s++ )
    {
        if ( m->symbols[ s ].kind == SYM_VALUE ) ok = tryClassifyEquals( l, s );
    }
    for ( uint32_t s = 1 ; ok && s < m->symbolCount ; s++ )
    {
        if ( m->symbols[ s ].kind == SYM_INSTANCE ) ok = tryClassifyColon( l, s );
    }

    free( l->classifyState );
    l->classifyState = NULL;
    return ok;
}

//////////////////////////////////////////////////////////////////////////////
// Pass 4: resolve (§3.2)
//////////////////////////////////////////////////////////////////////////////

static bool tryResolveExpression( Loader *l, uint32_t unit, uint32_t node, uint32_t scope );
static bool tryResolveBlock( Loader *l, uint32_t unit, uint32_t block, uint32_t scope );

static bool tryResolveName( Loader *l, uint32_t unit, uint32_t node, uint32_t scope )
{
    Model      *m     = l->model;
    uint32_t    token = Loader_node( l, unit, node )->token;
    uint32_t    length;
    const char *name  = Loader_text( l, unit, token, &length );

    uint32_t symbol = Model_lookup( m, scope, name, length, SPACE_EXPRESSION );
    if ( symbol == 0 ) return Loader_failAt( l, unit, token, "unknown name '%.*s' (§3.2)", (int)length, name );
    if ( m->symbols[ symbol ].kind == SYM_SYSTEM )
    {
        return Loader_failAt( l, unit, token, "the system '%.*s' can't be read from outside it; only an assembly line "
                                              "may name its members, by path (D2, D182)", (int)length, name );
    }

    NodeInfo *info = Loader_info( l, unit, node );
    info->role   = ROLE_REFERENCE;
    info->symbol = symbol;
    return true;
}

static bool tryResolveCall( Loader *l, uint32_t unit, uint32_t call, uint32_t scope )
{
    uint32_t callee = Loader_child( l, unit, call );
    if ( Loader_kind( l, unit, callee ) != NODE_NAME )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, callee ), "only a built-in function can be called (D144)" );
    }

    uint32_t    token = Loader_node( l, unit, callee )->token;
    uint32_t    length;
    const char *name  = Loader_text( l, unit, token, &length );
    uint32_t    symbol = Model_findInScope( l->model, SCOPE_INDEX_BUILTIN, name, length, SPACE_FUNCTION );
    if ( symbol == 0 ) return Loader_failAt( l, unit, token, "unknown function '%.*s' (D144)", (int)length, name );

    NodeInfo *info = Loader_info( l, unit, callee );
    info->role   = ROLE_FUNCTION;
    info->symbol = symbol;

    for ( uint32_t a = Loader_next( l, unit, callee ) ; a != 0 ; a = Loader_next( l, unit, a ) )
    {
        if ( !tryResolveExpression( l, unit, a, scope ) ) return false;
    }
    return true;
}

static bool tryResolveExpression( Loader *l, uint32_t unit, uint32_t node, uint32_t scope )
{
    switch ( Loader_kind( l, unit, node ) )
    {
    case NODE_NAME:
        return tryResolveName( l, unit, node, scope );

    case NODE_NUMBER:
    case NODE_STRING:
    case NODE_UNIT:
        return true;

    case NODE_CALL:
        return tryResolveCall( l, unit, node, scope );

    case NODE_ACCESS:
        // Only the path's first name, for now. Later segments are members
        // and ports of what it names (§4.8).
        return tryResolveExpression( l, unit, Loader_child( l, unit, node ), scope );

    case NODE_PROPERTY:
        // An Euler label: the label is no name, only its value is.
        return tryResolveExpression( l, unit, Loader_next( l, unit, Loader_child( l, unit, node ) ), scope );

    case NODE_TYPED_BLOCK:
        return Loader_failAt( l, unit, Loader_at( l, unit, node ), "not implemented yet: a typed block inside an expression" );

    default:
        for ( uint32_t c = Loader_child( l, unit, node ) ; c != 0 ; c = Loader_next( l, unit, c ) )
        {
            if ( !tryResolveExpression( l, unit, c, scope ) ) return false;
        }
        return true;
    }
}

// `axes: FLU;` (§3.6, D219): three letters, one from each of F/B, L/R and U/D,
// giving the directions of x, y and z. The code must be right-handed (D218).
// It is read letter by letter, never looked up as a name.
static bool tryCheckAxesCode( Loader *l, uint32_t unit, uint32_t value )
{
    uint32_t    at     = Loader_at( l, unit, value );
    uint32_t    length = 0;
    const char *code   = Loader_kind( l, unit, value ) == NODE_NAME ? Loader_text( l, unit, Loader_node( l, unit, value )->token, &length ) : NULL;
    if ( code == NULL )
    {
        return Loader_failAt( l, unit, at, "'axes:' takes a three-letter code, one letter each from F/B, L/R and U/D, "
                                           "as 'axes: FLU;' (§3.6, D219)" );
    }
    if ( length != 3 )
    {
        return Loader_failAt( l, unit, at, "'%.*s' is not three letters; 'axes:' takes one letter each from F/B, L/R and U/D, "
                                           "as 'axes: FLU;' (D219)", (int)length, code );
    }

    static const char Resolve_axisLetters[] = "FBLRUD";        // pair p is letters 2p and 2p + 1, the first positive
    static const char *Resolve_axisPairs[]  = { "F/B", "L/R", "U/D" };
    int  pair[3];
    int  sign[3];
    bool used[3] = { false, false, false };
    for ( int i = 0 ; i < 3 ; i++ )
    {
        const char *found = (const char *)memchr( Resolve_axisLetters, code[i], 6 );
        if ( found == NULL )
        {
            return Loader_failAt( l, unit, at, "'%c' in '%.*s' is not an axis letter; use F or B, L or R, U or D (D219)",
                                  code[i], (int)length, code );
        }
        int index = (int)( found - Resolve_axisLetters );
        pair[i] = index / 2;
        sign[i] = index % 2 == 0 ? 1 : -1;
        if ( used[ pair[i] ] )
        {
            return Loader_failAt( l, unit, at, "'%.*s' takes two letters from %s; 'axes:' takes one letter each from "
                                               "F/B, L/R and U/D (D219)", (int)length, code, Resolve_axisPairs[ pair[i] ] );
        }
        used[ pair[i] ] = true;
    }

    // FLU is right-handed. A code is too when the parity of its pair order
    // times the product of its signs is +1.
    int parity = ( pair[0] < pair[1] ) + ( pair[0] < pair[2] ) + ( pair[1] < pair[2] );   // 3 or 1: even; 2 or 0: odd
    int handed = ( parity == 3 || parity == 1 ? 1 : -1 ) * sign[0] * sign[1] * sign[2];
    if ( handed < 0 )
    {
        char fixed = Resolve_axisLetters[ 2 * pair[2] + ( sign[2] > 0 ? 1 : 0 ) ];
        return Loader_failAt( l, unit, at, "'%.*s' is left-handed; an axis code must be right-handed, x × y = z "
                                           "('%c%c%c' flips z) (D218, D219)", (int)length, code, code[0], code[1], fixed );
    }
    return true;
}

// A property's value is looked up in the space the catalog gives it.
static bool tryResolvePropertyValue( Loader *l, uint32_t unit, uint32_t value, const PropertyInfo *property, uint32_t scope )
{
    if ( property->space == VALUE_UNIT || property->space == VALUE_BASIS ) return true;   // units are checked with §3.5
    if ( property->space == VALUE_STATE ) return true;           // tryBindFsm has found it
    if ( property->space == VALUE_AXES ) return tryCheckAxesCode( l, unit, value );
    if ( property->space == VALUE_BODY || property->space == VALUE_RATIOS || property->space == VALUE_BLOCK )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, value ), "'%s' takes a block, so its element is written in block form (§4.5)", property->name );
    }
    if ( property->labels != NULL )
    {
        // A label is looked up among the property's own labels, never as a name (D124).
        uint32_t    length = 0;
        const char *label  = Loader_kind( l, unit, value ) == NODE_NAME ? Loader_text( l, unit, Loader_node( l, unit, value )->token, &length ) : NULL;
        if ( label == NULL || !PropertyInfo_hasLabel( property, label, length ) )
        {
            if ( property->space == VALUE_EXPRESSION ) return tryResolveExpression( l, unit, value, scope );
            char choices[96];
            snprintf( choices, sizeof( choices ), "%s", property->labels );
            for ( char *space = strchr( choices, ' ' ) ; space != NULL ; space = strchr( space + 1, ' ' ) ) *space = '/';
            return Loader_failAt( l, unit, Loader_at( l, unit, value ), "'%s' takes one of the labels %s (§4)", property->name, choices );
        }
        return true;
    }
    return tryResolveExpression( l, unit, value, scope );
}

// `in name: grid, edges: e;` or `out name: grid;` in a map (§4.6): the grid is
// an expression, and the per-axis `edges:` a label.
static bool tryResolveAxis( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope )
{
    uint32_t items = Loader_next( l, unit, Loader_child( l, unit, statement ) );
    for ( uint32_t item = Loader_child( l, unit, items ) ; item != 0 ; item = Loader_next( l, unit, item ) )
    {
        if ( Loader_kind( l, unit, item ) != NODE_PROPERTY )
        {
            if ( !tryResolveExpression( l, unit, item, scope ) ) return false;
            continue;
        }
        uint32_t itemValue = Loader_next( l, unit, Loader_child( l, unit, item ) );
        if ( !tryResolvePropertyValue( l, unit, itemValue, Loader_info( l, unit, item )->property, scope ) ) return false;
    }
    return true;
}

// The value of an element statement: what follows the head.
static bool tryResolveElementValue( Loader *l, uint32_t unit, uint32_t value, uint32_t scope )
{
    uint32_t head = Loader_child( l, unit, value );
    uint32_t rest = Loader_next( l, unit, head );
    if ( Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK ) return tryResolveBlock( l, unit, rest, scope );

    for ( uint32_t item = rest ; item != 0 ; item = Loader_next( l, unit, item ) )
    {
        if ( Loader_kind( l, unit, item ) != NODE_PROPERTY )                 // a positional point (D209)
        {
            if ( !tryResolveExpression( l, unit, item, scope ) ) return false;
            continue;
        }
        uint32_t itemValue = Loader_next( l, unit, Loader_child( l, unit, item ) );
        if ( !tryResolvePropertyValue( l, unit, itemValue, Loader_info( l, unit, item )->property, scope ) ) return false;
    }
    return true;
}

// What a symbol is, for a message about a slot or a path: "a value", "a body".
static const char *SymbolKind_describe( SymbolKind kind )
{
    switch ( kind )
    {
    case SYM_VALUE:         return "a value";
    case SYM_DEFINITION:    return "a definition";
    case SYM_INSTANCE:      return "an instance";
    case SYM_BODY:          return "a body";
    case SYM_SYSTEM:        return "a system";
    case SYM_OPEN:          return "an open signal";
    case SYM_BUILTIN_VALUE: return "a built-in value";
    default:                return "a name";
    }
}

// A path into nested systems, `a.b.x` (D181, D182). Every segment but the last
// must name a system, the first by lookup from `scope` and each later one
// among the names its system declares. Each system segment is marked as a
// reference. Sets `holder` to the scope of the last system, and `last` to the
// last segment's NAME node. When the first segment is not a system, sets
// `isSystemPath` to false and reports nothing: the caller decides what that
// path means. Returns false only on an error inside a system path.
static bool tryWalkSystemPath( Loader *l, uint32_t unit, uint32_t path, uint32_t scope, uint32_t *holder, uint32_t *last, bool *isSystemPath )
{
    Model   *m    = l->model;
    uint32_t base = Loader_child( l, unit, path );
    uint32_t name = Loader_next( l, unit, base );
    *isSystemPath = false;

    uint32_t outer = 0;
    if ( Loader_kind( l, unit, base ) == NODE_ACCESS )
    {
        uint32_t inner = 0;
        if ( !tryWalkSystemPath( l, unit, base, scope, &outer, &inner, isSystemPath ) ) return false;
        if ( !*isSystemPath ) return true;

        // The segment before this one must itself be a system of `outer`.
        uint32_t    token = Loader_node( l, unit, inner )->token;
        uint32_t    length;
        const char *text  = Loader_text( l, unit, token, &length );
        uint32_t    found = Model_findInScope( m, outer, text, length, SPACE_USER );
        const Symbol *owner = &m->symbols[ m->scopes[ outer ].owner ];
        if ( found == 0 )
        {
            return Loader_failAt( l, unit, token, "the system '%.*s' declares no '%.*s' (D181, D182)",
                                  (int)owner->length, owner->name, (int)length, text );
        }
        if ( m->symbols[ found ].kind != SYM_SYSTEM )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is %s of the system '%.*s'; a path goes on only through nested systems, "
                                                  "and ports are not implemented yet (D181, D182)", (int)length, text,
                                  SymbolKind_describe( m->symbols[ found ].kind ), (int)owner->length, owner->name );
        }
        NodeInfo *info = Loader_info( l, unit, inner );
        info->role   = ROLE_REFERENCE;
        info->symbol = found;
        *holder = m->symbols[ found ].ownScope;
        *last   = name;
        return true;
    }

    if ( Loader_kind( l, unit, base ) != NODE_NAME ) return true;
    uint32_t    token  = Loader_node( l, unit, base )->token;
    uint32_t    length;
    const char *text   = Loader_text( l, unit, token, &length );
    uint32_t    symbol = Model_lookup( m, scope, text, length, SPACE_USER );
    if ( symbol == 0 || m->symbols[ symbol ].kind != SYM_SYSTEM ) return true;

    NodeInfo *info = Loader_info( l, unit, base );
    info->role   = ROLE_REFERENCE;
    info->symbol = symbol;
    *holder       = m->symbols[ symbol ].ownScope;
    *last         = name;
    *isSystemPath = true;
    return true;
}

// The connector a slot path names: one declared in a nested system (D181).
static bool tryResolveSlotPath( Loader *l, uint32_t unit, uint32_t path, uint32_t scope, uint32_t *symbol )
{
    Model   *m      = l->model;
    uint32_t holder = 0;
    uint32_t last   = 0;
    bool     isPath = false;
    if ( !tryWalkSystemPath( l, unit, path, scope, &holder, &last, &isPath ) ) return false;

    uint32_t first = path;
    while ( Loader_kind( l, unit, first ) == NODE_ACCESS ) first = Loader_child( l, unit, first );
    if ( !isPath )
    {
        uint32_t    token = Loader_at( l, unit, first );
        uint32_t    length;
        const char *text  = Loader_text( l, unit, token, &length );
        uint32_t    found = Model_lookup( m, scope, text, length, SPACE_USER );
        if ( found == 0 ) return Loader_failAt( l, unit, token, "unknown name '%.*s' (§3.2)", (int)length, text );
        if ( m->symbols[ found ].kind == SYM_BODY )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is a body, and no path reaches into a body; "
                                                  "a connector is declared in the system (D181, D183)", (int)length, text );
        }
        return Loader_failAt( l, unit, token, "'%.*s' is %s, not a nested system; a slot path names a connector "
                                              "of a nested system, as in <corner.jUBJ> (D181)",
                              (int)length, text, SymbolKind_describe( m->symbols[ found ].kind ) );
    }

    uint32_t      token = Loader_node( l, unit, last )->token;
    uint32_t      length;
    const char   *text  = Loader_text( l, unit, token, &length );
    uint32_t      found = Model_findInScope( m, holder, text, length, SPACE_USER );
    const Symbol *owner = &m->symbols[ m->scopes[ holder ].owner ];
    if ( found == 0 )
    {
        return Loader_failAt( l, unit, token, "the system '%.*s' declares no connector '%.*s' (D181)",
                              (int)owner->length, owner->name, (int)length, text );
    }
    if ( m->symbols[ found ].kind == SYM_DEFINITION )
    {
        return Loader_failAt( l, unit, token, "'%.*s' is a definition; declare an instance of it and wire that (D175)", (int)length, text );
    }
    if ( m->symbols[ found ].kind != SYM_INSTANCE )
    {
        return Loader_failAt( l, unit, token, "'%.*s' is %s of the system '%.*s', not a connector (§3.7, D181)", (int)length, text,
                              SymbolKind_describe( m->symbols[ found ].kind ), (int)owner->length, owner->name );
    }
    *symbol = found;
    return true;
}

// What a connector slot names (§3.7, D170, D175, D181): a connector instance
// declared in this system, a path to one in a nested system, or a built-in
// connector type written directly, which is a fresh instance at each use.
static bool tryResolveSlot( Loader *l, uint32_t unit, uint32_t slot, uint32_t scope )
{
    Model   *m         = l->model;
    uint32_t connector = Loader_child( l, unit, slot );
    uint32_t symbol    = 0;

    switch ( Loader_kind( l, unit, connector ) )
    {
    case NODE_ACCESS:
        if ( !tryResolveSlotPath( l, unit, connector, scope, &symbol ) ) return false;
        break;

    case NODE_NAME:
    {
        uint32_t    token   = Loader_node( l, unit, connector )->token;
        uint32_t    length;
        const char *name    = Loader_text( l, unit, token, &length );
        uint32_t    user    = Model_lookup( m, scope, name, length, SPACE_USER );
        uint32_t    builtin = Model_findInScope( m, SCOPE_INDEX_BUILTIN, name, length, SYM_BIT( SYM_BUILTIN_TYPE ) );
        if ( builtin != 0 && m->symbols[ builtin ].type->endpointCount == 0 ) builtin = 0;

        if ( user != 0 && builtin != 0 )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is both a declared %s and a built-in connector type, "
                                                  "so the slot can't tell which is meant (D175)", (int)length, name,
                                  m->symbols[ user ].kind == SYM_INSTANCE ? "instance" : "name" );
        }
        if ( user != 0 )
        {
            SymbolKind kind = m->symbols[ user ].kind;
            if ( kind == SYM_DEFINITION )
            {
                return Loader_failAt( l, unit, token, "'%.*s' is a definition; declare an instance of it and wire that (D175)",
                                      (int)length, name );
            }
            if ( kind != SYM_INSTANCE )
            {
                return Loader_failAt( l, unit, token, "'%.*s' is %s; a slot holds a declared connector instance "
                                                      "or a built-in connector type (§3.7, D170)",
                                      (int)length, name, SymbolKind_describe( kind ) );
            }
            symbol = user;
        }
        else if ( builtin != 0 )
        {
            symbol = builtin;
        }
        else
        {
            return Loader_failAt( l, unit, token, "'%.*s' is neither a declared connector nor a built-in connector type (§3.7, D170)",
                                  (int)length, name );
        }
        break;
    }

    default:
        return Loader_failAt( l, unit, Loader_at( l, unit, connector ), "not implemented yet: an indexed connector" );
    }

    NodeInfo *info = Loader_info( l, unit, connector );
    info->role   = ROLE_CONNECTOR;
    info->symbol = symbol;
    return true;
}

// An endpoint is a body, `world` or a port in scope, or a path to a body of a
// nested system (D182). A path through nested systems is marked on its
// ACCESS node, with what it reaches; any other path resolves its first name
// only, and the assembly stage reports it as a port.
static bool tryResolveEndpoint( Loader *l, uint32_t unit, uint32_t endpoint, uint32_t scope )
{
    Model *m = l->model;
    if ( Loader_kind( l, unit, endpoint ) == NODE_NAME )
    {
        uint32_t    token  = Loader_node( l, unit, endpoint )->token;
        uint32_t    length;
        const char *name   = Loader_text( l, unit, token, &length );
        uint32_t    symbol = Model_lookup( m, scope, name, length, SPACE_EXPRESSION );
        if ( symbol != 0 && m->symbols[ symbol ].kind == SYM_SYSTEM )
        {
            return Loader_failAt( l, unit, token, "'%.*s' is a nested system, not a body; name one of its bodies by path, "
                                                  "as in %.*s.bUCA (D182)", (int)length, name, (int)length, name );
        }
        return tryResolveName( l, unit, endpoint, scope );
    }
    if ( Loader_kind( l, unit, endpoint ) != NODE_ACCESS ) return tryResolveExpression( l, unit, endpoint, scope );

    uint32_t holder = 0;
    uint32_t last   = 0;
    bool     isPath = false;
    if ( !tryWalkSystemPath( l, unit, endpoint, scope, &holder, &last, &isPath ) ) return false;
    if ( !isPath ) return tryResolveExpression( l, unit, endpoint, scope );

    uint32_t      token = Loader_node( l, unit, last )->token;
    uint32_t      length;
    const char   *text  = Loader_text( l, unit, token, &length );
    uint32_t      found = Model_findInScope( m, holder, text, length, SPACE_USER );
    const Symbol *owner = &m->symbols[ m->scopes[ holder ].owner ];
    if ( found == 0 )
    {
        return Loader_failAt( l, unit, token, "the system '%.*s' declares no '%.*s' (D182)",
                              (int)owner->length, owner->name, (int)length, text );
    }
    if ( m->symbols[ found ].kind == SYM_SYSTEM )
    {
        return Loader_failAt( l, unit, token, "'%.*s' is a nested system, not a body; name one of its bodies by path (D182)",
                              (int)length, text );
    }

    NodeInfo *info = Loader_info( l, unit, endpoint );
    info->role   = ROLE_REFERENCE;
    info->symbol = found;
    return true;
}

// assembly: endpoint <connector> endpoint …
static bool tryResolveChain( Loader *l, uint32_t unit, uint32_t chain, uint32_t scope )
{
    uint32_t last = Loader_lastChild( l, unit, chain );
    if ( Loader_kind( l, unit, last ) == NODE_FOR )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, last ), "not implemented yet: a comprehension ('for')" );
    }

    for ( uint32_t c = Loader_child( l, unit, chain ) ; c != 0 ; c = Loader_next( l, unit, c ) )
    {
        bool resolved = Loader_kind( l, unit, c ) == NODE_SLOT ? tryResolveSlot( l, unit, c, scope )
                                                                : tryResolveEndpoint( l, unit, c, scope );
        if ( !resolved ) return false;
    }
    return true;
}

// `provides a, b;`: each must be a system of this namespace (D8).
static bool tryResolveProvides( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope )
{
    for ( uint32_t c = Loader_child( l, unit, statement ) ; c != 0 ; c = Loader_next( l, unit, c ) )
    {
        uint32_t    token = Loader_node( l, unit, c )->token;
        uint32_t    length;
        const char *name  = Loader_text( l, unit, token, &length );
        uint32_t    symbol = Model_findInScope( l->model, scope, name, length, SYM_BIT( SYM_SYSTEM ) );
        if ( symbol == 0 )
        {
            return Loader_failAt( l, unit, token, "this namespace has no system named '%.*s' to provide (D8)", (int)length, name );
        }
        l->model->symbols[ symbol ].provided = true;

        NodeInfo *info = Loader_info( l, unit, c );
        info->role   = ROLE_PUBLISHED;
        info->symbol = symbol;
    }
    return true;
}

// `use a.b.c;` must name a loaded namespace, or a system that a loaded
// namespace provides (D202). Its path is read from the top level: a
// dependency is by identity (D4–D6). Sets `scope` to the namespace the path's
// prefix reaches, and `last` to its last NAME node.
static bool tryWalkUsePath( Loader *l, uint32_t unit, uint32_t path, uint32_t use, uint32_t *scope, uint32_t *last )
{
    if ( Loader_kind( l, unit, path ) != NODE_ACCESS )
    {
        *scope = SCOPE_INDEX_TOP;
        *last  = path;
        return true;
    }

    uint32_t outer = 0;
    uint32_t inner = 0;
    if ( !tryWalkUsePath( l, unit, Loader_child( l, unit, path ), use, &outer, &inner ) ) return false;

    uint32_t    length;
    const char *text  = Loader_text( l, unit, Loader_node( l, unit, inner )->token, &length );
    uint32_t    found = Model_findInScope( l->model, outer, text, length, SYM_BIT( SYM_NAMESPACE ) );
    if ( found == 0 )
    {
        const Node *p = Loader_node( l, unit, path );
        const Unit *u = &l->model->units[ unit ];
        const Token *a = &u->tokens.data[ p->firstToken ];
        const Token *b = &u->tokens.data[ Loader_node( l, unit, inner )->token ];
        return Loader_failAt( l, unit, Loader_at( l, unit, use ), "'%.*s' is not loaded, so this 'use' can't be met (D202)",
                              (int)( b->offset + b->len - a->offset ), u->source.text + a->offset );
    }
    *scope = l->model->symbols[ found ].ownScope;
    *last  = Loader_next( l, unit, Loader_child( l, unit, path ) );
    return true;
}

static bool tryResolveUse( Loader *l, uint32_t unit, uint32_t use )
{
    Model      *m     = l->model;
    uint32_t    path  = Loader_child( l, unit, use );
    const Node *p     = Loader_node( l, unit, path );
    const Unit *u     = &m->units[ unit ];
    const Token *a    = &u->tokens.data[ p->firstToken ];
    const Token *b    = &u->tokens.data[ p->lastToken ];
    int          span = (int)( b->offset + b->len - a->offset );
    const char  *text = u->source.text + a->offset;

    uint32_t scope = 0;
    uint32_t last  = 0;
    if ( !tryWalkUsePath( l, unit, path, use, &scope, &last ) ) return false;

    uint32_t    length;
    const char *name  = Loader_text( l, unit, Loader_node( l, unit, last )->token, &length );
    uint32_t    found = Model_findInScope( m, scope, name, length, SYM_BIT( SYM_NAMESPACE ) | SYM_BIT( SYM_SYSTEM ) );
    if ( found != 0 && m->symbols[ found ].kind == SYM_SYSTEM && !m->symbols[ found ].provided )
    {
        if ( scope == SCOPE_INDEX_TOP ) found = 0;               // the top level provides nothing (D13)
        else
        {
            const Symbol *owner = &m->symbols[ m->scopes[ scope ].owner ];
            return Loader_failAt( l, unit, Loader_at( l, unit, use ), "'%.*s' is not loaded: the system '%.*s' is private to the "
                                                                      "namespace '%.*s', which does not provide it (D8, D202)",
                                  span, text, (int)length, name, (int)owner->length, owner->name );
        }
    }
    if ( found == 0 )
    {
        return Loader_failAt( l, unit, Loader_at( l, unit, use ), "'%.*s' is not loaded, so this 'use' can't be met (D202)", span, text );
    }

    NodeInfo *info = Loader_info( l, unit, path );
    info->role   = ROLE_DEPENDENCY;
    info->symbol = found;
    return true;
}

// Every `use`, after every `provides` is known, in every text (§3.1).
static bool tryResolveUses( Loader *l, uint32_t unit, uint32_t block )
{
    for ( uint32_t s = Loader_child( l, unit, block ) ; s != 0 ; s = Loader_next( l, unit, s ) )
    {
        NodeKind kind = Loader_kind( l, unit, s );
        if ( kind == NODE_USE && !tryResolveUse( l, unit, s ) ) return false;
        if ( kind == NODE_NAMESPACE )
        {
            uint32_t first = Loader_child( l, unit, s );
            uint32_t inner = Loader_kind( l, unit, first ) == NODE_BLOCK ? first : Loader_next( l, unit, first );
            if ( !tryResolveUses( l, unit, inner ) ) return false;
        }
    }
    return true;
}

// `target <- source;`. A label resolves only against an expected discrete
// type (§3.8), so the name of a gear bound into a transmission's `gear` is
// read as that label, and only another name as a signal. A friction device's
// command and an fsm's `bool` input take `true` and `false` the same way (D230, D234).
static bool tryResolveDrive( Loader *l, uint32_t unit, uint32_t target, uint32_t source, uint32_t scope )
{
    if ( !tryResolveExpression( l, unit, target, scope ) ) return false;

    uint32_t        component = 0;
    const PortInfo *port      = Model_findPort( l->model, unit, target, &component );
    if ( port != NULL && port->kind == PORT_GEAR && Loader_kind( l, unit, source ) == NODE_NAME )
    {
        uint32_t token = Loader_node( l, unit, source )->token;
        if ( Loader_tokenIs( l, unit, token, "N" ) || Model_findRatio( l->model, component, unit, token ) != 0 )
        {
            Loader_info( l, unit, source )->role = ROLE_LABEL;
            return true;
        }
    }
    if ( port != NULL && ( port->kind == PORT_COMMAND || port->kind == PORT_BOOL ) && Loader_isBoolLabel( l, unit, source ) )
    {
        Loader_info( l, unit, source )->role = ROLE_LABEL;
        return true;
    }
    return tryResolveExpression( l, unit, source, scope );
}

static bool tryResolveStatement( Loader *l, uint32_t unit, uint32_t statement, uint32_t scope )
{
    const NodeInfo *info  = Loader_info( l, unit, statement );
    uint32_t        first = Loader_child( l, unit, statement );
    uint32_t        second = first != 0 ? Loader_next( l, unit, first ) : 0;

    switch ( Loader_kind( l, unit, statement ) )
    {
    case NODE_NAMESPACE:
    {
        bool     named = Loader_kind( l, unit, first ) != NODE_BLOCK;
        uint32_t inner = named ? l->model->symbols[ info->symbol ].ownScope : scope;
        return tryResolveBlock( l, unit, named ? second : first, inner );
    }

    case NODE_SYSTEM:
        return tryResolveBlock( l, unit, second, l->model->symbols[ info->symbol ].ownScope );

    case NODE_SIMULATION:
        return tryResolveBlock( l, unit, first, l->model->simulationScope );

    case NODE_SCOPE:
    {
        uint32_t inner = info->role == ROLE_BODY ? l->model->symbols[ info->symbol ].ownScope : scope;
        return tryResolveBlock( l, unit, second, inner );
    }

    case NODE_PROVIDES:
        return tryResolveProvides( l, unit, statement, scope );

    case NODE_DEFINITION:
        if ( info->role == ROLE_VALUE )
        {
            uint32_t expression = Loader_child( l, unit, second );
            uint32_t item       = Loader_next( l, unit, expression );   // its `default:`, or 0
            if ( !tryResolveExpression( l, unit, expression, scope ) ) return false;
            return item == 0 || tryResolveExpression( l, unit, Loader_next( l, unit, Loader_child( l, unit, item ) ), scope );
        }
        return tryResolveElementValue( l, unit, second, scope );

    case NODE_DECLARATION:
        if ( info->role == ROLE_OPEN || info->role == ROLE_PORT ) return true;
        if ( info->role == ROLE_SETTING )                        // a state's value for an output (§4.7)
        {
            uint32_t item = Loader_child( l, unit, second );
            return Loader_info( l, unit, item )->role == ROLE_LABEL || tryResolveExpression( l, unit, item, scope );
        }
        if ( info->role == ROLE_PROPERTY && info->property->space == VALUE_BODY )
        {
            return tryResolveBlock( l, unit, second, l->model->symbols[ info->symbol ].ownScope );
        }
        if ( info->role == ROLE_PROPERTY && info->property->space == VALUE_BLOCK ) return tryResolveBlock( l, unit, second, scope );
        if ( info->role == ROLE_PROPERTY && info->property->space == VALUE_RATIOS )
        {
            for ( uint32_t gear = Loader_child( l, unit, second ) ; gear != 0 ; gear = Loader_next( l, unit, gear ) )
            {
                uint32_t items = Loader_next( l, unit, Loader_child( l, unit, gear ) );
                if ( !tryResolveExpression( l, unit, Loader_child( l, unit, items ), scope ) ) return false;
            }
            return true;
        }
        if ( info->role == ROLE_PROPERTY )
        {
            for ( uint32_t item = Loader_child( l, unit, second ) ; item != 0 ; item = Loader_next( l, unit, item ) )
            {
                if ( !tryResolvePropertyValue( l, unit, item, info->property, scope ) ) return false;
            }
            return true;
        }
        return tryResolveElementValue( l, unit, second, scope );

    case NODE_DRIVE:
        return tryResolveDrive( l, unit, first, second, scope );

    case NODE_REFERENCE:
        return info->role == ROLE_PORT || tryResolveExpression( l, unit, first, scope );

    case NODE_CHAIN:
        return tryResolveChain( l, unit, statement, scope );

    case NODE_AXIS:
        return tryResolveAxis( l, unit, statement, scope );

    default:
        return true;                                             // `use` is checked once every `provides` is known
    }
}

static bool tryResolveBlock( Loader *l, uint32_t unit, uint32_t block, uint32_t scope )
{
    for ( uint32_t s = Loader_child( l, unit, block ) ; s != 0 ; s = Loader_next( l, unit, s ) )
    {
        if ( !tryResolveStatement( l, unit, s, scope ) ) return false;
    }
    return true;
}

static bool tryResolve( Loader *l )
{
    for ( uint32_t unit = 0 ; unit < l->model->unitCount ; unit++ )
    {
        if ( !tryResolveBlock( l, unit, 0, SCOPE_INDEX_TOP ) ) return false;
    }
    for ( uint32_t unit = 0 ; unit < l->model->unitCount ; unit++ )
    {
        if ( !tryResolveUses( l, unit, 0 ) ) return false;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Pass 5: required properties (§4, D161)
//////////////////////////////////////////////////////////////////////////////

// Which of an element's properties are set, by index.
struct SetProperties
{
    bool set[ CATALOG_MAX_PROPERTIES ];
};

// A node that binds a property of `element` marks it as set.
static void Loader_markProperty( Loader *l, uint32_t unit, uint32_t node, const ElementInfo *element, SetProperties *set )
{
    const NodeInfo *info = Loader_info( l, unit, node );
    if ( info->role != ROLE_PROPERTY || info->property == NULL ) return;

    const PropertyInfo *first = element->properties;
    if ( info->property >= first && info->property < first + element->propertyCount ) set->set[ info->property - first ] = true;
}

// The `key: value;` statements of a block, looking into its sections, which
// are not scopes (D22).
static void Loader_markBlock( Loader *l, uint32_t unit, uint32_t block, const ElementInfo *element, SetProperties *set )
{
    for ( uint32_t s = Loader_child( l, unit, block ) ; s != 0 ; s = Loader_next( l, unit, s ) )
    {
        if ( Loader_kind( l, unit, s ) == NODE_SCOPE && Loader_info( l, unit, s )->role == ROLE_SECTION )
        {
            Loader_markBlock( l, unit, Loader_next( l, unit, Loader_child( l, unit, s ) ), element, set );
            continue;
        }
        Loader_markProperty( l, unit, s, element, set );
    }
}

// What follows an element's head: a typed block, or `name: value` items.
static void Loader_markValue( Loader *l, uint32_t unit, uint32_t value, const ElementInfo *element, SetProperties *set )
{
    uint32_t rest = Loader_next( l, unit, Loader_child( l, unit, value ) );
    if ( Loader_kind( l, unit, value ) == NODE_TYPED_BLOCK )
    {
        Loader_markBlock( l, unit, rest, element, set );
        return;
    }
    for ( uint32_t item = rest ; item != 0 ; item = Loader_next( l, unit, item ) )
    {
        // Positional points stand in for the property they replace (D209).
        if ( Loader_kind( l, unit, item ) != NODE_PROPERTY && element->positionalReplaces != NULL )
        {
            const char         *name     = element->positionalReplaces;
            const PropertyInfo *replaced = ElementInfo_findProperty( element, name, (uint32_t)strlen( name ) );
            set->set[ replaced - element->properties ] = true;
            continue;
        }
        Loader_markProperty( l, unit, item, element, set );
    }
}

// Every required property that `mode` answers for must be set: a definition
// answers for its law, an instance of a definition for its placement, and
// anything else for all of them (D152).
static bool tryCheckRequired( Loader *l, uint32_t symbol, const ElementInfo *element, BindMode mode, const SetProperties *set )
{
    const Symbol *s = &l->model->symbols[ symbol ];
    for ( uint32_t i = 0 ; i < element->propertyCount ; i++ )
    {
        const PropertyInfo *property = &element->properties[i];
        if ( property->requirement != REQ_REQUIRED || set->set[i] ) continue;
        if ( mode == BIND_DEFINITION    && !property->law ) continue;
        if ( mode == BIND_OF_DEFINITION &&  property->law ) continue;

        const char *alternative = element->positionalReplaces;
        if ( alternative != NULL && strcmp( alternative, property->name ) == 0 )
        {
            return Loader_failAt( l, s->unit, s->token, "'%.*s' needs '%s:' or %u positional points (§4.3, D209)",
                                  (int)s->length, s->name, property->name, element->positionalPoints );
        }
        return Loader_failAt( l, s->unit, s->token, "'%.*s' is missing the required property '%s' (§4)",
                              (int)s->length, s->name, property->name );
    }
    return true;
}

// Each system, body, definition and instance, in the order they were declared.
static bool tryRequire( Loader *l )
{
    Model *m = l->model;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        SymbolKind kind = m->symbols[ s ].kind;
        if ( kind != SYM_SYSTEM && kind != SYM_BODY && kind != SYM_DEFINITION && kind != SYM_INSTANCE ) continue;

        uint32_t      unit  = m->symbols[ s ].unit;
        uint32_t      first = Loader_child( l, unit, m->symbols[ s ].node );    // the name or the key
        uint32_t      rest  = Loader_next( l, unit, first );                    // the block or the value
        SetProperties set   = {};

        switch ( kind )
        {
        case SYM_SYSTEM:
            Loader_markBlock( l, unit, rest, &Catalog_system, &set );
            if ( !tryCheckRequired( l, s, &Catalog_system, BIND_ANY, &set ) ) return false;
            break;

        case SYM_BODY:
            Loader_markBlock( l, unit, rest, &Catalog_body, &set );
            if ( !tryCheckRequired( l, s, &Catalog_body, BIND_ANY, &set ) ) return false;
            break;

        case SYM_DEFINITION:
        {
            // A refinement has whatever its bases set (D200).
            uint32_t steps = 0;
            for ( uint32_t d = s ; d != 0 && steps <= m->symbolCount ; d = m->symbols[ d ].base, steps++ )
            {
                uint32_t dUnit = m->symbols[ d ].unit;
                uint32_t dRest = Loader_next( l, dUnit, Loader_child( l, dUnit, m->symbols[ d ].node ) );
                Loader_markValue( l, dUnit, dRest, m->symbols[ s ].type, &set );
            }
            if ( !tryCheckRequired( l, s, m->symbols[ s ].type, BIND_DEFINITION, &set ) ) return false;
            break;
        }

        default:                                                 // an instance
        {
            uint32_t head = Loader_child( l, unit, rest );
            uint32_t type = Loader_info( l, unit, head )->symbol;
            BindMode mode = m->symbols[ type ].kind == SYM_DEFINITION ? BIND_OF_DEFINITION : BIND_ANY;
            Loader_markValue( l, unit, rest, m->symbols[ s ].type, &set );
            if ( !tryCheckRequired( l, s, m->symbols[ s ].type, mode, &set ) ) return false;
            break;
        }
        }
    }

    // A model states its gravity, even with no bodies (D184). A library text,
    // with no root system, is not a model.
    if ( m->rootSystem != 0 && m->gravityNode == 0 )
    {
        const Symbol *root = &m->symbols[ m->rootSystem ];
        return Loader_failAt( l, root->unit, root->token, "the model states no 'gravity:'; state it once at the top level, "
                                                          "as in 'gravity: [0, 0, -9.81] m/s2;' (D184)" );
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Public API
//////////////////////////////////////////////////////////////////////////////

// Make the model's two standing scopes, and enter the built-ins.
static void Model_init( Model *m, Unit *units, uint32_t unitCount )
{
    m->units     = units;
    m->unitCount = unitCount;

    m->symbolCapacity = 256;
    m->symbolCount    = 1;                                       // symbols[0] is "none"
    m->symbols        = (Symbol *)calloc( m->symbolCapacity, sizeof( Symbol ) );
    m->scopeCapacity  = 64;
    m->scopeCount     = 1;                                       // scopes[0] is "none"
    m->scopes         = (Scope *)calloc( m->scopeCapacity, sizeof( Scope ) );
    if ( m->symbols == NULL || m->scopes == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }

    m->rootSystem     = 0;
    m->gravityNode    = 0;
    m->simulationUnit = 0;
    m->simulationNode = 0;
    m->simulationScope = 0;
    m->links          = NULL;
    m->linkCount      = 0;

    Model_addScope( m, SCOPE_BUILTIN, 0, 0, NULL );              // SCOPE_INDEX_BUILTIN
    Model_addScope( m, SCOPE_TOP, SCOPE_INDEX_BUILTIN, 0, &Catalog_topLevel );   // SCOPE_INDEX_TOP

    for ( uint32_t i = 0 ; i < Catalog_builtinValueCount ; i++ )
    {
        const char *name = Catalog_builtinValues[i].name;
        Model_addSymbol( m, SYM_BUILTIN_VALUE, name, (uint32_t)strlen( name ), 0, 0, 0, SCOPE_INDEX_BUILTIN );
    }
    for ( uint32_t i = 0 ; i < Catalog_builtinFunctionCount ; i++ )
    {
        const char *name = Catalog_builtinFunctions[i];
        Model_addSymbol( m, SYM_BUILTIN_FUNCTION, name, (uint32_t)strlen( name ), 0, 0, 0, SCOPE_INDEX_BUILTIN );
    }
    for ( uint32_t i = 0 ; i < Catalog_typeCount ; i++ )
    {
        const char *name   = Catalog_types[i]->name;
        uint32_t    symbol = Model_addSymbol( m, SYM_BUILTIN_TYPE, name, (uint32_t)strlen( name ), 0, 0, 0, SCOPE_INDEX_BUILTIN );
        m->symbols[ symbol ].type = Catalog_types[i];
    }

    for ( uint32_t u = 0 ; u < unitCount ; u++ )
    {
        units[u].values = NULL;
        units[u].info   = (NodeInfo *)calloc( units[u].ast.count, sizeof( NodeInfo ) );
        if ( units[u].info == NULL )
        {
            fprintf( stderr, "ombdc: out of memory\n" );
            exit( 1 );
        }
    }
}

bool tryLoadModel( Unit *units, uint32_t unitCount, Model *model, LoadError *error )
{
    Model_init( model, units, unitCount );

    Loader loader;
    loader.model         = model;
    loader.error         = error;
    loader.classifyState = NULL;

    if ( !tryMerge( &loader ) || !tryDeclare( &loader ) || !tryClassify( &loader ) || !tryResolve( &loader )
         || !tryRequire( &loader ) )
    {
        Model_free( model );
        return false;
    }
    return true;
}

void Model_free( Model *model )
{
    for ( uint32_t u = 0 ; u < model->unitCount ; u++ )
    {
        free( model->units[u].info );
        free( model->units[u].values );
        model->units[u].info   = NULL;
        model->units[u].values = NULL;
    }
    for ( uint32_t s = 1 ; s < model->symbolCount ; s++ )
    {
        const ElementInfo *type = model->symbols[ s ].type;
        bool               own  = model->symbols[ s ].kind == SYM_INSTANCE && type != NULL && ElementInfo_isController( type );
        if ( own && type != &Catalog_fsm && type != &Catalog_shiftLogic && type != &Catalog_pid ) free( (void *)type );  // made by Loader_setPorts

        uint32_t body = model->symbols[ s ].caseBody;
        if ( body != 0 ) free( (void *)model->symbols[ body ].name );   // made by tryDeclareCase
    }
    free( model->symbols );
    free( model->scopes );
    free( model->links );
    model->symbols     = NULL;
    model->scopes      = NULL;
    model->links       = NULL;
    model->symbolCount = 0;
    model->scopeCount  = 0;
    model->linkCount   = 0;
}

const PortInfo *Model_findPort( const Model *model, uint32_t unit, uint32_t access, uint32_t *component )
{
    const Unit *u = &model->units[ unit ];
    const Node *n = &u->ast.nodes[ access ];
    if ( n->kind != NODE_ACCESS ) return NULL;

    uint32_t        base = n->child;
    const NodeInfo *info = &u->info[ base ];
    if ( u->ast.nodes[ base ].kind != NODE_NAME || info->role != ROLE_REFERENCE ) return NULL;
    const Symbol *s = &model->symbols[ info->symbol ];
    if ( s->kind != SYM_INSTANCE || s->type == NULL ) return NULL;

    const Token *name = &u->tokens.data[ u->ast.nodes[ u->ast.nodes[ base ].next ].token ];
    *component = info->symbol;
    return ElementInfo_findPort( s->type, u->source.text + name->offset, name->len );
}

bool Model_isContinuous( const Model *model, uint32_t controller )
{
    const Unit  *u     = &model->units[ model->symbols[ controller ].unit ];
    uint32_t     value = Model_propertyValue( model, model->symbols[ controller ].unit, Model_findProperty( model, controller, "update" ) );
    const Node  *n     = &u->ast.nodes[ value ];
    const Token *t     = &u->tokens.data[ n->token ];
    return n->kind == NODE_NAME && t->len == 10 && memcmp( u->source.text + t->offset, "continuous", 10 ) == 0;
}

uint32_t Model_findDriver( const Model *model, uint32_t symbol, const PortInfo *port, uint32_t *unit )
{
    for ( uint32_t u = 0 ; u < model->unitCount ; u++ )
    {
        const Unit *text = &model->units[u];
        for ( uint32_t i = 0 ; i < text->ast.count ; i++ )
        {
            if ( text->ast.nodes[i].kind != NODE_DRIVE ) continue;
            uint32_t target = text->ast.nodes[i].child;
            uint32_t found  = 0;
            if ( port != NULL )
            {
                if ( Model_findPort( model, u, target, &found ) != port || found != symbol ) continue;
            }
            else if ( text->ast.nodes[ target ].kind != NODE_NAME || text->info[ target ].symbol != symbol ) continue;
            *unit = u;
            return i;
        }
    }
    return 0;
}

uint32_t Model_findProperty( const Model *model, uint32_t element, const char *name )
{
    const Symbol *s     = &model->symbols[ element ];
    const Unit   *u     = &model->units[ s->unit ];
    const Node   *nodes = u->ast.nodes;
    uint32_t      value = nodes[ nodes[ s->node ].child ].next;
    uint32_t      rest  = nodes[ nodes[ value ].child ].next;            // a typed block's block, or the items after the head
    uint32_t      first = nodes[ value ].kind == NODE_BLOCK ? nodes[ value ].child    // a body's
                        : nodes[ value ].kind == NODE_TYPED_BLOCK ? nodes[ rest ].child : rest;
    for ( uint32_t p = first ; p != 0 ; p = nodes[ p ].next )
    {
        const NodeInfo *info = &u->info[ p ];
        if ( info->role == ROLE_PROPERTY && strcmp( info->property->name, name ) == 0 ) return p;
    }
    return 0;
}

uint32_t Model_propertyValue( const Model *model, uint32_t unit, uint32_t property )
{
    const Node *nodes = model->units[ unit ].ast.nodes;
    uint32_t    value = nodes[ nodes[ property ].child ].next;
    return nodes[ value ].kind == NODE_ITEMS ? nodes[ value ].child : value;
}

bool Model_hasPort( const Model *model, uint32_t component, const PortInfo *port )
{
    return port->property == NULL || Model_findProperty( model, component, port->property ) != 0;
}

uint32_t Model_findRatio( const Model *model, uint32_t component, uint32_t unit, uint32_t token )
{
    const Symbol *s      = &model->symbols[ component ];
    const Node   *nodes  = model->units[ s->unit ].ast.nodes;
    uint32_t      ratios = Model_findProperty( model, component, "ratios" );
    if ( ratios == 0 ) return 0;
    for ( uint32_t gear = nodes[ nodes[ nodes[ ratios ].child ].next ].child ; gear != 0 ; gear = nodes[ gear ].next )
    {
        if ( Model_sameLabel( model, s->unit, nodes[ nodes[ gear ].child ].token, unit, token ) ) return gear;
    }
    return 0;
}

uint32_t Model_findGear( const Model *model, uint32_t component, uint32_t number )
{
    const Symbol *s      = &model->symbols[ component ];
    const Unit   *u      = &model->units[ s->unit ];
    const Node   *nodes  = u->ast.nodes;
    uint32_t      ratios = Model_findProperty( model, component, "ratios" );
    if ( ratios == 0 ) return 0;
    for ( uint32_t gear = nodes[ nodes[ nodes[ ratios ].child ].next ].child ; gear != 0 ; gear = nodes[ gear ].next )
    {
        const Token *t = &u->tokens.data[ nodes[ nodes[ gear ].child ].token ];
        if ( t->kind == TOK_NUMBER && strtoul( u->source.text + t->offset, NULL, 10 ) == number ) return gear;
    }
    return 0;
}

uint32_t Model_findFsmBlock( const Model *model, uint32_t component, const char *name )
{
    const Symbol *s     = &model->symbols[ component ];
    const Unit   *u     = &model->units[ s->unit ];
    const Node   *nodes = u->ast.nodes;
    uint32_t      value = nodes[ nodes[ s->node ].child ].next;
    if ( nodes[ value ].kind != NODE_TYPED_BLOCK ) return 0;

    for ( uint32_t e = nodes[ nodes[ nodes[ value ].child ].next ].child ; e != 0 ; e = nodes[ e ].next )
    {
        if ( nodes[ e ].kind != NODE_SCOPE ) continue;
        const Token *t = &u->tokens.data[ nodes[ nodes[ e ].child ].token ];
        if ( t->len == strlen( name ) && memcmp( u->source.text + t->offset, name, t->len ) == 0 ) return nodes[ nodes[ e ].child ].next;
    }
    return 0;
}

uint32_t Model_findState( const Model *model, uint32_t component, uint32_t token )
{
    const Unit  *u      = &model->units[ model->symbols[ component ].unit ];
    const Node  *nodes  = u->ast.nodes;
    const Token *wanted = &u->tokens.data[ token ];
    uint32_t     block  = Model_findFsmBlock( model, component, "states" );
    for ( uint32_t state = block != 0 ? nodes[ block ].child : 0 ; state != 0 ; state = nodes[ state ].next )
    {
        const Token *t = &u->tokens.data[ nodes[ nodes[ state ].child ].token ];
        if ( t->len == wanted->len && memcmp( u->source.text + t->offset, u->source.text + wanted->offset, t->len ) == 0 ) return state;
    }
    return 0;
}

void LoadError_print( const Unit *units, const LoadError *error )
{
    fprintf( stderr, "%s:%u:%u: error: %s\n", units[ error->unit ].source.path, error->line, error->col, error->message );
}

//////////////////////////////////////////////////////////////////////////////
// The dump
//////////////////////////////////////////////////////////////////////////////

static const char *symbolKindNames[] =
{
    "NONE", "BUILTIN_VALUE", "BUILTIN_FUNCTION", "BUILTIN_TYPE",
    "VALUE", "DEFINITION", "INSTANCE", "BODY", "SYSTEM", "NAMESPACE", "OPEN",
};
static_assert( sizeof( symbolKindNames ) / sizeof( symbolKindNames[0] ) == SYM_KIND_COUNT,
               "symbolKindNames must have one entry per SymbolKind" );

static const char *nodeRoleNames[] =
{
    "NONE", "SYSTEM", "NAMESPACE", "SECTION", "BODY", "VALUE", "DEFINITION", "INSTANCE",
    "PROPERTY", "TYPE", "REFERENCE", "FUNCTION", "CONNECTOR", "PUBLISHED", "DEPENDENCY",
    "OPEN", "LABEL", "PORT", "STATE", "SETTING",
};
static_assert( sizeof( nodeRoleNames ) / sizeof( nodeRoleNames[0] ) == ROLE_COUNT,
               "nodeRoleNames must have one entry per NodeRole" );

const char *SymbolKind_name( SymbolKind kind )
{
    if ( kind < 0 || kind >= SYM_KIND_COUNT ) return "?";
    return symbolKindNames[ kind ];
}

static void Model_append( char *buffer, uint32_t size, uint32_t *used, const char *format, ... )
{
    char    *out  = NULL;
    uint32_t room = 0;
    if ( buffer != NULL && *used < size )
    {
        out  = buffer + *used;
        room = size - *used;
    }

    va_list args;
    va_start( args, format );
    int n = vsnprintf( out, room, format, args );
    va_end( args );

    if ( n > 0 ) *used += (uint32_t)n;
}

// One line per node that has a role, in tree order:
//     line:col ROLE name [: type] [-> KIND line:col]
static void Model_formatNode( const Model *m, uint32_t unit, uint32_t index, char *buffer, uint32_t size, uint32_t *used )
{
    const Unit     *u    = &m->units[ unit ];
    const Node     *node = &u->ast.nodes[ index ];
    const NodeInfo *info = &u->info[ index ];

    if ( info->role != ROLE_NONE )
    {
        const Token *at = &u->tokens.data[ node->firstToken ];
        Model_append( buffer, size, used, "%u:%u %s", at->line, at->col, nodeRoleNames[ info->role ] );

        const Symbol *symbol = info->symbol != 0 ? &m->symbols[ info->symbol ] : NULL;
        if ( info->role == ROLE_PROPERTY )
        {
            Model_append( buffer, size, used, " %s", info->property->name );
        }
        else if ( info->role == ROLE_SECTION || info->role == ROLE_LABEL )
        {
            const Token *t = &u->tokens.data[ node->token ];
            Model_append( buffer, size, used, " %.*s", (int)t->len, u->source.text + t->offset );
        }
        else if ( info->role == ROLE_PORT || info->role == ROLE_STATE || info->role == ROLE_SETTING )
        {
            Model_append( buffer, size, used, " %.*s", (int)at->len, u->source.text + at->offset );
        }
        else if ( symbol != NULL )
        {
            Model_append( buffer, size, used, " %.*s", (int)symbol->length, symbol->name );
        }

        bool declares = info->role == ROLE_VALUE || info->role == ROLE_DEFINITION || info->role == ROLE_INSTANCE;
        if ( declares && symbol != NULL && symbol->type != NULL )
        {
            Model_append( buffer, size, used, " : %s", symbol->type->name );
        }

        bool refers = info->role == ROLE_REFERENCE || info->role == ROLE_CONNECTOR || info->role == ROLE_DEPENDENCY
                   || info->role == ROLE_TYPE_HEAD || info->role == ROLE_FUNCTION || info->role == ROLE_PUBLISHED;
        if ( refers && symbol != NULL )
        {
            Model_append( buffer, size, used, " -> %s", SymbolKind_name( symbol->kind ) );
            if ( symbol->scope != SCOPE_INDEX_BUILTIN )
            {
                const Token *target = &m->units[ symbol->unit ].tokens.data[ symbol->token ];
                if ( symbol->unit != unit ) Model_append( buffer, size, used, " unit %u", symbol->unit + 1 );
                Model_append( buffer, size, used, " %u:%u", target->line, target->col );
            }
        }
        Model_append( buffer, size, used, "\n" );
    }

    for ( uint32_t c = node->child ; c != 0 ; c = u->ast.nodes[ c ].next )
    {
        Model_formatNode( m, unit, c, buffer, size, used );
    }
}

uint32_t Model_format( const Model *m, char *buffer, uint32_t size )
{
    static const char *scopeNames[] = { "NONE", "BUILTIN", "TOP", "NAMESPACE", "SYSTEM", "BODY", "SIMULATION" };

    uint32_t used = 0;

    if ( m->rootSystem != 0 )
    {
        const Symbol *root = &m->symbols[ m->rootSystem ];
        Model_append( buffer, size, &used, "root %.*s\n", (int)root->length, root->name );
    }
    else
    {
        Model_append( buffer, size, &used, "no root: a library\n" );
    }

    // Every scope but the built-ins, with its names.
    for ( uint32_t i = SCOPE_INDEX_TOP ; i < m->scopeCount ; i++ )
    {
        const Scope *scope = &m->scopes[ i ];
        Model_append( buffer, size, &used, "scope %s", scopeNames[ scope->kind ] );
        if ( scope->owner != 0 )
        {
            const Symbol *owner = &m->symbols[ scope->owner ];
            Model_append( buffer, size, &used, " %.*s", (int)owner->length, owner->name );
        }
        Model_append( buffer, size, &used, ":" );
        for ( uint32_t s = scope->firstSymbol ; s != 0 ; s = m->symbols[ s ].next )
        {
            Model_append( buffer, size, &used, " %.*s", (int)m->symbols[ s ].length, m->symbols[ s ].name );
        }
        Model_append( buffer, size, &used, "\n" );
    }

    for ( uint32_t unit = 0 ; unit < m->unitCount ; unit++ )
    {
        Model_append( buffer, size, &used, "unit %u\n", unit + 1 );
        Model_formatNode( m, unit, 0, buffer, size, &used );
    }
    return used;
}
