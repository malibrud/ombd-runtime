// resolve.h -- loading: merging texts and resolving names (Specification.md §3.1–§3.3).
//
// Everything here is flat and linked by index, like the syntax tree, and
// index 0 always means "none". What resolution learns about a syntax node is
// kept in an array parallel to that tree, so the tree stays purely syntactic.

#pragma once
#include "ast.h"
#include "catalog.h"
#include "file.h"
#include "token.h"

// What a node turned out to be.
enum NodeRole
{
    ROLE_NONE,                   // no role: most expression nodes
    ROLE_SYSTEM,                 // `system s { }`
    ROLE_NAMESPACE,              // `namespace a.b { }`
    ROLE_SECTION,                // `points { }`: organizational, not a scope (D22)
    ROLE_BODY,                   // `bRod { }` in `bodies`
    ROLE_VALUE,                  // `x = expr;`
    ROLE_DEFINITION,             // `coil = TSDA, ...;`: a shared definition
    ROLE_INSTANCE,               // `jAxle: revolute, ...;`
    ROLE_PROPERTY,               // `mass: 10 kg;` or the item `at: pivot`
    ROLE_TYPE_HEAD,              // the `revolute` of a declaration
    ROLE_REFERENCE,              // a name in an expression
    ROLE_FUNCTION,               // the callee of a call
    ROLE_CONNECTOR,              // the name or path in a connector slot
    ROLE_PUBLISHED,              // a name in `provides`
    ROLE_DEPENDENCY,             // the path of a `use` (D202)
    ROLE_OPEN,                   // `throttle: open;` (D80, D217)
    ROLE_LABEL,                  // a label bound into a discrete port, as the `R` of `gearbox.gear <- R;` (§3.8)
    ROLE_PORT,                   // an entry of an fsm's `inputs` or `outputs`, or an input that a guard reads (§4.7)
    ROLE_STATE,                  // a state of an fsm, or a reference to one (D150)
    ROLE_SETTING,                // `locked: true;` in a state: an output's value (D167)

    ROLE_COUNT                   // the number of roles; not a role
};

struct NodeInfo
{
    NodeRole            role;
    uint32_t            symbol;  // what the node declares or refers to, or 0
    const PropertyInfo *property;// for ROLE_PROPERTY: the catalog's entry
};

struct ValueInfo;                // types.h
struct Link;                     // assembly.h

// One text given to the loader.
struct Unit
{
    Source     source;
    TokenArray tokens;
    Ast        ast;
    NodeInfo  *info;             // parallel to ast.nodes; made by tryLoadModel
    ValueInfo *values;           // parallel to ast.nodes; made by tryCheckTypes, else NULL
};

enum SymbolKind
{
    SYM_NONE,
    SYM_BUILTIN_VALUE,
    SYM_BUILTIN_FUNCTION,
    SYM_BUILTIN_TYPE,
    SYM_VALUE,
    SYM_DEFINITION,
    SYM_INSTANCE,
    SYM_BODY,
    SYM_SYSTEM,
    SYM_NAMESPACE,
    SYM_OPEN,                    // an open signal (D80)

    SYM_KIND_COUNT               // the number of kinds; not a kind
};

struct Symbol
{
    SymbolKind         kind;
    const char        *name;     // a view of the source text, or a catalog literal; a housing's is the model's own
    uint32_t           length;   // bytes in `name`
    uint32_t           unit;     // where it is declared; a built-in has no position
    uint32_t           token;    // its name's token in that unit
    uint32_t           node;     // its declaring statement in that unit
    uint32_t           scope;    // the scope that holds it
    uint32_t           next;     // the next symbol in that scope
    uint32_t           ownScope; // the scope it opens, or 0
    const ElementInfo *type;     // an element's or definition's catalog entry, or NULL
    uint32_t           base;     // for a refinement, the definition it refines (D200), else 0
    bool               provided; // for a system in a namespace, listed in `provides` (D8)
    uint32_t           caseBody; // for a component, its housing: a SYM_BODY named as `engine.case` (D61), else 0
};

enum ScopeKind
{
    SCOPE_NONE,
    SCOPE_BUILTIN,               // the built-in names; outermost
    SCOPE_TOP,                   // the top level, the anonymous namespace (D13)
    SCOPE_NAMESPACE,
    SCOPE_SYSTEM,
    SCOPE_BODY,
    SCOPE_SIMULATION,            // `simulation { }`, a child of the root system (D176)
};

// The two scopes every model has.
enum
{
    SCOPE_INDEX_BUILTIN = 1,
    SCOPE_INDEX_TOP     = 2,
};

struct Scope
{
    ScopeKind          kind;
    uint32_t           parent;
    uint32_t           firstSymbol;
    uint32_t           lastSymbol;
    uint32_t           owner;    // the symbol that opened it, or 0
    const ElementInfo *element;  // whose properties a `key:` here is checked against
};

struct Model
{
    Unit    *units;              // not owned
    uint32_t unitCount;

    Symbol  *symbols;            // symbols[0] is unused
    uint32_t symbolCount;
    uint32_t symbolCapacity;

    Scope   *scopes;             // scopes[0] is unused
    uint32_t scopeCount;
    uint32_t scopeCapacity;

    uint32_t rootSystem;         // the model's system (D139), or 0 for a library text

    uint32_t gravityNode;        // the `gravity:` statement, or 0
    uint32_t simulationUnit;     // the `simulation { }` block, or node 0
    uint32_t simulationNode;
    uint32_t simulationScope;    // its scope, or 0

    Link    *links;              // the assembly's links, made by tryCheckAssembly, else NULL
    uint32_t linkCount;
};

// Where loading stopped, and why.
struct LoadError
{
    uint32_t unit;               // index into the units given to tryLoadModel
    uint32_t line;
    uint32_t col;
    char     message[320];
};

// Merge the parsed `units` and resolve their names (§3.1–§3.3). On the first
// error, fills `error`, frees what it made and returns false. The units must
// outlive the model.
bool tryLoadModel( Unit *units, uint32_t unitCount, Model *model, LoadError *error );

// Free the symbols, the scopes, the links and every unit's `info` and `values`.
// The units stay.
void Model_free( Model *model );

// `component.port`: the port this ACCESS node names, with the component's
// symbol, or NULL when the node's base is not a component or it has no such
// port. Its base must be resolved already.
const PortInfo *Model_findPort( const Model *model, uint32_t unit, uint32_t access, uint32_t *component );

// Is this controller's `update:` the label `continuous` (D70, D77)?
bool Model_isContinuous( const Model *model, uint32_t controller );

// The `<-` statement that binds `symbol`'s signal input `port`, or that binds
// `symbol`, an open signal, when `port` is NULL; and its unit. 0 when none does.
uint32_t Model_findDriver( const Model *model, uint32_t symbol, const PortInfo *port, uint32_t *unit );

// Does `component` have this port of its type's? Most always do, but a torque
// converter has `lockup` only with a `lockup:` block (§4.5, D74).
bool Model_hasPort( const Model *model, uint32_t component, const PortInfo *port );

// The `label: ratio` statement of transmission `component` whose label is the
// token `token` of `unit`, or 0 (§4.5, D59). It stands in the component's unit.
uint32_t Model_findRatio( const Model *model, uint32_t component, uint32_t unit, uint32_t token );

// The same, by a gear's number: a shift_logic picks among the gears 1 to G (§4.7, D81).
uint32_t Model_findGear( const Model *model, uint32_t component, uint32_t number );

// The statement or item that sets property `name` of a declared element, or 0.
uint32_t Model_findProperty( const Model *model, uint32_t element, const char *name );

// The one value of such a statement or item.
uint32_t Model_propertyValue( const Model *model, uint32_t unit, uint32_t property );

// The state of the fsm `component` that is named by the token `token` of its
// unit, or 0 (§4.7, D150): the state's `name { }` statement.
uint32_t Model_findState( const Model *model, uint32_t component, uint32_t token );

// The block of an fsm's `inputs`, `outputs` or `states`, or 0.
uint32_t Model_findFsmBlock( const Model *model, uint32_t component, const char *name );

// Print `path:line:col: error: message` to stderr.
void LoadError_print( const Unit *units, const LoadError *error );

// Write the `ombdc --names` dump. Like snprintf: writes at most `size` bytes
// and returns the size of the whole dump, NUL excluded.
uint32_t Model_format( const Model *model, char *buffer, uint32_t size );

const char *SymbolKind_name( SymbolKind kind );
