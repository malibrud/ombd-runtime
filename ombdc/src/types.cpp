// types.cpp -- value types and units (Specification.md §3.4, §3.5).
//
// Two passes over a loaded model, each stopping at the first error:
//
//   1. tryCollectDefaults   read every `units:` statement into a per-scope table
//   2. tryCheckBlock        check every value and every property
//
// and then check that every system states `units:` (D186). The defaults come
// first because declarations are order-independent (§0). They pass from a
// system to its bodies and blocks, and to `simulation` from the root system,
// but never into a nested system (D186).
// For the same reason a named value is checked the first time it is needed,
// and remembered.
//
// tryInfer pushes an expected dimension down an expression and records each
// node's type and dimension on the way back up. Only literals and sums look
// at what's expected: a bare literal takes its dimension from it (D147), and a
// bare `lb` is settled by it (D145).
//
// A path reads a placed point's or frame's ports, a joint DOF, or a point's or
// vector's components (§4.8). A driver of a joint DOF is checked against the
// level it drives, and one of a component's signal input against that input's
// dimension, or, for a gear, against the transmission's labels (§3.7, §3.8).
// A few rules need a value known at load, so a small
// evaluator computes static values in SI: a singular `^M` (D204), an inverse
// trig argument out of domain (D205) and a universal's collinear points (D209).
//
// A controller's ports have the dimensions of their bases, and its law's bare
// numbers are in them (§3.9, D79). A guard is checked apart from other
// expressions, as only it has comparisons (§4.7).
//
// Not implemented yet, each with its own error: the vector diad, reading a
// component's signal inputs, indexing, arithmetic in guards, drivers that bind
// an open signal, bare references outside `simulation`, and dimensioned
// entries inside brackets.

#include "types.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TYPES_COUNT( table ) ( sizeof( table ) / sizeof( table[0] ) )

// The `units:` defaults set in one scope.
struct ScopeDefaults
{
    bool    stated;              // the scope has a `units:` statement
    bool    set[ BASE_COUNT ];
    Measure measure[ BASE_COUNT ];
};

// How far a named value has got.
enum SymbolState
{
    SYMBOL_UNCHECKED,
    SYMBOL_CHECKING,
    SYMBOL_CHECKED,
};

// The checker's state. It lives on tryCheckTypes's stack.
struct Checker
{
    Model         *model;
    LoadError     *error;
    ScopeDefaults *defaults;     // parallel to model->scopes
    uint8_t       *symbolState;  // parallel to model->symbols: a SymbolState
};

// Where an expression was written: its text, and the scope its defaults come from.
struct Site
{
    uint32_t unit;
    uint32_t scope;
};

//////////////////////////////////////////////////////////////////////////////
// The closure table (§3.4)
//////////////////////////////////////////////////////////////////////////////

struct BinaryRow
{
    BinaryOp      op;
    ValueType     left;
    ValueType     right;
    ValueType     result;
    DimensionRule rule;
};

// An orientation and a frame are dimensionless, so a product also covers
// applying one: F \> P has the dimension of P.
static const BinaryRow binaryRows[] =
{
    { OP_ADD,      TYPE_SCALAR,      TYPE_SCALAR,      TYPE_SCALAR,      RULE_SAME },
    { OP_ADD,      TYPE_POINT,       TYPE_VECTOR,      TYPE_POINT,       RULE_SAME },
    { OP_ADD,      TYPE_VECTOR,      TYPE_POINT,       TYPE_POINT,       RULE_SAME },
    { OP_ADD,      TYPE_VECTOR,      TYPE_VECTOR,      TYPE_VECTOR,      RULE_SAME },
    { OP_ADD,      TYPE_MATRIX,      TYPE_MATRIX,      TYPE_MATRIX,      RULE_SAME },

    { OP_SUBTRACT, TYPE_SCALAR,      TYPE_SCALAR,      TYPE_SCALAR,      RULE_SAME },
    { OP_SUBTRACT, TYPE_POINT,       TYPE_POINT,       TYPE_VECTOR,      RULE_SAME },
    { OP_SUBTRACT, TYPE_POINT,       TYPE_VECTOR,      TYPE_POINT,       RULE_SAME },
    { OP_SUBTRACT, TYPE_VECTOR,      TYPE_VECTOR,      TYPE_VECTOR,      RULE_SAME },
    { OP_SUBTRACT, TYPE_MATRIX,      TYPE_MATRIX,      TYPE_MATRIX,      RULE_SAME },

    { OP_MULTIPLY, TYPE_SCALAR,      TYPE_SCALAR,      TYPE_SCALAR,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_SCALAR,      TYPE_VECTOR,      TYPE_VECTOR,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_VECTOR,      TYPE_SCALAR,      TYPE_VECTOR,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_SCALAR,      TYPE_MATRIX,      TYPE_MATRIX,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_MATRIX,      TYPE_SCALAR,      TYPE_MATRIX,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_ORIENTATION, TYPE_ORIENTATION, TYPE_ORIENTATION, RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_FRAME,       TYPE_FRAME,       TYPE_FRAME,       RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_MATRIX,      TYPE_MATRIX,      TYPE_MATRIX,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_ORIENTATION, TYPE_MATRIX,      TYPE_MATRIX,      RULE_PRODUCT },
    { OP_MULTIPLY, TYPE_MATRIX,      TYPE_ORIENTATION, TYPE_MATRIX,      RULE_PRODUCT },

    { OP_DIVIDE,   TYPE_SCALAR,      TYPE_SCALAR,      TYPE_SCALAR,      RULE_QUOTIENT },
    { OP_DIVIDE,   TYPE_VECTOR,      TYPE_SCALAR,      TYPE_VECTOR,      RULE_QUOTIENT },
    { OP_DIVIDE,   TYPE_MATRIX,      TYPE_SCALAR,      TYPE_MATRIX,      RULE_QUOTIENT },

    { OP_MOD,      TYPE_SCALAR,      TYPE_SCALAR,      TYPE_SCALAR,      RULE_SAME },       // D163

    { OP_DOT,      TYPE_VECTOR,      TYPE_VECTOR,      TYPE_SCALAR,      RULE_PRODUCT },
    { OP_CROSS,    TYPE_VECTOR,      TYPE_VECTOR,      TYPE_VECTOR,      RULE_PRODUCT },

    { OP_APPLY,    TYPE_ORIENTATION, TYPE_VECTOR,      TYPE_VECTOR,      RULE_PRODUCT },
    { OP_APPLY,    TYPE_MATRIX,      TYPE_VECTOR,      TYPE_VECTOR,      RULE_PRODUCT },
    { OP_APPLY,    TYPE_ORIENTATION, TYPE_MATRIX,      TYPE_MATRIX,      RULE_PRODUCT },
    { OP_APPLY,    TYPE_FRAME,       TYPE_POINT,       TYPE_POINT,       RULE_PRODUCT },
    { OP_APPLY,    TYPE_FRAME,       TYPE_VECTOR,      TYPE_VECTOR,      RULE_PRODUCT },
    { OP_APPLY,    TYPE_FRAME,       TYPE_MATRIX,      TYPE_MATRIX,      RULE_PRODUCT },
};

bool tryBinaryType( BinaryOp op, ValueType left, ValueType right, ValueType *result, DimensionRule *rule )
{
    for ( uint32_t i = 0 ; i < TYPES_COUNT( binaryRows ) ; i++ )
    {
        const BinaryRow *row = &binaryRows[i];
        if ( row->op == op && row->left == left && row->right == right )
        {
            *result = row->result;
            *rule   = row->rule;
            return true;
        }
    }
    return false;
}

bool tryUnaryType( UnaryOp op, ValueType operand, ValueType *result )
{
    bool legal = false;
    switch ( op )
    {
    case UNARY_NEGATE:
        legal = operand == TYPE_SCALAR || operand == TYPE_VECTOR || operand == TYPE_MATRIX;
        break;
    case UNARY_INVERSE:
        legal = operand == TYPE_ORIENTATION || operand == TYPE_MATRIX || operand == TYPE_FRAME;
        break;
    }
    if ( legal ) *result = operand;
    return legal;
}

uint32_t ValueInfo_formatType( const ValueInfo *value, char *buffer, uint32_t size )
{
    int n;
    if ( value->type == TYPE_LIST )
    {
        n = snprintf( buffer, size, "list[%u]", value->rows );
    }
    else if ( value->type == TYPE_GRID )
    {
        n = snprintf( buffer, size, "grid[%ux%u]", value->rows, value->columns );
    }
    else
    {
        n = snprintf( buffer, size, "%s", ValueType_name( value->type ) );
    }
    return n > 0 ? (uint32_t)n : 0;
}

//////////////////////////////////////////////////////////////////////////////
// Built-in functions (§4.1)
//////////////////////////////////////////////////////////////////////////////

enum FunctionRule
{
    FUNCTION_CENTROID,           // avg, mid: points to a point
    FUNCTION_DIAG,               // diag: three numbers to a matrix, a literal form
    FUNCTION_FRAME,              // frame: a point and an orientation
    FUNCTION_TRIG,               // an angle to a dimensionless scalar
    FUNCTION_INVERSE_TRIG,       // a dimensionless scalar to an angle
    FUNCTION_ATAN2,              // two scalars whose units agree, to an angle
    FUNCTION_PLAIN,              // a dimensionless scalar to a dimensionless scalar
    FUNCTION_ABS,                // keeps its argument's unit
    FUNCTION_MIN_MAX,            // two or more scalars whose units agree
};

struct FunctionRow
{
    const char  *name;
    FunctionRule rule;
    uint32_t     minArguments;
    uint32_t     maxArguments;   // 0: no limit
};

static const FunctionRow functionRows[] =
{
    { "avg",   FUNCTION_CENTROID,     1, 0 },
    { "mid",   FUNCTION_CENTROID,     2, 2 },
    { "diag",  FUNCTION_DIAG,         3, 3 },
    { "frame", FUNCTION_FRAME,        2, 2 },
    { "sin",   FUNCTION_TRIG,         1, 1 },
    { "cos",   FUNCTION_TRIG,         1, 1 },
    { "tan",   FUNCTION_TRIG,         1, 1 },
    { "asin",  FUNCTION_INVERSE_TRIG, 1, 1 },
    { "acos",  FUNCTION_INVERSE_TRIG, 1, 1 },
    { "atan2", FUNCTION_ATAN2,        2, 2 },
    { "sqrt",  FUNCTION_PLAIN,        1, 1 },
    { "exp",   FUNCTION_PLAIN,        1, 1 },
    { "log",   FUNCTION_PLAIN,        1, 1 },
    { "abs",   FUNCTION_ABS,          1, 1 },
    { "min",   FUNCTION_MIN_MAX,      2, 0 },
    { "max",   FUNCTION_MIN_MAX,      2, 0 },
};

//////////////////////////////////////////////////////////////////////////////
// Errors and tree access
//////////////////////////////////////////////////////////////////////////////

// Record an error at a token and return false, for `return Checker_failAt(...)`.
static bool Checker_failAt( Checker *c, uint32_t unit, uint32_t token, const char *format, ... )
{
    const Token *t = &c->model->units[ unit ].tokens.data[ token ];
    LoadError   *e = c->error;
    e->unit = unit;
    e->line = t->line;
    e->col  = t->col;

    va_list args;
    va_start( args, format );
    vsnprintf( e->message, sizeof( e->message ), format, args );
    va_end( args );
    return false;
}

static const Node *Checker_node( const Checker *c, uint32_t unit, uint32_t node )
{
    return &c->model->units[ unit ].ast.nodes[ node ];
}

static NodeKind Checker_kind( const Checker *c, uint32_t unit, uint32_t node )
{
    return Checker_node( c, unit, node )->kind;
}

static uint32_t Checker_child( const Checker *c, uint32_t unit, uint32_t node )
{
    return Checker_node( c, unit, node )->child;
}

static uint32_t Checker_next( const Checker *c, uint32_t unit, uint32_t node )
{
    return Checker_node( c, unit, node )->next;
}

// The node's first token, where an error about it is reported.
static uint32_t Checker_at( const Checker *c, uint32_t unit, uint32_t node )
{
    return Checker_node( c, unit, node )->firstToken;
}

static const NodeInfo *Checker_info( const Checker *c, uint32_t unit, uint32_t node )
{
    return &c->model->units[ unit ].info[ node ];
}

static ValueInfo *Checker_value( const Checker *c, uint32_t unit, uint32_t node )
{
    return &c->model->units[ unit ].values[ node ];
}

// A token's text, as a view of the source.
static const char *Checker_text( const Checker *c, uint32_t unit, uint32_t token, uint32_t *length )
{
    const Unit  *u = &c->model->units[ unit ];
    const Token *t = &u->tokens.data[ token ];
    *length = t->len;
    return u->source.text + t->offset;
}

static bool Checker_tokenIs( const Checker *c, uint32_t unit, uint32_t token, const char *word )
{
    uint32_t    length;
    const char *text = Checker_text( c, unit, token, &length );
    return strlen( word ) == length && memcmp( word, text, length ) == 0;
}

// Record a node's whole result: not a literal with a unit of its own.
static void Checker_setValue( Checker *c, uint32_t unit, uint32_t node, ValueType type, Dimension dimension )
{
    ValueInfo *v = Checker_value( c, unit, node );
    v->type       = type;
    v->dimension  = dimension;
    v->rotational = Dimension_none();
    v->factor     = 0.0;
    v->rows       = 0;
    v->columns    = 0;
}

// What the node's callee is, for a call to a built-in function.
static const FunctionRow *Checker_function( const Checker *c, uint32_t unit, uint32_t call )
{
    uint32_t token = Checker_node( c, unit, Checker_child( c, unit, call ) )->token;
    for ( uint32_t i = 0 ; i < TYPES_COUNT( functionRows ) ; i++ )
    {
        if ( Checker_tokenIs( c, unit, token, functionRows[i].name ) ) return &functionRows[i];
    }
    return NULL;
}

static bool Checker_isDiag( const Checker *c, uint32_t unit, uint32_t node )
{
    if ( Checker_kind( c, unit, node ) != NODE_CALL ) return false;
    const FunctionRow *f = Checker_function( c, unit, node );
    return f != NULL && f->rule == FUNCTION_DIAG;
}

// The token kind of a unary or binary node's operator.
static TokenKind Checker_operatorKind( const Checker *c, uint32_t unit, uint32_t node )
{
    return c->model->units[ unit ].tokens.data[ Checker_node( c, unit, node )->token ].kind;
}

// Will this expression take whatever dimension is expected of it? A point
// won't: it is always a length. Sums over such literals will.
static bool Checker_takesDimension( const Checker *c, uint32_t unit, uint32_t node )
{
    switch ( Checker_kind( c, unit, node ) )
    {
    case NODE_NUMBER:
    case NODE_LIST:
    case NODE_GRID:
        return true;

    case NODE_CALL:
        return Checker_isDiag( c, unit, node );

    case NODE_UNARY:
    {
        TokenKind op = Checker_operatorKind( c, unit, node );
        return ( op == TOK_MINUS || op == TOK_PLUS )
            && Checker_takesDimension( c, unit, Checker_child( c, unit, node ) );
    }

    case NODE_BINARY:
    {
        TokenKind op = Checker_operatorKind( c, unit, node );
        if ( op != TOK_PLUS && op != TOK_MINUS ) return false;
        uint32_t left = Checker_child( c, unit, node );
        return Checker_takesDimension( c, unit, left )
            && Checker_takesDimension( c, unit, Checker_next( c, unit, left ) );
    }

    default:
        return false;
    }
}

// Three scalars are a vector wherever a vector is wanted (§2.9), and a 3×3
// grid is a matrix (D143). Operators and properties use this before comparing.
static void Checker_coerce( ValueInfo *v, ValueType wanted )
{
    if ( wanted == TYPE_VECTOR && v->type == TYPE_LIST && v->rows == 3 )
    {
        v->type = TYPE_VECTOR;
        v->rows = 0;
    }
    else if ( wanted == TYPE_MATRIX && v->type == TYPE_GRID && v->rows == 3 && v->columns == 3 )
    {
        v->type    = TYPE_MATRIX;
        v->rows    = 0;
        v->columns = 0;
    }
}

//////////////////////////////////////////////////////////////////////////////
// Static values (D204, D205, D209)
//////////////////////////////////////////////////////////////////////////////

// A static value is one known at load: built from literals, constants and
// `pi`, with no `time`, signal or port in it. These compute one in SI from
// what tryInfer has already recorded, and return false for anything else,
// which is then a run-time check instead. They only read the tree.

static const double TYPES_PI = 3.14159265358979323846;

static bool tryBinaryOpOf( const Checker *c, uint32_t unit, uint32_t node, BinaryOp *op );

// The factor that takes a node's numbers to SI: its own, or 1 for none.
static double Checker_factorOf( const Checker *c, uint32_t unit, uint32_t node )
{
    double factor = Checker_value( c, unit, node )->factor;
    return factor != 0.0 ? factor : 1.0;
}

// The value node of the `=` statement that declares symbol `s`.
static uint32_t Checker_valueNode( const Checker *c, const Symbol *s )
{
    uint32_t key   = Checker_child( c, s->unit, s->node );
    uint32_t items = Checker_next( c, s->unit, key );
    return Checker_child( c, s->unit, items );
}

// The value after `default:` in the `=` statement that declares symbol `s`, or 0 (D73).
static uint32_t Checker_defaultNode( const Checker *c, const Symbol *s )
{
    uint32_t item = Checker_next( c, s->unit, Checker_valueNode( c, s ) );
    return item != 0 ? Checker_next( c, s->unit, Checker_child( c, s->unit, item ) ) : 0;
}

// The user value a NAME node refers to, or NULL.
static const Symbol *Checker_valueSymbol( const Checker *c, uint32_t unit, uint32_t node )
{
    const NodeInfo *info = Checker_info( c, unit, node );
    if ( info->role != ROLE_REFERENCE || info->symbol == 0 ) return NULL;
    const Symbol *s = &c->model->symbols[ info->symbol ];
    return s->kind == SYM_VALUE ? s : NULL;
}

static bool Checker_staticScalar( const Checker *c, uint32_t unit, uint32_t node, double *value );

// Every argument of a call, while there is room.
static bool Checker_staticArguments( const Checker *c, uint32_t unit, uint32_t first, double *values, uint32_t room, uint32_t *count )
{
    *count = 0;
    for ( uint32_t a = first ; a != 0 ; a = Checker_next( c, unit, a ) )
    {
        if ( *count == room || !Checker_staticScalar( c, unit, a, &values[ *count ] ) ) return false;
        ( *count )++;
    }
    return true;
}

static bool Checker_staticCall( const Checker *c, uint32_t unit, uint32_t node, double *value )
{
    const FunctionRow *f = Checker_function( c, unit, node );
    if ( f == NULL ) return false;

    double   x[8];
    uint32_t n = 0;
    if ( !Checker_staticArguments( c, unit, Checker_next( c, unit, Checker_child( c, unit, node ) ), x, 8, &n ) || n == 0 ) return false;

    const char *name = f->name;
    if      ( strcmp( name, "sin" ) == 0 )   *value = sin( x[0] );
    else if ( strcmp( name, "cos" ) == 0 )   *value = cos( x[0] );
    else if ( strcmp( name, "tan" ) == 0 )   *value = tan( x[0] );
    else if ( strcmp( name, "asin" ) == 0 )  *value = asin( x[0] );
    else if ( strcmp( name, "acos" ) == 0 )  *value = acos( x[0] );
    else if ( strcmp( name, "atan2" ) == 0 && n == 2 ) *value = atan2( x[0], x[1] );
    else if ( strcmp( name, "sqrt" ) == 0 )  *value = sqrt( x[0] );
    else if ( strcmp( name, "exp" ) == 0 )   *value = exp( x[0] );
    else if ( strcmp( name, "log" ) == 0 )   *value = log( x[0] );
    else if ( strcmp( name, "abs" ) == 0 )   *value = fabs( x[0] );
    else if ( f->rule == FUNCTION_MIN_MAX )
    {
        bool isMin = strcmp( name, "min" ) == 0;
        *value = x[0];
        for ( uint32_t i = 1 ; i < n ; i++ ) *value = isMin ? fmin( *value, x[i] ) : fmax( *value, x[i] );
    }
    else return false;
    return true;
}

// A static scalar's value in SI.
static bool Checker_staticScalar( const Checker *c, uint32_t unit, uint32_t node, double *value )
{
    if ( Checker_value( c, unit, node )->type != TYPE_SCALAR ) return false;

    switch ( Checker_kind( c, unit, node ) )
    {
    case NODE_NUMBER:
    {
        uint32_t    length;
        const char *text = Checker_text( c, unit, Checker_node( c, unit, node )->token, &length );
        char        spelling[64];
        if ( length >= sizeof( spelling ) ) return false;
        memcpy( spelling, text, length );
        spelling[ length ] = '\0';
        *value = strtod( spelling, NULL ) * Checker_factorOf( c, unit, node );
        return true;
    }

    case NODE_QUANTITY:
    {
        double inner;
        if ( !Checker_staticScalar( c, unit, Checker_child( c, unit, node ), &inner ) ) return false;
        *value = inner * Checker_factorOf( c, unit, node );
        return true;
    }

    case NODE_NAME:
    {
        const NodeInfo *info = Checker_info( c, unit, node );
        if ( info->role != ROLE_REFERENCE || info->symbol == 0 ) return false;
        const Symbol *s = &c->model->symbols[ info->symbol ];
        if ( s->kind == SYM_BUILTIN_VALUE && s->length == 2 && memcmp( s->name, "pi", 2 ) == 0 )
        {
            *value = TYPES_PI;
            return true;
        }
        if ( s->kind != SYM_VALUE ) return false;                // `time`, a body, an element: no static value
        if ( !Checker_staticScalar( c, s->unit, Checker_valueNode( c, s ), value ) ) return false;
        uint32_t fallback = Checker_defaultNode( c, s );         // for an undefined value (D73)
        return isfinite( *value ) || fallback == 0 || Checker_staticScalar( c, s->unit, fallback, value );
    }

    case NODE_UNARY:
    {
        TokenKind op = Checker_operatorKind( c, unit, node );
        if ( op != TOK_MINUS && op != TOK_PLUS ) return false;
        if ( !Checker_staticScalar( c, unit, Checker_child( c, unit, node ), value ) ) return false;
        if ( op == TOK_MINUS ) *value = -*value;
        return true;
    }

    case NODE_BINARY:
    {
        uint32_t left  = Checker_child( c, unit, node );
        uint32_t right = Checker_next( c, unit, left );
        double   a;
        double   b;
        BinaryOp op;
        if ( !tryBinaryOpOf( c, unit, node, &op ) ) return false;
        if ( !Checker_staticScalar( c, unit, left, &a ) || !Checker_staticScalar( c, unit, right, &b ) ) return false;
        switch ( op )
        {
        case OP_ADD:      *value = a + b; return true;
        case OP_SUBTRACT: *value = a - b; return true;
        case OP_MULTIPLY: *value = a * b; return true;
        case OP_DIVIDE:   *value = a / b; return true;
        case OP_MOD:      *value = a - b * floor( a / b ); return true;    // floored (D163)
        default:          return false;
        }
    }

    case NODE_CALL:
        return Checker_staticCall( c, unit, node, value );

    default:
        return false;
    }
}

// The three entries of a point literal, scaled to SI.
static bool Checker_staticEntries( const Checker *c, uint32_t unit, uint32_t first, double scale, double *out, uint32_t count )
{
    uint32_t i = 0;
    for ( uint32_t e = first ; e != 0 ; e = Checker_next( c, unit, e ) )
    {
        if ( i == count || !Checker_staticScalar( c, unit, e, &out[i] ) ) return false;
        out[ i++ ] *= scale;
    }
    return i == count;
}

// The entries of a static 1-D list, in SI: a literal, with or without its
// unit, or a name for one. Sets `count`, and returns false when any entry
// is not static or there are more than `room`.
static bool Checker_staticList( const Checker *c, uint32_t unit, uint32_t node, double *out, uint32_t room, uint32_t *count )
{
    double   scale = Checker_factorOf( c, unit, node );
    uint32_t list  = node;
    switch ( Checker_kind( c, unit, node ) )
    {
    case NODE_LIST:
        break;

    case NODE_QUANTITY:
        list = Checker_child( c, unit, node );
        if ( Checker_kind( c, unit, list ) != NODE_LIST ) return false;
        break;

    case NODE_NAME:
    {
        const Symbol *s = Checker_valueSymbol( c, unit, node );
        if ( s == NULL ) return false;
        return Checker_staticList( c, s->unit, Checker_valueNode( c, s ), out, room, count );
    }

    default:
        return false;
    }

    uint32_t i = 0;
    for ( uint32_t e = Checker_child( c, unit, list ) ; e != 0 ; e = Checker_next( c, unit, e ) )
    {
        if ( i == room || !Checker_staticScalar( c, unit, e, &out[i] ) ) return false;
        out[ i++ ] *= scale;
    }
    *count = i;
    return true;
}

// A static point or vector, in SI: a literal, a name, or the closure table's
// sums, differences and scalings of them (§3.4).
static bool Checker_staticTriple( const Checker *c, uint32_t unit, uint32_t node, double p[3] )
{
    ValueType type = Checker_value( c, unit, node )->type;
    if ( type != TYPE_POINT && type != TYPE_VECTOR ) return false;

    switch ( Checker_kind( c, unit, node ) )
    {
    case NODE_POINT:
    case NODE_LIST:
        return Checker_staticEntries( c, unit, Checker_child( c, unit, node ), Checker_factorOf( c, unit, node ), p, 3 );

    case NODE_QUANTITY:
    {
        uint32_t inner = Checker_child( c, unit, node );
        NodeKind kind  = Checker_kind( c, unit, inner );
        if ( kind != NODE_POINT && kind != NODE_LIST ) return false;
        return Checker_staticEntries( c, unit, Checker_child( c, unit, inner ), Checker_factorOf( c, unit, node ), p, 3 );
    }

    case NODE_NAME:
    {
        const Symbol *s = Checker_valueSymbol( c, unit, node );
        if ( s == NULL ) return false;
        return Checker_staticTriple( c, s->unit, Checker_valueNode( c, s ), p );
    }

    case NODE_UNARY:
    {
        TokenKind op = Checker_operatorKind( c, unit, node );
        if ( op != TOK_MINUS && op != TOK_PLUS ) return false;
        if ( !Checker_staticTriple( c, unit, Checker_child( c, unit, node ), p ) ) return false;
        if ( op == TOK_MINUS ) for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = -p[i];
        return true;
    }

    case NODE_BINARY:
    {
        uint32_t left  = Checker_child( c, unit, node );
        uint32_t right = Checker_next( c, unit, left );
        BinaryOp op;
        double   a[3];
        double   b[3];
        double   s;
        if ( !tryBinaryOpOf( c, unit, node, &op ) ) return false;
        switch ( op )
        {
        case OP_ADD:
        case OP_SUBTRACT:
            if ( !Checker_staticTriple( c, unit, left, a ) || !Checker_staticTriple( c, unit, right, b ) ) return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = op == OP_ADD ? a[i] + b[i] : a[i] - b[i];
            return true;

        case OP_MULTIPLY:
            if ( Checker_staticScalar( c, unit, left, &s ) && Checker_staticTriple( c, unit, right, a ) ) {}
            else if ( Checker_staticTriple( c, unit, left, a ) && Checker_staticScalar( c, unit, right, &s ) ) {}
            else return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = s * a[i];
            return true;

        case OP_DIVIDE:
            if ( !Checker_staticTriple( c, unit, left, a ) || !Checker_staticScalar( c, unit, right, &s ) ) return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = a[i] / s;
            return true;

        default:
            return false;
        }
    }

    default:
        return false;
    }
}

// A static point, in metres.
static bool Checker_staticPoint( const Checker *c, uint32_t unit, uint32_t node, double p[3] )
{
    return Checker_value( c, unit, node )->type == TYPE_POINT && Checker_staticTriple( c, unit, node, p );
}

// A static vector.
static bool Checker_staticVector( const Checker *c, uint32_t unit, uint32_t node, double v[3] )
{
    return Checker_value( c, unit, node )->type == TYPE_VECTOR && Checker_staticTriple( c, unit, node, v );
}

// A static 3×3 matrix, row by row. Only whether it is singular, which no
// factor changes, or whether a dimensionless one is a rotation, is asked of
// it, so its numbers stay as written.
static bool Checker_staticMatrix( const Checker *c, uint32_t unit, uint32_t node, double m[9] )
{
    switch ( Checker_kind( c, unit, node ) )
    {
    case NODE_CALL:
    {
        if ( !Checker_isDiag( c, unit, node ) ) return false;
        double d[3];
        if ( !Checker_staticEntries( c, unit, Checker_next( c, unit, Checker_child( c, unit, node ) ), 1.0, d, 3 ) ) return false;
        for ( uint32_t i = 0 ; i < 9 ; i++ ) m[i] = 0.0;
        m[0] = d[0];
        m[4] = d[1];
        m[8] = d[2];
        return true;
    }

    case NODE_GRID:
    {
        uint32_t row = Checker_child( c, unit, node );
        for ( uint32_t r = 0 ; r < 3 ; r++, row = Checker_next( c, unit, row ) )
        {
            if ( row == 0 || !Checker_staticEntries( c, unit, Checker_child( c, unit, row ), 1.0, &m[ 3 * r ], 3 ) ) return false;
        }
        return row == 0;
    }

    case NODE_QUANTITY:
        return Checker_staticMatrix( c, unit, Checker_child( c, unit, node ), m );

    case NODE_NAME:
    {
        const Symbol *s = Checker_valueSymbol( c, unit, node );
        if ( s == NULL ) return false;
        return Checker_staticMatrix( c, s->unit, Checker_valueNode( c, s ), m );
    }

    default:
        return false;
    }
}

// Singular, to within rounding: the determinant is negligible against the
// product of the rows' lengths, its largest possible size (Hadamard).
static double Matrix_determinant( const double m[9] )
{
    return m[0] * ( m[4] * m[8] - m[5] * m[7] )
         - m[1] * ( m[3] * m[8] - m[5] * m[6] )
         + m[2] * ( m[3] * m[7] - m[4] * m[6] );
}

static bool Matrix_isSingular( const double m[9] )
{
    double det   = Matrix_determinant( m );
    double bound = 1.0;
    for ( uint32_t r = 0 ; r < 3 ; r++ )
    {
        bound *= sqrt( m[3*r] * m[3*r] + m[3*r+1] * m[3*r+1] + m[3*r+2] * m[3*r+2] );
    }
    return fabs( det ) <= 1e-12 * bound;
}

// Do the three points lie on one line, to within rounding? Two that coincide do.
static bool Points_areCollinear( const double c[3], const double a[3], const double b[3] )
{
    double u[3] = { a[0] - c[0], a[1] - c[1], a[2] - c[2] };
    double w[3] = { b[0] - c[0], b[1] - c[1], b[2] - c[2] };
    double x[3] = { u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0] };
    double lu   = sqrt( u[0] * u[0] + u[1] * u[1] + u[2] * u[2] );
    double lw   = sqrt( w[0] * w[0] + w[1] * w[1] + w[2] * w[2] );
    double lx   = sqrt( x[0] * x[0] + x[1] * x[1] + x[2] * x[2] );
    return lx <= 1e-12 * lu * lw;
}

// How far a matrix is from orthonormal: the largest entry of |MᵀM − I|.
static double Matrix_orthonormalError( const double m[9] )
{
    double worst = 0.0;
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        for ( uint32_t j = 0 ; j < 3 ; j++ )
        {
            double dot = m[i] * m[j] + m[3 + i] * m[3 + j] + m[6 + i] * m[6 + j];
            double off = fabs( dot - ( i == j ? 1.0 : 0.0 ) );
            if ( !( off <= worst ) ) worst = off;                // NaN counts as the worst
        }
    }
    return worst;
}

// A matrix or quaternion is a rotation when within this of an exact one, and
// is then snapped to the nearest (§2.9, D213).
#define TYPES_ROTATION_TOLERANCE 1e-3

//////////////////////////////////////////////////////////////////////////////
// Literals
//////////////////////////////////////////////////////////////////////////////

static bool      tryInfer( Checker *c, Site site, uint32_t node, const Dimension *expected );
static bool      tryInferOrientation( Checker *c, Site site, uint32_t node, uint32_t unitAt );
static bool      tryInferAccess( Checker *c, Site site, uint32_t node );
static Dimension Checker_angle( void );

// The entries inside brackets are scalars of no dimension of their own: the
// bracket's single unit covers them all (D63, D129). In a spatial vector's
// half that unit is the last child, not an entry.
static bool tryCheckEntries( Checker *c, Site site, uint32_t first, const char *what, uint32_t *count )
{
    *count = 0;
    for ( uint32_t e = first ; e != 0 && Checker_kind( c, site.unit, e ) != NODE_UNIT ; e = Checker_next( c, site.unit, e ) )
    {
        if ( !tryInfer( c, site, e, NULL ) ) return false;

        const ValueInfo *v = Checker_value( c, site.unit, e );
        if ( v->type != TYPE_SCALAR )
        {
            char type[64];
            ValueInfo_formatType( v, type, sizeof( type ) );
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, e ), "the entries of %s are scalars, and this is a %s (§3.4)", what, type );
        }
        if ( !Dimension_isNone( &v->dimension ) )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, e ),
                                   "not implemented yet: an entry with a dimension of its own inside %s", what );
        }
        ( *count )++;
    }
    return true;
}

// Work out a literal's type from its form, and record it as dimensionless.
static bool tryShapeLiteral( Checker *c, Site site, uint32_t node )
{
    uint32_t count = 0;
    switch ( Checker_kind( c, site.unit, node ) )
    {
    case NODE_NUMBER:
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, Dimension_none() );
        return true;

    case NODE_POINT:
        if ( !tryCheckEntries( c, site, Checker_child( c, site.unit, node ), "a point", &count ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_POINT, Dimension_none() );
        return true;

    case NODE_LIST:
        if ( !tryCheckEntries( c, site, Checker_child( c, site.unit, node ), "a list", &count ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_LIST, Dimension_none() );
        Checker_value( c, site.unit, node )->rows = count;
        return true;

    case NODE_GRID:
    {
        uint32_t rows    = 0;
        uint32_t columns = 0;
        for ( uint32_t row = Checker_child( c, site.unit, node ) ; row != 0 ; row = Checker_next( c, site.unit, row ) )
        {
            if ( !tryCheckEntries( c, site, Checker_child( c, site.unit, row ), "a grid", &count ) ) return false;
            columns = count;
            rows++;
        }
        Checker_setValue( c, site.unit, node, TYPE_GRID, Dimension_none() );
        Checker_value( c, site.unit, node )->rows    = rows;
        Checker_value( c, site.unit, node )->columns = columns;
        return true;
    }

    case NODE_CALL:                                               // diag
    {
        uint32_t first = Checker_next( c, site.unit, Checker_child( c, site.unit, node ) );
        if ( !tryCheckEntries( c, site, first, "'diag'", &count ) ) return false;
        if ( count != 3 )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "'diag' takes 3 arguments, and this has %u (§4.1)", count );
        }
        Checker_setValue( c, site.unit, node, TYPE_MATRIX, Dimension_none() );
        return true;
    }

    default:
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "not implemented yet: a unit on a %s", NodeKind_name( Checker_kind( c, site.unit, node ) ) );
    }
}

// The default unit for this base dimension, from the scope outward as far as
// its system, and no further (D147, D186).
static const Measure *Checker_findDefault( const Checker *c, uint32_t scope, BaseDimension base )
{
    for ( ; scope != 0 ; scope = c->model->scopes[ scope ].parent )
    {
        const ScopeDefaults *d = &c->defaults[ scope ];
        if ( d->set[ base ] ) return &d->measure[ base ];
        if ( c->model->scopes[ scope ].kind == SCOPE_SYSTEM ) break;
    }
    return NULL;
}

// A literal with no unit takes what's expected of it, if it can (D147).
static bool tryApplyDefault( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    if ( expected == NULL || Dimension_isNone( expected ) ) return true;

    char text[ DIMENSION_TEXT_SIZE ];
    Dimension_format( expected, text, sizeof( text ) );

    BaseDimension base;
    if ( !Dimension_isBase( expected, &base ) )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "this value must carry a unit: "
                               "a value of dimension %s takes no default (D147)", text );
    }

    const Measure *measure = Checker_findDefault( c, site.scope, base );
    if ( measure == NULL )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "this value needs a unit: "
                               "no 'units:' default applies to dimension %s (D147)", text );
    }

    ValueInfo *v = Checker_value( c, site.unit, node );
    v->dimension = measure->dimension;
    v->factor    = measure->factor;
    return true;
}

// A literal written without a unit. A point is always a length, whatever else
// is expected of it.
static bool tryInferBareLiteral( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    if ( !tryShapeLiteral( c, site, node ) ) return false;

    Dimension length = ExpectedDimension_value( DIM_LENGTH );
    if ( Checker_kind( c, site.unit, node ) == NODE_POINT ) expected = &length;
    return tryApplyDefault( c, site, node, expected );
}

// `value unit`: a literal, or a call, and the unit run after it (D125).
static bool tryInferQuantity( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    uint32_t    inner    = Checker_child( c, site.unit, node );
    uint32_t    unitNode = Checker_next( c, site.unit, inner );
    NodeKind    kind     = Checker_kind( c, site.unit, inner );
    bool        isPoint  = kind == NODE_POINT;
    Dimension   length   = ExpectedDimension_value( DIM_LENGTH );
    const Unit *u        = &c->model->units[ site.unit ];
    const Node *run      = &u->ast.nodes[ unitNode ];

    // A unit after `|>` covers the three Euler angles (§2.9), so it is an angle.
    bool      isOrientation = kind == NODE_ORIENTATION;
    Dimension angle         = Checker_angle();

    Measure   measure;
    UnitError unitError;
    if ( !tryReadUnitRun( u->tokens.data, run->firstToken, run->lastToken, u->source.text,
                          isPoint ? &length : isOrientation ? &angle : expected, &measure, &unitError ) )
    {
        return Checker_failAt( c, site.unit, unitError.token, "%s", unitError.message );
    }

    if ( isOrientation )
    {
        if ( !Dimension_equal( &measure.dimension, &angle ) )
        {
            char text[ DIMENSION_TEXT_SIZE ];
            Dimension_format( &measure.dimension, text, sizeof( text ) );
            return Checker_failAt( c, site.unit, run->firstToken, "a unit after '|>' is an angle's, and this has dimension %s (§2.9)", text );
        }
        if ( !tryInferOrientation( c, site, inner, run->firstToken ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_ORIENTATION, Dimension_none() );
        Checker_value( c, site.unit, node )->factor = measure.factor;
        return true;
    }

    if ( kind == NODE_CALL && !Checker_isDiag( c, site.unit, inner ) )
    {
        if ( !tryInfer( c, site, inner, NULL ) ) return false;
        const ValueInfo *v = Checker_value( c, site.unit, inner );
        if ( !Dimension_isNone( &v->dimension ) )
        {
            char text[ DIMENSION_TEXT_SIZE ];
            Dimension_format( &v->dimension, text, sizeof( text ) );
            return Checker_failAt( c, site.unit, run->firstToken, "a unit can follow only a dimensionless value, and this has dimension %s (§3.5)", text );
        }
    }
    else if ( !tryShapeLiteral( c, site, inner ) )
    {
        return false;
    }

    if ( isPoint && !Dimension_equal( &measure.dimension, &length ) )
    {
        char text[ DIMENSION_TEXT_SIZE ];
        Dimension_format( &measure.dimension, text, sizeof( text ) );
        return Checker_failAt( c, site.unit, run->firstToken, "a point is a length, and this unit has dimension %s (§3.5)", text );
    }

    ValueInfo *v = Checker_value( c, site.unit, node );
    *v           = *Checker_value( c, site.unit, inner );
    v->dimension = measure.dimension;
    v->factor    = measure.factor;
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Orientations and frames (§2.9)
//////////////////////////////////////////////////////////////////////////////

static Dimension Checker_angle( void )
{
    return Dimension_make( 0, 0, 0, 1 );
}

// Check a value already inferred against a type and, if given, a dimension.
// `what` names its place, for the message: "a frame's first entry".
static bool tryRequireShape( Checker *c, Site site, uint32_t node, const char *what, ValueType type, const Dimension *dimension )
{
    ValueInfo *v  = Checker_value( c, site.unit, node );
    uint32_t   at = Checker_at( c, site.unit, node );
    Checker_coerce( v, type );
    if ( v->type != type )
    {
        char got[64];
        ValueInfo_formatType( v, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "%s is a %s, and this is a %s (§2.9)", what, ValueType_name( type ), got );
    }
    if ( dimension != NULL && !Dimension_equal( &v->dimension, dimension ) )
    {
        char want[ DIMENSION_TEXT_SIZE ];
        char got[ DIMENSION_TEXT_SIZE ];
        Dimension_format( dimension, want, sizeof( want ) );
        Dimension_format( &v->dimension, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "%s has dimension %s, and this has dimension %s (§2.9)", what, want, got );
    }
    return true;
}

// `<w>` or `<w; x y z>`: dimensionless entries. A static one must have length 1
// to within the rotation tolerance, and is then normalized (D38, D213).
static bool tryInferQuaternion( Checker *c, Site site, uint32_t node )
{
    uint32_t count = 0;
    if ( !tryCheckEntries( c, site, Checker_child( c, site.unit, node ), "a quaternion", &count ) ) return false;
    Checker_setValue( c, site.unit, node, TYPE_ORIENTATION, Dimension_none() );

    double sum = 0.0;
    for ( uint32_t e = Checker_child( c, site.unit, node ) ; e != 0 ; e = Checker_next( c, site.unit, e ) )
    {
        double x;
        if ( !Checker_staticScalar( c, site.unit, e, &x ) ) return true;      // a run-time matter
        sum += x * x;
    }
    double length = sqrt( sum );
    if ( fabs( length - 1.0 ) <= TYPES_ROTATION_TOLERANCE ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "this quaternion has length %g, and an orientation's "
                           "quaternion has length 1 to within 1e-3 (§2.9, D213)", length );
}

// A point triad's tag is `O`, then the axis the second point lies on, then
// the axis the third point turns toward, as in "OZX" (§2.9).
static bool tryCheckTriadTag( Checker *c, Site site, uint32_t tag )
{
    uint32_t    length;
    uint32_t    token = Checker_node( c, site.unit, tag )->token;
    const char *text  = Checker_text( c, site.unit, token, &length );
    bool good = length == 5 && text[1] == 'O'
             && ( text[2] == 'X' || text[2] == 'Y' || text[2] == 'Z' )
             && ( text[3] == 'X' || text[3] == 'Y' || text[3] == 'Z' )
             && text[2] != text[3];
    if ( good ) return true;
    return Checker_failAt( c, site.unit, token, "a point triad's tag is 'O' and two different axes, as in \"OZX\" (§2.9)" );
}

// A static orientation matrix must be orthonormal to within the rotation
// tolerance, and turn rather than mirror (§2.9, D213).
static bool tryCheckRotationMatrix( Checker *c, Site site, uint32_t node )
{
    double m[9];
    if ( !Checker_staticMatrix( c, site.unit, node, m ) ) return true;            // a run-time matter
    uint32_t at  = Checker_at( c, site.unit, node );
    double   off = Matrix_orthonormalError( m );
    if ( !( off <= TYPES_ROTATION_TOLERANCE ) )
    {
        return Checker_failAt( c, site.unit, at, "this matrix is not a rotation: MᵀM is off the identity by %g, and an orientation's "
                               "matrix is orthonormal to within 1e-3 (§2.9, D213)", off );
    }
    if ( Matrix_determinant( m ) <= 0.0 )
    {
        return Checker_failAt( c, site.unit, at, "this matrix is a reflection, not a rotation: its determinant is negative (§2.9, D213)" );
    }
    return true;
}

// `<| … |>`, in exactly one of the forms of §2.9. `unitAt` is the token of a
// unit written after `|>`, or 0: only Euler angles take one, and it covers
// all three, which then carry none of their own.
static bool tryInferOrientation( Checker *c, Site site, uint32_t node, uint32_t unitAt )
{
    uint32_t  first = Checker_child( c, site.unit, node );
    uint32_t  count = 0;
    uint32_t  last  = 0;
    Dimension angle = Checker_angle();
    for ( uint32_t e = first ; e != 0 ; e = Checker_next( c, site.unit, e ) )
    {
        count++;
        last = e;
    }

    // Euler angles: three labelled entries (D140). The parser has checked the labels.
    if ( Checker_kind( c, site.unit, first ) == NODE_PROPERTY )
    {
        for ( uint32_t e = first ; e != 0 ; e = Checker_next( c, site.unit, e ) )
        {
            uint32_t value = Checker_next( c, site.unit, Checker_child( c, site.unit, e ) );
            if ( unitAt != 0 )
            {
                if ( !tryInfer( c, site, value, NULL ) ) return false;
                Dimension none = Dimension_none();
                if ( !tryRequireShape( c, site, value, "an Euler angle under the unit after '|>'", TYPE_SCALAR, &none ) ) return false;
            }
            else
            {
                if ( !tryInfer( c, site, value, &angle ) ) return false;
                if ( !tryRequireShape( c, site, value, "an Euler angle", TYPE_SCALAR, &angle ) ) return false;
            }
        }
        Checker_setValue( c, site.unit, node, TYPE_ORIENTATION, Dimension_none() );
        return true;
    }
    // The parser allows a unit after `|>` on Euler angles only (§2.9).

    if ( count == 1 && Checker_kind( c, site.unit, first ) == NODE_QUATERNION )
    {
        if ( !tryInferQuaternion( c, site, first ) ) return false;
    }
    else if ( count == 1 && Checker_kind( c, site.unit, first ) == NODE_GRID )
    {
        Dimension none = Dimension_none();
        if ( !tryInfer( c, site, first, &none ) ) return false;
        if ( !tryRequireShape( c, site, first, "an orientation's matrix", TYPE_MATRIX, &none ) ) return false;
        if ( !tryCheckRotationMatrix( c, site, first ) ) return false;
    }
    else if ( count == 3 && Checker_kind( c, site.unit, last ) == NODE_STRING )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ),
                               "not implemented yet: a vector diad, whose construction is not settled (§2.9, Appendix B)" );
    }
    else if ( count == 2 )                                       // an axis and an angle
    {
        uint32_t axis = Checker_next( c, site.unit, first );
        if ( !tryInfer( c, site, first, &angle ) ) return false;
        if ( !tryRequireShape( c, site, first, "an axis-angle's first entry", TYPE_SCALAR, &angle ) ) return false;
        if ( !tryInfer( c, site, axis, NULL ) ) return false;
        if ( !tryRequireShape( c, site, axis, "an axis-angle's axis", TYPE_VECTOR, NULL ) ) return false;
        double v[3];
        if ( Checker_staticVector( c, site.unit, axis, v ) && v[0] == 0.0 && v[1] == 0.0 && v[2] == 0.0 )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, axis ), "an axis-angle's axis must not be zero (§2.9, D213)" );
        }
    }
    else if ( count == 4 && Checker_kind( c, site.unit, last ) == NODE_STRING )   // a point triad
    {
        for ( uint32_t e = first ; e != last ; e = Checker_next( c, site.unit, e ) )
        {
            if ( !tryInfer( c, site, e, NULL ) ) return false;
            if ( !tryRequireShape( c, site, e, "a point triad's entry", TYPE_POINT, NULL ) ) return false;
        }
        if ( !tryCheckTriadTag( c, site, last ) ) return false;
        double   p[3][3];
        uint32_t e = first;
        bool     known = true;
        for ( uint32_t i = 0 ; i < 3 ; i++, e = Checker_next( c, site.unit, e ) )
        {
            known = known && Checker_staticPoint( c, site.unit, e, p[i] );
        }
        if ( known && Points_areCollinear( p[0], p[1], p[2] ) )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, first ), "a point triad's three points must not lie on one line "
                                   "or coincide (§2.9, D213)" );
        }
    }
    else
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "an orientation is a matrix, a quaternion, an angle and "
                               "an axis, Euler angles, a point triad or a vector diad (§2.9)" );
    }

    Checker_setValue( c, site.unit, node, TYPE_ORIENTATION, Dimension_none() );
    return true;
}

// `<[ p, o ]>`: a point and an orientation (D149, D193).
static bool tryInferFrame( Checker *c, Site site, uint32_t node )
{
    uint32_t point       = Checker_child( c, site.unit, node );
    uint32_t orientation = Checker_next( c, site.unit, point );
    if ( !tryInfer( c, site, point, NULL ) ) return false;
    if ( !tryRequireShape( c, site, point, "a frame's first entry", TYPE_POINT, NULL ) ) return false;
    if ( !tryInfer( c, site, orientation, NULL ) ) return false;
    if ( !tryRequireShape( c, site, orientation, "a frame's second entry", TYPE_ORIENTATION, NULL ) ) return false;
    Checker_setValue( c, site.unit, node, TYPE_FRAME, Dimension_none() );
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Spatial vectors (D64)
//////////////////////////////////////////////////////////////////////////////

// The unit at the end of a half, or 0: the half is dimensionless (D217).
static uint32_t Checker_halfUnit( const Checker *c, uint32_t unit, uint32_t half )
{
    uint32_t last = Checker_child( c, unit, half );
    while ( Checker_next( c, unit, last ) != 0 ) last = Checker_next( c, unit, last );
    return Checker_kind( c, unit, last ) == NODE_UNIT ? last : 0;
}

// `[| a b c unit ; d e f unit |]`. Each half is a vector with its own unit.
// `wanted`, if given, is the two halves' dimensions, which settle an `lb`.
static bool tryInferSpatial( Checker *c, Site site, uint32_t node, const Dimension *wanted )
{
    Dimension dimensions[2];
    uint32_t  half = Checker_child( c, site.unit, node );
    for ( uint32_t i = 0 ; i < 2 ; i++, half = Checker_next( c, site.unit, half ) )
    {
        uint32_t count = 0;                                      // the parser has checked that it's three
        if ( !tryCheckEntries( c, site, Checker_child( c, site.unit, half ), "a spatial vector", &count ) ) return false;
        Checker_setValue( c, site.unit, half, TYPE_VECTOR, Dimension_none() );

        uint32_t unitNode = Checker_halfUnit( c, site.unit, half );
        if ( unitNode != 0 )
        {
            const Unit *u   = &c->model->units[ site.unit ];
            const Node *run = &u->ast.nodes[ unitNode ];
            Measure     measure;
            UnitError   unitError;
            if ( !tryReadUnitRun( u->tokens.data, run->firstToken, run->lastToken, u->source.text,
                                  wanted != NULL ? &wanted[i] : NULL, &measure, &unitError ) )
            {
                return Checker_failAt( c, site.unit, unitError.token, "%s", unitError.message );
            }
            Checker_value( c, site.unit, half )->dimension = measure.dimension;
            Checker_value( c, site.unit, half )->factor    = measure.factor;
        }
        dimensions[i] = Checker_value( c, site.unit, half )->dimension;
    }
    Checker_setValue( c, site.unit, node, TYPE_SPATIAL, dimensions[0] );
    Checker_value( c, site.unit, node )->rotational = dimensions[1];
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Names
//////////////////////////////////////////////////////////////////////////////

// `name = value, default: v;` (§3.8, D73): `v` stands in for the value, so it
// has the value's type and dimension.
static bool tryCheckDefault( Checker *c, Site site, uint32_t value, uint32_t fallback )
{
    const ValueInfo *v  = Checker_value( c, site.unit, value );
    uint32_t         at = Checker_at( c, site.unit, fallback );
    char             type[64];
    if ( v->type != TYPE_SCALAR )
    {
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, at, "not implemented yet: 'default:' for a %s; only a scalar takes one", type );
    }

    Dimension wanted = v->dimension;
    if ( !tryInfer( c, site, fallback, &wanted ) ) return false;
    const ValueInfo *d = Checker_value( c, site.unit, fallback );
    if ( d->type != TYPE_SCALAR )
    {
        ValueInfo_formatType( d, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, at, "'default:' takes a scalar, as its value is, and this is a %s (§3.8, D73)", type );
    }
    if ( Dimension_equal( &d->dimension, &wanted ) ) return true;

    char want[ DIMENSION_TEXT_SIZE ];
    char got[ DIMENSION_TEXT_SIZE ];
    Dimension_format( &wanted, want, sizeof( want ) );
    Dimension_format( &d->dimension, got, sizeof( got ) );
    return Checker_failAt( c, site.unit, at, "'default:' stands in for a value of dimension %s, and this has dimension %s (§3.8, D73)", want, got );
}

// Check the `=` value of symbol `s`, unless that's already done. It keeps the
// defaults of the scope that declares it, wherever it's first needed.
static bool tryCheckValueSymbol( Checker *c, uint32_t s, uint32_t useUnit, uint32_t useToken )
{
    const Symbol *symbol = &c->model->symbols[s];
    if ( c->symbolState[s] == SYMBOL_CHECKED ) return true;
    if ( c->symbolState[s] == SYMBOL_CHECKING )
    {
        return Checker_failAt( c, useUnit, useToken, "'%.*s' is defined in terms of itself", (int)symbol->length, symbol->name );
    }
    c->symbolState[s] = SYMBOL_CHECKING;

    Site     site      = { symbol->unit, symbol->scope };
    uint32_t statement = symbol->node;
    uint32_t key       = Checker_child( c, site.unit, statement );
    uint32_t items     = Checker_next( c, site.unit, key );
    uint32_t value     = Checker_child( c, site.unit, items );
    if ( !tryInfer( c, site, value, NULL ) ) return false;
    if ( Checker_defaultNode( c, symbol ) != 0 && !tryCheckDefault( c, site, value, Checker_defaultNode( c, symbol ) ) ) return false;

    ValueInfo *named = Checker_value( c, site.unit, statement );
    *named           = *Checker_value( c, site.unit, value );
    named->factor    = 0.0;

    c->symbolState[s] = SYMBOL_CHECKED;
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Maps (§4.6)
//////////////////////////////////////////////////////////////////////////////

// The most axes a map may have here. Three or more are not implemented yet.
#define TYPES_MAX_MAP_AXES 2

// The most entries an axis's grid may have for its order to be checked.
#define TYPES_MAX_AXIS_ENTRIES 256

// The map that symbol `s` defines, through any refinements (D200): its
// symbol, whose `=` statement holds the axis lines.
static uint32_t Checker_mapRoot( const Checker *c, uint32_t s )
{
    for ( uint32_t step = 0 ; step < c->model->symbolCount && c->model->symbols[s].base != 0 ; step++ ) s = c->model->symbols[s].base;
    return s;
}

// The block of a map's `=` statement, `name = map { … }`, or 0.
static uint32_t Checker_mapBlock( const Checker *c, const Symbol *s )
{
    uint32_t key   = Checker_child( c, s->unit, s->node );
    uint32_t value = Checker_next( c, s->unit, key );
    if ( Checker_kind( c, s->unit, value ) != NODE_TYPED_BLOCK ) return 0;
    return Checker_next( c, s->unit, Checker_child( c, s->unit, value ) );
}

static bool Checker_isIn( const Checker *c, uint32_t unit, uint32_t axis )
{
    return Checker_tokenIs( c, unit, Checker_node( c, unit, axis )->token, "in" );
}

// The grid of an axis line: its first item.
static uint32_t Checker_axisGrid( const Checker *c, uint32_t unit, uint32_t axis )
{
    return Checker_child( c, unit, Checker_next( c, unit, Checker_child( c, unit, axis ) ) );
}

// An `in` axis: a 1-D list, strictly increasing when static (§4.6). Sets its length.
static bool tryCheckInAxis( Checker *c, Site site, uint32_t axis, uint32_t *length )
{
    uint32_t grid = Checker_axisGrid( c, site.unit, axis );
    if ( !tryInfer( c, site, grid, NULL ) ) return false;

    const ValueInfo *v = Checker_value( c, site.unit, grid );
    if ( v->type != TYPE_LIST )
    {
        char type[64];
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, grid ), "an 'in' axis takes a 1-D list, and this is a %s (§4.6)", type );
    }
    *length = v->rows;

    double   entries[ TYPES_MAX_AXIS_ENTRIES ];
    uint32_t count = 0;
    if ( !Checker_staticList( c, site.unit, grid, entries, TYPES_MAX_AXIS_ENTRIES, &count ) ) return true;   // a run-time matter
    for ( uint32_t i = 1 ; i < count ; i++ )
    {
        if ( !( entries[i] > entries[ i - 1 ] ) )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, grid ), "an 'in' axis is strictly increasing, "
                                   "and entry %u of this one is not above entry %u (§4.6)", i + 1, i );
        }
    }
    return true;
}

// The `out` grid: its shape follows the `in` axes, in order (§4.6, D160).
static bool tryCheckOutAxis( Checker *c, Site site, uint32_t axis, const uint32_t *lengths, uint32_t axes )
{
    uint32_t grid = Checker_axisGrid( c, site.unit, axis );
    if ( !tryInfer( c, site, grid, NULL ) ) return false;

    const ValueInfo *v  = Checker_value( c, site.unit, grid );
    uint32_t         at = Checker_at( c, site.unit, grid );
    char             type[64];
    ValueInfo_formatType( v, type, sizeof( type ) );
    if ( axes == 1 && ( v->type != TYPE_LIST || v->rows != lengths[0] ) )
    {
        return Checker_failAt( c, site.unit, at, "this map's one axis has %u entries, so its 'out' is a list[%u], and this is a %s (§4.6)",
                               lengths[0], lengths[0], type );
    }
    if ( axes == 2 && ( v->type != TYPE_GRID || v->rows != lengths[0] || v->columns != lengths[1] ) )
    {
        return Checker_failAt( c, site.unit, at, "this map's axes have %u and %u entries, so its 'out' is a grid[%ux%u], "
                               "rows along the first axis, and this is a %s (§4.6, D160)", lengths[0], lengths[1], lengths[0], lengths[1], type );
    }
    return true;
}

// Check the map that symbol `s` defines, and record it on its statement as a
// map whose dimension is its `out` grid's, with one row per `in` axis.
static bool tryCheckMapSymbol( Checker *c, uint32_t s, uint32_t useUnit, uint32_t useToken )
{
    const Symbol *symbol = &c->model->symbols[s];
    if ( c->symbolState[s] == SYMBOL_CHECKED ) return true;
    if ( c->symbolState[s] == SYMBOL_CHECKING )
    {
        return Checker_failAt( c, useUnit, useToken, "'%.*s' is defined in terms of itself", (int)symbol->length, symbol->name );
    }
    c->symbolState[s] = SYMBOL_CHECKING;

    ValueInfo *named = Checker_value( c, symbol->unit, symbol->node );
    if ( symbol->base != 0 )
    {
        // A refinement sets only labels, and keeps its base's axes (D200).
        if ( !tryCheckMapSymbol( c, symbol->base, symbol->unit, symbol->token ) ) return false;
        const Symbol *base = &c->model->symbols[ symbol->base ];
        *named = *Checker_value( c, base->unit, base->node );
        c->symbolState[s] = SYMBOL_CHECKED;
        return true;
    }

    Site     site  = { symbol->unit, symbol->scope };
    uint32_t block = Checker_mapBlock( c, symbol );
    uint32_t lengths[ TYPES_MAX_MAP_AXES ] = { 0, 0 };
    uint32_t axes  = 0;
    uint32_t out   = 0;
    for ( uint32_t a = Checker_child( c, site.unit, block ) ; a != 0 ; a = Checker_next( c, site.unit, a ) )
    {
        if ( Checker_kind( c, site.unit, a ) != NODE_AXIS ) continue;   // `interp:` and `edges:` are labels
        if ( !Checker_isIn( c, site.unit, a ) )
        {
            out = a;
            continue;
        }
        if ( axes == TYPES_MAX_MAP_AXES )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, a ), "not implemented yet: a map over 3 or more axes" );
        }
        if ( !tryCheckInAxis( c, site, a, &lengths[ axes ] ) ) return false;
        axes++;
    }
    if ( !tryCheckOutAxis( c, site, out, lengths, axes ) ) return false;

    Checker_setValue( c, site.unit, symbol->node, TYPE_MAP, Checker_value( c, site.unit, Checker_axisGrid( c, site.unit, out ) )->dimension );
    named->rows       = axes;
    c->symbolState[s] = SYMBOL_CHECKED;
    return true;
}

static bool tryInferName( Checker *c, Site site, uint32_t node )
{
    const NodeInfo *info = Checker_info( c, site.unit, node );
    uint32_t        at   = Checker_at( c, site.unit, node );
    if ( info->role != ROLE_REFERENCE )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: a name in this position" );
    }

    const Symbol *symbol = &c->model->symbols[ info->symbol ];
    switch ( symbol->kind )
    {
    case SYM_BUILTIN_VALUE:
    {
        const BuiltinValue *builtin = Catalog_findBuiltinValue( symbol->name, symbol->length );
        if ( builtin == NULL || builtin->type == TYPE_NONE ) break;
        Checker_setValue( c, site.unit, node, builtin->type, ExpectedDimension_value( builtin->dimension ) );
        return true;
    }

    case SYM_VALUE:
    {
        if ( !tryCheckValueSymbol( c, info->symbol, site.unit, at ) ) return false;
        ValueInfo *v = Checker_value( c, site.unit, node );
        *v = *Checker_value( c, symbol->unit, symbol->node );
        return true;
    }

    case SYM_DEFINITION:
    {
        if ( symbol->type != &Catalog_map ) break;
        if ( !tryCheckMapSymbol( c, info->symbol, site.unit, at ) ) return false;
        ValueInfo *v = Checker_value( c, site.unit, node );
        *v = *Checker_value( c, symbol->unit, symbol->node );
        return true;
    }

    case SYM_OPEN:                                               // dimensionless: no basis yet (D217)
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, Dimension_none() );
        return true;

    case SYM_BODY:
        return Checker_failAt( c, site.unit, at, "a body is never read directly; read a port of its placed geometry, "
                                                 "as in %.*s.cg.pos (§4.8, D94)", (int)symbol->length, symbol->name );

    default:
        break;
    }
    return Checker_failAt( c, site.unit, at, "not implemented yet: '%.*s' used as a value", (int)symbol->length, symbol->name );
}

//////////////////////////////////////////////////////////////////////////////
// Paths: ports and components (§4.8)
//////////////////////////////////////////////////////////////////////////////

// What the part of a path read so far is.
enum PathState
{
    PATH_VALUE,                  // a value; `.x`, `.y` and `.z` read a point's or vector's components
    PATH_PLACED_POINT,           // a point fixed to a body, read through its ports (D94)
    PATH_PLACED_FRAME,           // a frame fixed to a body: the point ports, plus .att and .angvel
};

// The most segments a path may have after its first name.
#define TYPES_MAX_PATH 8

static bool Checker_isWord( const Checker *c, uint32_t unit, uint32_t name, const char *word )
{
    return Checker_tokenIs( c, unit, Checker_node( c, unit, name )->token, word );
}

// The symbol with this name in this one scope, of any kind, or 0.
static uint32_t Checker_findInScope( const Checker *c, uint32_t scope, const char *name, uint32_t length )
{
    for ( uint32_t s = c->model->scopes[ scope ].firstSymbol ; s != 0 ; s = c->model->symbols[ s ].next )
    {
        const Symbol *symbol = &c->model->symbols[ s ];
        if ( symbol->length == length && memcmp( symbol->name, name, length ) == 0 ) return s;
    }
    return 0;
}

// A point or frame named in a body is placed on it (§3.6, D94).
static PathState Checker_placedState( const Symbol *s, const ValueInfo *v, const Model *m )
{
    if ( m->scopes[ s->scope ].kind != SCOPE_BODY ) return PATH_VALUE;
    if ( v->type == TYPE_POINT ) return PATH_PLACED_POINT;
    if ( v->type == TYPE_FRAME ) return PATH_PLACED_FRAME;
    return PATH_VALUE;
}

// `joint.dof.level`, read as a measurement: .pos, .vel or .acc (§4.8).
static bool tryInferDofPath( Checker *c, Site site, uint32_t node, const Symbol *joint, const uint32_t *names, uint32_t count )
{
    uint32_t    length;
    const char *dofName = Checker_text( c, site.unit, Checker_node( c, site.unit, names[0] )->token, &length );
    const DofInfo *dof  = ElementInfo_findDof( joint->type, dofName, length );
    if ( dof == NULL )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[0] ), "'%.*s' is a %s, which has no addressable DOF '%.*s' (§4.3)",
                               (int)joint->length, joint->name, joint->type->name, (int)length, dofName );
    }
    if ( count < 2 )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "a DOF is read through .pos, .vel or .acc (§4.8)" );
    }

    int       power = 0;
    uint32_t  level = names[1];
    if      ( Checker_isWord( c, site.unit, level, "pos" ) ) power = 0;
    else if ( Checker_isWord( c, site.unit, level, "vel" ) ) power = -1;
    else if ( Checker_isWord( c, site.unit, level, "acc" ) ) power = -2;
    else
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, level ), "a DOF is read through .pos, .vel or .acc; "
                               ".force and .torque are driver levels (§3.7, §4.8)" );
    }
    if ( count > 2 )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[2] ), "a DOF's level is a scalar, which has no members (§4.8)" );
    }

    Dimension dimension = dof->rotational ? Dimension_make( 0, 0, power, 1 ) : Dimension_make( 1, 0, power, 0 );
    Checker_setValue( c, site.unit, node, TYPE_SCALAR, dimension );
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Controllers (§3.9, §4.7)
//////////////////////////////////////////////////////////////////////////////

// The most thresholds a shift_logic may have.
#define TYPES_MAX_THRESHOLDS 32

static bool tryCheckElementValue( Checker *c, Site site, uint32_t value );

// What a controller's port takes or gives: its basis's dimension, and the
// factor that takes a number in that basis to SI. Its basis must be read.
static Dimension Checker_portBasis( const Checker *c, const Symbol *s, const PortInfo *port, double *factor )
{
    if ( port->node == 0 )
    {
        *factor = 1.0;
        return ExpectedDimension_value( port->dimension );
    }
    const ValueInfo *v = Checker_value( c, s->unit, port->node );
    *factor = v->factor;
    return v->dimension;
}

// A value in a law, where a bare number is in its port's basis (D79, D234):
// a number, a list, or a sum of them. Anything else is inferred as usual, and
// carries its own unit.
static bool tryInferInBasis( Checker *c, Site site, uint32_t node, const Dimension *dimension, double factor )
{
    if ( !Checker_takesDimension( c, site.unit, node ) ) return tryInfer( c, site, node, dimension );

    NodeKind kind = Checker_kind( c, site.unit, node );
    if ( kind == NODE_UNARY || kind == NODE_BINARY )
    {
        for ( uint32_t n = Checker_child( c, site.unit, node ) ; n != 0 ; n = Checker_next( c, site.unit, n ) )
        {
            if ( !tryInferInBasis( c, site, n, dimension, factor ) ) return false;
        }
        Checker_setValue( c, site.unit, node, Checker_value( c, site.unit, Checker_child( c, site.unit, node ) )->type, *dimension );
        return true;
    }
    if ( !tryInfer( c, site, node, NULL ) ) return false;
    ValueInfo *v = Checker_value( c, site.unit, node );
    if ( Dimension_isNone( dimension ) ) return true;
    v->dimension = *dimension;
    v->factor    = factor;
    return true;
}

static bool Checker_failDimension( Checker *c, uint32_t unit, uint32_t node, const char *what, const Dimension *wanted )
{
    char want[ DIMENSION_TEXT_SIZE ];
    char got[ DIMENSION_TEXT_SIZE ];
    Dimension_format( wanted, want, sizeof( want ) );
    Dimension_format( &Checker_value( c, unit, node )->dimension, got, sizeof( got ) );
    return Checker_failAt( c, unit, Checker_at( c, unit, node ), "%s has dimension %s, and this has dimension %s (§4.7, D79)", what, want, got );
}

static const PortInfo *Checker_guardPort( const Checker *c, const Symbol *s, uint32_t node )
{
    if ( Checker_info( c, s->unit, node )->role != ROLE_PORT ) return NULL;
    uint32_t    length;
    const char *text = Checker_text( c, s->unit, Checker_node( c, s->unit, node )->token, &length );
    return ElementInfo_findPort( s->type, text, length );
}

// One side of a comparison in a guard: an input, a label of `bool` or a number.
static bool tryCheckGuardSide( Checker *c, const Symbol *s, uint32_t node )
{
    uint32_t        unit = s->unit;
    const PortInfo *port = Checker_guardPort( c, s, node );
    if ( port != NULL )
    {
        double    factor;
        Dimension dimension = Checker_portBasis( c, s, port, &factor );
        Checker_setValue( c, unit, node, port->kind == PORT_BOOL ? TYPE_BOOL : TYPE_SCALAR, dimension );
        return true;
    }
    if ( Checker_info( c, unit, node )->role == ROLE_LABEL )
    {
        Checker_setValue( c, unit, node, TYPE_BOOL, Dimension_none() );
        return true;
    }
    uint32_t number = node;
    if ( Checker_kind( c, unit, node ) == NODE_UNARY && !Checker_tokenIs( c, unit, Checker_node( c, unit, node )->token, "not" ) )
    {
        number = Checker_child( c, unit, node );
    }
    NodeKind kind = Checker_kind( c, unit, number );
    if ( kind == NODE_NUMBER || ( kind == NODE_QUANTITY && Checker_kind( c, unit, Checker_child( c, unit, number ) ) == NODE_NUMBER ) ) return true;
    return Checker_failAt( c, unit, Checker_at( c, unit, node ), "not implemented yet: arithmetic in a guard; each side of a comparison is "
                           "an input or a number, so compute it in 'signals' and bind it to an input (§4.7)" );
}

// `sr > 0.92`, `on == true`: a bare number is in the unit of the input beside it (D234).
static bool tryCheckComparison( Checker *c, const Symbol *s, uint32_t node )
{
    uint32_t unit    = s->unit;
    uint32_t side[2] = { Checker_child( c, unit, node ), 0 };
    side[1] = Checker_next( c, unit, side[0] );
    const PortInfo *port[2];
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        port[i] = Checker_guardPort( c, s, side[i] );
        if ( !tryCheckGuardSide( c, s, side[i] ) ) return false;
    }
    uint32_t token = Checker_node( c, unit, node )->token;
    if ( port[0] == NULL && port[1] == NULL )
    {
        return Checker_failAt( c, unit, Checker_at( c, unit, node ), "a comparison in a guard reads at least one input, and this has two constants (§4.7)" );
    }

    bool isBool[2];
    for ( uint32_t i = 0 ; i < 2 ; i++ ) isBool[i] = Checker_value( c, unit, side[i] )->type == TYPE_BOOL;
    if ( isBool[0] != isBool[1] )
    {
        return Checker_failAt( c, unit, token, "this compares a 'bool' with a number (§3.4, §4.7)" );
    }
    TokenKind op = Checker_operatorKind( c, unit, node );
    if ( isBool[0] && op != TOK_EQUAL_EQUAL && op != TOK_BANG_EQUAL )
    {
        return Checker_failAt( c, unit, token, "'bool's are compared only with '==' and '!=' (§3.4)" );
    }

    for ( uint32_t i = 0 ; i < 2 && !isBool[0] ; i++ )
    {
        if ( port[i] == NULL ) continue;
        double    factor;
        Dimension dimension = Checker_portBasis( c, s, port[i], &factor );
        Site      site      = { unit, s->scope };
        uint32_t  other     = side[ 1 - i ];
        if ( port[ 1 - i ] == NULL && !tryInferInBasis( c, site, other, &dimension, factor ) ) return false;
        if ( Dimension_equal( &Checker_value( c, unit, other )->dimension, &dimension ) ) continue;
        char what[96];
        snprintf( what, sizeof( what ), "the input '%s'", port[i]->name );
        return Checker_failDimension( c, unit, other, what, &dimension );
    }
    Checker_setValue( c, unit, node, TYPE_BOOL, Dimension_none() );
    return true;
}

// A guard (§2.8, §4.7): comparisons and `bool` inputs, joined by `and`, `or` and `not`.
static bool tryCheckGuard( Checker *c, const Symbol *s, uint32_t node )
{
    uint32_t unit  = s->unit;
    uint32_t token = Checker_node( c, unit, node )->token;
    NodeKind kind  = Checker_kind( c, unit, node );
    if ( kind == NODE_UNARY && Checker_tokenIs( c, unit, token, "not" ) )
    {
        if ( !tryCheckGuard( c, s, Checker_child( c, unit, node ) ) ) return false;
        Checker_setValue( c, unit, node, TYPE_BOOL, Dimension_none() );
        return true;
    }
    if ( kind == NODE_BINARY && ( Checker_tokenIs( c, unit, token, "and" ) || Checker_tokenIs( c, unit, token, "or" ) ) )
    {
        uint32_t left = Checker_child( c, unit, node );
        if ( !tryCheckGuard( c, s, left ) || !tryCheckGuard( c, s, Checker_next( c, unit, left ) ) ) return false;
        Checker_setValue( c, unit, node, TYPE_BOOL, Dimension_none() );
        return true;
    }
    if ( kind == NODE_BINARY )
    {
        TokenKind op = Checker_operatorKind( c, unit, node );
        if ( op == TOK_LANGLE || op == TOK_RANGLE || op == TOK_LANGLE_EQUAL || op == TOK_RANGLE_EQUAL
             || op == TOK_EQUAL_EQUAL || op == TOK_BANG_EQUAL ) return tryCheckComparison( c, s, node );
    }

    if ( ( kind != NODE_NAME && kind != NODE_NUMBER && kind != NODE_QUANTITY ) || !tryCheckGuardSide( c, s, node ) )
    {
        if ( kind == NODE_NAME ) return false;
        return Checker_failAt( c, unit, Checker_at( c, unit, node ), "a guard is a comparison, as 'speed > 1200', or a 'bool' input (§4.7)" );
    }
    if ( Checker_value( c, unit, node )->type == TYPE_BOOL ) return true;
    return Checker_failAt( c, unit, Checker_at( c, unit, node ), "a guard is true or false, and this is a number; compare it, as in 'speed > 1200' (§4.7)" );
}

// An fsm's guards, and the values its states give its outputs (§4.7, D157, D167).
static bool tryCheckFsm( Checker *c, uint32_t index )
{
    const Symbol *s      = &c->model->symbols[ index ];
    uint32_t      unit   = s->unit;
    Site          site   = { unit, s->scope };
    uint32_t      states = Model_findFsmBlock( c->model, index, "states" );
    for ( uint32_t state = Checker_child( c, unit, states ) ; state != 0 ; state = Checker_next( c, unit, state ) )
    {
        uint32_t block = Checker_next( c, unit, Checker_child( c, unit, state ) );
        for ( uint32_t e = Checker_child( c, unit, block ) ; e != 0 ; e = Checker_next( c, unit, e ) )
        {
            uint32_t first = Checker_child( c, unit, e );
            if ( Checker_kind( c, unit, e ) == NODE_WHEN )
            {
                if ( !tryCheckGuard( c, s, first ) ) return false;
                continue;
            }

            uint32_t        length;
            const char     *text  = Checker_text( c, unit, Checker_node( c, unit, first )->token, &length );
            const PortInfo *port  = ElementInfo_findPort( s->type, text, length );
            uint32_t        value = Model_propertyValue( c->model, unit, e );
            if ( port->kind == PORT_BOOL_OUTPUT )
            {
                Checker_setValue( c, unit, value, TYPE_BOOL, Dimension_none() );
                continue;
            }
            double    factor;
            double    number;
            Dimension dimension = Checker_portBasis( c, s, port, &factor );
            if ( !tryInferInBasis( c, site, value, &dimension, factor ) ) return false;
            const ValueInfo *v = Checker_value( c, unit, value );
            if ( v->type != TYPE_SCALAR )
            {
                char type[64];
                ValueInfo_formatType( v, type, sizeof( type ) );
                return Checker_failAt( c, unit, Checker_at( c, unit, value ), "the output '%s' takes a number, and this is a %s (§4.7)", port->name, type );
            }
            if ( !Dimension_equal( &v->dimension, &dimension ) )
            {
                char what[96];
                snprintf( what, sizeof( what ), "the output '%s'", port->name );
                return Checker_failDimension( c, unit, value, what, &dimension );
            }
            if ( !Checker_staticScalar( c, unit, value, &number ) || !isfinite( number ) )
            {
                return Checker_failAt( c, unit, Checker_at( c, unit, value ), "a state gives '%s' a constant, and this isn't known before the run (§4.7, D78)", port->name );
            }
        }
    }
    return true;
}

// A shift_logic's thresholds, in SI (§4.7, D68, D81, D233).
static bool tryCheckShiftLogic( Checker *c, uint32_t index )
{
    static const char *names[2] = { "up", "down" };

    const Symbol *s    = &c->model->symbols[ index ];
    uint32_t      unit = s->unit;
    Site          site = { unit, s->scope };
    double        list[2][ TYPES_MAX_THRESHOLDS ];
    uint32_t      count[2];
    uint32_t      nodes[2];
    double        factor;
    Dimension     dimension = Checker_portBasis( c, s, &s->type->ports[0], &factor );
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        nodes[i] = Model_propertyValue( c->model, unit, Model_findProperty( c->model, index, names[i] ) );
        if ( !tryInferInBasis( c, site, nodes[i], &dimension, factor ) ) return false;
        if ( !Dimension_equal( &Checker_value( c, unit, nodes[i] )->dimension, &dimension ) )
        {
            char what[64];
            snprintf( what, sizeof( what ), "'%s:' takes speeds in the 'speed:' basis, which", names[i] );
            return Checker_failDimension( c, unit, nodes[i], what, &dimension );
        }
        if ( Checker_value( c, unit, nodes[i] )->rows > TYPES_MAX_THRESHOLDS )
        {
            return Checker_failAt( c, unit, Checker_at( c, unit, nodes[i] ), "not implemented yet: more than %d thresholds", TYPES_MAX_THRESHOLDS );
        }
        bool known = Checker_staticList( c, unit, nodes[i], list[i], TYPES_MAX_THRESHOLDS, &count[i] );
        for ( uint32_t k = 0 ; known && k < count[i] ; k++ ) known = isfinite( list[i][k] );
        if ( !known ) return Checker_failAt( c, unit, Checker_at( c, unit, nodes[i] ), "'%s:' takes constants, known before the run (§4.7)", names[i] );
    }
    if ( count[0] == 0 || count[0] != count[1] )
    {
        return Checker_failAt( c, unit, Checker_at( c, unit, nodes[1] ), "'up:' has %u and 'down:' has %u; each takes one threshold between each pair "
                               "of gears, so G-1 for G gears (§4.7, D68)", count[0], count[1] );
    }
    for ( uint32_t k = 0 ; k + 1 < count[0] ; k++ )
    {
        if ( list[1][k] < list[0][ k + 1 ] ) continue;
        return Checker_failAt( c, unit, Checker_at( c, unit, nodes[1] ), "in gear %u, the downshift is at %g and the upshift at %g, so both could be due at "
                               "one speed; the downshift must be the slower (§4.7, D233)", k + 2, list[1][k] / factor, list[0][ k + 1 ] / factor );
    }
    return true;
}

// A pid's gains and limits (§4.7, D79, D235, D236).
static bool tryCheckPid( Checker *c, uint32_t index )
{
    static const char *names[3] = { "kp", "ki", "kd" };

    const Symbol *s    = &c->model->symbols[ index ];
    uint32_t      unit = s->unit;
    Site          site = { unit, s->scope };
    double        gain = 0;
    uint32_t      node = 0;
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        node = Model_propertyValue( c->model, unit, Model_findProperty( c->model, index, names[i] ) );
        if ( Checker_staticScalar( c, unit, node, &gain ) && isfinite( gain ) ) continue;
        return Checker_failAt( c, unit, Checker_at( c, unit, node ), "'%s:' takes a constant, known before the run (§4.7)", names[i] );
    }
    if ( gain != 0 && Model_isContinuous( c->model, index ) )
    {
        return Checker_failAt( c, unit, Checker_at( c, unit, node ), "a 'continuous' pid has no samples to take a slope from, so its 'kd:' is 0; "
                               "sample it, as with 'update: 100 Hz;', or drop the derivative (§4.7, D236)" );
    }

    uint32_t limits = Model_findProperty( c->model, index, "limits" );
    if ( limits == 0 ) return true;
    limits = Model_propertyValue( c->model, unit, limits );
    if ( Checker_kind( c, unit, limits ) != NODE_BINARY || Checker_operatorKind( c, unit, limits ) != TOK_DOT_DOT )
    {
        return Checker_failAt( c, unit, Checker_at( c, unit, limits ), "'limits:' takes a range, as in '0 .. 1' (§4.7)" );
    }
    double    factor;
    double    bound[2];
    Dimension dimension = Checker_portBasis( c, s, &s->type->ports[2], &factor );
    node = Checker_child( c, unit, limits );
    for ( uint32_t i = 0 ; i < 2 ; i++, node = Checker_next( c, unit, node ) )
    {
        if ( !tryInferInBasis( c, site, node, &dimension, factor ) ) return false;
        if ( Checker_value( c, unit, node )->type != TYPE_SCALAR )
        {
            char type[64];
            ValueInfo_formatType( Checker_value( c, unit, node ), type, sizeof( type ) );
            return Checker_failAt( c, unit, Checker_at( c, unit, node ), "'limits:' takes two numbers, and this is a %s (§4.7)", type );
        }
        if ( !Dimension_equal( &Checker_value( c, unit, node )->dimension, &dimension ) )
        {
            return Checker_failDimension( c, unit, node, "'limits:' is in the 'output:' basis, which", &dimension );
        }
        if ( Checker_staticScalar( c, unit, node, &bound[i] ) && isfinite( bound[i] ) ) continue;
        return Checker_failAt( c, unit, Checker_at( c, unit, node ), "'limits:' takes constants, known before the run (§4.7)" );
    }
    if ( bound[0] < bound[1] ) return true;
    return Checker_failAt( c, unit, Checker_at( c, unit, limits ), "'limits:' runs from the lower limit to the higher, and this runs from %g to %g (§4.7)",
                           bound[0] / factor, bound[1] / factor );
}

// Check controller `index`, unless that's already done. A driver may read one
// of its ports before its declaration is reached.
static bool tryCheckController( Checker *c, uint32_t index, uint32_t useUnit, uint32_t useToken )
{
    const Symbol *s = &c->model->symbols[ index ];
    if ( c->symbolState[ index ] == SYMBOL_CHECKED ) return true;
    if ( c->symbolState[ index ] == SYMBOL_CHECKING )
    {
        return Checker_failAt( c, useUnit, useToken, "'%.*s' is defined in terms of itself", (int)s->length, s->name );
    }
    c->symbolState[ index ] = SYMBOL_CHECKING;

    const Unit *u = &c->model->units[ s->unit ];
    for ( uint32_t p = 0 ; p < s->type->portCount ; p++ )
    {
        uint32_t node = s->type->ports[p].node;
        if ( node == 0 ) continue;
        const Node *run = &u->ast.nodes[ node ];
        Measure     measure;
        UnitError   unitError;
        if ( !tryReadUnitRun( u->tokens.data, run->firstToken, run->lastToken, u->source.text, NULL, &measure, &unitError ) )
        {
            return Checker_failAt( c, s->unit, unitError.token, "%s", unitError.message );
        }
        Checker_setValue( c, s->unit, node, TYPE_SCALAR, measure.dimension );
        Checker_value( c, s->unit, node )->factor = measure.factor;
    }

    Site site = { s->unit, s->scope };
    if ( !tryCheckElementValue( c, site, Checker_next( c, s->unit, Checker_child( c, s->unit, s->node ) ) ) ) return false;
    bool ok = false;
    if ( ElementInfo_isPid( s->type ) ) ok = tryCheckPid( c, index );
    else if ( Model_isContinuous( c->model, index ) )
    {
        uint32_t update = Model_propertyValue( c->model, s->unit, Model_findProperty( c->model, index, "update" ) );
        return Checker_failAt( c, s->unit, Checker_at( c, s->unit, update ), "this controller is sampled, so its 'update:' takes a frequency or a "
                               "period, as in '50 Hz' or '20 ms', and not 'continuous' (§4.7, D77)" );
    }
    else ok = ElementInfo_isFsm( s->type ) ? tryCheckFsm( c, index ) : tryCheckShiftLogic( c, index );
    if ( !ok ) return false;
    c->symbolState[ index ] = SYMBOL_CHECKED;
    return true;
}

// `component.port`, one of a controller's outputs (§4.7).
static bool tryInferControllerPort( Checker *c, Site site, uint32_t node, const Symbol *s, const PortInfo *port, uint32_t count )
{
    uint32_t at    = Checker_at( c, site.unit, node );
    uint32_t index = (uint32_t)( s - c->model->symbols );
    if ( port->kind == PORT_SIGNAL || port->kind == PORT_BOOL )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: reading '%.*s.%s', a signal input", (int)s->length, s->name, port->name );
    }
    if ( count > 1 ) return Checker_failAt( c, site.unit, at, "'%.*s.%s' is a signal, which has no members (§4.7)", (int)s->length, s->name, port->name );
    if ( !tryCheckController( c, index, site.unit, at ) ) return false;

    double    factor;
    Dimension dimension = Checker_portBasis( c, s, port, &factor );
    ValueType type      = port->kind == PORT_BOOL_OUTPUT ? TYPE_BOOL : port->kind == PORT_GEAR_OUTPUT ? TYPE_GEAR : TYPE_SCALAR;
    Checker_setValue( c, site.unit, node, type, dimension );
    if ( type == TYPE_GEAR )
    {
        uint32_t up = Model_propertyValue( c->model, s->unit, Model_findProperty( c->model, index, "up" ) );
        Checker_value( c, site.unit, node )->rows = Checker_value( c, s->unit, up )->rows + 1;
    }
    return true;
}

// The port of `component` that a path's first segment names. Reports one it
// doesn't have (§4.5).
static const PortInfo *Checker_port( Checker *c, uint32_t unit, const Symbol *component, uint32_t name )
{
    uint32_t        length;
    const char     *text = Checker_text( c, unit, Checker_node( c, unit, name )->token, &length );
    const PortInfo *port = ElementInfo_findPort( component->type, text, length );
    if ( port == NULL && component->type == &Catalog_tire && ElementInfo_findPort( &Catalog_tireOmbd, text, length ) != NULL )
    {
        Checker_failAt( c, unit, Checker_at( c, unit, name ), "'%.*s' is a basic tire, which has no contact patch, so it has no '%.*s'; only a "
                        "'tire_ombd' reports that (§4.8, D263)", (int)component->length, component->name, (int)length, text );
        return NULL;
    }
    if ( port == NULL )
    {
        Checker_failAt( c, unit, Checker_at( c, unit, name ), "the %s '%.*s' has no port '%.*s' (§4.5)",
                        component->type->name, (int)component->length, component->name, (int)length, text );
        return NULL;
    }
    if ( !Model_hasPort( c->model, (uint32_t)( component - c->model->symbols ), port ) )
    {
        Checker_failAt( c, unit, Checker_at( c, unit, name ), "the %s '%.*s' has the port '%s' only with a '%s:' block, and it has none (§4.5, D74)",
                        component->type->name, (int)component->length, component->name, port->name, port->property );
        return NULL;
    }
    return port;
}

// `component.port…`: a rotational port is read through `.speed`, the spin
// about the port's axis relative to the component's own case (§4.8, D223, D225).
static bool tryInferPortPath( Checker *c, Site site, uint32_t node, const Symbol *component, const PortInfo *port,
                              const uint32_t *names, uint32_t count )
{
    uint32_t at = Checker_at( c, site.unit, node );
    if ( ElementInfo_isController( component->type ) ) return tryInferControllerPort( c, site, node, component, port, count );
    if ( port->kind == PORT_FRAME )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: reading the frame '%.*s.%s'", (int)component->length, component->name, port->name );
    }
    if ( port->kind == PORT_READING )                            // a tire's (§4.8, D240)
    {
        if ( count > 1 )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[1] ), "'%.*s.%s' is a scalar, which has no members (§4.8)",
                                   (int)component->length, component->name, port->name );
        }
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, ExpectedDimension_value( port->dimension ) );
        return true;
    }
    if ( port->kind != PORT_ROTATIONAL )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: reading '%.*s.%s', a signal input",
                               (int)component->length, component->name, port->name );
    }
    if ( component->caseBody == 0 )
    {
        return Checker_failAt( c, site.unit, at, "'%.*s.%s' has no speed to read: a port's speed is relative to its component's case, and a "
                               "%s has none; read the port of what this one joins (§4.8, D229)", (int)component->length, component->name, port->name,
                               component->type->name );
    }
    if ( count < 2 || !Checker_isWord( c, site.unit, names[1], "speed" ) )
    {
        return Checker_failAt( c, site.unit, count < 2 ? at : Checker_at( c, site.unit, names[1] ),
                               "the rotational port '%.*s.%s' is read through .speed (§4.8, D72)",
                               (int)component->length, component->name, port->name );
    }
    if ( count > 2 )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[2] ), "a port's speed is a scalar, which has no members (§4.8)" );
    }
    Checker_setValue( c, site.unit, node, TYPE_SCALAR, ExpectedDimension_value( DIM_ANGULAR_SPEED ) );
    return true;
}

// `a.b.c`: the ports of a placed point or frame, a joint DOF's levels, a
// component's ports, and the components of a point or vector (§4.8). Bodies are never read
// directly, but `body.cg` and a body's own points and frames are placed.
static bool tryInferAccess( Checker *c, Site site, uint32_t node )
{
    uint32_t names[ TYPES_MAX_PATH ];
    uint32_t count = 0;
    uint32_t base  = node;
    while ( Checker_kind( c, site.unit, base ) == NODE_ACCESS )
    {
        if ( count == TYPES_MAX_PATH ) return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "not implemented yet: a path this long" );
        names[ count++ ] = Checker_next( c, site.unit, Checker_child( c, site.unit, base ) );
        base = Checker_child( c, site.unit, base );
    }
    for ( uint32_t i = 0 ; i < count / 2 ; i++ )                // into reading order
    {
        uint32_t t = names[i];
        names[i] = names[ count - 1 - i ];
        names[ count - 1 - i ] = t;
    }

    const Model *m     = c->model;
    PathState    state = PATH_VALUE;
    ValueInfo    value = {};
    uint32_t     next  = 0;                                      // the first segment not yet read

    const NodeInfo *info = Checker_info( c, site.unit, base );
    const Symbol   *s    = Checker_kind( c, site.unit, base ) == NODE_NAME && info->role == ROLE_REFERENCE
                         ? &m->symbols[ info->symbol ] : NULL;
    if ( s != NULL && s->kind == SYM_INSTANCE && s->type != NULL && s->type->portCount > 0 )
    {
        const PortInfo *port = Checker_port( c, site.unit, s, names[0] );
        if ( port == NULL ) return false;
        if ( port->kind != PORT_BODY ) return tryInferPortPath( c, site, node, s, port, names, count );

        s = &m->symbols[ s->caseBody ];                          // the housing, read like any body (D61)
        if ( count < 2 )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "a body is never read directly; read a port of its "
                                   "placed geometry, as in %.*s.cg.pos (§4.8, D94)", (int)s->length, s->name );
        }
        count--;
        memmove( names, names + 1, count * sizeof( names[0] ) );
    }
    if ( s != NULL && s->kind == SYM_BODY )
    {
        uint32_t    length;
        const char *part = Checker_text( c, site.unit, Checker_node( c, site.unit, names[0] )->token, &length );
        next = 1;
        if ( length == 2 && memcmp( part, "cg", 2 ) == 0 )
        {
            state = PATH_PLACED_POINT;                           // a body's built-in placed point (§3.6)
        }
        else
        {
            uint32_t found = Checker_findInScope( c, s->ownScope, part, length );
            if ( found == 0 || m->symbols[ found ].kind != SYM_VALUE )
            {
                return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[0] ), "the body '%.*s' has no placed point or frame '%.*s' "
                                       "(§3.6, §4.8)", (int)s->length, s->name, (int)length, part );
            }
            const Symbol *placed = &m->symbols[ found ];
            if ( !tryCheckValueSymbol( c, found, site.unit, Checker_at( c, site.unit, names[0] ) ) ) return false;
            state = Checker_placedState( placed, Checker_value( c, placed->unit, placed->node ), m );
            if ( state == PATH_VALUE )
            {
                return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[0] ), "'%.*s' is not a point or frame, so it has no ports (§4.8)",
                                       (int)length, part );
            }
        }
    }
    else if ( s != NULL && s->kind == SYM_INSTANCE && s->type != NULL && s->type->endpointCount > 0 )
    {
        uint32_t        length;
        const char     *text = Checker_text( c, site.unit, Checker_node( c, site.unit, names[0] )->token, &length );
        const PortInfo *load = ElementInfo_findLoad( s->type, text, length );
        if ( load == NULL ) return tryInferDofPath( c, site, node, s, names, count );
        if ( strcmp( s->type->name, "lock" ) == 0 && strcmp( load->name, "torque" ) == 0 && Model_findProperty( m, info->symbol, "at" ) == 0 )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, names[0] ), "the lock '%.*s' has no 'at:', so its torque has no point to be about; "
                                   "write '%.*s: lock, at: P;' (§4.8, D244)", (int)s->length, s->name, (int)s->length, s->name );
        }
        value.type      = TYPE_VECTOR;                           // the joint's whole load (D241)
        value.dimension = ExpectedDimension_value( load->dimension );
        next            = 1;
    }
    else if ( s != NULL && s->kind == SYM_VALUE )
    {
        if ( !tryCheckValueSymbol( c, info->symbol, site.unit, Checker_at( c, site.unit, base ) ) ) return false;
        value = *Checker_value( c, s->unit, s->node );
        state = Checker_placedState( s, &value, m );
    }
    else if ( s != NULL && s->kind != SYM_BUILTIN_VALUE )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, base ), "not implemented yet: the ports of '%.*s'", (int)s->length, s->name );
    }
    else
    {
        if ( !tryInfer( c, site, base, NULL ) ) return false;
        value = *Checker_value( c, site.unit, base );
    }

    for ( ; next < count ; next++ )
    {
        uint32_t name = names[ next ];
        uint32_t at   = Checker_at( c, site.unit, name );
        if ( state != PATH_VALUE )
        {
            bool frame = state == PATH_PLACED_FRAME;
            value = ValueInfo();
            if      ( Checker_isWord( c, site.unit, name, "pos" ) )             { value.type = TYPE_POINT;  value.dimension = Dimension_make( 1, 0,  0, 0 ); }
            else if ( Checker_isWord( c, site.unit, name, "vel" ) )             { value.type = TYPE_VECTOR; value.dimension = Dimension_make( 1, 0, -1, 0 ); }
            else if ( Checker_isWord( c, site.unit, name, "acc" ) )             { value.type = TYPE_VECTOR; value.dimension = Dimension_make( 1, 0, -2, 0 ); }
            else if ( frame && Checker_isWord( c, site.unit, name, "att" ) )    { value.type = TYPE_ORIENTATION; value.dimension = Dimension_none(); }
            else if ( frame && Checker_isWord( c, site.unit, name, "angvel" ) ) { value.type = TYPE_VECTOR; value.dimension = Dimension_make( 0, 0, -1, 1 ); }
            else
            {
                return Checker_failAt( c, site.unit, at, "a placed point has the ports .pos, .vel and .acc, and a placed frame "
                                                         "also .att and .angvel (§4.8)" );
            }
            state = PATH_VALUE;
            continue;
        }

        Checker_coerce( &value, TYPE_VECTOR );
        bool component = Checker_isWord( c, site.unit, name, "x" ) || Checker_isWord( c, site.unit, name, "y" )
                      || Checker_isWord( c, site.unit, name, "z" );
        if ( !component || ( value.type != TYPE_POINT && value.type != TYPE_VECTOR ) )
        {
            char type[64];
            ValueInfo_formatType( &value, type, sizeof( type ) );
            return Checker_failAt( c, site.unit, at, "this is a %s; only a point or a vector has members, .x, .y and .z (§4.8)", type );
        }
        Dimension dimension = value.dimension;
        value = ValueInfo();
        value.type      = TYPE_SCALAR;
        value.dimension = dimension;
    }

    if ( state != PATH_VALUE )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "a placed %s is read through its ports, as in .pos (§4.8)",
                               state == PATH_PLACED_FRAME ? "frame" : "point" );
    }
    Checker_setValue( c, site.unit, node, value.type, value.dimension );
    Checker_value( c, site.unit, node )->rows = value.rows;
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Operators
//////////////////////////////////////////////////////////////////////////////

// Siblings whose units must agree. One that has a dimension of its own goes
// first, so that bare literals beside it can take that dimension (§3.5).
static bool tryInferTogether( Checker *c, Site site, uint32_t first, const Dimension *expected )
{
    uint32_t anchor = first;
    for ( uint32_t n = first ; n != 0 ; n = Checker_next( c, site.unit, n ) )
    {
        if ( !Checker_takesDimension( c, site.unit, n ) )
        {
            anchor = n;
            break;
        }
    }

    if ( !tryInfer( c, site, anchor, expected ) ) return false;

    Dimension shared = Checker_value( c, site.unit, anchor )->dimension;
    for ( uint32_t n = first ; n != 0 ; n = Checker_next( c, site.unit, n ) )
    {
        if ( n != anchor && !tryInfer( c, site, n, &shared ) ) return false;
    }
    return true;
}

static bool tryBinaryOpOf( const Checker *c, uint32_t unit, uint32_t node, BinaryOp *op )
{
    uint32_t token = Checker_node( c, unit, node )->token;
    switch ( Checker_operatorKind( c, unit, node ) )
    {
    case TOK_PLUS:          *op = OP_ADD;      return true;
    case TOK_MINUS:         *op = OP_SUBTRACT; return true;
    case TOK_STAR:          *op = OP_MULTIPLY; return true;
    case TOK_SLASH:         *op = OP_DIVIDE;   return true;
    case TOK_DOT_PRODUCT:   *op = OP_DOT;      return true;
    case TOK_CROSS_PRODUCT: *op = OP_CROSS;    return true;
    case TOK_APPLY:         *op = OP_APPLY;    return true;
    default:
        if ( Checker_tokenIs( c, unit, token, "mod" ) )
        {
            *op = OP_MOD;
            return true;
        }
        return false;
    }
}

static bool tryInferBinary( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    uint32_t token = Checker_node( c, site.unit, node )->token;
    uint32_t left  = Checker_child( c, site.unit, node );
    uint32_t right = Checker_next( c, site.unit, left );

    uint32_t    length;
    const char *spelling = Checker_text( c, site.unit, token, &length );

    BinaryOp op;
    if ( !tryBinaryOpOf( c, site.unit, node, &op ) )
    {
        return Checker_failAt( c, site.unit, token, "not implemented yet: the operator '%.*s'", (int)length, spelling );
    }

    if ( op == OP_ADD || op == OP_SUBTRACT || op == OP_MOD )
    {
        if ( !tryInferTogether( c, site, left, expected ) ) return false;
    }
    else
    {
        if ( !tryInfer( c, site, left, NULL ) || !tryInfer( c, site, right, NULL ) ) return false;
    }

    ValueInfo *l = Checker_value( c, site.unit, left );
    ValueInfo *r = Checker_value( c, site.unit, right );
    Checker_coerce( l, TYPE_VECTOR );
    Checker_coerce( r, TYPE_VECTOR );
    Checker_coerce( l, TYPE_MATRIX );
    Checker_coerce( r, TYPE_MATRIX );

    ValueType     result;
    DimensionRule rule;
    if ( !tryBinaryType( op, l->type, r->type, &result, &rule ) )
    {
        char a[64];
        char b[64];
        ValueInfo_formatType( l, a, sizeof( a ) );
        ValueInfo_formatType( r, b, sizeof( b ) );

        bool affine = ( op == OP_ADD && l->type == TYPE_POINT && r->type == TYPE_POINT )
                   || ( op == OP_MULTIPLY && ( l->type == TYPE_POINT || r->type == TYPE_POINT ) );
        return Checker_failAt( c, site.unit, token, "there is no operation '%.*s' between %s and %s (§3.4%s)", (int)length, spelling,
                               a, b, affine ? "; use avg or mid, D40" : "" );
    }

    Dimension dimension = l->dimension;
    switch ( rule )
    {
    case RULE_SAME:
        if ( !Dimension_equal( &l->dimension, &r->dimension ) )
        {
            char a[ DIMENSION_TEXT_SIZE ];
            char b[ DIMENSION_TEXT_SIZE ];
            Dimension_format( &l->dimension, a, sizeof( a ) );
            Dimension_format( &r->dimension, b, sizeof( b ) );
            return Checker_failAt( c, site.unit, token, "the units of '%.*s' must agree, and these are %s and %s (§3.4)", (int)length, spelling, a, b );
        }
        break;
    case RULE_PRODUCT:
        dimension = Dimension_multiply( &l->dimension, &r->dimension );
        break;
    case RULE_QUOTIENT:
        dimension = Dimension_divide( &l->dimension, &r->dimension );
        break;
    }

    Checker_setValue( c, site.unit, node, result, dimension );
    return true;
}

static bool tryInferUnary( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    uint32_t  token   = Checker_node( c, site.unit, node )->token;
    uint32_t  operand = Checker_child( c, site.unit, node );
    TokenKind kind    = Checker_operatorKind( c, site.unit, node );

    uint32_t    length;
    const char *spelling = Checker_text( c, site.unit, token, &length );

    // Prefix '+' is legal on exactly the types prefix '-' is, with the same
    // result type (D191), so it types as a negation. Its value is the operand's.
    UnaryOp op;
    if ( kind == TOK_MINUS || kind == TOK_PLUS )
    {
        op = UNARY_NEGATE;
        if ( !tryInfer( c, site, operand, expected ) ) return false;
    }
    else if ( kind == TOK_CARET )
    {
        op = UNARY_INVERSE;
        if ( !tryInfer( c, site, operand, NULL ) ) return false;
    }
    else
    {
        return Checker_failAt( c, site.unit, token, "not implemented yet: the operator '%.*s'", (int)length, spelling );
    }

    ValueInfo *v = Checker_value( c, site.unit, operand );
    Checker_coerce( v, TYPE_VECTOR );
    Checker_coerce( v, TYPE_MATRIX );

    ValueType result;
    if ( !tryUnaryType( op, v->type, &result ) )
    {
        char type[64];
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, token, "there is no operation '%.*s' on a %s (§3.4)", (int)length, spelling, type );
    }

    Dimension dimension = v->dimension;
    if ( op == UNARY_INVERSE )
    {
        Dimension none = Dimension_none();
        dimension = Dimension_divide( &none, &v->dimension );

        // A static singular matrix has no inverse (D204).
        double m[9];
        if ( result == TYPE_MATRIX && Checker_staticMatrix( c, site.unit, operand, m ) && Matrix_isSingular( m ) )
        {
            return Checker_failAt( c, site.unit, token, "this matrix is singular, so '^' has no inverse to take (§3.4, D204)" );
        }
    }
    Checker_setValue( c, site.unit, node, result, dimension );
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Calls
//////////////////////////////////////////////////////////////////////////////

// Checked one way for every kind of argument: its type, then its dimension if
// `dimension` is not NULL.
static bool tryRequireValue( Checker *c, Site site, uint32_t node, const char *function, ValueType type, const Dimension *dimension )
{
    const ValueInfo *v  = Checker_value( c, site.unit, node );
    uint32_t         at = Checker_at( c, site.unit, node );
    if ( v->type != type )
    {
        char got[64];
        ValueInfo_formatType( v, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "'%s' takes a %s here, and this is a %s (§4.1)", function, ValueType_name( type ), got );
    }
    if ( dimension != NULL && !Dimension_equal( &v->dimension, dimension ) )
    {
        char want[ DIMENSION_TEXT_SIZE ];
        char got[ DIMENSION_TEXT_SIZE ];
        Dimension_format( dimension, want, sizeof( want ) );
        Dimension_format( &v->dimension, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "'%s' takes dimension %s here, and this has dimension %s (§4.1)", function, want, got );
    }
    return true;
}

// Every argument in the list has `type` and, when given, `dimension`.
static bool tryRequireAll( Checker *c, Site site, uint32_t first, const char *function, ValueType type, const Dimension *dimension )
{
    for ( uint32_t a = first ; a != 0 ; a = Checker_next( c, site.unit, a ) )
    {
        if ( !tryRequireValue( c, site, a, function, type, dimension ) ) return false;
    }
    return true;
}

static bool tryInferCall( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    uint32_t callee = Checker_child( c, site.unit, node );
    uint32_t first  = Checker_next( c, site.unit, callee );
    uint32_t at     = Checker_at( c, site.unit, node );

    const FunctionRow *f = Checker_function( c, site.unit, node );
    if ( f == NULL )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: this function" );
    }

    uint32_t count = 0;
    for ( uint32_t a = first ; a != 0 ; a = Checker_next( c, site.unit, a ) ) count++;
    if ( count < f->minArguments || ( f->maxArguments != 0 && count > f->maxArguments ) )
    {
        if ( f->maxArguments == f->minArguments )
        {
            return Checker_failAt( c, site.unit, at, "'%s' takes %u argument%s, and this has %u (§4.1)", f->name,
                                   f->minArguments, f->minArguments == 1 ? "" : "s", count );
        }
        return Checker_failAt( c, site.unit, at, "'%s' takes at least %u argument%s, and this has %u (§4.1)", f->name,
                               f->minArguments, f->minArguments == 1 ? "" : "s", count );
    }

    Dimension none   = Dimension_none();
    Dimension angle  = Dimension_make( 0, 0, 0, 1 );
    Dimension length = ExpectedDimension_value( DIM_LENGTH );

    switch ( f->rule )
    {
    case FUNCTION_DIAG:                                           // handled as a literal
        break;

    case FUNCTION_CENTROID:
        for ( uint32_t a = first ; a != 0 ; a = Checker_next( c, site.unit, a ) )
        {
            if ( !tryInfer( c, site, a, NULL ) ) return false;
        }
        if ( !tryRequireAll( c, site, first, f->name, TYPE_POINT, &length ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_POINT, length );
        return true;

    case FUNCTION_FRAME:
    {
        uint32_t orientation = Checker_next( c, site.unit, first );
        if ( !tryInfer( c, site, first, NULL ) || !tryInfer( c, site, orientation, NULL ) ) return false;
        if ( !tryRequireValue( c, site, first, f->name, TYPE_POINT, &length ) ) return false;
        if ( !tryRequireValue( c, site, orientation, f->name, TYPE_ORIENTATION, NULL ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_FRAME, none );
        return true;
    }

    case FUNCTION_TRIG:
        if ( !tryInfer( c, site, first, &angle ) ) return false;
        if ( !tryRequireValue( c, site, first, f->name, TYPE_SCALAR, &angle ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, none );
        return true;

    case FUNCTION_INVERSE_TRIG:
    {
        if ( !tryInfer( c, site, first, &none ) ) return false;
        if ( !tryRequireValue( c, site, first, f->name, TYPE_SCALAR, &none ) ) return false;

        // A static argument must lie in [-1, 1] (D205).
        double x;
        if ( Checker_staticScalar( c, site.unit, first, &x ) && ( x < -1.0 || x > 1.0 ) )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, first ), "'%s' takes a value in [-1, 1], and this is %g (§4.1, D205)",
                                   f->name, x );
        }
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, angle );
        return true;
    }

    case FUNCTION_ATAN2:
    {
        if ( !tryInferTogether( c, site, first, NULL ) ) return false;
        Dimension shared = Checker_value( c, site.unit, first )->dimension;
        if ( !tryRequireAll( c, site, first, f->name, TYPE_SCALAR, &shared ) ) return false;

        // `atan2(0, 0)` has no angle (D205).
        double y;
        double x;
        uint32_t second = Checker_next( c, site.unit, first );
        if ( Checker_staticScalar( c, site.unit, first, &y ) && Checker_staticScalar( c, site.unit, second, &x ) && y == 0.0 && x == 0.0 )
        {
            return Checker_failAt( c, site.unit, at, "'atan2' of (0, 0) has no angle (§4.1, D205)" );
        }
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, angle );
        return true;
    }

    case FUNCTION_PLAIN:
        if ( !tryInfer( c, site, first, &none ) ) return false;
        if ( !tryRequireValue( c, site, first, f->name, TYPE_SCALAR, &none ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, none );
        return true;

    case FUNCTION_ABS:
        if ( !tryInfer( c, site, first, expected ) ) return false;
        if ( !tryRequireValue( c, site, first, f->name, TYPE_SCALAR, NULL ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, Checker_value( c, site.unit, first )->dimension );
        return true;

    case FUNCTION_MIN_MAX:
    {
        if ( !tryInferTogether( c, site, first, expected ) ) return false;
        Dimension shared = Checker_value( c, site.unit, first )->dimension;
        if ( !tryRequireAll( c, site, first, f->name, TYPE_SCALAR, &shared ) ) return false;
        Checker_setValue( c, site.unit, node, TYPE_SCALAR, shared );
        return true;
    }
    }
    return Checker_failAt( c, site.unit, at, "not implemented yet: this function" );
}

//////////////////////////////////////////////////////////////////////////////
// Expressions
//////////////////////////////////////////////////////////////////////////////

// Work out the type and dimension of an expression and record them. `expected`
// is the dimension wanted of it, or NULL when nothing is.
static bool tryInfer( Checker *c, Site site, uint32_t node, const Dimension *expected )
{
    NodeKind kind = Checker_kind( c, site.unit, node );
    switch ( kind )
    {
    case NODE_NUMBER:
    case NODE_POINT:
    case NODE_LIST:
    case NODE_GRID:
        return tryInferBareLiteral( c, site, node, expected );

    case NODE_STRING:
        Checker_setValue( c, site.unit, node, TYPE_STRING, Dimension_none() );
        return true;

    case NODE_QUANTITY:
        return tryInferQuantity( c, site, node, expected );

    case NODE_NAME:
        return tryInferName( c, site, node );

    case NODE_UNARY:
        return tryInferUnary( c, site, node, expected );

    case NODE_BINARY:
        return tryInferBinary( c, site, node, expected );

    case NODE_CALL:
        if ( Checker_isDiag( c, site.unit, node ) ) return tryInferBareLiteral( c, site, node, expected );
        return tryInferCall( c, site, node, expected );

    case NODE_QUATERNION:
        return tryInferQuaternion( c, site, node );

    case NODE_ORIENTATION:
        return tryInferOrientation( c, site, node, 0 );

    case NODE_FRAME:
        return tryInferFrame( c, site, node );

    case NODE_SPATIAL:
        return tryInferSpatial( c, site, node, NULL );

    case NODE_ACCESS:
        return tryInferAccess( c, site, node );

    default:
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, node ), "not implemented yet: the type of a %s", NodeKind_name( kind ) );
    }
}

//////////////////////////////////////////////////////////////////////////////
// Properties and statements
//////////////////////////////////////////////////////////////////////////////

// An engine's `torque:` (D57, D160): a map over a dimensionless axis, the
// throttle, and an angular speed, the crank's, in either order. The axes are
// told apart by their dimensions, never by name.
static bool tryCheckTorqueMap( Checker *c, Site site, uint32_t value )
{
    const Symbol *map   = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    Dimension     none  = Dimension_none();
    Dimension     speed = ExpectedDimension_value( DIM_ANGULAR_SPEED );
    uint32_t      axes      = 0;
    uint32_t      throttles = 0;
    uint32_t      speeds    = 0;
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS || !Checker_isIn( c, map->unit, a ) ) continue;
        Dimension axis = Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension;
        axes++;
        if      ( Dimension_equal( &axis, &none ) )  throttles++;
        else if ( Dimension_equal( &axis, &speed ) ) speeds++;
    }
    if ( axes == 2 && throttles == 1 && speeds == 1 ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "an engine's torque map has two 'in' axes, one dimensionless (the "
                           "throttle) and one an angular speed (the crank's), and '%.*s' has %u, with %u dimensionless and %u an angular speed "
                           "(§4.5, D160)", (int)map->length, map->name, axes, throttles, speeds );
}

// A torque converter's curves (D58, D227): each a map over one dimensionless
// axis, the speed ratio.
static bool tryCheckSpeedRatioMap( Checker *c, Site site, uint32_t value, const PropertyInfo *property )
{
    const Symbol *map  = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    uint32_t      axes = 0;
    bool          bare = true;
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS || !Checker_isIn( c, map->unit, a ) ) continue;
        bare = bare && Dimension_isNone( &Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension );
        axes++;
    }
    if ( axes == 1 && bare ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "'%s' takes a map over one dimensionless 'in' axis, the speed ratio, "
                           "and '%.*s' has %s (§4.5, D58)", property->name, (int)map->length, map->name, axes == 1 ? "one with a dimension" : "more than one" );
}

// A TSDA's `force:` (§4.4, D243): one `in` axis, the distance from p1 to p2.
static bool tryCheckForceMap( Checker *c, Site site, uint32_t value )
{
    const Symbol *map    = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    Dimension     length = ExpectedDimension_value( DIM_LENGTH );
    uint32_t      axes   = 0;
    bool          fits   = true;
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS || !Checker_isIn( c, map->unit, a ) ) continue;
        fits = fits && Dimension_equal( &Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension, &length );
        axes++;
    }
    if ( axes == 1 && fits ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "'force' takes a map over one 'in' axis, the length from p1 to p2, "
                           "and '%.*s' has %s (§4.4, D243)", (int)map->length, map->name, axes == 1 ? "one that isn't a length" : "more than one" );
}

// A TSDA's `damping:` as a curve (§4.4, D245): the force over how fast p1 and p2
// move apart, and over the distance between them when a second axis gives it. The
// axes are told apart by their dimensions (D160).
static bool tryCheckDampingMap( Checker *c, Site site, uint32_t value )
{
    const Symbol *map     = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    uint32_t      at      = Checker_at( c, site.unit, value );
    Dimension     length  = ExpectedDimension_value( DIM_LENGTH );
    Dimension     time    = ExpectedDimension_value( DIM_TIME );
    Dimension     speed   = Dimension_divide( &length, &time );
    Dimension     force   = ExpectedDimension_value( DIM_FORCE );
    uint32_t      axes    = 0;
    uint32_t      speeds  = 0;
    uint32_t      lengths = 0;
    if ( !Dimension_equal( &Checker_value( c, site.unit, value )->dimension, &force ) )
    {
        char got[ DIMENSION_TEXT_SIZE ];
        Dimension_format( &Checker_value( c, site.unit, value )->dimension, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "a map for 'damping' has a force as its 'out', and that of '%.*s' has dimension %s (§4.4, D245)",
                               (int)map->length, map->name, got );
    }
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS || !Checker_isIn( c, map->unit, a ) ) continue;
        Dimension axis = Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension;
        axes++;
        if      ( Dimension_equal( &axis, &speed ) )  speeds++;
        else if ( Dimension_equal( &axis, &length ) ) lengths++;
    }
    if ( speeds == 1 && speeds + lengths == axes ) return true;
    return Checker_failAt( c, site.unit, at, "a map for 'damping' has an 'in' axis that is a speed, how fast p1 and p2 move apart, and may have a "
                           "second that is the length between them; '%.*s' has %u, with %u a speed and %u a length (§4.4, D245)",
                           (int)map->length, map->name, axes, speeds, lengths );
}

// A surface's `z:` as a map (§4.10, D91, D246): a height over `x` and `y`. Both are
// lengths, so only their names tell them apart.
static bool tryCheckHeightMap( Checker *c, Site site, uint32_t value )
{
    const Symbol *map    = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    Dimension     length = ExpectedDimension_value( DIM_LENGTH );
    bool          fits   = Dimension_equal( &Checker_value( c, site.unit, value )->dimension, &length );
    uint32_t      xs     = 0;
    uint32_t      ys     = 0;
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS || !Checker_isIn( c, map->unit, a ) ) continue;
        uint32_t name = Checker_node( c, map->unit, Checker_child( c, map->unit, a ) )->token;
        if      ( Checker_tokenIs( c, map->unit, name, "x" ) ) xs++;
        else if ( Checker_tokenIs( c, map->unit, name, "y" ) ) ys++;
        else fits = false;
        fits = fits && Dimension_equal( &Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension, &length );
    }
    if ( fits && xs == 1 && ys == 1 ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "a map for a surface's 'z' has 'in x:' and 'in y:', places on the ground, "
                           "and an 'out' that is its height there, all three lengths; '%.*s' isn't one (§4.10, D246)", (int)map->length, map->name );
}

// A tire's `profile:` (§4.9, D111): one `in` axis `y`, a length, and an `out`
// named `drop`. Its values are checked as the IR is lowered.
static bool tryCheckProfileMap( Checker *c, Site site, uint32_t value )
{
    const Symbol *map    = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    Dimension     length = ExpectedDimension_value( DIM_LENGTH );
    uint32_t      axes   = 0;
    bool          named  = true;
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS ) continue;
        bool     isIn = Checker_isIn( c, map->unit, a );
        uint32_t name = Checker_node( c, map->unit, Checker_child( c, map->unit, a ) )->token;
        named = named && Checker_tokenIs( c, map->unit, name, isIn ? "y" : "drop" );
        if ( !isIn ) continue;
        axes++;
        named = named && Dimension_equal( &Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension, &length );
    }
    if ( axes == 1 && named ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "'profile' takes a map with 'in y:', the distance to the side of the "
                           "tire's middle, and 'out drop:', how much less the radius is there, both lengths; '%.*s' isn't one (§4.9, D111)",
                           (int)map->length, map->name );
}

// A tire's `insert:` (§4.9, D247): one `in` axis `deflection`, a length, and an
// `out` named `force`. Its values are checked as the IR is lowered.
static bool tryCheckInsertMap( Checker *c, Site site, uint32_t value )
{
    const Symbol *map    = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, value )->symbol ) ];
    Dimension     length = ExpectedDimension_value( DIM_LENGTH );
    uint32_t      axes   = 0;
    bool          fits   = true;
    for ( uint32_t a = Checker_child( c, map->unit, Checker_mapBlock( c, map ) ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS ) continue;
        bool     isIn = Checker_isIn( c, map->unit, a );
        uint32_t name = Checker_node( c, map->unit, Checker_child( c, map->unit, a ) )->token;
        fits = fits && Checker_tokenIs( c, map->unit, name, isIn ? "deflection" : "force" );
        if ( !isIn ) continue;
        axes++;
        fits = fits && Dimension_equal( &Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, a ) )->dimension, &length );
    }
    if ( axes == 1 && fits ) return true;
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "'insert' takes a map with 'in deflection:', how far the tire is "
                           "squashed, a length, and 'out force:', how hard its insert pushes back; '%.*s' isn't one (§4.9, D247)",
                           (int)map->length, map->name );
}

// A spatial property (§4.4): a half of each dimension, the linear one first (D64).
static bool tryCheckSpatialProperty( Checker *c, Site site, uint32_t value, const PropertyInfo *property )
{
    Dimension wanted[2] = { ExpectedDimension_value( property->dimension ), ExpectedDimension_rotational( property->dimension ) };
    bool      isLiteral = Checker_kind( c, site.unit, value ) == NODE_SPATIAL;
    if ( !( isLiteral ? tryInferSpatial( c, site, value, wanted ) : tryInfer( c, site, value, NULL ) ) ) return false;

    const ValueInfo *v = Checker_value( c, site.unit, value );
    if ( v->type != TYPE_SPATIAL )
    {
        char type[64];
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, value ), "'%s' takes a spatial vector, '[| x y z unit ; x y z unit |]', "
                               "and this is a %s (§4.4, D64)", property->name, type );
    }

    static const char *const names[2]    = { "linear", "rotational" };
    static const char *const units[2][2] = { { "N/m", "N-m/rad" }, { "N-s/m", "N-m-s/rad" } };
    Dimension                got[2]      = { v->dimension, v->rotational };
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        if ( Dimension_equal( &got[i], &wanted[i] ) ) continue;

        uint32_t at = value;
        if ( isLiteral ) at = i == 0 ? Checker_child( c, site.unit, value ) : Checker_next( c, site.unit, Checker_child( c, site.unit, value ) );
        const char *unit = units[ property->dimension == DIM_DAMPING ? 1 : 0 ][i];
        if ( Dimension_isNone( &got[i] ) )
        {
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, at ), "the %s half of '%s' has no unit, so it is dimensionless; "
                                   "it takes one such as %s (D217)", names[i], property->name, unit );
        }
        char want[ DIMENSION_TEXT_SIZE ];
        char have[ DIMENSION_TEXT_SIZE ];
        Dimension_format( &wanted[i], want, sizeof( want ) );
        Dimension_format( &got[i], have, sizeof( have ) );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, at ), "the %s half of '%s' takes dimension %s, as in %s, and this has "
                               "dimension %s (§4.4)", names[i], property->name, want, unit, have );
    }
    return true;
}

// Is this one of the property's own labels, as `bias: open;`? It has no type.
static bool Checker_isLabel( Checker *c, uint32_t unit, uint32_t value, const PropertyInfo *property )
{
    if ( property->labels == NULL || Checker_kind( c, unit, value ) != NODE_NAME ) return false;
    uint32_t    length;
    const char *text = Checker_text( c, unit, Checker_node( c, unit, value )->token, &length );
    return PropertyInfo_hasLabel( property, text, length );
}

// Check a value against what the catalog says of its property (§4).
static bool tryCheckProperty( Checker *c, Site site, uint32_t value, const PropertyInfo *property )
{
    if ( property->space != VALUE_EXPRESSION ) return true;
    if ( Checker_isLabel( c, site.unit, value, property ) ) return true;
    if ( property->type == TYPE_SPATIAL ) return tryCheckSpatialProperty( c, site, value, property );

    bool      any    = property->dimension == DIM_ANY || property->dimension == DIM_RATE_OR_PERIOD;
    Dimension wanted = ExpectedDimension_value( property->dimension );
    if ( !tryInfer( c, site, value, any ? NULL : &wanted ) ) return false;

    ValueInfo *v  = Checker_value( c, site.unit, value );
    uint32_t   at = Checker_at( c, site.unit, value );

    Checker_coerce( v, property->type );
    if ( v->type == TYPE_MAP && property->type == TYPE_LIST )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: thresholds that vary, as with the throttle; '%s:' takes a list of speeds (§4.7, D81)", property->name );
    }
    // The catalog lists one type for a property. These two take a map as well.
    if ( v->type == TYPE_MAP && property->type == TYPE_SCALAR && property->dimension == DIM_DAMPING ) return tryCheckDampingMap( c, site, value );
    if ( v->type == TYPE_MAP && property == &Catalog_surface.properties[0] ) return tryCheckHeightMap( c, site, value );
    if ( v->type == TYPE_MAP && property == &Catalog_surface.properties[1] )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: a surface whose '%s' varies from place to place; it takes one value (§4.10, D91)", property->name );
    }
    if ( v->type != property->type )
    {
        char type[64];
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, at, "'%s' takes a %s, and this is a %s (§4)", property->name, ValueType_name( property->type ), type );
    }

    // `update:` takes a frequency or a period (D77). Neither is one base
    // dimension to the first power, so a bare number takes no default.
    if ( property->dimension == DIM_RATE_OR_PERIOD )
    {
        Dimension period = ExpectedDimension_value( DIM_TIME );
        Dimension none   = Dimension_none();
        Dimension rate   = Dimension_divide( &none, &period );
        if ( !Dimension_equal( &v->dimension, &period ) && !Dimension_equal( &v->dimension, &rate ) )
        {
            char got[ DIMENSION_TEXT_SIZE ];
            Dimension_format( &v->dimension, got, sizeof( got ) );
            return Checker_failAt( c, site.unit, at, "'%s' takes a frequency or a period, as in '50 Hz' or '20 ms', "
                                                     "and this has dimension %s (D77)", property->name, got );
        }
    }

    if ( !any && !Dimension_equal( &v->dimension, &wanted ) )
    {
        char want[ DIMENSION_TEXT_SIZE ];
        char got[ DIMENSION_TEXT_SIZE ];
        Dimension_format( &wanted, want, sizeof( want ) );
        Dimension_format( &v->dimension, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "'%s' takes dimension %s, and this has dimension %s (§3.5)", property->name, want, got );
    }
    if ( property->type == TYPE_MAP && property->dimension == DIM_TORQUE ) return tryCheckTorqueMap( c, site, value );
    if ( property->type == TYPE_MAP && property->dimension == DIM_LENGTH ) return tryCheckProfileMap( c, site, value );
    if ( property->type == TYPE_MAP && property->dimension == DIM_FORCE )
    {
        return strcmp( property->name, "insert" ) == 0 ? tryCheckInsertMap( c, site, value ) : tryCheckForceMap( c, site, value );
    }
    if ( property->type == TYPE_MAP ) return tryCheckSpeedRatioMap( c, site, value, property );
    return true;
}

static bool tryCheckBlock( Checker *c, uint32_t unit, uint32_t block, uint32_t scope );

// `key: value;`, or a block, as a component's `case:` or `ratios:` (§4.5) and a tire's `belt:` (§4.9).
static bool tryCheckPropertyStatement( Checker *c, Site site, uint32_t statement )
{
    const NodeInfo *info  = Checker_info( c, site.unit, statement );
    uint32_t        key   = Checker_child( c, site.unit, statement );
    uint32_t        items = Checker_next( c, site.unit, key );
    if ( info->property->space == VALUE_BODY )
    {
        return tryCheckBlock( c, site.unit, items, c->model->symbols[ info->symbol ].ownScope );
    }
    if ( info->property->space == VALUE_BLOCK ) return tryCheckBlock( c, site.unit, items, site.scope );
    if ( info->property->space == VALUE_RATIOS )
    {
        static const PropertyInfo typesGearRatio = { "ratio", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_NONE, NULL };
        for ( uint32_t gear = Checker_child( c, site.unit, items ) ; gear != 0 ; gear = Checker_next( c, site.unit, gear ) )
        {
            uint32_t ratio = Checker_child( c, site.unit, Checker_next( c, site.unit, Checker_child( c, site.unit, gear ) ) );
            if ( !tryCheckProperty( c, site, ratio, &typesGearRatio ) ) return false;
        }
        return true;
    }
    return tryCheckProperty( c, site, Checker_child( c, site.unit, items ), Checker_info( c, site.unit, statement )->property );
}

// `j.dof.level <- source;` (§3.7, D20). The level sets the source's dimension:
// a position, a speed or an acceleration of the DOF's own kind, a torque on a
// rotational DOF, or a force on a translational one.
// A map bound bare with `<-` is fed the global time, so it has exactly one
// `in` axis, named `time`, in time units (§3.8, D95). Its `out` dimension is
// checked against the driven level like any source's.
static bool tryCheckTimeMap( Checker *c, Site site, uint32_t source )
{
    uint32_t at = Checker_at( c, site.unit, source );
    if ( Checker_kind( c, site.unit, source ) != NODE_NAME )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: a map source that is not a map's name" );
    }

    const Symbol *map   = &c->model->symbols[ Checker_mapRoot( c, Checker_info( c, site.unit, source )->symbol ) ];
    uint32_t      block = Checker_mapBlock( c, map );
    uint32_t      axes  = 0;
    uint32_t      timed = 0;                                 // the `in time:` line, if any
    char          unfed[128];
    uint32_t      used  = 0;
    unfed[0] = '\0';
    for ( uint32_t a = Checker_child( c, map->unit, block ) ; a != 0 ; a = Checker_next( c, map->unit, a ) )
    {
        if ( Checker_kind( c, map->unit, a ) != NODE_AXIS || !Checker_isIn( c, map->unit, a ) ) continue;
        axes++;

        uint32_t name = Checker_node( c, map->unit, Checker_child( c, map->unit, a ) )->token;
        if ( Checker_tokenIs( c, map->unit, name, "time" ) )
        {
            timed = a;
            continue;
        }
        uint32_t    length;
        const char *text = Checker_text( c, map->unit, name, &length );
        int n = snprintf( unfed + used, sizeof( unfed ) - used, "%s'%.*s'", used > 0 ? ", " : "", (int)length, text );
        if ( n > 0 && used + (uint32_t)n < sizeof( unfed ) ) used += (uint32_t)n;
    }
    if ( axes != 1 || timed == 0 )
    {
        return Checker_failAt( c, site.unit, at, "a map bound bare with '<-' is fed only the global time, so its one 'in' axis is "
                               "'time'; nothing feeds %s of '%.*s' (§3.8, D95)", unfed, (int)map->length, map->name );
    }

    Dimension time = ExpectedDimension_value( DIM_TIME );
    Dimension axis = Checker_value( c, map->unit, Checker_axisGrid( c, map->unit, timed ) )->dimension;
    if ( !Dimension_equal( &axis, &time ) )
    {
        char got[ DIMENSION_TEXT_SIZE ];
        Dimension_format( &axis, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, at, "a map bound bare with '<-' feeds its 'time' axis the global time, so the axis is "
                               "in time units, and the one of '%.*s' has dimension %s (§3.8, D95)", (int)map->length, map->name, got );
    }
    return true;
}

// `gearbox.gear <- shifter.gear;`: every gear that the shift_logic picks must
// be one of the transmission's (D81), which changes gear through a clutch, so
// it needs a capacity (D232).
static bool tryCheckShifting( Checker *c, Site site, uint32_t component, uint32_t source )
{
    const Symbol *s     = &c->model->symbols[ component ];
    uint32_t      at    = Checker_at( c, site.unit, source );
    uint32_t      gears = Checker_value( c, site.unit, source )->rows;
    for ( uint32_t gear = 1 ; gear <= gears ; gear++ )
    {
        if ( Model_findGear( c->model, component, gear ) != 0 ) continue;
        return Checker_failAt( c, site.unit, at, "this picks among gears 1 to %u, and the 'ratios' of '%.*s' has no gear %u (§4.7, D81)",
                               gears, (int)s->length, s->name, gear );
    }
    if ( Model_findProperty( c->model, component, "capacity" ) != 0 ) return true;
    return Checker_failAt( c, site.unit, at, "'%.*s' changes gear during the run, so it needs a 'capacity:', the most torque it passes at its "
                           "input: a new gear slips at that until the speeds fit it (§4.5, D232)", (int)s->length, s->name );
}

// `gearbox.gear <- 2;` (§3.8, D59): a label of the transmission's ratios, or
// `N`. Name resolution has marked the labels that are names. Or a gear that a
// shift_logic picks.
static bool tryCheckGear( Checker *c, Site site, uint32_t component, uint32_t source )
{
    const Symbol *s  = &c->model->symbols[ component ];
    uint32_t      at = Checker_at( c, site.unit, source );
    if ( Checker_info( c, site.unit, source )->role == ROLE_LABEL ) return true;
    if ( Checker_kind( c, site.unit, source ) != NODE_NUMBER )
    {
        if ( !tryInfer( c, site, source, NULL ) ) return false;
        if ( Checker_value( c, site.unit, source )->type == TYPE_GEAR ) return tryCheckShifting( c, site, component, source );
        return Checker_failAt( c, site.unit, at, "not implemented yet: a gear that is neither one of the labels of '%.*s', written out, "
                               "nor a shift_logic's", (int)s->length, s->name );
    }
    uint32_t    token = Checker_node( c, site.unit, source )->token;
    uint32_t    length;
    const char *label = Checker_text( c, site.unit, token, &length );
    if ( Model_findRatio( c->model, component, site.unit, token ) != 0 ) return true;
    return Checker_failAt( c, site.unit, at, "'%.*s' is not a gear of '%.*s', whose 'ratios' has no such label (§3.8, D59)",
                           (int)length, label, (int)s->length, s->name );
}

// `push.force <- source;` (§4.4, D242): a vector in the system's axes.
static bool tryCheckVectorDriver( Checker *c, Site site, const Symbol *s, const PortInfo *port, uint32_t source )
{
    Dimension wanted = ExpectedDimension_value( port->dimension );
    if ( !tryInfer( c, site, source, &wanted ) ) return false;
    ValueInfo *v = Checker_value( c, site.unit, source );
    Checker_coerce( v, TYPE_VECTOR );
    if ( v->type == TYPE_VECTOR && Dimension_equal( &v->dimension, &wanted ) ) return true;

    char type[64];
    char want[ DIMENSION_TEXT_SIZE ];
    char got[ DIMENSION_TEXT_SIZE ];
    ValueInfo_formatType( v, type, sizeof( type ) );
    Dimension_format( &wanted, want, sizeof( want ) );
    Dimension_format( &v->dimension, got, sizeof( got ) );
    return Checker_failAt( c, site.unit, Checker_at( c, site.unit, source ), "'%.*s.%s' takes a vector of dimension %s, as in 'F * [0, 0, 1]', and this "
                           "is a %s of dimension %s (§4.4, D242)", (int)s->length, s->name, port->name, want, type, got );
}

// `component.port <- source;` (§3.7): a signal input takes a signal of its own
// dimension, a gear takes a label, and a friction device's command a
// dimensionless signal or a `bool` (D230). An fsm's `bool` input takes only a
// `bool` (D234). Name resolution has marked the labels `true` and `false`.
static bool tryCheckPortDriver( Checker *c, Site site, uint32_t target, const Symbol *s, const PortInfo *port, uint32_t source )
{
    if ( port->kind == PORT_GEAR ) return tryCheckGear( c, site, (uint32_t)( s - c->model->symbols ), source );
    if ( port->kind == PORT_VECTOR ) return tryCheckVectorDriver( c, site, s, port, source );
    bool takesBool = port->kind == PORT_COMMAND || port->kind == PORT_BOOL;
    if ( takesBool && Checker_info( c, site.unit, source )->role == ROLE_LABEL ) return true;
    if ( port->kind == PORT_OUTPUT || port->kind == PORT_BOOL_OUTPUT || port->kind == PORT_GEAR_OUTPUT )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, target ), "'%.*s.%s' is an output, and '<-' binds only a signal input (§3.7)",
                               (int)s->length, s->name, port->name );
    }
    if ( port->kind == PORT_READING || port->kind == PORT_FRAME )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, target ), "'%.*s.%s' is a measurement, and '<-' binds only a signal input (§3.7)",
                               (int)s->length, s->name, port->name );
    }
    if ( port->kind != PORT_SIGNAL && !takesBool )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, target ), "'%.*s.%s' is a %s port, and '<-' binds only a signal input (§3.7)",
                               (int)s->length, s->name, port->name, port->kind == PORT_BODY ? "body" : "rotational" );
    }

    if ( ElementInfo_isController( s->type ) && !tryCheckController( c, (uint32_t)( s - c->model->symbols ), site.unit, Checker_at( c, site.unit, target ) ) ) return false;
    double    factor;
    Dimension wanted = Checker_portBasis( c, s, port, &factor );
    if ( !tryInfer( c, site, source, &wanted ) ) return false;
    const ValueInfo *v = Checker_value( c, site.unit, source );
    if ( v->type == TYPE_BOOL && takesBool ) return true;
    if ( port->kind == PORT_BOOL )
    {
        char type[64];
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, source ), "'%.*s.%s' takes a 'bool', and this is a %s (§4.7, D234)",
                               (int)s->length, s->name, port->name, type );
    }
    if ( v->type == TYPE_MAP && !tryCheckTimeMap( c, site, source ) ) return false;
    if ( ( v->type != TYPE_SCALAR && v->type != TYPE_MAP ) || !Dimension_equal( &v->dimension, &wanted ) )
    {
        char type[64];
        char want[ DIMENSION_TEXT_SIZE ];
        char got[ DIMENSION_TEXT_SIZE ];
        ValueInfo_formatType( v, type, sizeof( type ) );
        Dimension_format( &wanted, want, sizeof( want ) );
        Dimension_format( &v->dimension, got, sizeof( got ) );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, source ), "'%.*s.%s' takes a scalar of dimension %s, and this is a %s of "
                               "dimension %s (§3.7, §4.5)", (int)s->length, s->name, port->name, want, type, got );
    }
    return true;
}

static bool tryCheckDriver( Checker *c, Site site, uint32_t statement )
{
    uint32_t target = Checker_child( c, site.unit, statement );
    uint32_t source = Checker_next( c, site.unit, target );
    uint32_t at     = Checker_at( c, site.unit, statement );

    // `throttle <- …` for a signal declared `open` (D80).
    if ( Checker_kind( c, site.unit, target ) == NODE_NAME && Checker_info( c, site.unit, target )->role == ROLE_REFERENCE )
    {
        const Symbol *s = &c->model->symbols[ Checker_info( c, site.unit, target )->symbol ];
        if ( s->kind == SYM_OPEN && s->scope == site.scope )
        {
            return Checker_failAt( c, site.unit, at, "'%.*s' is marked 'open' and also bound in the same scope (§3.8, D80)", (int)s->length, s->name );
        }
        if ( s->kind == SYM_OPEN )
        {
            // The experiment closes it (D36, D80). It has no basis, so it's dimensionless (D217).
            Dimension none = Dimension_none();
            if ( !tryInfer( c, site, source, &none ) ) return false;
            const ValueInfo *v = Checker_value( c, site.unit, source );
            if ( v->type == TYPE_MAP && !tryCheckTimeMap( c, site, source ) ) return false;
            if ( ( v->type == TYPE_SCALAR || v->type == TYPE_MAP ) && Dimension_isNone( &v->dimension ) ) return true;
            char type[64];
            char got[ DIMENSION_TEXT_SIZE ];
            ValueInfo_formatType( v, type, sizeof( type ) );
            Dimension_format( &v->dimension, got, sizeof( got ) );
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, source ), "the open signal '%.*s' takes a dimensionless scalar, and this is a %s of "
                                   "dimension %s (§3.8, D80, D217)", (int)s->length, s->name, type, got );
        }
    }

    // `component.port <- …`.
    if ( Checker_kind( c, site.unit, target ) == NODE_ACCESS )
    {
        uint32_t        base = Checker_child( c, site.unit, target );
        const NodeInfo *info = Checker_info( c, site.unit, base );
        const Symbol   *s    = Checker_kind( c, site.unit, base ) == NODE_NAME && info->role == ROLE_REFERENCE
                             ? &c->model->symbols[ info->symbol ] : NULL;
        if ( s != NULL && s->kind == SYM_INSTANCE && s->type != NULL && s->type->portCount > 0 )
        {
            const PortInfo *port = Checker_port( c, site.unit, s, Checker_next( c, site.unit, base ) );
            return port != NULL && tryCheckPortDriver( c, site, target, s, port, source );
        }
        uint32_t    length;
        const char *text = Checker_text( c, site.unit, Checker_node( c, site.unit, Checker_next( c, site.unit, base ) )->token, &length );
        if ( s != NULL && s->kind == SYM_INSTANCE && s->type != NULL && ElementInfo_findLoad( s->type, text, length ) != NULL )
        {
            return Checker_failAt( c, site.unit, at, "'%.*s.%.*s' is a measurement of the joint's load; a driver acts on one of its DOFs, "
                                   "'joint.dof.level' (§3.7, D241)", (int)s->length, s->name, (int)length, text );
        }
    }

    uint32_t level = 0;
    uint32_t dof   = 0;
    uint32_t joint = 0;
    if ( Checker_kind( c, site.unit, target ) == NODE_ACCESS )
    {
        uint32_t inner = Checker_child( c, site.unit, target );
        level = Checker_next( c, site.unit, inner );
        if ( Checker_kind( c, site.unit, inner ) == NODE_ACCESS )
        {
            joint = Checker_child( c, site.unit, inner );
            dof   = Checker_next( c, site.unit, joint );
        }
    }
    const Symbol *j = NULL;
    if ( joint != 0 && Checker_kind( c, site.unit, joint ) == NODE_NAME && Checker_info( c, site.unit, joint )->role == ROLE_REFERENCE )
    {
        j = &c->model->symbols[ Checker_info( c, site.unit, joint )->symbol ];
    }
    if ( j == NULL || j->kind != SYM_INSTANCE || j->type == NULL || j->type->endpointCount == 0 )
    {
        return Checker_failAt( c, site.unit, at, "not implemented yet: a driver of anything but a joint DOF, 'joint.dof.level', or a component's signal input" );
    }

    uint32_t       length;
    const char    *dofName = Checker_text( c, site.unit, Checker_node( c, site.unit, dof )->token, &length );
    const DofInfo *d       = ElementInfo_findDof( j->type, dofName, length );
    if ( d == NULL )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, dof ), "'%.*s' is a %s, which has no addressable DOF '%.*s' (§4.3)",
                               (int)j->length, j->name, j->type->name, (int)length, dofName );
    }

    int  lengthPower = d->rotational ? 0 : 1;
    int  anglePower  = d->rotational ? 1 : 0;
    Dimension wanted = Dimension_none();
    if      ( Checker_isWord( c, site.unit, level, "pos" ) ) wanted = Dimension_make( lengthPower, 0,  0, anglePower );
    else if ( Checker_isWord( c, site.unit, level, "vel" ) ) wanted = Dimension_make( lengthPower, 0, -1, anglePower );
    else if ( Checker_isWord( c, site.unit, level, "acc" ) ) wanted = Dimension_make( lengthPower, 0, -2, anglePower );
    else if ( d->rotational && Checker_isWord( c, site.unit, level, "torque" ) ) wanted = Dimension_make( 2, 1, -2, 0 );
    else if ( !d->rotational && Checker_isWord( c, site.unit, level, "force" ) ) wanted = Dimension_make( 1, 1, -2, 0 );
    else
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, level ), "a %s DOF is driven at .pos, .vel, .acc or .%s (§4.3)",
                               d->rotational ? "rotational" : "translational", d->rotational ? "torque" : "force" );
    }

    if ( !tryInfer( c, site, source, &wanted ) ) return false;
    const ValueInfo *v = Checker_value( c, site.unit, source );
    if ( v->type == TYPE_MAP && !tryCheckTimeMap( c, site, source ) ) return false;
    if ( v->type != TYPE_SCALAR && v->type != TYPE_MAP )
    {
        char type[64];
        ValueInfo_formatType( v, type, sizeof( type ) );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, source ), "a driver's source is a scalar or a map of time, and this is a %s (§3.7, D95)", type );
    }
    if ( !Dimension_equal( &v->dimension, &wanted ) )
    {
        char want[ DIMENSION_TEXT_SIZE ];
        char got[ DIMENSION_TEXT_SIZE ];
        Dimension_format( &wanted, want, sizeof( want ) );
        Dimension_format( &v->dimension, got, sizeof( got ) );
        uint32_t    levelLength;
        const char *levelName = Checker_text( c, site.unit, Checker_node( c, site.unit, level )->token, &levelLength );
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, source ), "'%.*s.%.*s.%.*s' takes dimension %s, and this has dimension %s (§3.7)",
                               (int)j->length, j->name, (int)length, dofName, (int)levelLength, levelName, want, got );
    }
    return true;
}

// A universal's three positional points, c, a and b (D209): each a point,
// and, when static, not on one line.
static bool tryCheckPositionalPoints( Checker *c, Site site, uint32_t first, const ElementInfo *type )
{
    uint32_t points[3] = { 0, 0, 0 };
    uint32_t count = 0;
    for ( uint32_t item = first ; item != 0 ; item = Checker_next( c, site.unit, item ) )
    {
        if ( Checker_kind( c, site.unit, item ) == NODE_PROPERTY ) continue;
        if ( !tryInfer( c, site, item, NULL ) ) return false;
        const ValueInfo *v = Checker_value( c, site.unit, item );
        if ( v->type != TYPE_POINT )
        {
            char got[64];
            ValueInfo_formatType( v, got, sizeof( got ) );
            return Checker_failAt( c, site.unit, Checker_at( c, site.unit, item ), "a %s's positional items are points, and this is a %s (§4.3)",
                                   type->name, got );
        }
        if ( count < 3 ) points[ count ] = item;
        count++;
    }
    if ( count != 3 ) return true;

    double p[3][3];
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        if ( !Checker_staticPoint( c, site.unit, points[i], p[i] ) ) return true;   // a run-time matter
    }
    if ( Points_areCollinear( p[0], p[1], p[2] ) )
    {
        return Checker_failAt( c, site.unit, Checker_at( c, site.unit, points[0] ), "a %s's points c, a and b must not lie on one line; "
                               "a joint whose shafts are straight at assembly uses 'frame:' (§4.3, D209)", type->name );
    }
    return true;
}

// What follows an element's head, in either shape (D152).
static bool tryCheckElementValue( Checker *c, Site site, uint32_t value )
{
    uint32_t head = Checker_child( c, site.unit, value );
    uint32_t rest = Checker_next( c, site.unit, head );

    if ( Checker_kind( c, site.unit, value ) == NODE_TYPED_BLOCK )
    {
        for ( uint32_t s = Checker_child( c, site.unit, rest ) ; s != 0 ; s = Checker_next( c, site.unit, s ) )
        {
            if ( Checker_kind( c, site.unit, s ) == NODE_SCOPE ) continue;               // an fsm's, for tryCheckFsm
            if ( !tryCheckPropertyStatement( c, site, s ) ) return false;
        }
        return true;
    }

    for ( uint32_t item = rest ; item != 0 ; item = Checker_next( c, site.unit, item ) )
    {
        if ( Checker_kind( c, site.unit, item ) != NODE_PROPERTY ) continue;   // a positional point, below
        uint32_t key       = Checker_child( c, site.unit, item );
        uint32_t itemValue = Checker_next( c, site.unit, key );
        if ( !tryCheckProperty( c, site, itemValue, Checker_info( c, site.unit, item )->property ) ) return false;
    }

    const NodeInfo *headInfo = Checker_info( c, site.unit, head );
    const Symbol   *type     = headInfo->symbol != 0 ? &c->model->symbols[ headInfo->symbol ] : NULL;
    if ( type != NULL && type->type != NULL && type->type->positionalPoints > 0 )
    {
        return tryCheckPositionalPoints( c, site, rest, type->type );
    }
    return true;
}

// Does this statement hold a block? If so, says which, and the scope inside it.
static bool Checker_innerBlock( const Checker *c, uint32_t unit, uint32_t statement, uint32_t scope, uint32_t *block, uint32_t *inner )
{
    const NodeInfo *info  = Checker_info( c, unit, statement );
    uint32_t        first = Checker_child( c, unit, statement );

    switch ( Checker_kind( c, unit, statement ) )
    {
    case NODE_NAMESPACE:
    {
        bool named = Checker_kind( c, unit, first ) != NODE_BLOCK;
        *block = named ? Checker_next( c, unit, first ) : first;
        *inner = named ? c->model->symbols[ info->symbol ].ownScope : scope;
        return true;
    }

    case NODE_SYSTEM:
        *block = Checker_next( c, unit, first );
        *inner = c->model->symbols[ info->symbol ].ownScope;
        return true;

    case NODE_SIMULATION:
        *block = first;
        *inner = c->model->simulationScope;
        return true;

    case NODE_SCOPE:
        *block = Checker_next( c, unit, first );
        *inner = info->role == ROLE_BODY ? c->model->symbols[ info->symbol ].ownScope : scope;
        return true;

    default:
        return false;
    }
}

// One entry of `outputs` (D82): any value, or a component's signal input,
// which records the value bound to it.
static bool tryCheckOutput( Checker *c, Site site, uint32_t path )
{
    uint32_t        component = 0;
    const PortInfo *port      = Model_findPort( c->model, site.unit, path, &component );
    if ( port == NULL || !PortInfo_isInput( port ) ) return tryInfer( c, site, path, NULL );

    const Symbol *s = &c->model->symbols[ component ];
    if ( Checker_port( c, site.unit, s, Checker_next( c, site.unit, Checker_child( c, site.unit, path ) ) ) == NULL ) return false;
    if ( ElementInfo_isController( s->type ) && !tryCheckController( c, component, site.unit, Checker_at( c, site.unit, path ) ) ) return false;
    double    factor;
    Dimension dimension = Checker_portBasis( c, s, port, &factor );
    ValueType type      = port->kind == PORT_BOOL ? TYPE_BOOL : port->kind == PORT_GEAR ? TYPE_GEAR
                        : port->kind == PORT_VECTOR ? TYPE_VECTOR : TYPE_SCALAR;
    Checker_setValue( c, site.unit, path, type, dimension );
    return true;
}

static bool tryCheckStatement( Checker *c, uint32_t unit, uint32_t statement, uint32_t scope )
{
    uint32_t block = 0;
    uint32_t inner = 0;
    if ( Checker_innerBlock( c, unit, statement, scope, &block, &inner ) ) return tryCheckBlock( c, unit, block, inner );

    Site            site  = { unit, scope };
    const NodeInfo *info  = Checker_info( c, unit, statement );
    uint32_t        first = Checker_child( c, unit, statement );
    uint32_t        value = first != 0 ? Checker_next( c, unit, first ) : 0;

    switch ( Checker_kind( c, unit, statement ) )
    {
    case NODE_DEFINITION:
        if ( info->role == ROLE_VALUE ) return tryCheckValueSymbol( c, info->symbol, unit, Checker_at( c, unit, statement ) );
        if ( c->model->symbols[ info->symbol ].type == &Catalog_map ) return tryCheckMapSymbol( c, info->symbol, unit, Checker_at( c, unit, statement ) );
        return tryCheckElementValue( c, site, value );

    case NODE_DECLARATION:
        if ( info->role == ROLE_OPEN ) return true;
        if ( info->role == ROLE_PROPERTY ) return tryCheckPropertyStatement( c, site, statement );
        if ( info->role == ROLE_INSTANCE && ElementInfo_isController( c->model->symbols[ info->symbol ].type ) )
        {
            return tryCheckController( c, info->symbol, unit, Checker_at( c, unit, statement ) );
        }
        return tryCheckElementValue( c, site, value );

    case NODE_DRIVE:
        return tryCheckDriver( c, site, statement );

    case NODE_REFERENCE:
        // A path to record in `simulation`'s `outputs` (D82): any value will do.
        if ( c->model->scopes[ scope ].kind == SCOPE_SIMULATION ) return tryCheckOutput( c, site, first );
        return Checker_failAt( c, unit, Checker_at( c, unit, statement ), "not implemented yet: the type of a bare reference" );

    default:
        return true;                                              // wiring is §3.7's; `use` and `provides` have no values
    }
}

static bool tryCheckBlock( Checker *c, uint32_t unit, uint32_t block, uint32_t scope )
{
    for ( uint32_t s = Checker_child( c, unit, block ) ; s != 0 ; s = Checker_next( c, unit, s ) )
    {
        if ( !tryCheckStatement( c, unit, s, scope ) ) return false;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// `units:` (D147)
//////////////////////////////////////////////////////////////////////////////

static bool tryReadDefaults( Checker *c, uint32_t unit, uint32_t statement, uint32_t scope )
{
    static const char *const baseNames[ BASE_COUNT ] = { "length", "mass", "time", "angle" };

    uint32_t       key   = Checker_child( c, unit, statement );
    uint32_t       items = Checker_next( c, unit, key );
    ScopeDefaults *d     = &c->defaults[ scope ];

    for ( uint32_t item = Checker_child( c, unit, items ) ; item != 0 ; item = Checker_next( c, unit, item ) )
    {
        uint32_t at = Checker_at( c, unit, item );
        if ( Checker_kind( c, unit, item ) != NODE_NAME )
        {
            return Checker_failAt( c, unit, at, "each entry of 'units:' is the name of a unit (D147)" );
        }

        uint32_t      length;
        const char   *name = Checker_text( c, unit, Checker_node( c, unit, item )->token, &length );
        BaseDimension base;
        Measure       measure;
        UnitError     unitError;
        if ( !tryReadDefaultUnit( name, length, &base, &measure, &unitError ) )
        {
            return Checker_failAt( c, unit, at, "%s", unitError.message );
        }
        if ( d->set[ base ] )
        {
            return Checker_failAt( c, unit, at, "'units:' sets %s more than once (D147)", baseNames[ base ] );
        }
        d->stated          = true;
        d->set[ base ]     = true;
        d->measure[ base ] = measure;
    }
    return true;
}

static bool tryCollectDefaults( Checker *c, uint32_t unit, uint32_t block, uint32_t scope )
{
    for ( uint32_t s = Checker_child( c, unit, block ) ; s != 0 ; s = Checker_next( c, unit, s ) )
    {
        uint32_t inner = 0;
        uint32_t held  = 0;
        if ( Checker_innerBlock( c, unit, s, scope, &held, &inner ) )
        {
            if ( !tryCollectDefaults( c, unit, held, inner ) ) return false;
            continue;
        }

        const NodeInfo *info = Checker_info( c, unit, s );
        if ( Checker_kind( c, unit, s ) == NODE_DECLARATION && info->role == ROLE_PROPERTY && info->property->space == VALUE_UNIT )
        {
            if ( !tryReadDefaults( c, unit, s, scope ) ) return false;
        }
    }
    return true;
}

// Every system states `units:`, even if every value in it carries its own, so
// that its convention is always written down (D186). Checked after every
// other type error, in the order the systems were declared.
static bool tryRequireUnits( Checker *c )
{
    const Model *m = c->model;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        const Symbol *system = &m->symbols[ s ];
        if ( system->kind != SYM_SYSTEM || c->defaults[ system->ownScope ].stated ) continue;
        return Checker_failAt( c, system->unit, system->token, "the system '%.*s' states no 'units:'; every system names its "
                                                               "default units, even if every value carries its own (D186)",
                               (int)system->length, system->name );
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Public API
//////////////////////////////////////////////////////////////////////////////

static void *Checker_allocate( uint32_t count, size_t size )
{
    void *memory = calloc( count, size );
    if ( memory == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }
    return memory;
}

bool tryCheckTypes( Model *model, LoadError *error )
{
    Checker checker;
    checker.model       = model;
    checker.error       = error;
    checker.defaults    = (ScopeDefaults *)Checker_allocate( model->scopeCount, sizeof( ScopeDefaults ) );
    checker.symbolState = (uint8_t *)Checker_allocate( model->symbolCount, sizeof( uint8_t ) );

    for ( uint32_t u = 0 ; u < model->unitCount ; u++ )
    {
        model->units[u].values = (ValueInfo *)Checker_allocate( model->units[u].ast.count, sizeof( ValueInfo ) );
    }

    bool ok = true;
    for ( uint32_t u = 0 ; ok && u < model->unitCount ; u++ ) ok = tryCollectDefaults( &checker, u, 0, SCOPE_INDEX_TOP );
    for ( uint32_t u = 0 ; ok && u < model->unitCount ; u++ ) ok = tryCheckBlock( &checker, u, 0, SCOPE_INDEX_TOP );
    if ( ok ) ok = tryRequireUnits( &checker );

    free( checker.defaults );
    free( checker.symbolState );
    return ok;
}

//////////////////////////////////////////////////////////////////////////////
// The dump
//////////////////////////////////////////////////////////////////////////////

static void Checker_append( char *buffer, uint32_t size, uint32_t *used, const char *format, ... )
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

static void Checker_formatNode( const Model *m, uint32_t unit, uint32_t index, char *buffer, uint32_t size, uint32_t *used )
{
    const Unit      *u     = &m->units[ unit ];
    const Node      *node  = &u->ast.nodes[ index ];
    const ValueInfo *value = &u->values[ index ];

    if ( value->type != TYPE_NONE )
    {
        const Token *at = &u->tokens.data[ node->firstToken ];
        char type[64];
        char dimension[ DIMENSION_TEXT_SIZE ];
        ValueInfo_formatType( value, type, sizeof( type ) );
        Dimension_format( &value->dimension, dimension, sizeof( dimension ) );

        Checker_append( buffer, size, used, "%u:%u %s %s %s", at->line, at->col, NodeKind_name( node->kind ), type, dimension );
        if ( value->type == TYPE_SPATIAL )
        {
            Dimension_format( &value->rotational, dimension, sizeof( dimension ) );
            Checker_append( buffer, size, used, " ; %s", dimension );
        }
        if ( value->factor != 0.0 ) Checker_append( buffer, size, used, " factor %.17g", value->factor );
        Checker_append( buffer, size, used, "\n" );
    }

    for ( uint32_t c = node->child ; c != 0 ; c = u->ast.nodes[ c ].next )
    {
        Checker_formatNode( m, unit, c, buffer, size, used );
    }
}

uint32_t Model_formatTypes( const Model *m, char *buffer, uint32_t size )
{
    uint32_t used = 0;
    for ( uint32_t unit = 0 ; unit < m->unitCount ; unit++ )
    {
        Checker_append( buffer, size, &used, "unit %u\n", unit + 1 );
        Checker_formatNode( m, unit, 0, buffer, size, &used );
    }
    return used;
}
