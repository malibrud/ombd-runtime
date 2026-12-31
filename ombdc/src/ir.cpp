// ir.cpp -- lowering a checked model to the IR (Unreal.md U17, U18, U19).
//
// In order, stopping at the first error:
//
//   1. the systems, the root's axis code, and gravity
//   2. the bodies, in declaration order
//   3. the joints and force elements, one per link, in the assembly's order
//   4. the driveline: the rotors that shafts join, the gears and
//      differentials, and the engines and torque converters with their maps;
//      then the open signals
//   5. the drivers, then `simulation`'s horizon and outputs; the signal graph
//      grows from their sources, so it holds only what something uses
//
// Static values are computed here in SI, from the numbers as written and the
// factors the types stage recorded. A value lowered to a signal is folded to
// a constant when it is static, and a named value keeps its name, so a back
// end can emit `crank_speed` rather than a bare number.

#include "ir.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double IR_PI = 3.14159265358979323846;

// A component's rotational port: one node of the driveline (§4.5).
struct Flange
{
    uint32_t        symbol;      // the component
    const PortInfo *port;
    uint32_t        rotor;       // an index into ir->rotors, once they are lowered
};

// The lowerer's state. It lives on tryLowerModel's stack.
struct Lowerer
{
    const Model *model;
    LoadError   *error;
    IrModel     *ir;
    uint32_t    *bodyOf;         // parallel to model->symbols: an IR body index, or 0
    uint32_t    *jointOf;        // parallel to model->symbols: an IR joint index + 1, or 0
    uint32_t    *signalOf;       // parallel to model->symbols: a named value's or an open signal's signal, or 0
    uint32_t    *controllerOf;   // parallel to model->symbols: an IR controller index + 1, or 0
    bool        *lowering;       // parallel to model->symbols: an open signal or a continuous pid whose sources are being lowered
    Flange      *flanges;        // every component's rotational ports, in declaration order
    uint32_t     flangeCount;
    uint32_t     timeSignal;     // the one TIME node, or 0
    uint32_t     signalCapacity;
};

//////////////////////////////////////////////////////////////////////////////
// Errors and tree access
//////////////////////////////////////////////////////////////////////////////

// Record an error at a token and return false, for `return Lowerer_failAt(...)`.
static bool Lowerer_failAt( Lowerer *l, uint32_t unit, uint32_t token, const char *format, ... )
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

static const Node *Lowerer_node( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return &l->model->units[ unit ].ast.nodes[ node ];
}

static NodeKind Lowerer_kind( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return Lowerer_node( l, unit, node )->kind;
}

static uint32_t Lowerer_child( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return Lowerer_node( l, unit, node )->child;
}

static uint32_t Lowerer_next( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return Lowerer_node( l, unit, node )->next;
}

// The node's first token, where an error about it is reported.
static uint32_t Lowerer_at( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return Lowerer_node( l, unit, node )->firstToken;
}

static const NodeInfo *Lowerer_info( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return &l->model->units[ unit ].info[ node ];
}

static const ValueInfo *Lowerer_value( const Lowerer *l, uint32_t unit, uint32_t node )
{
    return &l->model->units[ unit ].values[ node ];
}

static const char *Lowerer_text( const Lowerer *l, uint32_t unit, uint32_t token, uint32_t *length )
{
    const Unit  *u = &l->model->units[ unit ];
    const Token *t = &u->tokens.data[ token ];
    *length = t->len;
    return u->source.text + t->offset;
}

// Is the node's own token this word?
static bool Lowerer_is( const Lowerer *l, uint32_t unit, uint32_t node, const char *word )
{
    uint32_t    length;
    const char *text = Lowerer_text( l, unit, Lowerer_node( l, unit, node )->token, &length );
    return strlen( word ) == length && memcmp( text, word, length ) == 0;
}

// The symbol a NAME node refers to, or NULL.
static const Symbol *Lowerer_referent( const Lowerer *l, uint32_t unit, uint32_t node )
{
    if ( Lowerer_kind( l, unit, node ) != NODE_NAME ) return NULL;
    const NodeInfo *info = Lowerer_info( l, unit, node );
    if ( info->role != ROLE_REFERENCE || info->symbol == 0 ) return NULL;
    return &l->model->symbols[ info->symbol ];
}

static bool Symbol_is( const Symbol *s, const char *name )
{
    return strlen( name ) == s->length && memcmp( s->name, name, s->length ) == 0;
}

// The value node of the `=` statement that declares symbol `s`.
static uint32_t Lowerer_valueNode( const Lowerer *l, const Symbol *s )
{
    uint32_t key   = Lowerer_child( l, s->unit, s->node );
    uint32_t items = Lowerer_next( l, s->unit, key );
    return Lowerer_child( l, s->unit, items );
}

// The value after `default:` in the `=` statement that declares symbol `s`, or 0 (D73).
static uint32_t Lowerer_defaultNode( const Lowerer *l, const Symbol *s )
{
    uint32_t item = Lowerer_next( l, s->unit, Lowerer_valueNode( l, s ) );
    return item != 0 ? Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, item ) ) : 0;
}

// The user value a NAME node refers to, or NULL.
static const Symbol *Lowerer_valueSymbol( const Lowerer *l, uint32_t unit, uint32_t node )
{
    const Symbol *s = Lowerer_referent( l, unit, node );
    return s != NULL && s->kind == SYM_VALUE ? s : NULL;
}

// The factor that takes a node's numbers to SI: its own, or 1 for none.
static double Lowerer_factorOf( const Lowerer *l, uint32_t unit, uint32_t node )
{
    double factor = Lowerer_value( l, unit, node )->factor;
    return factor != 0.0 ? factor : 1.0;
}

static void *Lowerer_allocate( uint32_t count, size_t size )
{
    void *memory = calloc( count > 0 ? count : 1, size );
    if ( memory == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }
    return memory;
}

//////////////////////////////////////////////////////////////////////////////
// Vectors and rotations
//////////////////////////////////////////////////////////////////////////////

static double Vector_dot( const double a[3], const double b[3] )
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void Vector_cross( const double a[3], const double b[3], double out[3] )
{
    double x[3] = { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    out[0] = x[0];
    out[1] = x[1];
    out[2] = x[2];
}

// Scale to length 1. False for a zero vector.
static bool Vector_normalize( double v[3] )
{
    double length = sqrt( Vector_dot( v, v ) );
    if ( !( length > 0.0 ) ) return false;
    for ( uint32_t i = 0 ; i < 3 ; i++ ) v[i] /= length;
    return true;
}

static void Frame_identity( IrFrame *f )
{
    memset( f, 0, sizeof( *f ) );
    f->axis[0][0] = 1.0;
    f->axis[1][1] = 1.0;
    f->axis[2][2] = 1.0;
}

// Axes with z along `z`, which has length 1. x is the part of the root axis
// least aligned with z that is perpendicular to it, so the choice is fixed.
static void Frame_alongZ( IrFrame *f, const double z[3] )
{
    uint32_t pick = 0;
    for ( uint32_t i = 1 ; i < 3 ; i++ )
    {
        if ( fabs( z[i] ) < fabs( z[ pick ] ) ) pick = i;
    }
    double x[3] = { 0.0, 0.0, 0.0 };
    x[ pick ] = 1.0;
    double along = Vector_dot( x, z );
    for ( uint32_t i = 0 ; i < 3 ; i++ ) x[i] -= along * z[i];
    Vector_normalize( x );
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        f->axis[0][i] = x[i];
        f->axis[2][i] = z[i];
    }
    Vector_cross( f->axis[2], f->axis[0], f->axis[1] );
}

// The axes of a rotation matrix: its columns.
static void Rotation_fromMatrix( const double m[9], double axis[3][3] )
{
    for ( uint32_t c = 0 ; c < 3 ; c++ )
    {
        for ( uint32_t r = 0 ; r < 3 ; r++ ) axis[c][r] = m[ 3 * r + c ];
    }
}

static void Matrix_multiply( const double a[9], const double b[9], double out[9] )
{
    double m[9];
    for ( uint32_t r = 0 ; r < 3 ; r++ )
    {
        for ( uint32_t c = 0 ; c < 3 ; c++ )
        {
            m[ 3 * r + c ] = a[ 3 * r ] * b[c] + a[ 3 * r + 1 ] * b[ 3 + c ] + a[ 3 * r + 2 ] * b[ 6 + c ];
        }
    }
    memcpy( out, m, sizeof( m ) );
}

// A rotation about a unit axis (Rodrigues).
static void Matrix_axisAngle( const double u[3], double angle, double m[9] )
{
    double c = cos( angle );
    double s = sin( angle );
    double t = 1.0 - c;
    m[0] = t * u[0] * u[0] + c;        m[1] = t * u[0] * u[1] - s * u[2]; m[2] = t * u[0] * u[2] + s * u[1];
    m[3] = t * u[0] * u[1] + s * u[2]; m[4] = t * u[1] * u[1] + c;        m[5] = t * u[1] * u[2] - s * u[0];
    m[6] = t * u[0] * u[2] - s * u[1]; m[7] = t * u[1] * u[2] + s * u[0]; m[8] = t * u[2] * u[2] + c;
}

// The nearest exact rotation: the orthogonal polar factor, by Newton's
// iteration M <- (M + M^-T) / 2 (§2.9, D213). The types stage has checked
// that M is within 1e-3 of a rotation, so this converges in a few steps.
static void Matrix_snapToRotation( double m[9] )
{
    for ( uint32_t step = 0 ; step < 20 ; step++ )
    {
        double cof[9] = {
            m[4] * m[8] - m[5] * m[7], m[5] * m[6] - m[3] * m[8], m[3] * m[7] - m[4] * m[6],
            m[2] * m[7] - m[1] * m[8], m[0] * m[8] - m[2] * m[6], m[1] * m[6] - m[0] * m[7],
            m[1] * m[5] - m[2] * m[4], m[2] * m[3] - m[0] * m[5], m[0] * m[4] - m[1] * m[3],
        };
        double det    = m[0] * cof[0] + m[1] * cof[1] + m[2] * cof[2];
        double change = 0.0;
        for ( uint32_t i = 0 ; i < 9 ; i++ )
        {
            double next = 0.5 * ( m[i] + cof[i] / det );      // M^-T is the cofactor matrix over det
            change = fmax( change, fabs( next - m[i] ) );
            m[i] = next;
        }
        if ( change <= 1e-16 ) break;
    }
}

//////////////////////////////////////////////////////////////////////////////
// Static values, in SI
//////////////////////////////////////////////////////////////////////////////

// A static value is known before time starts (D210): built from literals,
// named values, `pi` and the built-in functions, with no `time`, signal or
// port in it. Each of these returns false for a value that isn't static, or
// for a form the IR doesn't lower yet; the caller reports which.

static bool Lowerer_scalar( const Lowerer *l, uint32_t unit, uint32_t node, double *value );
static bool Lowerer_triple( const Lowerer *l, uint32_t unit, uint32_t node, double p[3] );

// The name of a call's callee, or "".
static void Lowerer_callee( const Lowerer *l, uint32_t unit, uint32_t call, char *name, uint32_t size )
{
    uint32_t callee = Lowerer_child( l, unit, call );
    name[0] = '\0';
    if ( Lowerer_kind( l, unit, callee ) != NODE_NAME ) return;
    uint32_t    length;
    const char *text = Lowerer_text( l, unit, Lowerer_node( l, unit, callee )->token, &length );
    if ( length >= size ) return;
    memcpy( name, text, length );
    name[ length ] = '\0';
}

static bool Lowerer_staticCall( const Lowerer *l, uint32_t unit, uint32_t node, double *value )
{
    char name[16];
    Lowerer_callee( l, unit, node, name, sizeof( name ) );

    double   x[8];
    uint32_t n = 0;
    for ( uint32_t a = Lowerer_next( l, unit, Lowerer_child( l, unit, node ) ) ; a != 0 ; a = Lowerer_next( l, unit, a ) )
    {
        if ( n == 8 || !Lowerer_scalar( l, unit, a, &x[n] ) ) return false;
        n++;
    }
    if ( n == 0 ) return false;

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
    else if ( strcmp( name, "min" ) == 0 || strcmp( name, "max" ) == 0 )
    {
        bool isMin = name[1] == 'i';
        *value = x[0];
        for ( uint32_t i = 1 ; i < n ; i++ ) *value = isMin ? fmin( *value, x[i] ) : fmax( *value, x[i] );
    }
    else return false;
    return true;
}

// The operator of a BINARY node, among those the IR lowers.
static bool Lowerer_binaryOp( const Lowerer *l, uint32_t unit, uint32_t node, BinaryOp *op )
{
    uint32_t token = Lowerer_node( l, unit, node )->token;
    switch ( l->model->units[ unit ].tokens.data[ token ].kind )
    {
    case TOK_PLUS:  *op = OP_ADD;      return true;
    case TOK_MINUS: *op = OP_SUBTRACT; return true;
    case TOK_STAR:  *op = OP_MULTIPLY; return true;
    case TOK_SLASH: *op = OP_DIVIDE;   return true;
    case TOK_DOT_PRODUCT:   *op = OP_DOT;   return true;
    case TOK_CROSS_PRODUCT: *op = OP_CROSS; return true;
    default:
        if ( Lowerer_is( l, unit, node, "mod" ) )
        {
            *op = OP_MOD;
            return true;
        }
        return false;
    }
}

static double BinaryOp_apply( BinaryOp op, double a, double b )
{
    switch ( op )
    {
    case OP_ADD:      return a + b;
    case OP_SUBTRACT: return a - b;
    case OP_MULTIPLY: return a * b;
    case OP_DIVIDE:   return a / b;
    case OP_MOD:      return a - b * floor( a / b );            // floored (D163)
    default:          return 0.0;
    }
}

// .x, .y or .z: 0, 1 or 2; else 3.
static uint32_t Lowerer_component( const Lowerer *l, uint32_t unit, uint32_t name )
{
    if ( Lowerer_is( l, unit, name, "x" ) ) return 0;
    if ( Lowerer_is( l, unit, name, "y" ) ) return 1;
    if ( Lowerer_is( l, unit, name, "z" ) ) return 2;
    return 3;
}

static bool Lowerer_triple( const Lowerer *l, uint32_t unit, uint32_t node, double p[3] );

static bool Lowerer_scalar( const Lowerer *l, uint32_t unit, uint32_t node, double *value )
{
    if ( Lowerer_value( l, unit, node )->type != TYPE_SCALAR ) return false;

    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_NUMBER:
    {
        uint32_t    length;
        const char *text = Lowerer_text( l, unit, Lowerer_node( l, unit, node )->token, &length );
        char        spelling[64];
        if ( length >= sizeof( spelling ) ) return false;
        memcpy( spelling, text, length );
        spelling[ length ] = '\0';
        *value = strtod( spelling, NULL ) * Lowerer_factorOf( l, unit, node );
        return true;
    }

    case NODE_QUANTITY:
    {
        double inner;
        if ( !Lowerer_scalar( l, unit, Lowerer_child( l, unit, node ), &inner ) ) return false;
        *value = inner * Lowerer_factorOf( l, unit, node );
        return true;
    }

    case NODE_NAME:
    {
        const Symbol *s = Lowerer_referent( l, unit, node );
        if ( s == NULL ) return false;
        if ( s->kind == SYM_BUILTIN_VALUE && Symbol_is( s, "pi" ) )
        {
            *value = IR_PI;
            return true;
        }
        if ( s->kind != SYM_VALUE ) return false;                // `time`, a body, an element: no static value
        if ( !Lowerer_scalar( l, s->unit, Lowerer_valueNode( l, s ), value ) ) return false;
        uint32_t fallback = Lowerer_defaultNode( l, s );         // for an undefined value (D73)
        return isfinite( *value ) || fallback == 0 || Lowerer_scalar( l, s->unit, fallback, value );
    }

    case NODE_UNARY:
    {
        TokenKind op = l->model->units[ unit ].tokens.data[ Lowerer_node( l, unit, node )->token ].kind;
        if ( op != TOK_MINUS && op != TOK_PLUS ) return false;
        if ( !Lowerer_scalar( l, unit, Lowerer_child( l, unit, node ), value ) ) return false;
        if ( op == TOK_MINUS ) *value = -*value;
        return true;
    }

    case NODE_BINARY:
    {
        uint32_t left  = Lowerer_child( l, unit, node );
        uint32_t right = Lowerer_next( l, unit, left );
        BinaryOp op;
        double   a;
        double   b;
        if ( !Lowerer_binaryOp( l, unit, node, &op ) ) return false;
        if ( op == OP_DOT )
        {
            double u[3];
            double v[3];
            if ( !Lowerer_triple( l, unit, left, u ) || !Lowerer_triple( l, unit, right, v ) ) return false;
            *value = Vector_dot( u, v );
            return true;
        }
        if ( !Lowerer_scalar( l, unit, left, &a ) || !Lowerer_scalar( l, unit, right, &b ) ) return false;
        *value = BinaryOp_apply( op, a, b );
        return true;
    }

    case NODE_CALL:
        return Lowerer_staticCall( l, unit, node, value );

    case NODE_ACCESS:                                            // a static point's or vector's component
    {
        uint32_t base = Lowerer_child( l, unit, node );
        uint32_t c    = Lowerer_component( l, unit, Lowerer_next( l, unit, base ) );
        double   p[3];
        if ( c == 3 || !Lowerer_triple( l, unit, base, p ) ) return false;
        *value = p[c];
        return true;
    }

    default:
        return false;
    }
}

// Entries in brackets, each scaled by `scale`; exactly `count` of them.
static bool Lowerer_entries( const Lowerer *l, uint32_t unit, uint32_t first, double scale, double *out, uint32_t count )
{
    uint32_t i = 0;
    for ( uint32_t e = first ; e != 0 ; e = Lowerer_next( l, unit, e ) )
    {
        if ( i == count || !Lowerer_scalar( l, unit, e, &out[i] ) ) return false;
        out[ i++ ] *= scale;
    }
    return i == count;
}

// Is this a point or a vector? A named list of three is a vector wherever it's
// used as one, and only the use's type says so (§3.4).
static bool Lowerer_isTriple( const Lowerer *l, uint32_t unit, uint32_t node )
{
    const ValueInfo *v = Lowerer_value( l, unit, node );
    return v->type == TYPE_POINT || v->type == TYPE_VECTOR || ( v->type == TYPE_LIST && v->rows == 3 );
}

// A static point or vector, in SI.
static bool Lowerer_triple( const Lowerer *l, uint32_t unit, uint32_t node, double p[3] )
{
    if ( !Lowerer_isTriple( l, unit, node ) ) return false;

    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_POINT:
    case NODE_LIST:
        return Lowerer_entries( l, unit, Lowerer_child( l, unit, node ), Lowerer_factorOf( l, unit, node ), p, 3 );

    case NODE_QUANTITY:
    {
        uint32_t inner = Lowerer_child( l, unit, node );
        NodeKind kind  = Lowerer_kind( l, unit, inner );
        if ( kind != NODE_POINT && kind != NODE_LIST ) return false;
        return Lowerer_entries( l, unit, Lowerer_child( l, unit, inner ), Lowerer_factorOf( l, unit, node ), p, 3 );
    }

    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        if ( s == NULL ) return false;
        return Lowerer_triple( l, s->unit, Lowerer_valueNode( l, s ), p );
    }

    case NODE_UNARY:
    {
        TokenKind op = l->model->units[ unit ].tokens.data[ Lowerer_node( l, unit, node )->token ].kind;
        if ( op != TOK_MINUS && op != TOK_PLUS ) return false;
        if ( !Lowerer_triple( l, unit, Lowerer_child( l, unit, node ), p ) ) return false;
        if ( op == TOK_MINUS ) for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = -p[i];
        return true;
    }

    case NODE_BINARY:
    {
        uint32_t left  = Lowerer_child( l, unit, node );
        uint32_t right = Lowerer_next( l, unit, left );
        BinaryOp op;
        double   a[3];
        double   b[3];
        double   s;
        if ( !Lowerer_binaryOp( l, unit, node, &op ) ) return false;
        switch ( op )
        {
        case OP_ADD:
        case OP_SUBTRACT:
            if ( !Lowerer_triple( l, unit, left, a ) || !Lowerer_triple( l, unit, right, b ) ) return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = op == OP_ADD ? a[i] + b[i] : a[i] - b[i];
            return true;

        case OP_MULTIPLY:
            if ( Lowerer_scalar( l, unit, left, &s ) && Lowerer_triple( l, unit, right, a ) ) {}
            else if ( Lowerer_triple( l, unit, left, a ) && Lowerer_scalar( l, unit, right, &s ) ) {}
            else return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = s * a[i];
            return true;

        case OP_DIVIDE:
            if ( !Lowerer_triple( l, unit, left, a ) || !Lowerer_scalar( l, unit, right, &s ) ) return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = a[i] / s;
            return true;

        case OP_CROSS:
            if ( !Lowerer_triple( l, unit, left, a ) || !Lowerer_triple( l, unit, right, b ) ) return false;
            Vector_cross( a, b, p );
            return true;

        default:
            return false;
        }
    }

    case NODE_CALL:                                              // mid(a, b) and avg(a, ...): the centroid (D40)
    {
        char name[16];
        Lowerer_callee( l, unit, node, name, sizeof( name ) );
        if ( strcmp( name, "mid" ) != 0 && strcmp( name, "avg" ) != 0 ) return false;
        double   sum[3] = { 0.0, 0.0, 0.0 };
        uint32_t n      = 0;
        for ( uint32_t a = Lowerer_next( l, unit, Lowerer_child( l, unit, node ) ) ; a != 0 ; a = Lowerer_next( l, unit, a ) )
        {
            double q[3];
            if ( !Lowerer_triple( l, unit, a, q ) ) return false;
            for ( uint32_t i = 0 ; i < 3 ; i++ ) sum[i] += q[i];
            n++;
        }
        if ( n == 0 ) return false;
        for ( uint32_t i = 0 ; i < 3 ; i++ ) p[i] = sum[i] / n;
        return true;
    }

    default:
        return false;
    }
}

// A static 3×3 matrix, row by row, in SI. A grid under a unit is typed as
// a grid, and the quantity around it as the matrix, so the type isn't asked.
static bool Lowerer_matrix( const Lowerer *l, uint32_t unit, uint32_t node, double m[9] )
{
    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_CALL:
    {
        char name[16];
        Lowerer_callee( l, unit, node, name, sizeof( name ) );
        if ( strcmp( name, "diag" ) != 0 ) return false;
        double d[3];
        if ( !Lowerer_entries( l, unit, Lowerer_next( l, unit, Lowerer_child( l, unit, node ) ), 1.0, d, 3 ) ) return false;
        memset( m, 0, 9 * sizeof( double ) );
        m[0] = d[0];
        m[4] = d[1];
        m[8] = d[2];
        return true;
    }

    case NODE_GRID:
    {
        uint32_t row = Lowerer_child( l, unit, node );
        for ( uint32_t r = 0 ; r < 3 ; r++, row = Lowerer_next( l, unit, row ) )
        {
            if ( row == 0 || !Lowerer_entries( l, unit, Lowerer_child( l, unit, row ), 1.0, &m[ 3 * r ], 3 ) ) return false;
        }
        return row == 0;
    }

    case NODE_QUANTITY:
    {
        if ( !Lowerer_matrix( l, unit, Lowerer_child( l, unit, node ), m ) ) return false;
        double factor = Lowerer_factorOf( l, unit, node );
        for ( uint32_t i = 0 ; i < 9 ; i++ ) m[i] *= factor;
        return true;
    }

    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        if ( s == NULL ) return false;
        return Lowerer_matrix( l, s->unit, Lowerer_valueNode( l, s ), m );
    }

    default:
        return false;
    }
}

// An axis letter's index: X 0, Y 1, Z 2; else 3.
static uint32_t Axis_index( char letter )
{
    return letter == 'X' ? 0 : letter == 'Y' ? 1 : letter == 'Z' ? 2 : 3;
}

// A point triad (§2.9): the origin, a point on the tag's first axis, and a
// point toward its second. The types stage has checked the tag and that the
// points are not collinear, when they are static.
static bool Lowerer_triad( const Lowerer *l, uint32_t unit, uint32_t first, double axis[3][3] )
{
    double   p[3][3];
    uint32_t e = first;
    for ( uint32_t i = 0 ; i < 3 ; i++, e = Lowerer_next( l, unit, e ) )
    {
        if ( !Lowerer_triple( l, unit, e, p[i] ) ) return false;
    }
    uint32_t    length;
    const char *tag = Lowerer_text( l, unit, Lowerer_node( l, unit, e )->token, &length );   // with its quotes
    uint32_t    a   = Axis_index( tag[2] );
    uint32_t    b   = Axis_index( tag[3] );
    uint32_t    c   = 3 - a - b;

    double u[3] = { p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2] };
    double w[3] = { p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2] };
    if ( !Vector_normalize( u ) ) return false;
    double along = Vector_dot( w, u );
    for ( uint32_t i = 0 ; i < 3 ; i++ ) w[i] -= along * u[i];
    if ( !Vector_normalize( w ) ) return false;

    double third[3];
    if ( ( a + 1 ) % 3 == b ) Vector_cross( u, w, third );      // X then Y, Y then Z, Z then X
    else                      Vector_cross( w, u, third );
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        axis[a][i] = u[i];
        axis[b][i] = w[i];
        axis[c][i] = third[i];
    }
    return true;
}

// Euler or Tait–Bryan angles (D140): primed labels compose intrinsically,
// unprimed ones about the fixed axes. `scale` is the unit after `|>`, if any.
static bool Lowerer_euler( const Lowerer *l, uint32_t unit, uint32_t first, double scale, double axis[3][3] )
{
    double m[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    for ( uint32_t e = first ; e != 0 ; e = Lowerer_next( l, unit, e ) )
    {
        uint32_t    label = Lowerer_child( l, unit, e );
        uint32_t    length;                                      // a primed label is longer than one letter
        const char *text  = Lowerer_text( l, unit, Lowerer_node( l, unit, label )->token, &length );
        double      angle;
        if ( !Lowerer_scalar( l, unit, Lowerer_next( l, unit, label ), &angle ) ) return false;

        double u[3] = { 0.0, 0.0, 0.0 };
        u[ Axis_index( text[0] ) ] = 1.0;
        double r[9];
        Matrix_axisAngle( u, angle * scale, r );
        if ( length > 1 ) Matrix_multiply( m, r, m );            // intrinsic: about the moved axes
        else              Matrix_multiply( r, m, m );            // extrinsic: about the fixed ones
    }
    Rotation_fromMatrix( m, axis );
    return true;
}

// A static orientation, as its axes.
static bool Lowerer_rotation( const Lowerer *l, uint32_t unit, uint32_t node, double axis[3][3] )
{
    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        if ( s == NULL ) return false;
        return Lowerer_rotation( l, s->unit, Lowerer_valueNode( l, s ), axis );
    }

    case NODE_QUANTITY:                                          // Euler angles under the unit after `|>`
    {
        uint32_t inner = Lowerer_child( l, unit, node );
        if ( Lowerer_kind( l, unit, inner ) != NODE_ORIENTATION ) return false;
        uint32_t first = Lowerer_child( l, unit, inner );
        if ( Lowerer_kind( l, unit, first ) != NODE_PROPERTY ) return false;
        return Lowerer_euler( l, unit, first, Lowerer_factorOf( l, unit, node ), axis );
    }

    case NODE_QUATERNION:
    {
        double   q[4];
        uint32_t n = 0;
        for ( uint32_t e = Lowerer_child( l, unit, node ) ; e != 0 ; e = Lowerer_next( l, unit, e ) )
        {
            if ( n == 4 || !Lowerer_scalar( l, unit, e, &q[n] ) ) return false;
            n++;
        }
        if ( n == 1 ) { q[1] = 0.0; q[2] = 0.0; q[3] = 0.0; }
        else if ( n != 4 ) return false;
        double length = sqrt( q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3] );
        if ( !( length > 0.0 ) ) return false;
        double w = q[0] / length, x = q[1] / length, y = q[2] / length, z = q[3] / length;
        double m[9] = {
            1 - 2 * ( y * y + z * z ), 2 * ( x * y - w * z ),     2 * ( x * z + w * y ),
            2 * ( x * y + w * z ),     1 - 2 * ( x * x + z * z ), 2 * ( y * z - w * x ),
            2 * ( x * z - w * y ),     2 * ( y * z + w * x ),     1 - 2 * ( x * x + y * y ),
        };
        Rotation_fromMatrix( m, axis );
        return true;
    }

    case NODE_ORIENTATION:
    {
        uint32_t first = Lowerer_child( l, unit, node );
        uint32_t count = 0;
        uint32_t last  = 0;
        for ( uint32_t e = first ; e != 0 ; e = Lowerer_next( l, unit, e ) )
        {
            count++;
            last = e;
        }
        if ( Lowerer_kind( l, unit, first ) == NODE_PROPERTY ) return Lowerer_euler( l, unit, first, 1.0, axis );
        if ( count == 1 && Lowerer_kind( l, unit, first ) == NODE_QUATERNION ) return Lowerer_rotation( l, unit, first, axis );
        if ( count == 1 )                                        // a matrix
        {
            double m[9];
            if ( !Lowerer_matrix( l, unit, first, m ) ) return false;
            Matrix_snapToRotation( m );
            Rotation_fromMatrix( m, axis );
            return true;
        }
        if ( count == 2 )                                        // an angle and an axis
        {
            double angle;
            double u[3];
            if ( !Lowerer_scalar( l, unit, first, &angle ) ) return false;
            if ( !Lowerer_triple( l, unit, Lowerer_next( l, unit, first ), u ) || !Vector_normalize( u ) ) return false;
            double m[9];
            Matrix_axisAngle( u, angle, m );
            Rotation_fromMatrix( m, axis );
            return true;
        }
        if ( count == 4 && Lowerer_kind( l, unit, last ) == NODE_STRING ) return Lowerer_triad( l, unit, first, axis );
        return false;
    }

    default:
        return false;
    }
}

// A static frame: `<[ p, o ]>`, or a name for one.
static bool Lowerer_frame( const Lowerer *l, uint32_t unit, uint32_t node, IrFrame *frame )
{
    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        if ( s == NULL ) return false;
        return Lowerer_frame( l, s->unit, Lowerer_valueNode( l, s ), frame );
    }

    case NODE_FRAME:
    {
        uint32_t point = Lowerer_child( l, unit, node );
        return Lowerer_triple( l, unit, point, frame->origin )
            && Lowerer_rotation( l, unit, Lowerer_next( l, unit, point ), frame->axis );
    }

    default:
        return false;
    }
}

// A static spatial vector in SI, its linear half first: `[| … ; … |]`, or a
// name for one (D64).
static bool Lowerer_spatial( const Lowerer *l, uint32_t unit, uint32_t node, double out[6] )
{
    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        if ( s == NULL ) return false;
        return Lowerer_spatial( l, s->unit, Lowerer_valueNode( l, s ), out );
    }

    case NODE_SPATIAL:
    {
        uint32_t i = 0;
        for ( uint32_t half = Lowerer_child( l, unit, node ) ; half != 0 ; half = Lowerer_next( l, unit, half ) )
        {
            double   factor = Lowerer_factorOf( l, unit, half );
            uint32_t e      = Lowerer_child( l, unit, half );
            for ( uint32_t k = 0 ; k < 3 ; k++, e = Lowerer_next( l, unit, e ) )   // then the half's unit
            {
                if ( !Lowerer_scalar( l, unit, e, &out[i] ) ) return false;
                out[ i++ ] *= factor;
            }
        }
        return true;
    }

    default:
        return false;
    }
}

// The usual error for a value the IR can't compute.
static bool Lowerer_failStatic( Lowerer *l, uint32_t unit, uint32_t node, const char *what )
{
    return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "not implemented yet: lowering this %s to the IR, which takes a value "
                           "known before time starts here, built from literals, named values and built-in functions (D210)", what );
}

//////////////////////////////////////////////////////////////////////////////
// Properties
//////////////////////////////////////////////////////////////////////////////

static bool Lowerer_keyIs( const Lowerer *l, uint32_t unit, uint32_t key, const char *name )
{
    return Lowerer_is( l, unit, key, name );
}

// The `name: …;` statement in a block of them, or 0.
static uint32_t Lowerer_blockStatement( const Lowerer *l, uint32_t unit, uint32_t block, const char *name )
{
    for ( uint32_t s = Lowerer_child( l, unit, block ) ; s != 0 ; s = Lowerer_next( l, unit, s ) )
    {
        if ( Lowerer_kind( l, unit, s ) != NODE_DECLARATION || Lowerer_info( l, unit, s )->role != ROLE_PROPERTY ) continue;
        if ( Lowerer_keyIs( l, unit, Lowerer_child( l, unit, s ), name ) ) return s;
    }
    return 0;
}

// The value of property `name` in a block of statements, or 0.
static uint32_t Lowerer_blockProperty( const Lowerer *l, uint32_t unit, uint32_t block, const char *name )
{
    uint32_t s = Lowerer_blockStatement( l, unit, block, name );
    return s != 0 ? Lowerer_child( l, unit, Lowerer_next( l, unit, Lowerer_child( l, unit, s ) ) ) : 0;
}

// The value of property `name` on an element declaration, in either shape (D152), or 0.
static uint32_t Lowerer_elementProperty( const Lowerer *l, uint32_t unit, uint32_t declaration, const char *name )
{
    uint32_t key   = Lowerer_child( l, unit, declaration );
    uint32_t value = Lowerer_next( l, unit, key );
    uint32_t head  = Lowerer_child( l, unit, value );
    uint32_t rest  = Lowerer_next( l, unit, head );
    if ( Lowerer_kind( l, unit, value ) == NODE_TYPED_BLOCK ) return Lowerer_blockProperty( l, unit, rest, name );

    for ( uint32_t item = rest ; item != 0 ; item = Lowerer_next( l, unit, item ) )
    {
        if ( Lowerer_kind( l, unit, item ) != NODE_PROPERTY ) continue;
        uint32_t itemKey = Lowerer_child( l, unit, item );
        if ( Lowerer_keyIs( l, unit, itemKey, name ) ) return Lowerer_next( l, unit, itemKey );
    }
    return 0;
}

// An element's positional points (§4.3, D209), up to `room`. Returns the count.
static uint32_t Lowerer_positional( const Lowerer *l, uint32_t unit, uint32_t declaration, uint32_t *points, uint32_t room )
{
    uint32_t key   = Lowerer_child( l, unit, declaration );
    uint32_t value = Lowerer_next( l, unit, key );
    if ( Lowerer_kind( l, unit, value ) != NODE_ITEMS ) return 0;
    uint32_t count = 0;
    for ( uint32_t item = Lowerer_next( l, unit, Lowerer_child( l, unit, value ) ) ; item != 0 ; item = Lowerer_next( l, unit, item ) )
    {
        if ( Lowerer_kind( l, unit, item ) == NODE_PROPERTY ) continue;
        if ( count < room ) points[ count ] = item;
        count++;
    }
    return count;
}

//////////////////////////////////////////////////////////////////////////////
// Systems, gravity and bodies
//////////////////////////////////////////////////////////////////////////////

// An axis letter of D219, as a unit vector in FLU.
static void Axes_letterInFlu( char letter, double v[3] )
{
    v[0] = letter == 'F' ? 1.0 : letter == 'B' ? -1.0 : 0.0;
    v[1] = letter == 'L' ? 1.0 : letter == 'R' ? -1.0 : 0.0;
    v[2] = letter == 'U' ? 1.0 : letter == 'D' ? -1.0 : 0.0;
}

static bool tryLowerSystems( Lowerer *l )
{
    const Model *m    = l->model;
    IrModel     *ir   = l->ir;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        const Symbol *system = &m->symbols[s];
        if ( system->kind != SYM_SYSTEM || s == m->rootSystem ) continue;
        return Lowerer_failAt( l, system->unit, system->token, "not implemented yet: the nested system '%.*s' in the IR; its placement in "
                               "its parent waits on instantiation (D218)", (int)system->length, system->name );
    }

    const Symbol *root = &m->symbols[ m->rootSystem ];
    ir->systems     = (IrSystem *)Lowerer_allocate( 1, sizeof( IrSystem ) );
    ir->systemCount = 1;
    IrSystem *out = &ir->systems[0];
    out->name   = root->name;
    out->length = root->length;
    out->parent = 0;
    Frame_identity( &out->pose );

    uint32_t name  = Lowerer_child( l, root->unit, root->node );
    uint32_t block = Lowerer_next( l, root->unit, name );
    uint32_t code  = Lowerer_blockProperty( l, root->unit, block, "axes" );
    uint32_t length;
    const char *text = Lowerer_text( l, root->unit, Lowerer_node( l, root->unit, code )->token, &length );
    if ( length != 3 ) return Lowerer_failAt( l, root->unit, Lowerer_at( l, root->unit, code ), "an 'axes:' code is three letters (D219)" );
    memcpy( out->axes, text, 3 );
    out->axes[3] = '\0';
    for ( uint32_t i = 0 ; i < 3 ; i++ ) Axes_letterInFlu( text[i], ir->rootInFlu[i] );
    return true;
}

static bool tryLowerGravity( Lowerer *l )
{
    const Model *m = l->model;
    for ( uint32_t u = 0 ; u < m->unitCount ; u++ )
    {
        uint32_t node = m->gravityNode;
        if ( node == 0 || node >= m->units[u].ast.count || Lowerer_kind( l, u, node ) != NODE_DECLARATION ) continue;
        if ( Lowerer_info( l, u, node )->role != ROLE_PROPERTY ) continue;
        uint32_t key = Lowerer_child( l, u, node );
        if ( !Lowerer_keyIs( l, u, key, "gravity" ) ) continue;

        uint32_t value = Lowerer_child( l, u, Lowerer_next( l, u, key ) );
        if ( !Lowerer_triple( l, u, value, l->ir->gravity ) ) return Lowerer_failStatic( l, u, value, "gravity" );
        return true;                                             // in the root's axes already (D220)
    }
    const Symbol *root = &m->symbols[ m->rootSystem ];
    return Lowerer_failAt( l, root->unit, root->token, "the IR needs the model's 'gravity:' (§4.11, D31)" );
}

static bool tryLowerBodies( Lowerer *l )
{
    const Model *m     = l->model;
    IrModel     *ir    = l->ir;
    uint32_t     count = 1;                                      // the world
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ ) count += m->symbols[s].kind == SYM_BODY ? 1 : 0;

    ir->bodies    = (IrBody *)Lowerer_allocate( count, sizeof( IrBody ) );
    ir->bodyCount = 1;
    ir->bodies[0].name   = "world";
    ir->bodies[0].length = 5;

    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        const Symbol *body = &m->symbols[s];
        if ( body->kind != SYM_BODY ) continue;

        uint32_t name    = Lowerer_child( l, body->unit, body->node );
        uint32_t block   = Lowerer_next( l, body->unit, name );
        uint32_t mass    = Lowerer_blockProperty( l, body->unit, block, "mass" );
        uint32_t cg      = Lowerer_blockProperty( l, body->unit, block, "cg" );
        uint32_t inertia = Lowerer_blockProperty( l, body->unit, block, "inertia" );

        IrBody *out = &ir->bodies[ ir->bodyCount ];
        out->name   = body->name;
        out->length = body->length;
        out->system = 0;                                         // the root: the only system yet
        if ( !Lowerer_scalar( l, body->unit, mass, &out->mass ) )       return Lowerer_failStatic( l, body->unit, mass, "mass" );
        if ( !Lowerer_triple( l, body->unit, cg, out->cg ) )            return Lowerer_failStatic( l, body->unit, cg, "cg" );
        if ( !Lowerer_matrix( l, body->unit, inertia, out->inertia ) )  return Lowerer_failStatic( l, body->unit, inertia, "inertia" );
        // The inertia's basis is the owning system's axes at the cg (§4.2, D221),
        // which for the root are the root frame's.

        l->bodyOf[s] = ir->bodyCount++;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Joints
//////////////////////////////////////////////////////////////////////////////

// How far apart two directions that must agree may point, in radians (D223): the
// tolerance a written rotation has (D213).
#define IR_AXIS_TOLERANCE 1e-3

static bool IrJointKind_of( const ElementInfo *type, IrJointKind *kind )
{
    static const char *const names[ IR_JOINT_KIND_COUNT ] = { "lock", "revolute", "prismatic", "spherical", "universal", "distance", "planar" };
    for ( uint32_t k = 0 ; k < IR_JOINT_KIND_COUNT ; k++ )
    {
        if ( strcmp( type->name, names[k] ) == 0 )
        {
            *kind = (IrJointKind)k;
            return true;
        }
    }
    if ( strcmp( type->name, "spline" ) == 0 )                   // an alias of prismatic (D48)
    {
        *kind = IR_JOINT_PRISMATIC;
        return true;
    }
    if ( strcmp( type->name, "fixed" ) == 0 )                    // rigid, as a lock is, and in the driveline's section (§4.5)
    {
        *kind = IR_JOINT_LOCK;
        return true;
    }
    return false;
}

// An endpoint's IR body.
static uint32_t Lowerer_endpoint( const Lowerer *l, uint32_t symbol )
{
    return l->model->symbols[ symbol ].kind == SYM_BODY ? l->bodyOf[ symbol ] : (uint32_t)IR_WORLD;
}

// A joint's placement, from its properties (§4.3).
static bool tryPlaceJoint( Lowerer *l, const Symbol *s, IrJoint *joint )
{
    uint32_t unit = s->unit;
    Frame_identity( &joint->frame );

    switch ( joint->kind )
    {
    case IR_JOINT_LOCK:                                          // `at:` is optional (D244)
    {
        uint32_t at = Lowerer_elementProperty( l, unit, s->node, "at" );
        if ( at != 0 && !Lowerer_triple( l, unit, at, joint->frame.origin ) ) return Lowerer_failStatic( l, unit, at, "point" );
        return true;
    }

    case IR_JOINT_REVOLUTE:
    case IR_JOINT_PRISMATIC:
    {
        uint32_t at   = Lowerer_elementProperty( l, unit, s->node, "at" );
        uint32_t axis = Lowerer_elementProperty( l, unit, s->node, "axis" );
        double   z[3];
        if ( !Lowerer_triple( l, unit, at, joint->frame.origin ) ) return Lowerer_failStatic( l, unit, at, "point" );
        if ( !Lowerer_triple( l, unit, axis, z ) )                 return Lowerer_failStatic( l, unit, axis, "axis" );
        if ( !Vector_normalize( z ) )
        {
            return Lowerer_failAt( l, unit, Lowerer_at( l, unit, axis ), "a joint's axis must not be zero (§4.3)" );
        }
        Frame_alongZ( &joint->frame, z );
        return true;
    }

    case IR_JOINT_SPHERICAL:
    {
        uint32_t at = Lowerer_elementProperty( l, unit, s->node, "at" );
        if ( !Lowerer_triple( l, unit, at, joint->frame.origin ) ) return Lowerer_failStatic( l, unit, at, "point" );
        return true;
    }

    case IR_JOINT_UNIVERSAL:
    {
        uint32_t frame = Lowerer_elementProperty( l, unit, s->node, "frame" );
        if ( frame != 0 )
        {
            if ( !Lowerer_frame( l, unit, frame, &joint->frame ) ) return Lowerer_failStatic( l, unit, frame, "frame" );
            return true;
        }

        // By points (D209): x along u × w, y along w × x, with u = a − c and w = b − c.
        uint32_t points[3];
        double   p[3][3];
        if ( Lowerer_positional( l, unit, s->node, points, 3 ) != 3 ) return Lowerer_failAt( l, unit, s->token, "a universal takes 'frame:' or three points (§4.3)" );
        for ( uint32_t i = 0 ; i < 3 ; i++ )
        {
            if ( !Lowerer_triple( l, unit, points[i], p[i] ) ) return Lowerer_failStatic( l, unit, points[i], "point" );
        }
        double u[3] = { p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2] };
        double w[3] = { p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2] };
        double x[3];
        double y[3];
        Vector_cross( u, w, x );
        Vector_cross( w, x, y );
        if ( !Vector_normalize( x ) || !Vector_normalize( y ) )
        {
            return Lowerer_failAt( l, unit, Lowerer_at( l, unit, points[0] ), "a universal's points c, a and b must not lie on one line (§4.3, D209)" );
        }
        memcpy( joint->frame.origin, p[0], sizeof( p[0] ) );
        memcpy( joint->frame.axis[0], x, sizeof( x ) );
        memcpy( joint->frame.axis[1], y, sizeof( y ) );
        Vector_cross( x, y, joint->frame.axis[2] );
        return true;
    }

    case IR_JOINT_DISTANCE:
    {
        uint32_t points[2];
        if ( Lowerer_positional( l, unit, s->node, points, 2 ) != 2 ) return Lowerer_failAt( l, unit, s->token, "a distance takes two points (§4.3)" );
        if ( !Lowerer_triple( l, unit, points[0], joint->frame.origin ) ) return Lowerer_failStatic( l, unit, points[0], "point" );
        if ( !Lowerer_triple( l, unit, points[1], joint->point ) )        return Lowerer_failStatic( l, unit, points[1], "point" );
        return true;
    }

    case IR_JOINT_PLANAR:
    {
        uint32_t at     = Lowerer_elementProperty( l, unit, s->node, "at" );
        uint32_t normal = Lowerer_elementProperty( l, unit, s->node, "normal" );
        uint32_t axis   = Lowerer_elementProperty( l, unit, s->node, "axis" );
        double   x[3];
        double   z[3];
        if ( !Lowerer_triple( l, unit, at, joint->frame.origin ) ) return Lowerer_failStatic( l, unit, at, "point" );
        if ( !Lowerer_triple( l, unit, normal, z ) )               return Lowerer_failStatic( l, unit, normal, "normal" );
        if ( !Lowerer_triple( l, unit, axis, x ) )                 return Lowerer_failStatic( l, unit, axis, "axis" );
        if ( !Vector_normalize( z ) ) return Lowerer_failAt( l, unit, Lowerer_at( l, unit, normal ), "a planar joint's normal must not be zero (§4.3)" );
        if ( !Vector_normalize( x ) ) return Lowerer_failAt( l, unit, Lowerer_at( l, unit, axis ), "a joint's axis must not be zero (§4.3)" );
        if ( fabs( Vector_dot( x, z ) ) > IR_AXIS_TOLERANCE )
        {
            return Lowerer_failAt( l, unit, Lowerer_at( l, unit, axis ), "a planar joint's 'axis' lies in its plane, perpendicular to 'normal' (§4.3, D96)" );
        }
        double y[3];
        Vector_cross( z, x, y );                                 // the v axis (D96)
        Vector_normalize( y );
        memcpy( joint->frame.axis[1], y, sizeof( y ) );
        memcpy( joint->frame.axis[2], z, sizeof( z ) );
        Vector_cross( y, z, joint->frame.axis[0] );
        return true;
    }

    default:
        return false;
    }
}

//////////////////////////////////////////////////////////////////////////////
// Force elements
//////////////////////////////////////////////////////////////////////////////

// Where an element's law property is given (D45, D200): on the instance
// itself for an inline law, else on its definition, else on the nearest
// definition that one refines. Returns the value node, or 0 when none gives
// it, with its unit in *unit.
static uint32_t Lowerer_lawProperty( const Lowerer *l, const Symbol *s, const char *name, uint32_t *unit )
{
    *unit = s->unit;
    uint32_t value = Lowerer_elementProperty( l, s->unit, s->node, name );
    if ( value != 0 ) return value;

    // The instance's head names its definition, when it has one.
    uint32_t key        = Lowerer_child( l, s->unit, s->node );
    uint32_t head       = Lowerer_child( l, s->unit, Lowerer_next( l, s->unit, key ) );
    uint32_t definition = Lowerer_info( l, s->unit, head )->symbol;
    while ( definition != 0 && l->model->symbols[ definition ].kind == SYM_DEFINITION )
    {
        const Symbol *d = &l->model->symbols[ definition ];
        value = Lowerer_elementProperty( l, d->unit, d->node, name );
        if ( value != 0 )
        {
            *unit = d->unit;
            return value;
        }
        definition = d->base;
    }
    return 0;
}

// A law's scalar in SI, or 0 when nothing gives it. *given says which.
static bool Lowerer_lawScalar( Lowerer *l, const Symbol *s, const char *name, double *value, bool *given )
{
    uint32_t unit = 0;
    uint32_t node = Lowerer_lawProperty( l, s, name, &unit );
    *value = 0;
    *given = node != 0;
    if ( node == 0 ) return true;
    if ( !Lowerer_scalar( l, unit, node, value ) ) return Lowerer_failStatic( l, unit, node, name );
    return true;
}

// What may be beyond a map's entries, by its use.
enum MapUse
{
    MAP_USE_CONVERTER,           // a torque converter's curve, which only clamps (D227)
    MAP_USE_TABLE,               // an engine's, a tire's or the ground's, where only clamp is implemented
    MAP_USE_CURVE,               // a driver's or a TSDA's: clamp or extrapolate, for each axis
};

static bool tryLowerMap( Lowerer *l, uint32_t unit, uint32_t use, MapUse mapUse, uint32_t *index );
static bool Lowerer_isFirstAxis( const Lowerer *l, uint32_t unit, uint32_t use, const char *name );
static bool Lowerer_isLengthFirst( const Lowerer *l, uint32_t unit, uint32_t use );

static bool tryLowerTsda( Lowerer *l, const Link *link, const Symbol *c, IrForce *out )
{
    out->name   = c->name;
    out->length = c->length;
    out->system = 0;
    out->kind   = IR_FORCE_TSDA;
    out->body1  = Lowerer_endpoint( l, link->from );
    out->body2  = Lowerer_endpoint( l, link->to );

    // A TSDA in a slot has no points to act between (D45).
    if ( c->kind != SYM_INSTANCE )
    {
        return Lowerer_failAt( l, link->unit, Lowerer_at( l, link->unit, link->node ), "a TSDA in the assembly is a positioned instance, "
                               "with 'p1:' and 'p2:' (D45)" );
    }

    uint32_t p1 = Lowerer_elementProperty( l, c->unit, c->node, "p1" );
    uint32_t p2 = Lowerer_elementProperty( l, c->unit, c->node, "p2" );
    if ( !Lowerer_triple( l, c->unit, p1, out->p1 ) ) return Lowerer_failStatic( l, c->unit, p1, "point" );
    if ( !Lowerer_triple( l, c->unit, p2, out->p2 ) ) return Lowerer_failStatic( l, c->unit, p2, "point" );
    double span[3] = { out->p2[0] - out->p1[0], out->p2[1] - out->p1[1], out->p2[2] - out->p1[2] };
    if ( Vector_dot( span, span ) == 0 )
    {
        return Lowerer_failAt( l, c->unit, c->token, "the TSDA '%.*s' has no line of action: its p1 and p2 are the same point (D46)",
                               (int)c->length, c->name );
    }

    bool hasRate    = false;
    bool hasDamping = false;
    bool hasFree    = false;
    if ( !Lowerer_lawScalar( l, c, "rate", &out->rate, &hasRate ) )          return false;
    uint32_t damperUnit = 0;
    uint32_t damper     = Lowerer_lawProperty( l, c, "damping", &damperUnit );
    out->hasDamperCurve = damper != 0 && Lowerer_value( l, damperUnit, damper )->type == TYPE_MAP;
    if ( out->hasDamperCurve )                                   // D245
    {
        hasDamping       = true;
        out->lengthFirst = Lowerer_isLengthFirst( l, damperUnit, damper );
        if ( !tryLowerMap( l, damperUnit, damper, MAP_USE_CURVE, &out->damperCurve ) ) return false;
    }
    else if ( !Lowerer_lawScalar( l, c, "damping", &out->damping, &hasDamping ) ) return false;
    if ( !Lowerer_lawScalar( l, c, "free", &out->free, &hasFree ) )          return false;

    uint32_t unit  = 0;
    uint32_t curve = Lowerer_lawProperty( l, c, "force", &unit );
    out->hasCurve = curve != 0;

    // D158 and D243, checked here until the types stage follows definitions' laws.
    if ( !hasRate && !hasDamping && !out->hasCurve )
    {
        return Lowerer_failAt( l, c->unit, c->token, "the TSDA '%.*s' gives neither 'rate' nor 'damping', nor 'force'; it needs at least one (D158, D243)",
                               (int)c->length, c->name );
    }
    if ( out->hasCurve && ( hasRate || hasFree ) )
    {
        return Lowerer_failAt( l, c->unit, c->token, "the TSDA '%.*s' gives both 'force' and '%s'; its spring is a curve, or a 'rate' with its "
                               "'free' length (D243)", (int)c->length, c->name, hasRate ? "rate" : "free" );
    }
    if ( hasRate != hasFree )
    {
        return Lowerer_failAt( l, c->unit, c->token, hasRate ? "the TSDA '%.*s' gives 'rate' without 'free'; a spring needs its free length (D158)"
                                                             : "the TSDA '%.*s' gives 'free' without 'rate'; only a spring has a free length (D158)",
                               (int)c->length, c->name );
    }
    return !out->hasCurve || tryLowerMap( l, unit, curve, MAP_USE_CURVE, &out->curve );
}

// Its force and torque come with their drivers.
static bool tryLowerLoad( Lowerer *l, const Link *link, const Symbol *c, IrForce *out )
{
    out->name   = c->name;
    out->length = c->length;
    out->system = 0;
    out->kind   = IR_FORCE_LOAD;
    out->body1  = Lowerer_endpoint( l, link->from );
    out->body2  = Lowerer_endpoint( l, link->to );
    uint32_t at = Lowerer_elementProperty( l, c->unit, c->node, "at" );
    return Lowerer_triple( l, c->unit, at, out->p1 ) || Lowerer_failStatic( l, c->unit, at, "point" );
}

// A law's spatial vector in SI, or zeros when nothing gives it. *given says which.
static bool Lowerer_lawSpatial( Lowerer *l, const Symbol *s, const char *name, double value[6], bool *given )
{
    uint32_t unit = 0;
    uint32_t node = Lowerer_lawProperty( l, s, name, &unit );
    *given = node != 0;
    if ( node == 0 ) return true;                                // the IR's arrays start at zero
    if ( !Lowerer_spatial( l, unit, node, value ) ) return Lowerer_failStatic( l, unit, node, name );
    return true;
}

static bool tryLowerBushing( Lowerer *l, const Link *link, const Symbol *c, IrForce *out )
{
    out->name   = c->name;
    out->length = c->length;
    out->system = 0;
    out->kind   = IR_FORCE_BUSHING;
    out->body1  = Lowerer_endpoint( l, link->from );             // the frame's axes stay with it (D224)
    out->body2  = Lowerer_endpoint( l, link->to );

    if ( c->kind != SYM_INSTANCE )
    {
        return Lowerer_failAt( l, link->unit, Lowerer_at( l, link->unit, link->node ), "a bushing in the assembly is a positioned instance, "
                               "with 'frame:' (D45, D62)" );
    }

    uint32_t frame = Lowerer_elementProperty( l, c->unit, c->node, "frame" );
    if ( !Lowerer_frame( l, c->unit, frame, &out->frame ) ) return Lowerer_failStatic( l, c->unit, frame, "frame" );

    bool hasStiffness = false;
    bool hasDamping   = false;
    if ( !Lowerer_lawSpatial( l, c, "stiffness", out->spring, &hasStiffness ) ) return false;
    if ( !Lowerer_lawSpatial( l, c, "damping", out->damper, &hasDamping ) )     return false;

    // D165, checked here until the types stage follows definitions' laws.
    if ( !hasStiffness && !hasDamping )
    {
        return Lowerer_failAt( l, c->unit, c->token, "the bushing '%.*s' gives neither 'stiffness' nor 'damping'; it needs at least one (D165)",
                               (int)c->length, c->name );
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Brakes and links
//////////////////////////////////////////////////////////////////////////////

// The axis of the revolute that locates a body. The assembly stage has made
// sure that a body on a <shaft>, and a brake's wheel, has exactly one (D65, D228).
static void Lowerer_bodyAxis( const Lowerer *l, uint32_t body, double axis[3] )
{
    for ( uint32_t j = 0 ; j < l->ir->jointCount ; j++ )
    {
        const IrJoint *joint = &l->ir->joints[j];
        if ( joint->kind != IR_JOINT_REVOLUTE || ( joint->base != body && joint->follower != body ) ) continue;
        memcpy( axis, joint->frame.axis[2], 3 * sizeof( double ) );
    }
}

// The capacity of a brake, a clutch or a lock-up, given by `node` (D228).
static bool tryLowerCapacity( Lowerer *l, uint32_t unit, uint32_t node, double *capacity )
{
    if ( !Lowerer_scalar( l, unit, node, capacity ) ) return Lowerer_failStatic( l, unit, node, "capacity" );
    if ( isfinite( *capacity ) && *capacity > 0 ) return true;
    return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "a 'capacity' must be positive (§4.4, §4.5, D228, D232)" );
}

// A brake's axis waits for every joint; its command comes with its driver.
static bool tryLowerBrake( Lowerer *l, const Link *link, const Symbol *c, IrBrake *out )
{
    out->name    = c->name;
    out->length  = c->length;
    out->wheel   = Lowerer_endpoint( l, link->from );
    out->carrier = Lowerer_endpoint( l, link->to );
    uint32_t unit     = 0;
    uint32_t capacity = Lowerer_lawProperty( l, c, "capacity", &unit );
    return tryLowerCapacity( l, unit, capacity, &out->capacity );
}

//////////////////////////////////////////////////////////////////////////////
// Surfaces and tires (§4.9, §4.10)
//////////////////////////////////////////////////////////////////////////////

static uint32_t Lowerer_typedBlock( const Lowerer *l, const Symbol *s );
static bool Lowerer_list( const Lowerer *l, uint32_t unit, uint32_t node, double scale, double *out, uint32_t count );

// The surface of the body `symbol`, once. The assembly stage has made sure it has one.
static bool tryLowerSurface( Lowerer *l, uint32_t symbol, uint32_t *index )
{
    IrModel *ir   = l->ir;
    uint32_t body = l->bodyOf[ symbol ];
    for ( *index = 0 ; *index < ir->surfaceCount ; ( *index )++ )
    {
        if ( ir->surfaces[ *index ].body == body ) return true;
    }

    const Symbol *s     = &l->model->symbols[ symbol ];
    uint32_t      unit  = s->unit;
    uint32_t      own   = Lowerer_blockStatement( l, unit, Lowerer_next( l, unit, Lowerer_child( l, unit, s->node ) ), "surface" );
    uint32_t      block = Lowerer_next( l, unit, Lowerer_child( l, unit, own ) );
    uint32_t      z     = Lowerer_blockProperty( l, unit, block, "z" );
    uint32_t      mu    = Lowerer_blockProperty( l, unit, block, "mu" );
    IrSurface    *out   = &ir->surfaces[ ir->surfaceCount++ ];
    out->body = body;
    out->hasMap = Lowerer_value( l, unit, z )->type == TYPE_MAP;
    if ( out->hasMap )
    {
        out->yFirst = Lowerer_isFirstAxis( l, unit, z, "y" );
        if ( !tryLowerMap( l, unit, z, MAP_USE_TABLE, &out->map ) ) return false;
    }
    else if ( !Lowerer_scalar( l, unit, z, &out->point[2] ) ) return Lowerer_failStatic( l, unit, z, "z" );
    if ( !Lowerer_scalar( l, unit, mu, &out->mu ) )      return Lowerer_failStatic( l, unit, mu, "mu" );
    if ( !isfinite( out->mu ) || out->mu < 0 )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, mu ), "a surface's 'mu' must not be negative (§4.10)" );
    }

    // `z` is along the system's z, which for the root is the root frame's; the ground is below it.
    double up = ir->rootInFlu[2][2];
    if ( up == 0 )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, z ), "a surface's 'z' is its height, so its system's z axis points up or down, and "
                               "that of 'axes: %s' doesn't (§4.10, D90)", ir->systems[0].axes );
    }
    out->normal[2] = up;
    return true;
}

// The statement that gives a tire's block `name`, on the instance or its
// definitions, as Lowerer_lawProperty does for a value.
static uint32_t Lowerer_lawBlock( const Lowerer *l, const Symbol *s, const char *name, uint32_t *unit )
{
    uint32_t head = Lowerer_child( l, s->unit, Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, s->node ) ) );
    uint32_t next = Lowerer_info( l, s->unit, head )->symbol;
    for ( ;; )
    {
        uint32_t value = Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, s->node ) );
        uint32_t own   = Lowerer_kind( l, s->unit, value ) == NODE_TYPED_BLOCK ? Lowerer_blockStatement( l, s->unit, Lowerer_typedBlock( l, s ), name ) : 0;
        *unit = s->unit;
        if ( own != 0 ) return Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, own ) );
        if ( next == 0 || l->model->symbols[ next ].kind != SYM_DEFINITION ) return 0;
        s    = &l->model->symbols[ next ];
        next = s->base;
    }
}

// A number that a tire needs to be above 0.
static bool tryLowerPositive( Lowerer *l, uint32_t unit, uint32_t node, const char *name, double *value )
{
    if ( !Lowerer_scalar( l, unit, node, value ) ) return Lowerer_failStatic( l, unit, node, name );
    if ( isfinite( *value ) && *value > 0 ) return true;
    return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "a tire's '%s' must be positive (§4.9)", name );
}

static bool tryLowerBelt( Lowerer *l, const Symbol *c, IrTire *out )
{
    uint32_t unit    = 0;
    uint32_t block   = Lowerer_lawBlock( l, c, "belt", &unit );
    uint32_t inertia = Lowerer_blockProperty( l, unit, block, "inertia" );
    double   m[9];
    if ( !tryLowerPositive( l, unit, Lowerer_blockProperty( l, unit, block, "mass" ), "mass", &out->beltMass ) ) return false;
    if ( !Lowerer_matrix( l, unit, inertia, m ) ) return Lowerer_failStatic( l, unit, inertia, "inertia" );
    out->beltSpin = m[4];
    out->beltTurn = m[0];

    // The belt spins in this frame, so only a body of revolution has a constant inertia in it (D154).
    double most = fmax( m[0], m[4] );
    bool   ok   = m[0] > 0 && m[4] > 0 && fabs( m[8] - m[0] ) <= 1e-9 * most;
    for ( uint32_t i = 0 ; i < 9 ; i++ ) ok = ok && ( i % 4 == 0 || fabs( m[i] ) <= 1e-9 * most );
    if ( ok ) return true;
    return Lowerer_failAt( l, unit, Lowerer_at( l, unit, inertia ), "a tire's belt spins about its own y, so its inertia is diag(a, b, a), with a and b "
                           "positive (§4.9, D154)" );
}

static bool tryLowerSidewall( Lowerer *l, const Symbol *c, IrTire *out )
{
    uint32_t unit      = 0;
    uint32_t block     = Lowerer_lawBlock( l, c, "sidewall", &unit );
    uint32_t stiffness = Lowerer_blockProperty( l, unit, block, "stiffness" );
    uint32_t damping   = Lowerer_blockProperty( l, unit, block, "damping" );
    if ( !Lowerer_spatial( l, unit, stiffness, out->spring ) ) return Lowerer_failStatic( l, unit, stiffness, "stiffness" );
    if ( !Lowerer_spatial( l, unit, damping, out->damper ) )   return Lowerer_failStatic( l, unit, damping, "damping" );
    for ( uint32_t i = 0 ; i < 6 ; i++ )
    {
        if ( !isfinite( out->spring[i] ) || out->spring[i] <= 0 )
        {
            return Lowerer_failAt( l, unit, Lowerer_at( l, unit, stiffness ), "all six of a sidewall's stiffnesses must be positive: nothing else "
                                   "holds the belt to its wheel (§4.9, D86)" );
        }
        if ( isfinite( out->damper[i] ) && out->damper[i] >= 0 ) continue;
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, damping ), "a sidewall's damping must not be negative (§4.9)" );
    }
    return true;
}

static bool tryLowerTread( Lowerer *l, const Symbol *c, IrTire *out )
{
    uint32_t unit  = 0;
    uint32_t block = Lowerer_lawBlock( l, c, "tread", &unit );
    uint32_t shear = Lowerer_blockProperty( l, unit, block, "shear_stiffness" );
    uint32_t scale = Lowerer_blockProperty( l, unit, block, "mu_scale" );
    if ( Lowerer_value( l, unit, shear )->rows != 2 )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, shear ), "'shear_stiffness' takes two, [along, across] the tread (§4.9, D113)" );
    }
    if ( !Lowerer_list( l, unit, shear, 1.0, out->shear, 2 ) ) return Lowerer_failStatic( l, unit, shear, "shear_stiffness" );
    if ( !( isfinite( out->shear[0] ) && isfinite( out->shear[1] ) && out->shear[0] > 0 && out->shear[1] > 0 ) )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, shear ), "both of a tread's shear stiffnesses must be positive (§4.9, D113)" );
    }
    out->muScale = 1;
    return scale == 0 || tryLowerPositive( l, unit, scale, "mu_scale", &out->muScale );
}

// The measured cross-section (D111): it spans the tire's width exactly, and its
// highest points are at the unloaded radius.
static bool tryLowerProfile( Lowerer *l, const Symbol *c, IrTire *out )
{
    uint32_t unit = 0;
    uint32_t use  = Lowerer_lawProperty( l, c, "profile", &unit );
    if ( use == 0 ) return true;
    out->hasProfile = true;
    if ( !tryLowerMap( l, unit, use, MAP_USE_TABLE, &out->profile ) ) return false;

    const IrMap *map  = &l->ir->maps[ out->profile ];
    uint32_t     at   = Lowerer_at( l, unit, use );
    uint32_t     last = map->counts[0] - 1;
    double       half = 0.5 * out->width;
    double       near = 1e-6 * out->width;
    double       least = map->values[0];
    if ( last == 0 || fabs( map->grids[0][0] + half ) > near || fabs( map->grids[0][ last ] - half ) > near )
    {
        return Lowerer_failAt( l, unit, at, "the 'y' of a tire's profile runs over exactly its 'section_width', from minus half of it to plus half, "
                               "and that of '%.*s' doesn't (§4.9, D111)", (int)map->length, map->name );
    }
    for ( uint32_t i = 0 ; i <= last ; i++ )
    {
        if ( !( map->values[i] >= 0 && map->values[i] < out->radius ) )
        {
            return Lowerer_failAt( l, unit, at, "the 'drop' of a tire's profile is from 0 to less than its 'unloaded_radius', and entry %u of "
                                   "'%.*s' isn't (§4.9, D111)", i + 1, (int)map->length, map->name );
        }
        least = fmin( least, map->values[i] );
    }
    if ( least == 0 ) return true;
    return Lowerer_failAt( l, unit, at, "the 'drop' of a tire's profile reaches 0 somewhere, at its 'unloaded_radius', and that of '%.*s' doesn't "
                           "(§4.9, D111)", (int)map->length, map->name );
}

// A run-flat insert (D247): it starts from nothing, and only pushes.
static bool tryLowerInsert( Lowerer *l, const Symbol *c, IrTire *out )
{
    uint32_t unit = 0;
    uint32_t use  = Lowerer_lawProperty( l, c, "insert", &unit );
    if ( use == 0 ) return true;
    out->hasInsert = true;
    if ( !tryLowerMap( l, unit, use, MAP_USE_CURVE, &out->insert ) ) return false;

    const IrMap  *map  = &l->ir->maps[ out->insert ];
    const double *x    = map->grids[0];
    const double *f    = map->values;
    uint32_t      last = map->counts[0] - 1;
    uint32_t      i    = 0;                                      // the segment that 0 is on, or nearest
    while ( i + 1 < last && x[ i + 1 ] <= 0 ) i++;
    double start = f[i];
    if ( last > 0 && ( ( x[0] <= 0 && x[ last ] >= 0 ) || map->extrapolates[0] ) ) start = f[i] - x[i] * ( f[ i + 1 ] - f[i] ) / ( x[ i + 1 ] - x[i] );
    else if ( x[ last ] < 0 )                                                      start = f[ last ];

    double most = 0;
    bool   ok   = true;
    for ( uint32_t k = 0 ; k <= last ; k++ )
    {
        most = fmax( most, fabs( f[k] ) );
        ok   = ok && isfinite( f[k] ) && ( x[k] < 0 || f[k] >= 0 );
    }
    if ( !ok || ( map->extrapolates[0] && f[ last ] < f[ last - 1 ] ) )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, use ), "a tire's insert only pushes back, so its 'force' is never negative, and that of "
                               "'%.*s' is somewhere (§4.9, D247)", (int)map->length, map->name );
    }
    if ( fabs( start ) <= 1e-9 * most ) return true;
    return Lowerer_failAt( l, unit, Lowerer_at( l, unit, use ), "a tire's insert pushes with nothing until the tire is squashed, and that of '%.*s' has "
                           "a 'force' at 0 'deflection' (§4.9, D247)", (int)map->length, map->name );
}

static bool tryLowerTire( Lowerer *l, const Link *link, const Symbol *c, IrTire *out )
{
    out->name   = c->name;
    out->length = c->length;
    out->wheel  = Lowerer_endpoint( l, link->from );
    if ( !tryLowerSurface( l, link->to, &out->surface ) ) return false;

    uint32_t at = Lowerer_elementProperty( l, c->unit, c->node, "at" );
    if ( !Lowerer_triple( l, c->unit, at, out->center ) ) return Lowerer_failStatic( l, c->unit, at, "point" );

    static const char *const names[3] = { "pressure", "unloaded_radius", "section_width" };
    double *const            values[3] = { &out->pressure, &out->radius, &out->width };
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        uint32_t unit = 0;
        uint32_t node = Lowerer_lawProperty( l, c, names[i], &unit );
        if ( !tryLowerPositive( l, unit, node, names[i], values[i] ) ) return false;
    }
    if ( !tryLowerBelt( l, c, out ) || !tryLowerSidewall( l, c, out ) || !tryLowerTread( l, c, out ) || !tryLowerProfile( l, c, out ) || !tryLowerInsert( l, c, out ) ) return false;
    if ( out->hasProfile || 0.5 * out->width < out->radius ) return true;
    return Lowerer_failAt( l, c->unit, c->token, "the tire '%.*s' has no 'profile:', so its tread is a half-circle as wide as the tire, and its "
                           "radius is less than half its width (§4.9, D237)", (int)c->length, c->name );
}

//////////////////////////////////////////////////////////////////////////////
// The basic tire (§4.9, D251, D256)
//////////////////////////////////////////////////////////////////////////////

double IrPair_at( const double pair[2], double load )
{
    return pair[1] * pow( pair[1] / pair[0], log2( fmax( load, IR_LIGHTEST_LOAD ) ) );
}

// One pair or number that an author may leave out. The order is that of the bits in IrBasicTire's `defaults`.
struct IrTireNumber
{
    const char *block;           // or NULL for one of the tire's own
    const char *name;
};

static const IrTireNumber IrBasicTire_numbers[] =
{
    { "longitudinal", "stiffness" }, { "longitudinal", "peak" }, { "longitudinal", "sliding" }, { "longitudinal", "peak_slip" }, { "longitudinal", "sliding_slip" },
    { "lateral",      "stiffness" }, { "lateral",      "peak" }, { "lateral",      "sliding" }, { "lateral",      "peak_slip" }, { "lateral",      "sliding_slip" },
    { "lateral",      "trail" },     { "lateral",      "trail_slip" }, { NULL, "rolling_resistance" },
};
#define IR_TIRE_SIDE       5     // the first of `lateral`'s
#define IR_TIRE_TRAIL      10
#define IR_TIRE_TRAIL_SLIP 11
#define IR_TIRE_ROLLING    12

static bool IrBasicTire_gives( const IrBasicTire *t, uint32_t number ) { return ( t->defaults >> number & 1 ) == 0; }

// The number `number` as the author gave it, divided by `scale`, into `pair`; or set its bit in `defaults`.
// `nodes` keeps where it was, for a later complaint.
static bool tryLowerPair( Lowerer *l, const Symbol *c, uint32_t number, double scale, double pair[2], IrBasicTire *out, uint32_t *nodes, uint32_t *units )
{
    const IrTireNumber *what  = &IrBasicTire_numbers[ number ];
    uint32_t            block = Lowerer_lawBlock( l, c, what->block, &units[ number ] );
    uint32_t            unit  = units[ number ];
    uint32_t            node  = block != 0 ? Lowerer_blockProperty( l, unit, block, what->name ) : 0;
    nodes[ number ] = node;
    if ( node == 0 )
    {
        out->defaults |= 1u << number;
        return true;
    }
    if ( Lowerer_value( l, unit, node )->rows != 2 )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "'%s' takes two, [at half the rated load, at the rated load] (§4.9, D256)", what->name );
    }
    if ( !Lowerer_list( l, unit, node, 1.0, pair, 2 ) ) return Lowerer_failStatic( l, unit, node, what->name );
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        if ( !isfinite( pair[i] ) || pair[i] <= 0 )
        {
            return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "both of a tire's '%s' must be positive (§4.9, D256)", what->name );
        }
        pair[i] /= scale;
    }
    return true;
}

// One direction's five pairs: the author's, then the defaults for those left out (D253, D255, D261), and
// then that they agree at the two given loads (D260).
static bool tryLowerSlipCurve( Lowerer *l, const Symbol *c, bool side, double testMu, IrBasicTire *out, IrSlipCurve *curve, uint32_t *nodes, uint32_t *units )
{
    static const double stiffness[2][2] = { { 13, 10 }, { 8.4, 7 } };
    static const double peak[2][2]      = { { 1.2, 1 }, { 1.05, 1 } };
    static const double sliding[2]      = { 0.7, 0.9 };          // of the peak

    uint32_t      first    = side ? IR_TIRE_SIDE : 0;
    double *const pairs[5] = { curve->stiffness, curve->peak, curve->sliding, curve->peakSlip, curve->slidingSlip };
    for ( uint32_t i = 0 ; i < 5 ; i++ )
    {
        if ( !tryLowerPair( l, c, first + i, i == 0 ? 1.0 : testMu, pairs[i], out, nodes, units ) ) return false;
    }
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        if ( !IrBasicTire_gives( out, first ) )     curve->stiffness[i]   = stiffness[ side ][i];
        if ( !IrBasicTire_gives( out, first + 1 ) ) curve->peak[i]        = peak[ side ][i];
        if ( !IrBasicTire_gives( out, first + 2 ) ) curve->sliding[i]     = sliding[ side ] * curve->peak[i];
        if ( !IrBasicTire_gives( out, first + 3 ) ) curve->peakSlip[i]    = 2.5 * curve->peak[i] / curve->stiffness[i];
        if ( !IrBasicTire_gives( out, first + 4 ) ) curve->slidingSlip[i] = fmax( 1.0, curve->peakSlip[i] );
    }

    const char *way = side ? "sideways" : "forward";
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        const char *load   = i == 0 ? "half its rated load" : "its rated load";
        double      least  = IR_PEAK_SLIP_LEAST * curve->peak[i] / curve->stiffness[i];
        uint32_t    number = 0;
        char        why[200];
        if ( curve->sliding[i] > curve->peak[i] * ( 1 + 1e-9 ) )
        {
            number = first + 2;
            snprintf( why, sizeof( why ), "its %s 'sliding' is above its 'peak', %.4g and %.4g", way, curve->sliding[i] * testMu, curve->peak[i] * testMu );
        }
        else if ( curve->peakSlip[i] < least * ( 1 - 1e-9 ) )
        {
            number = first + 3;
            snprintf( why, sizeof( why ), "its %s 'peak_slip' is %.4g, and must be at least 2 * peak / stiffness, %.4g, or the curve would have to "
                                          "start stiffer than its 'stiffness'", way, curve->peakSlip[i] * testMu, least * testMu );
        }
        else if ( curve->slidingSlip[i] < curve->peakSlip[i] * ( 1 - 1e-9 ) )
        {
            number = first + 4;
            snprintf( why, sizeof( why ), "its %s 'sliding_slip' is below its 'peak_slip', %.4g and %.4g", way, curve->slidingSlip[i] * testMu,
                      curve->peakSlip[i] * testMu );
        }
        else continue;

        // Point at the number that is out of line, or else at one that puts it there.
        for ( uint32_t k = 0 ; k < 5 && nodes[ number ] == 0 ; k++ )
        {
            if ( nodes[ first + k ] != 0 ) number = first + k;
        }
        uint32_t unit = nodes[ number ] != 0 ? units[ number ] : c->unit;
        uint32_t at   = nodes[ number ] != 0 ? Lowerer_at( l, unit, nodes[ number ] ) : c->token;
        return Lowerer_failAt( l, unit, at, "the numbers of the tire '%.*s' conflict at %s: %s (§4.9, D260)", (int)c->length, c->name, load, why );
    }
    return true;
}

static bool tryLowerBasicTire( Lowerer *l, const Link *link, const Symbol *c, IrBasicTire *out )
{
    out->name   = c->name;
    out->length = c->length;
    out->wheel  = Lowerer_endpoint( l, link->from );
    if ( !tryLowerSurface( l, link->to, &out->surface ) ) return false;

    // What gives its numbers: a definition, unless it has a block of its own.
    const Symbol *law  = c;
    uint32_t      body = Lowerer_next( l, c->unit, Lowerer_child( l, c->unit, c->node ) );
    if ( Lowerer_kind( l, c->unit, body ) != NODE_TYPED_BLOCK )
    {
        uint32_t definition = Lowerer_info( l, c->unit, Lowerer_child( l, c->unit, body ) )->symbol;
        if ( definition != 0 && l->model->symbols[ definition ].kind == SYM_DEFINITION ) law = &l->model->symbols[ definition ];
    }
    out->law       = law->name;
    out->lawLength = law->length;

    uint32_t at = Lowerer_elementProperty( l, c->unit, c->node, "at" );
    if ( !Lowerer_triple( l, c->unit, at, out->center ) ) return Lowerer_failStatic( l, c->unit, at, "point" );

    double                   testMu     = 1;
    static const char *const names[6]   = { "unloaded_radius", "section_width", "mass", "rated_load", "test_mu", "rolling_resistance" };
    double *const            values[6]  = { &out->radius, &out->width, &out->mass, &out->ratedLoad, &testMu, &out->rollingResistance };
    out->rollingResistance = 0.01;
    for ( uint32_t i = 0 ; i < 6 ; i++ )
    {
        uint32_t unit = 0;
        uint32_t node = Lowerer_lawProperty( l, c, names[i], &unit );
        if ( i == 5 && node == 0 ) out->defaults |= 1u << IR_TIRE_ROLLING;
        if ( node == 0 ) continue;                               // optional
        if ( i == 5 )                                            // which may be 0
        {
            if ( !Lowerer_scalar( l, unit, node, values[i] ) ) return Lowerer_failStatic( l, unit, node, names[i] );
            if ( isfinite( *values[i] ) && *values[i] >= 0 ) continue;
            return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "a tire's 'rolling_resistance' must not be negative (§4.9, D259)" );
        }
        if ( !tryLowerPositive( l, unit, node, names[i], values[i] ) ) return false;
    }

    uint32_t unit    = 0;
    uint32_t inertia = Lowerer_lawProperty( l, c, "inertia", &unit );
    double   m[9];
    if ( !Lowerer_matrix( l, unit, inertia, m ) ) return Lowerer_failStatic( l, unit, inertia, "inertia" );
    out->spin = m[4];
    out->turn = m[0];
    double most = fmax( m[0], m[4] );
    bool   ok   = m[0] > 0 && m[4] > 0 && fabs( m[8] - m[0] ) <= 1e-9 * most;
    for ( uint32_t i = 0 ; i < 9 ; i++ ) ok = ok && ( i % 4 == 0 || fabs( m[i] ) <= 1e-9 * most );
    if ( !ok )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, inertia ), "a tire spins about its own y, so its inertia is diag(a, b, a), with a and b "
                               "positive (§4.9, D154)" );
    }

    uint32_t vertical = Lowerer_lawBlock( l, c, "vertical", &unit );
    uint32_t damping  = Lowerer_blockProperty( l, unit, vertical, "damping" );
    if ( !tryLowerPositive( l, unit, Lowerer_blockProperty( l, unit, vertical, "stiffness" ), "stiffness", &out->stiffness ) ) return false;
    if ( !Lowerer_scalar( l, unit, damping, &out->damping ) ) return Lowerer_failStatic( l, unit, damping, "damping" );
    if ( !isfinite( out->damping ) || out->damping < 0 )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, damping ), "a tire's damping must not be negative (§4.9)" );
    }

    uint32_t nodes[ sizeof( IrBasicTire_numbers ) / sizeof( IrBasicTire_numbers[0] ) ] = {};
    uint32_t units[ sizeof( IrBasicTire_numbers ) / sizeof( IrBasicTire_numbers[0] ) ] = {};
    if ( !tryLowerSlipCurve( l, c, false, testMu, out, &out->forward, nodes, units ) ) return false;
    if ( !tryLowerSlipCurve( l, c, true, testMu, out, &out->side, nodes, units ) )     return false;
    if ( !tryLowerPair( l, c, IR_TIRE_TRAIL, 1.0, out->trail, out, nodes, units ) )               return false;
    if ( !tryLowerPair( l, c, IR_TIRE_TRAIL_SLIP, testMu, out->trailSlip, out, nodes, units ) )   return false;
    for ( uint32_t i = 0 ; i < 2 ; i++ )                         // D255
    {
        if ( !IrBasicTire_gives( out, IR_TIRE_TRAIL ) )      out->trail[i]     = ( i == 0 ? 0.085 : 0.12 ) * out->radius;
        if ( !IrBasicTire_gives( out, IR_TIRE_TRAIL_SLIP ) ) out->trailSlip[i] = 3 * out->side.peak[i] / out->side.stiffness[i];
    }
    return true;
}

// A basic tire's mass and inertia are its wheel's (D263). This waits until the signals
// have read where each body's own cg is.
static void Lowerer_addTireMasses( Lowerer *l )
{
    for ( uint32_t i = 0 ; i < l->ir->basicTireCount ; i++ )
    {
        const IrBasicTire *t     = &l->ir->basicTires[i];
        IrBody            *wheel = &l->ir->bodies[ t->wheel ];
        double             whole = wheel->mass + t->mass;
        double             apart[3];
        for ( uint32_t k = 0 ; k < 3 ; k++ ) apart[k] = t->center[k] - wheel->cg[k];
        double pull   = wheel->mass * t->mass / whole;           // of the two about their common cg
        double square = Vector_dot( apart, apart );
        for ( uint32_t r = 0 ; r < 3 ; r++ )
        {
            for ( uint32_t k = 0 ; k < 3 ; k++ )
            {                                                    // multiplied in this order, it stays symmetric to the last bit
                wheel->inertia[ 3 * r + k ] += ( r == k ? t->turn + pull * square : 0 ) + ( t->spin - t->turn ) * ( t->axis[r] * t->axis[k] ) - pull * ( apart[r] * apart[k] );
            }
        }
        for ( uint32_t k = 0 ; k < 3 ; k++ ) wheel->cg[k] += t->mass / whole * apart[k];
        wheel->mass = whole;
    }
}

// A tire's axis waits for every joint. Its center lies on it (D97).
static bool tryPlaceTire( Lowerer *l, const char *name, uint32_t length, uint32_t wheel, uint32_t surfaceIndex, double radius, const double center[3], double axis[3] )
{
    double offset[3];
    double cross[3];
    for ( uint32_t j = 0 ; j < l->ir->jointCount ; j++ )
    {
        const IrJoint *joint = &l->ir->joints[j];
        if ( joint->kind != IR_JOINT_REVOLUTE || ( joint->base != wheel && joint->follower != wheel ) ) continue;
        memcpy( axis, joint->frame.axis[2], 3 * sizeof( double ) );
        for ( uint32_t k = 0 ; k < 3 ; k++ ) offset[k] = center[k] - joint->frame.origin[k];
    }
    Vector_cross( offset, axis, cross );
    double off = sqrt( Vector_dot( cross, cross ) );
    if ( off > IR_AXIS_TOLERANCE * radius )
    {
        const Symbol *c = l->model->symbols;
        while ( c->name != name ) c++;                           // names are views, so one tire's is its own
        return Lowerer_failAt( l, c->unit, Lowerer_at( l, c->unit, Lowerer_elementProperty( l, c->unit, c->node, "at" ) ), "the 'at:' of the tire "
                               "'%.*s' is %.4g m off its wheel's spin axis, and must be on it (§4.9, D97)", (int)length, name, off );
    }

    const IrSurface *surface = &l->ir->surfaces[ surfaceIndex ];
    double           lean    = fabs( Vector_dot( axis, surface->normal ) );
    if ( lean < 0.9 ) return true;
    const Symbol *c = l->model->symbols;
    while ( c->name != name ) c++;
    return Lowerer_failAt( l, c->unit, c->token, "the tire '%.*s' lies on its side: its spin axis is nearly along the ground's normal (§4.9)",
                           (int)length, name );
}

static bool tryLowerLinks( Lowerer *l )
{
    const Model *m  = l->model;
    IrModel     *ir = l->ir;
    ir->joints = (IrJoint *)Lowerer_allocate( m->linkCount, sizeof( IrJoint ) );
    ir->forces = (IrForce *)Lowerer_allocate( m->linkCount, sizeof( IrForce ) );
    ir->brakes = (IrBrake *)Lowerer_allocate( m->linkCount, sizeof( IrBrake ) );
    ir->tires    = (IrTire *)Lowerer_allocate( m->linkCount, sizeof( IrTire ) );
    ir->basicTires = (IrBasicTire *)Lowerer_allocate( m->linkCount, sizeof( IrBasicTire ) );
    ir->surfaces = (IrSurface *)Lowerer_allocate( m->linkCount, sizeof( IrSurface ) );

    for ( uint32_t i = 0 ; i < m->linkCount ; i++ )
    {
        const Link   *link = &m->links[i];
        const Symbol *c    = &m->symbols[ link->connector ];
        IrJoint      *out  = &ir->joints[ ir->jointCount ];
        uint32_t      at   = Lowerer_at( l, link->unit, link->node );

        if ( c->type != NULL && strcmp( c->type->name, "TSDA" ) == 0 )
        {
            if ( !tryLowerTsda( l, link, c, &ir->forces[ ir->forceCount ] ) ) return false;
            ir->forceCount++;
            continue;
        }
        if ( c->type != NULL && strcmp( c->type->name, "bushing" ) == 0 )
        {
            if ( !tryLowerBushing( l, link, c, &ir->forces[ ir->forceCount ] ) ) return false;
            ir->forceCount++;
            continue;
        }
        if ( c->type != NULL && strcmp( c->type->name, "load" ) == 0 )
        {
            if ( !tryLowerLoad( l, link, c, &ir->forces[ ir->forceCount ] ) ) return false;
            ir->forceCount++;
            continue;
        }
        if ( c->type != NULL && strcmp( c->type->name, "brake" ) == 0 )
        {
            if ( !tryLowerBrake( l, link, c, &ir->brakes[ ir->brakeCount ] ) ) return false;
            ir->brakeCount++;
            continue;
        }
        if ( c->type == &Catalog_tire )
        {
            // In a slot it has no center (D97), so the assembly stage has refused it.
            if ( !tryLowerBasicTire( l, link, c, &ir->basicTires[ ir->basicTireCount ] ) ) return false;
            ir->basicTireCount++;
            continue;
        }
        if ( c->type == &Catalog_tireOmbd )
        {
            if ( !tryLowerTire( l, link, c, &ir->tires[ ir->tireCount ] ) ) return false;
            ir->tireCount++;
            continue;
        }
        if ( c->type != NULL && c->type->endpoints[0] == ENDPOINT_ROTATIONAL ) continue;   // a <shaft>: tryLowerRotors joins its ends
        if ( c->type == NULL || !IrJointKind_of( c->type, &out->kind ) )
        {
            return Lowerer_failAt( l, link->unit, at, "not implemented yet: a %s in the IR", c->type != NULL ? c->type->name : "connector" );
        }
        out->name     = c->name;
        out->length   = c->length;
        out->type     = c->type;
        out->system   = 0;
        out->base     = Lowerer_endpoint( l, link->from );
        out->follower = Lowerer_endpoint( l, link->to );

        if ( c->kind == SYM_INSTANCE )
        {
            if ( !tryPlaceJoint( l, c, out ) ) return false;
            l->jointOf[ link->connector ] = ir->jointCount + 1;
        }
        else
        {
            Frame_identity( &out->frame );                       // a fresh `<lock>` in a slot (D170)
        }
        ir->jointCount++;
    }
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ ) Lowerer_bodyAxis( l, ir->brakes[i].wheel, ir->brakes[i].axis );
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        IrTire *t = &ir->tires[i];
        if ( !tryPlaceTire( l, t->name, t->length, t->wheel, t->surface, t->radius, t->center, t->axis ) ) return false;
    }
    for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ )
    {
        IrBasicTire *t = &ir->basicTires[i];
        if ( !tryPlaceTire( l, t->name, t->length, t->wheel, t->surface, t->radius, t->center, t->axis ) ) return false;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// The driveline (§4.5)
//////////////////////////////////////////////////////////////////////////////

// The block of a component, or of a map's `=` statement. Both are always
// written in block form: a component needs its `case:` (§4.5, §4.6). A clutch
// has no case, so it may be on one line; read it with Lowerer_elementProperty.
static uint32_t Lowerer_typedBlock( const Lowerer *l, const Symbol *s )
{
    uint32_t key   = Lowerer_child( l, s->unit, s->node );
    uint32_t value = Lowerer_next( l, s->unit, key );
    return Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, value ) );
}

static bool Lowerer_isController( const Symbol *s )
{
    return s->kind == SYM_INSTANCE && s->type != NULL && ElementInfo_isController( s->type );
}

static bool Lowerer_isComponent( const Symbol *s )
{
    return s->kind == SYM_INSTANCE && s->type != NULL && s->type->portCount > 0
        && s->type->endpointCount == 0                           // a brake has a port too
        && !ElementInfo_isController( s->type );
}

// The index of a component's rotational port in l->flanges.
static uint32_t Lowerer_flange( const Lowerer *l, uint32_t symbol, const PortInfo *port )
{
    uint32_t f = 0;
    while ( f < l->flangeCount && ( l->flanges[f].symbol != symbol || l->flanges[f].port != port ) ) f++;
    return f;
}

static uint32_t Lowerer_portRotor( const Lowerer *l, uint32_t symbol, const char *port )
{
    const PortInfo *p = ElementInfo_findPort( l->model->symbols[ symbol ].type, port, (uint32_t)strlen( port ) );
    return l->flanges[ Lowerer_flange( l, symbol, p ) ].rotor;
}

// The axis a component's flange spins about, made a unit vector: `axis:`, or
// a differential's `output_axis:` for its left and right (D223, D225).
static bool tryLowerSpinAxis( Lowerer *l, const Symbol *s, const PortInfo *port, double axis[3] )
{
    uint32_t node = Lowerer_blockProperty( l, s->unit, Lowerer_typedBlock( l, s ), port->axis );
    if ( !Lowerer_triple( l, s->unit, node, axis ) ) return Lowerer_failStatic( l, s->unit, node, port->axis );
    if ( Vector_normalize( axis ) ) return true;
    return Lowerer_failAt( l, s->unit, Lowerer_at( l, s->unit, node ), "a component's axis must not be zero (§4.5, D223)" );
}

// The root of a node's group, as `<shaft>` joins them.
static uint32_t Group_root( uint32_t *parent, uint32_t i )
{
    while ( parent[i] != i )
    {
        parent[i] = parent[ parent[i] ];
        i = parent[i];
    }
    return i;
}

// One side of a <shaft>: the axis it spins about, and its name.
struct ShaftEnd
{
    bool   isBody;
    bool   isClutch;             // a clutch's flange: it has no axis of its own (D229)
    double axis[3];
    char   name[128];
};

static bool tryLowerShaftEnd( Lowerer *l, uint32_t symbol, const PortInfo *port, ShaftEnd *end )
{
    const Symbol *s = &l->model->symbols[ symbol ];
    end->isBody = port == NULL;
    snprintf( end->name, sizeof( end->name ), "%.*s%s%s", (int)s->length, s->name, port != NULL ? "." : "", port != NULL ? port->name : "" );
    end->isClutch = port != NULL && port->axis == NULL;
    if ( end->isClutch ) return true;
    if ( port != NULL ) return tryLowerSpinAxis( l, s, port, end->axis );
    Lowerer_bodyAxis( l, l->bodyOf[ symbol ], end->axis );
    return true;
}

// Do two sides that turn together agree? Two flanges point the same way; a
// body's spin is measured about the other side's axis, so for a body either
// sign does (D223). *parallel says whether only the sign is wrong.
static bool ShaftEnd_agrees( const ShaftEnd *a, const ShaftEnd *b, bool *parallel )
{
    double cross[3];
    Vector_cross( a->axis, b->axis, cross );
    *parallel = sqrt( Vector_dot( cross, cross ) ) <= IR_AXIS_TOLERANCE;
    return *parallel && ( Vector_dot( a->axis, b->axis ) > 0 || a->isBody || b->isBody );
}

// D223: a <shaft>'s two ends spin as one, so their axes agree. A clutch's
// flange has no axis; tryLowerGroupAxes checks through it (D229).
static bool tryCheckShaftAxes( Lowerer *l, const Link *link )
{
    ShaftEnd from = {};
    ShaftEnd to   = {};
    if ( !tryLowerShaftEnd( l, link->from, link->fromPort, &from ) || !tryLowerShaftEnd( l, link->to, link->toPort, &to ) ) return false;

    bool parallel = false;
    if ( from.isClutch || to.isClutch || ShaftEnd_agrees( &from, &to, &parallel ) ) return true;

    uint32_t at = Lowerer_at( l, link->unit, link->node );
    if ( parallel )
    {
        return Lowerer_failAt( l, link->unit, at, "this <shaft> joins '%s' and '%s', whose axes point opposite ways, so each would read "
                               "the same spin with its own sign; turn one 'axis:' around (§4.5, D223)", from.name, to.name );
    }
    return Lowerer_failAt( l, link->unit, at, "this <shaft> joins '%s' and '%s', which spin about different axes; a shaft's two ends "
                           "spin as one, so their axes must be parallel (§4.5, D223)", from.name, to.name );
}

static void Lowerer_listFlanges( Lowerer *l )
{
    const Model *m     = l->model;
    uint32_t     ports = 0;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ ) ports += Lowerer_isComponent( &m->symbols[s] ) ? m->symbols[s].type->portCount : 0;
    l->flanges = (Flange *)Lowerer_allocate( ports, sizeof( Flange ) );
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        if ( !Lowerer_isComponent( &m->symbols[s] ) ) continue;
        for ( uint32_t p = 0 ; p < m->symbols[s].type->portCount ; p++ )
        {
            const PortInfo *port = &m->symbols[s].type->ports[p];
            if ( port->kind != PORT_ROTATIONAL ) continue;
            l->flanges[ l->flangeCount ].symbol = s;
            l->flanges[ l->flangeCount ].port   = port;
            l->flangeCount++;
        }
    }
}

// Give each group its axis, in *axis by the group's root: its first flange that
// has one, or else its first body's. Here a group is what `<shaft>` and clutches
// join, since a clutch passes the axis through (D229), so every member that has
// an axis must agree with the group's.
static bool tryLowerGroupAxes( Lowerer *l, uint32_t *across, const bool *joined, uint32_t nodes, ShaftEnd *axis )
{
    const Model *m = l->model;
    for ( uint32_t i = 0 ; i < nodes ; i++ )
    {
        if ( !joined[i] || ( i < l->flangeCount && l->flanges[i].port->axis == NULL ) ) continue;

        ShaftEnd end = {};
        if ( i < l->flangeCount )
        {
            if ( !tryLowerShaftEnd( l, l->flanges[i].symbol, l->flanges[i].port, &end ) ) return false;
        }
        else
        {
            const IrBody *b = &l->ir->bodies[ i - l->flangeCount ];
            end.isBody = true;
            snprintf( end.name, sizeof( end.name ), "%.*s", (int)b->length, b->name );
            Lowerer_bodyAxis( l, i - l->flangeCount, end.axis );
        }
        ShaftEnd *group = &axis[ Group_root( across, i ) ];
        if ( group->name[0] == '\0' )
        {
            *group = end;
            continue;
        }
        bool parallel = false;
        if ( ShaftEnd_agrees( group, &end, &parallel ) ) continue;

        // Every <shaft> has been checked, so a clutch comes between them.
        const Symbol *clutch = NULL;
        for ( uint32_t f = 0 ; f < l->flangeCount && clutch == NULL ; f++ )
        {
            bool isIn = l->flanges[f].port->axis == NULL && Group_root( across, f ) == Group_root( across, i );
            if ( isIn ) clutch = &m->symbols[ l->flanges[f].symbol ];
        }
        if ( clutch == NULL ) continue;                          // small angles that add up along a run of shafts
        return Lowerer_failAt( l, clutch->unit, clutch->token, parallel ?
                               "the clutch '%.*s' joins '%s' and '%s', whose axes point opposite ways, so each would read the same spin with "
                               "its own sign; turn one 'axis:' around (§4.5, D229)" :
                               "the clutch '%.*s' joins '%s' and '%s', which spin about different axes; a clutch passes the axis through, so "
                               "they must agree as if a <shaft> joined them (§4.5, D229)", (int)clutch->length, clutch->name, group->name, end.name );
    }
    return true;
}

// Join what `<shaft>` joins. A flange that nothing joins is a rotor too: an
// engine runs on its own.
static bool tryLowerRotors( Lowerer *l )
{
    const Model *m  = l->model;
    IrModel     *ir = l->ir;
    Lowerer_listFlanges( l );

    // The nodes are the flanges, then the IR's bodies.
    uint32_t  nodes  = l->flangeCount + ir->bodyCount;
    uint32_t *parent = (uint32_t *)Lowerer_allocate( nodes, sizeof( uint32_t ) );
    bool     *joined = (bool *)Lowerer_allocate( nodes, sizeof( bool ) );
    uint32_t *rotor  = (uint32_t *)Lowerer_allocate( nodes, sizeof( uint32_t ) );      // of a group's root: its rotor + 1
    uint32_t *across = (uint32_t *)Lowerer_allocate( nodes, sizeof( uint32_t ) );      // parent again, with clutches joining too
    ShaftEnd *axis   = (ShaftEnd *)Lowerer_allocate( nodes, sizeof( ShaftEnd ) );      // of one of those groups' root
    bool      ok     = true;
    for ( uint32_t i = 0 ; i < nodes ; i++ )
    {
        parent[i] = i;
        across[i] = i;
        joined[i] = i < l->flangeCount;
    }
    for ( uint32_t i = 0 ; i < m->linkCount && ok ; i++ )
    {
        const Link *link = &m->links[i];
        if ( m->symbols[ link->connector ].type->endpoints[0] != ENDPOINT_ROTATIONAL ) continue;
        ok = tryCheckShaftAxes( l, link );

        uint32_t a = link->fromPort != NULL ? Lowerer_flange( l, link->from, link->fromPort ) : l->flangeCount + l->bodyOf[ link->from ];
        uint32_t b = link->toPort != NULL ? Lowerer_flange( l, link->to, link->toPort ) : l->flangeCount + l->bodyOf[ link->to ];
        joined[a] = true;
        joined[b] = true;
        parent[ Group_root( parent, b ) ] = Group_root( parent, a );
        across[ Group_root( across, b ) ] = Group_root( across, a );
    }
    for ( uint32_t f = 0 ; f + 1 < l->flangeCount ; f++ )        // a clutch's a and b are listed together
    {
        bool isClutch = l->flanges[f].port->axis == NULL && l->flanges[f].symbol == l->flanges[ f + 1 ].symbol;
        if ( isClutch ) across[ Group_root( across, f + 1 ) ] = Group_root( across, f );
    }
    ok = ok && tryLowerGroupAxes( l, across, joined, nodes, axis );

    // A group's first node names its rotor.
    ir->rotors = (IrRotor *)Lowerer_allocate( nodes, sizeof( IrRotor ) );
    ir->ties   = (IrTie *)Lowerer_allocate( ir->bodyCount, sizeof( IrTie ) );
    for ( uint32_t i = 0 ; i < nodes && ok ; i++ )
    {
        if ( !joined[i] ) continue;
        bool     isFlange = i < l->flangeCount;
        uint32_t body     = isFlange ? 0 : i - l->flangeCount;
        uint32_t group    = Group_root( parent, i );
        if ( rotor[ group ] == 0 )
        {
            IrRotor        *out  = &ir->rotors[ ir->rotorCount++ ];
            const ShaftEnd *spin = &axis[ Group_root( across, i ) ];
            rotor[ group ] = ir->rotorCount;
            memcpy( out->axis, spin->axis, sizeof( out->axis ) );
            if ( isFlange )
            {
                const Symbol *s = &m->symbols[ l->flanges[i].symbol ];
                out->name   = s->name;
                out->length = s->length;
                out->port   = l->flanges[i].port;
                if ( spin->name[0] == '\0' )
                {
                    ok = Lowerer_failAt( l, s->unit, s->token, "nothing gives the clutch '%.*s' an axis: it takes the axis of what its flanges "
                                         "join, and they join only clutches, or nothing (§4.5, D229)", (int)s->length, s->name );
                }
            }
            else
            {
                out->name   = ir->bodies[ body ].name;
                out->length = ir->bodies[ body ].length;
            }
        }
        if ( isFlange )
        {
            l->flanges[i].rotor = rotor[ group ] - 1;
        }
        else
        {
            ir->ties[ ir->tieCount ].rotor = rotor[ group ] - 1;
            ir->ties[ ir->tieCount ].body  = body;
            ir->tieCount++;
        }
    }
    free( parent );
    free( joined );
    free( rotor );
    free( across );
    free( axis );
    return ok;
}

// The label that a map's `interp:` or map-wide `edges:` sets, on the symbol
// or on the nearest map it refines (D200), or `fallback`.
static const char *Lowerer_mapLabel( const Lowerer *l, uint32_t symbol, const char *key, const char *fallback, uint32_t *length )
{
    for ( uint32_t s = symbol ; s != 0 ; s = l->model->symbols[s].base )
    {
        const Symbol *map  = &l->model->symbols[s];
        uint32_t      node = Lowerer_elementProperty( l, map->unit, map->node, key );
        if ( node != 0 ) return Lowerer_text( l, map->unit, Lowerer_node( l, map->unit, node )->token, length );
    }
    *length = (uint32_t)strlen( fallback );
    return fallback;
}

// The map at the end of symbol `s`'s refinements, whose block has the axes.
static const Symbol *Lowerer_mapRoot( const Lowerer *l, uint32_t s )
{
    while ( l->model->symbols[s].base != 0 ) s = l->model->symbols[s].base;
    return &l->model->symbols[s];
}

// The grid of an axis line: its first item.
static uint32_t Lowerer_axisGrid( const Lowerer *l, uint32_t unit, uint32_t axis )
{
    return Lowerer_child( l, unit, Lowerer_next( l, unit, Lowerer_child( l, unit, axis ) ) );
}

// A static 1-D list of `count` entries, in SI.
static bool Lowerer_list( const Lowerer *l, uint32_t unit, uint32_t node, double scale, double *out, uint32_t count )
{
    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_LIST:
        return Lowerer_entries( l, unit, Lowerer_child( l, unit, node ), scale * Lowerer_factorOf( l, unit, node ), out, count );
    case NODE_QUANTITY:
        return Lowerer_list( l, unit, Lowerer_child( l, unit, node ), scale * Lowerer_factorOf( l, unit, node ), out, count );
    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        return s != NULL && Lowerer_list( l, s->unit, Lowerer_valueNode( l, s ), scale, out, count );
    }
    default:
        return false;
    }
}

// A static grid, row by row, in SI.
static bool Lowerer_grid( const Lowerer *l, uint32_t unit, uint32_t node, double scale, double *out, uint32_t rows, uint32_t columns )
{
    switch ( Lowerer_kind( l, unit, node ) )
    {
    case NODE_GRID:
    {
        double   factor = scale * Lowerer_factorOf( l, unit, node );
        uint32_t r      = 0;
        for ( uint32_t row = Lowerer_child( l, unit, node ) ; row != 0 ; row = Lowerer_next( l, unit, row ) )
        {
            if ( r == rows || !Lowerer_entries( l, unit, Lowerer_child( l, unit, row ), factor, &out[ r * columns ], columns ) ) return false;
            r++;
        }
        return r == rows;
    }
    case NODE_QUANTITY:
        return Lowerer_grid( l, unit, Lowerer_child( l, unit, node ), scale * Lowerer_factorOf( l, unit, node ), out, rows, columns );
    case NODE_NAME:
    {
        const Symbol *s = Lowerer_valueSymbol( l, unit, node );
        return s != NULL && Lowerer_grid( l, s->unit, Lowerer_valueNode( l, s ), scale, out, rows, columns );
    }
    default:
        return false;
    }
}

// The first `in` axis of the map that `use`, a NAME, refers to, with its unit.
static uint32_t Lowerer_firstAxis( const Lowerer *l, uint32_t unit, uint32_t use, uint32_t *axisUnit )
{
    const Symbol *map  = Lowerer_mapRoot( l, Lowerer_info( l, unit, use )->symbol );
    uint32_t      axis = Lowerer_child( l, map->unit, Lowerer_typedBlock( l, map ) );
    while ( Lowerer_kind( l, map->unit, axis ) != NODE_AXIS || !Lowerer_is( l, map->unit, axis, "in" ) ) axis = Lowerer_next( l, map->unit, axis );
    *axisUnit = map->unit;
    return axis;
}

static bool Lowerer_isFirstAxis( const Lowerer *l, uint32_t unit, uint32_t use, const char *name )
{
    uint32_t axisUnit;
    uint32_t axis = Lowerer_firstAxis( l, unit, use, &axisUnit );
    return Lowerer_is( l, axisUnit, Lowerer_child( l, axisUnit, axis ), name );
}

static bool Lowerer_isLengthFirst( const Lowerer *l, uint32_t unit, uint32_t use )
{
    uint32_t  axisUnit;
    uint32_t  axis   = Lowerer_firstAxis( l, unit, use, &axisUnit );
    Dimension length = ExpectedDimension_value( DIM_LENGTH );
    return Dimension_equal( &Lowerer_value( l, axisUnit, Lowerer_axisGrid( l, axisUnit, axis ) )->dimension, &length );
}

// One `in` axis of a map: its grid, and what is beyond it.
static bool tryLowerMapAxis( Lowerer *l, uint32_t unit, uint32_t use, const Symbol *map, uint32_t axis, MapUse mapUse, IrMap *out )
{
    // The axis's own `edges:` wins over the map's (§4.6).
    uint32_t    grid  = Lowerer_axisGrid( l, map->unit, axis );
    uint32_t    own   = Lowerer_next( l, map->unit, grid );
    uint32_t    named = Lowerer_info( l, unit, use )->symbol;
    uint32_t    length;
    const char *label = NULL;
    if ( own != 0 )
    {
        uint32_t value = Lowerer_next( l, map->unit, Lowerer_child( l, map->unit, own ) );
        label = Lowerer_text( l, map->unit, Lowerer_node( l, map->unit, value )->token, &length );
    }
    else label = Lowerer_mapLabel( l, named, "edges", "clamp", &length );
    bool clamps = length == 5 && memcmp( label, "clamp", 5 ) == 0;
    if ( !clamps && mapUse == MAP_USE_CONVERTER )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, use ), "a torque converter's maps take 'edges: clamp', the default, and '%.*s' has "
                               "'%.*s' (§4.5, D227)", (int)out->length, out->name, (int)length, label );
    }
    bool extrapolates = mapUse == MAP_USE_CURVE && length == 11 && memcmp( label, "extrapolate", 11 ) == 0;
    if ( !clamps && !extrapolates )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, use ), "not implemented yet: 'edges: %.*s' in the IR, for the map '%.*s'; "
                               "only clamp is%s", (int)length, label, (int)out->length, out->name, mapUse == MAP_USE_CURVE ? ", and extrapolate" : "" );
    }

    uint32_t i     = out->axisCount++;
    uint32_t count = Lowerer_value( l, map->unit, grid )->rows;
    out->extrapolates[i] = extrapolates && count > 1;            // one entry has no segment to go on along
    out->counts[i] = count;
    out->grids[i]  = (double *)Lowerer_allocate( count, sizeof( double ) );
    if ( !Lowerer_list( l, map->unit, grid, 1.0, out->grids[i], count ) ) return Lowerer_failStatic( l, map->unit, grid, "axis" );
    for ( uint32_t e = 1 ; e < count ; e++ )                     // the types stage checks this only up to a length
    {
        if ( out->grids[i][e] > out->grids[i][ e - 1 ] ) continue;
        return Lowerer_failAt( l, map->unit, Lowerer_at( l, map->unit, grid ), "an 'in' axis is strictly increasing, and entry %u of this "
                               "one is not above entry %u (§4.6)", e + 1, e );
    }
    return true;
}

// Lower the map that `use`, a NAME, refers to. A map that two components use
// is lowered for each.
static bool tryLowerMap( Lowerer *l, uint32_t unit, uint32_t use, MapUse mapUse, uint32_t *index )
{
    uint32_t      symbol = Lowerer_info( l, unit, use )->symbol;
    const Symbol *named  = &l->model->symbols[ symbol ];
    const Symbol *map    = Lowerer_mapRoot( l, symbol );
    uint32_t      block  = Lowerer_typedBlock( l, map );

    uint32_t    length;
    const char *label = Lowerer_mapLabel( l, symbol, "interp", "linear", &length );
    if ( length != 6 || memcmp( label, "linear", 6 ) != 0 )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, use ), "not implemented yet: 'interp: %.*s' in the IR, for the map '%.*s'; "
                               "only linear is", (int)length, label, (int)named->length, named->name );
    }

    *index = l->ir->mapCount++;                                  // from here IrModel_free frees what it holds
    IrMap *out = &l->ir->maps[ *index ];
    out->name      = named->name;
    out->length    = named->length;
    out->counts[0] = 1;
    out->counts[1] = 1;
    uint32_t values = 0;
    for ( uint32_t a = Lowerer_child( l, map->unit, block ) ; a != 0 ; a = Lowerer_next( l, map->unit, a ) )
    {
        if ( Lowerer_kind( l, map->unit, a ) != NODE_AXIS ) continue;
        if ( !Lowerer_is( l, map->unit, a, "in" ) ) values = Lowerer_axisGrid( l, map->unit, a );
        else if ( !tryLowerMapAxis( l, unit, use, map, a, mapUse, out ) ) return false;
    }
    out->values = (double *)Lowerer_allocate( out->counts[0] * out->counts[1], sizeof( double ) );
    bool ok = out->axisCount == 1 ? Lowerer_list( l, map->unit, values, 1.0, out->values, out->counts[0] )
                                  : Lowerer_grid( l, map->unit, values, 1.0, out->values, out->counts[0], out->counts[1] );
    return ok || Lowerer_failStatic( l, map->unit, values, "grid" );
}

// Is the first `in` axis of an engine's map its spin, the one with a dimension (D160)?
static bool Lowerer_isSpeedFirst( const Lowerer *l, uint32_t unit, uint32_t use )
{
    const Symbol *map   = Lowerer_mapRoot( l, Lowerer_info( l, unit, use )->symbol );
    Dimension     speed = Dimension_make( 0, 0, -1, 1 );
    for ( uint32_t a = Lowerer_child( l, map->unit, Lowerer_typedBlock( l, map ) ) ; a != 0 ; a = Lowerer_next( l, map->unit, a ) )
    {
        if ( Lowerer_kind( l, map->unit, a ) != NODE_AXIS || !Lowerer_is( l, map->unit, a, "in" ) ) continue;
        return Dimension_equal( &Lowerer_value( l, map->unit, Lowerer_axisGrid( l, map->unit, a ) )->dimension, &speed );
    }
    return false;
}

static bool tryLowerEngine( Lowerer *l, uint32_t symbol )
{
    const Symbol *s       = &l->model->symbols[ symbol ];
    uint32_t      block   = Lowerer_typedBlock( l, s );
    uint32_t      inertia = Lowerer_blockProperty( l, s->unit, block, "inertia" );
    uint32_t      torque  = Lowerer_blockProperty( l, s->unit, block, "torque" );
    IrEngine     *engine  = &l->ir->engines[ l->ir->engineCount++ ];
    engine->name       = s->name;
    engine->length     = s->length;
    engine->rotor      = Lowerer_portRotor( l, symbol, "crank" );
    engine->body       = l->bodyOf[ s->caseBody ];
    engine->speedFirst = Lowerer_isSpeedFirst( l, s->unit, torque );     // its throttle comes with its driver

    double value;
    if ( !Lowerer_scalar( l, s->unit, inertia, &value ) ) return Lowerer_failStatic( l, s->unit, inertia, "inertia" );
    l->ir->rotors[ engine->rotor ].inertia += value;
    return tryLowerMap( l, s->unit, torque, MAP_USE_TABLE, &engine->map );
}

// One of a torque converter's curves, over the speed ratio, with D227's limits
// on its points: a capacity stops short of 1, where the torque is zero.
static bool tryLowerSpeedRatioMap( Lowerer *l, const Symbol *s, const char *property, bool isCapacity, uint32_t *index )
{
    uint32_t use = Lowerer_blockProperty( l, s->unit, Lowerer_typedBlock( l, s ), property );
    if ( !tryLowerMap( l, s->unit, use, MAP_USE_CONVERTER, index ) ) return false;

    const IrMap *map  = &l->ir->maps[ *index ];
    uint32_t     at   = Lowerer_at( l, s->unit, use );
    double       last = map->grids[0][ map->counts[0] - 1 ];
    if ( map->grids[0][0] < 0 || last > 1 || ( isCapacity && last == 1 ) )
    {
        return Lowerer_failAt( l, s->unit, at, "'%s' covers speed ratios from 0 to %s, and a point of '%.*s' is outside (§4.5, D227)", property,
                               isCapacity ? "below 1, where the torque is zero" : "1", (int)map->length, map->name );
    }
    for ( uint32_t i = 0 ; i < map->counts[0] ; i++ )
    {
        double v = map->values[i];
        if ( isfinite( v ) && ( isCapacity ? v > 0 : v >= 0 ) ) continue;
        return Lowerer_failAt( l, s->unit, at, "entry %u of '%.*s' must%s be %s: it is a torque converter's '%s' (§4.5, D227)", i + 1,
                               (int)map->length, map->name, isCapacity ? "" : " not", isCapacity ? "positive" : "negative", property );
    }
    return true;
}

// The highest efficiency, TR(s) s, from a speed ratio of 0 to 1. Between two
// points it is a parabola, which peaks at an end or where its slope is zero.
static double IrMap_peakEfficiency( const IrMap *ratio, double *at )
{
    double peak = 0;
    *at = 0;
    for ( uint32_t i = 0 ; i < ratio->counts[0] ; i++ )
    {
        bool   isLast = i + 1 == ratio->counts[0];
        double s0     = ratio->grids[0][i];
        double v0     = ratio->values[i];
        double s1     = isLast ? 1.0 : ratio->grids[0][ i + 1 ];     // the last value holds up to 1
        double v1     = isLast ? v0 : ratio->values[ i + 1 ];
        double slope  = s1 > s0 ? ( v1 - v0 ) / ( s1 - s0 ) : 0;
        double top    = slope < 0 ? 0.5 * ( s0 - v0 / slope ) : s1;
        double tries[3] = { s0, s1, top > s0 && top < s1 ? top : s1 };
        for ( uint32_t t = 0 ; t < 3 ; t++ )
        {
            double efficiency = ( v0 + slope * ( tries[t] - s0 ) ) * tries[t];
            if ( efficiency <= peak ) continue;
            peak = efficiency;
            *at  = tries[t];
        }
    }
    return peak;
}

// A clutch, or the one that a torque converter's `lockup:` block makes (D74).
// Its command comes with its driver.
static bool tryLowerClutch( Lowerer *l, uint32_t symbol, const char *a, const char *b, uint32_t capacity, bool isLockup )
{
    const Symbol *s = &l->model->symbols[ symbol ];
    IrClutch     *c = &l->ir->clutches[ l->ir->clutchCount++ ];
    c->name     = s->name;
    c->length   = s->length;
    c->isLockup = isLockup;
    c->a        = Lowerer_portRotor( l, symbol, a );
    c->b        = Lowerer_portRotor( l, symbol, b );
    if ( !tryLowerCapacity( l, s->unit, capacity, &c->capacity ) ) return false;
    if ( c->a != c->b ) return true;
    return Lowerer_failAt( l, s->unit, s->token, "not implemented yet: the clutch '%.*s', whose two flanges a <shaft> joins", (int)s->length, s->name );
}

static bool tryLowerConverter( Lowerer *l, uint32_t symbol )
{
    const Symbol *s     = &l->model->symbols[ symbol ];
    uint32_t      block = Lowerer_typedBlock( l, s );
    IrConverter  *c     = &l->ir->converters[ l->ir->converterCount++ ];
    c->name    = s->name;
    c->length  = s->length;
    c->pump    = Lowerer_portRotor( l, symbol, "pump" );
    c->turbine = Lowerer_portRotor( l, symbol, "turbine" );
    c->body    = l->bodyOf[ s->caseBody ];

    if ( !tryLowerSpeedRatioMap( l, s, "capacity", true, &c->capacity ) ) return false;
    c->coast = c->capacity;
    if ( Lowerer_blockProperty( l, s->unit, block, "coast_capacity" ) != 0
         && !tryLowerSpeedRatioMap( l, s, "coast_capacity", true, &c->coast ) ) return false;
    if ( !tryLowerSpeedRatioMap( l, s, "torque_ratio", false, &c->torqueRatio ) ) return false;

    double at;
    double peak = IrMap_peakEfficiency( &l->ir->maps[ c->torqueRatio ], &at );
    if ( peak > 1 + 1e-9 )                                       // rounding: 1.25 at 0.8 is allowed
    {
        uint32_t use = Lowerer_blockProperty( l, s->unit, block, "torque_ratio" );
        return Lowerer_failAt( l, s->unit, Lowerer_at( l, s->unit, use ), "this 'torque_ratio' creates energy: at a speed ratio of %.3g its "
                               "efficiency, the torque ratio times the speed ratio, is %.3g, and it must not exceed 1 (§4.5, D227)", at, peak );
    }
    if ( c->pump == c->turbine )
    {
        return Lowerer_failAt( l, s->unit, s->token, "not implemented yet: the torque converter '%.*s', whose pump and turbine a <shaft> joins",
                               (int)s->length, s->name );
    }
    uint32_t lockup = Lowerer_blockStatement( l, s->unit, block, "lockup" );
    if ( lockup == 0 ) return true;
    uint32_t inside = Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, lockup ) );
    return tryLowerClutch( l, symbol, "pump", "turbine", Lowerer_blockProperty( l, s->unit, inside, "capacity" ), true );
}

static bool tryLowerTransmission( Lowerer *l, uint32_t symbol )
{
    const Symbol *s    = &l->model->symbols[ symbol ];
    IrGear       *gear = &l->ir->gears[ l->ir->gearCount++ ];
    gear->name   = s->name;
    gear->length = s->length;
    gear->input  = Lowerer_portRotor( l, symbol, "input" );
    gear->output = Lowerer_portRotor( l, symbol, "output" );
    gear->body   = l->bodyOf[ s->caseBody ];                     // its ratios come with its driver
    uint32_t capacity = Lowerer_blockProperty( l, s->unit, Lowerer_typedBlock( l, s ), "capacity" );
    if ( capacity != 0 && !tryLowerCapacity( l, s->unit, capacity, &gear->capacity ) ) return false;
    if ( gear->input != gear->output ) return true;
    return Lowerer_failAt( l, s->unit, s->token, "not implemented yet: the transmission '%.*s', whose input and output a <shaft> joins",
                           (int)s->length, s->name );
}

static bool tryLowerDifferential( Lowerer *l, uint32_t symbol )
{
    const Symbol   *s     = &l->model->symbols[ symbol ];
    uint32_t        block = Lowerer_typedBlock( l, s );
    IrDifferential *d     = &l->ir->differentials[ l->ir->differentialCount++ ];
    d->name   = s->name;
    d->length = s->length;
    d->input  = Lowerer_portRotor( l, symbol, "input" );
    d->left   = Lowerer_portRotor( l, symbol, "left" );
    d->right  = Lowerer_portRotor( l, symbol, "right" );
    d->body   = l->bodyOf[ s->caseBody ];

    uint32_t ratio = Lowerer_blockProperty( l, s->unit, block, "ratio" );
    if ( !Lowerer_scalar( l, s->unit, ratio, &d->ratio ) ) return Lowerer_failStatic( l, s->unit, ratio, "ratio" );
    if ( d->ratio == 0 )
    {
        return Lowerer_failAt( l, s->unit, Lowerer_at( l, s->unit, ratio ), "a differential's ratio must not be 0 (§4.5, D225)" );
    }

    // `open` is a label; the types stage has checked anything else as a torque (D161).
    uint32_t bias = Lowerer_blockProperty( l, s->unit, block, "bias" );
    if ( bias != 0 && ( Lowerer_kind( l, s->unit, bias ) != NODE_NAME || !Lowerer_is( l, s->unit, bias, "open" ) ) )
    {
        return Lowerer_failAt( l, s->unit, Lowerer_at( l, s->unit, bias ), "not implemented yet: a bias torque in the IR, for the "
                               "differential '%.*s'; only 'open' is", (int)s->length, s->name );
    }
    if ( d->input != d->left && d->input != d->right && d->left != d->right ) return true;
    return Lowerer_failAt( l, s->unit, s->token, "not implemented yet: the differential '%.*s', two of whose own flanges a <shaft> joins",
                           (int)s->length, s->name );
}

static bool tryLowerDriveline( Lowerer *l )
{
    const Model *m          = l->model;
    IrModel     *ir         = l->ir;
    uint32_t     components = 0;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ ) components += Lowerer_isComponent( &m->symbols[s] ) ? 1 : 0;
    ir->gears   = (IrGear *)Lowerer_allocate( components, sizeof( IrGear ) );
    ir->differentials = (IrDifferential *)Lowerer_allocate( components, sizeof( IrDifferential ) );
    ir->engines = (IrEngine *)Lowerer_allocate( components, sizeof( IrEngine ) );
    ir->converters = (IrConverter *)Lowerer_allocate( components, sizeof( IrConverter ) );
    ir->clutches   = (IrClutch *)Lowerer_allocate( components, sizeof( IrClutch ) );   // a component makes at most one
    if ( !tryLowerRotors( l ) ) return false;

    for ( uint32_t i = 1 ; i < m->symbolCount ; i++ )
    {
        const Symbol *s = &m->symbols[i];
        if ( !Lowerer_isComponent( s ) ) continue;
        bool ok = false;
        if      ( strcmp( s->type->name, "engine" ) == 0 )       ok = tryLowerEngine( l, i );
        else if ( strcmp( s->type->name, "torque_converter" ) == 0 ) ok = tryLowerConverter( l, i );
        else if ( strcmp( s->type->name, "transmission" ) == 0 ) ok = tryLowerTransmission( l, i );
        else if ( strcmp( s->type->name, "differential" ) == 0 ) ok = tryLowerDifferential( l, i );
        else if ( s->type == &Catalog_clutch )                   ok = tryLowerClutch( l, i, "a", "b", Lowerer_elementProperty( l, s->unit, s->node, "capacity" ), false );
        else return Lowerer_failAt( l, s->unit, s->token, "not implemented yet: a %s in the IR", s->type->name );
        if ( !ok ) return false;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// The signal graph
//////////////////////////////////////////////////////////////////////////////

static uint32_t Lowerer_addSignal( Lowerer *l, IrSignalKind kind, ValueType type, Dimension dimension )
{
    IrModel *ir = l->ir;
    if ( ir->signalCount == l->signalCapacity )
    {
        uint32_t  capacity = l->signalCapacity * 2;
        IrSignal *grown    = (IrSignal *)realloc( ir->signals, capacity * sizeof( IrSignal ) );
        if ( grown == NULL )
        {
            fprintf( stderr, "ombdc: out of memory\n" );
            exit( 1 );
        }
        ir->signals       = grown;
        l->signalCapacity = capacity;
    }
    IrSignal *s = &ir->signals[ ir->signalCount ];
    memset( s, 0, sizeof( *s ) );
    s->kind      = kind;
    s->type      = type;
    s->dimension = dimension;
    return ir->signalCount++;
}

//////////////////////////////////////////////////////////////////////////////
// Inputs
//////////////////////////////////////////////////////////////////////////////

// Every open signal that nothing binds is an input (D80). They are the graph's first signals.
static void Lowerer_addInputs( Lowerer *l )
{
    const Model *m     = l->model;
    uint32_t     count = 0;
    uint32_t     unit;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ ) count += m->symbols[s].kind == SYM_OPEN ? 1 : 0;
    l->ir->inputs = (IrInput *)Lowerer_allocate( count, sizeof( IrInput ) );
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        const Symbol *open = &m->symbols[s];
        if ( open->kind != SYM_OPEN || Model_findDriver( m, s, NULL, &unit ) != 0 ) continue;
        uint32_t  signal = Lowerer_addSignal( l, IR_SIGNAL_INPUT, TYPE_SCALAR, Dimension_none() );
        IrSignal *node   = &l->ir->signals[ signal ];
        node->name   = open->name;
        node->length = open->length;
        node->input  = l->ir->inputCount;
        l->signalOf[s] = signal;

        IrInput *input = &l->ir->inputs[ l->ir->inputCount++ ];
        input->name   = open->name;
        input->length = open->length;
        input->signal = signal;
    }
}

static bool tryLowerSignal( Lowerer *l, uint32_t unit, uint32_t node, uint32_t *signal );
static bool tryLowerContinuous( Lowerer *l, uint32_t symbol, uint32_t unit, uint32_t token );

// A level word, for a placed point's ports and a DOF: .pos, .vel or .acc.
static bool Lowerer_level( const Lowerer *l, uint32_t unit, uint32_t name, IrLevel *level )
{
    if      ( Lowerer_is( l, unit, name, "pos" ) ) *level = IR_LEVEL_POS;
    else if ( Lowerer_is( l, unit, name, "vel" ) ) *level = IR_LEVEL_VEL;
    else if ( Lowerer_is( l, unit, name, "acc" ) ) *level = IR_LEVEL_ACC;
    else return false;
    return true;
}

// Which of a joint's loads this name is, or NULL (D241).
static const PortInfo *Lowerer_load( const Lowerer *l, uint32_t unit, const Symbol *joint, uint32_t name )
{
    uint32_t    length;
    const char *text = Lowerer_text( l, unit, Lowerer_node( l, unit, name )->token, &length );
    return ElementInfo_findLoad( joint->type, text, length );
}

// A path read at run time (§4.8): a placed point's .pos, .vel or .acc, a
// joint DOF's level, or the components of either; or a component port's .speed.
static bool tryLowerPath( Lowerer *l, uint32_t unit, uint32_t node, uint32_t *signal )
{
    uint32_t names[8];
    uint32_t count = 0;
    uint32_t base  = node;
    while ( Lowerer_kind( l, unit, base ) == NODE_ACCESS && count < 8 )
    {
        names[ count++ ] = Lowerer_next( l, unit, Lowerer_child( l, unit, base ) );
        base = Lowerer_child( l, unit, base );
    }
    for ( uint32_t i = 0 ; i < count / 2 ; i++ )                // into reading order
    {
        uint32_t t = names[i];
        names[i] = names[ count - 1 - i ];
        names[ count - 1 - i ] = t;
    }

    const Model  *m    = l->model;
    const Symbol *s    = Lowerer_referent( l, unit, base );
    uint32_t      at   = Lowerer_at( l, unit, node );
    uint32_t      next = 0;                                      // the first name not yet read
    uint32_t      read = 0;                                      // the signal read so far

    if ( s != NULL && Lowerer_isController( s ) )                 // one of its outputs, as the types stage has checked
    {
        const IrController     *c    = &l->ir->controllers[ l->controllerOf[ s - m->symbols ] - 1 ];
        const IrControllerPort *port = &l->ir->controllerOutputs[ c->firstOutput ];
        while ( !Lowerer_is( l, unit, names[0], port->name ) ) port++;
        if ( c->period == 0 && !tryLowerContinuous( l, (uint32_t)( s - m->symbols ), unit, at ) ) return false;
        *signal = port->signal;
        return true;
    }

    if ( s != NULL && ( s->type == &Catalog_tire || s->type == &Catalog_tireOmbd ) && count > 0 )     // a measurement of its own, as the types stage has checked
    {
        uint32_t        length;
        const char     *text = Lowerer_text( l, unit, Lowerer_node( l, unit, names[0] )->token, &length );
        const PortInfo *port = ElementInfo_findPort( s->type, text, length );
        bool            basic = s->type == &Catalog_tire;
        read = Lowerer_addSignal( l, basic ? IR_SIGNAL_BASIC_TIRE : IR_SIGNAL_TIRE, TYPE_SCALAR, Lowerer_value( l, unit, node )->dimension );
        IrSignal *out = &l->ir->signals[ read ];
        while ( ( basic ? l->ir->basicTires[ out->tire ].name : l->ir->tires[ out->tire ].name ) != s->name ) out->tire++;
        out->port = port;
        // Slip has no meaning off the ground, or at a standstill (D240).
        out->partial = strcmp( port->name, "slip_ratio" ) == 0 || strcmp( port->name, "slip_angle" ) == 0;
        *signal = read;
        return true;
    }

    uint32_t body = 0;
    double   point[3];
    bool     placed = false;
    if ( s != NULL && Lowerer_isComponent( s ) && count > 0 )
    {
        uint32_t        length;
        const char     *text = Lowerer_text( l, unit, Lowerer_node( l, unit, names[0] )->token, &length );
        const PortInfo *port = ElementInfo_findPort( s->type, text, length );
        if ( port != NULL && port->kind == PORT_ROTATIONAL )     // the types stage has checked that `.speed` follows
        {
            read = Lowerer_addSignal( l, IR_SIGNAL_SPIN, TYPE_SCALAR, Lowerer_value( l, unit, node )->dimension );
            l->ir->signals[ read ].rotor = l->flanges[ Lowerer_flange( l, (uint32_t)( s - m->symbols ), port ) ].rotor;
            l->ir->signals[ read ].body  = l->bodyOf[ s->caseBody ];
            *signal = read;
            return true;
        }
        if ( port == NULL || port->kind != PORT_BODY ) return Lowerer_failAt( l, unit, at, "not implemented yet: reading this port in the IR" );
        s = &m->symbols[ s->caseBody ];                          // the housing, read as any body is (D61)
        count--;
        memmove( names, names + 1, count * sizeof( names[0] ) );
    }
    if ( s != NULL && s->kind == SYM_BODY )
    {
        if ( count == 0 ) return Lowerer_failAt( l, unit, at, "a body is read through a placed point's ports (§4.8)" );
        body   = l->bodyOf[ s - m->symbols ];
        placed = true;
        if ( Lowerer_is( l, unit, names[0], "cg" ) )
        {
            memcpy( point, l->ir->bodies[ body ].cg, sizeof( point ) );
        }
        else
        {
            const Symbol *found = NULL;
            uint32_t      length;
            const char   *text  = Lowerer_text( l, unit, Lowerer_node( l, unit, names[0] )->token, &length );
            for ( uint32_t f = m->scopes[ s->ownScope ].firstSymbol ; f != 0 ; f = m->symbols[f].next )
            {
                const Symbol *member = &m->symbols[f];
                if ( member->kind == SYM_VALUE && member->length == length && memcmp( member->name, text, length ) == 0 ) found = member;
            }
            if ( found == NULL || !Lowerer_triple( l, found->unit, Lowerer_valueNode( l, found ), point ) )
            {
                return Lowerer_failAt( l, unit, Lowerer_at( l, unit, names[0] ), "not implemented yet: reading this placed frame or point in the IR" );
            }
        }
        next = 1;
    }
    else if ( s != NULL && s->kind == SYM_VALUE && m->scopes[ s->scope ].kind == SCOPE_BODY
              && Lowerer_value( l, s->unit, s->node )->type == TYPE_POINT )
    {
        body   = l->bodyOf[ m->scopes[ s->scope ].owner ];
        placed = true;
        if ( !Lowerer_triple( l, s->unit, Lowerer_valueNode( l, s ), point ) ) return Lowerer_failStatic( l, unit, base, "placed point" );
    }
    else if ( s != NULL && s->kind == SYM_INSTANCE && l->jointOf[ s - m->symbols ] != 0 && Lowerer_load( l, unit, s, names[0] ) != NULL )
    {
        const PortInfo *port = Lowerer_load( l, unit, s, names[0] );
        read = Lowerer_addSignal( l, IR_SIGNAL_JOINT_LOAD, TYPE_VECTOR, strcmp( port->name, "force" ) == 0 ? Dimension_make( 1, 1, -2, 0 )
                                                                                                        : Dimension_make( 2, 1, -2, 0 ) );
        l->ir->signals[ read ].joint = l->jointOf[ s - m->symbols ] - 1;
        l->ir->signals[ read ].port  = port;
        next = 1;
    }
    else if ( s != NULL && s->kind == SYM_INSTANCE && l->jointOf[ s - m->symbols ] != 0 && count >= 2 )
    {
        const IrJoint *joint = &l->ir->joints[ l->jointOf[ s - m->symbols ] - 1 ];
        uint32_t       length;
        const char    *text  = Lowerer_text( l, unit, Lowerer_node( l, unit, names[0] )->token, &length );
        const DofInfo *dof   = ElementInfo_findDof( joint->type, text, length );
        IrLevel        level;
        if ( dof == NULL || !Lowerer_level( l, unit, names[1], &level ) ) return Lowerer_failAt( l, unit, at, "not implemented yet: this DOF read in the IR" );

        read = Lowerer_addSignal( l, IR_SIGNAL_DOF, TYPE_SCALAR, Lowerer_value( l, unit, node )->dimension );
        IrSignal *out = &l->ir->signals[ read ];
        out->joint = l->jointOf[ s - m->symbols ] - 1;
        out->dof   = (uint32_t)( dof - joint->type->dofs );
        out->level = level;
        *signal    = read;
        return true;
    }
    else if ( s != NULL && s->kind == SYM_VALUE )
    {
        if ( !tryLowerSignal( l, unit, base, &read ) ) return false;
    }
    else
    {
        return Lowerer_failAt( l, unit, at, "not implemented yet: this path in the IR" );
    }

    if ( placed )
    {
        IrLevel level;
        if ( next >= count || !Lowerer_level( l, unit, names[ next ], &level ) )
        {
            return Lowerer_failAt( l, unit, at, "not implemented yet: this port of a placed point or frame in the IR" );
        }
        bool      position  = level == IR_LEVEL_POS;
        int       time      = level == IR_LEVEL_POS ? 0 : level == IR_LEVEL_VEL ? -1 : -2;
        read = Lowerer_addSignal( l, IR_SIGNAL_POINT, position ? TYPE_POINT : TYPE_VECTOR, Dimension_make( 1, 0, time, 0 ) );
        IrSignal *out = &l->ir->signals[ read ];
        out->body   = body;
        out->system = l->ir->bodies[ body ].system;
        out->level  = level;
        memcpy( out->point, point, sizeof( point ) );
        next++;
    }

    for ( ; next < count ; next++ )
    {
        uint32_t c = Lowerer_component( l, unit, names[ next ] );
        if ( c == 3 ) return Lowerer_failAt( l, unit, Lowerer_at( l, unit, names[ next ] ), "not implemented yet: this member in the IR" );
        Dimension dimension = l->ir->signals[ read ].dimension;
        uint32_t  component = Lowerer_addSignal( l, IR_SIGNAL_COMPONENT, TYPE_SCALAR, dimension );
        l->ir->signals[ component ].a         = read;
        l->ir->signals[ component ].component = c;
        l->ir->signals[ component ].partial   = l->ir->signals[ read ].partial;
        read = component;
    }
    *signal = read;
    return true;
}

// Can this function of finite numbers be undefined? (D73)
static bool Function_isPartial( const char *name )
{
    static const char *const partial[] = { "asin", "acos", "sqrt", "log", "exp" };   // exp overflows
    for ( uint32_t i = 0 ; i < sizeof( partial ) / sizeof( partial[0] ) ; i++ )
    {
        if ( strcmp( name, partial[i] ) == 0 ) return true;
    }
    return false;
}

// Nothing after this signal gives a meaning to its being undefined, so that is
// a run-time error (D73).
static void Lowerer_requireDefined( Lowerer *l, uint32_t signal )
{
    IrSignal *s = &l->ir->signals[ signal ];
    if ( s->partial ) s->checked = true;
    s->partial = false;
}

// The value of a named value, with its `default:` (D73).
static bool tryLowerNamed( Lowerer *l, const Symbol *s, uint32_t *signal )
{
    uint32_t value    = Lowerer_valueNode( l, s );
    uint32_t fallback = Lowerer_defaultNode( l, s );
    double   known;
    if ( fallback == 0 ) return tryLowerSignal( l, s->unit, value, signal );
    if ( Lowerer_scalar( l, s->unit, value, &known ) )           // known already, so only one of the two is ever used
    {
        return tryLowerSignal( l, s->unit, isfinite( known ) ? value : fallback, signal );
    }

    uint32_t a;
    uint32_t b;
    if ( !tryLowerSignal( l, s->unit, value, &a ) || !tryLowerSignal( l, s->unit, fallback, &b ) ) return false;
    *signal = Lowerer_addSignal( l, IR_SIGNAL_DEFAULT, TYPE_SCALAR, l->ir->signals[a].dimension );
    IrSignal *out = &l->ir->signals[ *signal ];
    out->a       = a;
    out->b       = b;
    out->partial = l->ir->signals[b].partial;
    return true;
}

// Start lowering what drives an open signal or a continuous pid. Reaching the
// same one again on the way is a loop with no state in it, whose value at one
// instant would depend on itself (D84).
static bool Lowerer_enter( Lowerer *l, uint32_t symbol, uint32_t unit, uint32_t token )
{
    const Symbol *s = &l->model->symbols[ symbol ];
    if ( l->lowering[ symbol ] )
    {
        return Lowerer_failAt( l, unit, token, "'%.*s' depends on itself at the same instant; a loop needs a state in it, as a sampled "
                               "controller or a body's speed is (§3.9, D84)", (int)s->length, s->name );
    }
    l->lowering[ symbol ] = true;
    return true;
}

// A driver's source: a signal, or a map of time, which is read at the global time (D95).
static bool tryLowerSource( Lowerer *l, uint32_t unit, uint32_t source, uint32_t *signal )
{
    if ( Lowerer_value( l, unit, source )->type != TYPE_MAP ) return tryLowerSignal( l, unit, source, signal );
    uint32_t map;
    if ( !tryLowerMap( l, unit, source, MAP_USE_CURVE, &map ) ) return false;
    uint32_t time = Lowerer_addSignal( l, IR_SIGNAL_TIME, TYPE_SCALAR, Dimension_make( 0, 0, 1, 0 ) );
    *signal = Lowerer_addSignal( l, IR_SIGNAL_MAP, TYPE_SCALAR, Lowerer_value( l, unit, source )->dimension );
    IrSignal *out = &l->ir->signals[ *signal ];
    out->a   = time;
    out->map = map;
    return true;
}

// The value of an open signal that the experiment binds (D36, D80).
static bool tryLowerBound( Lowerer *l, uint32_t symbol, uint32_t unit, uint32_t token )
{
    const Symbol *s = &l->model->symbols[ symbol ];
    if ( l->signalOf[ symbol ] != 0 ) return true;
    if ( !Lowerer_enter( l, symbol, unit, token ) ) return false;

    uint32_t driver;
    uint32_t statement = Model_findDriver( l->model, symbol, NULL, &driver );
    uint32_t source    = Lowerer_next( l, driver, Lowerer_child( l, driver, statement ) );
    uint32_t signal;
    if ( !tryLowerSource( l, driver, source, &signal ) ) return false;
    IrSignal *out = &l->ir->signals[ signal ];
    if ( out->name == NULL && out->kind != IR_SIGNAL_TIME )
    {
        out->name   = s->name;
        out->length = s->length;
    }
    Lowerer_requireDefined( l, signal );
    l->signalOf[ symbol ] = signal;
    l->lowering[ symbol ] = false;
    return true;
}

// `[a, b, c] unit`, with something in it that isn't static: `unit` scales every
// entry, and is the dimension of entries that are bare.
static bool tryLowerVector( Lowerer *l, uint32_t unit, uint32_t node, uint32_t *signal )
{
    const ValueInfo *v       = Lowerer_value( l, unit, node );
    bool             isList  = Lowerer_kind( l, unit, node ) != NODE_QUANTITY;
    uint32_t         literal = isList ? node : Lowerer_child( l, unit, node );
    uint32_t         entries[3];
    uint32_t         n       = 0;
    bool             partial = false;
    for ( uint32_t e = Lowerer_child( l, unit, literal ) ; e != 0 && n < 3 ; e = Lowerer_next( l, unit, e ) )
    {
        if ( !tryLowerSignal( l, unit, e, &entries[n] ) ) return false;
        partial = partial || l->ir->signals[ entries[n] ].partial;
        n++;
    }
    Dimension dimension = l->ir->signals[ entries[0] ].dimension;
    *signal = Lowerer_addSignal( l, IR_SIGNAL_VECTOR, v->type == TYPE_POINT ? TYPE_POINT : TYPE_VECTOR, dimension );
    IrSignal *out = &l->ir->signals[ *signal ];
    out->a       = entries[0];
    out->b       = entries[1];
    out->c       = entries[2];
    out->partial = partial;

    double factor = Lowerer_factorOf( l, unit, node );
    if ( factor == 1 )
    {
        out->dimension = v->dimension;
        return true;
    }
    uint32_t scale = Lowerer_addSignal( l, IR_SIGNAL_CONSTANT, TYPE_SCALAR, Dimension_divide( &v->dimension, &dimension ) );
    l->ir->signals[ scale ].value[0] = factor;
    uint32_t scaled = Lowerer_addSignal( l, IR_SIGNAL_BINARY, l->ir->signals[ *signal ].type, v->dimension );
    l->ir->signals[ scaled ].a       = scale;
    l->ir->signals[ scaled ].b       = *signal;
    l->ir->signals[ scaled ].op      = OP_MULTIPLY;
    l->ir->signals[ scaled ].partial = partial;
    *signal = scaled;
    return true;
}

// Lower an expression to a signal: folded to a constant when static.
static bool tryLowerSignal( Lowerer *l, uint32_t unit, uint32_t node, uint32_t *signal )
{
    const Model     *m    = l->model;
    const ValueInfo *v    = Lowerer_value( l, unit, node );
    NodeKind         kind = Lowerer_kind( l, unit, node );
    uint32_t         at   = Lowerer_at( l, unit, node );

    // A named value: once, under its name.
    const Symbol *s = Lowerer_referent( l, unit, node );
    if ( s != NULL && s->kind == SYM_VALUE )
    {
        uint32_t index = (uint32_t)( s - m->symbols );
        if ( l->signalOf[ index ] == 0 )
        {
            uint32_t named;
            if ( !tryLowerNamed( l, s, &named ) ) return false;
            IrSignal *out = &l->ir->signals[ named ];
            if ( out->name == NULL && out->kind != IR_SIGNAL_TIME )
            {
                out->name   = s->name;
                out->length = s->length;
            }
            Lowerer_requireDefined( l, named );
            l->signalOf[ index ] = named;
        }
        *signal = l->signalOf[ index ];
        return true;
    }
    if ( s != NULL && s->kind == SYM_OPEN )
    {
        if ( !tryLowerBound( l, (uint32_t)( s - m->symbols ), unit, at ) ) return false;
        *signal = l->signalOf[ s - m->symbols ];
        return true;
    }
    if ( s != NULL && s->kind == SYM_BUILTIN_VALUE && Symbol_is( s, "time" ) )
    {
        if ( l->timeSignal == 0 ) l->timeSignal = Lowerer_addSignal( l, IR_SIGNAL_TIME, TYPE_SCALAR, v->dimension );
        *signal = l->timeSignal;
        return true;
    }

    // Anything else static: a constant.
    double value[3];
    if ( v->type == TYPE_SCALAR && Lowerer_scalar( l, unit, node, &value[0] ) )
    {
        if ( !isfinite( value[0] ) )
        {
            return Lowerer_failAt( l, unit, at, "this is undefined, as 0 / 0 is, and no 'default:' says what to use instead (§3.8, D73)" );
        }
        *signal = Lowerer_addSignal( l, IR_SIGNAL_CONSTANT, TYPE_SCALAR, v->dimension );
        l->ir->signals[ *signal ].value[0] = value[0];
        return true;
    }
    if ( Lowerer_isTriple( l, unit, node ) && Lowerer_triple( l, unit, node, value ) )
    {
        *signal = Lowerer_addSignal( l, IR_SIGNAL_CONSTANT, v->type == TYPE_POINT ? TYPE_POINT : TYPE_VECTOR, v->dimension );
        memcpy( l->ir->signals[ *signal ].value, value, sizeof( value ) );
        if ( isfinite( value[0] ) && isfinite( value[1] ) && isfinite( value[2] ) ) return true;
        return Lowerer_failAt( l, unit, at, "this is undefined, as 0 / 0 is (§3.8, D73)" );
    }

    bool isNumber = v->type == TYPE_SCALAR || v->type == TYPE_POINT || v->type == TYPE_VECTOR;
    switch ( kind )
    {
    case NODE_ACCESS:
        return tryLowerPath( l, unit, node, signal );

    case NODE_UNARY:
    {
        TokenKind op = m->units[ unit ].tokens.data[ Lowerer_node( l, unit, node )->token ].kind;
        if ( !isNumber || ( op != TOK_MINUS && op != TOK_PLUS ) ) break;
        uint32_t operand;
        if ( !tryLowerSignal( l, unit, Lowerer_child( l, unit, node ), &operand ) ) return false;
        if ( op == TOK_PLUS )
        {
            *signal = operand;
            return true;
        }
        *signal = Lowerer_addSignal( l, IR_SIGNAL_NEGATE, v->type, v->dimension );
        l->ir->signals[ *signal ].a       = operand;
        l->ir->signals[ *signal ].partial = l->ir->signals[ operand ].partial;
        return true;
    }

    case NODE_BINARY:
    {
        uint32_t left  = Lowerer_child( l, unit, node );
        uint32_t right = Lowerer_next( l, unit, left );
        BinaryOp op;
        if ( !isNumber || !Lowerer_binaryOp( l, unit, node, &op ) ) break;
        uint32_t a;
        uint32_t b;
        if ( !tryLowerSignal( l, unit, left, &a ) || !tryLowerSignal( l, unit, right, &b ) ) return false;
        *signal = Lowerer_addSignal( l, IR_SIGNAL_BINARY, v->type, v->dimension );
        IrSignal *out = &l->ir->signals[ *signal ];
        out->a       = a;
        out->b       = b;
        out->op      = op;
        out->partial = op == OP_DIVIDE || op == OP_MOD || l->ir->signals[a].partial || l->ir->signals[b].partial;
        return true;
    }

    case NODE_CALL:
    {
        static const char *const functions[] = { "sin", "cos", "tan", "asin", "acos", "atan2", "sqrt", "exp", "log", "abs", "min", "max" };
        char name[16];
        Lowerer_callee( l, unit, node, name, sizeof( name ) );
        const char *function = NULL;
        for ( uint32_t i = 0 ; i < sizeof( functions ) / sizeof( functions[0] ) ; i++ )
        {
            if ( strcmp( name, functions[i] ) == 0 ) function = functions[i];
        }
        if ( function == NULL || v->type != TYPE_SCALAR ) break;

        uint32_t args[8];
        uint32_t n = 0;
        for ( uint32_t arg = Lowerer_next( l, unit, Lowerer_child( l, unit, node ) ) ; arg != 0 ; arg = Lowerer_next( l, unit, arg ) )
        {
            if ( n == 8 || Lowerer_value( l, unit, arg )->type != TYPE_SCALAR ) return Lowerer_failAt( l, unit, at, "not implemented yet: this call in the IR" );
            if ( !tryLowerSignal( l, unit, arg, &args[ n++ ] ) ) return false;
        }

        // atan2 takes two; min and max of more than two fold left, two at a time.
        bool     fold   = strcmp( function, "min" ) == 0 || strcmp( function, "max" ) == 0;
        uint32_t result = fold ? args[0] : 0;
        for ( uint32_t i = fold ? 1 : 0 ; i < n ; i++ )
        {
            uint32_t call = Lowerer_addSignal( l, IR_SIGNAL_CALL, TYPE_SCALAR, v->dimension );
            IrSignal *out = &l->ir->signals[ call ];
            out->function = function;
            out->a        = fold ? result : args[i];
            out->b        = fold ? args[i] : ( n == 2 ? args[1] : 0 );
            out->partial  = Function_isPartial( function ) || l->ir->signals[ out->a ].partial || l->ir->signals[ out->b ].partial;
            result        = call;
            if ( !fold ) break;
        }
        *signal = result;
        return true;
    }

    case NODE_POINT:
    case NODE_LIST:
    case NODE_QUANTITY:
        if ( !Lowerer_isTriple( l, unit, node ) ) break;
        return tryLowerVector( l, unit, node, signal );

    default:
        break;
    }
    return Lowerer_failAt( l, unit, at, "not implemented yet: lowering this %s to a signal in the IR", NodeKind_name( kind ) );
}

//////////////////////////////////////////////////////////////////////////////
// Controllers (§3.9, §4.7)
//////////////////////////////////////////////////////////////////////////////

// `update:`, as a period (D77).
static bool tryLowerPeriod( Lowerer *l, uint32_t unit, uint32_t node, double *period )
{
    double x;
    if ( !Lowerer_scalar( l, unit, node, &x ) ) return Lowerer_failStatic( l, unit, node, "update" );
    Dimension d    = Lowerer_value( l, unit, node )->dimension;
    Dimension rate = Dimension_make( 0, 0, -1, 0 );
    *period = Dimension_equal( &d, &rate ) ? 1.0 / x : x;
    if ( isfinite( *period ) && *period > 0 ) return true;
    return Lowerer_failAt( l, unit, Lowerer_at( l, unit, node ), "a controller's 'update' must be positive (§3.9, D77)" );
}

// Every controller, with a held signal for each output. They follow the open
// signals in the graph, before anything that reads them, so a loop through a
// controller's memory is no loop in the graph (D84). A continuous pid's output
// follows its inputs, so it's lowered after them, where it's first read.
static bool tryAddControllers( Lowerer *l )
{
    const Model *m           = l->model;
    IrModel     *ir          = l->ir;
    uint32_t     controllers = 0;
    uint32_t     ports       = 0;
    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        if ( !Lowerer_isController( &m->symbols[s] ) ) continue;
        controllers++;
        ports += m->symbols[s].type->portCount;
    }
    ir->controllers       = (IrController *)Lowerer_allocate( controllers, sizeof( IrController ) );
    ir->controllerInputs  = (IrControllerPort *)Lowerer_allocate( ports, sizeof( IrControllerPort ) );
    ir->controllerOutputs = (IrControllerPort *)Lowerer_allocate( ports, sizeof( IrControllerPort ) );

    for ( uint32_t i = 1 ; i < m->symbolCount ; i++ )
    {
        const Symbol *s = &m->symbols[i];
        if ( !Lowerer_isController( s ) ) continue;
        IrController *c = &ir->controllers[ ir->controllerCount++ ];
        c->name        = s->name;
        c->length      = s->length;
        c->kind        = ElementInfo_isFsm( s->type ) ? IR_CONTROLLER_FSM : ElementInfo_isPid( s->type ) ? IR_CONTROLLER_PID : IR_CONTROLLER_SHIFT;
        c->firstInput  = ir->controllerInputCount;
        c->firstOutput = ir->controllerOutputCount;
        l->controllerOf[i] = ir->controllerCount;
        bool continuous = Model_isContinuous( m, i );
        if ( !continuous && !tryLowerPeriod( l, s->unit, Model_propertyValue( m, s->unit, Model_findProperty( m, i, "update" ) ), &c->period ) ) return false;

        for ( uint32_t p = 0 ; p < s->type->portCount ; p++ )
        {
            const PortInfo   *port = &s->type->ports[p];
            IrControllerPort *out  = PortInfo_isInput( port ) ? &ir->controllerInputs[ ir->controllerInputCount++ ]
                                                              : &ir->controllerOutputs[ ir->controllerOutputCount++ ];
            out->name   = port->name;
            out->length = (uint32_t)strlen( port->name );
            if ( PortInfo_isInput( port ) || continuous ) continue;   // an input's signal comes with its driver

            ValueType type = port->kind == PORT_BOOL_OUTPUT ? TYPE_BOOL : port->kind == PORT_GEAR_OUTPUT ? TYPE_GEAR : TYPE_SCALAR;
            Dimension dimension = port->node != 0 ? Lowerer_value( l, s->unit, port->node )->dimension : Dimension_none();
            out->signal = Lowerer_addSignal( l, IR_SIGNAL_HELD, type, dimension );
            ir->signals[ out->signal ].output = (uint32_t)( out - ir->controllerOutputs );
        }
        c->inputCount  = ir->controllerInputCount - c->firstInput;
        c->outputCount = ir->controllerOutputCount - c->firstOutput;
    }
    return true;
}

// The text of a node's span, as written.
static const char *Lowerer_span( const Lowerer *l, uint32_t unit, uint32_t node, uint32_t *length )
{
    const Unit  *u     = &l->model->units[ unit ];
    const Token *first = &u->tokens.data[ Lowerer_node( l, unit, node )->firstToken ];
    const Token *last  = &u->tokens.data[ Lowerer_node( l, unit, node )->lastToken ];
    *length = last->offset + last->len - first->offset;
    return u->source.text + first->offset;
}

static uint32_t Lowerer_controllerInput( const Lowerer *l, const IrController *c, uint32_t unit, uint32_t node )
{
    uint32_t    length;
    const char *text = Lowerer_text( l, unit, Lowerer_node( l, unit, node )->token, &length );
    for ( uint32_t i = 0 ; i < c->inputCount ; i++ )
    {
        const IrControllerPort *port = &l->ir->controllerInputs[ c->firstInput + i ];
        if ( port->length == length && memcmp( port->name, text, length ) == 0 ) return port->signal;
    }
    return 0;
}

static IrComparison Comparison_flip( IrComparison op )
{
    switch ( op )
    {
    case IR_LESS:          return IR_GREATER;
    case IR_GREATER:       return IR_LESS;
    case IR_LESS_EQUAL:    return IR_GREATER_EQUAL;
    case IR_GREATER_EQUAL: return IR_LESS_EQUAL;
    default:               return op;
    }
}

// A guard's tree, operands first. The types stage has checked its form.
static bool tryLowerGuard( Lowerer *l, const IrController *c, uint32_t unit, uint32_t node, uint32_t *index )
{
    IrModel *ir    = l->ir;
    uint32_t left  = Lowerer_child( l, unit, node );
    uint32_t right = left != 0 ? Lowerer_next( l, unit, left ) : 0;
    IrGuard  out   = {};
    if ( Lowerer_kind( l, unit, node ) == NODE_NAME )
    {
        bool isLabel = Lowerer_info( l, unit, node )->role == ROLE_LABEL;
        out.kind  = isLabel ? IR_GUARD_CONSTANT : IR_GUARD_BOOL;
        out.value = isLabel && Lowerer_is( l, unit, node, "true" ) ? 1 : 0;
        out.a     = isLabel ? 0 : Lowerer_controllerInput( l, c, unit, node );
    }
    else if ( Lowerer_kind( l, unit, node ) == NODE_UNARY )
    {
        out.kind = IR_GUARD_NOT;
        if ( !tryLowerGuard( l, c, unit, left, &out.a ) ) return false;
    }
    else if ( Lowerer_is( l, unit, node, "and" ) || Lowerer_is( l, unit, node, "or" ) )
    {
        out.kind = Lowerer_is( l, unit, node, "and" ) ? IR_GUARD_AND : IR_GUARD_OR;
        if ( !tryLowerGuard( l, c, unit, left, &out.a ) || !tryLowerGuard( l, c, unit, right, &out.b ) ) return false;
    }
    else
    {
        out.kind = IR_GUARD_COMPARE;
        switch ( l->model->units[ unit ].tokens.data[ Lowerer_node( l, unit, node )->token ].kind )
        {
        case TOK_LANGLE:       out.op = IR_LESS;          break;
        case TOK_RANGLE:       out.op = IR_GREATER;       break;
        case TOK_LANGLE_EQUAL: out.op = IR_LESS_EQUAL;    break;
        case TOK_RANGLE_EQUAL: out.op = IR_GREATER_EQUAL; break;
        case TOK_EQUAL_EQUAL:  out.op = IR_EQUAL;         break;
        default:               out.op = IR_NOT_EQUAL;     break;
        }
        if ( Lowerer_info( l, unit, left )->role != ROLE_PORT )  // the input goes first
        {
            uint32_t constant = left;
            left   = right;
            right  = constant;
            out.op = Comparison_flip( out.op );
        }
        out.a = Lowerer_controllerInput( l, c, unit, left );
        if ( Lowerer_info( l, unit, right )->role == ROLE_PORT )       out.b     = Lowerer_controllerInput( l, c, unit, right );
        else if ( Lowerer_info( l, unit, right )->role == ROLE_LABEL ) out.value = Lowerer_is( l, unit, right, "true" ) ? 1 : 0;
        else if ( !Lowerer_scalar( l, unit, right, &out.value ) )      return Lowerer_failStatic( l, unit, right, "a guard's number" );
    }
    *index = ir->guardCount;
    ir->guards[ ir->guardCount++ ] = out;
    return true;
}

static bool tryLowerFsm( Lowerer *l, uint32_t symbol, IrController *c )
{
    const Model  *m     = l->model;
    const Symbol *s     = &m->symbols[ symbol ];
    IrModel      *ir    = l->ir;
    uint32_t      unit  = s->unit;
    uint32_t      block = Model_findFsmBlock( m, symbol, "states" );
    uint32_t      start = Model_findState( m, symbol, Lowerer_at( l, unit, Model_propertyValue( m, unit, Model_findProperty( m, symbol, "initial" ) ) ) );
    c->firstState = ir->stateCount;
    for ( uint32_t state = Lowerer_child( l, unit, block ) ; state != 0 ; state = Lowerer_next( l, unit, state ) )
    {
        uint32_t name = Lowerer_child( l, unit, state );
        uint32_t body = Lowerer_next( l, unit, name );
        IrState *out  = &ir->states[ ir->stateCount++ ];
        if ( state == start ) c->initial = c->stateCount;
        c->stateCount++;
        out->name            = Lowerer_text( l, unit, Lowerer_node( l, unit, name )->token, &out->length );
        out->firstTransition = ir->transitionCount;
        out->firstValue      = ir->controllerValueCount;

        for ( uint32_t i = 0 ; i < c->outputCount ; i++ )        // in the outputs' order, whatever the state's
        {
            for ( uint32_t e = Lowerer_child( l, unit, body ) ; e != 0 ; e = Lowerer_next( l, unit, e ) )
            {
                if ( Lowerer_kind( l, unit, e ) != NODE_DECLARATION || !Lowerer_is( l, unit, Lowerer_child( l, unit, e ), ir->controllerOutputs[ c->firstOutput + i ].name ) ) continue;
                uint32_t node  = Model_propertyValue( m, unit, e );
                double   value = 0;
                if ( Lowerer_info( l, unit, node )->role == ROLE_LABEL ) value = Lowerer_is( l, unit, node, "true" ) ? 1 : 0;
                else if ( !Lowerer_scalar( l, unit, node, &value ) ) return Lowerer_failStatic( l, unit, node, "an fsm's output" );
                ir->controllerValues[ ir->controllerValueCount++ ] = value;
            }
        }
        for ( uint32_t e = Lowerer_child( l, unit, body ) ; e != 0 ; e = Lowerer_next( l, unit, e ) )
        {
            if ( Lowerer_kind( l, unit, e ) != NODE_WHEN ) continue;
            uint32_t      guard  = Lowerer_child( l, unit, e );
            uint32_t      wanted = Model_findState( m, symbol, Lowerer_at( l, unit, Lowerer_next( l, unit, guard ) ) );
            IrTransition *t      = &ir->transitions[ ir->transitionCount++ ];
            t->text = Lowerer_span( l, unit, guard, &t->length );
            for ( uint32_t p = Lowerer_child( l, unit, block ) ; p != wanted ; p = Lowerer_next( l, unit, p ) ) t->target++;
            if ( !tryLowerGuard( l, c, unit, guard, &t->guard ) ) return false;
        }
        out->transitionCount = ir->transitionCount - out->firstTransition;
    }
    return true;
}

static bool tryLowerShiftLogic( Lowerer *l, uint32_t symbol, IrController *c )
{
    const Model  *m    = l->model;
    const Symbol *s    = &m->symbols[ symbol ];
    uint32_t      up   = Model_propertyValue( m, s->unit, Model_findProperty( m, symbol, "up" ) );
    uint32_t      down = Model_propertyValue( m, s->unit, Model_findProperty( m, symbol, "down" ) );
    c->thresholds = Lowerer_value( l, s->unit, up )->rows;
    c->up         = (double *)Lowerer_allocate( c->thresholds, sizeof( double ) );
    c->down       = (double *)Lowerer_allocate( c->thresholds, sizeof( double ) );
    if ( !Lowerer_list( l, s->unit, up, 1.0, c->up, c->thresholds ) )     return Lowerer_failStatic( l, s->unit, up, "up" );
    if ( !Lowerer_list( l, s->unit, down, 1.0, c->down, c->thresholds ) ) return Lowerer_failStatic( l, s->unit, down, "down" );
    return true;
}

// A pid's gains and limits, in SI: a gain is in the bases of its ports (D79).
static bool tryLowerPid( Lowerer *l, uint32_t symbol, IrController *c )
{
    const Model  *m       = l->model;
    const Symbol *s       = &m->symbols[ symbol ];
    uint32_t      in      = s->type->ports[0].node;
    uint32_t      out     = s->type->ports[2].node;
    double        factor  = ( out != 0 ? Lowerer_value( l, s->unit, out )->factor : 1.0 ) / ( in != 0 ? Lowerer_value( l, s->unit, in )->factor : 1.0 );
    const char   *names[] = { "kp", "ki", "kd" };
    double       *gains[] = { &c->kp, &c->ki, &c->kd };
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        uint32_t node = Model_propertyValue( m, s->unit, Model_findProperty( m, symbol, names[i] ) );
        if ( !Lowerer_scalar( l, s->unit, node, gains[i] ) ) return Lowerer_failStatic( l, s->unit, node, names[i] );
        *gains[i] *= factor;
    }
    uint32_t limits = Model_findProperty( m, symbol, "limits" );
    if ( limits == 0 ) return true;
    c->limited = true;
    uint32_t node = Lowerer_child( l, s->unit, Model_propertyValue( m, s->unit, limits ) );
    for ( uint32_t i = 0 ; i < 2 ; i++, node = Lowerer_next( l, s->unit, node ) )
    {
        if ( !Lowerer_scalar( l, s->unit, node, &c->limits[i] ) ) return Lowerer_failStatic( l, s->unit, node, "limits" );
    }
    return true;
}

// What the controllers do, once their inputs' signals are known.
static bool tryLowerControllers( Lowerer *l )
{
    const Model *m           = l->model;
    IrModel     *ir          = l->ir;
    uint32_t     states      = 0;
    uint32_t     transitions = 0;
    uint32_t     values      = 0;
    uint32_t     guards      = 0;
    for ( uint32_t u = 0 ; u < m->unitCount ; u++ )
    {
        for ( uint32_t i = 0 ; i < m->units[u].ast.count ; i++ )
        {
            states      += Lowerer_kind( l, u, i ) == NODE_SCOPE && Lowerer_info( l, u, i )->role == ROLE_STATE ? 1 : 0;
            transitions += Lowerer_kind( l, u, i ) == NODE_WHEN ? 1 : 0;
            values      += Lowerer_info( l, u, i )->role == ROLE_SETTING ? 1 : 0;
            guards      += Lowerer_value( l, u, i )->type == TYPE_BOOL ? 1 : 0;      // every part of a guard is one, and some others
        }
    }
    ir->states           = (IrState *)Lowerer_allocate( states, sizeof( IrState ) );
    ir->transitions      = (IrTransition *)Lowerer_allocate( transitions, sizeof( IrTransition ) );
    ir->controllerValues = (double *)Lowerer_allocate( values, sizeof( double ) );
    ir->guards           = (IrGuard *)Lowerer_allocate( guards, sizeof( IrGuard ) );

    for ( uint32_t s = 1 ; s < m->symbolCount ; s++ )
    {
        if ( l->controllerOf[s] == 0 ) continue;
        IrController *c  = &ir->controllers[ l->controllerOf[s] - 1 ];
        bool          ok = c->kind == IR_CONTROLLER_FSM ? tryLowerFsm( l, s, c ) : c->kind == IR_CONTROLLER_PID ? tryLowerPid( l, s, c )
                                                                                                                 : tryLowerShiftLogic( l, s, c );
        if ( !ok ) return false;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Drivers and the simulation
//////////////////////////////////////////////////////////////////////////////

// `device.cmd <- source;` (D230): the label `true` or `false`, which is the
// constant 1 or 0, or a dimensionless signal.
static bool tryLowerCommand( Lowerer *l, uint32_t unit, const Symbol *s, const PortInfo *port, uint32_t source, uint32_t *signal )
{
    uint32_t at = Lowerer_at( l, unit, source );
    if ( Lowerer_info( l, unit, source )->role == ROLE_LABEL )
    {
        *signal = Lowerer_addSignal( l, IR_SIGNAL_CONSTANT, TYPE_SCALAR, Dimension_none() );
        l->ir->signals[ *signal ].value[0] = Lowerer_is( l, unit, source, "true" ) ? 1 : 0;
        return true;
    }
    double value;
    if ( Lowerer_scalar( l, unit, source, &value ) && !( value >= 0 && value <= 1 ) )
    {
        return Lowerer_failAt( l, unit, at, "'%.*s.%s' takes a command from 0 to 1, and this is always %.6g (§3.8, D230)", (int)s->length, s->name,
                               port->name, value );
    }
    if ( !tryLowerSource( l, unit, source, signal ) ) return false;
    Lowerer_requireDefined( l, *signal );
    return true;
}

// The ratio of one `label: ratio;` of transmission `s`.
static bool tryLowerRatio( Lowerer *l, const Symbol *s, uint32_t entry, double *value )
{
    uint32_t ratio = Lowerer_child( l, s->unit, Lowerer_next( l, s->unit, Lowerer_child( l, s->unit, entry ) ) );
    if ( !Lowerer_scalar( l, s->unit, ratio, value ) ) return Lowerer_failStatic( l, s->unit, ratio, "ratio" );
    if ( *value != 0 ) return true;
    return Lowerer_failAt( l, s->unit, Lowerer_at( l, s->unit, ratio ), "a gear's ratio must not be 0; 'N' is the gear that "
                           "disconnects input and output (§4.5, D59)" );
}

// The value bound to signal input `port` of component `s`, whose driver's source this is.
static bool tryLowerInputSource( Lowerer *l, uint32_t unit, const Symbol *s, const PortInfo *port, uint32_t source, uint32_t *signal )
{
    if ( port->kind == PORT_COMMAND ) return tryLowerCommand( l, unit, s, port, source, signal );
    if ( port->kind == PORT_BOOL && Lowerer_info( l, unit, source )->role == ROLE_LABEL )
    {
        *signal = Lowerer_addSignal( l, IR_SIGNAL_CONSTANT, TYPE_BOOL, Dimension_none() );
        l->ir->signals[ *signal ].value[0] = Lowerer_is( l, unit, source, "true" ) ? 1 : 0;
    }
    else if ( !tryLowerSource( l, unit, source, signal ) ) return false;
    Lowerer_requireDefined( l, *signal );
    return true;
}

static void Lowerer_setInput( Lowerer *l, const IrController *c, const PortInfo *port, uint32_t signal )
{
    for ( uint32_t i = 0 ; i < c->inputCount ; i++ )
    {
        IrControllerPort *input = &l->ir->controllerInputs[ c->firstInput + i ];
        if ( input->name == port->name ) input->signal = signal;
    }
}

// A continuous pid, once: its two inputs' signals, and then its output, which
// follows them at once (D70).
static bool tryLowerContinuous( Lowerer *l, uint32_t symbol, uint32_t unit, uint32_t token )
{
    const Symbol     *s   = &l->model->symbols[ symbol ];
    IrController     *c   = &l->ir->controllers[ l->controllerOf[ symbol ] - 1 ];
    IrControllerPort *out = &l->ir->controllerOutputs[ c->firstOutput ];
    if ( out->signal != 0 ) return true;
    if ( !Lowerer_enter( l, symbol, unit, token ) ) return false;

    uint32_t inputs[2];
    for ( uint32_t i = 0 ; i < 2 ; i++ )
    {
        const PortInfo *port = &s->type->ports[i];
        uint32_t        driver;
        uint32_t        statement = Model_findDriver( l->model, symbol, port, &driver );
        uint32_t        source    = Lowerer_next( l, driver, Lowerer_child( l, driver, statement ) );
        if ( !tryLowerInputSource( l, driver, s, port, source, &inputs[i] ) ) return false;
        Lowerer_setInput( l, c, port, inputs[i] );
    }
    uint32_t  basis = s->type->ports[2].node;
    Dimension dimension = basis != 0 ? Lowerer_value( l, s->unit, basis )->dimension : Dimension_none();
    out->signal = Lowerer_addSignal( l, IR_SIGNAL_CONTINUOUS, TYPE_SCALAR, dimension );
    IrSignal *signal = &l->ir->signals[ out->signal ];
    signal->a      = inputs[0];
    signal->b      = inputs[1];
    signal->output = c->firstOutput;
    l->lowering[ symbol ] = false;
    return true;
}

// `fsm.input <- source;`, `shift_logic.speed <- source;` or `pid.setpoint <- source;`.
static bool tryLowerControllerInput( Lowerer *l, uint32_t unit, uint32_t component, const PortInfo *port, uint32_t source )
{
    const IrController *c = &l->ir->controllers[ l->controllerOf[ component ] - 1 ];
    if ( c->period == 0 ) return tryLowerContinuous( l, component, unit, Lowerer_at( l, unit, source ) );
    uint32_t signal;
    if ( !tryLowerInputSource( l, unit, &l->model->symbols[ component ], port, source, &signal ) ) return false;
    Lowerer_setInput( l, c, port, signal );
    return true;
}

// `component.port <- source;`: a controller's input, an engine's throttle, a
// friction device's command, or a transmission's gear: the one that it is
// held in, or a shift_logic's (D59, D81). The types stage has checked the labels.
static bool tryLowerPortDriver( Lowerer *l, uint32_t unit, uint32_t component, const PortInfo *port, uint32_t source )
{
    const Symbol *s  = &l->model->symbols[ component ];
    uint32_t      at = Lowerer_at( l, unit, source );
    if ( port->kind == PORT_GEAR )
    {
        IrGear *gear = l->ir->gears;
        while ( gear->name != s->name ) gear++;                  // names are views, so one component's is its own

        const ValueInfo *v = Lowerer_value( l, unit, source );
        if ( v->type == TYPE_GEAR )
        {
            gear->ratioCount = v->rows;
            gear->ratios     = (double *)Lowerer_allocate( gear->ratioCount, sizeof( double ) );
            for ( uint32_t g = 0 ; g < gear->ratioCount ; g++ )
            {
                if ( !tryLowerRatio( l, s, Model_findGear( l->model, component, g + 1 ), &gear->ratios[g] ) ) return false;
            }
            return tryLowerSignal( l, unit, source, &gear->signal );
        }

        uint32_t token = Lowerer_node( l, unit, source )->token;
        uint32_t entry = Model_findRatio( l->model, component, unit, token );
        if ( entry == 0 ) return Lowerer_failAt( l, unit, at, "not implemented yet: neutral, 'N', in the IR" );
        gear->label      = Lowerer_text( l, unit, token, &gear->labelLength );
        gear->ratioCount = 1;
        gear->ratios     = (double *)Lowerer_allocate( 1, sizeof( double ) );
        return tryLowerRatio( l, s, entry, gear->ratios );
    }
    if ( Lowerer_isController( s ) ) return tryLowerControllerInput( l, unit, component, port, source );

    if ( port->kind == PORT_COMMAND )
    {
        uint32_t signal;
        if ( !tryLowerCommand( l, unit, s, port, source, &signal ) ) return false;
        for ( uint32_t i = 0 ; i < l->ir->brakeCount ; i++ )     // names are views here too
        {
            if ( l->ir->brakes[i].name == s->name ) l->ir->brakes[i].cmd = signal;
        }
        for ( uint32_t i = 0 ; i < l->ir->clutchCount ; i++ )
        {
            if ( l->ir->clutches[i].name == s->name ) l->ir->clutches[i].cmd = signal;
        }
        return true;
    }

    if ( port->kind == PORT_VECTOR )
    {
        IrForce *load = l->ir->forces;
        while ( load->name != s->name ) load++;
        uint32_t vector;
        if ( !tryLowerInputSource( l, unit, s, port, source, &vector ) ) return false;
        *( strcmp( port->name, "force" ) == 0 ? &load->force : &load->torque ) = vector;
        return true;
    }

    IrEngine *engine = l->ir->engines;                           // a component's only other signal input is an engine's throttle
    while ( engine->name != s->name ) engine++;
    uint32_t signal;
    if ( !tryLowerSource( l, unit, source, &signal ) ) return false;
    Lowerer_requireDefined( l, signal );
    engine->throttle = signal;
    return true;
}

static bool tryLowerDriver( Lowerer *l, uint32_t unit, uint32_t statement )
{
    uint32_t target = Lowerer_child( l, unit, statement );
    uint32_t source = Lowerer_next( l, unit, target );

    uint32_t        component = 0;
    const PortInfo *port      = Model_findPort( l->model, unit, target, &component );
    if ( port != NULL ) return tryLowerPortDriver( l, unit, component, port, source );
    if ( Lowerer_kind( l, unit, target ) == NODE_NAME )          // an open signal: whether or not anything reads it
    {
        return tryLowerBound( l, Lowerer_info( l, unit, target )->symbol, unit, Lowerer_at( l, unit, target ) );
    }

    uint32_t inner  = Lowerer_child( l, unit, target );
    uint32_t level  = Lowerer_next( l, unit, inner );
    uint32_t name   = Lowerer_child( l, unit, inner );
    uint32_t dof    = Lowerer_next( l, unit, name );
    uint32_t at     = Lowerer_at( l, unit, statement );

    const Symbol *s     = Lowerer_referent( l, unit, name );
    uint32_t      index = s != NULL ? l->jointOf[ s - l->model->symbols ] : 0;
    if ( index == 0 ) return Lowerer_failAt( l, unit, at, "not implemented yet: this driver in the IR" );

    const IrJoint *joint = &l->ir->joints[ index - 1 ];
    uint32_t       length;
    const char    *text  = Lowerer_text( l, unit, Lowerer_node( l, unit, dof )->token, &length );
    const DofInfo *d     = ElementInfo_findDof( joint->type, text, length );
    IrDriver       out   = {};
    out.joint = index - 1;
    out.dof   = (uint32_t)( d - joint->type->dofs );
    if ( !Lowerer_level( l, unit, level, &out.level ) ) out.level = IR_LEVEL_EFFORT;   // .force or .torque, checked by the types stage

    if ( !tryLowerSource( l, unit, source, &out.signal ) ) return false;
    Lowerer_requireDefined( l, out.signal );
    l->ir->drivers[ l->ir->driverCount++ ] = out;
    return true;
}

static bool tryLowerDrivers( Lowerer *l )
{
    const Model *m     = l->model;
    uint32_t     count = 0;
    for ( uint32_t u = 0 ; u < m->unitCount ; u++ )
    {
        for ( uint32_t i = 0 ; i < m->units[u].ast.count ; i++ ) count += m->units[u].ast.nodes[i].kind == NODE_DRIVE ? 1 : 0;
    }
    l->ir->drivers = (IrDriver *)Lowerer_allocate( count, sizeof( IrDriver ) );
    for ( uint32_t u = 0 ; u < m->unitCount ; u++ )
    {
        for ( uint32_t i = 0 ; i < m->units[u].ast.count ; i++ )
        {
            if ( m->units[u].ast.nodes[i].kind == NODE_DRIVE && !tryLowerDriver( l, u, i ) ) return false;
        }
    }
    return true;
}

// One entry of `outputs`: a value, or a component's signal input, which
// records the value bound to it.
static bool tryLowerOutput( Lowerer *l, uint32_t unit, uint32_t path, uint32_t *signal )
{
    uint32_t        component = 0;
    const PortInfo *port      = Model_findPort( l->model, unit, path, &component );
    if ( port == NULL || !PortInfo_isInput( port ) ) return tryLowerSignal( l, unit, path, signal );

    uint32_t driver;
    uint32_t statement = Model_findDriver( l->model, component, port, &driver );
    if ( statement == 0 )                                        // the one of a load's two that nothing binds, which is zero (D242)
    {
        *signal = Lowerer_addSignal( l, IR_SIGNAL_CONSTANT, TYPE_VECTOR, Lowerer_value( l, unit, path )->dimension );
        return true;
    }
    uint32_t source    = Lowerer_next( l, driver, Lowerer_child( l, driver, statement ) );
    if ( port->kind == PORT_GEAR && Lowerer_value( l, driver, source )->type != TYPE_GEAR )
    {
        return Lowerer_failAt( l, unit, Lowerer_at( l, unit, path ), "not implemented yet: recording a gear that is held for the whole run" );
    }
    return tryLowerInputSource( l, driver, &l->model->symbols[ component ], port, source, signal );
}

static bool tryLowerOutputs( Lowerer *l, uint32_t unit, uint32_t block )
{
    IrModel *ir    = l->ir;
    uint32_t count = 0;
    for ( uint32_t s = Lowerer_child( l, unit, block ) ; s != 0 ; s = Lowerer_next( l, unit, s ) )
    {
        count += Lowerer_kind( l, unit, s ) == NODE_REFERENCE ? 1 : 0;
    }
    ir->outputs = (IrOutput *)Lowerer_allocate( count, sizeof( IrOutput ) );

    for ( uint32_t s = Lowerer_child( l, unit, block ) ; s != 0 ; s = Lowerer_next( l, unit, s ) )
    {
        if ( Lowerer_kind( l, unit, s ) == NODE_REFERENCE )
        {
            uint32_t  path = Lowerer_child( l, unit, s );
            IrOutput *out  = &ir->outputs[ ir->outputCount ];
            out->name = Lowerer_span( l, unit, path, &out->length );
            if ( !tryLowerOutput( l, unit, path, &out->signal ) ) return false;
            ir->outputCount++;
            continue;
        }
        if ( Lowerer_kind( l, unit, s ) != NODE_DECLARATION || Lowerer_info( l, unit, s )->role != ROLE_PROPERTY ) continue;

        uint32_t key   = Lowerer_child( l, unit, s );
        uint32_t value = Lowerer_child( l, unit, Lowerer_next( l, unit, key ) );
        if ( !Lowerer_keyIs( l, unit, key, "update" ) ) continue;
        double x;
        if ( !Lowerer_scalar( l, unit, value, &x ) ) return Lowerer_failStatic( l, unit, value, "update" );
        Dimension d    = Lowerer_value( l, unit, value )->dimension;
        Dimension rate = Dimension_make( 0, 0, -1, 0 );
        ir->outputPeriod = Dimension_equal( &d, &rate ) ? 1.0 / x : x;     // a rate or a period (D77)
    }
    return true;
}

static bool tryLowerSimulation( Lowerer *l )
{
    const Model *m = l->model;
    if ( m->simulationNode == 0 ) return true;

    uint32_t unit  = m->simulationUnit;
    uint32_t block = Lowerer_child( l, unit, m->simulationNode );
    for ( uint32_t s = Lowerer_child( l, unit, block ) ; s != 0 ; s = Lowerer_next( l, unit, s ) )
    {
        NodeKind kind = Lowerer_kind( l, unit, s );
        if ( kind == NODE_DECLARATION && Lowerer_info( l, unit, s )->role == ROLE_PROPERTY )
        {
            uint32_t key = Lowerer_child( l, unit, s );
            if ( !Lowerer_keyIs( l, unit, key, "horizon" ) ) continue;
            uint32_t value = Lowerer_child( l, unit, Lowerer_next( l, unit, key ) );
            if ( !Lowerer_scalar( l, unit, value, &l->ir->horizon ) ) return Lowerer_failStatic( l, unit, value, "horizon" );
            continue;
        }
        if ( kind != NODE_SCOPE ) continue;

        uint32_t name  = Lowerer_child( l, unit, s );
        uint32_t inner = Lowerer_next( l, unit, name );
        if ( Lowerer_is( l, unit, name, "outputs" ) )
        {
            if ( !tryLowerOutputs( l, unit, inner ) ) return false;
        }
        // `signals` are lowered where they are used; `controls` and `drivers` with the system's.
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Public API
//////////////////////////////////////////////////////////////////////////////

static uint32_t Lowerer_countDrives( const Model *m )
{
    uint32_t count = 0;
    for ( uint32_t u = 0 ; u < m->unitCount ; u++ )
    {
        for ( uint32_t i = 0 ; i < m->units[u].ast.count ; i++ ) count += m->units[u].ast.nodes[i].kind == NODE_DRIVE ? 1 : 0;
    }
    return count;
}

bool tryLowerModel( const Model *model, IrModel *ir, LoadError *error )
{
    memset( ir, 0, sizeof( *ir ) );
    if ( model->rootSystem == 0 )
    {
        error->unit = 0;
        error->line = 1;
        error->col  = 1;
        snprintf( error->message, sizeof( error->message ), "the IR is lowered from a runnable model, with one system at the top "
                                                            "level; this is a library text (D139)" );
        return false;
    }

    Lowerer l = {};
    l.model          = model;
    l.error          = error;
    l.ir             = ir;
    l.bodyOf         = (uint32_t *)Lowerer_allocate( model->symbolCount, sizeof( uint32_t ) );
    l.jointOf        = (uint32_t *)Lowerer_allocate( model->symbolCount, sizeof( uint32_t ) );
    l.signalOf       = (uint32_t *)Lowerer_allocate( model->symbolCount, sizeof( uint32_t ) );
    l.controllerOf   = (uint32_t *)Lowerer_allocate( model->symbolCount, sizeof( uint32_t ) );
    l.lowering       = (bool *)Lowerer_allocate( model->symbolCount, sizeof( bool ) );
    l.signalCapacity = 16;
    ir->signals      = (IrSignal *)Lowerer_allocate( l.signalCapacity, sizeof( IrSignal ) );
    ir->signalCount  = 1;                                        // signals[0] is no signal
    // A torque converter uses up to three maps, any other element at most one, and so does a driver. An
    // output may read a driven input again.
    ir->maps         = (IrMap *)Lowerer_allocate( 3 * model->symbolCount + 2 * Lowerer_countDrives( model ), sizeof( IrMap ) );

    bool ok = tryLowerSystems( &l )
           && tryLowerGravity( &l )
           && tryLowerBodies( &l )
           && tryLowerLinks( &l )
           && tryLowerDriveline( &l );
    if ( ok ) Lowerer_addInputs( &l );
    ok = ok && tryAddControllers( &l ) && tryLowerDrivers( &l ) && tryLowerControllers( &l ) && tryLowerSimulation( &l );

    free( l.bodyOf );
    free( l.jointOf );
    free( l.signalOf );
    free( l.controllerOf );
    free( l.lowering );
    free( l.flanges );
    if ( ok ) Lowerer_addTireMasses( &l );
    if ( !ok ) IrModel_free( ir );
    return ok;
}

void IrModel_free( IrModel *ir )
{
    free( ir->systems );
    free( ir->bodies );
    free( ir->joints );
    free( ir->forces );
    free( ir->brakes );
    free( ir->tires );
    free( ir->basicTires );
    free( ir->surfaces );
    free( ir->clutches );
    for ( uint32_t i = 0 ; i < ir->mapCount ; i++ )
    {
        free( ir->maps[i].grids[0] );
        free( ir->maps[i].grids[1] );
        free( ir->maps[i].values );
    }
    free( ir->maps );
    free( ir->rotors );
    free( ir->ties );
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ ) free( ir->gears[i].ratios );
    free( ir->gears );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        free( ir->controllers[i].up );
        free( ir->controllers[i].down );
    }
    free( ir->controllers );
    free( ir->controllerInputs );
    free( ir->controllerOutputs );
    free( ir->states );
    free( ir->transitions );
    free( ir->guards );
    free( ir->controllerValues );
    free( ir->differentials );
    free( ir->converters );
    free( ir->engines );
    free( ir->inputs );
    free( ir->signals );
    free( ir->drivers );
    free( ir->outputs );
    memset( ir, 0, sizeof( *ir ) );
}

const char *IrJointKind_name( IrJointKind kind )
{
    switch ( kind )
    {
    case IR_JOINT_LOCK:      return "lock";
    case IR_JOINT_REVOLUTE:  return "revolute";
    case IR_JOINT_PRISMATIC: return "prismatic";
    case IR_JOINT_SPHERICAL: return "spherical";
    case IR_JOINT_UNIVERSAL: return "universal";
    case IR_JOINT_DISTANCE:  return "distance";
    case IR_JOINT_PLANAR:    return "planar";
    default:                 return "?";
    }
}

const char *IrForceKind_name( IrForceKind kind )
{
    switch ( kind )
    {
    case IR_FORCE_TSDA:    return "TSDA";
    case IR_FORCE_BUSHING: return "bushing";
    case IR_FORCE_LOAD:    return "load";
    default:               return "?";
    }
}

//////////////////////////////////////////////////////////////////////////////
// The dump
//////////////////////////////////////////////////////////////////////////////

static void Ir_append( char *buffer, uint32_t size, uint32_t *used, const char *format, ... )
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

// The shortest spelling that reads back as the same double, and 0 for -0.
// The search starts at the integer part's digits, so 10 prints as "10", not "1e+01".
static void Ir_number( double x, char *text, uint32_t size )
{
    if ( x == 0.0 )
    {
        snprintf( text, size, "0" );
        return;
    }
    int digits = fabs( x ) >= 1.0 ? (int)floor( log10( fabs( x ) ) ) + 1 : 1;
    for ( int precision = digits < 17 ? digits : 17 ; precision <= 17 ; precision++ )
    {
        snprintf( text, size, "%.*g", precision, x );
        if ( strtod( text, NULL ) == x ) return;
    }
}

void Ir_formatNumber( double x, char *text, uint32_t size )
{
    Ir_number( x, text, size );
}

static void Ir_appendNumber( char *buffer, uint32_t size, uint32_t *used, double x )
{
    char text[32];
    Ir_number( x, text, sizeof( text ) );
    Ir_append( buffer, size, used, "%s", text );
}

static void Ir_appendTriple( char *buffer, uint32_t size, uint32_t *used, const double v[3] )
{
    Ir_append( buffer, size, used, "(" );
    for ( uint32_t i = 0 ; i < 3 ; i++ )
    {
        if ( i > 0 ) Ir_append( buffer, size, used, " " );
        Ir_appendNumber( buffer, size, used, v[i] );
    }
    Ir_append( buffer, size, used, ")" );
}

static void Ir_appendFrame( char *buffer, uint32_t size, uint32_t *used, const IrFrame *f )
{
    Ir_append( buffer, size, used, "origin " );
    Ir_appendTriple( buffer, size, used, f->origin );
    Ir_append( buffer, size, used, " x " );
    Ir_appendTriple( buffer, size, used, f->axis[0] );
    Ir_append( buffer, size, used, " y " );
    Ir_appendTriple( buffer, size, used, f->axis[1] );
    Ir_append( buffer, size, used, " z " );
    Ir_appendTriple( buffer, size, used, f->axis[2] );
}

static void Ir_appendSpatial( char *buffer, uint32_t size, uint32_t *used, const double v[6] )
{
    Ir_appendTriple( buffer, size, used, v );
    Ir_append( buffer, size, used, " ; " );
    Ir_appendTriple( buffer, size, used, v + 3 );
}

static const char *IrLevel_name( IrLevel level, bool rotational )
{
    switch ( level )
    {
    case IR_LEVEL_POS: return "pos";
    case IR_LEVEL_VEL: return "vel";
    case IR_LEVEL_ACC: return "acc";
    default:           return rotational ? "torque" : "force";
    }
}

static const char *BinaryOp_spelling( BinaryOp op )
{
    switch ( op )
    {
    case OP_ADD:      return "+";
    case OP_SUBTRACT: return "-";
    case OP_MULTIPLY: return "*";
    case OP_DIVIDE:   return "/";
    case OP_MOD:      return "mod";
    case OP_DOT:      return "\\.";
    case OP_CROSS:    return "\\x";
    default:          return "?";
    }
}

static void Ir_appendSignal( const IrModel *ir, uint32_t index, char *buffer, uint32_t size, uint32_t *used )
{
    const IrSignal *s = &ir->signals[ index ];
    Ir_append( buffer, size, used, "signal %u", index );
    if ( s->name != NULL ) Ir_append( buffer, size, used, " %.*s", (int)s->length, s->name );
    Ir_append( buffer, size, used, " = " );

    switch ( s->kind )
    {
    case IR_SIGNAL_CONSTANT:
        if ( s->type != TYPE_POINT && s->type != TYPE_VECTOR ) Ir_appendNumber( buffer, size, used, s->value[0] );
        else                          Ir_appendTriple( buffer, size, used, s->value );
        break;

    case IR_SIGNAL_TIME:
        Ir_append( buffer, size, used, "time" );
        break;

    case IR_SIGNAL_POINT:
    {
        const IrBody *body = &ir->bodies[ s->body ];
        Ir_append( buffer, size, used, "%.*s ", (int)body->length, body->name );
        Ir_appendTriple( buffer, size, used, s->point );
        Ir_append( buffer, size, used, ".%s in %.*s", IrLevel_name( s->level, false ),
                   (int)ir->systems[ s->system ].length, ir->systems[ s->system ].name );
        break;
    }

    case IR_SIGNAL_DOF:
    {
        const IrJoint *joint = &ir->joints[ s->joint ];
        const DofInfo *dof   = &joint->type->dofs[ s->dof ];
        Ir_append( buffer, size, used, "%.*s.%s.%s", (int)joint->length, joint->name, dof->name, IrLevel_name( s->level, dof->rotational ) );
        break;
    }

    case IR_SIGNAL_INPUT:
        Ir_append( buffer, size, used, "input" );
        break;

    case IR_SIGNAL_SPIN:
    {
        const IrBody *body = &ir->bodies[ s->body ];
        Ir_append( buffer, size, used, "spin of rotor %u in %.*s", s->rotor, (int)body->length, body->name );
        break;
    }

    case IR_SIGNAL_TIRE:
        Ir_append( buffer, size, used, "%.*s.%s", (int)ir->tires[ s->tire ].length, ir->tires[ s->tire ].name, s->port->name );
        break;

    case IR_SIGNAL_BASIC_TIRE:
        Ir_append( buffer, size, used, "%.*s.%s", (int)ir->basicTires[ s->tire ].length, ir->basicTires[ s->tire ].name, s->port->name );
        break;

    case IR_SIGNAL_JOINT_LOAD:
        Ir_append( buffer, size, used, "%.*s.%s", (int)ir->joints[ s->joint ].length, ir->joints[ s->joint ].name, s->port->name );
        break;

    case IR_SIGNAL_VECTOR:
        Ir_append( buffer, size, used, "[#%u #%u #%u]", s->a, s->b, s->c );
        break;

    case IR_SIGNAL_MAP:
        Ir_append( buffer, size, used, "map %u (#%u)", s->map, s->a );
        break;

    case IR_SIGNAL_COMPONENT:
        Ir_append( buffer, size, used, "#%u.%c", s->a, "xyz"[ s->component ] );
        break;

    case IR_SIGNAL_NEGATE:
        Ir_append( buffer, size, used, "-#%u", s->a );
        break;

    case IR_SIGNAL_BINARY:
        Ir_append( buffer, size, used, "#%u %s #%u", s->a, BinaryOp_spelling( s->op ), s->b );
        break;

    case IR_SIGNAL_CALL:
        if ( s->b != 0 ) Ir_append( buffer, size, used, "%s(#%u, #%u)", s->function, s->a, s->b );
        else             Ir_append( buffer, size, used, "%s(#%u)", s->function, s->a );
        break;

    case IR_SIGNAL_DEFAULT:
        Ir_append( buffer, size, used, "#%u default #%u", s->a, s->b );
        break;

    case IR_SIGNAL_HELD:
    case IR_SIGNAL_CONTINUOUS:
    {
        const IrController *c = ir->controllers;
        while ( s->output >= c->firstOutput + c->outputCount ) c++;
        const IrControllerPort *port = &ir->controllerOutputs[ s->output ];
        Ir_append( buffer, size, used, "%.*s.%.*s ", (int)c->length, c->name, (int)port->length, port->name );
        if ( s->kind == IR_SIGNAL_HELD ) Ir_append( buffer, size, used, "held" );
        else                             Ir_append( buffer, size, used, "continuous(#%u, #%u)", s->a, s->b );
        break;
    }

    default:
        Ir_append( buffer, size, used, "?" );
        break;
    }

    char dimension[ DIMENSION_TEXT_SIZE ];
    Dimension_format( &s->dimension, dimension, sizeof( dimension ) );
    Ir_append( buffer, size, used, " : %s %s%s\n", ValueType_name( s->type ), dimension, s->checked ? " checked" : "" );
}

static void Ir_appendList( char *buffer, uint32_t size, uint32_t *used, const double *values, uint32_t count )
{
    Ir_append( buffer, size, used, "[" );
    for ( uint32_t i = 0 ; i < count ; i++ )
    {
        if ( i > 0 ) Ir_append( buffer, size, used, " " );
        Ir_appendNumber( buffer, size, used, values[i] );
    }
    Ir_append( buffer, size, used, "]" );
}

// A guard, fully parenthesized, with its signals by number and its values in SI.
static void Ir_appendGuard( const IrModel *ir, uint32_t index, char *buffer, uint32_t size, uint32_t *used )
{
    static const char *comparisons[] = { "<", ">", "<=", ">=", "==", "!=" };

    const IrGuard *g = &ir->guards[ index ];
    switch ( g->kind )
    {
    case IR_GUARD_CONSTANT:
        Ir_append( buffer, size, used, g->value != 0 ? "true" : "false" );
        break;

    case IR_GUARD_BOOL:
        Ir_append( buffer, size, used, "#%u", g->a );
        break;

    case IR_GUARD_COMPARE:
        Ir_append( buffer, size, used, "#%u %s ", g->a, comparisons[ g->op ] );
        if ( g->b != 0 ) Ir_append( buffer, size, used, "#%u", g->b );
        else             Ir_appendNumber( buffer, size, used, g->value );
        break;

    case IR_GUARD_NOT:
        Ir_append( buffer, size, used, "not (" );
        Ir_appendGuard( ir, g->a, buffer, size, used );
        Ir_append( buffer, size, used, ")" );
        break;

    case IR_GUARD_AND:
    case IR_GUARD_OR:
        Ir_append( buffer, size, used, "(" );
        Ir_appendGuard( ir, g->a, buffer, size, used );
        Ir_append( buffer, size, used, g->kind == IR_GUARD_AND ? ") and (" : ") or (" );
        Ir_appendGuard( ir, g->b, buffer, size, used );
        Ir_append( buffer, size, used, ")" );
        break;
    }
}

static void Ir_appendControllers( const IrModel *ir, char *buffer, uint32_t size, uint32_t *used )
{
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c      = &ir->controllers[i];
        const IrState      *states = &ir->states[ c->firstState ];
        const char *kind = c->kind == IR_CONTROLLER_FSM ? "fsm" : c->kind == IR_CONTROLLER_PID ? "pid" : "shift_logic";
        Ir_append( buffer, size, used, "%s %.*s ", kind, (int)c->length, c->name );
        if ( c->period == 0 ) Ir_append( buffer, size, used, "continuous" );
        else
        {
            Ir_append( buffer, size, used, "period " );
            Ir_appendNumber( buffer, size, used, c->period );
        }
        for ( uint32_t p = 0 ; p < c->inputCount ; p++ )
        {
            const IrControllerPort *port = &ir->controllerInputs[ c->firstInput + p ];
            Ir_append( buffer, size, used, " %.*s #%u", (int)port->length, port->name, port->signal );
        }
        if ( c->kind == IR_CONTROLLER_SHIFT )
        {
            Ir_append( buffer, size, used, " up " );
            Ir_appendList( buffer, size, used, c->up, c->thresholds );
            Ir_append( buffer, size, used, " down " );
            Ir_appendList( buffer, size, used, c->down, c->thresholds );
            Ir_append( buffer, size, used, "\n" );
            continue;
        }
        if ( c->kind == IR_CONTROLLER_PID )
        {
            Ir_append( buffer, size, used, " kp " );
            Ir_appendNumber( buffer, size, used, c->kp );
            Ir_append( buffer, size, used, " ki " );
            Ir_appendNumber( buffer, size, used, c->ki );
            Ir_append( buffer, size, used, " kd " );
            Ir_appendNumber( buffer, size, used, c->kd );
            if ( c->limited ) Ir_append( buffer, size, used, " limits " );
            if ( c->limited ) Ir_appendList( buffer, size, used, c->limits, 2 );
            Ir_append( buffer, size, used, "\n" );
            continue;
        }
        Ir_append( buffer, size, used, " initial %.*s\n", (int)states[ c->initial ].length, states[ c->initial ].name );

        for ( uint32_t n = 0 ; n < c->stateCount ; n++ )
        {
            const IrState *s = &states[n];
            Ir_append( buffer, size, used, "state %.*s.%.*s", (int)c->length, c->name, (int)s->length, s->name );
            for ( uint32_t p = 0 ; p < c->outputCount ; p++ )
            {
                const IrControllerPort *port = &ir->controllerOutputs[ c->firstOutput + p ];
                Ir_append( buffer, size, used, " %.*s ", (int)port->length, port->name );
                Ir_appendNumber( buffer, size, used, ir->controllerValues[ s->firstValue + p ] );
            }
            Ir_append( buffer, size, used, "\n" );
            for ( uint32_t t = 0 ; t < s->transitionCount ; t++ )
            {
                const IrTransition *transition = &ir->transitions[ s->firstTransition + t ];
                Ir_append( buffer, size, used, "when " );
                Ir_appendGuard( ir, transition->guard, buffer, size, used );
                Ir_append( buffer, size, used, " -> %.*s\n", (int)states[ transition->target ].length, states[ transition->target ].name );
            }
        }
    }
}

static void Ir_appendDriveline( const IrModel *ir, char *buffer, uint32_t size, uint32_t *used )
{
    for ( uint32_t i = 0 ; i < ir->rotorCount ; i++ )
    {
        const IrRotor *r = &ir->rotors[i];
        Ir_append( buffer, size, used, "rotor %u %.*s%s%s axis ", i, (int)r->length, r->name, r->port != NULL ? "." : "", r->port != NULL ? r->port->name : "" );
        Ir_appendTriple( buffer, size, used, r->axis );
        Ir_append( buffer, size, used, " inertia " );
        Ir_appendNumber( buffer, size, used, r->inertia );
        Ir_append( buffer, size, used, "\n" );
    }
    for ( uint32_t i = 0 ; i < ir->tieCount ; i++ )
    {
        const IrBody *b = &ir->bodies[ ir->ties[i].body ];
        Ir_append( buffer, size, used, "tie rotor %u to %.*s\n", ir->ties[i].rotor, (int)b->length, b->name );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        const IrGear *g = &ir->gears[i];
        const IrBody *b = &ir->bodies[ g->body ];
        Ir_append( buffer, size, used, "gear %.*s rotor %u -> %u ", (int)g->length, g->name, g->input, g->output );
        if ( g->signal == 0 )
        {
            Ir_append( buffer, size, used, "in %.*s ratio ", (int)g->labelLength, g->label );
            Ir_appendNumber( buffer, size, used, g->ratios[0] );
        }
        else
        {
            Ir_append( buffer, size, used, "by #%u ratios ", g->signal );
            Ir_appendList( buffer, size, used, g->ratios, g->ratioCount );
        }
        if ( g->capacity > 0 )
        {
            Ir_append( buffer, size, used, " capacity " );
            Ir_appendNumber( buffer, size, used, g->capacity );
        }
        Ir_append( buffer, size, used, " case %.*s\n", (int)b->length, b->name );
    }
    for ( uint32_t i = 0 ; i < ir->differentialCount ; i++ )
    {
        const IrDifferential *d = &ir->differentials[i];
        const IrBody         *b = &ir->bodies[ d->body ];
        Ir_append( buffer, size, used, "differential %.*s rotor %u -> %u, %u ratio ", (int)d->length, d->name, d->input, d->left, d->right );
        Ir_appendNumber( buffer, size, used, d->ratio );
        Ir_append( buffer, size, used, " open case %.*s\n", (int)b->length, b->name );
    }
    for ( uint32_t i = 0 ; i < ir->mapCount ; i++ )
    {
        const IrMap *m = &ir->maps[i];
        Ir_append( buffer, size, used, "map %u %.*s linear %s", i, (int)m->length, m->name, m->extrapolates[0] ? "extrapolate" : "clamp" );
        if ( m->axisCount == 2 && m->extrapolates[1] != m->extrapolates[0] ) Ir_append( buffer, size, used, " %s", m->extrapolates[1] ? "extrapolate" : "clamp" );
        for ( uint32_t a = 0 ; a < m->axisCount ; a++ )
        {
            Ir_append( buffer, size, used, " in [" );
            for ( uint32_t e = 0 ; e < m->counts[a] ; e++ )
            {
                if ( e > 0 ) Ir_append( buffer, size, used, " " );
                Ir_appendNumber( buffer, size, used, m->grids[a][e] );
            }
            Ir_append( buffer, size, used, "]" );
        }
        Ir_append( buffer, size, used, " out [" );
        for ( uint32_t e = 0 ; e < m->counts[0] * m->counts[1] ; e++ )
        {
            if ( e > 0 ) Ir_append( buffer, size, used, e % m->counts[1] == 0 && m->axisCount > 1 ? " ; " : " " );
            Ir_appendNumber( buffer, size, used, m->values[e] );
        }
        Ir_append( buffer, size, used, "]\n" );
    }
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ )
    {
        const IrEngine *e = &ir->engines[i];
        const IrBody   *b = &ir->bodies[ e->body ];
        Ir_append( buffer, size, used, "engine %.*s rotor %u case %.*s torque map %u of %s throttle #%u\n", (int)e->length, e->name, e->rotor,
                   (int)b->length, b->name, e->map, e->speedFirst ? "(spin, throttle)" : "(throttle, spin)", e->throttle );
    }
    for ( uint32_t i = 0 ; i < ir->converterCount ; i++ )
    {
        const IrConverter *c = &ir->converters[i];
        const IrBody      *b = &ir->bodies[ c->body ];
        Ir_append( buffer, size, used, "converter %.*s rotor %u -> %u case %.*s capacity map %u coast map %u torque ratio map %u\n", (int)c->length, c->name,
                   c->pump, c->turbine, (int)b->length, b->name, c->capacity, c->coast, c->torqueRatio );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        const IrClutch *c = &ir->clutches[i];
        Ir_append( buffer, size, used, "clutch %.*s%s rotor %u -> %u capacity ", (int)c->length, c->name, c->isLockup ? ".lockup" : "", c->a, c->b );
        Ir_appendNumber( buffer, size, used, c->capacity );
        Ir_append( buffer, size, used, " cmd #%u\n", c->cmd );
    }
    for ( uint32_t i = 0 ; i < ir->inputCount ; i++ )
    {
        const IrInput *input = &ir->inputs[i];
        Ir_append( buffer, size, used, "input %.*s #%u\n", (int)input->length, input->name, input->signal );
    }
}

uint32_t IrModel_format( const IrModel *ir, char *buffer, uint32_t size )
{
    uint32_t used = 0;
    if ( buffer != NULL && size > 0 ) buffer[0] = '\0';

    for ( uint32_t i = 0 ; i < ir->systemCount ; i++ )
    {
        const IrSystem *s = &ir->systems[i];
        Ir_append( buffer, size, &used, "system %u %.*s axes %s parent %u ", i, (int)s->length, s->name, s->axes, s->parent );
        Ir_appendFrame( buffer, size, &used, &s->pose );
        Ir_append( buffer, size, &used, "\n" );
    }
    Ir_append( buffer, size, &used, "root in FLU x " );
    Ir_appendTriple( buffer, size, &used, ir->rootInFlu[0] );
    Ir_append( buffer, size, &used, " y " );
    Ir_appendTriple( buffer, size, &used, ir->rootInFlu[1] );
    Ir_append( buffer, size, &used, " z " );
    Ir_appendTriple( buffer, size, &used, ir->rootInFlu[2] );
    Ir_append( buffer, size, &used, "\ngravity " );
    Ir_appendTriple( buffer, size, &used, ir->gravity );
    Ir_append( buffer, size, &used, "\n" );

    for ( uint32_t i = 1 ; i < ir->bodyCount ; i++ )
    {
        const IrBody *b = &ir->bodies[i];
        Ir_append( buffer, size, &used, "body %u %.*s system %u mass ", i, (int)b->length, b->name, b->system );
        Ir_appendNumber( buffer, size, &used, b->mass );
        Ir_append( buffer, size, &used, " cg " );
        Ir_appendTriple( buffer, size, &used, b->cg );
        Ir_append( buffer, size, &used, " inertia" );
        for ( uint32_t r = 0 ; r < 3 ; r++ )
        {
            Ir_append( buffer, size, &used, " " );
            Ir_appendTriple( buffer, size, &used, &b->inertia[ 3 * r ] );
        }
        Ir_append( buffer, size, &used, "\n" );
    }

    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
    {
        const IrJoint *j        = &ir->joints[i];
        const IrBody  *base     = &ir->bodies[ j->base ];
        const IrBody  *follower = &ir->bodies[ j->follower ];
        Ir_append( buffer, size, &used, "joint %u %.*s %s %.*s -> %.*s ", i, (int)j->length, j->name, IrJointKind_name( j->kind ),
                   (int)base->length, base->name, (int)follower->length, follower->name );
        Ir_appendFrame( buffer, size, &used, &j->frame );
        if ( j->kind == IR_JOINT_DISTANCE )
        {
            Ir_append( buffer, size, &used, " to " );
            Ir_appendTriple( buffer, size, &used, j->point );
        }
        Ir_append( buffer, size, &used, "\n" );
    }

    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f     = &ir->forces[i];
        const IrBody  *body1 = &ir->bodies[ f->body1 ];
        const IrBody  *body2 = &ir->bodies[ f->body2 ];
        Ir_append( buffer, size, &used, "force %u %.*s %s %.*s -> %.*s ", i, (int)f->length, f->name, IrForceKind_name( f->kind ),
                   (int)body1->length, body1->name, (int)body2->length, body2->name );
        if ( f->kind == IR_FORCE_BUSHING )
        {
            Ir_appendFrame( buffer, size, &used, &f->frame );
            Ir_append( buffer, size, &used, " stiffness " );
            Ir_appendSpatial( buffer, size, &used, f->spring );
            Ir_append( buffer, size, &used, " damping " );
            Ir_appendSpatial( buffer, size, &used, f->damper );
            Ir_append( buffer, size, &used, "\n" );
            continue;
        }
        if ( f->kind == IR_FORCE_LOAD )
        {
            Ir_append( buffer, size, &used, "at " );
            Ir_appendTriple( buffer, size, &used, f->p1 );
            Ir_append( buffer, size, &used, " force #%u torque #%u\n", f->force, f->torque );
            continue;
        }
        Ir_append( buffer, size, &used, "p1 " );
        Ir_appendTriple( buffer, size, &used, f->p1 );
        Ir_append( buffer, size, &used, " p2 " );
        Ir_appendTriple( buffer, size, &used, f->p2 );
        if ( f->hasCurve ) Ir_append( buffer, size, &used, " force map %u", f->curve );
        else
        {
            Ir_append( buffer, size, &used, " rate " );
            Ir_appendNumber( buffer, size, &used, f->rate );
        }
        if ( f->hasDamperCurve ) Ir_append( buffer, size, &used, " damping map %u%s", f->damperCurve, f->lengthFirst ? " length first" : "" );
        else
        {
            Ir_append( buffer, size, &used, " damping " );
            Ir_appendNumber( buffer, size, &used, f->damping );
        }
        if ( !f->hasCurve ) Ir_append( buffer, size, &used, " free " );
        if ( !f->hasCurve ) Ir_appendNumber( buffer, size, &used, f->free );
        Ir_append( buffer, size, &used, "\n" );
    }

    for ( uint32_t i = 0 ; i < ir->surfaceCount ; i++ )
    {
        const IrSurface *s    = &ir->surfaces[i];
        const IrBody    *body = &ir->bodies[ s->body ];
        Ir_append( buffer, size, &used, "surface %u on %.*s point ", i, (int)body->length, body->name );
        Ir_appendTriple( buffer, size, &used, s->point );
        Ir_append( buffer, size, &used, " normal " );
        Ir_appendTriple( buffer, size, &used, s->normal );
        if ( s->hasMap ) Ir_append( buffer, size, &used, " z map %u%s", s->map, s->yFirst ? " y first" : "" );
        Ir_append( buffer, size, &used, " mu " );
        Ir_appendNumber( buffer, size, &used, s->mu );
        Ir_append( buffer, size, &used, "\n" );
    }
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        const IrTire *t     = &ir->tires[i];
        const IrBody *wheel = &ir->bodies[ t->wheel ];
        Ir_append( buffer, size, &used, "tire %u %.*s %.*s -> surface %u center ", i, (int)t->length, t->name, (int)wheel->length, wheel->name, t->surface );
        Ir_appendTriple( buffer, size, &used, t->center );
        Ir_append( buffer, size, &used, " axis " );
        Ir_appendTriple( buffer, size, &used, t->axis );
        const char *const names[9]  = { "pressure", "radius", "width", "belt mass", "spin", "turn", "shear", "", "mu scale" };
        const double      values[9] = { t->pressure, t->radius, t->width, t->beltMass, t->beltSpin, t->beltTurn, t->shear[0], t->shear[1], t->muScale };
        for ( uint32_t k = 0 ; k < 9 ; k++ )
        {
            Ir_append( buffer, size, &used, names[k][0] != '\0' ? " %s " : " ", names[k] );
            Ir_appendNumber( buffer, size, &used, values[k] );
        }
        Ir_append( buffer, size, &used, " stiffness " );
        Ir_appendSpatial( buffer, size, &used, t->spring );
        Ir_append( buffer, size, &used, " damping " );
        Ir_appendSpatial( buffer, size, &used, t->damper );
        if ( t->hasProfile ) Ir_append( buffer, size, &used, " profile map %u", t->profile );
        else                 Ir_append( buffer, size, &used, " profile round" );
        if ( t->hasInsert )  Ir_append( buffer, size, &used, " insert map %u", t->insert );
        Ir_append( buffer, size, &used, "\n" );
    }
    for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ )
    {
        const IrBasicTire *t     = &ir->basicTires[i];
        const IrBody      *wheel = &ir->bodies[ t->wheel ];
        Ir_append( buffer, size, &used, "basic tire %u %.*s %.*s -> surface %u center ", i, (int)t->length, t->name, (int)wheel->length, wheel->name, t->surface );
        Ir_appendTriple( buffer, size, &used, t->center );
        Ir_append( buffer, size, &used, " axis " );
        Ir_appendTriple( buffer, size, &used, t->axis );
        const char *const names[9]  = { "radius", "width", "mass", "spin", "turn", "rated load", "stiffness", "damping", "rolling resistance" };
        const double      values[9] = { t->radius, t->width, t->mass, t->spin, t->turn, t->ratedLoad, t->stiffness, t->damping, t->rollingResistance };
        for ( uint32_t k = 0 ; k < 9 ; k++ )
        {
            Ir_append( buffer, size, &used, " %s ", names[k] );
            Ir_appendNumber( buffer, size, &used, values[k] );
        }
        Ir_append( buffer, size, &used, "\n" );
        for ( uint32_t way = 0 ; way < 2 ; way++ )
        {
            const IrSlipCurve  *s       = way == 0 ? &t->forward : &t->side;
            static const char *const words[7] = { "stiffness", "peak", "sliding", "peak slip", "sliding slip", "trail", "trail slip" };
            const double *const pairs[7] = { s->stiffness, s->peak, s->sliding, s->peakSlip, s->slidingSlip, t->trail, t->trailSlip };
            Ir_append( buffer, size, &used, way == 0 ? "  forward" : "  side" );
            for ( uint32_t k = 0 ; k < ( way == 0 ? 5u : 7u ) ; k++ )
            {
                Ir_append( buffer, size, &used, " %s ", words[k] );
                Ir_appendNumber( buffer, size, &used, pairs[k][0] );
                Ir_append( buffer, size, &used, " " );
                Ir_appendNumber( buffer, size, &used, pairs[k][1] );
            }
            Ir_append( buffer, size, &used, "\n" );
        }
    }
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        const IrBrake *b       = &ir->brakes[i];
        const IrBody  *wheel   = &ir->bodies[ b->wheel ];
        const IrBody  *carrier = &ir->bodies[ b->carrier ];
        Ir_append( buffer, size, &used, "brake %.*s %.*s -> %.*s axis ", (int)b->length, b->name, (int)wheel->length, wheel->name,
                   (int)carrier->length, carrier->name );
        Ir_appendTriple( buffer, size, &used, b->axis );
        Ir_append( buffer, size, &used, " capacity " );
        Ir_appendNumber( buffer, size, &used, b->capacity );
        Ir_append( buffer, size, &used, " cmd #%u\n", b->cmd );
    }

    Ir_appendDriveline( ir, buffer, size, &used );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ ) Ir_appendSignal( ir, i, buffer, size, &used );
    Ir_appendControllers( ir, buffer, size, &used );

    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        const IrDriver *d     = &ir->drivers[i];
        const IrJoint  *joint = &ir->joints[ d->joint ];
        const DofInfo  *dof   = &joint->type->dofs[ d->dof ];
        Ir_append( buffer, size, &used, "driver %.*s.%s.%s <- #%u\n", (int)joint->length, joint->name, dof->name,
                   IrLevel_name( d->level, dof->rotational ), d->signal );
    }
    for ( uint32_t i = 0 ; i < ir->outputCount ; i++ )
    {
        const IrOutput *o = &ir->outputs[i];
        Ir_append( buffer, size, &used, "output %.*s <- #%u\n", (int)o->length, o->name, o->signal );
    }

    Ir_append( buffer, size, &used, "horizon " );
    Ir_appendNumber( buffer, size, &used, ir->horizon );
    Ir_append( buffer, size, &used, "\noutput period " );
    Ir_appendNumber( buffer, size, &used, ir->outputPeriod );
    Ir_append( buffer, size, &used, "\n" );
    return used;
}

//////////////////////////////////////////////////////////////////////////////
// Notes on the basic tires (D252, D260)
//////////////////////////////////////////////////////////////////////////////

// Where one of a direction's three rules (IrBasicTire) starts to change a number, as a load over the rated
// one: `ratio` is how far inside the rule the pairs are, 1 at its edge, at half the rated load and at it.
static void Ir_appendGivesWay( char *buffer, uint32_t size, uint32_t *used, const IrBasicTire *t, const char *what, const double ratio[2] )
{
    double lightest = IrPair_at( ratio, IR_LIGHTEST_LOAD );
    bool   heavy    = ratio[1] < ratio[0];                       // it goes out of line as the load grows
    if ( heavy ? ratio[1] < 1 : lightest >= 1 ) return;
    if ( ratio[0] == ratio[1] ) return;
    double load = exp2( log( 1 / ratio[1] ) / log( ratio[1] / ratio[0] ) );
    if ( heavy && load > 10 ) return;                            // no tire carries that
    Ir_append( buffer, size, used, "note: the tire '%.*s': %s at loads %s %.3g times its rated load (§4.9, D260)\n", (int)t->lawLength, t->law, what,
               heavy ? "above" : "below", load );
}

uint32_t IrModel_formatNotes( const IrModel *ir, char *buffer, uint32_t size )
{
    uint32_t used = 0;
    if ( size > 0 ) buffer[0] = '\0';
    for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ )
    {
        const IrBasicTire *t    = &ir->basicTires[i];
        bool               told = false;                         // tires that share a definition share its notes
        for ( uint32_t k = 0 ; k < i ; k++ ) told = told || ir->basicTires[k].law == t->law;
        if ( told ) continue;

        if ( t->defaults != 0 )
        {
            const double *const pairs[ sizeof( IrBasicTire_numbers ) / sizeof( IrBasicTire_numbers[0] ) ] =
            {
                t->forward.stiffness, t->forward.peak, t->forward.sliding, t->forward.peakSlip, t->forward.slidingSlip,
                t->side.stiffness,    t->side.peak,    t->side.sliding,    t->side.peakSlip,    t->side.slidingSlip, t->trail, t->trailSlip, NULL,
            };
            Ir_append( buffer, size, &used, "note: the tire '%.*s' leaves out these numbers, so they are those of a typical truck tire, for a mu of 1 "
                                            "(§4.9, D252):\n", (int)t->lawLength, t->law );
            for ( uint32_t k = 0 ; k <= IR_TIRE_ROLLING ; k++ )
            {
                const IrTireNumber *n = &IrBasicTire_numbers[k];
                if ( IrBasicTire_gives( t, k ) ) continue;
                if ( pairs[k] == NULL )
                {
                    Ir_append( buffer, size, &used, "        %s: %.4g\n", n->name, t->rollingResistance );
                    continue;
                }
                Ir_append( buffer, size, &used, "        %s.%s: [%.4g, %.4g]%s\n", n->block, n->name, pairs[k][0], pairs[k][1], k == IR_TIRE_TRAIL ? " m" : "" );
            }
        }
        for ( uint32_t way = 0 ; way < 2 ; way++ )
        {
            const IrSlipCurve *s = way == 0 ? &t->forward : &t->side;
            double             ratio[3][2];
            for ( uint32_t k = 0 ; k < 2 ; k++ )
            {
                ratio[0][k] = s->peak[k] / s->sliding[k];
                ratio[1][k] = s->peakSlip[k] * s->stiffness[k] / ( IR_PEAK_SLIP_LEAST * s->peak[k] );
                ratio[2][k] = s->slidingSlip[k] / s->peakSlip[k];
            }
            Ir_appendGivesWay( buffer, size, &used, t, way == 0 ? "forward 'sliding' is lowered to 'peak'" : "sideways 'sliding' is lowered to 'peak'", ratio[0] );
            Ir_appendGivesWay( buffer, size, &used, t, way == 0 ? "forward 'peak_slip' is raised to 2 * peak / stiffness"
                                                                : "sideways 'peak_slip' is raised to 2 * peak / stiffness", ratio[1] );
            Ir_appendGivesWay( buffer, size, &used, t, way == 0 ? "forward 'sliding_slip' is raised to 'peak_slip'"
                                                                : "sideways 'sliding_slip' is raised to 'peak_slip'", ratio[2] );
        }
    }
    return used;
}
