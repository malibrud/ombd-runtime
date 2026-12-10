// chrono_backend.cpp -- the Chrono reference back end: IR -> <model>_chrono.cpp (Unreal.md U20).

#include "chrono_backend.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

//////////////////////////////////////////////////////////////////////////////
// The check
//////////////////////////////////////////////////////////////////////////////

static bool ChronoEmit_fail( BackendError *error, const char *format, ... )
{
    va_list args;
    va_start( args, format );
    vsnprintf( error->message, sizeof( error->message ), format, args );
    va_end( args );
    return false;
}

static bool ChronoEmit_hasOneDof( IrJointKind kind )
{
    return kind == IR_JOINT_REVOLUTE || kind == IR_JOINT_PRISMATIC;
}

bool tryCheckChrono( const IrModel *ir, BackendError *error )
{
    for ( uint32_t i = 1 ; i < ir->bodyCount ; i++ )
    {
        const IrBody *b = &ir->bodies[i];
        const double *m = b->inertia;
        if ( m[1] != m[3] || m[2] != m[6] || m[5] != m[7] )
        {
            return ChronoEmit_fail( error, "the inertia of '%.*s' isn't symmetric", (int)b->length, b->name );
        }
    }

    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        const IrSignal *s = &ir->signals[i];
        switch ( s->kind )
        {
        case IR_SIGNAL_POINT:
            if ( s->system != 0 ) return ChronoEmit_fail( error, "not implemented yet: a reading in a nested system's frame (signal #%u)", i );
            break;

        case IR_SIGNAL_DOF:
        {
            const IrJoint *j = &ir->joints[ s->joint ];
            if ( !ChronoEmit_hasOneDof( j->kind ) )
            {
                return ChronoEmit_fail( error, "not implemented yet: reading a DOF of the %s '%.*s'", IrJointKind_name( j->kind ), (int)j->length, j->name );
            }
            break;
        }

        case IR_SIGNAL_BINARY:
            if ( s->op > OP_MOD ) return ChronoEmit_fail( error, "not implemented yet: this operator in a signal (signal #%u)", i );
            break;

        default:
            break;
        }
    }

    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        const IrDriver *d = &ir->drivers[i];
        const IrJoint  *j = &ir->joints[ d->joint ];
        if ( !ChronoEmit_hasOneDof( j->kind ) )
        {
            return ChronoEmit_fail( error, "not implemented yet: driving the %s '%.*s'", IrJointKind_name( j->kind ), (int)j->length, j->name );
        }
        if ( d->level == IR_LEVEL_ACC )
        {
            return ChronoEmit_fail( error, "not implemented yet: driving '%.*s' at .acc; Chrono's motors take a position, a speed or an effort", (int)j->length, j->name );
        }
        for ( uint32_t k = 0 ; k < i ; k++ )
        {
            if ( ir->drivers[k].joint == d->joint ) return ChronoEmit_fail( error, "'%.*s' has more than one driver", (int)j->length, j->name );
        }
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// The file
//////////////////////////////////////////////////////////////////////////////

struct ChronoWriter
{
    char    *buffer;
    uint32_t size;
    uint32_t used;
};

static void ChronoEmit_append( ChronoWriter *w, const char *format, ... )
{
    char    *out  = NULL;
    uint32_t room = 0;
    if ( w->buffer != NULL && w->used < w->size )
    {
        out  = w->buffer + w->used;
        room = w->size - w->used;
    }

    va_list args;
    va_start( args, format );
    int n = vsnprintf( out, room, format, args );
    va_end( args );

    if ( n > 0 ) w->used += (uint32_t)n;
}

static void ChronoEmit_number( ChronoWriter *w, double x )
{
    char text[32];
    Ir_formatNumber( x, text, sizeof( text ) );
    ChronoEmit_append( w, "%s", text );
}

static void ChronoEmit_vector( ChronoWriter *w, const double v[3] )
{
    ChronoEmit_append( w, "ChVector3d( " );
    ChronoEmit_number( w, v[0] );
    ChronoEmit_append( w, ", " );
    ChronoEmit_number( w, v[1] );
    ChronoEmit_append( w, ", " );
    ChronoEmit_number( w, v[2] );
    ChronoEmit_append( w, " )" );
}

// A C string literal of the text and a suffix; names are identifiers, but
// an output's is its path as written.
static void ChronoEmit_string( ChronoWriter *w, const char *text, uint32_t length, const char *suffix )
{
    ChronoEmit_append( w, "\"" );
    for ( uint32_t i = 0 ; i < length ; i++ )
    {
        char c = text[i];
        if ( c == '"' || c == '\\' ) ChronoEmit_append( w, "\\%c", c );
        else if ( c == '\n' || c == '\r' || c == '\t' ) ChronoEmit_append( w, " " );
        else ChronoEmit_append( w, "%c", c );
    }
    ChronoEmit_append( w, "%s\"", suffix );
}

static const char *ChronoEmit_axis( uint32_t k )
{
    return k == 0 ? "x" : k == 1 ? "y" : "z";
}

static const char *ChronoEmit_jointKind( IrJointKind kind )
{
    switch ( kind )
    {
    case IR_JOINT_LOCK:      return "OMBD_JOINT_LOCK";
    case IR_JOINT_REVOLUTE:  return "OMBD_JOINT_REVOLUTE";
    case IR_JOINT_PRISMATIC: return "OMBD_JOINT_PRISMATIC";
    case IR_JOINT_SPHERICAL: return "OMBD_JOINT_SPHERICAL";
    case IR_JOINT_UNIVERSAL: return "OMBD_JOINT_UNIVERSAL";
    case IR_JOINT_DISTANCE:  return "OMBD_JOINT_DISTANCE";
    default:                 return "?";
    }
}

static const char *ChronoEmit_level( IrLevel level )
{
    switch ( level )
    {
    case IR_LEVEL_POS: return "OMBD_LEVEL_POS";
    case IR_LEVEL_VEL: return "OMBD_LEVEL_VEL";
    case IR_LEVEL_ACC: return "OMBD_LEVEL_ACC";
    default:           return "OMBD_LEVEL_EFFORT";
    }
}

static const char *ChronoEmit_operator( BinaryOp op )
{
    switch ( op )
    {
    case OP_ADD:      return "+";
    case OP_SUBTRACT: return "-";
    case OP_MULTIPLY: return "*";
    default:          return "/";
    }
}

// The C function for a built-in one (§4.1); the rest share their names.
static const char *ChronoEmit_function( const char *name )
{
    if ( strcmp( name, "abs" ) == 0 ) return "fabs";
    if ( strcmp( name, "min" ) == 0 ) return "fmin";
    if ( strcmp( name, "max" ) == 0 ) return "fmax";
    return name;
}

static void ChronoEmit_signal( ChronoWriter *w, const IrModel *ir, uint32_t index )
{
    const IrSignal *s = &ir->signals[ index ];
    ChronoEmit_append( w, "    s->s%u = ", index );
    switch ( s->kind )
    {
    case IR_SIGNAL_CONSTANT:
        if ( s->type == TYPE_SCALAR ) ChronoEmit_number( w, s->value[0] );
        else                          ChronoEmit_vector( w, s->value );
        break;

    case IR_SIGNAL_TIME:
        ChronoEmit_append( w, "t" );
        break;

    case IR_SIGNAL_POINT:
    {
        // The body's frame starts at its cg with the root's axes, so the
        // point in the body's frame is its offset from the cg; the world's
        // frame is the root's.
        double local[3];
        for ( uint32_t k = 0 ; k < 3 ; k++ )
        {
            local[k] = s->body == IR_WORLD ? s->point[k] : s->point[k] - ir->bodies[ s->body ].cg[k];
        }
        const char *read = s->level == IR_LEVEL_POS ? "Pos" : s->level == IR_LEVEL_VEL ? "Vel" : "Acc";
        ChronoEmit_append( w, "Ombd_point%s( model, %u, ", read, s->body );
        ChronoEmit_vector( w, local );
        ChronoEmit_append( w, " )" );
        break;
    }

    case IR_SIGNAL_DOF:
        ChronoEmit_append( w, "Ombd_dof( model, %u, %s )", s->joint, ChronoEmit_level( s->level ) );
        break;

    case IR_SIGNAL_COMPONENT:
        ChronoEmit_append( w, "s->s%u.%s()", s->a, ChronoEmit_axis( s->component ) );
        break;

    case IR_SIGNAL_NEGATE:
        ChronoEmit_append( w, "-s->s%u", s->a );
        break;

    case IR_SIGNAL_BINARY:
        if ( s->op == OP_MOD ) ChronoEmit_append( w, "fmod( s->s%u, s->s%u )", s->a, s->b );
        else                   ChronoEmit_append( w, "s->s%u %s s->s%u", s->a, ChronoEmit_operator( s->op ), s->b );
        break;

    case IR_SIGNAL_CALL:
        if ( s->b != 0 ) ChronoEmit_append( w, "%s( s->s%u, s->s%u )", ChronoEmit_function( s->function ), s->a, s->b );
        else             ChronoEmit_append( w, "%s( s->s%u )", ChronoEmit_function( s->function ), s->a );
        break;

    default:
        ChronoEmit_append( w, "0" );
        break;
    }
    ChronoEmit_append( w, ";\n" );
}

static void ChronoEmit_signals( ChronoWriter *w, const IrModel *ir )
{
    ChronoEmit_append( w, "// The signal graph (U17): one member per node, evaluated in index order.\n"
                          "struct Signals\n"
                          "{\n"
                          "    double     s0;  // no signal\n" );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        const IrSignal *s = &ir->signals[i];
        ChronoEmit_append( w, "    %s s%u;", s->type == TYPE_SCALAR ? "double    " : "ChVector3d", i );
        if ( s->name != NULL ) ChronoEmit_append( w, "  // %.*s", (int)s->length, s->name );
        ChronoEmit_append( w, "\n" );
    }
    ChronoEmit_append( w, "};\n\n"
                          "void Signals_evaluate( const OmbdModel *model, double t, Signals *s )\n"
                          "{\n"
                          "    (void)model;\n"
                          "    (void)t;\n"
                          "    s->s0 = 0;\n" );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ ) ChronoEmit_signal( w, ir, i );
    ChronoEmit_append( w, "}\n" );

    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        const IrDriver *d = &ir->drivers[i];
        const IrJoint  *j = &ir->joints[ d->joint ];
        ChronoEmit_append( w, "\n// %.*s.%s.%s <- #%u\n", (int)j->length, j->name, j->type->dofs[ d->dof ].name,
                           d->level == IR_LEVEL_POS ? "pos" : d->level == IR_LEVEL_VEL ? "vel" : j->type->dofs[ d->dof ].rotational ? "torque" : "force",
                           d->signal );
        ChronoEmit_append( w, "double Driver_%u( const OmbdModel *model, double t )\n"
                              "{\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n"
                              "    return s.s%u;\n"
                              "}\n", i, d->signal );
    }

    if ( ir->outputCount > 0 )
    {
        ChronoEmit_append( w, "\n// The `outputs` dataset (D82), in order.\n"
                              "void Outputs_evaluate( const OmbdModel *model, double t, double *values )\n"
                              "{\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n" );
        uint32_t column = 0;
        for ( uint32_t i = 0 ; i < ir->outputCount ; i++ )
        {
            uint32_t signal = ir->outputs[i].signal;
            if ( ir->signals[ signal ].type == TYPE_SCALAR )
            {
                ChronoEmit_append( w, "    values[%u] = s.s%u;\n", column++, signal );
                continue;
            }
            for ( uint32_t k = 0 ; k < 3 ; k++ )
            {
                ChronoEmit_append( w, "    values[%u] = s.s%u.%s();\n", column++, signal, ChronoEmit_axis( k ) );
            }
        }
        ChronoEmit_append( w, "}\n" );
    }
}

static void ChronoEmit_frame( ChronoWriter *w, const IrFrame *f )
{
    ChronoEmit_append( w, "Ombd_frame( " );
    ChronoEmit_vector( w, f->origin );
    for ( uint32_t k = 0 ; k < 3 ; k++ )
    {
        ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, f->axis[k] );
    }
    ChronoEmit_append( w, " )" );
}

static const IrDriver *ChronoEmit_driverOf( const IrModel *ir, uint32_t joint, uint32_t *index )
{
    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        if ( ir->drivers[i].joint == joint )
        {
            *index = i;
            return &ir->drivers[i];
        }
    }
    return NULL;
}

uint32_t IrModel_formatChrono( const IrModel *ir, char *buffer, uint32_t size )
{
    ChronoWriter    writer = { buffer, size, 0 };
    ChronoWriter   *w      = &writer;
    const IrSystem *root   = &ir->systems[0];
    bool            graph  = ir->driverCount > 0 || ir->outputCount > 0;

    ChronoEmit_append( w, "// %.*s_chrono.cpp -- written by `ombdc --backend chrono` (Unreal.md U20). Don't edit it.\n"
                          "//\n"
                          "// Build it with ombdc/backends/chrono/build_model.bat, against runtime/ombd_chrono.h.\n"
                          "// Every number is SI, in the root system's frame (U19).\n"
                          "\n"
                          "#include \"ombd_chrono.h\"\n"
                          "\n"
                          "#include <math.h>\n"
                          "\n"
                          "using namespace chrono;\n",
                       (int)root->length, root->name );

    if ( graph )
    {
        ChronoEmit_append( w, "\nnamespace {\n\n" );
        ChronoEmit_signals( w, ir );
        ChronoEmit_append( w, "\n}  // namespace\n" );
    }

    ChronoEmit_append( w, "\nvoid OmbdModel_build( OmbdModel *model )\n{\n    model->name = " );
    ChronoEmit_string( w, root->name, root->length, "" );
    ChronoEmit_append( w, ";\n    model->system.SetGravitationalAcceleration( " );
    ChronoEmit_vector( w, ir->gravity );
    ChronoEmit_append( w, " );\n    model->horizon      = " );
    ChronoEmit_number( w, ir->horizon );
    ChronoEmit_append( w, ";\n    model->outputPeriod = " );
    ChronoEmit_number( w, ir->outputPeriod );
    ChronoEmit_append( w, ";\n\n    // Bodies: mass, cg, and the inertia about the cg in root axes (diagonal, then xy xz yz).\n"
                          "    Ombd_addWorld( model );\n" );

    for ( uint32_t i = 1 ; i < ir->bodyCount ; i++ )
    {
        const IrBody *b = &ir->bodies[i];
        const double *m = b->inertia;
        double        diagonal[3] = { m[0], m[4], m[8] };
        double        off[3]      = { m[1], m[2], m[5] };
        ChronoEmit_append( w, "    Ombd_addBody( model, " );
        ChronoEmit_string( w, b->name, b->length, "" );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, b->mass );
        ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, b->cg );
        ChronoEmit_append( w, ", ChMatrix33d( " );
        ChronoEmit_vector( w, diagonal );
        ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, off );
        ChronoEmit_append( w, " ) );  // %u\n", i );
    }

    ChronoEmit_append( w, "\n    // Joints: base, follower, and the joint frame (origin, x, y, z).\n" );
    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
    {
        const IrJoint  *j = &ir->joints[i];
        uint32_t        driverIndex = 0;
        const IrDriver *d = ChronoEmit_driverOf( ir, i, &driverIndex );
        if ( d != NULL ) ChronoEmit_append( w, "    Ombd_addDrivenJoint( model, " );
        else             ChronoEmit_append( w, "    Ombd_addJoint( model, " );
        ChronoEmit_string( w, j->name, j->length, "" );
        ChronoEmit_append( w, ", %s, %u, %u, ", ChronoEmit_jointKind( j->kind ), j->base, j->follower );
        ChronoEmit_frame( w, &j->frame );
        if ( d != NULL )
        {
            ChronoEmit_append( w, ", %s, Driver_%u );\n", ChronoEmit_level( d->level ), driverIndex );
        }
        else
        {
            double none[3] = { 0, 0, 0 };
            ChronoEmit_append( w, ", " );
            ChronoEmit_vector( w, j->kind == IR_JOINT_DISTANCE ? j->point : none );
            ChronoEmit_append( w, " );\n" );
        }
    }

    if ( ir->forceCount > 0 )
    {
        ChronoEmit_append( w, "\n    // Force elements: the bodies carrying p1 and p2, the points, then rate, damping and free length.\n" );
    }
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f = &ir->forces[i];
        ChronoEmit_append( w, "    Ombd_addTsda( model, " );
        ChronoEmit_string( w, f->name, f->length, "" );
        ChronoEmit_append( w, ", %u, %u, ", f->body1, f->body2 );
        ChronoEmit_vector( w, f->p1 );
        ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, f->p2 );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, f->rate );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, f->damping );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, f->free );
        ChronoEmit_append( w, " );\n" );
    }

    if ( ir->outputCount > 0 )
    {
        ChronoEmit_append( w, "\n    model->outputNames = { " );
        // A point or vector output is three columns, .x, .y and .z.
        for ( uint32_t i = 0 ; i < ir->outputCount ; i++ )
        {
            const IrOutput *o = &ir->outputs[i];
            if ( i > 0 ) ChronoEmit_append( w, ", " );
            if ( ir->signals[ o->signal ].type == TYPE_SCALAR )
            {
                ChronoEmit_string( w, o->name, o->length, "" );
                continue;
            }
            for ( uint32_t k = 0 ; k < 3 ; k++ )
            {
                char suffix[3] = { '.', ChronoEmit_axis( k )[0], '\0' };
                if ( k > 0 ) ChronoEmit_append( w, ", " );
                ChronoEmit_string( w, o->name, o->length, suffix );
            }
        }
        ChronoEmit_append( w, " };\n    model->outputs     = Outputs_evaluate;\n" );
    }
    ChronoEmit_append( w, "}\n" );

    if ( buffer != NULL && size > 0 ) buffer[ writer.used < size ? writer.used : size - 1 ] = '\0';
    return writer.used;
}
