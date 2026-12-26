// chrono_backend.cpp -- the Chrono back end: IR -> the engine layer and its adapter (Unreal.md U20, U22).
//
// The Chrono calls, and their order, are those of U20's hand-written
// runtime, so a model runs bit for bit as it did there:
//   - Chrono constrains frame 1 on body 1 relative to frame 2 on body 2, so
//     a revolute's or prismatic's body 1 is the follower and body 2 the base:
//     a positive angle turns the follower about the base's z by the
//     right-hand rule.
//   - revolute, prismatic, spherical and lock are ChLinkMateGeneric with the
//     frame's z as the free axis; a motor (rotation or linear) also acts on z.
//   - universal is ChLinkUniversal, whose x on body 1 stays perpendicular to
//     y on body 2: body 1 is the base, as D208's x is the base body's pin.
//   - distance is ChLinkDistance between p on the base and q on the follower.
//   - a TSDA is ChLinkTSDA, whose linear law is the IR's, sign for sign.
//   - a bushing is a generated ChLoad between its two bodies (U24). Chrono's
//     own bushings push on each body at that body's own mount point, so a
//     deflected one puts a moment on the model that nothing reacts.
//
// The driveline (U23):
//   - a rotor is a ChShaft, whose speed is absolute, about the rotor's axis. A
//     body on it is tied by ChShaftBodyRotation; the body keeps its inertia.
//   - a gear is ChShaftsGearbox with the case as its truss. Chrono's ratio is
//     output over input, the reciprocal of the IR's (D59).
//   - a differential is ChShaftsPlanetary parts, and massless shafts that ride
//     on the case to give them speeds relative to it (U25). Chrono's own
//     ChShaftsGearboxAngled turns the case the wrong way.
//   - an engine is a generated ChLoad on its shaft and its case, with the
//     torque map's derivatives in HHT's Newton steps.
//   - a torque converter is a generated ChLoad on its two shafts and its case
//     (U26). Chrono's own ChShaftsTorqueConverter takes no coast curve and
//     stops at a backwards pump, and D227 covers both.
//   - a clutch, or a converter's lock-up, is a generated ChLoad on two shafts, and
//     a brake one on two bodies (U27). Chrono's own ChShaftsClutch works only with
//     an iterative solver: under the reference one it never slips.
//   - a transmission with a `capacity:` is a generated ChLoad with the same friction,
//     between its two shafts and a massless one that rides on its case (U28).
//     ChShaftsGearbox takes a new ratio while it runs, and keeps the old speeds.
//
// Controllers (U28): the generated step() splits a step at each sample, and finds
// the accelerations again when a sample changes something.
//
//   - each body starts with its axes along the root's, so an axis at assembly
//     is also that axis in a body's own frame.

#include "chrono_backend.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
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

// Controllers come in two sorts: those that sample, which split the steps, and
// the continuous pids, whose integrals are part of the system's state (D70).
static bool ChronoEmit_isContinuous( const IrController *c )
{
    return c->period == 0;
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

    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c = &ir->controllers[i];
        if ( !ChronoEmit_isContinuous( c ) && c->period < 1e-6 ) return ChronoEmit_fail( error, "'%.*s' updates more often than once a microsecond", (int)c->length, c->name );
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// Writing text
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

static void ChronoEmit_frame( ChronoWriter *w, const IrFrame *f )
{
    ChronoEmit_append( w, "ChFramed( " );
    ChronoEmit_vector( w, f->origin );
    ChronoEmit_append( w, ", ChMatrix33d( " );
    ChronoEmit_vector( w, f->axis[0] );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, f->axis[1] );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, f->axis[2] );
    ChronoEmit_append( w, " ) )" );
}

//////////////////////////////////////////////////////////////////////////////
// Names
//////////////////////////////////////////////////////////////////////////////

enum { CHRONO_NAME_SIZE = 128 };

// The generated code's identifiers: the namespace, and Model's members.
struct ChronoNames
{
    char      space[CHRONO_NAME_SIZE];       // the root system's name
    char    (*members)[CHRONO_NAME_SIZE];    // the bodies, then each kind below in turn
    uint32_t  joints;                        // the first joint's index in members
    uint32_t  forces;                        // the first force element's
    uint32_t  rotors;                        // ... and so on
    uint32_t  ties;
    uint32_t  gears;
    uint32_t  differentials;
    uint32_t  engines;
    uint32_t  converters;
    uint32_t  brakes;
    uint32_t  clutches;
    uint32_t  inputs;
    uint32_t  loads;                         // the one ChLoadContainer, when ChronoEmit_hasLoads
    uint32_t  controllers;
    uint32_t  samples;                       // how many samples each controller has taken
};

// C++'s keywords, and the names the generated code already uses where a
// member or the namespace would clash with them.
static const char *const chronoReserved[] =
{
    "alignas", "alignof", "and", "and_eq", "asm", "auto", "bitand", "bitor", "bool", "break", "case", "catch",
    "char", "char8_t", "char16_t", "char32_t", "class", "compl", "concept", "const", "consteval", "constexpr",
    "constinit", "const_cast", "continue", "co_await", "co_return", "co_yield", "decltype", "default", "delete",
    "do", "double", "dynamic_cast", "else", "enum", "explicit", "export", "extern", "false", "float", "for",
    "friend", "goto", "if", "inline", "int", "long", "mutable", "namespace", "new", "noexcept", "not", "not_eq",
    "nullptr", "operator", "or", "or_eq", "private", "protected", "public", "register", "reinterpret_cast",
    "requires", "return", "short", "signed", "sizeof", "static", "static_assert", "static_cast", "struct",
    "switch", "template", "this", "thread_local", "throw", "true", "try", "typedef", "typeid", "typename",
    "union", "unsigned", "using", "virtual", "void", "volatile", "wchar_t", "while", "xor", "xor_eq",
    "Model", "Differential", "chrono", "std",
};

static bool ChronoNames_isReserved( const char *text )
{
    for ( uint32_t i = 0 ; i < sizeof( chronoReserved ) / sizeof( chronoReserved[0] ) ; i++ )
    {
        if ( strcmp( text, chronoReserved[i] ) == 0 ) return true;
    }
    return false;
}

// `name` as a C++ identifier: any other character becomes '_', and a
// reserved word gets a trailing '_'. Leaves room for a "_<n>" suffix.
static void ChronoNames_identifier( const char *name, uint32_t length, char *out )
{
    uint32_t n = 0;
    if ( length > 0 && name[0] >= '0' && name[0] <= '9' ) out[n++] = '_';
    for ( uint32_t i = 0 ; i < length && n < CHRONO_NAME_SIZE - 16 ; i++ )
    {
        char c  = name[i];
        bool ok = ( c >= 'a' && c <= 'z' ) || ( c >= 'A' && c <= 'Z' ) || ( c >= '0' && c <= '9' ) || c == '_';
        out[n++] = ok ? c : '_';
    }
    if ( n == 0 )
    {
        memcpy( out, "unnamed", 7 );
        n = 7;
    }
    out[n] = '\0';
    if ( ChronoNames_isReserved( out ) )
    {
        out[n++] = '_';
        out[n]   = '\0';
    }
}

// Make members[index] from the name, with "_2", "_3", ... if an earlier
// member has it: front_axle's anonymous `lock`s share one name, say.
static void ChronoNames_add( ChronoNames *names, uint32_t index, const char *name, uint32_t length )
{
    char *out = names->members[index];
    ChronoNames_identifier( name, length, out );
    size_t base = strlen( out );
    for ( uint32_t n = 2 ; ; n++ )
    {
        bool taken = false;
        for ( uint32_t k = 0 ; k < index && !taken ; k++ ) taken = strcmp( names->members[k], out ) == 0;
        if ( !taken ) return;
        snprintf( out + base, CHRONO_NAME_SIZE - base, "_%u", n );
    }
}

static bool ChronoNames_make( const IrModel *ir, ChronoNames *names )
{
    const IrSystem *root = &ir->systems[0];

    ChronoNames_identifier( root->name, root->length, names->space );
    names->joints  = ir->bodyCount;
    names->forces  = names->joints + ir->jointCount;
    names->rotors  = names->forces + ir->forceCount;
    names->ties    = names->rotors + ir->rotorCount;
    names->gears   = names->ties + ir->tieCount;
    names->differentials = names->gears + ir->gearCount;
    names->engines = names->differentials + ir->differentialCount;
    names->converters = names->engines + ir->engineCount;
    names->brakes  = names->converters + ir->converterCount;
    names->clutches = names->brakes + ir->brakeCount;
    names->inputs  = names->clutches + ir->clutchCount;
    names->loads   = names->inputs + ir->inputCount;
    names->controllers = names->loads + 1;
    names->samples = names->controllers + ir->controllerCount;
    uint32_t count = names->samples + 1;
    names->members = (char ( * )[CHRONO_NAME_SIZE])malloc( (size_t)count * CHRONO_NAME_SIZE );
    if ( names->members == NULL ) return false;

    for ( uint32_t i = 0 ; i < ir->bodyCount ; i++ )  ChronoNames_add( names, i, ir->bodies[i].name, ir->bodies[i].length );
    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ ) ChronoNames_add( names, names->joints + i, ir->joints[i].name, ir->joints[i].length );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ ) ChronoNames_add( names, names->forces + i, ir->forces[i].name, ir->forces[i].length );
    for ( uint32_t i = 0 ; i < ir->rotorCount ; i++ )           // engine.crank's is engine_crank
    {
        const IrRotor *r = &ir->rotors[i];
        char           text[CHRONO_NAME_SIZE];
        snprintf( text, sizeof( text ), "%.*s%s%s", (int)r->length, r->name, r->port != NULL ? "_" : "_shaft", r->port != NULL ? r->port->name : "" );
        ChronoNames_add( names, names->rotors + i, text, (uint32_t)strlen( text ) );
    }
    for ( uint32_t i = 0 ; i < ir->tieCount ; i++ )             // and its tie to bWheel, engine_crank_bWheel
    {
        const IrBody *b = &ir->bodies[ ir->ties[i].body ];
        char          text[2 * CHRONO_NAME_SIZE];
        snprintf( text, sizeof( text ), "%s_%.*s", names->members[ names->rotors + ir->ties[i].rotor ], (int)b->length, b->name );
        ChronoNames_add( names, names->ties + i, text, (uint32_t)strlen( text ) );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )   ChronoNames_add( names, names->gears + i, ir->gears[i].name, ir->gears[i].length );
    for ( uint32_t i = 0 ; i < ir->differentialCount ; i++ )
    {
        ChronoNames_add( names, names->differentials + i, ir->differentials[i].name, ir->differentials[i].length );
    }
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ ) ChronoNames_add( names, names->engines + i, ir->engines[i].name, ir->engines[i].length );
    for ( uint32_t i = 0 ; i < ir->converterCount ; i++ )
    {
        ChronoNames_add( names, names->converters + i, ir->converters[i].name, ir->converters[i].length );
    }
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )  ChronoNames_add( names, names->brakes + i, ir->brakes[i].name, ir->brakes[i].length );
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )          // a converter's lock-up is converter_lockup
    {
        const IrClutch *c = &ir->clutches[i];
        char            text[CHRONO_NAME_SIZE];
        snprintf( text, sizeof( text ), "%.*s%s", (int)c->length, c->name, c->isLockup ? "_lockup" : "" );
        ChronoNames_add( names, names->clutches + i, text, (uint32_t)strlen( text ) );
    }
    for ( uint32_t i = 0 ; i < ir->inputCount ; i++ )  ChronoNames_add( names, names->inputs + i, ir->inputs[i].name, ir->inputs[i].length );
    ChronoNames_add( names, names->loads, "loads", 5 );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        ChronoNames_add( names, names->controllers + i, ir->controllers[i].name, ir->controllers[i].length );
    }
    ChronoNames_add( names, names->samples, "samples", 7 );
    return true;
}

static void ChronoNames_free( ChronoNames *names )
{
    free( names->members );
    names->members = NULL;
}

static const char *ChronoNames_body( const ChronoNames *names, uint32_t i )  { return names->members[i]; }
static const char *ChronoNames_joint( const ChronoNames *names, uint32_t i ) { return names->members[ names->joints + i ]; }
static const char *ChronoNames_force( const ChronoNames *names, uint32_t i ) { return names->members[ names->forces + i ]; }
static const char *ChronoNames_rotor( const ChronoNames *names, uint32_t i ) { return names->members[ names->rotors + i ]; }
static const char *ChronoNames_tie( const ChronoNames *names, uint32_t i )   { return names->members[ names->ties + i ]; }
static const char *ChronoNames_gear( const ChronoNames *names, uint32_t i )  { return names->members[ names->gears + i ]; }
static const char *ChronoNames_differential( const ChronoNames *names, uint32_t i ) { return names->members[ names->differentials + i ]; }
static const char *ChronoNames_engine( const ChronoNames *names, uint32_t i ) { return names->members[ names->engines + i ]; }
static const char *ChronoNames_converter( const ChronoNames *names, uint32_t i ) { return names->members[ names->converters + i ]; }
static const char *ChronoNames_brake( const ChronoNames *names, uint32_t i ) { return names->members[ names->brakes + i ]; }
static const char *ChronoNames_clutch( const ChronoNames *names, uint32_t i ) { return names->members[ names->clutches + i ]; }
static const char *ChronoNames_input( const ChronoNames *names, uint32_t i ) { return names->members[ names->inputs + i ]; }
static const char *ChronoNames_controller( const ChronoNames *names, uint32_t i ) { return names->members[ names->controllers + i ]; }

void IrModel_chronoFileName( const IrModel *ir, ChronoFile file, char *buffer, uint32_t size )
{
    char space[CHRONO_NAME_SIZE];
    ChronoNames_identifier( ir->systems[0].name, ir->systems[0].length, space );
    const char *suffix = file == CHRONO_FILE_HEADER ? "_chrono.h" : file == CHRONO_FILE_SOURCE ? "_chrono.cpp" : "_ombd.cpp";
    snprintf( buffer, size, "%s%s", space, suffix );
}

//////////////////////////////////////////////////////////////////////////////
// What the model holds
//////////////////////////////////////////////////////////////////////////////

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

// The Chrono class that realizes joint `j`.
static const char *ChronoEmit_linkClass( const IrModel *ir, uint32_t j )
{
    uint32_t        index = 0;
    const IrDriver *d     = ChronoEmit_driverOf( ir, j, &index );
    bool            rev   = ir->joints[j].kind == IR_JOINT_REVOLUTE;
    if ( d != NULL )
    {
        switch ( d->level )
        {
        case IR_LEVEL_POS: return rev ? "ChLinkMotorRotationAngle" : "ChLinkMotorLinearPosition";
        case IR_LEVEL_VEL: return rev ? "ChLinkMotorRotationSpeed" : "ChLinkMotorLinearSpeed";
        default:           return rev ? "ChLinkMotorRotationTorque" : "ChLinkMotorLinearForce";
        }
    }
    switch ( ir->joints[j].kind )
    {
    case IR_JOINT_UNIVERSAL: return "ChLinkUniversal";
    case IR_JOINT_DISTANCE:  return "ChLinkDistance";
    default:                 return "ChLinkMateGeneric";
    }
}

// The link classes in the order their headers are included, each with its header's name.
static const char *const chronoLinkHeaders[][2] =
{
    { "ChLinkMateGeneric",         "ChLinkMate" },
    { "ChLinkUniversal",           "ChLinkUniversal" },
    { "ChLinkDistance",            "ChLinkDistance" },
    { "ChLinkMotorRotationAngle",  "ChLinkMotorRotationAngle" },
    { "ChLinkMotorRotationSpeed",  "ChLinkMotorRotationSpeed" },
    { "ChLinkMotorRotationTorque", "ChLinkMotorRotationTorque" },
    { "ChLinkMotorLinearPosition", "ChLinkMotorLinearPosition" },
    { "ChLinkMotorLinearSpeed",    "ChLinkMotorLinearSpeed" },
    { "ChLinkMotorLinearForce",    "ChLinkMotorLinearForce" },
};

static bool ChronoEmit_hasDofSignal( const IrModel *ir )
{
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        if ( ir->signals[i].kind == IR_SIGNAL_DOF ) return true;
    }
    return false;
}

// A `.pos <-` or `.vel <-` driver: it may ask for a position or speed the
// model isn't at, so the start is impulsive and start() leaves the
// accelerations at zero (U21).
static const IrDriver *ChronoEmit_motionDriver( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        if ( ir->drivers[i].level == IR_LEVEL_POS || ir->drivers[i].level == IR_LEVEL_VEL ) return &ir->drivers[i];
    }
    return NULL;
}

// The outputs dataset's columns: a point or vector output is three.
// A scalar, a bool as 0 or 1, or a gear as its number.
static uint32_t ChronoEmit_continuous( const IrModel *ir )
{
    uint32_t count = 0;
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ ) count += ChronoEmit_isContinuous( &ir->controllers[i] ) ? 1 : 0;
    return count;
}

static uint32_t ChronoEmit_sampled( const IrModel *ir )
{
    return ir->controllerCount - ChronoEmit_continuous( ir );
}

static bool ChronoEmit_hasController( const IrModel *ir, IrControllerKind kind )
{
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        if ( ir->controllers[i].kind == kind ) return true;
    }
    return false;
}

static bool ChronoEmit_hasSampledPid( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        if ( ir->controllers[i].kind == IR_CONTROLLER_PID && !ChronoEmit_isContinuous( &ir->controllers[i] ) ) return true;
    }
    return false;
}

static bool ChronoEmit_isScalar( ValueType type )
{
    return type != TYPE_POINT && type != TYPE_VECTOR;
}

static uint32_t ChronoEmit_outputColumns( const IrModel *ir )
{
    uint32_t columns = 0;
    for ( uint32_t i = 0 ; i < ir->outputCount ; i++ ) columns += ChronoEmit_isScalar( ir->signals[ ir->outputs[i].signal ].type ) ? 1 : 3;
    return columns;
}

static const char *ChronoEmit_axis( uint32_t k )
{
    return k == 0 ? "x" : k == 1 ? "y" : "z";
}

static const char *ChronoEmit_levelName( const IrJoint *j, const IrDriver *d )
{
    switch ( d->level )
    {
    case IR_LEVEL_POS: return "pos";
    case IR_LEVEL_VEL: return "vel";
    default:           return j->type->dofs[ d->dof ].rotational ? "torque" : "force";
    }
}

//////////////////////////////////////////////////////////////////////////////
// Fixed text: the helpers the generated files carry
//////////////////////////////////////////////////////////////////////////////

static const char chronoTextLevel[] =
    "enum Level\n"
    "{\n"
    "    LEVEL_POS,\n"
    "    LEVEL_VEL,\n"
    "    LEVEL_ACC,\n"
    "};\n";

static const char chronoTextDof[] =
    "// A revolute or prismatic joint's one DOF, follower relative to base: the\n"
    "// angle (wrapped to (-pi, pi]) or the distance along z, and their rates.\n"
    "// Frame 1 rides on the follower, frame 2 on the base, coincident at assembly.\n"
    "double dof( const ChLink &link, const ChBody &base, const ChBody &follower, bool revolute, Level level )\n"
    "{\n"
    "    ChFramed   frame1 = link.GetFrame1Abs();\n"
    "    ChFramed   frame2 = link.GetFrame2Abs();\n"
    "    ChVector3d z      = frame2.GetRotMat().GetAxisZ();\n"
    "    ChVector3d w2     = base.GetAngVelParent();\n"
    "    ChVector3d a2     = base.GetAngAccParent();\n"
    "    ChVector3d zDot   = w2.Cross( z );\n"
    "    ChVector3d zDdot  = a2.Cross( z ) + w2.Cross( zDot );\n"
    "\n"
    "    if ( revolute )\n"
    "    {\n"
    "        ChVector3d w = follower.GetAngVelParent() - w2;\n"
    "        ChVector3d a = follower.GetAngAccParent() - a2;\n"
    "        switch ( level )\n"
    "        {\n"
    "        case LEVEL_POS:\n"
    "        {\n"
    "            ChMatrix33d r = frame2.GetRotMat().transpose() * frame1.GetRotMat();\n"
    "            return atan2( r( 1, 0 ), r( 0, 0 ) );\n"
    "        }\n"
    "        case LEVEL_VEL: return w.Dot( z );\n"
    "        default:        return a.Dot( z ) + w.Dot( zDot );\n"
    "        }\n"
    "    }\n"
    "\n"
    "    // Prismatic: s = r . z, with r from frame 2's origin to frame 1's.\n"
    "    ChVector3d local1 = link.GetFrame1Rel().GetPos();\n"
    "    ChVector3d local2 = link.GetFrame2Rel().GetPos();\n"
    "    ChVector3d r      = frame1.GetPos() - frame2.GetPos();\n"
    "    ChVector3d v      = follower.PointSpeedLocalToParent( local1 ) - base.PointSpeedLocalToParent( local2 );\n"
    "    ChVector3d a      = follower.PointAccelerationLocalToParent( local1 ) - base.PointAccelerationLocalToParent( local2 );\n"
    "    switch ( level )\n"
    "    {\n"
    "    case LEVEL_POS: return r.Dot( z );\n"
    "    case LEVEL_VEL: return v.Dot( z ) + r.Dot( zDot );\n"
    "    default:        return a.Dot( z ) + 2 * v.Dot( zDot ) + r.Dot( zDdot );\n"
    "    }\n"
    "}\n";

static const char chronoTextKind[] =
    "enum Kind\n"
    "{\n"
    "    JOINT_LOCK,\n"
    "    JOINT_REVOLUTE,\n"
    "    JOINT_PRISMATIC,\n"
    "    JOINT_SPHERICAL,\n"
    "    JOINT_UNIVERSAL,\n"
    "    JOINT_DISTANCE,\n"
    "};\n";

static const char chronoTextDrift[] =
    "// The angle between two directions, rad; robust near 0 and pi.\n"
    "double angleBetween( const ChVector3d &a, const ChVector3d &b )\n"
    "{\n"
    "    return atan2( a.Cross( b ).Length(), a.Dot( b ) );\n"
    "}\n"
    "\n"
    "// The angle of the rotation that takes frame 2's axes to frame 1's, rad.\n"
    "double rotationAngle( const ChMatrix33d &r1, const ChMatrix33d &r2 )\n"
    "{\n"
    "    ChMatrix33d r   = r2.transpose() * r1;\n"
    "    double      sx  = r( 2, 1 ) - r( 1, 2 );\n"
    "    double      sy  = r( 0, 2 ) - r( 2, 0 );\n"
    "    double      sz  = r( 1, 0 ) - r( 0, 1 );\n"
    "    double      sin = 0.5 * sqrt( sx * sx + sy * sy + sz * sz );\n"
    "    double      cos = 0.5 * ( r( 0, 0 ) + r( 1, 1 ) + r( 2, 2 ) - 1 );\n"
    "    return atan2( sin, cos );\n"
    "}\n"
    "\n"
    "// How far a joint has drifted from what it constrains, measured from its\n"
    "// two frames rather than from Chrono's own residuals: `pos` in m (the gap\n"
    "// in the directions it holds) and `rot` in rad (the angle by which the\n"
    "// axes it holds have turned apart). Zero for a joint exactly closed.\n"
    "void drift( const ChLink &link, Kind kind, double *pos, double *rot )\n"
    "{\n"
    "    *pos = 0;\n"
    "    *rot = 0;\n"
    "\n"
    "    if ( kind == JOINT_DISTANCE )\n"
    "    {\n"
    "        const ChLinkDistance &distance = static_cast<const ChLinkDistance &>( link );\n"
    "        *pos = fabs( distance.GetCurrentDistance() - distance.GetImposedDistance() );\n"
    "        return;\n"
    "    }\n"
    "\n"
    "    ChFramed    frame1 = link.GetFrame1Abs();\n"
    "    ChFramed    frame2 = link.GetFrame2Abs();\n"
    "    ChMatrix33d r1     = frame1.GetRotMat();\n"
    "    ChMatrix33d r2     = frame2.GetRotMat();\n"
    "    ChVector3d  gap    = frame1.GetPos() - frame2.GetPos();\n"
    "\n"
    "    switch ( kind )\n"
    "    {\n"
    "    case JOINT_LOCK:\n"
    "        *pos = gap.Length();\n"
    "        *rot = rotationAngle( r1, r2 );\n"
    "        break;\n"
    "    case JOINT_REVOLUTE:\n"
    "        // The axes stay parallel; the angle about them is the free DOF.\n"
    "        *pos = gap.Length();\n"
    "        *rot = angleBetween( r1.GetAxisZ(), r2.GetAxisZ() );\n"
    "        break;\n"
    "    case JOINT_PRISMATIC:\n"
    "    {\n"
    "        // The gap off the axis, and any turn at all (rz is held too).\n"
    "        ChVector3d z = r2.GetAxisZ();\n"
    "        *pos = ( gap - z * gap.Dot( z ) ).Length();\n"
    "        *rot = rotationAngle( r1, r2 );\n"
    "        break;\n"
    "    }\n"
    "    case JOINT_SPHERICAL:\n"
    "        *pos = gap.Length();\n"
    "        break;\n"
    "    case JOINT_UNIVERSAL:\n"
    "        // Frame 1 is the base: its x pin stays square to the follower's y pin.\n"
    "        *pos = gap.Length();\n"
    "        *rot = fabs( angleBetween( r1.GetAxisX(), r2.GetAxisY() ) - CH_PI_2 );\n"
    "        break;\n"
    "    case JOINT_DISTANCE:\n"
    "        break;\n"
    "    }\n"
    "}\n"
    "\n"
    "// Fold one joint's drift into the worst so far.\n"
    "void worstDrift( const ChLink &link, Kind kind, double *worstPos, double *worstRot )\n"
    "{\n"
    "    double pos = 0;\n"
    "    double rot = 0;\n"
    "    drift( link, kind, &pos, &rot );\n"
    "    if ( pos > *worstPos ) *worstPos = pos;\n"
    "    if ( rot > *worstRot ) *worstRot = rot;\n"
    "}\n";

static const char chronoTextSetInitial[] =
    "// Set a revolute or prismatic joint's DOF before the run starts, by moving\n"
    "// its follower about or along the joint axis, then re-assembling. A harness\n"
    "// hook, until the language spells initial conditions (D32).\n"
    "void setInitial( ChSystem &system, const ChLink &link, ChBody &follower, bool revolute, double value )\n"
    "{\n"
    "    ChFramed   frame2 = link.GetFrame2Abs();\n"
    "    ChVector3d origin = frame2.GetPos();\n"
    "    ChVector3d z      = frame2.GetRotMat().GetAxisZ();\n"
    "\n"
    "    if ( revolute )\n"
    "    {\n"
    "        ChQuaterniond turn;\n"
    "        turn.SetFromAngleAxis( value, z );\n"
    "        follower.SetPos( origin + turn.Rotate( follower.GetPos() - origin ) );\n"
    "        follower.SetRot( turn * follower.GetRot() );\n"
    "    }\n"
    "    else\n"
    "    {\n"
    "        follower.SetPos( follower.GetPos() + z * value );\n"
    "    }\n"
    "\n"
    "    // The motor of a driven DOF would fight this, and other joints on the\n"
    "    // follower may now be violated: let Chrono close them.\n"
    "    system.DoAssembly( AssemblyAnalysis::Level::POSITION );\n"
    "}\n";

static const char chronoTextConfigureSolver[] =
    "void configureSolver( ChSystem &system )\n"
    "{\n"
    "    system.SetSolver( chrono_types::make_shared<ChSolverSparseQR>() );\n"
    "    system.SetTimestepperType( ChTimestepper::Type::HHT );\n"
    "    auto hht = std::static_pointer_cast<ChTimestepperHHT>( system.GetTimestepper() );\n"
    "    hht->SetAlpha( -0.1 );               // light numerical damping: a body spinning fast on a revolute needs it (U23)\n"
    "    hht->SetMaxIters( 20 );\n"
    "    hht->SetAbsTolerances( 1e-10 );\n"
    "    hht->SetStepControl( false );\n";

// The rest of configureSolver(), for a model with a brake, a clutch or a lock-up.
static const char chronoTextConfigureFriction[] =
    "\n"
    "    // A brake or clutch may turn from sticking to slipping between two iterations,\n"
    "    // and its slope with it, so each iteration needs a fresh Jacobian (U27).\n"
    "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );\n";

static const char chronoTextConfigurePid[] =
    "\n"
    "    // A continuous pid may reach its limit between two iterations, and its slope\n"
    "    // changes with it, so each iteration needs a fresh Jacobian (U29).\n"
    "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );\n";

static const char chronoTextMap[] =
    "// Where x falls in a strictly increasing grid: between entries *i and *j, a\n"
    "// fraction *f of the way along, and held at its ends (clamp).\n"
    "void Map_locate( const double *grid, int count, double x, int *i, int *j, double *f )\n"
    "{\n"
    "    *i = 0;\n"
    "    *f = 0;\n"
    "    while ( *i < count - 1 && x >= grid[*i + 1] ) ( *i )++;\n"
    "    *j = *i < count - 1 ? *i + 1 : *i;\n"
    "    if ( *j > *i && x > grid[*i] ) *f = ( x - grid[*i] ) / ( grid[*j] - grid[*i] );\n"
    "}\n";

static const char chronoTextMapLookup[] =
    "// A map over two axes, linear between its entries: values has a row for each\n"
    "// entry of `rows` and a column for each entry of `columns`.\n"
    "double Map_lookup( const double *rows, int rowCount, const double *columns, int columnCount, const double *values, double a, double b )\n"
    "{\n"
    "    int    r0, r1, c0, c1;\n"
    "    double f, g;\n"
    "    Map_locate( rows, rowCount, a, &r0, &r1, &f );\n"
    "    Map_locate( columns, columnCount, b, &c0, &c1, &g );\n"
    "    const double *low  = values + r0 * columnCount;\n"
    "    const double *high = values + r1 * columnCount;\n"
    "    return ( 1 - f ) * ( ( 1 - g ) * low[c0] + g * low[c1] ) + f * ( ( 1 - g ) * high[c0] + g * high[c1] );\n"
    "}\n";

static const char chronoTextBushing[] =
    "// A bushing (D62, D224): a copy of the mount's frame is fixed to each body as\n"
    "// assembled, and a spring and damper per axis hold the two copies together.\n"
    "// The axes are the left copy's. Both forces act at the right copy's origin, so\n"
    "// the loads on the two bodies balance.\n"
    "struct BushingLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    ChFramed   leftMount, rightMount;        // the copies, in the bodies' frames\n"
    "    ChVector3d stiffness, rotaryStiffness;   // N/m, N m/rad\n"
    "    ChVector3d damping, rotaryDamping;       // N s/m, N m s/rad\n"
    "\n"
    "    // `mount` is in the root frame, and the bodies are where they are assembled.\n"
    "    BushingLoad( std::shared_ptr<ChBody> left, std::shared_ptr<ChBody> right, const ChFramed &mount, const ChVector3d &k,\n"
    "                 const ChVector3d &kRotary, const ChVector3d &c, const ChVector3d &cRotary )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( left ), std::static_pointer_cast<ChLoadable>( right ) ),\n"
    "          stiffness( k ), rotaryStiffness( kRotary ), damping( c ), rotaryDamping( cRotary )\n"
    "    {\n"
    "        leftMount  = ChFramed( left->GetPos(), left->GetRot() ).TransformParentToLocal( mount );\n"
    "        rightMount = ChFramed( right->GetPos(), right->GetRot() ).TransformParentToLocal( mount );\n"
    "    }\n"
    "    BushingLoad *Clone() const override { return new BushingLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the stiffness and damping reach HHT's Newton steps\n"
    "\n"
    "    // A body's state is its position and rotation, then its linear velocity and\n"
    "    // its angular one, which is in its own frame. Q is laid out as the velocities.\n"
    "    void ComputeQ( ChState *x, ChStateDelta *w ) override\n"
    "    {\n"
    "        ChVector3d    position[2], velocity[2], spin[2];\n"
    "        ChQuaterniond rotation[2];\n"
    "        for ( int i = 0 ; i < 2 ; i++ )\n"
    "        {\n"
    "            auto body   = std::dynamic_pointer_cast<ChBody>( loadables[i] );\n"
    "            position[i] = x != nullptr ? ChVector3d( x->segment( 7 * i, 3 ) ) : body->GetPos();\n"
    "            rotation[i] = x != nullptr ? ChQuaterniond( x->segment( 7 * i + 3, 4 ) ) : body->GetRot();\n"
    "            velocity[i] = w != nullptr ? ChVector3d( w->segment( 6 * i, 3 ) ) : body->GetPosDt();\n"
    "            spin[i]     = rotation[i].Rotate( w != nullptr ? ChVector3d( w->segment( 6 * i + 3, 3 ) ) : body->GetAngVelLocal() );\n"
    "        }\n"
    "\n"
    "        // From each body's origin to the right copy's, and the left copy's axes.\n"
    "        ChVector3d    rightArm = rotation[1].Rotate( rightMount.GetPos() );\n"
    "        ChVector3d    leftArm  = position[1] + rightArm - position[0];\n"
    "        ChQuaterniond axes     = rotation[0] * leftMount.GetRot();\n"
    "\n"
    "        // The right copy's turn from the left one. q and -q are the same turn, and\n"
    "        // GetRotVec() takes the shorter way round, 180 degrees at most, from e0 >= 0.\n"
    "        ChQuaterniond turn = axes.GetConjugate() * rotation[1] * rightMount.GetRot();\n"
    "        if ( turn.e0() < 0 ) turn = -turn;\n"
    "\n"
    "        // How far the right copy has moved and turned, and how fast, as the left body sees it.\n"
    "        ChVector3d moved   = axes.RotateBack( leftArm - rotation[0].Rotate( leftMount.GetPos() ) );\n"
    "        ChVector3d turned  = turn.GetRotVec();\n"
    "        ChVector3d moving  = axes.RotateBack( velocity[1] + spin[1].Cross( rightArm ) - velocity[0] - spin[0].Cross( leftArm ) );\n"
    "        ChVector3d turning = axes.RotateBack( spin[1] - spin[0] );\n"
    "\n"
    "        // On the right body; the left gets the opposite at the same point.\n"
    "        ChVector3d force  = axes.Rotate( -( stiffness * moved + damping * moving ) );\n"
    "        ChVector3d torque = axes.Rotate( -( rotaryStiffness * turned + rotaryDamping * turning ) );\n"
    "        load_Q.segment( 0, 3 ) = ( -force ).eigen();\n"
    "        load_Q.segment( 3, 3 ) = rotation[0].RotateBack( -torque - leftArm.Cross( force ) ).eigen();\n"
    "        load_Q.segment( 6, 3 ) = force.eigen();\n"
    "        load_Q.segment( 9, 3 ) = rotation[1].RotateBack( torque + rightArm.Cross( force ) ).eigen();\n"
    "    }\n"
    "};\n";

// In <model>_chrono.h, before Model.
static const char chronoTextDifferential[] =
"// What an open differential adds to the shafts it joins (D51, D225): massless\n"
"// shafts, and the gears between them. Shaft speeds are absolute, and its law is\n"
"// relative to its case, so two of the shafts carry the case's own spin.\n"
"struct Differential\n"
"{\n"
"    std::shared_ptr<chrono::ChShaft> caseInput;   // the case's spin about the input's axis\n"
"    std::shared_ptr<chrono::ChShaft> caseOutput;  // and about the outputs'\n"
"    std::shared_ptr<chrono::ChShaft> pinion;      // the input's spin relative to the case\n"
"    std::shared_ptr<chrono::ChShaft> carrier;     // about the outputs' axis\n"
"    std::shared_ptr<chrono::ChShaftBodyRotation> caseInputTie;\n"
"    std::shared_ptr<chrono::ChShaftBodyRotation> caseOutputTie;\n"
"    std::shared_ptr<chrono::ChShaftsPlanetary> relative;    // pinion = input - caseInput\n"
"    std::shared_ptr<chrono::ChShaftsPlanetary> finalDrive;  // carrier - caseOutput = pinion / ratio\n"
"    std::shared_ptr<chrono::ChShaftsPlanetary> split;       // left + right = 2 carrier\n"
"};\n";

// In <model>_chrono.cpp. The inertia is CHRONO_MASSLESS_INERTIA.
static const char chronoTextDifferentialBuild[] =
"// One of a differential's own shafts: massless, but Chrono ignores a zero (U23).\n"
"std::shared_ptr<ChShaft> Differential_shaft( ChSystem &system, const std::string &name )\n"
"{\n"
"    auto shaft = chrono_types::make_shared<ChShaft>();\n"
"    shaft->SetName( name );\n"
"    shaft->SetInertia( 1e-06 );\n"
"    system.AddShaft( shaft );\n"
"    return shaft;\n"
"}\n"
"\n"
"// Tie a shaft to the case's spin about `axis`, in the case's frame.\n"
"std::shared_ptr<ChShaftBodyRotation> Differential_tie( ChSystem &system, std::shared_ptr<ChShaft> shaft, std::shared_ptr<ChBody> body,\n"
"                                                       const ChVector3d &axis )\n"
"{\n"
"    auto tie = chrono_types::make_shared<ChShaftBodyRotation>();\n"
"    tie->Initialize( shaft, body, axis );\n"
"    system.Add( tie );\n"
"    return tie;\n"
"}\n"
"\n"
"// r1 w1 + r2 w2 + r3 w3 = 0, on three shafts' speeds.\n"
"std::shared_ptr<ChShaftsPlanetary> Differential_gear( ChSystem &system, std::shared_ptr<ChShaft> shaft1, std::shared_ptr<ChShaft> shaft2,\n"
"                                                      std::shared_ptr<ChShaft> shaft3, double r1, double r2, double r3 )\n"
"{\n"
"    auto gear = chrono_types::make_shared<ChShaftsPlanetary>();\n"
"    gear->Initialize( shaft1, shaft2, shaft3 );\n"
"    gear->SetTransmissionRatios( r1, r2, r3 );\n"
"    system.Add( gear );\n"
"    return gear;\n"
"}\n"
"\n"
"// An open differential: relative to its case, left + right = 2 input / ratio.\n"
"// The case takes the reaction about both axes, through the shafts tied to it.\n"
"// Chrono's ChShaftsGearboxAngled turns the case the wrong way (U25).\n"
"void Differential_build( ChSystem &system, Differential *d, const std::string &name, std::shared_ptr<ChShaft> input, std::shared_ptr<ChShaft> left,\n"
"                         std::shared_ptr<ChShaft> right, std::shared_ptr<ChBody> body, const ChVector3d &axis, const ChVector3d &outputAxis, double ratio )\n"
"{\n"
"    d->caseInput     = Differential_shaft( system, name + \".caseInput\" );\n"
"    d->caseOutput    = Differential_shaft( system, name + \".caseOutput\" );\n"
"    d->pinion        = Differential_shaft( system, name + \".pinion\" );\n"
"    d->carrier       = Differential_shaft( system, name + \".carrier\" );\n"
"    d->caseInputTie  = Differential_tie( system, d->caseInput, body, axis );\n"
"    d->caseOutputTie = Differential_tie( system, d->caseOutput, body, outputAxis );\n"
"    d->relative      = Differential_gear( system, d->pinion, input, d->caseInput, -1, 1, -1 );\n"
"    d->finalDrive    = Differential_gear( system, d->carrier, d->caseOutput, d->pinion, -1, 1, 1 / ratio );\n"
"    d->split         = Differential_gear( system, d->carrier, left, right, -2, 1, 1 );\n"
"}\n";

static const char chronoTextEngine[] =
    "// An engine's torque: on its shaft, and the opposite on its case, about an\n"
    "// axis fixed in the case (D50, D57). `spin` is the shaft's, relative to the case.\n"
    "struct EngineLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    const Model *model;\n"
    "    double ( *torque )( const Model *model, double t, double spin );\n"
    "    ChVector3d axis;                         // in the case's frame\n"
    "\n"
    "    EngineLoad( const Model *m, std::shared_ptr<ChShaft> shaft, std::shared_ptr<ChBody> engineCase, const ChVector3d &a,\n"
    "                double ( *law )( const Model *, double, double ) )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( shaft ), std::static_pointer_cast<ChLoadable>( engineCase ) ),\n"
    "          model( m ), torque( law ), axis( a )\n"
    "    {\n"
    "    }\n"
    "    EngineLoad *Clone() const override { return new EngineLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the torque's slope reaches HHT's Newton steps\n"
    "\n"
    "    // The speeds are the shaft's one, then the case's linear three and its\n"
    "    // angular three, which are in its own frame. Q is laid out the same way.\n"
    "    void ComputeQ( ChState *, ChStateDelta *w ) override\n"
    "    {\n"
    "        double     shaft = w != nullptr ? ( *w )( 0 ) : std::dynamic_pointer_cast<ChShaft>( loadables[0] )->GetPosDt();\n"
    "        ChVector3d turn  = w != nullptr ? ChVector3d( ( *w )( 4 ), ( *w )( 5 ), ( *w )( 6 ) )\n"
    "                                        : std::dynamic_pointer_cast<ChBody>( loadables[1] )->GetAngVelLocal();\n"
    "        double     value = torque( model, GetChTime(), shaft - turn.Dot( axis ) );\n"
    "        load_Q.setZero();\n"
    "        load_Q( 0 ) = value;\n"
    "        load_Q( 4 ) = -value * axis.x();\n"
    "        load_Q( 5 ) = -value * axis.y();\n"
    "        load_Q( 6 ) = -value * axis.z();\n"
    "    }\n"
    "};\n";

static const char chronoTextConverter[] =
    "// One of a torque converter's curves, over the speed ratio.\n"
    "struct ConverterCurve\n"
    "{\n"
    "    const double *ratios;\n"
    "    const double *values;\n"
    "    int           count;\n"
    "};\n"
    "\n"
    "double ConverterCurve_read( const ConverterCurve &curve, double ratio )\n"
    "{\n"
    "    int    i, j;\n"
    "    double f;\n"
    "    Map_locate( curve.ratios, curve.count, ratio, &i, &j, &f );\n"
    "    return ( 1 - f ) * curve.values[i] + f * curve.values[j];\n"
    "}\n"
    "\n"
    "// Torque over speed squared, 1 / K^2. From the curve's last point it falls in a\n"
    "// straight line to zero at a ratio of 1, where nothing slips (D227).\n"
    "double ConverterCurve_capacity( const ConverterCurve &curve, double ratio )\n"
    "{\n"
    "    double last = curve.ratios[curve.count - 1];\n"
    "    double fade = ratio > last ? ( 1 - ratio ) / ( 1 - last ) : 1;\n"
    "    double k    = ConverterCurve_read( curve, ratio );\n"
    "    return fade / ( k * k );\n"
    "}\n"
    "\n"
    "// A torque converter (D58, D227), between its pump's shaft, its turbine's and its\n"
    "// case, about an axis fixed in the case. The speeds in its law are relative to\n"
    "// the case, which takes what the two shafts leave.\n"
    "struct ConverterLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    ChVector3d     axis;                     // in the case's frame\n"
    "    ConverterCurve capacity, coastCapacity;  // rad/s per (N m)^(1/2)\n"
    "    ConverterCurve torqueRatio;\n"
    "\n"
    "    ConverterLoad( std::shared_ptr<ChShaft> pump, std::shared_ptr<ChShaft> turbine, std::shared_ptr<ChBody> converterCase, const ChVector3d &a,\n"
    "                   const ConverterCurve &drive, const ConverterCurve &coast, const ConverterCurve &gain )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( pump ), std::static_pointer_cast<ChLoadable>( turbine ),\n"
    "                                std::static_pointer_cast<ChLoadable>( converterCase ) ),\n"
    "          axis( a ), capacity( drive ), coastCapacity( coast ), torqueRatio( gain )\n"
    "    {\n"
    "    }\n"
    "    ConverterLoad *Clone() const override { return new ConverterLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the torques' slopes reach HHT's Newton steps\n"
    "\n"
    "    // The speeds are the two shafts' one each, then the case's linear three and\n"
    "    // its angular three, which are in its own frame. Q is laid out the same way.\n"
    "    void ComputeQ( ChState *, ChStateDelta *w ) override\n"
    "    {\n"
    "        double     speed[2];\n"
    "        for ( int i = 0 ; i < 2 ; i++ ) speed[i] = w != nullptr ? ( *w )( i ) : std::dynamic_pointer_cast<ChShaft>( loadables[i] )->GetPosDt();\n"
    "        ChVector3d turn  = w != nullptr ? ChVector3d( ( *w )( 5 ), ( *w )( 6 ), ( *w )( 7 ) )\n"
    "                                        : std::dynamic_pointer_cast<ChBody>( loadables[2] )->GetAngVelLocal();\n"
    "        double     pump      = speed[0] - turn.Dot( axis );\n"
    "        double     turbine   = speed[1] - turn.Dot( axis );\n"
    "        double     onPump    = 0;\n"
    "        double     onTurbine = 0;\n"
    "        if ( pump >= turbine && pump > 0 )       // drive\n"
    "        {\n"
    "            double ratio = turbine / pump;\n"
    "            onPump    = -ConverterCurve_capacity( capacity, ratio ) * pump * pump;\n"
    "            onTurbine = -ConverterCurve_read( torqueRatio, ratio ) * onPump;\n"
    "        }\n"
    "        else if ( turbine > pump && turbine > 0 )    // coast: the stator runs free, so there is no gain\n"
    "        {\n"
    "            onPump    = ConverterCurve_capacity( coastCapacity, pump / turbine ) * turbine * turbine;\n"
    "            onTurbine = -onPump;\n"
    "        }\n"
    "        double onCase = -( onPump + onTurbine );\n"
    "        load_Q.setZero();\n"
    "        load_Q( 0 ) = onPump;\n"
    "        load_Q( 1 ) = onTurbine;\n"
    "        load_Q( 5 ) = onCase * axis.x();\n"
    "        load_Q( 6 ) = onCase * axis.y();\n"
    "        load_Q( 7 ) = onCase * axis.z();\n"
    "    }\n"
    "};\n";

static const char chronoTextStickSlip[] =
    "// Dry friction, sticking or slipping (D75, D76). While it sticks, a stiff spring\n"
    "// and damper hold the two sides together; while it slips, it pulls with its whole\n"
    "// limit. It twists 1e-4 rad at full capacity, and doesn't creep. Chrono's own\n"
    "// ChShaftsClutch needs an iterative solver: under a direct one it never slips.\n"
    "struct StickSlip\n"
    "{\n"
    "    double capacity;                         // N m\n"
    "    double stiffness, damping;               // N m/rad, N m s/rad\n"
    "    int    mode   = 0;                       // 0 sticks; +1 and -1 slip, by the slip speed's sign\n"
    "    int    flips  = 0;                       // the mode's changes in this step\n"
    "    double limit  = 0;                       // N m: the capacity times the command\n"
    "    double anchor = 0;                       // where the spring is at rest, rad\n"
    "    double angle  = 0;                       // the relative angle last seen\n"
    "    double speed  = 0;                       // and speed, rad/s\n"
    "    double time   = 0;\n"
    "    bool   frozen = false;                   // keep this mode and limit, while accelerations are found\n"
    "\n"
    "    explicit StickSlip( double c ) : capacity( c ), stiffness( c / 1e-4 ), damping( 0.01 * stiffness ) {}\n"
    "\n"
    "    double spring( double x, double v ) const { return stiffness * remainder( x - anchor, 2 * CH_PI ) + damping * v; }\n"
    "\n"
    "    // The torque that the first side puts on the second.\n"
    "    double torque( double x, double v ) const { return limit == 0 ? 0 : mode != 0 ? mode * limit : spring( x, v ); }\n"
    "\n"
    "    // Each of HHT's iterations gives a new relative angle and speed. Choose the\n"
    "    // mode there, once, so that its Jacobian and its forces agree on it.\n"
    "    void choose( double t, double x, double v, double command )\n"
    "    {\n"
    "        speed = v;\n"
    "        if ( frozen )\n"
    "        {\n"
    "            angle = x;\n"
    "            return;\n"
    "        }\n"
    "        double newLimit = capacity * fmin( fmax( command, 0 ), 1 );    // held to 0 to 1 (D230)\n"
    "        if ( t < time )                      // back to the start, from finding its accelerations\n"
    "        {\n"
    "            mode   = 0;\n"
    "            flips  = 0;\n"
    "            anchor = x;\n"
    "            time   = t;\n"
    "        }\n"
    "        else if ( t > time + 1e-9 )          // a new step: the last one is done\n"
    "        {\n"
    "            if ( mode != 0 ) anchor = angle - mode * limit / stiffness;\n"
    "            flips = 0;\n"
    "            time  = t;\n"
    "        }\n"
    "        else if ( flips < 8 )                // enough to settle, and it can't cycle for ever\n"
    "        {\n"
    "            if ( t == 0 || limit == 0 ) anchor = x;    // nothing is wound up at the start, nor while it's open\n"
    "            int    was  = mode;\n"
    "            double hold = spring( x, v );\n"
    "            if ( mode != 0 )                                 mode = mode * v < 0 ? 0 : mode;\n"
    "            else if ( fabs( hold ) > newLimit * ( 1 + 1e-9 ) ) mode = hold > 0 ? 1 : -1;\n"
    "            if ( mode != was ) flips++;\n"
    "        }\n"
    "        angle = x;\n"
    "        limit = newLimit;\n"
    "    }\n"
    "};\n";

static const char chronoTextClutch[] =
    "// A clutch (D74): friction between two shafts, whose axes point the same way.\n"
    "struct ClutchLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    const Model *model;\n"
    "    double ( *command )( const Model *model, double t );\n"
    "    StickSlip friction;\n"
    "\n"
    "    ClutchLoad( const Model *m, std::shared_ptr<ChShaft> a, std::shared_ptr<ChShaft> b, double capacity, double ( *cmd )( const Model *, double ) )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( a ), std::static_pointer_cast<ChLoadable>( b ) ),\n"
    "          model( m ), command( cmd ), friction( capacity )\n"
    "    {\n"
    "    }\n"
    "    ClutchLoad *Clone() const override { return new ClutchLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the spring and damper reach HHT's Newton steps\n"
    "\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        auto a = std::dynamic_pointer_cast<ChShaft>( loadables[0] );\n"
    "        auto b = std::dynamic_pointer_cast<ChShaft>( loadables[1] );\n"
    "        friction.choose( t, a->GetPos() - b->GetPos(), a->GetPosDt() - b->GetPosDt(), command( model, t ) );\n"
    "        ChLoadCustomMultiple::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    void ComputeQ( ChState *x, ChStateDelta *w ) override\n"
    "    {\n"
    "        auto   a     = std::dynamic_pointer_cast<ChShaft>( loadables[0] );\n"
    "        auto   b     = std::dynamic_pointer_cast<ChShaft>( loadables[1] );\n"
    "        double angle = x != nullptr ? ( *x )( 0 ) - ( *x )( 1 ) : a->GetPos() - b->GetPos();\n"
    "        double speed = w != nullptr ? ( *w )( 0 ) - ( *w )( 1 ) : a->GetPosDt() - b->GetPosDt();\n"
    "        load_Q( 1 ) = friction.torque( angle, speed );\n"
    "        load_Q( 0 ) = -load_Q( 1 );\n"
    "    }\n"
    "};\n";

static const char chronoTextBrake[] =
    "// A brake (D76, D228): friction between a wheel and its carrier, about an axis\n"
    "// fixed in the wheel. The torques on the two bodies are equal and opposite.\n"
    "struct BrakeLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    const Model *model;\n"
    "    double ( *command )( const Model *model, double t );\n"
    "    ChVector3d axis;                         // in the wheel's frame\n"
    "    StickSlip  friction;\n"
    "\n"
    "    BrakeLoad( const Model *m, std::shared_ptr<ChBody> wheel, std::shared_ptr<ChBody> carrier, const ChVector3d &a, double capacity,\n"
    "               double ( *cmd )( const Model *, double ) )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( wheel ), std::static_pointer_cast<ChLoadable>( carrier ) ),\n"
    "          model( m ), command( cmd ), axis( a ), friction( capacity )\n"
    "    {\n"
    "    }\n"
    "    BrakeLoad *Clone() const override { return new BrakeLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the spring and damper reach HHT's Newton steps\n"
    "\n"
    "    // How far the wheel has turned about the axis, as the carrier sees it, and how\n"
    "    // fast. The angular velocities are each in its own body's frame.\n"
    "    void slip( const ChQuaterniond rotation[2], const ChVector3d spin[2], double *angle, double *speed ) const\n"
    "    {\n"
    "        ChQuaterniond turn = rotation[1].GetConjugate() * rotation[0];\n"
    "        *angle = 2 * atan2( turn.GetVector().Dot( axis ), turn.e0() );\n"
    "        *speed = spin[0].Dot( axis ) - rotation[1].Rotate( spin[1] ).Dot( rotation[0].Rotate( axis ) );\n"
    "    }\n"
    "\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        auto          wheel       = std::dynamic_pointer_cast<ChBody>( loadables[0] );\n"
    "        auto          carrier     = std::dynamic_pointer_cast<ChBody>( loadables[1] );\n"
    "        ChQuaterniond rotation[2] = { wheel->GetRot(), carrier->GetRot() };\n"
    "        ChVector3d    spin[2]     = { wheel->GetAngVelLocal(), carrier->GetAngVelLocal() };\n"
    "        double        angle, speed;\n"
    "        slip( rotation, spin, &angle, &speed );\n"
    "        friction.choose( t, angle, speed, command( model, t ) );\n"
    "        ChLoadCustomMultiple::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    // A body's state is its position and rotation, then its linear velocity and\n"
    "    // its angular one, which is in its own frame. Q is laid out as the velocities.\n"
    "    void ComputeQ( ChState *x, ChStateDelta *w ) override\n"
    "    {\n"
    "        ChQuaterniond rotation[2];\n"
    "        ChVector3d    spin[2];\n"
    "        for ( int i = 0 ; i < 2 ; i++ )\n"
    "        {\n"
    "            auto body   = std::dynamic_pointer_cast<ChBody>( loadables[i] );\n"
    "            rotation[i] = x != nullptr ? ChQuaterniond( x->segment( 7 * i + 3, 4 ) ) : body->GetRot();\n"
    "            spin[i]     = w != nullptr ? ChVector3d( w->segment( 6 * i + 3, 3 ) ) : body->GetAngVelLocal();\n"
    "        }\n"
    "        double angle, speed;\n"
    "        slip( rotation, spin, &angle, &speed );\n"
    "        ChVector3d torque = axis * friction.torque( angle, speed );    // on the carrier, in the wheel's frame\n"
    "        load_Q.setZero();\n"
    "        load_Q.segment( 3, 3 ) = ( -torque ).eigen();\n"
    "        load_Q.segment( 9, 3 ) = rotation[1].RotateBack( rotation[0].Rotate( torque ) ).eigen();\n"
    "    }\n"
    "};\n";

static const char chronoTextGear[] =
    "// A transmission that can slip (D59, D232): friction between its input and what\n"
    "// its output's speed, times the ratio, asks of it. Both speeds are relative to\n"
    "// its case, which takes the torque that the two shafts leave. The case is a\n"
    "// massless shaft that turns with it, about the transmission's axis.\n"
    "struct GearLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    const Model *model;\n"
    "    double ( *ratioNow )( const Model *model, double t );\n"
    "    double    ratio = 0;                     // input / output; 0 before the first gear\n"
    "    StickSlip friction;\n"
    "\n"
    "    GearLoad( const Model *m, std::shared_ptr<ChShaft> input, std::shared_ptr<ChShaft> output, std::shared_ptr<ChShaft> gearCase, double capacity,\n"
    "              double ( *now )( const Model *, double ) )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( input ), std::static_pointer_cast<ChLoadable>( output ),\n"
    "                                std::static_pointer_cast<ChLoadable>( gearCase ) ),\n"
    "          model( m ), ratioNow( now ), friction( capacity )\n"
    "    {\n"
    "    }\n"
    "    GearLoad *Clone() const override { return new GearLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the spring and damper reach HHT's Newton steps\n"
    "\n"
    "    double slip( double input, double output, double gearCase ) const { return input - gearCase - ratio * ( output - gearCase ); }\n"
    "    void   slip( double *angle, double *speed ) const\n"
    "    {\n"
    "        auto input    = std::dynamic_pointer_cast<ChShaft>( loadables[0] );\n"
    "        auto output   = std::dynamic_pointer_cast<ChShaft>( loadables[1] );\n"
    "        auto gearCase = std::dynamic_pointer_cast<ChShaft>( loadables[2] );\n"
    "        *angle = slip( input->GetPos(), output->GetPos(), gearCase->GetPos() );\n"
    "        *speed = slip( input->GetPosDt(), output->GetPosDt(), gearCase->GetPosDt() );\n"
    "    }\n"
    "\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        double now  = ratioNow( model, t );\n"
    "        bool   same = now == ratio;\n"
    "        double angle, speed;\n"
    "        ratio = now;\n"
    "        slip( &angle, &speed );\n"
    "        if ( !same )                         // another gear takes hold where it is, with nothing wound up\n"
    "        {\n"
    "            friction.mode   = 0;\n"
    "            friction.flips  = 0;\n"
    "            friction.anchor = angle;\n"
    "        }\n"
    "        friction.choose( t, angle, speed, 1 );\n"
    "        ChLoadCustomMultiple::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    void ComputeQ( ChState *x, ChStateDelta *w ) override\n"
    "    {\n"
    "        double angle, speed;\n"
    "        slip( &angle, &speed );\n"
    "        if ( x != nullptr ) angle = slip( ( *x )( 0 ), ( *x )( 1 ), ( *x )( 2 ) );\n"
    "        if ( w != nullptr ) speed = slip( ( *w )( 0 ), ( *w )( 1 ), ( *w )( 2 ) );\n"
    "        double torque = friction.torque( angle, speed );\n"
    "        load_Q( 0 ) = -torque;\n"
    "        load_Q( 1 ) = ratio * torque;\n"
    "        load_Q( 2 ) = ( 1 - ratio ) * torque;\n"
    "    }\n"
    "};\n";

static const char chronoTextFsm[] =
    "// One sample of an fsm in one of its states: take the transition whose guard is\n"
    "// true, if one is. Two at once are an error (D157).\n"
    "int Fsm_take( const char *fsm, const char *stateName, int state, const bool guards[], const char *const texts[], const int targets[], int count, double t )\n"
    "{\n"
    "    int taken = -1;\n"
    "    for ( int i = 0 ; i < count ; i++ )\n"
    "    {\n"
    "        if ( !guards[i] ) continue;\n"
    "        if ( taken >= 0 )\n"
    "        {\n"
    "            throw std::runtime_error( std::string( \"the fsm '\" ) + fsm + \"', in state '\" + stateName + \"' at t = \" + std::to_string( t ) +\n"
    "                                      \" s, has two guards that are true: '\" + texts[taken] + \"' and '\" + texts[i] + \"' (D157)\" );\n"
    "        }\n"
    "        taken = i;\n"
    "    }\n"
    "    return taken >= 0 ? targets[taken] : state;\n"
    "}\n";

static const char chronoTextShift[] =
    "// One sample of a shift_logic: up or down one gear, or neither (D68, D233).\n"
    "int Shift_take( int gear, double speed, const double up[], const double down[], int count )\n"
    "{\n"
    "    if ( gear <= count && speed > up[gear - 1] ) return gear + 1;\n"
    "    if ( gear > 1 && speed < down[gear - 2] ) return gear - 1;\n"
    "    return gear;\n"
    "}\n";

static const char chronoTextPidState[] =
    "// What a sampled pid holds between its samples.\n"
    "struct PidState\n"
    "{\n"
    "    double output;\n"
    "    double integral  = 0;\n"
    "    double error     = 0;                    // at the last sample\n"
    "    double inputs[5] = {};                   // the last ones, newest first\n"
    "    int    count     = 0;                    // how many of them there are\n"
    "\n"
    "    explicit PidState( double held ) : output( held ) {}\n"
    "};\n";

static const char chronoTextPid[] =
    "// A pid's gains and limits, in SI (D79, D235).\n"
    "struct PidGains\n"
    "{\n"
    "    double kp, ki, kd;\n"
    "    double low, high;\n"
    "};\n"
    "\n"
    "double Pid_limit( const PidGains &g, double output )\n"
    "{\n"
    "    return output > g.high ? g.high : output < g.low ? g.low : output;\n"
    "}\n";

static const char chronoTextPidSample[] =
    "// The slope at the newest of up to five inputs: that of the parabola fitted to\n"
    "// them by least squares, or of the line through two (D236).\n"
    "double Pid_slope( const double inputs[5], int count, double period )\n"
    "{\n"
    "    static const double weights[6][5] =      // newest first; each row is over its divisor\n"
    "    {\n"
    "        {}, {}, { 1, -1 }, { 3, -4, 1 }, { 21, -13, -17, 9 }, { 54, -13, -40, -27, 26 },\n"
    "    };\n"
    "    static const double divisors[6] = { 1, 1, 1, 2, 20, 70 };\n"
    "    double sum = 0;\n"
    "    for ( int i = 0 ; i < count ; i++ ) sum += weights[count][i] * inputs[i];\n"
    "    return sum / ( divisors[count] * period );\n"
    "}\n"
    "\n"
    "// One sample of a pid (D235). The integral grows by the mean of this error and\n"
    "// the last, but not while the output is at a limit and that would push it further past.\n"
    "// Says whether the output changed.\n"
    "bool Pid_take( const PidGains &g, double period, double input, double setpoint, PidState *p )\n"
    "{\n"
    "    double error  = setpoint - input;\n"
    "    double growth = p->count > 0 ? g.ki * period * ( error + p->error ) / 2 : 0;\n"
    "    p->error = error;\n"
    "    for ( int i = 4 ; i > 0 ; i-- ) p->inputs[i] = p->inputs[i - 1];\n"
    "    p->inputs[0] = input;\n"
    "    if ( p->count < 5 ) p->count++;\n"
    "\n"
    "    double rest   = g.kp * error - g.kd * Pid_slope( p->inputs, p->count, period );\n"
    "    double output = rest + p->integral;\n"
    "    bool   paused = ( output >= g.high && growth > 0 ) || ( output <= g.low && growth < 0 );\n"
    "    if ( !paused ) p->integral += growth;\n"
    "    double was = p->output;\n"
    "    p->output = Pid_limit( g, rest + p->integral );\n"
    "    return p->output != was;\n"
    "}\n";

static const char chronoTextPidLoad[] =
    "// A continuous pid's integral, solved along with the motion (D70, D235). It's the\n"
    "// speed of a shaft of unit inertia that is no part of the driveline, so this\n"
    "// torque is the rate that it grows at: ki times the error, but not while the\n"
    "// output is at a limit and that would push it further past.\n"
    "struct PidLoad : public ChLoadCustom\n"
    "{\n"
    "    enum Mode\n"
    "    {\n"
    "        GROWS,\n"
    "        AT_LIMIT,                            // it grows just enough to keep the output there\n"
    "        PAUSED,                              // the output would be past the limit without it\n"
    "    };\n"
    "\n"
    "    const Model    *model;\n"
    "    const PidGains &gains;\n"
    "    double ( *errorNow )( const Model *model, double t );\n"
    "    Mode   mode  = GROWS;\n"
    "    int    flips = 0;                        // the mode's changes in this step\n"
    "    double time  = 0;\n"
    "    double rate  = 0;                        // ki times the error\n"
    "    double full  = 0;                        // the integral that puts the output at the limit\n"
    "\n"
    "    PidLoad( const Model *m, std::shared_ptr<ChShaft> integral, const PidGains &g, double ( *error )( const Model *, double ) )\n"
    "        : ChLoadCustom( integral ), model( m ), gains( g ), errorNow( error )\n"
    "    {\n"
    "    }\n"
    "    PidLoad *Clone() const override { return new PidLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // at a limit, the rate depends steeply on the integral\n"
    "\n"
    "    // Within 1e-6 s of the limit's own value.\n"
    "    double pull( double integral ) const { return ( full - integral ) / 1e-6; }\n"
    "\n"
    "    // Each of HHT's iterations gives a new state. Choose the mode there, once, so\n"
    "    // that its Jacobian and its rate agree on it.\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        double error    = errorNow( model, t );\n"
    "        double integral = std::dynamic_pointer_cast<ChShaft>( loadable )->GetPosDt();\n"
    "        rate = gains.ki * error;\n"
    "        double side = rate < 0 ? -1 : 1;\n"
    "        full = ( rate < 0 ? gains.low : gains.high ) - gains.kp * error;\n"
    "        if ( fabs( t - time ) > 1e-9 )       // a new step\n"
    "        {\n"
    "            flips = 0;\n"
    "            time  = t;\n"
    "        }\n"
    "        if ( flips < 8 )                     // enough to settle, and it can't cycle for ever\n"
    "        {\n"
    "            Mode   was   = mode;\n"
    "            double past  = side * ( integral - full );\n"
    "            double needs = side * pull( integral );\n"
    "            if      ( mode == GROWS && past > 0 )   mode = AT_LIMIT;\n"
    "            else if ( mode == PAUSED && past < 0 )  mode = AT_LIMIT;\n"
    "            else if ( mode == AT_LIMIT )            mode = needs < 0 ? PAUSED : needs > side * rate ? GROWS : AT_LIMIT;\n"
    "            if ( mode != was ) flips++;\n"
    "        }\n"
    "        ChLoadCustom::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    void ComputeQ( ChState *, ChStateDelta *w ) override\n"
    "    {\n"
    "        double integral = w != nullptr ? ( *w )( 0 ) : std::dynamic_pointer_cast<ChShaft>( loadable )->GetPosDt();\n"
    "        load_Q( 0 ) = mode == GROWS ? rate : mode == PAUSED ? 0 : pull( integral );\n"
    "    }\n"
    "};\n";

static const char chronoTextDue[] =
    "// Is a controller's next sample due? Samples are at 0, period, 2 period, ... Two\n"
    "// times within this many seconds are the same instant, as steps add up inexactly.\n"
    "const double SAME_INSTANT = 1e-8;\n"
    "\n"
    "bool Sample_isDue( long long *samples, double period, double t )\n"
    "{\n"
    "    if ( (double)*samples * period > t + SAME_INSTANT ) return false;\n"
    "    *samples = (long long)floor( ( t + SAME_INSTANT ) / period ) + 1;\n"
    "    return true;\n"
    "}\n";

static const char chronoTextRequire[] =
    "// A signal with no `default:` must have a finite value (D73).\n"
    "void Signal_require( double value, const char *name, double t )\n"
    "{\n"
    "    if ( isfinite( value ) ) return;\n"
    "    throw std::runtime_error( std::string( name ) + \" is undefined at t = \" + std::to_string( t ) + \" s, and has no default (D73)\" );\n"
    "}\n";

static const char chronoTextStart[] =
    "void start( ChSystem &system )\n"
    "{\n"
    "    // Chrono's acceleration-level assembly finds them by finite differences,\n"
    "    // which moves the state a little: keep the accelerations, and put the\n"
    "    // positions and velocities back exactly.\n"
    "    system.Setup();\n"
    "    system.Update();\n"
    "    ChState      x( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta v( system.GetNumCoordsVelLevel(), &system );\n"
    "    ChStateDelta a( system.GetNumCoordsVelLevel(), &system );\n"
    "    double       t = 0;\n"
    "    system.StateGather( x, v, t );\n"
    "    system.DoAssembly( AssemblyAnalysis::Level::ACCELERATION );\n"
    "    system.StateGatherAcceleration( a );\n"
    "    system.StateScatter( x, v, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "    system.StateScatterAcceleration( a );\n"
    "}\n";

static const char chronoTextCleanVelocities[] =
    "// The speeds a moment dt from now, under the forces now and on the constraints as\n"
    "// they will be then. It solves for them directly. start()'s way takes a small\n"
    "// implicit step, which damps a part with almost no inertia (U29).\n"
    "static ChStateDelta speedsAfter( ChSystem &system, double dt )\n"
    "{\n"
    "    system.Setup();\n"
    "    system.Update();\n"
    "    ChState           x( system.GetNumCoordsPosLevel(), &system ), later( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta      v( system.GetNumCoordsVelLevel(), &system ), speeds( system.GetNumCoordsVelLevel(), &system );\n"
    "    ChVectorDynamic<> momentum  = ChVectorDynamic<>::Zero( system.GetNumCoordsVelLevel() );\n"
    "    ChVectorDynamic<> none      = ChVectorDynamic<>::Zero( system.GetNumConstraints() );\n"
    "    ChVectorDynamic<> reactions = none;\n"
    "    double            t         = 0;\n"
    "    system.StateGather( x, v, t );\n"
    "    system.LoadResidual_Mv( momentum, v, 1 );\n"
    "    system.LoadResidual_F( momentum, dt );\n"
    "    ChStateDelta moved = v;\n"
    "    moved *= dt;\n"
    "    system.StateIncrementX( later, x, moved );\n"
    "    system.StateSolveCorrection( speeds, reactions, momentum, none, 1, 0, 0, later, v, t, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true );\n"
    "    system.StateScatter( x, v, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "    return speeds;\n"
    "}\n"
    "\n"
    "// Put the velocities exactly on the constraints. HHT leaves a small error, which\n"
    "// would otherwise read as a large acceleration.\n"
    "static void cleanVelocities( ChSystem &system )\n"
    "{\n"
    "    ChState      x( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta v( system.GetNumCoordsVelLevel(), &system );\n"
    "    double       t     = 0;\n"
    "    ChStateDelta clean = speedsAfter( system, 0 );\n"
    "    system.StateGather( x, v, t );\n"
    "    system.StateScatter( x, clean, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "}\n"
    "\n"
    "// Find the accelerations now, and leave them in the system.\n"
    "static void findAccelerations( ChSystem &system )\n"
    "{\n"
    "    const double dt = 1e-6;\n"
    "    ChState      x( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta v( system.GetNumCoordsVelLevel(), &system );\n"
    "    double       t = 0;\n"
    "    ChStateDelta a = speedsAfter( system, dt );\n"
    "    system.StateGather( x, v, t );\n"
    "    a -= v;\n"
    "    a *= 1 / dt;\n"
    "    system.StateScatterAcceleration( a );\n"
    "}\n";

static const char chronoTextRestart[] =
    "// A sample has changed something, so the accelerations jump. Find them again:\n"
    "// HHT reads them, and with the old ones the change comes half a step late (U28).\n"
    "static void restart( ChSystem &system )\n"
    "{\n"
    "    system.Update();                         // the new outputs\n"
    "    cleanVelocities( system );\n"
    "    findAccelerations( system );\n"
    "}\n";

static const char chronoTextRestartFriction[] =
    "// How fast each friction device's slip speeds up with these torques between its\n"
    "// sides. The accelerations that go with them are left in the system.\n"
    "static ChVectorDynamic<> slipRates( ChSystem &system, const std::vector<StickSlip *> &frictions, const ChVectorDynamic<> &torques )\n"
    "{\n"
    "    const double dt = 1e-6;\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ )\n"
    "    {\n"
    "        frictions[i]->mode  = 1;\n"
    "        frictions[i]->limit = torques( i );\n"
    "    }\n"
    "    findAccelerations( system );\n"
    "    ChState      x( system.GetNumCoordsPosLevel(), &system ), later( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta v( system.GetNumCoordsVelLevel(), &system );\n"
    "    ChStateDelta a( system.GetNumCoordsVelLevel(), &system );\n"
    "    double       t = 0;\n"
    "    system.StateGather( x, v, t );\n"
    "    system.StateGatherAcceleration( a );\n"
    "    ChVectorDynamic<> rates( frictions.size() );\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ ) rates( i ) = -frictions[i]->speed;\n"
    "\n"
    "    ChStateDelta moved = v;\n"
    "    moved *= dt;\n"
    "    system.StateIncrementX( later, x, moved );\n"
    "    ChStateDelta faster = v;\n"
    "    faster += dt * a;\n"
    "    system.StateScatter( later, faster, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ ) rates( i ) = ( rates( i ) + frictions[i]->speed ) / dt;\n"
    "    system.StateScatter( x, v, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "    system.StateScatterAcceleration( a );\n"
    "    return rates;\n"
    "}\n"
    "\n"
    "// Find the torque that each device that holds takes to keep its slip as it is.\n"
    "// The slips' rates are linear in the torques.\n"
    "static void solveHeld( ChSystem &system, const std::vector<StickSlip *> &frictions, const std::vector<double> &limits, const std::vector<int> &modes,\n"
    "                       ChVectorDynamic<> &torques )\n"
    "{\n"
    "    ChVectorDynamic<>   rates = slipRates( system, frictions, torques );\n"
    "    std::vector<size_t> held;\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ )\n"
    "    {\n"
    "        if ( modes[i] == 0 && limits[i] > 0 ) held.push_back( i );\n"
    "    }\n"
    "    if ( held.empty() ) return;\n"
    "    ChMatrixDynamic<> response( held.size(), held.size() );\n"
    "    ChVectorDynamic<> wanted( held.size() );\n"
    "    for ( size_t j = 0 ; j < held.size() ; j++ )\n"
    "    {\n"
    "        ChVectorDynamic<> more = torques;\n"
    "        more( held[j] ) += limits[held[j]];\n"
    "        ChVectorDynamic<> with = slipRates( system, frictions, more );\n"
    "        for ( size_t i = 0 ; i < held.size() ; i++ ) response( i, j ) = with( held[i] ) - rates( held[i] );\n"
    "        wanted( j ) = -rates( held[j] );\n"
    "    }\n"
    "    ChVectorDynamic<> change = response.completeOrthogonalDecomposition().solve( wanted );    // the least, when two hold the same thing\n"
    "    for ( size_t j = 0 ; j < held.size() ; j++ ) torques( held[j] ) += change( j ) * limits[held[j]];\n"
    "    slipRates( system, frictions, torques );\n"
    "}\n"
    "\n"
    "// Find the torque that each friction device takes now. One that holds takes what\n"
    "// keeps its slip at zero, unless that is beyond its limit, and then it slips. The\n"
    "// accelerations that go with them are left in the system.\n"
    "static void hold( ChSystem &system, const std::vector<StickSlip *> &frictions, const std::vector<double> &limits, std::vector<int> &modes,\n"
    "                  ChVectorDynamic<> &torques )\n"
    "{\n"
    "    size_t n = frictions.size();\n"
    "    for ( ;; )\n"
    "    {\n"
    "        for ( size_t i = 0 ; i < n ; i++ ) torques( i ) = modes[i] * limits[i];\n"
    "        solveHeld( system, frictions, limits, modes, torques );\n"
    "        size_t worst  = n;\n"
    "        double excess = 1;\n"
    "        for ( size_t i = 0 ; i < n ; i++ )\n"
    "        {\n"
    "            if ( modes[i] != 0 || limits[i] == 0 || fabs( torques( i ) ) <= excess * limits[i] ) continue;\n"
    "            excess = fabs( torques( i ) ) / limits[i];\n"
    "            worst  = i;\n"
    "        }\n"
    "        if ( worst == n ) return;\n"
    "        modes[worst] = torques( worst ) > 0 ? 1 : -1;\n"
    "    }\n"
    "}\n"
    "\n"
    "// Change every speed by this much.\n"
    "static void addSpeeds( ChSystem &system, const ChStateDelta &change )\n"
    "{\n"
    "    ChState      x( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta v( system.GetNumCoordsVelLevel(), &system );\n"
    "    double       t = 0;\n"
    "    system.StateGather( x, v, t );\n"
    "    v += change;\n"
    "    system.StateScatter( x, v, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "}\n"
    "\n"
    "// How much the speeds change in a moment dt. An implicit step follows a force that\n"
    "// depends on a speed, as a converter's does, however light the part it acts on.\n"
    "static ChStateDelta speedChange( ChSystem &system, double dt, bool implicit )\n"
    "{\n"
    "    ChState           x( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta      v( system.GetNumCoordsVelLevel(), &system ), change( system.GetNumCoordsVelLevel(), &system );\n"
    "    ChVectorDynamic<> impulse   = ChVectorDynamic<>::Zero( system.GetNumCoordsVelLevel() );\n"
    "    ChVectorDynamic<> none      = ChVectorDynamic<>::Zero( system.GetNumConstraints() );\n"
    "    ChVectorDynamic<> reactions = none;\n"
    "    double            t         = 0;\n"
    "    system.StateGather( x, v, t );\n"
    "    system.LoadResidual_F( impulse, dt );\n"
    "    system.StateSolveCorrection( change, reactions, impulse, none, 1, implicit ? -dt : 0, 0, x, v, t, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true );\n"
    "    return change;\n"
    "}\n"
    "\n"
    "// Each device's slip speed.\n"
    "static ChVectorDynamic<> slipSpeeds( const std::vector<StickSlip *> &frictions )\n"
    "{\n"
    "    ChVectorDynamic<> speeds( frictions.size() );\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ ) speeds( i ) = frictions[i]->speed;\n"
    "    return speeds;\n"
    "}\n"
    "\n"
    "// Set each device to what was found: its mode, its limit, and a spring that already\n"
    "// carries the torque that holds it.\n"
    "static void setDevices( const std::vector<StickSlip *> &frictions, const std::vector<double> &limits, const std::vector<int> &modes,\n"
    "                        const ChVectorDynamic<> &torques )\n"
    "{\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ )\n"
    "    {\n"
    "        StickSlip &f = *frictions[i];\n"
    "        f.mode   = modes[i];\n"
    "        f.limit  = limits[i];\n"
    "        f.anchor = modes[i] == 0 && limits[i] > 0 ? f.angle - ( torques( i ) - f.damping * f.speed ) / f.stiffness : f.angle;\n"
    "    }\n"
    "}\n"
    "\n"
    "// A shaft with no inertia of its own, as a converter's turbine, reaches at once the\n"
    "// speed at which the torques on it balance, or that of a device that grips it (U29).\n"
    "// Follow it there in steps too short to matter to anything else.\n"
    "static void settle( ChSystem &system, const std::vector<StickSlip *> &frictions, const std::vector<double> &limits, std::vector<int> &modes,\n"
    "                    ChVectorDynamic<> &torques )\n"
    "{\n"
    "    const double dt = 1e-6;\n"
    "    size_t       n  = frictions.size();\n"
    "    for ( int pass = 0 ; pass < 50 ; pass++ )\n"
    "    {\n"
    "        setDevices( frictions, limits, modes, torques );\n"
    "        system.Update();\n"
    "        ChVectorDynamic<> before = slipSpeeds( frictions );\n"
    "        ChStateDelta      plain  = speedChange( system, dt, false );\n"
    "        ChStateDelta      change = speedChange( system, dt, true );\n"
    "        addSpeeds( system, plain );\n"
    "        ChVectorDynamic<> rough = slipSpeeds( frictions );\n"
    "        change -= plain;\n"
    "        addSpeeds( system, change );\n"
    "        ChVectorDynamic<> after = slipSpeeds( frictions );\n"
    "        change += plain;\n"
    "\n"
    "        size_t first   = n;                  // the first slip to end on the way, if any\n"
    "        double part    = 1;\n"
    "        bool   settled = true;\n"
    "        for ( size_t i = 0 ; i < n ; i++ )\n"
    "        {\n"
    "            if ( modes[i] == 0 || limits[i] == 0 ) continue;\n"
    "            if ( fabs( after( i ) - rough( i ) ) > 0.01 ) settled = false;    // rad/s: still on its way\n"
    "            if ( modes[i] * before( i ) <= 0 || modes[i] * after( i ) >= 0 ) continue;\n"
    "            double here = before( i ) / ( before( i ) - after( i ) );\n"
    "            if ( here >= part ) continue;\n"
    "            part  = here;\n"
    "            first = i;\n"
    "        }\n"
    "        change *= -1;\n"
    "        if ( settled && first == n )         // nothing light is on its way: take the step back\n"
    "        {\n"
    "            addSpeeds( system, change );\n"
    "            hold( system, frictions, limits, modes, torques );\n"
    "            return;\n"
    "        }\n"
    "        change *= 1 - part;\n"
    "        addSpeeds( system, change );\n"
    "        if ( first != n ) modes[first] = 0;\n"
    "        hold( system, frictions, limits, modes, torques );\n"
    "    }\n"
    "}\n"
    "// Which devices slip, by their speeds now: one that its damping could stop holds.\n"
    "static void slipping( const std::vector<StickSlip *> &frictions, const std::vector<double> &limits, std::vector<int> &modes )\n"
    "{\n"
    "    for ( size_t i = 0 ; i < frictions.size() ; i++ )\n"
    "    {\n"
    "        const StickSlip &f = *frictions[i];\n"
    "        modes[i] = f.damping * fabs( f.speed ) <= limits[i] ? 0 : f.speed > 0 ? 1 : -1;\n"
    "    }\n"
    "}\n"
    "\n"
    "// A sample has changed something, so the accelerations jump. Find them again:\n"
    "// HHT reads them, and with the old ones the change comes half a step late (U28).\n"
    "// A device that holds takes its new torque at once. Its spring would otherwise\n"
    "// jolt it on its way from the old torque to the new one.\n"
    "static void restart( ChSystem &system, const Model *model )\n"
    "{\n"
    "    std::vector<StickSlip *> frictions = Model_frictions( model );\n"
    "    size_t                   n         = frictions.size();\n"
    "    std::vector<int>         modes( n );\n"
    "    std::vector<double>      limits( n );\n"
    "    ChVectorDynamic<>        torques( n );\n"
    "    system.Update();                         // the new commands and gears\n"
    "    for ( size_t i = 0 ; i < n ; i++ )\n"
    "    {\n"
    "        limits[i]            = frictions[i]->limit;\n"
    "        frictions[i]->frozen = true;\n"
    "    }\n"
    "    slipping( frictions, limits, modes );\n"
    "\n"
    "    cleanVelocities( system );\n"
    "    hold( system, frictions, limits, modes, torques );\n"
    "    settle( system, frictions, limits, modes, torques );\n"
    "    setDevices( frictions, limits, modes, torques );\n"
    "    for ( size_t i = 0 ; i < n ; i++ )\n"
    "    {\n"
    "        frictions[i]->frozen = false;\n"
    "        frictions[i]->flips  = 0;\n"
    "        frictions[i]->time   = system.GetChTime();\n"
    "    }\n"
    "}\n";

//////////////////////////////////////////////////////////////////////////////
// The signal graph
//////////////////////////////////////////////////////////////////////////////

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

static const char *ChronoEmit_level( IrLevel level )
{
    return level == IR_LEVEL_POS ? "LEVEL_POS" : level == IR_LEVEL_VEL ? "LEVEL_VEL" : "LEVEL_ACC";
}

static void ChronoEmit_signal( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t index )
{
    const IrSignal *s = &ir->signals[ index ];
    ChronoEmit_append( w, "    s->s%u = ", index );
    switch ( s->kind )
    {
    case IR_SIGNAL_CONSTANT:
        if ( ChronoEmit_isScalar( s->type ) ) ChronoEmit_number( w, s->value[0] );
        else                                  ChronoEmit_vector( w, s->value );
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
        const char *read = s->level == IR_LEVEL_POS ? "TransformPointLocalToParent"
                         : s->level == IR_LEVEL_VEL ? "PointSpeedLocalToParent" : "PointAccelerationLocalToParent";
        ChronoEmit_append( w, "model->%s->%s( ", ChronoNames_body( names, s->body ), read );
        ChronoEmit_vector( w, local );
        ChronoEmit_append( w, " )" );
        break;
    }

    case IR_SIGNAL_DOF:
    {
        const IrJoint *j = &ir->joints[ s->joint ];
        ChronoEmit_append( w, "dof( *model->%s, *model->%s, *model->%s, %s, %s )", ChronoNames_joint( names, s->joint ),
                           ChronoNames_body( names, j->base ), ChronoNames_body( names, j->follower ),
                           j->kind == IR_JOINT_REVOLUTE ? "true" : "false", ChronoEmit_level( s->level ) );
        break;
    }

    case IR_SIGNAL_INPUT:
        ChronoEmit_append( w, "model->%s", ChronoNames_input( names, s->input ) );
        break;

    case IR_SIGNAL_SPIN:
        ChronoEmit_append( w, "model->%s->GetPosDt() - model->%s->GetAngVelLocal().Dot( ", ChronoNames_rotor( names, s->rotor ),
                           ChronoNames_body( names, s->body ) );
        ChronoEmit_vector( w, ir->rotors[ s->rotor ].axis );
        ChronoEmit_append( w, " )" );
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
        // fmin and fmax drop a NaN, which would hide an undefined operand (D73).
        if ( ( strcmp( s->function, "min" ) == 0 || strcmp( s->function, "max" ) == 0 ) && ( ir->signals[ s->a ].partial || ir->signals[ s->b ].partial ) )
        {
            ChronoEmit_append( w, "s->s%u %s s->s%u || isnan( s->s%u ) ? s->s%u : s->s%u", s->a, strcmp( s->function, "min" ) == 0 ? "<" : ">",
                               s->b, s->a, s->a, s->b );
        }
        else if ( s->b != 0 ) ChronoEmit_append( w, "%s( s->s%u, s->s%u )", ChronoEmit_function( s->function ), s->a, s->b );
        else             ChronoEmit_append( w, "%s( s->s%u )", ChronoEmit_function( s->function ), s->a );
        break;

    case IR_SIGNAL_DEFAULT:
        ChronoEmit_append( w, "isfinite( s->s%u ) ? s->s%u : s->s%u", s->a, s->a, s->b );
        break;

    case IR_SIGNAL_HELD:
    {
        uint32_t i = 0;
        while ( s->output >= ir->controllers[i].firstOutput + ir->controllers[i].outputCount ) i++;
        const char *member = ChronoNames_controller( names, i );
        if ( ir->controllers[i].kind == IR_CONTROLLER_SHIFT ) ChronoEmit_append( w, "model->%s", member );
        else if ( ir->controllers[i].kind == IR_CONTROLLER_PID ) ChronoEmit_append( w, "model->%s.output", member );
        else ChronoEmit_append( w, "Fsm_%u_outputs[model->%s][%u]", i, member, s->output - ir->controllers[i].firstOutput );
        break;
    }

    case IR_SIGNAL_CONTINUOUS:
    {
        uint32_t i = 0;
        while ( s->output >= ir->controllers[i].firstOutput + ir->controllers[i].outputCount ) i++;
        ChronoEmit_append( w, "Pid_limit( Pid_%u, Pid_%u.kp * ( s->s%u - s->s%u ) + model->%s->GetPosDt() )", i, i, s->b, s->a, ChronoNames_controller( names, i ) );
        break;
    }

    default:
        ChronoEmit_append( w, "0" );
        break;
    }
    ChronoEmit_append( w, ";\n" );
    if ( !s->checked ) return;
    ChronoEmit_append( w, "    Signal_require( s->s%u, ", index );
    if ( s->name != NULL ) ChronoEmit_string( w, s->name, s->length, "" );
    else                   ChronoEmit_append( w, "\"signal #%u, a driver's source,\"", index );
    ChronoEmit_append( w, ", t );\n" );
}

static bool ChronoEmit_hasChecked( const IrModel *ir )
{
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        if ( ir->signals[i].checked ) return true;
    }
    return false;
}

// What each state of each fsm sets its outputs to.
static void ChronoEmit_fsmOutputs( ChronoWriter *w, const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c = &ir->controllers[i];
        if ( c->kind != IR_CONTROLLER_FSM || c->outputCount == 0 ) continue;
        ChronoEmit_append( w, "\n// %.*s's outputs, by its state:", (int)c->length, c->name );
        for ( uint32_t p = 0 ; p < c->outputCount ; p++ )
        {
            const IrControllerPort *port = &ir->controllerOutputs[ c->firstOutput + p ];
            ChronoEmit_append( w, "%s %.*s", p > 0 ? "," : "", (int)port->length, port->name );
        }
        ChronoEmit_append( w, "\nconst double Fsm_%u_outputs[%u][%u] =\n{\n", i, c->stateCount, c->outputCount );
        for ( uint32_t n = 0 ; n < c->stateCount ; n++ )
        {
            const IrState *s = &ir->states[ c->firstState + n ];
            ChronoEmit_append( w, "    { " );
            for ( uint32_t p = 0 ; p < c->outputCount ; p++ )
            {
                if ( p > 0 ) ChronoEmit_append( w, ", " );
                ChronoEmit_number( w, ir->controllerValues[ s->firstValue + p ] );
            }
            ChronoEmit_append( w, " },  // %.*s\n", (int)s->length, s->name );
        }
        ChronoEmit_append( w, "};\n" );
    }
}

static void ChronoEmit_bound( ChronoWriter *w, const IrController *c, uint32_t i )
{
    if ( c->limited ) ChronoEmit_number( w, c->limits[i] );
    else              ChronoEmit_append( w, i == 0 ? "-INFINITY" : "INFINITY" );
}

// Each pid's gains and limits.
static void ChronoEmit_pidGains( ChronoWriter *w, const IrModel *ir )
{
    if ( !ChronoEmit_hasController( ir, IR_CONTROLLER_PID ) ) return;
    ChronoEmit_append( w, "\n%s", chronoTextPid );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c = &ir->controllers[i];
        if ( c->kind != IR_CONTROLLER_PID ) continue;
        ChronoEmit_append( w, "\n// %.*s: kp, ki, kd and its limits\nconst PidGains Pid_%u = { ", (int)c->length, c->name, i );
        const double gains[3] = { c->kp, c->ki, c->kd };
        for ( uint32_t k = 0 ; k < 3 ; k++ )
        {
            ChronoEmit_number( w, gains[k] );
            ChronoEmit_append( w, ", " );
        }
        ChronoEmit_bound( w, c, 0 );
        ChronoEmit_append( w, ", " );
        ChronoEmit_bound( w, c, 1 );
        ChronoEmit_append( w, " };\n" );
    }
}

// The graph and the drivers, inside the source's anonymous namespace.
static void ChronoEmit_signals( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_fsmOutputs( w, ir );
    ChronoEmit_pidGains( w, ir );
    ChronoEmit_append( w, "\n// The signal graph (U17): one member per node, evaluated in index order.\n"
                          "struct Signals\n"
                          "{\n"
                          "    double     s0;  // no signal\n" );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        const IrSignal *s = &ir->signals[i];
        ChronoEmit_append( w, "    %s s%u;", ChronoEmit_isScalar( s->type ) ? "double    " : "ChVector3d", i );
        if ( s->name != NULL ) ChronoEmit_append( w, "  // %.*s", (int)s->length, s->name );
        ChronoEmit_append( w, "\n" );
    }
    ChronoEmit_append( w, "};\n\n" );
    if ( ChronoEmit_hasChecked( ir ) ) ChronoEmit_append( w, "%s\n", chronoTextRequire );
    ChronoEmit_append( w, "void Signals_evaluate( const Model *model, double t, Signals *s )\n"
                          "{\n"
                          "    (void)model;\n"
                          "    (void)t;\n"
                          "    s->s0 = 0;\n" );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ ) ChronoEmit_signal( w, ir, names, i );
    ChronoEmit_append( w, "}\n" );

    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        const IrDriver *d = &ir->drivers[i];
        const IrJoint  *j = &ir->joints[ d->joint ];
        ChronoEmit_append( w, "\n// %.*s.%s.%s <- #%u\n", (int)j->length, j->name, j->type->dofs[ d->dof ].name,
                           ChronoEmit_levelName( j, d ), d->signal );
        ChronoEmit_append( w, "double Driver_%u( const Model *model, double t )\n"
                              "{\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n"
                              "    return s.s%u;\n"
                              "}\n", i, d->signal );
    }
}

static void ChronoEmit_numbers( ChronoWriter *w, const double *values, uint32_t count, uint32_t columns )
{
    for ( uint32_t i = 0 ; i < count ; i++ )
    {
        if ( i > 0 ) ChronoEmit_append( w, i % columns == 0 ? ",  " : ", " );
        ChronoEmit_number( w, values[i] );
    }
}

// The engines' torque laws, inside the source's anonymous namespace.
static void ChronoEmit_engineLaws( ChronoWriter *w, const IrModel *ir )
{
    ChronoEmit_append( w, "\n%s\n%s", chronoTextMapLookup, chronoTextEngine );
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ )
    {
        const IrEngine *e = &ir->engines[i];
        const IrMap    *m = &ir->maps[ e->map ];
        ChronoEmit_append( w, "\n// %.*s.torque: the map %.*s, N m, over %s; %.*s.throttle <- #%u\n"
                              "double Engine_%u( const Model *model, double t, double spin )\n"
                              "{\n"
                              "    static const double rows[]    = { ", (int)e->length, e->name, (int)m->length, m->name,
                           e->speedFirst ? "spin (rad/s) and throttle" : "throttle and spin (rad/s)", (int)e->length, e->name, e->throttle, i );
        ChronoEmit_numbers( w, m->grids[0], m->counts[0], m->counts[0] );
        ChronoEmit_append( w, " };\n    static const double columns[] = { " );
        ChronoEmit_numbers( w, m->grids[1], m->counts[1], m->counts[1] );
        ChronoEmit_append( w, " };\n    static const double values[]  = { " );
        ChronoEmit_numbers( w, m->values, m->counts[0] * m->counts[1], m->counts[1] );
        ChronoEmit_append( w, " };\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n"
                              "    return Map_lookup( rows, %u, columns, %u, values, ", m->counts[0], m->counts[1] );
        ChronoEmit_append( w, e->speedFirst ? "spin, s.s%u );\n}\n" : "s.s%u, spin );\n}\n", e->throttle );
    }
}

// One of converter `i`'s curves, as a row of speed ratios and a row of values.
static void ChronoEmit_converterCurve( ChronoWriter *w, const IrModel *ir, uint32_t i, const char *curve, const char *unit, uint32_t map )
{
    const IrConverter *c = &ir->converters[i];
    const IrMap       *m = &ir->maps[ map ];
    ChronoEmit_append( w, "\n// %.*s's %s: the map %.*s, %s, over the speed ratio\n"
                          "const double Converter_%u_%s[2][%u] = { { ", (int)c->length, c->name, curve, (int)m->length, m->name, unit, i, curve, m->counts[0] );
    ChronoEmit_numbers( w, m->grids[0], m->counts[0], m->counts[0] );
    ChronoEmit_append( w, " }, { " );
    ChronoEmit_numbers( w, m->values, m->counts[0], m->counts[0] );
    ChronoEmit_append( w, " } };\n" );
}

// The torque converters' law and curves, inside the source's anonymous namespace.
static void ChronoEmit_converterLaws( ChronoWriter *w, const IrModel *ir )
{
    ChronoEmit_append( w, "\n%s", chronoTextConverter );
    for ( uint32_t i = 0 ; i < ir->converterCount ; i++ )
    {
        const IrConverter *c = &ir->converters[i];
        ChronoEmit_converterCurve( w, ir, i, "capacity", "rad/s per (N m)^(1/2)", c->capacity );
        if ( c->coast != c->capacity ) ChronoEmit_converterCurve( w, ir, i, "coast_capacity", "rad/s per (N m)^(1/2)", c->coast );
        ChronoEmit_converterCurve( w, ir, i, "torque_ratio", "dimensionless", c->torqueRatio );
    }
}

//////////////////////////////////////////////////////////////////////////////
// Controllers (U28)
//////////////////////////////////////////////////////////////////////////////

// Does this transmission slip above a capacity (D232)?
static bool ChronoEmit_slips( const IrGear *g )
{
    return g->capacity > 0;
}

static uint32_t ChronoEmit_slippingGears( const IrModel *ir )
{
    uint32_t count = 0;
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ ) count += ChronoEmit_slips( &ir->gears[i] ) ? 1 : 0;
    return count;
}

static void ChronoEmit_guard( ChronoWriter *w, const IrModel *ir, uint32_t index )
{
    static const char *comparisons[] = { "<", ">", "<=", ">=", "==", "!=" };

    const IrGuard *g = &ir->guards[ index ];
    switch ( g->kind )
    {
    case IR_GUARD_CONSTANT:
        ChronoEmit_append( w, g->value != 0 ? "true" : "false" );
        break;

    case IR_GUARD_BOOL:
        ChronoEmit_append( w, "s.s%u != 0", g->a );
        break;

    case IR_GUARD_COMPARE:
        ChronoEmit_append( w, "s.s%u %s ", g->a, comparisons[ g->op ] );
        if ( g->b != 0 ) ChronoEmit_append( w, "s.s%u", g->b );
        else             ChronoEmit_number( w, g->value );
        break;

    case IR_GUARD_NOT:
        ChronoEmit_append( w, "!( " );
        ChronoEmit_guard( w, ir, g->a );
        ChronoEmit_append( w, " )" );
        break;

    case IR_GUARD_AND:
    case IR_GUARD_OR:
        ChronoEmit_append( w, "( " );
        ChronoEmit_guard( w, ir, g->a );
        ChronoEmit_append( w, g->kind == IR_GUARD_AND ? " ) && ( " : " ) || ( " );
        ChronoEmit_guard( w, ir, g->b );
        ChronoEmit_append( w, " )" );
        break;
    }
}

// Controller `i`'s next state, or gear, as a function of the signals.
static void ChronoEmit_controller( ChronoWriter *w, const IrModel *ir, uint32_t i )
{
    const IrController *c = &ir->controllers[i];
    if ( c->kind == IR_CONTROLLER_PID ) return;                  // Pid_take has its law
    if ( c->kind == IR_CONTROLLER_SHIFT )
    {
        ChronoEmit_append( w, "\n// %.*s: its speed is #%u; the thresholds are SI\n"
                              "int Controller_%u( const Signals &s, int gear )\n"
                              "{\n"
                              "    static const double up[]   = { ", (int)c->length, c->name, ir->controllerInputs[ c->firstInput ].signal, i );
        ChronoEmit_numbers( w, c->up, c->thresholds, c->thresholds );
        ChronoEmit_append( w, " };\n    static const double down[] = { " );
        ChronoEmit_numbers( w, c->down, c->thresholds, c->thresholds );
        ChronoEmit_append( w, " };\n    return Shift_take( gear, s.s%u, up, down, %u );\n}\n", ir->controllerInputs[ c->firstInput ].signal, c->thresholds );
        return;
    }

    ChronoEmit_append( w, "\n// %.*s", (int)c->length, c->name );
    for ( uint32_t p = 0 ; p < c->inputCount ; p++ )
    {
        const IrControllerPort *port = &ir->controllerInputs[ c->firstInput + p ];
        ChronoEmit_append( w, "%s %.*s is #%u", p > 0 ? "," : ":", (int)port->length, port->name, port->signal );
    }
    ChronoEmit_append( w, "\nint Controller_%u( const Signals &s, int state, double t )\n"
                          "{\n"
                          "    (void)s;\n"
                          "    (void)t;\n"
                          "    switch ( state )\n"
                          "    {\n", i );
    for ( uint32_t n = 0 ; n < c->stateCount ; n++ )
    {
        const IrState *s = &ir->states[ c->firstState + n ];
        if ( s->transitionCount == 0 ) continue;
        ChronoEmit_append( w, "    case %u:  // %.*s\n"
                              "    {\n"
                              "        static const char *const texts[]   = { ", n, (int)s->length, s->name );
        for ( uint32_t k = 0 ; k < s->transitionCount ; k++ )
        {
            const IrTransition *x = &ir->transitions[ s->firstTransition + k ];
            if ( k > 0 ) ChronoEmit_append( w, ", " );
            ChronoEmit_string( w, x->text, x->length, "" );
        }
        ChronoEmit_append( w, " };\n        static const int         targets[] = { " );
        for ( uint32_t k = 0 ; k < s->transitionCount ; k++ )
        {
            ChronoEmit_append( w, "%s%u", k > 0 ? ", " : "", ir->transitions[ s->firstTransition + k ].target );
        }
        ChronoEmit_append( w, " };\n        const bool               guards[]  = { " );
        for ( uint32_t k = 0 ; k < s->transitionCount ; k++ )
        {
            if ( k > 0 ) ChronoEmit_append( w, ", " );
            ChronoEmit_guard( w, ir, ir->transitions[ s->firstTransition + k ].guard );
        }
        ChronoEmit_append( w, " };\n        return Fsm_take( " );
        ChronoEmit_string( w, c->name, c->length, "" );
        ChronoEmit_append( w, ", " );
        ChronoEmit_string( w, s->name, s->length, "" );
        ChronoEmit_append( w, ", state, guards, texts, targets, %u, t );\n    }\n", s->transitionCount );
    }
    ChronoEmit_append( w, "    default:\n"
                          "        return state;\n"
                          "    }\n"
                          "}\n" );
}

// The continuous pids' integrals, inside the source's anonymous namespace.
static void ChronoEmit_pidLoads( ChronoWriter *w, const IrModel *ir )
{
    ChronoEmit_append( w, "\n%s", chronoTextPidLoad );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController     *c     = &ir->controllers[i];
        const IrControllerPort *ports = &ir->controllerInputs[ c->firstInput ];
        if ( !ChronoEmit_isContinuous( c ) ) continue;
        ChronoEmit_append( w, "\n// %.*s's error: its setpoint #%u less its input #%u\n"
                              "double Pid_%u_error( const Model *model, double t )\n"
                              "{\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n"
                              "    return s.s%u - s.s%u;\n"
                              "}\n", (int)c->length, c->name, ports[1].signal, ports[0].signal, i, ports[1].signal, ports[0].signal );
    }
}

// The sampled controllers' laws and their sampling, inside the source's anonymous
// namespace. `due` and `samples` count the sampled ones alone.
static void ChronoEmit_controllers( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    const char *samples = names->members[ names->samples ];
    if ( ChronoEmit_hasController( ir, IR_CONTROLLER_FSM ) )   ChronoEmit_append( w, "\n%s", chronoTextFsm );
    if ( ChronoEmit_hasController( ir, IR_CONTROLLER_SHIFT ) ) ChronoEmit_append( w, "\n%s", chronoTextShift );
    if ( ChronoEmit_hasSampledPid( ir ) )                      ChronoEmit_append( w, "\n%s", chronoTextPidSample );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ ) ChronoEmit_controller( w, ir, i );

    ChronoEmit_append( w, "\n%s\n"
                          "// Take the samples that are due at time t, and say whether any changed anything.\n"
                          "// All of them read the values from before this instant (D231).\n"
                          "bool Controllers_sample( Model *model, double t )\n"
                          "{\n"
                          "    bool due[%u];\n"
                          "    bool any = false;\n", chronoTextDue, ChronoEmit_sampled( ir ) );
    uint32_t k = 0;
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        if ( ChronoEmit_isContinuous( &ir->controllers[i] ) ) continue;
        ChronoEmit_append( w, "    due[%u] = Sample_isDue( &model->%s[%u], ", k, samples, k );
        ChronoEmit_number( w, ir->controllers[i].period );
        ChronoEmit_append( w, ", t );\n    any = any || due[%u];\n", k );
        k++;
    }
    ChronoEmit_append( w, "    if ( !any ) return false;\n"
                          "\n"
                          "    Signals s;\n"
                          "    Signals_evaluate( model, t, &s );\n"
                          "    bool changed = false;\n" );
    k = 0;
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c      = &ir->controllers[i];
        const char         *member = ChronoNames_controller( names, i );
        if ( ChronoEmit_isContinuous( c ) ) continue;
        if ( c->kind == IR_CONTROLLER_PID )
        {
            const IrControllerPort *ports = &ir->controllerInputs[ c->firstInput ];
            ChronoEmit_append( w, "    if ( due[%u] && Pid_take( Pid_%u, ", k++, i );
            ChronoEmit_number( w, c->period );
            ChronoEmit_append( w, ", s.s%u, s.s%u, &model->%s ) ) changed = true;\n", ports[0].signal, ports[1].signal, member );
            continue;
        }
        ChronoEmit_append( w, "    if ( due[%u] )\n"
                              "    {\n"
                              "        int next = Controller_%u( s, model->%s%s );\n"
                              "        changed  = changed || next != model->%s;\n"
                              "        model->%s = next;\n"
                              "    }\n", k++, i, member, c->kind == IR_CONTROLLER_FSM ? ", t" : "", member, member );
    }
    ChronoEmit_append( w, "    return changed;\n"
                          "}\n"
                          "\n"
                          "// When the next sample is.\n"
                          "double Controllers_next( const Model *model )\n"
                          "{\n"
                          "    double next = INFINITY;\n" );
    k = 0;
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        if ( ChronoEmit_isContinuous( &ir->controllers[i] ) ) continue;
        ChronoEmit_append( w, "    next = fmin( next, (double)model->%s[%u] * ", samples, k++ );
        ChronoEmit_number( w, ir->controllers[i].period );
        ChronoEmit_append( w, " );\n" );
    }
    ChronoEmit_append( w, "    return next;\n}\n" );
}

// Every friction device's state, inside the source's anonymous namespace.
static void ChronoEmit_frictions( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_append( w, "\n// Every friction device's state.\n"
                          "std::vector<StickSlip *> Model_frictions( const Model *model )\n"
                          "{\n"
                          "    std::vector<StickSlip *> all;\n" );
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        ChronoEmit_append( w, "    all.push_back( &static_cast<BrakeLoad &>( *model->%s ).friction );\n", ChronoNames_brake( names, i ) );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        ChronoEmit_append( w, "    all.push_back( &static_cast<ClutchLoad &>( *model->%s ).friction );\n", ChronoNames_clutch( names, i ) );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        if ( ChronoEmit_slips( &ir->gears[i] ) ) ChronoEmit_append( w, "    all.push_back( &static_cast<GearLoad &>( *model->%s ).friction );\n", ChronoNames_gear( names, i ) );
    }
    ChronoEmit_append( w, "    return all;\n}\n" );
}

// One friction device's command (D230), as a function of its own.
static void ChronoEmit_command( ChronoWriter *w, const char *kind, uint32_t i, const char *name, uint32_t length, const char *port, uint32_t signal )
{
    ChronoEmit_append( w, "\n// %.*s.%s <- #%u\n"
                          "double %s_%u( const Model *model, double t )\n"
                          "{\n"
                          "    Signals s;\n"
                          "    Signals_evaluate( model, t, &s );\n"
                          "    return s.s%u;\n"
                          "}\n", (int)length, name, port, signal, kind, i, signal );
}

// The brakes' and clutches' law and commands, inside the source's anonymous namespace.
static void ChronoEmit_frictionLaws( ChronoWriter *w, const IrModel *ir )
{
    ChronoEmit_append( w, "\n%s", chronoTextStickSlip );
    if ( ir->brakeCount > 0 )  ChronoEmit_append( w, "\n%s", chronoTextBrake );
    if ( ir->clutchCount > 0 ) ChronoEmit_append( w, "\n%s", chronoTextClutch );
    if ( ChronoEmit_slippingGears( ir ) > 0 ) ChronoEmit_append( w, "\n%s", chronoTextGear );
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        ChronoEmit_command( w, "Brake", i, ir->brakes[i].name, ir->brakes[i].length, "cmd", ir->brakes[i].cmd );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        const IrClutch *c = &ir->clutches[i];
        ChronoEmit_command( w, "Clutch", i, c->name, c->length, c->isLockup ? "lockup" : "cmd", c->cmd );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        const IrGear *g = &ir->gears[i];
        if ( !ChronoEmit_slips( g ) ) continue;
        if ( g->signal == 0 )
        {
            ChronoEmit_append( w, "\n// %.*s's ratio, in %.*s\n"
                                  "double Gear_%u( const Model *, double )\n"
                                  "{\n"
                                  "    return ", (int)g->length, g->name, (int)g->labelLength, g->label, i );
            ChronoEmit_number( w, g->ratios[0] );
            ChronoEmit_append( w, ";\n}\n" );
            continue;
        }
        ChronoEmit_append( w, "\n// %.*s's ratio in the gear it's in; %.*s.gear <- #%u\n"
                              "double Gear_%u( const Model *model, double t )\n"
                              "{\n"
                              "    static const double ratios[] = { ", (int)g->length, g->name, (int)g->length, g->name, g->signal, i );
        ChronoEmit_numbers( w, g->ratios, g->ratioCount, g->ratioCount );
        ChronoEmit_append( w, " };  // of gear 1 on\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n"
                              "    return ratios[(int)s.s%u - 1];\n"
                              "}\n", g->signal );
    }
}

//////////////////////////////////////////////////////////////////////////////
// <model>_chrono.h
//////////////////////////////////////////////////////////////////////////////

static bool ChronoEmit_hasForce( const IrModel *ir, IrForceKind kind )
{
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( ir->forces[i].kind == kind ) return true;
    }
    return false;
}

static bool ChronoEmit_hasFriction( const IrModel *ir )
{
    return ir->brakeCount > 0 || ir->clutchCount > 0 || ChronoEmit_slippingGears( ir ) > 0;
}

// Does the model need the ChLoadContainer?
static bool ChronoEmit_hasLoads( const IrModel *ir )
{
    return ir->engineCount > 0 || ir->converterCount > 0 || ChronoEmit_hasFriction( ir ) || ChronoEmit_hasForce( ir, IR_FORCE_BUSHING )
        || ChronoEmit_continuous( ir ) > 0;
}

static void ChronoEmit_header( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const char *sources )
{
    bool        loads   = ChronoEmit_hasLoads( ir );
    const char *ns      = names->space;
    uint32_t    columns = ChronoEmit_outputColumns( ir );

    ChronoEmit_append( w, "// %s_chrono.h -- %s on Chrono: the engine layer, written by `ombdc --backend chrono`\n"
                          "// (Unreal.md U22). Don't edit it.\n"
                          "//\n"
                          "// It depends on Chrono alone. Every number is SI, in the root system's frame\n"
                          "// (U19), which is Chrono's absolute frame here: each body starts with its\n"
                          "// reference frame at its cg and its axes along the root's.\n"
                          "//\n"
                          "//     %s::Model model;                 // must outlive the system's use of it\n"
                          "//     %s::build( system, &model );     // adds the model to a ChSystem you own\n"
                          "//     %s::configureSolver( system );   // optional: the reference settings (U14)\n"
                          "//     %s::start( system );             // the starting state, before the first step\n"
                          "//     %s\n",
                       ns, sources, ns, ns, ns, ns, ChronoEmit_sampled( ir ) > 0 ? "step( system, &model, h );       // not DoStepDynamics: the controllers' samples split it" : "system.DoStepDynamics( h );" );
    if ( columns > 0 ) ChronoEmit_append( w, "//     %s::outputs( &model, system.GetChTime(), values );\n", ns );
    ChronoEmit_append( w, "\n"
                          "#pragma once\n"
                          "#include <memory>\n"
                          "\n"
                          "#include \"chrono/physics/ChBody.h\"\n" );
    for ( uint32_t c = 0 ; c < sizeof( chronoLinkHeaders ) / sizeof( chronoLinkHeaders[0] ) ; c++ )
    {
        bool used = false;
        for ( uint32_t j = 0 ; j < ir->jointCount && !used ; j++ ) used = strcmp( ChronoEmit_linkClass( ir, j ), chronoLinkHeaders[c][0] ) == 0;
        if ( used ) ChronoEmit_append( w, "#include \"chrono/physics/%s.h\"\n", chronoLinkHeaders[c][1] );
    }
    if ( ChronoEmit_hasForce( ir, IR_FORCE_TSDA ) ) ChronoEmit_append( w, "#include \"chrono/physics/ChLinkTSDA.h\"\n" );
    if ( loads ) ChronoEmit_append( w, "#include \"chrono/physics/ChLoad.h\"\n#include \"chrono/physics/ChLoadContainer.h\"\n" );
    if ( ir->rotorCount > 0 || ChronoEmit_continuous( ir ) > 0 ) ChronoEmit_append( w, "#include \"chrono/physics/ChShaft.h\"\n" );
    if ( ir->tieCount > 0 || ir->differentialCount > 0 || ChronoEmit_slippingGears( ir ) > 0 ) ChronoEmit_append( w, "#include \"chrono/physics/ChShaftBodyConstraint.h\"\n" );
    if ( ir->gearCount > ChronoEmit_slippingGears( ir ) ) ChronoEmit_append( w, "#include \"chrono/physics/ChShaftsGearbox.h\"\n" );
    if ( ir->differentialCount > 0 ) ChronoEmit_append( w, "#include \"chrono/physics/ChShaftsPlanetary.h\"\n" );
    ChronoEmit_append( w, "#include \"chrono/physics/ChSystem.h\"\n"
                          "\n"
                          "namespace %s {\n"
                          "\n", ns );
    if ( ir->differentialCount > 0 ) ChronoEmit_append( w, "%s\n", chronoTextDifferential );
    if ( ChronoEmit_hasSampledPid( ir ) ) ChronoEmit_append( w, "%s\n", chronoTextPidState );
    ChronoEmit_append( w, "// The model's parts, by their names in %s. build() fills it.\n"
                          "struct Model\n"
                          "{\n"
                          "    // Bodies. world is fixed.\n",
                       sources );
    for ( uint32_t i = 0 ; i < ir->bodyCount ; i++ )
    {
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChBody> %s;\n", ChronoNames_body( names, i ) );
    }

    if ( ir->jointCount > 0 ) ChronoEmit_append( w, "\n    // Joints: kind, base -> follower.\n" );
    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
    {
        const IrJoint  *j     = &ir->joints[i];
        uint32_t        index = 0;
        const IrDriver *d     = ChronoEmit_driverOf( ir, i, &index );
        ChronoEmit_append( w, "    std::shared_ptr<chrono::%s> %s;  // %s, %.*s -> %.*s", ChronoEmit_linkClass( ir, i ),
                           ChronoNames_joint( names, i ), IrJointKind_name( j->kind ),
                           (int)ir->bodies[ j->base ].length, ir->bodies[ j->base ].name,
                           (int)ir->bodies[ j->follower ].length, ir->bodies[ j->follower ].name );
        if ( d != NULL ) ChronoEmit_append( w, "; driven at .%s", ChronoEmit_levelName( j, d ) );
        ChronoEmit_append( w, "\n" );
    }

    if ( ir->forceCount > 0 ) ChronoEmit_append( w, "\n    // Force elements: left body -> right.\n" );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f = &ir->forces[i];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::%s> %s;  // %s, %.*s -> %.*s\n",
                           f->kind == IR_FORCE_TSDA ? "ChLinkTSDA" : "ChLoadCustomMultiple", ChronoNames_force( names, i ),
                           IrForceKind_name( f->kind ), (int)ir->bodies[ f->body1 ].length, ir->bodies[ f->body1 ].name,
                           (int)ir->bodies[ f->body2 ].length, ir->bodies[ f->body2 ].name );
    }

    if ( ir->brakeCount > 0 ) ChronoEmit_append( w, "\n    // Brakes: wheel -> carrier.\n" );
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        const IrBrake *b = &ir->brakes[i];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // %.*s -> %.*s\n", ChronoNames_brake( names, i ),
                           (int)ir->bodies[ b->wheel ].length, ir->bodies[ b->wheel ].name,
                           (int)ir->bodies[ b->carrier ].length, ir->bodies[ b->carrier ].name );
    }

    if ( ir->rotorCount > 0 ) ChronoEmit_append( w, "\n    // The driveline: shafts, whose speeds are absolute, and what ties them to bodies.\n" );
    for ( uint32_t i = 0 ; i < ir->rotorCount ; i++ )
    {
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChShaft> %s;\n", ChronoNames_rotor( names, i ) );
    }
    for ( uint32_t i = 0 ; i < ir->tieCount ; i++ )
    {
        const IrBody *b = &ir->bodies[ ir->ties[i].body ];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChShaftBodyRotation> %s;  // %s turns with %.*s\n", ChronoNames_tie( names, i ),
                           ChronoNames_rotor( names, ir->ties[i].rotor ), (int)b->length, b->name );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        const IrGear *g = &ir->gears[i];
        if ( ChronoEmit_slips( g ) )
        {
            ChronoEmit_append( w, "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // the transmission between %s and %s, which can slip\n",
                               ChronoNames_gear( names, i ), ChronoNames_rotor( names, g->input ), ChronoNames_rotor( names, g->output ) );
            continue;
        }
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChShaftsGearbox> %s;  // in %.*s: %s -> %s\n", ChronoNames_gear( names, i ),
                           (int)g->labelLength, g->label, ChronoNames_rotor( names, g->input ), ChronoNames_rotor( names, g->output ) );
    }
    for ( uint32_t i = 0 ; i < ir->differentialCount ; i++ )
    {
        const IrDifferential *d = &ir->differentials[i];
        ChronoEmit_append( w, "    Differential %s;  // %s -> %s, %s\n", ChronoNames_differential( names, i ), ChronoNames_rotor( names, d->input ),
                           ChronoNames_rotor( names, d->left ), ChronoNames_rotor( names, d->right ) );
    }
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ )
    {
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // the engine's torque on %s\n", ChronoNames_engine( names, i ),
                           ChronoNames_rotor( names, ir->engines[i].rotor ) );
    }
    for ( uint32_t i = 0 ; i < ir->converterCount ; i++ )
    {
        const IrConverter *c = &ir->converters[i];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // the torque converter between %s and %s\n",
                           ChronoNames_converter( names, i ), ChronoNames_rotor( names, c->pump ), ChronoNames_rotor( names, c->turbine ) );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        const IrClutch *c = &ir->clutches[i];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // the %s between %s and %s\n", ChronoNames_clutch( names, i ),
                           c->isLockup ? "lock-up clutch" : "clutch", ChronoNames_rotor( names, c->a ), ChronoNames_rotor( names, c->b ) );
    }
    if ( loads ) ChronoEmit_append( w, "\n    // What holds the generated loads.\n    std::shared_ptr<chrono::ChLoadContainer> %s;\n", names->members[ names->loads ] );

    if ( ChronoEmit_sampled( ir ) > 0 ) ChronoEmit_append( w, "\n    // Controllers: what each holds between its samples, and how many it has taken.\n" );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c = &ir->controllers[i];
        if ( ChronoEmit_isContinuous( c ) ) continue;
        if ( c->kind == IR_CONTROLLER_PID )                      // before its first sample its output is 0, held to its limits
        {
            double held = c->limited ? fmax( c->limits[0], fmin( c->limits[1], 0 ) ) : 0;
            ChronoEmit_append( w, "    PidState %s = PidState( ", ChronoNames_controller( names, i ) );
            ChronoEmit_number( w, held );
            ChronoEmit_append( w, " );  // a pid\n" );
            continue;
        }
        ChronoEmit_append( w, "    int %s = %u;  // ", ChronoNames_controller( names, i ), c->kind == IR_CONTROLLER_FSM ? c->initial : 1 );
        if ( c->kind == IR_CONTROLLER_SHIFT ) ChronoEmit_append( w, "its gear" );
        else                                  ChronoEmit_append( w, "its state:" );
        for ( uint32_t n = 0 ; n < c->stateCount ; n++ )
        {
            const IrState *s = &ir->states[ c->firstState + n ];
            ChronoEmit_append( w, "%s %u %.*s", n > 0 ? "," : "", n, (int)s->length, s->name );
        }
        ChronoEmit_append( w, "\n" );
    }
    if ( ChronoEmit_sampled( ir ) > 0 ) ChronoEmit_append( w, "    long long %s[%u] = {};\n", names->members[ names->samples ], ChronoEmit_sampled( ir ) );
    if ( ChronoEmit_continuous( ir ) > 0 ) ChronoEmit_append( w, "\n    // Continuous pids: the integral of each is the speed of a shaft that is no part of the driveline.\n" );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        if ( ChronoEmit_isContinuous( &ir->controllers[i] ) ) ChronoEmit_append( w, "    std::shared_ptr<chrono::ChShaft> %s;\n", ChronoNames_controller( names, i ) );
    }

    if ( ir->inputCount == 0 )
    {
        ChronoEmit_append( w, "\n    // Inputs and open ports, which the host writes before each step (D80, U22): none.\n" );
    }
    else
    {
        ChronoEmit_append( w, "\n    // Inputs, which the host writes before start() and before each step (D80, U22):\n"
                              "    // the model's open signals, dimensionless, held through the step.\n" );
    }
    for ( uint32_t i = 0 ; i < ir->inputCount ; i++ ) ChronoEmit_append( w, "    double %s = 0;\n", ChronoNames_input( names, i ) );
    ChronoEmit_append( w, "};\n\n" );

    if ( columns > 0 )
    {
        ChronoEmit_append( w, "// The `outputs` dataset (D82), as columns: a point or vector is three.\n"
                              "const int outputCount = %u;\n"
                              "extern const char *const outputNames[outputCount];\n"
                              "\n", columns );
    }
    else
    {
        ChronoEmit_append( w, "// The model has no `outputs` dataset (D82).\n"
                              "const int outputCount = 0;\n"
                              "\n" );
    }

    ChronoEmit_append( w, "// Add the model to `system`, as authored and at rest (D32): gravity, then the\n"
                          "// bodies, joints%s. Its drivers read `model` as the system runs.\n"
                          "void build( chrono::ChSystem &system, Model *model );\n"
                          "\n"
                          "// The reference solver settings (U14, U23): HHT with light numerical damping,\n"
                          "// and a direct sparse solver. Optional, and numerics only (D35, D102).\n"
                          "%s"
                          "void configureSolver( chrono::ChSystem &system );\n"
                          "\n"
                          "// The starting state's accelerations. Call it once, after build() and any\n"
                          "// change to the starting position, before the first step: HHT reads them,\n"
                          "// and left at zero the whole run lags by half a step (U21).\n"
                          "void start( chrono::ChSystem &system );\n", ir->brakeCount > 0 && ir->rotorCount > 0 ? ", force elements, driveline and brakes" : ir->rotorCount > 0 ? ", force elements and driveline"
                       : ir->brakeCount > 0 ? ", force elements and brakes" : " and force elements",
                       ChronoEmit_hasFriction( ir ) ? "// Settings of your own must refresh the Jacobian at every iteration, as these do,\n"
                                                      "// or a brake or clutch may fail to converge as it starts to slip (U27).\n"
                     : ChronoEmit_continuous( ir ) > 0 ? "// Settings of your own must refresh the Jacobian at every iteration, as these do,\n"
                                                         "// or a continuous pid may fail to converge as it reaches its limit (U29).\n" : "" );
    if ( columns > 0 )
    {
        ChronoEmit_append( w, "\n"
                              "// The outputs at time t, for the system's current state: outputCount values.\n"
                              "void outputs( const Model *model, double t, double values[] );\n" );
    }
    if ( ChronoEmit_sampled( ir ) > 0 )
    {
        ChronoEmit_append( w, "\n"
                              "// Advance the system by h, instead of DoStepDynamics. A step that a controller's\n"
                              "// sample falls inside is split there, so h needn't fit the samples (U28). A sample\n"
                              "// at the step's end is taken by the next step: outputs() then still gives the\n"
                              "// values from before it (D231).\n"
                              "void step( chrono::ChSystem &system, Model *model, double h );\n" );
    }
    ChronoEmit_append( w, "\n}  // namespace %s\n", ns );
}

//////////////////////////////////////////////////////////////////////////////
// <model>_chrono.cpp
//////////////////////////////////////////////////////////////////////////////

static void ChronoEmit_body( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    const IrBody *b           = &ir->bodies[i];
    const double *m           = b->inertia;
    double        diagonal[3] = { m[0], m[4], m[8] };
    double        off[3]      = { m[1], m[2], m[5] };
    const char   *member      = ChronoNames_body( names, i );

    ChronoEmit_append( w, "\n    // %.*s\n", (int)b->length, b->name );
    ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChBody>();\n", member );
    ChronoEmit_append( w, "    model->%s->SetName( ", member );
    ChronoEmit_string( w, b->name, b->length, "" );
    ChronoEmit_append( w, " );\n    model->%s->SetMass( ", member );
    ChronoEmit_number( w, b->mass );
    ChronoEmit_append( w, " );\n    model->%s->SetInertia( ChMatrix33d( ", member );
    ChronoEmit_vector( w, diagonal );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, off );
    ChronoEmit_append( w, " ) );\n    model->%s->SetPos( ", member );
    ChronoEmit_vector( w, b->cg );
    ChronoEmit_append( w, " );\n    system.AddBody( model->%s );\n", member );
}

static void ChronoEmit_joint( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    const IrJoint  *j        = &ir->joints[i];
    uint32_t        index    = 0;
    const IrDriver *d        = ChronoEmit_driverOf( ir, i, &index );
    const char     *member   = ChronoNames_joint( names, i );
    const char     *base     = ChronoNames_body( names, j->base );
    const char     *follower = ChronoNames_body( names, j->follower );
    const char     *cls      = ChronoEmit_linkClass( ir, i );

    ChronoEmit_append( w, "\n    // %.*s: %s, %.*s -> %.*s", (int)j->length, j->name, IrJointKind_name( j->kind ),
                       (int)ir->bodies[ j->base ].length, ir->bodies[ j->base ].name,
                       (int)ir->bodies[ j->follower ].length, ir->bodies[ j->follower ].name );
    if ( d != NULL )
    {
        ChronoEmit_append( w, "; %.*s.%s.%s <- #%u\n", (int)j->length, j->name, j->type->dofs[ d->dof ].name,
                           ChronoEmit_levelName( j, d ), d->signal );
        ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<%s>();\n"
                              "    auto driver%u = chrono_types::make_shared<ChFunctionLambda>();\n"
                              "    driver%u->SetFunction( [model]( double t ) { return Driver_%u( model, t ); } );\n"
                              "    model->%s->SetMotorFunction( driver%u );\n"
                              "    model->%s->Initialize( model->%s, model->%s, ",
                           member, cls, index, index, index, member, index, member, follower, base );
        ChronoEmit_frame( w, &j->frame );
        ChronoEmit_append( w, " );\n" );
    }
    else
    {
        ChronoEmit_append( w, "\n" );
        switch ( j->kind )
        {
        case IR_JOINT_UNIVERSAL:
            // Body 1 is the base (D208).
            ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChLinkUniversal>();\n"
                                  "    model->%s->Initialize( model->%s, model->%s, ", member, member, base, follower );
            ChronoEmit_frame( w, &j->frame );
            ChronoEmit_append( w, " );\n" );
            break;

        case IR_JOINT_DISTANCE:
            ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChLinkDistance>();\n"
                                  "    model->%s->Initialize( model->%s, model->%s, false, ", member, member, base, follower );
            ChronoEmit_vector( w, j->frame.origin );
            ChronoEmit_append( w, ", " );
            ChronoEmit_vector( w, j->point );
            ChronoEmit_append( w, " );\n" );
            break;

        default:
        {
            // Which of x, y, z, rx, ry, rz each kind holds.
            IrJointKind kind = j->kind;
            bool        z    = kind != IR_JOINT_PRISMATIC;
            bool        rxy  = kind != IR_JOINT_SPHERICAL;
            bool        rz   = kind == IR_JOINT_LOCK || kind == IR_JOINT_PRISMATIC;
            ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChLinkMateGeneric>( true, true, %s, %s, %s, %s );\n"
                                  "    model->%s->Initialize( model->%s, model->%s, ",
                               member, z ? "true" : "false", rxy ? "true" : "false", rxy ? "true" : "false", rz ? "true" : "false",
                               member, follower, base );
            ChronoEmit_frame( w, &j->frame );
            ChronoEmit_append( w, " );\n" );
            break;
        }
        }
    }
    ChronoEmit_append( w, "    model->%s->SetName( ", member );
    ChronoEmit_string( w, j->name, j->length, "" );
    ChronoEmit_append( w, " );\n    system.AddLink( model->%s );\n", member );
}

static void ChronoEmit_loads( ChronoWriter *w, const ChronoNames *names )
{
    const char *loads = names->members[ names->loads ];
    ChronoEmit_append( w, "\n    model->%s = chrono_types::make_shared<ChLoadContainer>();\n    system.Add( model->%s );\n", loads, loads );
}

static void ChronoEmit_bushing( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    static const char *const units[4] = { "N/m", "N m/rad", "N s/m", "N m s/rad" };
    const IrForce *f         = &ir->forces[i];
    const char    *member    = ChronoNames_force( names, i );
    const double  *values[4] = { f->spring, f->spring + 3, f->damper, f->damper + 3 };

    ChronoEmit_append( w, "\n    // %.*s: bushing, %.*s -> %.*s\n    model->%s = chrono_types::make_shared<BushingLoad>( model->%s, model->%s, ",
                       (int)f->length, f->name, (int)ir->bodies[ f->body1 ].length, ir->bodies[ f->body1 ].name,
                       (int)ir->bodies[ f->body2 ].length, ir->bodies[ f->body2 ].name, member,
                       ChronoNames_body( names, f->body1 ), ChronoNames_body( names, f->body2 ) );
    ChronoEmit_frame( w, &f->frame );
    for ( uint32_t v = 0 ; v < 4 ; v++ )
    {
        ChronoEmit_append( w, ",\n        " );
        ChronoEmit_vector( w, values[v] );
        ChronoEmit_append( w, " /* %s */", units[v] );
    }
    ChronoEmit_append( w, " );\n    model->%s->Add( model->%s );\n", names->members[ names->loads ], member );
}

static void ChronoEmit_force( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    const IrForce *f      = &ir->forces[i];
    const char    *member = ChronoNames_force( names, i );
    if ( f->kind == IR_FORCE_BUSHING )
    {
        ChronoEmit_bushing( w, ir, names, i );
        return;
    }

    ChronoEmit_append( w, "\n    // %.*s: %s from p1 on %.*s to p2 on %.*s\n", (int)f->length, f->name, IrForceKind_name( f->kind ),
                       (int)ir->bodies[ f->body1 ].length, ir->bodies[ f->body1 ].name,
                       (int)ir->bodies[ f->body2 ].length, ir->bodies[ f->body2 ].name );
    ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChLinkTSDA>();\n"
                          "    model->%s->Initialize( model->%s, model->%s, false, ",
                       member, member, ChronoNames_body( names, f->body1 ), ChronoNames_body( names, f->body2 ) );
    ChronoEmit_vector( w, f->p1 );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, f->p2 );
    ChronoEmit_append( w, " );\n    model->%s->SetRestLength( ", member );
    ChronoEmit_number( w, f->free );
    ChronoEmit_append( w, " );  // m\n    model->%s->SetSpringCoefficient( ", member );
    ChronoEmit_number( w, f->rate );
    ChronoEmit_append( w, " );  // N/m\n    model->%s->SetDampingCoefficient( ", member );
    ChronoEmit_number( w, f->damping );
    ChronoEmit_append( w, " );  // N s/m\n"
                          "    model->%s->IsStiff( true );  // its Jacobians reach HHT's Newton steps\n"
                          "    model->%s->SetName( ", member, member );
    ChronoEmit_string( w, f->name, f->length, "" );
    ChronoEmit_append( w, " );\n    system.AddLink( model->%s );\n", member );
}

// A massless shaft's inertia, kg m2. ChShaft ignores a zero and keeps its
// default of 1, so it gets one too small to matter beside any real rotor.
static const double CHRONO_MASSLESS_INERTIA = 1e-6;

static void ChronoEmit_driveline( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_append( w, "\n    // The driveline: shafts, the bodies that turn with them, gears and engines.\n" );
    for ( uint32_t i = 0 ; i < ir->rotorCount ; i++ )
    {
        const IrRotor *r      = &ir->rotors[i];
        const char    *member = ChronoNames_rotor( names, i );
        ChronoEmit_append( w, "\n    // %.*s%s%s\n    model->%s = chrono_types::make_shared<ChShaft>();\n    model->%s->SetName( ", (int)r->length, r->name,
                           r->port != NULL ? "." : "'s shaft", r->port != NULL ? r->port->name : "", member, member );
        ChronoEmit_string( w, member, (uint32_t)strlen( member ), "" );
        ChronoEmit_append( w, " );\n    model->%s->SetInertia( ", member );
        ChronoEmit_number( w, r->inertia > 0 ? r->inertia : CHRONO_MASSLESS_INERTIA );
        ChronoEmit_append( w, r->inertia > 0 ? " );  // kg m2\n" : " );  // kg m2: massless, but Chrono ignores a zero (U23)\n" );
        ChronoEmit_append( w, "    system.AddShaft( model->%s );\n", member );
    }

    for ( uint32_t i = 0 ; i < ir->tieCount ; i++ )
    {
        const IrTie  *t      = &ir->ties[i];
        const IrBody *b      = &ir->bodies[ t->body ];
        const char   *member = ChronoNames_tie( names, i );
        ChronoEmit_append( w, "\n    // %s turns with %.*s, about this axis of the body\n"
                              "    model->%s = chrono_types::make_shared<ChShaftBodyRotation>();\n"
                              "    model->%s->Initialize( model->%s, model->%s, ", ChronoNames_rotor( names, t->rotor ), (int)b->length, b->name,
                           member, member, ChronoNames_rotor( names, t->rotor ), ChronoNames_body( names, t->body ) );
        ChronoEmit_vector( w, ir->rotors[ t->rotor ].axis );
        ChronoEmit_append( w, " );\n    system.Add( model->%s );\n", member );
    }

    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        const IrGear *g      = &ir->gears[i];
        const char   *member = ChronoNames_gear( names, i );
        if ( ChronoEmit_slips( g ) ) continue;                   // a load, below
        ChronoEmit_append( w, "\n    // %.*s in %.*s: input = ", (int)g->length, g->name, (int)g->labelLength, g->label );
        ChronoEmit_number( w, g->ratios[0] );
        ChronoEmit_append( w, " output, relative to %.*s. Chrono's ratio is output over input.\n", (int)ir->bodies[ g->body ].length, ir->bodies[ g->body ].name );
        ChronoEmit_append( w, "    ChVector3d axis%u = ", i );
        ChronoEmit_vector( w, ir->rotors[ g->input ].axis );
        ChronoEmit_append( w, ";\n"
                              "    model->%s = chrono_types::make_shared<ChShaftsGearbox>();\n"
                              "    model->%s->Initialize( model->%s, model->%s, model->%s, axis%u );\n"
                              "    model->%s->SetTransmissionRatio( 1 / ", member, member, ChronoNames_rotor( names, g->input ),
                           ChronoNames_rotor( names, g->output ), ChronoNames_body( names, g->body ), i, member );
        if ( g->ratios[0] < 0 ) ChronoEmit_append( w, "( " );
        ChronoEmit_number( w, g->ratios[0] );
        if ( g->ratios[0] == floor( g->ratios[0] ) && fabs( g->ratios[0] ) < 1e15 ) ChronoEmit_append( w, ".0" );
        if ( g->ratios[0] < 0 ) ChronoEmit_append( w, " )" );
        ChronoEmit_append( w, " );\n    system.Add( model->%s );\n", member );
    }

    for ( uint32_t i = 0 ; i < ir->differentialCount ; i++ )
    {
        const IrDifferential *d      = &ir->differentials[i];
        const char           *member = ChronoNames_differential( names, i );
        ChronoEmit_append( w, "\n    // %.*s: left + right = 2 input / ", (int)d->length, d->name );
        ChronoEmit_number( w, d->ratio );
        ChronoEmit_append( w, ", relative to %.*s, which takes the reaction\n"
                              "    Differential_build( system, &model->%s, ", (int)ir->bodies[ d->body ].length, ir->bodies[ d->body ].name, member );
        ChronoEmit_string( w, d->name, d->length, "" );
        ChronoEmit_append( w, ", model->%s, model->%s, model->%s, model->%s,\n                        ", ChronoNames_rotor( names, d->input ),
                           ChronoNames_rotor( names, d->left ), ChronoNames_rotor( names, d->right ), ChronoNames_body( names, d->body ) );
        ChronoEmit_vector( w, ir->rotors[ d->input ].axis );
        ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, ir->rotors[ d->left ].axis );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, d->ratio );
        ChronoEmit_append( w, " );\n" );
    }

    const char *loads = names->members[ names->loads ];
    if ( ir->engineCount == 0 && ir->converterCount == 0 && ir->clutchCount == 0 && ChronoEmit_slippingGears( ir ) == 0 ) return;
    if ( !ChronoEmit_hasForce( ir, IR_FORCE_BUSHING ) ) ChronoEmit_loads( w, names );   // else the first bushing has made it
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ )
    {
        const IrEngine *e      = &ir->engines[i];
        const IrBody   *b      = &ir->bodies[ e->body ];
        const char     *member = ChronoNames_engine( names, i );
        ChronoEmit_append( w, "\n    // %.*s: its torque on %s, and the reaction on %.*s\n"
                              "    model->%s = chrono_types::make_shared<EngineLoad>( model, model->%s, model->%s, ", (int)e->length, e->name,
                           ChronoNames_rotor( names, e->rotor ), (int)b->length, b->name, member, ChronoNames_rotor( names, e->rotor ),
                           ChronoNames_body( names, e->body ) );
        ChronoEmit_vector( w, ir->rotors[ e->rotor ].axis );
        ChronoEmit_append( w, ", Engine_%u );\n    model->%s->Add( model->%s );\n", i, loads, member );
    }
    for ( uint32_t i = 0 ; i < ir->converterCount ; i++ )
    {
        const IrConverter *c      = &ir->converters[i];
        const IrBody      *b      = &ir->bodies[ c->body ];
        const char        *member = ChronoNames_converter( names, i );
        const char        *curves[3] = { "capacity", c->coast != c->capacity ? "coast_capacity" : "capacity", "torque_ratio" };
        const uint32_t     maps[3]   = { c->capacity, c->coast, c->torqueRatio };
        ChronoEmit_append( w, "\n    // %.*s: between %s and %s, and the reaction on %.*s; its curves are\n    // for driving, for coasting, and the gain in torque\n"
                              "    model->%s = chrono_types::make_shared<ConverterLoad>( model->%s, model->%s, model->%s, ", (int)c->length, c->name,
                           ChronoNames_rotor( names, c->pump ), ChronoNames_rotor( names, c->turbine ), (int)b->length, b->name, member,
                           ChronoNames_rotor( names, c->pump ), ChronoNames_rotor( names, c->turbine ), ChronoNames_body( names, c->body ) );
        ChronoEmit_vector( w, ir->rotors[ c->pump ].axis );
        for ( uint32_t k = 0 ; k < 3 ; k++ )
        {
            ChronoEmit_append( w, ",\n        ConverterCurve{ Converter_%u_%s[0], Converter_%u_%s[1], %u }", i, curves[k], i, curves[k], ir->maps[ maps[k] ].counts[0] );
        }
        ChronoEmit_append( w, " );\n    model->%s->Add( model->%s );\n", loads, member );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        const IrClutch *c      = &ir->clutches[i];
        const char     *member = ChronoNames_clutch( names, i );
        ChronoEmit_append( w, "\n    // %.*s%s: %s to %s, up to its capacity\n"
                              "    model->%s = chrono_types::make_shared<ClutchLoad>( model, model->%s, model->%s, ", (int)c->length, c->name,
                           c->isLockup ? "'s lock-up" : "", ChronoNames_rotor( names, c->a ), ChronoNames_rotor( names, c->b ), member,
                           ChronoNames_rotor( names, c->a ), ChronoNames_rotor( names, c->b ) );
        ChronoEmit_number( w, c->capacity );
        ChronoEmit_append( w, " /* N m */, Clutch_%u );\n    model->%s->Add( model->%s );\n", i, loads, member );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        const IrGear *g      = &ir->gears[i];
        const IrBody *b      = &ir->bodies[ g->body ];
        const char   *member = ChronoNames_gear( names, i );
        if ( !ChronoEmit_slips( g ) ) continue;
        ChronoEmit_append( w, "\n    // %.*s: %s to %s in the gear it's in, up to its capacity at the\n    // input, and the reaction on %.*s, through a massless shaft that turns with it\n"
                              "    auto case%u    = chrono_types::make_shared<ChShaft>();\n"
                              "    auto case%uTie = chrono_types::make_shared<ChShaftBodyRotation>();\n"
                              "    case%u->SetName( ", (int)g->length, g->name, ChronoNames_rotor( names, g->input ), ChronoNames_rotor( names, g->output ),
                           (int)b->length, b->name, i, i, i );
        ChronoEmit_string( w, g->name, g->length, ".case" );
        ChronoEmit_append( w, " );\n    case%u->SetInertia( ", i );
        ChronoEmit_number( w, CHRONO_MASSLESS_INERTIA );
        ChronoEmit_append( w, " );\n"
                              "    system.AddShaft( case%u );\n"
                              "    case%uTie->Initialize( case%u, model->%s, ", i, i, i, ChronoNames_body( names, g->body ) );
        ChronoEmit_vector( w, ir->rotors[ g->input ].axis );
        ChronoEmit_append( w, " );\n"
                              "    system.Add( case%uTie );\n"
                              "    model->%s = chrono_types::make_shared<GearLoad>( model, model->%s, model->%s, case%u, ", i, member,
                           ChronoNames_rotor( names, g->input ), ChronoNames_rotor( names, g->output ), i );
        ChronoEmit_number( w, g->capacity );
        ChronoEmit_append( w, " /* N m */, Gear_%u );\n    model->%s->Add( model->%s );\n", i, loads, member );
    }
}

static void ChronoEmit_brakes( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    bool made = ChronoEmit_hasForce( ir, IR_FORCE_BUSHING ) || ir->engineCount > 0 || ir->converterCount > 0 || ir->clutchCount > 0 || ChronoEmit_slippingGears( ir ) > 0;
    if ( !made ) ChronoEmit_loads( w, names );
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        const IrBrake *b       = &ir->brakes[i];
        const IrBody  *wheel   = &ir->bodies[ b->wheel ];
        const IrBody  *carrier = &ir->bodies[ b->carrier ];
        const char    *member  = ChronoNames_brake( names, i );
        ChronoEmit_append( w, "\n    // %.*s: brake, %.*s -> %.*s, about this axis of the wheel, up to its capacity\n"
                              "    model->%s = chrono_types::make_shared<BrakeLoad>( model, model->%s, model->%s, ", (int)b->length, b->name,
                           (int)wheel->length, wheel->name, (int)carrier->length, carrier->name, member, ChronoNames_body( names, b->wheel ),
                           ChronoNames_body( names, b->carrier ) );
        ChronoEmit_vector( w, b->axis );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, b->capacity );
        ChronoEmit_append( w, " /* N m */, Brake_%u );\n    model->%s->Add( model->%s );\n", i, names->members[ names->loads ], member );
    }
}

// The continuous pids' integrals, in build().
static void ChronoEmit_integrals( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    const char *loads = names->members[ names->loads ];
    bool        made  = ir->brakeCount > 0 || ChronoEmit_hasForce( ir, IR_FORCE_BUSHING ) || ir->engineCount > 0 || ir->converterCount > 0
                     || ir->clutchCount > 0 || ChronoEmit_slippingGears( ir ) > 0;
    if ( !made ) ChronoEmit_loads( w, names );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c      = &ir->controllers[i];
        const char         *member = ChronoNames_controller( names, i );
        if ( !ChronoEmit_isContinuous( c ) ) continue;
        ChronoEmit_append( w, "\n    // %.*s: its integral is this shaft's speed\n"
                              "    model->%s = chrono_types::make_shared<ChShaft>();\n"
                              "    model->%s->SetName( ", (int)c->length, c->name, member, member );
        ChronoEmit_string( w, c->name, c->length, "" );
        ChronoEmit_append( w, " );\n"
                              "    model->%s->SetInertia( 1 );\n"
                              "    system.AddShaft( model->%s );\n"
                              "    model->%s->Add( chrono_types::make_shared<PidLoad>( model, model->%s, Pid_%u, Pid_%u_error ) );\n", member, member, loads, member, i, i );
    }
}

// step(), which stops at each controller's samples.
static void ChronoEmit_step( ChronoWriter *w, const IrModel *ir )
{
    bool friction = ChronoEmit_hasFriction( ir );
    bool motion   = ChronoEmit_motionDriver( ir ) != NULL;
    if ( !motion ) ChronoEmit_append( w, "\n%s\n%s", chronoTextCleanVelocities, friction ? chronoTextRestartFriction : chronoTextRestart );
    ChronoEmit_append( w, "\n"
                          "void step( ChSystem &system, Model *model, double h )\n"
                          "{\n"
                          "    double t   = system.GetChTime();\n"
                          "    double end = t + h;\n"
                          "    for ( ;; )\n"
                          "    {\n"
                          "%s"
                          "        double next = Controllers_next( model );\n"
                          "        if ( next > end - SAME_INSTANT ) break;\n"
                          "        system.DoStepDynamics( next - t );\n"
                          "        t = system.GetChTime();\n"
                          "    }\n"
                          "    system.DoStepDynamics( end - t );\n"
                          "}\n",
                       motion   ? "        Controllers_sample( model, t );      // a driven position or speed may jump: as at the start, no new accelerations\n"
                     : friction ? "        if ( Controllers_sample( model, t ) ) restart( system, model );\n"
                                : "        if ( Controllers_sample( model, t ) ) restart( system );\n" );
}

static void ChronoEmit_source( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const char *sources )
{
    const char *ns      = names->space;
    bool        graph   = ir->driverCount > 0 || ir->outputCount > 0 || ir->engineCount > 0 || ChronoEmit_hasFriction( ir ) || ir->controllerCount > 0;
    bool        lists   = ChronoEmit_sampled( ir ) > 0 && ChronoEmit_hasFriction( ir );   // of the friction devices
    bool        dofs    = ChronoEmit_hasDofSignal( ir );
    bool        mounts  = ChronoEmit_hasForce( ir, IR_FORCE_BUSHING );
    uint32_t    columns = ChronoEmit_outputColumns( ir );

    ChronoEmit_append( w, "// %s_chrono.cpp -- %s on Chrono: the engine layer, written by `ombdc --backend chrono`\n"
                          "// (Unreal.md U22). Don't edit it.\n"
                          "//\n"
                          "// It depends on Chrono alone; %s_chrono.h says how to use it.\n"
                          "\n"
                          "#include \"%s_chrono.h\"\n"
                          "\n"
                          "#include <math.h>\n"
                          "%s%s"
                          "\n",
                       ns, sources, ns, ns, ChronoEmit_hasChecked( ir ) || ChronoEmit_hasController( ir, IR_CONTROLLER_FSM ) ? "#include <stdexcept>\n#include <string>\n"
                                            : ir->differentialCount > 0 ? "#include <string>\n" : "", lists ? "#include <vector>\n" : "" );
    if ( ir->driverCount > 0 ) ChronoEmit_append( w, "#include \"chrono/functions/ChFunctionLambda.h\"\n" );
    ChronoEmit_append( w, "#include \"chrono/solver/ChDirectSolverLS.h\"\n"
                          "#include \"chrono/timestepper/ChTimestepperHHT.h\"\n"
                          "\n"
                          "using namespace chrono;\n"
                          "\n"
                          "namespace %s {\n", ns );

    if ( graph || mounts || ir->differentialCount > 0 || ir->converterCount > 0 )
    {
        ChronoEmit_append( w, "\nnamespace {\n" );
        if ( dofs ) ChronoEmit_append( w, "\n%s\n%s", chronoTextLevel, chronoTextDof );
        if ( graph ) ChronoEmit_signals( w, ir, names );
        if ( mounts ) ChronoEmit_append( w, "\n%s", chronoTextBushing );
        if ( ir->differentialCount > 0 ) ChronoEmit_append( w, "\n%s", chronoTextDifferentialBuild );
        if ( ir->engineCount > 0 || ir->converterCount > 0 ) ChronoEmit_append( w, "\n%s", chronoTextMap );
        if ( ir->engineCount > 0 ) ChronoEmit_engineLaws( w, ir );
        if ( ir->converterCount > 0 ) ChronoEmit_converterLaws( w, ir );
        if ( ChronoEmit_hasFriction( ir ) ) ChronoEmit_frictionLaws( w, ir );
        if ( lists ) ChronoEmit_frictions( w, ir, names );
        if ( ChronoEmit_continuous( ir ) > 0 ) ChronoEmit_pidLoads( w, ir );
        if ( ChronoEmit_sampled( ir ) > 0 ) ChronoEmit_controllers( w, ir, names );
        ChronoEmit_append( w, "\n}  // namespace\n" );
    }

    if ( columns > 0 )
    {
        ChronoEmit_append( w, "\nconst char *const outputNames[outputCount] = { " );
        for ( uint32_t i = 0 ; i < ir->outputCount ; i++ )
        {
            const IrOutput *o = &ir->outputs[i];
            if ( i > 0 ) ChronoEmit_append( w, ", " );
            if ( ChronoEmit_isScalar( ir->signals[ o->signal ].type ) )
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
        ChronoEmit_append( w, " };\n"
                              "\n"
                              "void outputs( const Model *model, double t, double values[] )\n"
                              "{\n"
                              "    Signals s;\n"
                              "    Signals_evaluate( model, t, &s );\n" );
        uint32_t column = 0;
        for ( uint32_t i = 0 ; i < ir->outputCount ; i++ )
        {
            uint32_t signal = ir->outputs[i].signal;
            if ( ChronoEmit_isScalar( ir->signals[ signal ].type ) )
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

    ChronoEmit_append( w, "\nvoid build( ChSystem &system, Model *model )\n"
                          "{\n"
                          "    system.SetGravitationalAcceleration( " );
    ChronoEmit_vector( w, ir->gravity );
    ChronoEmit_append( w, " );\n"
                          "\n"
                          "    // Bodies: mass, the inertia about the cg in root axes (diagonal, then\n"
                          "    // xy xz yz), and the cg.\n"
                          "    model->%s = chrono_types::make_shared<ChBody>();\n"
                          "    model->%s->SetName( \"world\" );\n"
                          "    model->%s->SetFixed( true );\n"
                          "    system.AddBody( model->%s );\n",
                       ChronoNames_body( names, 0 ), ChronoNames_body( names, 0 ), ChronoNames_body( names, 0 ), ChronoNames_body( names, 0 ) );
    for ( uint32_t i = 1 ; i < ir->bodyCount ; i++ ) ChronoEmit_body( w, ir, names, i );

    if ( ir->jointCount > 0 ) ChronoEmit_append( w, "\n    // Joints: kind, base -> follower, then the joint frame (origin; x, y and z axes).\n" );
    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ ) ChronoEmit_joint( w, ir, names, i );

    if ( ir->forceCount > 0 ) ChronoEmit_append( w, "\n    // Force elements, placed in the root frame, as assembled.\n" );
    if ( mounts ) ChronoEmit_loads( w, names );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ ) ChronoEmit_force( w, ir, names, i );
    if ( ir->rotorCount > 0 ) ChronoEmit_driveline( w, ir, names );
    if ( ir->brakeCount > 0 ) ChronoEmit_brakes( w, ir, names );
    if ( ChronoEmit_continuous( ir ) > 0 ) ChronoEmit_integrals( w, ir, names );
    ChronoEmit_append( w, "}\n\n%s%s}\n\n", chronoTextConfigureSolver, ChronoEmit_hasFriction( ir ) ? chronoTextConfigureFriction
                                                                        : ChronoEmit_continuous( ir ) > 0 ? chronoTextConfigurePid : "" );

    const IrDriver *motion = ChronoEmit_motionDriver( ir );
    if ( motion == NULL )
    {
        ChronoEmit_append( w, "%s", chronoTextStart );
    }
    else
    {
        const IrJoint *j = &ir->joints[ motion->joint ];
        ChronoEmit_append( w, "void start( ChSystem &system )\n"
                              "{\n"
                              "    // %.*s.%s.%s <- may ask for a position or speed the model isn't at,\n"
                              "    // which no finite acceleration reaches: the starting accelerations stay\n"
                              "    // at zero, and the run lags by half a step (Unreal.md U21, Open).\n"
                              "    (void)system;\n"
                              "}\n",
                           (int)j->length, j->name, j->type->dofs[ motion->dof ].name, ChronoEmit_levelName( j, motion ) );
    }
    if ( ChronoEmit_sampled( ir ) > 0 ) ChronoEmit_step( w, ir );
    ChronoEmit_append( w, "\n}  // namespace %s\n", ns );
}

//////////////////////////////////////////////////////////////////////////////
// <model>_ombd.cpp
//////////////////////////////////////////////////////////////////////////////

static const char *ChronoEmit_kind( IrJointKind kind )
{
    switch ( kind )
    {
    case IR_JOINT_LOCK:      return "JOINT_LOCK";
    case IR_JOINT_REVOLUTE:  return "JOINT_REVOLUTE";
    case IR_JOINT_PRISMATIC: return "JOINT_PRISMATIC";
    case IR_JOINT_SPHERICAL: return "JOINT_SPHERICAL";
    case IR_JOINT_UNIVERSAL: return "JOINT_UNIVERSAL";
    default:                 return "JOINT_DISTANCE";
    }
}

static void ChronoEmit_adapter( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const char *sources )
{
    const char     *ns       = names->space;
    const IrSystem *root     = &ir->systems[0];
    uint32_t        columns  = ChronoEmit_outputColumns( ir );
    uint32_t        oneDof   = 0;
    uint32_t        settable = 0;
    bool            distance = false;
    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
    {
        const IrJoint *j = &ir->joints[i];
        if ( ChronoEmit_hasOneDof( j->kind ) ) oneDof++;
        if ( ChronoEmit_hasOneDof( j->kind ) && j->follower != IR_WORLD ) settable++;
        if ( j->kind == IR_JOINT_DISTANCE ) distance = true;
    }

    ChronoEmit_append( w, "// %s_ombd.cpp -- the OMBD adapter over %s_chrono.h, written by\n"
                          "// `ombdc --backend chrono --adapter` (Unreal.md U22). Don't edit it.\n"
                          "//\n"
                          "// It implements ombd_adapter.h, the C interface every engine's adapter\n"
                          "// shares, so a driver runs %s without knowing it's Chrono underneath.\n"
                          "// Build it with the engine layer into a DLL (OMBD_EXPORTS), or link it\n"
                          "// statically with an OMBD_FUNCTION_PREFIX.\n"
                          "\n"
                          "#include \"ombd_adapter.h\"\n"
                          "#include \"%s_chrono.h\"\n"
                          "\n"
                          "#include <exception>\n"
                          "#include <math.h>\n"
                          "#include <stdio.h>\n"
                          "#include <string.h>\n"
                          "\n",
                       ns, ns, sources, ns );
    if ( distance ) ChronoEmit_append( w, "#include \"chrono/physics/ChLinkDistance.h\"\n" );
    ChronoEmit_append( w, "#include \"chrono/physics/ChSystemNSC.h\"\n"
                          "\n"
                          "using namespace chrono;\n"
                          "\n"
                          "// One run of the model: the system it owns, and the model's parts.\n"
                          "struct OmbdInstance\n"
                          "{\n"
                          "    ChSystemNSC system;\n"
                          "    %s::Model model;\n"
                          "};\n"
                          "\n"
                          "namespace {\n", ns );

    if ( oneDof > 0 )   ChronoEmit_append( w, "\n%s\n%s", chronoTextLevel, chronoTextDof );
    if ( ir->jointCount > 0 ) ChronoEmit_append( w, "\n%s\n%s", chronoTextKind, chronoTextDrift );
    if ( settable > 0 ) ChronoEmit_append( w, "\n%s", chronoTextSetInitial );

    if ( oneDof > 0 )
    {
        ChronoEmit_append( w, "\n// The revolute and prismatic joints' DOFs, in IR order.\n"
                              "const char *const jointNames[] = { " );
        uint32_t n = 0;
        for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
        {
            const IrJoint *j = &ir->joints[i];
            if ( !ChronoEmit_hasOneDof( j->kind ) ) continue;
            if ( n++ > 0 ) ChronoEmit_append( w, ", " );
            ChronoEmit_string( w, j->name, j->length, j->kind == IR_JOINT_REVOLUTE ? ".angle" : ".disp" );
        }
        ChronoEmit_append( w, " };\n" );
    }

    if ( ir->inputCount > 0 )
    {
        ChronoEmit_append( w, "\nconst char *const inputNames[] = { " );
        for ( uint32_t i = 0 ; i < ir->inputCount ; i++ )
        {
            if ( i > 0 ) ChronoEmit_append( w, ", " );
            ChronoEmit_string( w, ir->inputs[i].name, ir->inputs[i].length, "" );
        }
        ChronoEmit_append( w, " };\n" );
    }

    ChronoEmit_append( w, "\nconst OmbdDescription description =\n"
                          "{\n"
                          "    OMBD_ADAPTER_VERSION,\n"
                          "    " );
    ChronoEmit_string( w, root->name, root->length, "" );
    ChronoEmit_append( w, ",\n    " );
    ChronoEmit_string( w, sources, (uint32_t)strlen( sources ), "" );
    ChronoEmit_append( w, ",\n    \"chrono\",\n    " );
    ChronoEmit_number( w, ir->horizon );
    ChronoEmit_append( w, ",  // horizon, s (0: none given)\n    " );
    ChronoEmit_number( w, ir->outputPeriod );
    ChronoEmit_append( w, ",  // output period, s (0: none given)\n" );
    if ( columns > 0 ) ChronoEmit_append( w, "    %s::outputCount, %s::outputNames,\n", ns, ns );
    else               ChronoEmit_append( w, "    0, nullptr,  // outputs: none\n" );
    if ( ir->inputCount > 0 ) ChronoEmit_append( w, "    %u, inputNames,\n", ir->inputCount );
    else                      ChronoEmit_append( w, "    0, nullptr,  // inputs and open ports (D80, U22): none\n" );
    ChronoEmit_append( w, "    0, nullptr,  // knobs (D35): none yet\n" );
    if ( oneDof > 0 ) ChronoEmit_append( w, "    %u, jointNames,\n", oneDof );
    else              ChronoEmit_append( w, "    0, nullptr,  // one-DOF joints: none\n" );
    ChronoEmit_append( w, "};\n"
                          "\n"
                          "// Say what went wrong: the interface returns only that something did.\n"
                          "int fail( const std::exception &error )\n"
                          "{\n"
                          "    fprintf( stderr, \"%%s: %%s\\n\", description.model, error.what() );\n"
                          "    return OMBD_ERROR;\n"
                          "}\n"
                          "\n"
                          "}  // namespace\n" );

    // The entry points.
    ChronoEmit_append( w, "\n"
                          "int OMBD_NAME( ombd_version )( void )\n"
                          "{\n"
                          "    return OMBD_ADAPTER_VERSION;\n"
                          "}\n"
                          "\n"
                          "const OmbdDescription *OMBD_NAME( ombd_describe )( void )\n"
                          "{\n"
                          "    return &description;\n"
                          "}\n"
                          "\n"
                          "OmbdInstance *OMBD_NAME( ombd_instantiate )( void )\n"
                          "{\n"
                          "    OmbdInstance *instance = nullptr;\n"
                          "    try\n"
                          "    {\n"
                          "        instance = new OmbdInstance();\n"
                          "        %s::build( instance->system, &instance->model );\n"
                          "        %s::configureSolver( instance->system );\n"
                          "        return instance;\n"
                          "    }\n"
                          "    catch ( ... )\n"
                          "    {\n"
                          "        delete instance;\n"
                          "        return nullptr;\n"
                          "    }\n"
                          "}\n"
                          "\n"
                          "void OMBD_NAME( ombd_free )( OmbdInstance *instance )\n"
                          "{\n"
                          "    delete instance;\n"
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_setKnob )( OmbdInstance *instance, const char *name, double value )\n"
                          "{\n"
                          "    (void)instance;\n"
                          "    (void)name;\n"
                          "    (void)value;\n"
                          "    return OMBD_UNKNOWN_NAME;\n"
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_setInitial )( OmbdInstance *instance, const char *joint, double value )\n"
                          "{\n",
                       ns, ns );
    if ( settable == 0 )
    {
        ChronoEmit_append( w, "    (void)instance;\n"
                              "    (void)joint;\n"
                              "    (void)value;\n"
                              "    return OMBD_UNKNOWN_NAME;\n"
                              "}\n" );
    }
    else
    {
        ChronoEmit_append( w, "    %s::Model &m = instance->model;\n"
                              "    try\n"
                              "    {\n", ns );
        for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
        {
            const IrJoint *j = &ir->joints[i];
            if ( !ChronoEmit_hasOneDof( j->kind ) || j->follower == IR_WORLD ) continue;
            ChronoEmit_append( w, "        if ( strcmp( joint, " );
            ChronoEmit_string( w, j->name, j->length, "" );
            ChronoEmit_append( w, " ) == 0 )\n"
                                  "        {\n"
                                  "            setInitial( instance->system, *m.%s, *m.%s, %s, value );\n"
                                  "            return OMBD_OK;\n"
                                  "        }\n",
                               ChronoNames_joint( names, i ), ChronoNames_body( names, j->follower ),
                               j->kind == IR_JOINT_REVOLUTE ? "true" : "false" );
        }
        ChronoEmit_append( w, "    }\n"
                              "    catch ( ... )\n"
                              "    {\n"
                              "        return OMBD_ERROR;\n"
                              "    }\n"
                              "    return OMBD_UNKNOWN_NAME;\n"
                              "}\n" );
    }

    ChronoEmit_append( w, "\n"
                          "int OMBD_NAME( ombd_start )( OmbdInstance *instance )\n"
                          "{\n"
                          "    try\n"
                          "    {\n"
                          "        %s::start( instance->system );\n"
                          "        return OMBD_OK;\n"
                          "    }\n"
                          "    catch ( const std::exception &error )\n"
                          "    {\n"
                          "        return fail( error );\n"
                          "    }\n"
                          "    catch ( ... )\n"
                          "    {\n"
                          "        return OMBD_ERROR;\n"
                          "    }\n"
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_setInputs )( OmbdInstance *instance, const double *values )\n"
                          "{\n",
                       ns );
    if ( ir->inputCount == 0 ) ChronoEmit_append( w, "    (void)instance;\n    (void)values;\n" );
    for ( uint32_t i = 0 ; i < ir->inputCount ; i++ )
    {
        ChronoEmit_append( w, "    instance->model.%s = values[%u];\n", ChronoNames_input( names, i ), i );
    }
    char advance[2 * CHRONO_NAME_SIZE] = "instance->system.DoStepDynamics( h )";
    if ( ChronoEmit_sampled( ir ) > 0 ) snprintf( advance, sizeof( advance ), "%s::step( instance->system, &instance->model, h )", ns );
    ChronoEmit_append( w, "    return OMBD_OK;\n"
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_step )( OmbdInstance *instance, double h )\n"
                          "{\n"
                          "    try\n"
                          "    {\n"
                          "        %s;\n"
                          "        return OMBD_OK;\n"
                          "    }\n"
                          "    catch ( const std::exception &error )\n"
                          "    {\n"
                          "        return fail( error );\n"
                          "    }\n"
                          "    catch ( ... )\n"
                          "    {\n"
                          "        return OMBD_ERROR;\n"
                          "    }\n"
                          "}\n"
                          "\n"
                          "double OMBD_NAME( ombd_time )( const OmbdInstance *instance )\n"
                          "{\n"
                          "    return instance->system.GetChTime();\n"
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_getOutputs )( const OmbdInstance *instance, double *values )\n"
                          "{\n", advance );
    if ( columns > 0 )
    {
        ChronoEmit_append( w, "    try\n"
                              "    {\n"
                              "        %s::outputs( &instance->model, instance->system.GetChTime(), values );\n"
                              "        return OMBD_OK;\n"
                              "    }\n"
                              "    catch ( const std::exception &error )\n"
                              "    {\n"
                              "        return fail( error );\n"
                              "    }\n", ns );
    }
    else ChronoEmit_append( w, "    (void)instance;\n    (void)values;\n    return OMBD_OK;\n" );
    ChronoEmit_append( w, "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_getJointDofs )( const OmbdInstance *instance, double *values )\n"
                          "{\n" );
    if ( oneDof == 0 )
    {
        ChronoEmit_append( w, "    (void)instance;\n    (void)values;\n" );
    }
    else
    {
        ChronoEmit_append( w, "    const %s::Model &m = instance->model;\n", ns );
        uint32_t n = 0;
        for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
        {
            const IrJoint *j = &ir->joints[i];
            if ( !ChronoEmit_hasOneDof( j->kind ) ) continue;
            ChronoEmit_append( w, "    values[%u] = dof( *m.%s, *m.%s, *m.%s, %s, LEVEL_POS );\n", n++, ChronoNames_joint( names, i ),
                               ChronoNames_body( names, j->base ), ChronoNames_body( names, j->follower ),
                               j->kind == IR_JOINT_REVOLUTE ? "true" : "false" );
        }
    }
    ChronoEmit_append( w, "    return OMBD_OK;\n"
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_getDrift )( const OmbdInstance *instance, double *pos, double *rot )\n"
                          "{\n"
                          "    *pos = 0;\n"
                          "    *rot = 0;\n" );
    if ( ir->jointCount == 0 )
    {
        ChronoEmit_append( w, "    (void)instance;\n" );
    }
    else
    {
        ChronoEmit_append( w, "    const %s::Model &m = instance->model;\n", ns );
        for ( uint32_t i = 0 ; i < ir->jointCount ; i++ )
        {
            ChronoEmit_append( w, "    worstDrift( *m.%s, %s, pos, rot );\n", ChronoNames_joint( names, i ), ChronoEmit_kind( ir->joints[i].kind ) );
        }
    }
    ChronoEmit_append( w, "    return OMBD_OK;\n"
                          "}\n" );
}

//////////////////////////////////////////////////////////////////////////////
// The files
//////////////////////////////////////////////////////////////////////////////

static void ChronoEmit_file( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const char *sources, ChronoFile file )
{
    switch ( file )
    {
    case CHRONO_FILE_HEADER:  ChronoEmit_header( w, ir, names, sources );  break;
    case CHRONO_FILE_SOURCE:  ChronoEmit_source( w, ir, names, sources );  break;
    case CHRONO_FILE_ADAPTER: ChronoEmit_adapter( w, ir, names, sources ); break;
    default:                  break;
    }
}

static uint32_t ChronoEmit_finish( ChronoWriter *w )
{
    if ( w->buffer != NULL && w->size > 0 ) w->buffer[ w->used < w->size ? w->used : w->size - 1 ] = '\0';
    return w->used;
}

uint32_t IrModel_formatChrono( const IrModel *ir, const char *sources, ChronoFile file, char *buffer, uint32_t size )
{
    ChronoWriter writer = { buffer, size, 0 };
    ChronoNames  names;
    if ( !ChronoNames_make( ir, &names ) ) return ChronoEmit_finish( &writer );
    ChronoEmit_file( &writer, ir, &names, sources, file );
    ChronoNames_free( &names );
    return ChronoEmit_finish( &writer );
}

uint32_t IrModel_formatChronoAll( const IrModel *ir, const char *sources, bool adapter, char *buffer, uint32_t size )
{
    ChronoWriter writer = { buffer, size, 0 };
    ChronoNames  names;
    if ( !ChronoNames_make( ir, &names ) ) return ChronoEmit_finish( &writer );
    for ( uint32_t f = 0 ; f < (uint32_t)( adapter ? CHRONO_FILE_COUNT : CHRONO_FILE_ADAPTER ) ; f++ )
    {
        char name[CHRONO_NAME_SIZE + 16];
        IrModel_chronoFileName( ir, (ChronoFile)f, name, sizeof( name ) );
        ChronoEmit_append( &writer, "%s//// %s\n", f > 0 ? "\n" : "", name );
        ChronoEmit_file( &writer, ir, &names, sources, (ChronoFile)f );
    }
    ChronoNames_free( &names );
    return ChronoEmit_finish( &writer );
}
