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
// A tire (U30) is a hidden belt body, a generated ChLoad that hangs it on the wheel,
// and another that presses and drags its tread on the ground. Chrono::Vehicle's own
// tires are other models, with parameters the language doesn't have.
//
// A joint's load (D241, U32) is Chrono's own reaction, turned to the root's axes, and a
// force or torque motor's effort with it. A `load` (D242) is a generated ChLoad. A TSDA
// whose spring is a curve (D243) is a ChLinkTSDA with a function for its force, whose
// slope ChLinkTSDA finds by differences.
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

// Which signals depend on a joint's load at the same instant. A sampled controller's
// output doesn't: it holds what an earlier sample gave.
static bool *ChronoEmit_loadReaders( const IrModel *ir )
{
    bool *reads = (bool *)calloc( ir->signalCount, sizeof( bool ) );
    if ( reads == NULL ) return NULL;
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )           // operands come first
    {
        const IrSignal *s = &ir->signals[i];
        reads[i] = s->kind == IR_SIGNAL_JOINT_LOAD || reads[ s->a ] || reads[ s->b ] || reads[ s->c ];
    }
    return reads;
}

// A driver may not depend on a joint's load: the load depends on the driver within
// the same instant, and nothing here solves for the two together (U32).
static bool tryCheckLoadReaders( const IrModel *ir, BackendError *error )
{
    bool *reads = ChronoEmit_loadReaders( ir );
    if ( reads == NULL ) return ChronoEmit_fail( error, "out of memory" );

    const char *name   = NULL;                                   // what depends on one
    uint32_t    length = 0;
    const char *port   = "";
    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        if ( !reads[ ir->drivers[i].signal ] ) continue;
        name   = ir->joints[ ir->drivers[i].joint ].name;
        length = ir->joints[ ir->drivers[i].joint ].length;
        port   = "driver";
    }
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( !reads[ ir->forces[i].force ] && !reads[ ir->forces[i].torque ] ) continue;
        name   = ir->forces[i].name;
        length = ir->forces[i].length;
        port   = reads[ ir->forces[i].force ] ? "force" : "torque";
    }
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ )
    {
        if ( !reads[ ir->engines[i].throttle ] ) continue;
        name   = ir->engines[i].name;
        length = ir->engines[i].length;
        port   = "throttle";
    }
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        if ( !reads[ ir->brakes[i].cmd ] ) continue;
        name   = ir->brakes[i].name;
        length = ir->brakes[i].length;
        port   = "cmd";
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        if ( !reads[ ir->clutches[i].cmd ] ) continue;
        name   = ir->clutches[i].name;
        length = ir->clutches[i].length;
        port   = "cmd";
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        if ( !reads[ ir->gears[i].signal ] ) continue;
        name   = ir->gears[i].name;
        length = ir->gears[i].length;
        port   = "gear";
    }
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c = &ir->controllers[i];
        for ( uint32_t p = 0 ; p < c->inputCount && ChronoEmit_isContinuous( c ) ; p++ )
        {
            if ( !reads[ ir->controllerInputs[ c->firstInput + p ].signal ] ) continue;
            name   = c->name;
            length = c->length;
            port   = "input";
        }
    }
    free( reads );
    if ( name == NULL ) return true;
    return ChronoEmit_fail( error, "not implemented yet: the %s of '%.*s' depends on a joint's load, which depends on it at the same instant; "
                                   "a sampled controller between them would break the loop", port, (int)length, name );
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
            if ( s->op > OP_MOD && s->op != OP_DOT && s->op != OP_CROSS ) return ChronoEmit_fail( error, "not implemented yet: this operator in a signal (signal #%u)", i );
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
    return tryCheckLoadReaders( ir, error );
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

// A part of a generated file that an editor can fold: `#pragma region`. One that turns
// out to hold nothing isn't written, so its caller needn't know what its model has. No
// apostrophes in a title: a compiler may read one as the start of a character.
struct ChronoRegion
{
    const char *title;
    bool        inside;          // of a function or a struct, so indented
    uint32_t    start;
    uint32_t    body;
};

static ChronoRegion ChronoEmit_region( ChronoWriter *w, bool inside, const char *title, const char *note = "" )
{
    ChronoRegion region = { title, inside, w->used, 0 };
    ChronoEmit_append( w, "\n%s#pragma region %s\n%s%s", inside ? "    " : "", title, note[0] != '\0' ? "\n" : "", note );
    region.body = w->used;
    return region;
}

static void ChronoEmit_endRegion( ChronoWriter *w, const ChronoRegion *region )
{
    if ( w->used == region->body ) w->used = region->start;
    else ChronoEmit_append( w, "\n%s#pragma endregion  // %s\n", region->inside ? "    " : "", region->title );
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
    uint32_t  tires;                         // three for each: its belt, its sidewall and its tread
    uint32_t  basicTires;                    // two for each: the tire, and its load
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
    names->tires   = names->clutches + ir->clutchCount;
    names->basicTires = names->tires + 3 * ir->tireCount;
    names->inputs  = names->basicTires + 2 * ir->basicTireCount;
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
    for ( uint32_t i = 0 ; i < 3 * ir->tireCount ; i++ )
    {
        static const char *const parts[3] = { "belt", "sidewall", "tread" };
        const IrTire *t = &ir->tires[ i / 3 ];
        char          text[CHRONO_NAME_SIZE];
        snprintf( text, sizeof( text ), "%.*s_%s", (int)t->length, t->name, parts[ i % 3 ] );
        ChronoNames_add( names, names->tires + i, text, (uint32_t)strlen( text ) );
    }
    for ( uint32_t i = 0 ; i < 2 * ir->basicTireCount ; i++ )
    {
        const IrBasicTire *t = &ir->basicTires[ i / 2 ];
        char               text[CHRONO_NAME_SIZE];
        snprintf( text, sizeof( text ), "%.*s%s", (int)t->length, t->name, i % 2 == 0 ? "" : "_load" );
        ChronoNames_add( names, names->basicTires + i, text, (uint32_t)strlen( text ) );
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
static const char *ChronoNames_belt( const ChronoNames *names, uint32_t i ) { return names->members[ names->tires + 3 * i ]; }
static const char *ChronoNames_sidewall( const ChronoNames *names, uint32_t i ) { return names->members[ names->tires + 3 * i + 1 ]; }
static const char *ChronoNames_tread( const ChronoNames *names, uint32_t i ) { return names->members[ names->tires + 3 * i + 2 ]; }
static const char *ChronoNames_basicTire( const ChronoNames *names, uint32_t i ) { return names->members[ names->basicTires + 2 * i ]; }
static const char *ChronoNames_basicLoad( const ChronoNames *names, uint32_t i ) { return names->members[ names->basicTires + 2 * i + 1 ]; }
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

// Is a map over one axis read, as a signal, a TSDA's curve or a tire's insert?
static bool ChronoEmit_hasMapSignal( const IrModel *ir )
{
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        if ( ir->signals[i].kind == IR_SIGNAL_MAP ) return true;
    }
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( ir->forces[i].hasCurve || ir->forces[i].hasDamperCurve ) return true;
    }
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        if ( ir->tires[i].hasInsert ) return true;
    }
    return false;
}

static bool ChronoEmit_hasJointLoad( const IrModel *ir )
{
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        if ( ir->signals[i].kind == IR_SIGNAL_JOINT_LOAD ) return true;
    }
    return false;
}

static bool ChronoEmit_hasCurvedSpring( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( ir->forces[i].hasCurve || ir->forces[i].hasDamperCurve ) return true;
    }
    return false;
}

// Is a TSDA's damper a map (D245)? Then it is a load, and not a ChLinkTSDA.
static bool ChronoEmit_hasShock( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( ir->forces[i].hasDamperCurve ) return true;
    }
    return false;
}

// Does a tire have an insert (D247)?
static bool ChronoEmit_hasInsert( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        if ( ir->tires[i].hasInsert ) return true;
    }
    return false;
}

// Is a tire's ground a map (D91)?
static bool ChronoEmit_uneven( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        if ( ir->surfaces[ ir->tires[i].surface ].hasMap ) return true;
    }
    return false;
}

// The same for the basic tires.
static bool ChronoEmit_basicUneven( const IrModel *ir )
{
    for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ )
    {
        if ( ir->surfaces[ ir->basicTires[i].surface ].hasMap ) return true;
    }
    return false;
}

static bool ChronoEmit_hasTires( const IrModel *ir )
{
    return ir->tireCount > 0 || ir->basicTireCount > 0;
}

// Does the engine layer have a step() of its own? For controllers' samples (U28), and for
// Chrono's tires, which work out their forces between steps (U38).
static bool ChronoEmit_steps( const IrModel *ir )
{
    return ChronoEmit_sampled( ir ) > 0 || ir->basicTireCount > 0;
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

static const char chronoTextJointLoad[] =
    "// The whole load a joint puts on its right-hand body (D241), at the joint's point and\n"
    "// along the root's axes. `right` is the link's body 1 or its body 2. A force or torque\n"
    "// motor's effort is no part of Chrono's reaction, so it comes as `effort`, along the\n"
    "// joint's axis on the right-hand body.\n"
    "ChVector3d jointForce( const ChLink &link, int right, double effort = 0 )\n"
    "{\n"
    "    ChFramed   frame = right == 1 ? link.GetFrame1Abs() : link.GetFrame2Abs();\n"
    "    ChVector3d load  = right == 1 ? link.GetReaction1().force : link.GetReaction2().force;\n"
    "    return frame.TransformDirectionLocalToParent( load ) + link.GetFrame2Abs().GetRotMat().GetAxisZ() * effort;\n"
    "}\n"
    "\n"
    "ChVector3d jointTorque( const ChLink &link, int right, double effort = 0 )\n"
    "{\n"
    "    ChFramed   frame = right == 1 ? link.GetFrame1Abs() : link.GetFrame2Abs();\n"
    "    ChVector3d load  = right == 1 ? link.GetReaction1().torque : link.GetReaction2().torque;\n"
    "    return frame.TransformDirectionLocalToParent( load ) + link.GetFrame2Abs().GetRotMat().GetAxisZ() * effort;\n"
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
    "    JOINT_PLANAR,\n"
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
    "    case JOINT_PLANAR:\n"
    "        // Frame 1's origin stays in the plane, and the normals parallel.\n"
    "        *pos = fabs( gap.Dot( r2.GetAxisZ() ) );\n"
    "        *rot = angleBetween( r1.GetAxisZ(), r2.GetAxisZ() );\n"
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

static const char chronoTextSolver[] =
    "namespace {\n"
    "\n"
    "// The solver. A model's matrix keeps its pattern from one iteration to the next,\n"
    "// and most of a sparse solver's time goes into finding a good order to eliminate\n"
    "// it in. This one finds the order once, by the pivots' size and by how few new\n"
    "// entries they make, and then only redoes the numbers. Each solution is checked\n"
    "// against the matrix itself: a poor one gets a new order, and if that doesn't\n"
    "// help, as when joints are redundant and the matrix is singular, SparseQR. It then\n"
    "// searches for an order again after 1, 3, 7 and at last every 63 factorizations.\n"
    "struct OrderedLU : public ChDirectSolverLS\n"
    "{\n"
    "    typedef Eigen::SparseQR<ChSparseMatrix, Eigen::COLAMDOrdering<int>> Fallback;\n"
    "\n"
    "    SolverCounts           counts;\n"
    "    int                    n = 0;\n"
    "    std::vector<int>       starts, columns;       // the pattern the order was found for, by rows\n"
    "    std::vector<int>       rowAt, columnAt;       // which row and column are eliminated at each step\n"
    "    std::vector<int>       position;              // each entry's column, as a step\n"
    "    std::vector<int>       first, pivot, column;  // the factors' rows: L before the pivot, U from it on\n"
    "    std::vector<double>    value, work;\n"
    "    std::vector<double>    full;                  // the matrix, in full, while an order is sought\n"
    "    std::vector<char>      there;\n"
    "    ChVectorDynamic<>      residual, scale, moved;\n"
    "    std::unique_ptr<Fallback> qr;\n"
    "    bool                   ordered = false, fallen = false;\n"
    "    int                    pause = 0, rest = 0;   // after a search in vain, factorizations before the next\n"
    "\n"
    "    // Whether the matrix still has the pattern the order was found for.\n"
    "    bool samePattern() const\n"
    "    {\n"
    "        int count = (int)m_mat.nonZeros();\n"
    "        return n == (int)m_mat.rows() && (int)columns.size() == count\n"
    "            && std::equal( starts.begin(), starts.end(), m_mat.outerIndexPtr() )\n"
    "            && std::equal( columns.begin(), columns.end(), m_mat.innerIndexPtr() );\n"
    "    }\n"
    "\n"
    "    // Eliminate the matrix once, choosing each pivot (Markowitz): among those within a\n"
    "    // factor of 20 of the largest in their column, the one that can make the fewest new\n"
    "    // entries. The sparsest rows and columns are looked at first, and the rest only while\n"
    "    // they could do better, as a pivot may vanish in mid-run, and a new order must not\n"
    "    // hold up a step for long. False if the matrix is singular.\n"
    "    bool findOrder()\n"
    "    {\n"
    "        const double small = 1e-11;               // of a row's largest entry: rounding, not a pivot\n"
    "        counts.orders++;\n"
    "        n = (int)m_mat.rows();\n"
    "        starts.assign( m_mat.outerIndexPtr(), m_mat.outerIndexPtr() + n + 1 );\n"
    "        columns.assign( m_mat.innerIndexPtr(), m_mat.innerIndexPtr() + m_mat.nonZeros() );\n"
    "\n"
    "        full.assign( (size_t)n * n, 0 );\n"
    "        there.assign( (size_t)n * n, 0 );\n"
    "        std::vector<std::vector<int>> row( n ), inColumn( n ), lower( n ), upper( n );   // the first two of what is left\n"
    "        for ( int i = 0 ; i < n ; i++ )\n"
    "        {\n"
    "            double most = 0;\n"
    "            for ( int k = starts[i] ; k < starts[i + 1] ; k++ ) most = fmax( most, fabs( m_mat.valuePtr()[k] ) );\n"
    "            if ( !( most > 0 ) || !isfinite( most ) ) return false;\n"
    "            for ( int k = starts[i] ; k < starts[i + 1] ; k++ )\n"
    "            {\n"
    "                size_t at = (size_t)i * n + columns[k];\n"
    "                full[at]  = m_mat.valuePtr()[k] / most;\n"
    "                there[at] = 1;\n"
    "                row[i].push_back( columns[k] );\n"
    "                inColumn[columns[k]].push_back( i );\n"
    "            }\n"
    "        }\n"
    "\n"
    "        std::vector<int> stepOf( n, -1 ), rowsLeft( n ), columnsLeft( n );\n"
    "        for ( int i = 0 ; i < n ; i++ ) rowsLeft[i] = columnsLeft[i] = i;\n"
    "        rowAt.assign( n, -1 );\n"
    "        columnAt.assign( n, -1 );\n"
    "        for ( int s = 0 ; s < n ; s++ )\n"
    "        {\n"
    "            long long fewest = LLONG_MAX;\n"
    "            double    size   = 0;\n"
    "            auto look = [&]( int i, int j )\n"
    "            {\n"
    "                double    here = fabs( full[(size_t)i * n + j] );\n"
    "                long long made = (long long)( row[i].size() - 1 ) * (long long)( inColumn[j].size() - 1 );\n"
    "                if ( here <= small || made > fewest || ( made == fewest && here <= size ) ) return;\n"
    "                for ( int other : inColumn[j] )\n"
    "                {\n"
    "                    if ( here < 0.05 * fabs( full[(size_t)other * n + j] ) ) return;\n"
    "                }\n"
    "                fewest = made;\n"
    "                size   = here;\n"
    "                rowAt[s]    = i;\n"
    "                columnAt[s] = j;\n"
    "            };\n"
    "            // Past this many entries in both its row and its column, no pivot makes fewer.\n"
    "            for ( size_t many = 1 ; many <= (size_t)( n - s ) && fewest > (long long)( ( many - 1 ) * ( many - 1 ) ) ; many++ )\n"
    "            {\n"
    "                for ( int i : rowsLeft )\n"
    "                {\n"
    "                    if ( row[i].size() != many ) continue;\n"
    "                    for ( int j : row[i] ) look( i, j );\n"
    "                }\n"
    "                for ( int j : columnsLeft )\n"
    "                {\n"
    "                    if ( inColumn[j].size() != many ) continue;\n"
    "                    for ( int i : inColumn[j] ) look( i, j );\n"
    "                }\n"
    "            }\n"
    "            if ( rowAt[s] < 0 ) return false;\n"
    "\n"
    "            int p = rowAt[s], c = columnAt[s];\n"
    "            stepOf[c] = s;\n"
    "            upper[p]  = row[p];\n"
    "            rowsLeft.erase( std::find( rowsLeft.begin(), rowsLeft.end(), p ) );\n"
    "            columnsLeft.erase( std::find( columnsLeft.begin(), columnsLeft.end(), c ) );\n"
    "            for ( int j : row[p] ) inColumn[j].erase( std::find( inColumn[j].begin(), inColumn[j].end(), p ) );\n"
    "            for ( int i : inColumn[c] )\n"
    "            {\n"
    "                size_t at    = (size_t)i * n;\n"
    "                double times = full[at + c] / full[(size_t)p * n + c];\n"
    "                lower[i].push_back( s );\n"
    "                row[i].erase( std::find( row[i].begin(), row[i].end(), c ) );\n"
    "                for ( int j : row[p] )\n"
    "                {\n"
    "                    if ( j == c ) continue;\n"
    "                    if ( !there[at + j] )\n"
    "                    {\n"
    "                        row[i].push_back( j );\n"
    "                        inColumn[j].push_back( i );\n"
    "                    }\n"
    "                    there[at + j] = 1;\n"
    "                    full[at + j] -= times * full[(size_t)p * n + j];\n"
    "                }\n"
    "            }\n"
    "        }\n"
    "\n"
    "        // The factors' pattern, in the order found.\n"
    "        first.assign( 1, 0 );\n"
    "        pivot.assign( n, 0 );\n"
    "        column.clear();\n"
    "        for ( int s = 0 ; s < n ; s++ )\n"
    "        {\n"
    "            std::vector<int> &u = upper[rowAt[s]];\n"
    "            for ( int &j : u ) j = stepOf[j];\n"
    "            std::sort( u.begin(), u.end() );\n"
    "            column.insert( column.end(), lower[rowAt[s]].begin(), lower[rowAt[s]].end() );\n"
    "            pivot[s] = (int)column.size();\n"
    "            column.insert( column.end(), u.begin(), u.end() );\n"
    "            first.push_back( (int)column.size() );\n"
    "        }\n"
    "        position.resize( columns.size() );\n"
    "        for ( size_t k = 0 ; k < columns.size() ; k++ ) position[k] = stepOf[columns[k]];\n"
    "        value.assign( column.size(), 0 );\n"
    "        work.assign( n, 0 );\n"
    "        return true;\n"
    "    }\n"
    "\n"
    "    // The numbers alone, row by row, in the order found.\n"
    "    void eliminate()\n"
    "    {\n"
    "        const double *entry = m_mat.valuePtr();\n"
    "        for ( int s = 0 ; s < n ; s++ )\n"
    "        {\n"
    "            int row = rowAt[s];\n"
    "            for ( int k = starts[row] ; k < starts[row + 1] ; k++ ) work[position[k]] = entry[k];\n"
    "            for ( int k = first[s] ; k < pivot[s] ; k++ )\n"
    "            {\n"
    "                int    c     = column[k];\n"
    "                double times = work[c] / value[pivot[c]];\n"
    "                work[c] = times;\n"
    "                if ( times == 0 ) continue;\n"
    "                for ( int m = pivot[c] + 1 ; m < first[c + 1] ; m++ ) work[column[m]] -= times * value[m];\n"
    "            }\n"
    "            for ( int k = first[s] ; k < first[s + 1] ; k++ )\n"
    "            {\n"
    "                value[k]        = work[column[k]];\n"
    "                work[column[k]] = 0;\n"
    "            }\n"
    "        }\n"
    "    }\n"
    "\n"
    "    // m_sol += what the factors give for this right side.\n"
    "    void substitute( const ChVectorDynamic<> &right )\n"
    "    {\n"
    "        moved.resize( n );\n"
    "        for ( int s = 0 ; s < n ; s++ )\n"
    "        {\n"
    "            double sum = right[rowAt[s]];\n"
    "            for ( int k = first[s] ; k < pivot[s] ; k++ ) sum -= value[k] * moved[column[k]];\n"
    "            moved[s] = sum;\n"
    "        }\n"
    "        for ( int s = n - 1 ; s >= 0 ; s-- )\n"
    "        {\n"
    "            double sum = moved[s];\n"
    "            for ( int k = pivot[s] + 1 ; k < first[s + 1] ; k++ ) sum -= value[k] * moved[column[k]];\n"
    "            moved[s] = sum / value[pivot[s]];\n"
    "        }\n"
    "        for ( int s = 0 ; s < n ; s++ ) m_sol[columnAt[s]] += moved[s];\n"
    "    }\n"
    "\n"
    "    // How far m_sol is from solving each equation, against the size of its terms.\n"
    "    double error()\n"
    "    {\n"
    "        double worst = 0;\n"
    "        residual.resize( n );\n"
    "        for ( int i = 0 ; i < n ; i++ )\n"
    "        {\n"
    "            double sum = m_rhs[i], size = fabs( m_rhs[i] );\n"
    "            for ( int k = starts[i] ; k < starts[i + 1] ; k++ )\n"
    "            {\n"
    "                double term = m_mat.valuePtr()[k] * m_sol[columns[k]];\n"
    "                sum  -= term;\n"
    "                size += fabs( term );\n"
    "            }\n"
    "            residual[i] = sum;\n"
    "            if ( !( size < INFINITY ) ) return INFINITY;\n"
    "            if ( fabs( sum ) > worst * size ) worst = fabs( sum ) / size;\n"
    "        }\n"
    "        return worst;\n"
    "    }\n"
    "\n"
    "    bool solveOrdered()\n"
    "    {\n"
    "        const double good = 1e-11;\n"
    "        m_sol.setZero( n );\n"
    "        substitute( m_rhs );\n"
    "        if ( error() <= good ) return true;\n"
    "        substitute( ChVectorDynamic<>( residual ) );       // refine it once\n"
    "        return error() <= good;\n"
    "    }\n"
    "\n"
    "    bool FactorizeMatrix( bool ) override\n"
    "    {\n"
    "        fallen = false;\n"
    "        if ( !samePattern() ) ordered = false, pause = rest = 0;\n"
    "        if ( !ordered && rest > 0 )\n"
    "        {\n"
    "            rest--;\n"
    "            fallBack();\n"
    "            return true;\n"
    "        }\n"
    "        if ( !ordered ) ordered = findOrder();\n"
    "        if ( ordered ) eliminate();\n"
    "        else           giveUp();\n"
    "        return true;\n"
    "    }\n"
    "\n"
    "    void giveUp()\n"
    "    {\n"
    "        ordered = false;\n"
    "        pause   = std::min( 2 * pause + 1, 63 );\n"
    "        rest    = pause;\n"
    "        fallBack();\n"
    "    }\n"
    "\n"
    "    void fallBack()\n"
    "    {\n"
    "        counts.fallbacks++;\n"
    "        fallen = true;\n"
    "        if ( !qr ) qr.reset( new Fallback );\n"
    "        qr->compute( m_mat );\n"
    "    }\n"
    "\n"
    "    bool SolveSystem() override\n"
    "    {\n"
    "        if ( !fallen )\n"
    "        {\n"
    "            bool good = solveOrdered();\n"
    "            if ( !good && findOrder() )            // the old order may have gone stale\n"
    "            {\n"
    "                eliminate();\n"
    "                good = solveOrdered();\n"
    "            }\n"
    "            if ( good )\n"
    "            {\n"
    "                pause = 0;\n"
    "                return true;\n"
    "            }\n"
    "            giveUp();\n"
    "        }\n"
    "        m_sol = qr->solve( m_rhs );\n"
    "        return qr->info() == Eigen::Success;\n"
    "    }\n"
    "\n"
    "    void PrintErrorMessage() override {}\n"
    "};\n"
    "\n"
    "}  // namespace\n"
    "\n";

static const char chronoTextConfigureSolver[] =
    "SolverCounts solverCounts( ChSystem &system )\n"
    "{\n"
    "    auto solver = std::dynamic_pointer_cast<OrderedLU>( system.GetSolver() );\n"
    "    return solver ? solver->counts : SolverCounts();\n"
    "}\n"
    "\n"
    "void configureSolver( ChSystem &system )\n"
    "{\n"
    "    system.SetSolver( chrono_types::make_shared<OrderedLU>() );\n"
    "    system.SetTimestepperType( ChTimestepper::Type::HHT );\n"
    "    auto hht = std::static_pointer_cast<ChTimestepperHHT>( system.GetTimestepper() );\n"
    "    hht->SetAlpha( -0.1 );               // light numerical damping: a body spinning fast on a revolute needs it (U23)\n"
    "    hht->SetMaxIters( 20 );\n"
    "    hht->SetAbsTolerances( 1e-6, 1e-4 );    // of the accelerations, and of the joints' forces: below these, rounding decides whether a step converges (U30)\n"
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

static const char chronoTextConfigureTire[] =
    "\n"
    "    // A tread's bristles start to slide between two iterations, and its stiffness\n"
    "    // falls with it, so each iteration needs a fresh Jacobian (U30).\n"
    "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );\n";

static const char chronoTextConfigureCurve[] =
    "\n"
    "    // A spring that follows a curve may stiffen between two iterations, so each\n"
    "    // iteration needs a fresh Jacobian (U32).\n"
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

static const char chronoTextMapCurve[] =
    "// A map over one axis, linear between its entries.\n"
    "double Map_curve( const double *grid, const double *values, int count, double x )\n"
    "{\n"
    "    int    i, j;\n"
    "    double f;\n"
    "    Map_locate( grid, count, x, &i, &j, &f );\n"
    "    return ( 1 - f ) * values[i] + f * values[j];\n"
    "}\n";

static const char chronoTextMapExtrapolate[] =
    "// The same, but past either end it goes on along the last segment (extrapolate).\n"
    "double Map_extrapolate( const double *grid, const double *values, int count, double x )\n"
    "{\n"
    "    int    i, j;\n"
    "    double f;\n"
    "    Map_locate( grid, count, x, &i, &j, &f );\n"
    "    if ( i > count - 2 ) i = count - 2;\n"
    "    f = ( x - grid[i] ) / ( grid[i + 1] - grid[i] );\n"
    "    return ( 1 - f ) * values[i] + f * values[i + 1];\n"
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

static const char chronoTextCurvedSpring[] =
    "// A TSDA whose spring follows a curve (D243): N over the length between its points, m,\n"
    "// positive pulling them together. ChLinkTSDA's own force is positive pushing them apart.\n"
    "struct CurvedSpring : public ChLinkTSDA::ForceFunctor\n"
    "{\n"
    "    double ( *spring )( double length );\n"
    "    double damping;                          // N s/m\n"
    "\n"
    "    CurvedSpring( double ( *law )( double ), double c ) : spring( law ), damping( c ) {}\n"
    "    double evaluate( double, double, double length, double speed, const ChLinkTSDA & ) override\n"
    "    {\n"
    "        return -spring( length ) - damping * speed;\n"
    "    }\n"
    "};\n";

static const char chronoTextShock[] =
    "// What a damper's force is over its speed (D245), N over m/s, positive pulling its ends\n"
    "// together: a row of forces for each length, m, linear between the entries. Past the\n"
    "// ends it holds (clamp), or goes on along the last segment where `...On` says so.\n"
    "struct ShockCurve\n"
    "{\n"
    "    const double *lengths, *speeds, *forces;\n"
    "    int           lengthCount, speedCount;\n"
    "    bool          lengthOn, speedOn;\n"
    "\n"
    "    // Which straight piece a speed is on: 0 is before the first entry, and speedCount\n"
    "    // past the last.\n"
    "    int pieceAt( double speed ) const\n"
    "    {\n"
    "        int piece = 0;\n"
    "        while ( piece < speedCount && speed >= speeds[piece] ) piece++;\n"
    "        return piece;\n"
    "    }\n"
    "\n"
    "    // The force on that piece, or on its line where the speed is off it.\n"
    "    double at( double length, double speed, int piece ) const\n"
    "    {\n"
    "        int    r0, r1, c0 = piece > 0 ? piece - 1 : 0, c1 = piece < speedCount ? piece : speedCount - 1;\n"
    "        double f, g = 0;\n"
    "        Map_locate( lengths, lengthCount, length, &r0, &r1, &f );\n"
    "        if ( lengthOn )\n"
    "        {\n"
    "            if ( r0 > lengthCount - 2 ) r0 = lengthCount - 2;\n"
    "            r1 = r0 + 1;\n"
    "            f  = ( length - lengths[r0] ) / ( lengths[r1] - lengths[r0] );\n"
    "        }\n"
    "        if ( speedOn && c0 == c1 )\n"
    "        {\n"
    "            c0 = c0 > 0 ? c0 - 1 : 0;\n"
    "            c1 = c0 + 1;\n"
    "        }\n"
    "        if ( c0 != c1 ) g = ( speed - speeds[c0] ) / ( speeds[c1] - speeds[c0] );\n"
    "        const double *low = forces + r0 * speedCount, *high = forces + r1 * speedCount;\n"
    "        return ( 1 - f ) * ( ( 1 - g ) * low[c0] + g * low[c1] ) + f * ( ( 1 - g ) * high[c0] + g * high[c1] );\n"
    "    }\n"
    "};\n"
    "\n"
    "// A TSDA whose damper follows a curve. It isn't a ChLinkTSDA, because a curve may be flat,\n"
    "// then steep, then flat again, and Newton's method can jump over the steep part and back\n"
    "// for ever (U34). So each iteration works on one straight piece of the curve, and moves on\n"
    "// by one at most.\n"
    "struct ShockLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    double     ( *spring )( double length ); // N, or null for none\n"
    "    ShockCurve curve;\n"
    "    ChVector3d point[2];                     // in the bodies' frames\n"
    "    int        piece = 0;\n"
    "    double     time  = -1;\n"
    "\n"
    "    // The points are in the root frame, and the bodies are where they are assembled.\n"
    "    ShockLoad( std::shared_ptr<ChBody> left, std::shared_ptr<ChBody> right, const ChVector3d &p1, const ChVector3d &p2, double ( *s )( double ),\n"
    "               const ShockCurve &c )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( left ), std::static_pointer_cast<ChLoadable>( right ) ),\n"
    "          spring( s ), curve( c ), point{ left->TransformPointParentToLocal( p1 ), right->TransformPointParentToLocal( p2 ) }\n"
    "    {\n"
    "    }\n"
    "    ShockLoad *Clone() const override { return new ShockLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the stiffness and damping reach HHT's Newton steps\n"
    "\n"
    "    // Where the points are from their bodies' origins, the direction from the first to the\n"
    "    // second, how far apart they are, and how fast that grows.\n"
    "    struct Line\n"
    "    {\n"
    "        ChQuaterniond rotation[2];\n"
    "        ChVector3d    arm[2], along;\n"
    "        double        length, speed;\n"
    "    };\n"
    "    Line line( ChState *x, ChStateDelta *w ) const\n"
    "    {\n"
    "        Line       l;\n"
    "        ChVector3d place[2], moving[2];\n"
    "        for ( int i = 0 ; i < 2 ; i++ )\n"
    "        {\n"
    "            auto body     = std::dynamic_pointer_cast<ChBody>( loadables[i] );\n"
    "            l.rotation[i] = x != nullptr ? ChQuaterniond( x->segment( 7 * i + 3, 4 ) ) : body->GetRot();\n"
    "            l.arm[i]      = l.rotation[i].Rotate( point[i] );\n"
    "            place[i]      = ( x != nullptr ? ChVector3d( x->segment( 7 * i, 3 ) ) : body->GetPos() ) + l.arm[i];\n"
    "            moving[i]     = ( w != nullptr ? ChVector3d( w->segment( 6 * i, 3 ) ) : body->GetPosDt() )\n"
    "                          + l.rotation[i].Rotate( w != nullptr ? ChVector3d( w->segment( 6 * i + 3, 3 ) ) : body->GetAngVelLocal() ).Cross( l.arm[i] );\n"
    "        }\n"
    "        l.along  = place[1] - place[0];\n"
    "        l.length = l.along.Length();\n"
    "        l.along  = l.along / l.length;\n"
    "        l.speed  = ( moving[1] - moving[0] ).Dot( l.along );\n"
    "        return l;\n"
    "    }\n"
    "\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        int now = curve.pieceAt( line( nullptr, nullptr ).speed );\n"
    "        if ( fabs( t - time ) > 1e-9 ) piece = now;                  // a new step\n"
    "        else piece += now > piece ? 1 : now < piece ? -1 : 0;\n"
    "        time = t;\n"
    "        ChLoadCustomMultiple::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    void ComputeQ( ChState *x, ChStateDelta *w ) override\n"
    "    {\n"
    "        Line       l     = line( x, w );\n"
    "        ChVector3d force = l.along * ( ( spring != nullptr ? spring( l.length ) : 0 ) + curve.at( l.length, l.speed, piece ) );    // on the left body\n"
    "        load_Q.segment( 0, 3 ) = force.eigen();\n"
    "        load_Q.segment( 3, 3 ) = l.rotation[0].RotateBack( l.arm[0].Cross( force ) ).eigen();\n"
    "        load_Q.segment( 6, 3 ) = ( -force ).eigen();\n"
    "        load_Q.segment( 9, 3 ) = l.rotation[1].RotateBack( -l.arm[1].Cross( force ) ).eigen();\n"
    "    }\n"
    "};\n";

static const char chronoTextAppliedLoad[] =
    "// A `load` (D242): a force and a torque on the right body, at a point it carries, and\n"
    "// the opposite ones on the left body, at the same place. They are along the root's axes.\n"
    "struct AppliedLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    const Model *model;\n"
    "    void ( *law )( const Model *model, double t, ChVector3d *force, ChVector3d *torque );\n"
    "    ChVector3d point;                        // in the right body's frame\n"
    "    ChVector3d force, torque;                // now\n"
    "\n"
    "    // `at` is in the root frame, and the bodies are where they are assembled.\n"
    "    AppliedLoad( const Model *m, std::shared_ptr<ChBody> left, std::shared_ptr<ChBody> right, const ChVector3d &at,\n"
    "                 void ( *l )( const Model *, double, ChVector3d *, ChVector3d * ) )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( left ), std::static_pointer_cast<ChLoadable>( right ) ),\n"
    "          model( m ), law( l ), point( right->TransformPointParentToLocal( at ) )\n"
    "    {\n"
    "    }\n"
    "    AppliedLoad *Clone() const override { return new AppliedLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // the point moves as the bodies turn\n"
    "\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        law( model, t, &force, &torque );\n"
    "        ChLoadCustomMultiple::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    // Q is each body's force, then its torque in its own frame.\n"
    "    void ComputeQ( ChState *x, ChStateDelta * ) override\n"
    "    {\n"
    "        ChVector3d    position[2];\n"
    "        ChQuaterniond rotation[2];\n"
    "        for ( int i = 0 ; i < 2 ; i++ )\n"
    "        {\n"
    "            auto body   = std::dynamic_pointer_cast<ChBody>( loadables[i] );\n"
    "            position[i] = x != nullptr ? ChVector3d( x->segment( 7 * i, 3 ) ) : body->GetPos();\n"
    "            rotation[i] = x != nullptr ? ChQuaterniond( x->segment( 7 * i + 3, 4 ) ) : body->GetRot();\n"
    "        }\n"
    "        ChVector3d rightArm = rotation[1].Rotate( point );\n"
    "        ChVector3d leftArm  = position[1] + rightArm - position[0];\n"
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

static const char chronoTextTerrain[] =
    "// Uneven ground (D91): its z over a grid of x and y, m, bilinear between the grid's\n"
    "// lines. Past the grid's edges it stays as it is at the edge (clamp).\n"
    "struct Terrain\n"
    "{\n"
    "    const double *xs, *ys, *zs;              // zs has a row for each x\n"
    "    int           xCount, yCount;\n"
    "    ChVector3d    origin;                    // of the grid, in the ground body's frame\n"
    "    double        up;                        // 1 if the ground's outside is along z, -1 if against it\n"
    "\n"
    "    // One coordinate along a line, p + f s, and the strip of its grid that it is in:\n"
    "    // 0 is before the first grid line, and `count` past the last.\n"
    "    struct Walk\n"
    "    {\n"
    "        const double *grid;\n"
    "        int           count, strip;\n"
    "        double        p, f;\n"
    "\n"
    "        Walk( const double *g, int n, double start, double slope, double s ) : grid( g ), count( n ), strip( 0 ), p( start ), f( slope )\n"
    "        {\n"
    "            while ( strip < count && grid[strip] <= p + f * s ) strip++;\n"
    "        }\n"
    "        double end() const                   // the s at which it leaves the strip\n"
    "        {\n"
    "            if ( f > 0 && strip < count ) return ( grid[strip] - p ) / f;\n"
    "            if ( f < 0 && strip > 0 ) return ( grid[strip - 1] - p ) / f;\n"
    "            return INFINITY;\n"
    "        }\n"
    "        void next() { strip += f > 0 ? 1 : -1; }\n"
    "\n"
    "        // It is u0 + u1 s of the way from grid line *low to *high.\n"
    "        void across( int *low, int *high, double *u0, double *u1 ) const\n"
    "        {\n"
    "            *low  = strip > 0 ? strip - 1 : 0;\n"
    "            *high = strip < count ? strip : count - 1;\n"
    "            *u0   = *u1 = 0;\n"
    "            if ( *high == *low ) return;\n"
    "            double wide = grid[*high] - grid[*low];\n"
    "            *u0 = ( p - grid[*low] ) / wide;\n"
    "            *u1 = f / wide;\n"
    "        }\n"
    "    };\n"
    "\n"
    "    // The highest that c0 + c1 s + c2 s2 + sqrt( radius2 - s2 ) gets from `low` to `high`.\n"
    "    static double top( double c0, double c1, double c2, double low, double high, double radius )\n"
    "    {\n"
    "        double square = radius * radius;\n"
    "        auto   height = [&]( double s ) { return c0 + s * ( c1 + s * c2 ) + sqrt( fmax( square - s * s, 0 ) ); };\n"
    "        auto   slope  = [&]( double s ) { return c1 + 2 * c2 * s - s / sqrt( fmax( square - s * s, 0 ) ); };\n"
    "        if ( 2 * c2 * radius > 1 )           // ground that twists so much curves up faster than the circle, near its middle\n"
    "        {\n"
    "            double bend = sqrt( square - pow( square / ( 2 * c2 ), 2.0 / 3 ) );\n"
    "            if ( low < -bend && high > -bend ) return fmax( top( c0, c1, c2, low, -bend, radius ), top( c0, c1, c2, -bend, high, radius ) );\n"
    "            if ( low < bend && high > bend ) return fmax( top( c0, c1, c2, low, bend, radius ), top( c0, c1, c2, bend, high, radius ) );\n"
    "            if ( low >= -bend && high <= bend ) return fmax( height( low ), height( high ) );\n"
    "        }\n"
    "        if ( slope( low ) <= 0 ) return height( low );\n"
    "        if ( slope( high ) >= 0 ) return height( high );\n"
    "        double s = 0.5 * ( low + high );\n"
    "        for ( int n = 0 ; n < 100 ; n++ )    // done at the second for a straight piece of ground\n"
    "        {\n"
    "            double m = c1 + 2 * c2 * s, next = radius * m / sqrt( 1 + m * m );\n"
    "            if ( fabs( next - s ) <= 1e-14 * radius ) return height( next );\n"
    "            ( slope( s ) > 0 ? low : high ) = s;\n"
    "            s = next > low && next < high ? next : 0.5 * ( low + high );\n"
    "        }\n"
    "        return height( s );\n"
    "    }\n"
    "\n"
    "    // How high the center of a circle rides when it comes down over (x, y) until it touches\n"
    "    // the ground. It stands along the unit direction (fx, fy). One piece of ground at a time.\n"
    "    double ride( double x, double y, double fx, double fy, double radius ) const\n"
    "    {\n"
    "        Walk   a( xs, xCount, x - origin.x(), fx, -radius ), b( ys, yCount, y - origin.y(), fy, -radius );\n"
    "        double from = -radius, best = -INFINITY;\n"
    "        for ( ;; )\n"
    "        {\n"
    "            double to = fmax( from, fmin( radius, fmin( a.end(), b.end() ) ) );\n"
    "            int    i0, i1, j0, j1;\n"
    "            double u0, u1, v0, v1;\n"
    "            a.across( &i0, &i1, &u0, &u1 );\n"
    "            b.across( &j0, &j1, &v0, &v1 );\n"
    "            double z = zs[i0 * yCount + j0], dx = zs[i1 * yCount + j0] - z, dy = zs[i0 * yCount + j1] - z, twist = zs[i1 * yCount + j1] - z - dx - dy;\n"
    "            best = fmax( best, top( up * ( origin.z() + z + u0 * dx + v0 * dy + u0 * v0 * twist ), up * ( u1 * dx + v1 * dy + ( u0 * v1 + u1 * v0 ) * twist ),\n"
    "                                    up * u1 * v1 * twist, from, to, radius ) );\n"
    "            if ( to >= radius ) return best;\n"
    "            if ( a.end() <= to ) a.next();\n"
    "            if ( b.end() <= to ) b.next();\n"
    "            from = to;\n"
    "        }\n"
    "    }\n"
    "\n"
    "    // What a tire with this center and spin axis takes for the ground under it (D89, D246):\n"
    "    // the plane on which four circles of its radius would ride as high as they do here. Two\n"
    "    // are a patch length ahead of the other two, and two half its width beside the others.\n"
    "    void plane( const ChVector3d &center, const ChVector3d &axis, double radius, double width, ChVector3d *point, ChVector3d *normal ) const\n"
    "    {\n"
    "        ChVector3d n( 0, 0, up );\n"
    "        ChVector3d f = axis.Cross( n ), l, down = n - axis * axis.Dot( n );\n"
    "        f.Normalize();\n"
    "        down.Normalize();\n"
    "        l = n.Cross( f );\n"
    "        ChVector3d p      = center - down * radius;               // the tire's lowest place, unloaded\n"
    "        auto       height = [&]( double s, double t ) { return ride( p.x() + f.x() * s + l.x() * t, p.y() + f.y() * s + l.y() * t, f.x(), f.y(), radius ); };\n"
    "        double     deep   = fmin( fmax( height( 0, 0 ) - radius - p.Dot( n ), 0 ), radius );\n"
    "        double     length = fmax( 2 * sqrt( deep * ( 2 * radius - deep ) ), 0.5 * width );\n"
    "        double     s = 0.5 * length, t = 0.25 * width;\n"
    "        double     ahead[2]  = { height( s, -t ), height( s, t ) };\n"
    "        double     behind[2] = { height( -s, -t ), height( -s, t ) };\n"
    "        double     rise      = ( ahead[0] + ahead[1] - behind[0] - behind[1] ) / ( 2 * length );\n"
    "        double     side      = ( ahead[1] + behind[1] - ahead[0] - behind[0] ) / width;\n"
    "        double     level     = 0.25 * ( ahead[0] + ahead[1] + behind[0] + behind[1] ) - radius * sqrt( 1 + rise * rise );\n"
    "        *point  = p + n * ( level - p.Dot( n ) );\n"
    "        *normal = n - f * rise - l * side;\n"
    "        normal->Normalize();\n"
    "    }\n"
    "};\n";

// The basic tire (D251). A line that starts with @ is only for some models: see ChronoEmit_tireText.
static const char chronoTextBasicTire[] =
    "// A basic tire's numbers (D256), SI. Each pair is at half its rated load and at it, for\n"
    "// ground with a mu of 1. Forces are multiples of the load on the tire.\n"
    "struct TireNumbers\n"
    "{\n"
    "    double radius, width;                    // m, unloaded\n"
    "    double mass, turn, spin;                 // kg, kg m2: already part of the wheel's body\n"
    "    double ratedLoad, stiffness, damping;    // N, N/m, N s/m\n"
    "    double rolling;                          // the drag on a free wheel\n"
    "    double forward[5][2], side[5][2];        // stiffness, peak force, sliding force, and the slips where the last two come\n"
    "    double trail[2], trailSlip[2];           // how far behind the middle the side force acts, m, and the slip where that is gone\n"
    "};\n"
    "\n"
    "// Chrono's tires ask a wheel where it is. This one only answers.\n"
    "struct StandInWheel : public vehicle::ChWheel\n"
    "{\n"
    "    StandInWheel() : ChWheel( \"stand-in\" ) {}\n"
    "    double GetWheelMass() const override { return 0; }\n"
    "    const ChVector3d &GetWheelInertia() const override { return VNULL; }\n"
    "};\n"
    "\n"
    "// Chrono's TMeasy tire, given its numbers afresh for each load and ground: alone, it\n"
    "// follows a straight line between two loads, and adds no grip far above them.\n"
    "struct BasicTire : public vehicle::ChTMeasyTire\n"
    "{\n"
    "    TireNumbers numbers;\n"
    "    std::shared_ptr<vehicle::ChSpindle> spindle = chrono_types::make_shared<vehicle::ChSpindle>();   // in no system: BasicTireLoad moves it\n"
    "\n"
    "    BasicTire( const char *name, const TireNumbers &n ) : ChTMeasyTire( name ), numbers( n )\n"
    "    {\n"
    "        auto wheel = chrono_types::make_shared<StandInWheel>();\n"
    "        wheel->Initialize( nullptr, spindle, vehicle::VehicleSide::LEFT );\n"
    "        Initialize( wheel );\n"
    "    }\n"
    "    double     GetTireMass() const override { return numbers.mass; }\n"
    "    ChVector3d GetTireInertia() const override { return ChVector3d( numbers.turn, numbers.spin, numbers.turn ); }\n"
    "    double     rollingRadius() const { return m_states.R_eff; }\n"
    "\n"
    "    void SetTMeasyParams() override\n"
    "    {\n"
    "        m_unloaded_radius = numbers.radius;\n"
    "        m_width           = numbers.width;\n"
    "        m_rim_radius = m_bottom_radius = m_bottom_stiffness = 0;\n"
    "        SetVerticalStiffness( numbers.stiffness );\n"
    "        m_par.dz = numbers.damping;\n"
    "        carry( numbers.ratedLoad, 1 );\n"
    "    }\n"
    "\n"
    "    // Its numbers for this load, N, on ground with this mu (D257, D258, D260).\n"
    "    void carry( double load, double mu )\n"
    "    {\n"
    "        double held = log2( fmax( load / numbers.ratedLoad, 0.25 ) );\n"
    "        auto   at   = [&]( const double pair[2] ) { return pair[1] * pow( pair[1] / pair[0], held ); };\n"
    "\n"
    "        // Chrono scales the peak and sliding forces and the slips by the ground's mu over\n"
    "        // mu_0, and below 1 m/s it takes that ratio alone for the friction. So make it the\n"
    "        // lower of the two peaks, and give the rest as multiples of it.\n"
    "        double grip = fmin( at( numbers.forward[1] ), at( numbers.side[1] ) );\n"
    "        m_par.mu_0  = 1 / grip;\n"
    "\n"
    "        // It goes between two loads: let them be half of this one, and this one.\n"
    "        m_par.pn     = 0.5 * load;\n"
    "        m_par.pn_max = 10 * load;\n"
    "        auto force = [&]( double *half, double *whole, double multiple ) { *half = 0.5 * load * multiple; *whole = load * multiple; };\n"
    "        auto slip  = [&]( double *half, double *whole, double value ) { *half = *whole = value / ( grip * mu ); };\n"
    "\n"
    "        // Chrono's slips are against the wheel's rolling speed, and ours against the speed it\n"
    "        // travels at (D240), so in braking and driving they differ, both by the same factor.\n"
    "        double by = fmax( 1 - m_states.sx, 1e-3 );\n"
    "\n"
    "        // A peak nearer than twice its force over the stiffness would start Chrono's curve stiffer.\n"
    "        double k = at( numbers.forward[0] ), peak = at( numbers.forward[1] );\n"
    "        double top = by * fmax( at( numbers.forward[3] ), 2 * peak / k ) * mu;\n"
    "        force( &m_par.dfx0_pn, &m_par.dfx0_p2n, k / by );\n"
    "        force( &m_par.fxm_pn, &m_par.fxm_p2n, peak / grip );\n"
    "        force( &m_par.fxs_pn, &m_par.fxs_p2n, fmin( at( numbers.forward[2] ), peak ) / grip );\n"
    "        slip( &m_par.sxm_pn, &m_par.sxm_p2n, top );\n"
    "        slip( &m_par.sxs_pn, &m_par.sxs_p2n, fmax( by * at( numbers.forward[4] ) * mu, 1.001 * top ) );\n"
    "\n"
    "        k    = at( numbers.side[0] );\n"
    "        peak = at( numbers.side[1] );\n"
    "        top  = by * fmax( at( numbers.side[3] ), 2 * peak / k ) * mu;\n"
    "        force( &m_par.dfy0_pn, &m_par.dfy0_p2n, k / by );\n"
    "        force( &m_par.fym_pn, &m_par.fym_p2n, peak / grip );\n"
    "        force( &m_par.fys_pn, &m_par.fys_p2n, fmin( at( numbers.side[2] ), peak ) / grip );\n"
    "        slip( &m_par.sym_pn, &m_par.sym_p2n, top );\n"
    "        slip( &m_par.sys_pn, &m_par.sys_p2n, fmax( by * at( numbers.side[4] ) * mu, 1.001 * top ) );\n"
    "\n"
    "        // The aligning moment's lever. Chrono gives it by the patch's length, and doesn't\n"
    "        // bring its slip down with the ground's mu, or the steering would stay heavy on ice.\n"
    "        double depth = m_data.depth, length = m_states.P_len;\n"
    "        m_par.nL0_pn = m_par.nL0_p2n = length > 0 ? at( numbers.trail ) / length : 0;\n"
    "        m_par.sq0_pn = m_par.sq0_p2n = by * at( numbers.trailSlip ) * mu;\n"
    "        m_par.sqe_pn = m_par.sqe_p2n = 1.001 * m_par.sq0_pn;\n"
    "\n"
    "        // Chrono's drag is a moment of the load times the unloaded radius, and acts at the loaded one.\n"
    "        m_rolling_resistance = numbers.rolling * ( length > 0 ? 1 - depth / numbers.radius : 1 );\n"
    "    }\n"
    "\n"
    "    // Its force on the wheel at the wheel's center, where the spindle is now, after a step h\n"
    "    // that ends there. The ground is at z = 0. `slopes` gets how fast its forward and side\n"
    "    // forces fall as its slip speeds grow, N s/m.\n"
    "    vehicle::TerrainForce work( double t, double h, double mu, double slopes[2] )\n"
    "    {\n"
    "        vehicle::FlatTerrain ground( 0, (float)mu );\n"
    "        const TireStates     before = m_states;\n"
    "        slopes[0] = slopes[1] = 0;\n"
    "        SetStepsize( h );                                         // Advance alone would move the bristles by 1 ms, whatever h is\n"
    "        Synchronize( t, ground );                                 // for the load\n"
    "        if ( m_data.in_contact && m_data.normal_force > 0 )\n"
    "        {\n"
    "            carry( m_data.normal_force, mu );\n"
    "            Synchronize( t, ground );\n"
    "        }\n"
    "        Advance( h );\n"
    "        vehicle::TerrainForce found = GetTireForce();\n"
    "        if ( !m_data.in_contact ) return found;\n"
    "\n"
    "        // Spin the wheel a little faster, and then move it a little sideways.\n"
    "        const double     small  = 1e-3;                           // m/s\n"
    "        const TireStates states = m_states;\n"
    "        const auto       data   = m_data;\n"
    "        const auto       force  = m_tireforce;\n"
    "        const ChVector3d speed = spindle->GetPosDt(), turning = spindle->GetAngVelParent();\n"
    "        for ( int i = 0 ; i < 2 ; i++ )\n"
    "        {\n"
    "            if ( i == 0 ) spindle->SetAngVelParent( turning + spindle->GetRotMat().GetAxisY() * ( small / states.R_eff ) );\n"
    "            else          spindle->SetPosDt( speed + ChVector3d( 0, small, 0 ) );\n"
    "            m_states.brx = before.brx;\n"
    "            m_states.bry = before.bry;\n"
    "            Synchronize( t, ground );                             // for the slip\n"
    "            carry( m_data.normal_force, mu );\n"
    "            Synchronize( t, ground );\n"
    "            Advance( h );\n"
    "            slopes[i] = fmax( i == 0 ? m_tireforce.force.x() - force.force.x() : force.force.y() - m_tireforce.force.y(), 0 ) / small;\n"
    "            spindle->SetPosDt( speed );\n"
    "            spindle->SetAngVelParent( turning );\n"
    "        }\n"
    "        m_states    = states;\n"
    "        m_data      = data;\n"
    "        m_tireforce = force;\n"
    "        return found;\n"
    "    }\n"
    "\n"
    "    // The bristles that hold it at rest are in the frame of its travel, which has turned about.\n"
    "    void turnAbout()\n"
    "    {\n"
    "        m_states.brx = -m_states.brx;\n"
    "        m_states.bry = -m_states.bry;\n"
    "    }\n"
    "    void rest() { m_states.brx = m_states.bry = 0; }\n"
    "};\n"
    "\n"
    "// A basic tire's own measurements (D118, D240), in the wheel's contact frame: x is where\n"
    "// the wheel's plane meets the ground, z is out of the ground, and the origin is under the\n"
    "// wheel's center. The forces and moments are on the tire.\n"
    "struct BasicTireReadings\n"
    "{\n"
    "    double Fx, Fy, Fz, Mx, My, Mz;           // N, N m\n"
    "    double slip_ratio, slip_angle;           // NaN off the ground, or below 1 mm/s\n"
    "    double camber;                           // rad, about x\n"
    "    double deflection, loaded_radius, rolling_radius;\n"
    "};\n"
    "\n"
    "// What the ground does to a wheel through its basic tire, and the opposite on the ground.\n"
    "// Chrono's tires work out their force between steps, and hold it through the next one. A\n"
    "// light wheel would then shake: at walking pace a tire's force changes so fast with the\n"
    "// wheel's spin that one step overshoots. So the step also gets the force's slopes, and the\n"
    "// force follows them as the wheel moves within it (U38).\n"
    "struct BasicTireLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    std::shared_ptr<BasicTire> tire;\n"
    "    std::shared_ptr<ChBody>    wheel, ground;\n"
    "    ChVector3d                 center, axis;     // the tire's, in the wheel's frame\n"
    "    ChVector3d                 point, normal;    // of the ground plane, in the ground body's frame\n"
    "@U    const Terrain             *terrain;          // or null where the ground is that plane\n"
    "    double                     mu;\n"
    "    ChVector3d                 force, moment;    // on the wheel, at the tire's center, in the ground body's frame\n"
    "    double                     way = 1;          // -1 while the wheel travels backwards\n"
    "\n"
    "    // The force's slopes along the contact frame's x, y and z, and what they are measured from.\n"
    "    bool       touching = false;                 // or it may still touch down within the step\n"
    "    ChVector3d along[3], down;                   // that frame, and from the tire's center to the ground, in the ground body's frame\n"
    "    double     slopes[3], stiffness;             // N s/m, and N/m along z\n"
    "    double     speeds[3], height;                // m/s, of the wheel's lowest point against the ground, and m\n"
    "\n"
    "@F    BasicTireLoad( std::shared_ptr<BasicTire> t, std::shared_ptr<ChBody> w, std::shared_ptr<ChBody> g, const ChVector3d &c, const ChVector3d &a,\n"
    "@F                   const ChVector3d &p, const ChVector3d &n, double friction )\n"
    "@F        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( w ), std::static_pointer_cast<ChLoadable>( g ) ), tire( t ), wheel( w ), ground( g ),\n"
    "@F          center( c ), axis( a ), point( p ), normal( n ), mu( friction )\n"
    "@U    BasicTireLoad( std::shared_ptr<BasicTire> t, std::shared_ptr<ChBody> w, std::shared_ptr<ChBody> g, const ChVector3d &c, const ChVector3d &a,\n"
    "@U                   const ChVector3d &p, const ChVector3d &n, const Terrain *uneven, double friction )\n"
    "@U        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( w ), std::static_pointer_cast<ChLoadable>( g ) ), tire( t ), wheel( w ), ground( g ),\n"
    "@U          center( c ), axis( a ), point( p ), normal( n ), terrain( uneven ), mu( friction )\n"
    "    {\n"
    "    }\n"
    "    BasicTireLoad *Clone() const override { return new BasicTireLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // its slopes reach HHT's Newton steps\n"
    "\n"
    "    // The wheel on its ground, seen from the ground body.\n"
    "    struct Place\n"
    "    {\n"
    "        ChVector3d middle, axis;                 // the tire's center and spin axis\n"
    "        ChVector3d x, y, z;                      // the contact frame\n"
    "        double     height, cosine;               // from the ground to the center in the wheel's plane, m, and that plane's lean\n"
    "        ChVector3d speed, turning;               // against the ground, m/s and rad/s\n"
    "\n"
    "        ChVector3d down() const { return ( axis * axis.Dot( z ) - z ) * ( height / cosine ); }   // from the center to the ground\n"
    "    };\n"
    "    Place place() const\n"
    "    {\n"
    "        Place         p;\n"
    "        ChQuaterniond back = ground->GetRot().GetConjugate();\n"
    "        p.middle  = ground->TransformPointParentToLocal( wheel->TransformPointLocalToParent( center ) );\n"
    "        p.axis    = back.Rotate( wheel->GetRot().Rotate( axis ) );\n"
    "        p.speed   = back.Rotate( wheel->PointSpeedLocalToParent( center ) - ground->PointSpeedLocalToParent( p.middle ) );\n"
    "        p.turning = back.Rotate( wheel->GetAngVelParent() - ground->GetAngVelParent() );\n"
    "        ChVector3d under = point;\n"
    "        p.z = normal;\n"
    "@U        if ( terrain != nullptr ) terrain->plane( p.middle, p.axis, tire->numbers.radius, tire->numbers.width, &under, &p.z );\n"
    "        double sine = p.axis.Dot( p.z );\n"
    "        p.cosine = sqrt( fmax( 1 - sine * sine, 1e-12 ) );\n"
    "        p.x      = p.axis.Cross( p.z ) / p.cosine;\n"
    "        p.y      = p.z.Cross( p.x );\n"
    "        p.height = ( p.middle - under ).Dot( p.z ) / p.cosine;\n"
    "        return p;\n"
    "    }\n"
    "\n"
    "    // The force where the wheel is now, after a step of h, for the next one to hold.\n"
    "    void find( double h )\n"
    "    {\n"
    "        double t = wheel->GetSystem()->GetChTime();\n"
    "        Place  p = place();\n"
    "        if ( p.height < tire->numbers.radius && ( p.height <= 0 || p.cosine < 0.4 ) )\n"
    "        {\n"
    "            throw std::runtime_error( \"the tire \" + tire->GetName() + ( p.height <= 0 ? \" is squashed to its center\" : \" lies on its side\" ) + \" at t = \" + std::to_string( t ) + \" s, which its model doesn't cover\" );\n"
    "        }\n"
    "\n"
    "        // Chrono sees the wheel from the ground under it, always travelling forwards: in\n"
    "        // reverse, its tire has no slip curves.\n"
    "        double now = p.speed.Dot( p.x ) < 0 ? -1 : 1;\n"
    "        if ( now != way ) tire->turnAbout();\n"
    "        way = now;\n"
    "        ChVector3d x = p.x * way, y = p.y * way;\n"
    "        auto into   = [&]( const ChVector3d &v ) { return ChVector3d( v.Dot( x ), v.Dot( y ), v.Dot( p.z ) ); };\n"
    "        auto out    = [&]( const ChVector3d &v ) { return x * v.x() + y * v.y() + p.z * v.z(); };\n"
    "        ChVector3d spin = into( p.axis * way );\n"
    "        ChMatrix33d turn;\n"
    "        turn.SetFromDirectionAxes( ChVector3d( 1, 0, 0 ), spin, ChVector3d( 1, 0, 0 ).Cross( spin ) );\n"
    "        tire->spindle->SetPos( ChVector3d( 0, 0, p.height * p.cosine ) );\n"
    "        tire->spindle->SetRot( turn );\n"
    "        tire->spindle->SetPosDt( into( p.speed ) );\n"
    "        tire->spindle->SetAngVelParent( into( p.turning ) );\n"
    "        vehicle::TerrainForce f = tire->work( t, h, mu, slopes );\n"
    "        force  = out( f.force );\n"
    "        moment = out( f.moment );\n"
    "\n"
    "        touching  = p.height < tire->numbers.radius;\n"
    "        along[0]  = x;\n"
    "        along[1]  = y;\n"
    "        along[2]  = p.z;\n"
    "        down      = p.down();\n"
    "        slopes[2] = tire->numbers.damping;\n"
    "        stiffness = tire->numbers.stiffness;\n"
    "        height    = p.middle.Dot( p.z );\n"
    "        Rows rows;\n"
    "        ChVectorDynamic<> v = motion( &rows );\n"
    "        for ( int i = 0 ; i < 3 ; i++ ) speeds[i] = rows.row( i ).dot( v );\n"
    "        if ( touching ) return;\n"
    "        height   += ( tire->numbers.radius - p.height ) * p.cosine;       // where it will touch, with no force yet\n"
    "        speeds[2] = 0;\n"
    "    }\n"
    "\n"
    "    // Both bodies' speeds, as the solver has them, and what gives the speeds of the wheel's\n"
    "    // lowest point against the ground from them, along each of the contact frame's axes.\n"
    "    typedef Eigen::Matrix<double, 3, 12> Rows;\n"
    "    ChVectorDynamic<> motion( Rows *rows ) const\n"
    "    {\n"
    "        ChVector3d at = wheel->TransformPointLocalToParent( center ) + ground->GetRot().Rotate( down );\n"
    "        for ( int i = 0 ; i < 3 ; i++ )\n"
    "        {\n"
    "            ChVector3d e = ground->GetRot().Rotate( along[i] );\n"
    "            rows->block<1, 3>( i, 0 ) = e.eigen().transpose();\n"
    "            rows->block<1, 3>( i, 3 ) = wheel->GetRot().RotateBack( ( at - wheel->GetPos() ).Cross( e ) ).eigen().transpose();\n"
    "            rows->block<1, 3>( i, 6 ) = -e.eigen().transpose();\n"
    "            rows->block<1, 3>( i, 9 ) = -ground->GetRot().RotateBack( ( at - ground->GetPos() ).Cross( e ) ).eigen().transpose();\n"
    "        }\n"
    "        ChVectorDynamic<> v( 12 );\n"
    "        v << wheel->GetPosDt().eigen(), wheel->GetAngVelLocal().eigen(), ground->GetPosDt().eigen(), ground->GetAngVelLocal().eigen();\n"
    "        return v;\n"
    "    }\n"
    "\n"
    "    // The force at the start, from rest.\n"
    "    void start()\n"
    "    {\n"
    "        tire->rest();\n"
    "        way = 1;\n"
    "        find( 0 );\n"
    "    }\n"
    "\n"
    "    BasicTireReadings read() const\n"
    "    {\n"
    "        const double none   = 1e-3;                               // m/s: slower than this has no slip\n"
    "        const double radius = tire->numbers.radius;\n"
    "        Place        p      = place();\n"
    "        bool         on     = p.height < radius;\n"
    "        double       vx = p.speed.Dot( p.x ), vy = p.speed.Dot( p.y );\n"
    "        ChVector3d   m  = moment - p.down().Cross( force );\n"
    "\n"
    "        BasicTireReadings r;\n"
    "        r.Fx = force.Dot( p.x );\n"
    "        r.Fy = force.Dot( p.y );\n"
    "        r.Fz = force.Dot( p.z );\n"
    "        r.Mx = m.Dot( p.x );\n"
    "        r.My = m.Dot( p.y );\n"
    "        r.Mz = m.Dot( p.z );\n"
    "        r.rolling_radius = on ? tire->rollingRadius() : radius;\n"
    "        r.slip_ratio     = on && fabs( vx ) >= none ? ( p.turning.Dot( p.axis ) * r.rolling_radius - vx ) / fabs( vx ) : NAN;\n"
    "        r.slip_angle     = on && sqrt( vx * vx + vy * vy ) >= none ? atan2( vy, fabs( vx ) ) : NAN;\n"
    "        r.camber         = asin( fmin( fmax( p.axis.Dot( p.z ), -1 ), 1 ) );\n"
    "        r.loaded_radius  = on ? p.height : radius;\n"
    "        r.deflection     = radius - r.loaded_radius;\n"
    "        return r;\n"
    "    }\n"
    "\n"
    "    // About the tire's center, wherever the wheel has got to, so the two are always opposite.\n"
    "    void ComputeQ( ChState *, ChStateDelta * ) override\n"
    "    {\n"
    "        ChVector3d middle = wheel->TransformPointLocalToParent( center );\n"
    "        ChVector3d push   = ground->GetRot().Rotate( force );\n"
    "        ChVector3d twist  = ground->GetRot().Rotate( moment );\n"
    "        load_Q.segment( 0, 3 ) = push.eigen();\n"
    "        load_Q.segment( 3, 3 ) = wheel->GetRot().RotateBack( twist + ( middle - wheel->GetPos() ).Cross( push ) ).eigen();\n"
    "        load_Q.segment( 6, 3 ) = ( -push ).eigen();\n"
    "        load_Q.segment( 9, 3 ) = ground->GetRot().RotateBack( -twist - ( middle - ground->GetPos() ).Cross( push ) ).eigen();\n"
    "        double sunk = height - ground->TransformPointParentToLocal( middle ).Dot( along[2] );\n"
    "        if ( !touching && sunk <= 0 ) return;\n"
    "\n"
    "        // What has changed since, by the slopes. The ground never pulls.\n"
    "        Rows              rows;\n"
    "        ChVectorDynamic<> v = motion( &rows );\n"
    "        for ( int i = 0 ; i < 3 ; i++ )\n"
    "        {\n"
    "            double more = -slopes[i] * ( rows.row( i ).dot( v ) - speeds[i] );\n"
    "            if ( i == 2 ) more = fmax( more + stiffness * sunk, -force.Dot( along[2] ) );\n"
    "            load_Q += rows.row( i ).transpose() * more;\n"
    "        }\n"
    "    }\n"
    "    void ComputeJacobian( ChState *, ChStateDelta * ) override\n"
    "    {\n"
    "        m_jacobians->K.setZero();\n"
    "        m_jacobians->R.setZero();\n"
    "        m_jacobians->M.setZero();\n"
    "        if ( !touching && height <= ground->TransformPointParentToLocal( wheel->TransformPointLocalToParent( center ) ).Dot( along[2] ) ) return;\n"
    "        Rows rows;\n"
    "        motion( &rows );\n"
    "        for ( int i = 0 ; i < 3 ; i++ ) m_jacobians->R += rows.row( i ).transpose() * rows.row( i ) * slopes[i];\n"
    "        m_jacobians->K = rows.row( 2 ).transpose() * rows.row( 2 ) * stiffness;\n"
    "    }\n"
    "};\n";

// Before step(), for a model with a basic tire.
static const char chronoTextStepTires[] =
    "// One of Chrono's steps, and then the basic tires' forces where it ends, which the next step\n"
    "// holds. outputs() reads those too.\n"
    "static void advance( ChSystem &system, Model *model, double h )\n"
    "{\n"
    "    system.DoStepDynamics( h );\n";

// In the tires' texts, a line that starts with @ is only for some models: see ChronoEmit_tireText.
static const char chronoTextTirePlace[] =
    "// A number and its slopes, against the belt's place on the ground and its turn\n"
    "// there, three of each, and an insert's push. The tread's law below is written for\n"
    "// either kind of number: plain ones give its forces, and these its slopes with them.\n"
    "struct Slope\n"
    "{\n"
    "    typedef Eigen::Array<double, 8, 1> Each;\n"
    "\n"
    "    Each   each;\n"
    "    double value;\n"
    "\n"
    "    Slope( double v = 0 ) : each( Each::Zero() ), value( v ) {}\n"
    "    Slope( double v, const Each &e ) : each( e ), value( v ) {}\n"
    "    Slope &operator+=( const Slope &b ) { each += b.each; value += b.value; return *this; }\n"
    "};\n"
    "inline Slope operator-( const Slope &a )                  { return Slope( -a.value, -a.each ); }\n"
    "inline Slope operator+( const Slope &a, const Slope &b )  { return Slope( a.value + b.value, a.each + b.each ); }\n"
    "inline Slope operator-( const Slope &a, const Slope &b )  { return Slope( a.value - b.value, a.each - b.each ); }\n"
    "inline Slope operator*( const Slope &a, const Slope &b )  { return Slope( a.value * b.value, a.each * b.value + b.each * a.value ); }\n"
    "inline Slope operator/( const Slope &a, const Slope &b )  { return Slope( a.value / b.value, ( a.each - b.each * ( a.value / b.value ) ) / b.value ); }\n"
    "inline Slope operator+( const Slope &a, double b )        { return Slope( a.value + b, a.each ); }\n"
    "inline Slope operator+( double a, const Slope &b )        { return Slope( a + b.value, b.each ); }\n"
    "inline Slope operator-( const Slope &a, double b )        { return Slope( a.value - b, a.each ); }\n"
    "inline Slope operator-( double a, const Slope &b )        { return Slope( a - b.value, -b.each ); }\n"
    "inline Slope operator*( const Slope &a, double b )        { return Slope( a.value * b, a.each * b ); }\n"
    "inline Slope operator*( double a, const Slope &b )        { return b * a; }\n"
    "inline Slope operator/( const Slope &a, double b )        { return Slope( a.value / b, a.each / b ); }\n"
    "inline Slope operator/( double a, const Slope &b )        { return Slope( a / b.value, b.each * ( -a / ( b.value * b.value ) ) ); }\n"
    "\n"
    "inline double valueOf( double a )                         { return a; }\n"
    "inline double valueOf( const Slope &a )                   { return a.value; }\n"
    "inline double root( double a )                            { return sqrt( a ); }\n"
    "inline Slope  root( const Slope &a )                      { return Slope( sqrt( a.value ), a.each / ( 2 * sqrt( a.value ) ) ); }\n"
    "inline double wrapped( double angle )                     { return remainder( angle, 2 * CH_PI ); }\n"
    "inline Slope  wrapped( const Slope &angle )               { return Slope( remainder( angle.value, 2 * CH_PI ), angle.each ); }\n"
    "\n"
    "// The contact patch of a tire on a rigid plane (D86, D111, D113, D237, D238). The\n"
    "// tread is continuous; this grid is how finely it's cut up here (U30).\n"
    "const int PATCH_ROWS = 8, PATCH_CELLS = 32;\n"
    "\n"
    "// The tread shape: how far the radius drops at a lateral offset from the\n"
    "// middle (D111). With no profile, a half-circle as wide as the tire.\n"
    "struct TireShape\n"
    "{\n"
    "    double        radius;                    // unloaded, m\n"
    "    double        width;                     // m\n"
    "    int           count;                     // the profile's points, or 0 for none\n"
    "    const double *offsets;                   // -width/2 to width/2, m\n"
    "    const double *drops;                     // m, linear between them\n"
    "\n"
    "    template <typename Real>\n"
    "    Real radiusAt( const Real &y ) const\n"
    "    {\n"
    "        if ( count == 0 )\n"
    "        {\n"
    "            double r    = 0.5 * width;\n"
    "            Real   down = r * r - y * y;\n"
    "            return valueOf( down ) > 0 ? radius - r + root( down ) : Real( radius - r );\n"
    "        }\n"
    "        int i = 0;\n"
    "        while ( i < count - 2 && valueOf( y ) > offsets[i + 1] ) i++;\n"
    "        return radius - drops[i] - ( drops[i + 1] - drops[i] ) * ( y - offsets[i] ) / ( offsets[i + 1] - offsets[i] );\n"
    "    }\n"
    "};\n"
    "\n"
    "// Where the tread cuts the ground plane. The ground is `lean * y + height` from\n"
    "// the spin axis, measured in the wheel's own plane, at the lateral offset y.\n"
    "template <typename Real>\n"
    "struct PatchPlaceOf\n"
    "{\n"
    "    bool       known    = false;             // it has been worked out: the tire was somewhere\n"
    "    bool       touching = false;\n"
    "    ChVector3<Real> origin;                       // under the tire's center, in the ground body's frame\n"
    "    ChVector3<Real> x, y;                         // forward and to the side, there too\n"
    "@U    ChVector3<Real> normal;                       // out of the ground, there too\n"
    "    Real       angle  = 0;                   // the belt's turn about its axis, from x, rad\n"
    "    Real       height = 0;\n"
    "    Real       lean   = 0;\n"
    "    Real       cosine = 1;                   // of the camber angle\n"
    "    Real       low = 0, high = 0;            // the patch's lateral ends\n"
    "\n"
    "    template <typename Offset>\n"
    "    auto heightAt( const Offset &offset ) const { return height + lean * offset; }\n"
    "\n"
    "    template <typename Offset>\n"
    "    auto halfLength( const TireShape &shape, const Offset &offset ) const\n"
    "    {\n"
    "        auto   h    = heightAt( offset );\n"
    "        Offset r    = shape.radiusAt( offset );\n"
    "        auto   down = r * r - h * h;\n"
    "        return valueOf( r ) > valueOf( h ) ? root( down ) : decltype( down )( 0 );\n"
    "    }\n"
    "\n"
    "    void findEnds( const TireShape &shape )\n"
    "    {\n"
    "        double half = 0.5 * shape.width;\n"
    "        touching = false;\n"
    "        if ( shape.count == 0 )\n"
    "        {\n"
    "            // The line `height + lean y` against the circle's lower half.\n"
    "            double down = height - shape.radius + half;            // from the circle's center to the ground\n"
    "            double s    = 1 + lean * lean;\n"
    "            double root = half * half * s - down * down;\n"
    "            if ( root <= 0 && down >= 0 ) return;                  // clear of the ground\n"
    "            root     = sqrt( fmax( root, 0 ) );\n"
    "            if ( root == 0 )                                       // or all of it is below\n"
    "            {\n"
    "                low      = -half;\n"
    "                high     = half;\n"
    "                touching = true;\n"
    "                return;\n"
    "            }\n"
    "            low      = ( -down * lean - root ) / s;\n"
    "            high     = ( -down * lean + root ) / s;\n"
    "            if ( down - lean * half < 0 ) low  = -half;            // over half the width deep there\n"
    "            if ( down + lean * half < 0 ) high = half;\n"
    "            touching = high > low;\n"
    "            return;\n"
    "        }\n"
    "        double last = 0;\n"
    "        for ( int i = 0 ; i < shape.count ; i++ )\n"
    "        {\n"
    "            double depth = shape.radius - shape.drops[i] - heightAt( shape.offsets[i] );\n"
    "            if ( i > 0 && ( last > 0 ) != ( depth > 0 ) )\n"
    "            {\n"
    "                double cross = shape.offsets[i - 1] + ( shape.offsets[i] - shape.offsets[i - 1] ) * last / ( last - depth );\n"
    "                if ( depth > 0 && !touching ) low = cross;\n"
    "                else if ( depth <= 0 ) high = cross;\n"
    "                touching = true;\n"
    "            }\n"
    "            if ( depth > 0 )\n"
    "            {\n"
    "                if ( i == 0 ) low = shape.offsets[0];\n"
    "                high     = shape.offsets[i];\n"
    "                touching = true;\n"
    "            }\n"
    "            last = depth;\n"
    "        }\n"
    "    }\n"
    "};\n"
    "typedef PatchPlaceOf<double> PatchPlace;\n";

static const char chronoTextTirePatch[] =
    "// The tread's bristles: how far each one's root has moved from its tip, along the\n"
    "// place's x and y. Rows run across the patch, and cells from its rear to its front.\n"
    "struct PatchState\n"
    "{\n"
    "    PatchPlace place;\n"
    "    ChVector3d bend[PATCH_ROWS][PATCH_CELLS];     // m; z unused\n"
    "};\n"
    "\n"
    "// What the ground does to the tire, at the place's origin, along its x, y and the normal.\n"
    "template <typename Real>\n"
    "struct PatchLoadOf\n"
    "{\n"
    "    ChVector3<Real> force, moment;\n"
    "    double          area = 0, sliding = 0;        // m2: the patch, and how much of it slides\n"
    "    double          width = 0;                    // m\n"
    "};\n"
    "typedef PatchLoadOf<double> PatchLoad;\n"
    "\n"
    "struct TirePatch\n"
    "{\n"
    "    TireShape shape;\n"
    "    double    pressure;                      // Pa\n"
    "    double    stiffness[2];                  // Pa/m, along x and y\n"
    "    double    grip;                          // the friction coefficient\n"
    "\n"
    "    // The rows, from -1 to 1 across the patch, and how much of it each stands for:\n"
    "    // Gauss-Legendre's 8 points s, moved to (3 s - s^3) / 2. That crowds them at the\n"
    "    // edges, where the rows' length may fall to nothing as a square root does.\n"
    "    static double gauss( int row )\n"
    "    {\n"
    "        static const double at[4] = { 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363 };\n"
    "        return row < 4 ? -at[3 - row] : at[row - 4];\n"
    "    }\n"
    "    static double node( int row ) { return 0.5 * gauss( row ) * ( 3 - gauss( row ) * gauss( row ) ); }\n"
    "    static double weight( int row )\n"
    "    {\n"
    "        static const double w[4] = { 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763 };\n"
    "        return ( row < 4 ? w[3 - row] : w[row - 4] ) * 1.5 * ( 1 - gauss( row ) * gauss( row ) );\n"
    "    }\n"
    "\n"
    "    // The patch's area, and its moment about the middle, as the rows would be measured\n"
    "    // across the tire. A profile's corners would fall between the rows, so go from one of\n"
    "    // its points to the next, and only as far as the ground cuts it.\n"
    "    template <typename Real>\n"
    "    void measure( const PatchPlaceOf<Real> &place, Real *area, Real *tilt ) const\n"
    "    {\n"
    "        for ( int i = 0 ; i < shape.count - 1 ; i++ )\n"
    "        {\n"
    "            Real y0 = shape.offsets[i], y1 = shape.offsets[i + 1];\n"
    "            Real d0 = shape.radius - shape.drops[i] - place.heightAt( y0 ), d1 = shape.radius - shape.drops[i + 1] - place.heightAt( y1 );\n"
    "            if ( valueOf( d0 ) <= 0 && valueOf( d1 ) <= 0 ) continue;\n"
    "            if ( valueOf( d0 ) * valueOf( d1 ) < 0 )\n"
    "            {\n"
    "                Real cut = y0 + ( y1 - y0 ) * d0 / ( d0 - d1 );\n"
    "                if ( valueOf( d0 ) < 0 ) y0 = cut;\n"
    "                else                     y1 = cut;\n"
    "            }\n"
    "            for ( int j = 0 ; j < PATCH_ROWS ; j++ )\n"
    "            {\n"
    "                Real y    = 0.5 * ( y0 + y1 ) + 0.5 * ( y1 - y0 ) * node( j );\n"
    "                Real part = ( y1 - y0 ) * weight( j ) * place.halfLength( shape, y );\n"
    "                *area += part;\n"
    "                *tilt += part * y;\n"
    "            }\n"
    "        }\n"
    "    }\n"
    "\n"
    "    // The radius the tire rolls on.\n"
    "    template <typename Real>\n"
    "    Real rollingRadius( const PatchPlaceOf<Real> &place ) const\n"
    "    {\n"
    "        return valueOf( place.height ) < shape.radius ? shape.radius - ( shape.radius - place.height ) / 3 : Real( shape.radius );\n"
    "    }\n"
    "\n"
    "    // The bends in `was` along one line of cells, at a lateral offset among its rows, and\n"
    "    // their slopes with the offset. Two more cells go on past each end.\n"
    "    struct Row\n"
    "    {\n"
    "        double bend[2][PATCH_CELLS + 4], slope[2][PATCH_CELLS + 4];\n"
    "    };\n"
    "\n"
    "    // Each is a mix of four rows': a cubic whose slope at each row is a parabola's through\n"
    "    // its neighbors. The patch widens and narrows a little at every step, and straight lines\n"
    "    // between the rows would lose some of the bend each time.\n"
    "    static void rowAt( const PatchState &was, double y, Row *row )\n"
    "    {\n"
    "        double span = was.place.high - was.place.low;\n"
    "        double v    = ( 2 * y - was.place.low - was.place.high ) / span;\n"
    "        int    j    = 0;\n"
    "        while ( j < PATCH_ROWS - 2 && v > node( j + 1 ) ) j++;\n"
    "        double wide  = node( j + 1 ) - node( j );\n"
    "        double g     = ( v - node( j ) ) / wide;\n"
    "        double turn  = g > 0 && g < 1 ? 2 / ( span * wide ) : 0;                               // g's slope with y\n"
    "        g = fmin( fmax( g, 0 ), 1 );\n"
    "        double ends[2]   = { g * ( 1 - g ) * ( 1 - g ) * wide, -g * g * ( 1 - g ) * wide };    // what the two slopes add\n"
    "        double change[2] = { ( 1 - g ) * ( 1 - 3 * g ) * wide * turn, -g * ( 2 - 3 * g ) * wide * turn };\n"
    "        double part[4]   = { 0, ( 1 + 2 * g ) * ( 1 - g ) * ( 1 - g ), g * g * ( 3 - 2 * g ), 0 };\n"
    "        double tilt[4]   = { 0, -6 * g * ( 1 - g ) * turn, 6 * g * ( 1 - g ) * turn, 0 };\n"
    "        int    first     = j - 1;\n"
    "        for ( int end = 0 ; end < 2 ; end++ )\n"
    "        {\n"
    "            int    middle = j + end < 1 ? 1 : j + end > PATCH_ROWS - 2 ? PATCH_ROWS - 2 : j + end;\n"
    "            double n[3]   = { node( middle - 1 ), node( middle ), node( middle + 1 ) };\n"
    "            for ( int k = 0 ; k < 3 ; k++ )\n"
    "            {\n"
    "                double p = n[( k + 1 ) % 3], q = n[( k + 2 ) % 3];\n"
    "                double steep = ( 2 * node( j + end ) - p - q ) / ( ( n[k] - p ) * ( n[k] - q ) );\n"
    "                part[middle - 1 + k - first] += ends[end] * steep;\n"
    "                tilt[middle - 1 + k - first] += change[end] * steep;\n"
    "            }\n"
    "        }\n"
    "        *row = Row();\n"
    "        for ( int k = 0 ; k < 4 ; k++ )\n"
    "        {\n"
    "            if ( first + k < 0 || first + k >= PATCH_ROWS ) continue;\n"
    "            for ( int i = 0 ; i < PATCH_CELLS ; i++ )\n"
    "            {\n"
    "                const ChVector3d &bend = was.bend[first + k][i];\n"
    "                row->bend[0][i + 2]  += part[k] * bend.x();\n"
    "                row->bend[1][i + 2]  += part[k] * bend.y();\n"
    "                row->slope[0][i + 2] += tilt[k] * bend.x();\n"
    "                row->slope[1][i + 2] += tilt[k] * bend.y();\n"
    "            }\n"
    "        }\n"
    "\n"
    "        // Bristles come in straight, so the bend falls to nothing at the ends: past one it\n"
    "        // goes on with its sign turned.\n"
    "        for ( int c = 0 ; c < 2 ; c++ )\n"
    "        {\n"
    "            for ( int i = 0 ; i < 2 ; i++ )\n"
    "            {\n"
    "                row->bend[c][1 - i]                = -row->bend[c][2 + i];\n"
    "                row->bend[c][PATCH_CELLS + 2 + i]  = -row->bend[c][PATCH_CELLS + 1 - i];\n"
    "                row->slope[c][1 - i]               = -row->slope[c][2 + i];\n"
    "                row->slope[c][PATCH_CELLS + 2 + i] = -row->slope[c][PATCH_CELLS + 1 - i];\n"
    "            }\n"
    "        }\n"
    "    }\n"
    "\n"
    "    // A bristle's bend there, at the fraction u of the half length, -1 to 1. It's a cubic\n"
    "    // through the cells too (Catmull-Rom), as each step moves the bristles by part of a cell.\n"
    "    static void bendAt( const Row &row, const double &, const double &u, double bend[2] )\n"
    "    {\n"
    "        double c = 0.5 * ( u + 1 ) * PATCH_CELLS - 0.5;\n"
    "        int    i = (int)floor( c );\n"
    "        double f = c - i;\n"
    "        double cubic[4] = { 0.5 * f * ( -1 + f * ( 2 - f ) ), 1 + 0.5 * f * f * ( 3 * f - 5 ), 0.5 * f * ( 1 + f * ( 4 - 3 * f ) ), 0.5 * f * f * ( f - 1 ) };\n"
    "        for ( int k = 0 ; k < 2 ; k++ )\n"
    "        {\n"
    "            const double *at = row.bend[k] + i + 1;\n"
    "            bend[k] = cubic[0] * at[0] + cubic[1] * at[1] + cubic[2] * at[2] + cubic[3] * at[3];\n"
    "        }\n"
    "    }\n"
    "    static void bendAt( const Row &row, const Slope &y, const Slope &u, Slope bend[2] )\n"
    "    {\n"
    "        double value[2];\n"
    "        bendAt( row, y.value, u.value, value );\n"
    "        double c = 0.5 * ( u.value + 1 ) * PATCH_CELLS - 0.5;\n"
    "        int    i = (int)floor( c );\n"
    "        double f = c - i;\n"
    "        double cubic[4] = { 0.5 * f * ( -1 + f * ( 2 - f ) ), 1 + 0.5 * f * f * ( 3 * f - 5 ), 0.5 * f * ( 1 + f * ( 4 - 3 * f ) ), 0.5 * f * f * ( f - 1 ) };\n"
    "        double steep[4] = { 0.5 * ( -1 + f * ( 4 - 3 * f ) ), 0.5 * f * ( 9 * f - 10 ), 0.5 * ( 1 + f * ( 8 - 9 * f ) ), 0.5 * f * ( 3 * f - 2 ) };\n"
    "        for ( int k = 0 ; k < 2 ; k++ )\n"
    "        {\n"
    "            const double *at = row.bend[k] + i + 1, *tilt = row.slope[k] + i + 1;\n"
    "            double along  = 0.5 * PATCH_CELLS * ( steep[0] * at[0] + steep[1] * at[1] + steep[2] * at[2] + steep[3] * at[3] );\n"
    "            double across = cubic[0] * tilt[0] + cubic[1] * tilt[1] + cubic[2] * tilt[2] + cubic[3] * tilt[3];\n"
    "            bend[k] = Slope( value[k], u.each * along + y.each * across );\n"
    "        }\n"
    "    }\n"
    "\n"
    "    // How far a bristle past its grip slides, over its stress: s, or s with its slopes.\n"
    "    // It's where the stress left, p, is the limit.\n"
    "    double slideOf( double s, double, double, double ) const { return s; }\n"
    "    Slope  slideOf( double s, const Slope &tx, const Slope &ty, const Slope &limit ) const\n"
    "    {\n"
    "        double sx = 1 + s * stiffness[0], sy = 1 + s * stiffness[1];\n"
    "        double px = tx.value / sx, py = ty.value / sy;\n"
    "        double steep = px * px * stiffness[0] / sx + py * py * stiffness[1] / sy;              // p times its fall with s\n"
    "        return Slope( s, ( tx.each * ( px / sx ) + ty.each * ( py / sy ) - limit.each * limit.value ) / steep );\n"
    "    }\n"
    "\n"
    "    // From `was` to where the tire is now: bend the bristles, let those past their\n"
    "    // grip slide, and add up what they and the pressure do. `now` may be null.\n"
    "@N    template <typename Real>\n"
    "@N    PatchLoadOf<Real> press( const PatchState &was, const PatchPlaceOf<Real> &place, PatchState *now ) const\n"
    "@I    // An insert's load goes past the pressure, but it presses the tread too, which grips more for it.\n"
    "@I    template <typename Real>\n"
    "@I    PatchLoadOf<Real> press( const PatchState &was, const PatchPlaceOf<Real> &place, const Real &insert, PatchState *now ) const\n"
    "    {\n"
    "        typedef ChVector3<Real> Vector;\n"
    "        PatchLoadOf<Real> load;\n"
    "        if ( !place.touching ) return load;\n"
    "\n"
    "        const PatchPlace &old = was.place;\n"
    "        Real roll   = rollingRadius( place );\n"
    "        Real turn   = old.known ? wrapped( place.angle - old.angle ) : Real( 0 );\n"
    "@F        Real passed = roll * turn;                                 // how far the tread has gone back through the patch\n"
    "@U        Real passed = 0.5 * ( roll + ( old.known ? Real( rollingRadius( old ) ) : roll ) ) * turn;    // how far the tread has gone back through the patch\n"
    "        Real sine   = place.lean * place.cosine;                   // the spin axis along the normal\n"
    "        Real cross  = 0;                                           // the moment of the forward stresses about the middle\n"
    "\n"
    "        // The old place's axes, along the new ones.\n"
    "        Vector oldX( old.x.x(), old.x.y(), old.x.z() ), oldY( old.y.x(), old.y.y(), old.y.z() );\n"
    "        Vector went = place.origin - Vector( old.origin.x(), old.origin.y(), old.origin.z() );\n"
    "@F        const Vector &heldX = oldX, &heldY = oldY, &midX = place.x, &midY = place.y;\n"
    "@U\n"
    "@U        // On uneven ground the plane turns as the tire goes. The bristles turn with it, and\n"
    "@U        // are bent by how their roots move along the plane halfway through the step.\n"
    "@U        Vector heldX = oldX, heldY = oldY, midX = place.x, midY = place.y;\n"
    "@U        if ( old.known )\n"
    "@U        {\n"
    "@U            Vector before( old.normal.x(), old.normal.y(), old.normal.z() ), middle = before + place.normal;\n"
    "@U            middle = middle * ( 1.0 / root( middle.Dot( middle ) ) );\n"
    "@U            heldX  = tilted( oldX, before, place.normal );\n"
    "@U            heldY  = tilted( oldY, before, place.normal );\n"
    "@U            midX   = tilted( place.x, place.normal, middle );\n"
    "@U            midY   = tilted( place.y, place.normal, middle );\n"
    "@U        }\n"
    "        Real held[2][2] = { { heldX.Dot( place.x ), heldY.Dot( place.x ) }, { heldX.Dot( place.y ), heldY.Dot( place.y ) } };\n"
    "        Real gone[2]    = { went.Dot( midX ), went.Dot( midY ) };\n"
    "        Real ahead[2]   = { place.x.Dot( midX ), place.x.Dot( midY ) }, wasAhead[2] = { oldX.Dot( midX ), oldX.Dot( midY ) };\n"
    "        Real aside[2]   = { place.y.Dot( midX ) - oldY.Dot( midX ), place.y.Dot( midY ) - oldY.Dot( midY ) };\n"
    "\n"
    "        Real width = ( place.high - place.low ) / place.cosine;\n"
    "        load.width = valueOf( width );\n"
    "        Real fit = 1;                                              // makes the rows' area right, for a profile\n"
    "        Real area = 0, tilt = 0;\n"
    "        if ( shape.count > 0 )\n"
    "        {\n"
    "            Real rows = 0;\n"
    "            measure( place, &area, &tilt );\n"
    "            for ( int j = 0 ; j < PATCH_ROWS ; j++ )\n"
    "            {\n"
    "                Real y = 0.5 * ( place.low + place.high ) + 0.5 * ( place.high - place.low ) * node( j );\n"
    "                rows += ( place.high - place.low ) * weight( j ) * place.halfLength( shape, y );\n"
    "            }\n"
    "            if ( valueOf( rows ) > 0 ) fit = area / rows;\n"
    "        }\n"
    "@N        const double press = pressure;\n"
    "@I        Real press = pressure;                                     // on the tread, with what the insert adds\n"
    "@I        if ( valueOf( insert ) > 0 )\n"
    "@I        {\n"
    "@I            Real whole = 0;\n"
    "@I            for ( int j = 0 ; j < PATCH_ROWS ; j++ )\n"
    "@I            {\n"
    "@I                Real y = 0.5 * ( place.low + place.high ) + 0.5 * ( place.high - place.low ) * node( j );\n"
    "@I                whole += width * weight( j ) * fit * place.halfLength( shape, y );\n"
    "@I            }\n"
    "@I            if ( valueOf( whole ) > 0 ) press = pressure + insert / whole;\n"
    "@I        }\n"
    "        Row row;\n"
    "        for ( int j = 0 ; j < PATCH_ROWS ; j++ )\n"
    "        {\n"
    "            Real y    = 0.5 * ( place.low + place.high ) + 0.5 * ( place.high - place.low ) * node( j );\n"
    "            Real a    = place.halfLength( shape, y );\n"
    "            Real side = y / place.cosine;\n"
    "            Real wide = 0.5 * width * weight( j ) * fit;\n"
    "            Real part = 2 * a * wide;                              // of the area\n"
    "            load.force.z()  += pressure * part;\n"
    "            load.moment.x() += side * pressure * part;\n"
    "            load.area       += valueOf( part );\n"
    "\n"
    "            Real aWas = 0;\n"
    "            if ( old.touching )\n"
    "            {\n"
    "                aWas = old.halfLength( shape, y );\n"
    "                rowAt( was, valueOf( y ), &row );\n"
    "            }\n"
    "            Real start[2] = { gone[0] + aside[0] * side, gone[1] + aside[1] * side };\n"
    "            Real sum[2] = { 0, 0 }, twist = 0;                     // of the stresses, and of u times the sideways one\n"
    "            for ( int i = 0 ; i < PATCH_CELLS ; i++ )\n"
    "            {\n"
    "                double u = -1 + ( 2 * i + 1.0 ) / PATCH_CELLS;\n"
    "                Real   x = u * a;\n"
    "                Real   bend[2] = { 0, 0 };\n"
    "                if ( old.known )\n"
    "                {\n"
    "                    // Its root was `passed` further forward. It may have come in on the way.\n"
    "                    Real before   = x + passed;\n"
    "                    Real moved[2] = { start[0] + ahead[0] * x - wasAhead[0] * before,\n"
    "                                      start[1] + ahead[1] * x - wasAhead[1] * before + sine * turn * ( x + 0.5 * passed ) };\n"
    "                    if ( fabs( valueOf( before ) ) >= valueOf( aWas ) )\n"
    "                    {\n"
    "                        double edge = valueOf( before ) > 0 ? 1 : -1;\n"
    "                        Real   met  = edge * passed + a - aWas, in = a - edge * x;\n"
    "                        if ( valueOf( met ) > 0 && valueOf( in ) < valueOf( met ) )\n"
    "                        {\n"
    "                            Real share = in / met;\n"
    "                            bend[0] = share * moved[0];\n"
    "                            bend[1] = share * moved[1];\n"
    "                        }\n"
    "                        else if ( valueOf( met ) > 0 )\n"
    "                        {\n"
    "                            bend[0] = moved[0];\n"
    "                            bend[1] = moved[1];\n"
    "                        }\n"
    "                    }\n"
    "                    else\n"
    "                    {\n"
    "                        Real kept[2];\n"
    "                        bendAt( row, y, Real( before / aWas ), kept );\n"
    "                        bend[0] = held[0][0] * kept[0] + held[0][1] * kept[1] + moved[0];\n"
    "                        bend[1] = held[1][0] * kept[0] + held[1][1] * kept[1] + moved[1];\n"
    "                    }\n"
    "                }\n"
    "\n"
    "                // Coulomb friction: a bristle past its limit slides against its own stress.\n"
    "                double grips = grip * 1.5 * ( 1 - u * u );\n"
    "                double limit = grips * valueOf( press );\n"
    "                Real   tx = stiffness[0] * bend[0], ty = stiffness[1] * bend[1];\n"
    "                double fullX = valueOf( tx ), fullY = valueOf( ty ), size = sqrt( fullX * fullX + fullY * fullY );\n"
    "                if ( size > limit )\n"
    "                {\n"
    "                    double s = 0;                                  // how far it slides, over its stress\n"
    "                    for ( int n = 0 ; n < 30 ; n++ )\n"
    "                    {\n"
    "                        double px = fullX / ( 1 + s * stiffness[0] ), py = fullY / ( 1 + s * stiffness[1] );\n"
    "                        double p  = sqrt( px * px + py * py );\n"
    "                        if ( p <= limit * ( 1 + 1e-12 ) ) break;\n"
    "                        double slope = ( px * px * stiffness[0] / ( 1 + s * stiffness[0] ) + py * py * stiffness[1] / ( 1 + s * stiffness[1] ) ) / p;\n"
    "                        s += ( p / limit - 1 ) * p / slope;        // Newton on 1/p, exact when the two are equal\n"
    "                    }\n"
    "                    Real slid = slideOf( s, tx, ty, Real( grips * press ) );\n"
    "                    bend[0] = bend[0] / ( 1 + slid * stiffness[0] );\n"
    "                    bend[1] = bend[1] / ( 1 + slid * stiffness[1] );\n"
    "                    tx = stiffness[0] * bend[0];\n"
    "                    ty = stiffness[1] * bend[1];\n"
    "                    if ( size > limit * ( 1 + 1e-9 ) ) load.sliding += valueOf( part ) / PATCH_CELLS;    // not by rounding alone\n"
    "                }\n"
    "                if ( now != nullptr ) now->bend[j][i] = ChVector3d( valueOf( bend[0] ), valueOf( bend[1] ), 0 );\n"
    "                sum[0] += tx;\n"
    "                sum[1] += ty;\n"
    "                twist  += u * ty;\n"
    "            }\n"
    "            Real cell = part / PATCH_CELLS;                        // m2\n"
    "            Real fx   = -sum[0] * cell;\n"
    "            load.force.x()  += fx;\n"
    "            load.force.y()  += -sum[1] * cell;\n"
    "            load.moment.z() += -a * twist * cell - side * fx;\n"
    "            cross           += side * fx;\n"
    "        }\n"
    "\n"
    "        if ( shape.count > 0 ) load.moment.x() = pressure * tilt / ( place.cosine * place.cosine );\n"
    "\n"
    "        // The tread moves back at the rolling radius, not the loaded one, so the\n"
    "        // pressure's center shifts forward or back by what keeps the work balanced.\n"
    "        load.moment.y() = ( -( roll - place.height ) * load.force.x() + sine * cross ) / place.cosine;\n"
    "        return load;\n"
    "    }\n"
    "@U\n"
    "@U    // A direction turned as the shortest turn from one unit vector to another turns it.\n"
    "@U    template <typename Real>\n"
    "@U    static ChVector3<Real> tilted( const ChVector3<Real> &v, const ChVector3<Real> &from, const ChVector3<Real> &to )\n"
    "@U    {\n"
    "@U        ChVector3<Real> axis = from.Cross( to ), once = axis.Cross( v );\n"
    "@U        return v + once + axis.Cross( once ) * ( 1.0 / ( 1.0 + from.Dot( to ) ) );\n"
    "@U    }\n"
    "};\n";

static const char chronoTextSidewall[] =
    "// A tire (D86): a wheel, the hidden belt that carries its tread, and the ground.\n"
    "// The belt's y axis is its spin axis. Both loads read the tire's non-rotating\n"
    "// frame (D97): y along the spin axis, x forward along the ground, and z up from it.\n"
    "struct TireParts\n"
    "{\n"
    "    std::shared_ptr<ChBody> wheel, belt, ground;\n"
    "    ChVector3d center, axis;                 // of the tire, in the wheel's frame\n"
    "    ChVector3d point, normal;                // of the ground plane, in the ground body's frame\n"
    "@U    double     radius, width;                // m, unloaded\n"
    "@U    const Terrain *terrain;                  // or null where the ground is that plane\n"
    "@U\n"
    "@U    // The ground under the tire when its center and spin axis are here: a place on it, and\n"
    "@U    // the normal. All are in the ground body's frame.\n"
    "@U    void plane( const ChVector3d &middle, const ChVector3d &spin, ChVector3d *at, ChVector3d *out ) const\n"
    "@U    {\n"
    "@U        *at  = point;\n"
    "@U        *out = normal;\n"
    "@U        if ( terrain != nullptr ) terrain->plane( middle, spin, radius, width, at, out );\n"
    "@U    }\n"
    "@I    double ( *insert )( double deflection ); // N over the wheel's deflection, m, or null\n"
    "};\n"
    "\n"
    "// The sidewall (D86): a bushing between the wheel and the belt, whose axes don't\n"
    "// turn with the wheel. The force acts at the belt's center, on both.\n"
    "struct SidewallLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    TireParts     tire;\n"
    "    ChQuaterniond start;                     // the belt's rotation in the wheel's frame at assembly\n"
    "    ChVector3d    stiffness, rotaryStiffness;    // N/m, N m/rad\n"
    "    ChVector3d    damping, rotaryDamping;        // N s/m, N m s/rad\n"
    "\n"
    "    SidewallLoad( const TireParts &parts, const ChVector3d &k, const ChVector3d &kRotary, const ChVector3d &c, const ChVector3d &cRotary )\n"
    "        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( parts.wheel ), std::static_pointer_cast<ChLoadable>( parts.belt ),\n"
    "                                std::static_pointer_cast<ChLoadable>( parts.ground ) ),\n"
    "          tire( parts ), start( parts.wheel->GetRot().GetConjugate() * parts.belt->GetRot() ), stiffness( k ), rotaryStiffness( kRotary ),\n"
    "          damping( c ), rotaryDamping( cRotary )\n"
    "    {\n"
    "    }\n"
    "    SidewallLoad *Clone() const override { return new SidewallLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }\n"
    "\n"
    "    // Put the belt where the sidewall holds it at rest on its wheel.\n"
    "    void place()\n"
    "    {\n"
    "        tire.belt->SetPos( tire.wheel->TransformPointLocalToParent( tire.center ) );\n"
    "        tire.belt->SetRot( tire.wheel->GetRot() * start );\n"
    "    }\n"
    "\n"
    "    void ComputeQ( ChState *x, ChStateDelta *w ) override\n"
    "    {\n"
    "        ChVector3d    position[3], velocity[3], spin[3];\n"
    "        ChQuaterniond rotation[3];\n"
    "        for ( int i = 0 ; i < 3 ; i++ )\n"
    "        {\n"
    "            auto body   = std::dynamic_pointer_cast<ChBody>( loadables[i] );\n"
    "            position[i] = x != nullptr ? ChVector3d( x->segment( 7 * i, 3 ) ) : body->GetPos();\n"
    "            rotation[i] = x != nullptr ? ChQuaterniond( x->segment( 7 * i + 3, 4 ) ) : body->GetRot();\n"
    "            velocity[i] = w != nullptr ? ChVector3d( w->segment( 6 * i, 3 ) ) : body->GetPosDt();\n"
    "            spin[i]     = rotation[i].Rotate( w != nullptr ? ChVector3d( w->segment( 6 * i + 3, 3 ) ) : body->GetAngVelLocal() );\n"
    "        }\n"
    "        ChVector3d y = rotation[0].Rotate( tire.axis );\n"
    "@F        ChVector3d forward = y.Cross( rotation[2].Rotate( tire.normal ) );\n"
    "@U        ChVector3d ground, normal;\n"
    "@U        tire.plane( rotation[2].RotateBack( position[0] + rotation[0].Rotate( tire.center ) - position[2] ), rotation[2].RotateBack( y ), &ground, &normal );\n"
    "@U        ChVector3d forward = y.Cross( rotation[2].Rotate( normal ) );\n"
    "        forward.Normalize();\n"
    "        ChVector3d up = forward.Cross( y );\n"
    "        auto along  = [&]( const ChVector3d &v ) { return ChVector3d( v.Dot( forward ), v.Dot( y ), v.Dot( up ) ); };\n"
    "        auto across = [&]( const ChVector3d &v ) { return forward * v.x() + y * v.y() + up * v.z(); };\n"
    "\n"
    "        // From the wheel's origin to the belt's center, and how far the belt has moved\n"
    "        // and turned from the wheel. The two start with their centers together.\n"
    "        ChVector3d    arm    = position[1] - position[0];\n"
    "        ChVector3d    moved  = arm - rotation[0].Rotate( tire.center );\n"
    "        ChQuaterniond turn   = rotation[0].GetConjugate() * rotation[1] * start.GetConjugate();\n"
    "        if ( turn.e0() < 0 ) turn = -turn;\n"
    "        ChVector3d    turned = rotation[0].Rotate( turn.GetRotVec() );\n"
    "\n"
    "        // How fast, as the frame sees it: it turns with the wheel, but spins with the ground.\n"
    "        ChVector3d frame   = spin[0] - y * ( spin[0] - spin[2] ).Dot( y );\n"
    "        ChVector3d moving  = velocity[1] - velocity[0] - spin[0].Cross( rotation[0].Rotate( tire.center ) ) - frame.Cross( moved );\n"
    "        ChVector3d turning = spin[1] - spin[0];\n"
    "\n"
    "        // On the belt; the wheel gets the opposite at the same point.\n"
    "        ChVector3d force  = across( -( stiffness * along( moved ) + damping * along( moving ) ) );\n"
    "        ChVector3d torque = across( -( rotaryStiffness * along( turned ) + rotaryDamping * along( turning ) ) );\n"
    "        load_Q.setZero();\n"
    "        load_Q.segment( 0, 3 ) = ( -force ).eigen();\n"
    "        load_Q.segment( 3, 3 ) = rotation[0].RotateBack( -torque - arm.Cross( force ) ).eigen();\n"
    "        load_Q.segment( 6, 3 ) = force.eigen();\n"
    "        load_Q.segment( 9, 3 ) = rotation[1].RotateBack( torque ).eigen();\n"
    "    }\n"
    "};\n";

static const char chronoTextTread[] =
    "// A tire's own measurements (D118, D240), in the wheel's contact frame: x is where\n"
    "// the wheel's plane meets the ground, z is out of the ground, and the origin is\n"
    "// under the wheel's center. The forces and moments are on the tire.\n"
    "struct TireReadings\n"
    "{\n"
    "    double Fx, Fy, Fz, Mx, My, Mz;           // N, N m\n"
    "    double slide_fraction;                   // the part of the patch that slides\n"
    "    double slip_ratio, slip_angle;           // NaN off the ground, or below 1 mm/s\n"
    "    double camber;                           // rad, about x\n"
    "    double deflection, loaded_radius, rolling_radius;\n"
    "    double patch_length, patch_width, patch_area;\n"
    "};\n"
    "\n"
    "// The tread on the ground (D86): the pressure, and the bristles' friction.\n"
    "struct TreadLoad : public ChLoadCustomMultiple\n"
    "{\n"
    "    TireParts  tire;\n"
    "    TirePatch  patch;\n"
    "    const char *name;\n"
    "    PatchState was, now;                     // at the end of the last step, and as it stands in this one\n"
    "    PatchLoad  load;\n"
    "    double     time = 0;\n"
    "@I    double     held = 0;                     // N, the insert's push\n"
    "@I    ChVector3d at, out;                      // and where on the ground it is, and its direction\n"
    "    bool       due = false;                  // the slopes, since the last Update\n"
    "\n"
    "    TreadLoad( const TireParts &parts, const TirePatch &p, const char *n )\n"
    "@N        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( parts.belt ), std::static_pointer_cast<ChLoadable>( parts.ground ) ),\n"
    "@I        : ChLoadCustomMultiple( std::static_pointer_cast<ChLoadable>( parts.belt ), std::static_pointer_cast<ChLoadable>( parts.ground ),\n"
    "@I                                std::static_pointer_cast<ChLoadable>( parts.wheel ) ),\n"
    "          tire( parts ), patch( p ), name( n )\n"
    "    {\n"
    "    }\n"
    "    TreadLoad *Clone() const override { return new TreadLoad( *this ); }\n"
    "    bool IsStiff() override { return true; }     // its slopes reach HHT's Newton steps\n"
    "\n"
    "    // Where a tire with this center and spin axis meets the ground. `mark` is a\n"
    "    // direction square to the axis that turns with it. All are in the ground body's frame.\n"
    "    PatchPlace placeAt( const ChVector3d &center, const ChVector3d &axis, const ChVector3d &mark ) const\n"
    "    {\n"
    "        PatchPlace p;\n"
    "        p.known     = true;\n"
    "@F        double sine = axis.Dot( tire.normal );\n"
    "@U        ChVector3d ground;\n"
    "@U        tire.plane( center, axis, &ground, &p.normal );\n"
    "@U        double sine = axis.Dot( p.normal );\n"
    "        p.cosine    = sqrt( fmax( 1 - sine * sine, 1e-12 ) );\n"
    "        p.lean      = sine / p.cosine;\n"
    "@F        p.x         = axis.Cross( tire.normal ) / p.cosine;\n"
    "@F        p.y         = tire.normal.Cross( p.x );\n"
    "@F        p.height    = ( center - tire.point ).Dot( tire.normal ) / p.cosine;\n"
    "@F        p.origin    = center - ( tire.normal - axis * sine ) * ( p.height / p.cosine );\n"
    "@U        p.x         = axis.Cross( p.normal ) / p.cosine;\n"
    "@U        p.y         = p.normal.Cross( p.x );\n"
    "@U        p.height    = ( center - ground ).Dot( p.normal ) / p.cosine;\n"
    "@U        p.origin    = center - ( p.normal - axis * sine ) * ( p.height / p.cosine );\n"
    "        p.angle     = atan2( mark.Dot( axis.Cross( p.x ) ), mark.Dot( p.x ) );\n"
    "        p.findEnds( patch.shape );\n"
    "        return p;\n"
    "    }\n"
    "\n"
    "    // The belt's center, its spin axis and a mark that turns with it, in the ground body's frame.\n"
    "    PatchPlace beltPlace( const ChVector3d &center, const ChMatrix33d &turn ) const\n"
    "    {\n"
    "        return placeAt( center, turn.GetAxisY(), turn.GetAxisX() );\n"
    "    }\n"
    "\n"
    "@I    // The insert (D247), a ring on the wheel, with the tire's center and spin axis there now: what it\n"
    "@I    // pushes the wheel with, N, along the ground's normal, and the place on the ground where it does.\n"
    "@I    double insertAt( const ChVector3d &center, const ChVector3d &axis, ChVector3d *place, ChVector3d *normal ) const\n"
    "@I    {\n"
    "@I        if ( tire.insert == nullptr ) return 0;\n"
    "@I        PatchPlace p = placeAt( center, axis, ChVector3d( 1, 0, 0 ) );\n"
    "@I        *place  = p.origin;\n"
    "@FI        *normal = tire.normal;\n"
    "@UI        *normal = p.normal;\n"
    "@I        return tire.insert( fmax( patch.shape.radius - p.height, 0 ) );\n"
    "@I    }\n"
    "@I\n"
    "    void Update( double t, UpdateFlags flags ) override\n"
    "    {\n"
    "        if ( t < time ) was = PatchState();                       // back to the start, from finding its accelerations\n"
    "        else if ( t > time + 1e-9 )                               // a new step: the last one is done\n"
    "        {\n"
    "            was = now;\n"
    "            bool sunk = was.place.touching && was.place.height <= 0;\n"
    "            bool flat = was.place.touching && was.place.cosine < 0.4;\n"
    "            if ( sunk || flat ) throw std::runtime_error( std::string( \"the tire \" ) + name + ( sunk ? \" is squashed to its center\" : \" lies on its side\" ) + \" at t = \" + std::to_string( time ) + \" s, which its model doesn't cover\" );\n"
    "        }\n"
    "        time = t;\n"
    "        ChQuaterniond back = tire.ground->GetRot().GetConjugate();\n"
    "        now.place = beltPlace( back.Rotate( tire.belt->GetPos() - tire.ground->GetPos() ), tire.ground->GetRotMat().transpose() * tire.belt->GetRotMat() );\n"
    "@N        load = patch.press( was, now.place, &now );\n"
    "@I        held = insertAt( back.Rotate( tire.wheel->TransformPointLocalToParent( tire.center ) - tire.ground->GetPos() ),\n"
    "@I                         back.Rotate( tire.wheel->GetRot().Rotate( tire.axis ) ), &at, &out );\n"
    "@I        load = patch.press( was, now.place, held, &now );\n"
    "        ChLoadCustomMultiple::Update( t, flags );\n"
    "    }\n"
    "\n"
    "    TireReadings read() const\n"
    "    {\n"
    "        const double  none  = 1e-3;                               // m/s: slower than this has no slip\n"
    "        ChQuaterniond back   = tire.ground->GetRot().GetConjugate();\n"
    "        ChVector3d    middle = tire.wheel->TransformPointLocalToParent( tire.center );\n"
    "        ChVector3d    center = tire.ground->TransformPointParentToLocal( middle );\n"
    "        ChVector3d    axis   = back.Rotate( tire.wheel->GetRot().Rotate( tire.axis ) );\n"
    "        PatchPlace    p      = placeAt( center, axis, tire.normal.Cross( axis ) );\n"
    "        ChVector3d    speed  = back.Rotate( tire.wheel->PointSpeedLocalToParent( tire.center ) - tire.ground->PointSpeedLocalToParent( center ) );\n"
    "        double        spin   = back.Rotate( tire.wheel->GetAngVelParent() - tire.ground->GetAngVelParent() ).Dot( axis );\n"
    "        double        vx = speed.Dot( p.x ), vy = speed.Dot( p.y );\n"
    "\n"
    "        // The load is at the belt's own place. Move it to the wheel's.\n"
    "        const PatchPlace &b = now.place;\n"
    "@F        ChVector3d force  = b.x * load.force.x() + b.y * load.force.y() + tire.normal * load.force.z();\n"
    "@F        ChVector3d moment = b.x * load.moment.x() + b.y * load.moment.y() + tire.normal * load.moment.z() + ( b.origin - p.origin ).Cross( force );\n"
    "@U        ChVector3d force  = b.x * load.force.x() + b.y * load.force.y() + b.normal * load.force.z();\n"
    "@U        ChVector3d moment = b.x * load.moment.x() + b.y * load.moment.y() + b.normal * load.moment.z() + ( b.origin - p.origin ).Cross( force );\n"
    "@FI        if ( tire.insert != nullptr ) force += tire.normal * tire.insert( fmax( patch.shape.radius - p.height, 0 ) );\n"
    "@UI        if ( tire.insert != nullptr ) force += p.normal * tire.insert( fmax( patch.shape.radius - p.height, 0 ) );\n"
    "\n"
    "        TireReadings r;\n"
    "        r.Fx = force.Dot( p.x );\n"
    "        r.Fy = force.Dot( p.y );\n"
    "@FN        r.Fz = load.force.z();\n"
    "@FI        r.Fz = force.Dot( tire.normal );\n"
    "@U        r.Fz = force.Dot( p.normal );\n"
    "        r.Mx = moment.Dot( p.x );\n"
    "        r.My = moment.Dot( p.y );\n"
    "@F        r.Mz = moment.Dot( tire.normal );\n"
    "@U        r.Mz = moment.Dot( p.normal );\n"
    "        r.slide_fraction = load.area > 0 ? load.sliding / load.area : 0;\n"
    "        r.rolling_radius = b.known ? patch.rollingRadius( b ) : patch.shape.radius;\n"
    "        r.slip_ratio     = b.touching && fabs( vx ) >= none ? ( spin * r.rolling_radius - vx ) / fabs( vx ) : NAN;\n"
    "        r.slip_angle     = b.touching && sqrt( vx * vx + vy * vy ) >= none ? atan2( vy, fabs( vx ) ) : NAN;\n"
    "@F        r.camber         = asin( fmin( fmax( axis.Dot( tire.normal ), -1 ), 1 ) );\n"
    "@U        r.camber         = asin( fmin( fmax( axis.Dot( p.normal ), -1 ), 1 ) );\n"
    "        r.loaded_radius  = b.touching ? fmin( p.height, patch.shape.radius ) : patch.shape.radius;\n"
    "        r.deflection     = patch.shape.radius - r.loaded_radius;\n"
    "        r.patch_length   = 0;                                     // the longest strip\n"
    "        for ( int i = 0 ; i <= 64 && b.touching ; i++ )\n"
    "        {\n"
    "            r.patch_length = fmax( r.patch_length, 2 * b.halfLength( patch.shape, b.low + ( b.high - b.low ) * i / 64 ) );\n"
    "        }\n"
    "        r.patch_width    = load.width;\n"
    "        r.patch_area     = load.area;\n"
    "        return r;\n"
    "    }\n"
    "\n"
    "    // What the ground does to the belt, in its own frame and about its own origin.\n"
    "    template <typename Real>\n"
    "    static void wrench( const PatchPlaceOf<Real> &place, const PatchLoadOf<Real> &l, const ChVector3d &normal, ChVector3<Real> *force, ChVector3<Real> *moment )\n"
    "    {\n"
    "@F        ChVector3<Real> z( normal.x(), normal.y(), normal.z() );\n"
    "@U        (void)normal;\n"
    "@U        const ChVector3<Real> &z = place.normal;\n"
    "        *force  = place.x * l.force.x() + place.y * l.force.y() + z * l.force.z();\n"
    "        *moment = place.x * l.moment.x() + place.y * l.moment.y() + z * l.moment.z() + place.origin.Cross( *force );\n"
    "    }\n"
    "\n"
    "    // On the belt, and the opposite on the ground, from what Update found where the\n"
    "    // bodies are now.\n"
    "    void ComputeQ( ChState *, ChStateDelta * ) override\n"
    "    {\n"
    "        const ChMatrix33d &ground = tire.ground->GetRotMat();\n"
    "        load_Q.setZero();\n"
    "@I\n"
    "@I        // The insert's push, on the wheel and the opposite on the ground.\n"
    "@I        if ( held > 0 )\n"
    "@I        {\n"
    "@I            ChVector3d push  = ground * out * held;\n"
    "@I            ChVector3d reach = ground * at + tire.ground->GetPos() - tire.wheel->GetPos();\n"
    "@I            load_Q.segment( 12, 3 ) = push.eigen();\n"
    "@I            load_Q.segment( 15, 3 ) = tire.wheel->GetRot().RotateBack( reach.Cross( push ) ).eigen();\n"
    "@I            load_Q.segment( 6, 3 )  = ( -push ).eigen();\n"
    "@I            load_Q.segment( 9, 3 )  = ( -at.Cross( out * held ) ).eigen();\n"
    "@I        }\n"
    "        if ( !now.place.touching ) return;\n"
    "        ChVector3d force, moment;\n"
    "        wrench( now.place, load, tire.normal, &force, &moment );\n"
    "        ChVector3d pull = ground * force;\n"
    "        ChVector3d arm  = tire.belt->GetPos() - tire.ground->GetPos();\n"
    "        load_Q.segment( 0, 3 )  = pull.eigen();\n"
    "        load_Q.segment( 3, 3 )  = tire.belt->GetRot().RotateBack( ground * moment - arm.Cross( pull ) ).eigen();\n"
    "        load_Q.segment( 6, 3 ) -= pull.eigen();\n"
    "        load_Q.segment( 9, 3 ) -= moment.eigen();\n"
    "    }\n"
    "\n"
    "    // The slopes are only worth finding when the solver asks for them, which isn't at\n"
    "    // every update: LoadKRMMatrices finds them then.\n"
    "    void ComputeJacobian( ChState *, ChStateDelta * ) override\n"
    "    {\n"
    "        if ( !due ) m_jacobians->M.setZero();\n"
    "        due = true;\n"
    "    }\n"
    "\n"
    "    typedef Eigen::Matrix<double, 6, 6> Slopes;   // a wrench's, force first, against a place and a turn\n"
    "\n"
    "    static ChMatrix33d crossed( const ChVector3d &v ) { return ChMatrix33d( ChVector3d( 0, v.z(), -v.y() ), ChVector3d( -v.z(), 0, v.x() ), ChVector3d( v.y(), -v.x(), 0 ) ); }\n"
    "\n"
    "    // One body's frame among the ground's: its rotation, and how the solver's six steps\n"
    "    // for it, a displacement and a turn in its own frame, move it there.\n"
    "    struct Frame\n"
    "    {\n"
    "        ChMatrix33d turn;\n"
    "        ChVector3d  origin;\n"
    "        Slopes      own, ground;                  // from its own steps, and from the ground's\n"
    "    };\n"
    "    Frame frameOf( const ChBody &body ) const\n"
    "    {\n"
    "        ChMatrix33d back = tire.ground->GetRotMat().transpose();\n"
    "        Frame       f;\n"
    "        f.turn   = back * body.GetRotMat();\n"
    "        f.origin = back * ( body.GetPos() - tire.ground->GetPos() );\n"
    "        f.own.setZero();\n"
    "        f.own.block<3, 3>( 0, 0 ) = back;\n"
    "        f.own.block<3, 3>( 3, 3 ) = f.turn;\n"
    "        f.ground.setZero();\n"
    "        f.ground.block<3, 3>( 0, 0 ) = -back;\n"
    "        f.ground.block<3, 3>( 0, 3 ) = crossed( f.origin );\n"
    "        f.ground.block<3, 3>( 3, 3 ) = -ChMatrix33d::Identity();\n"
    "        return f;\n"
    "    }\n"
    "\n"
    "    // K gets what a wrench on body `on`, with its reaction on the ground, does as body `by`\n"
    "    // moves: `steep` is its slopes in the ground's frame, about the ground's origin. K is\n"
    "    // minus the load's own slopes.\n"
    "    void addSlopes( const Frame &on, int onAt, const Frame &by, int byAt, const Slopes &steep )\n"
    "    {\n"
    "        const ChMatrix33d &ground = tire.ground->GetRotMat();\n"
    "        Slopes toBody = Slopes::Zero(), toGround = Slopes::Zero();\n"
    "        toBody.block<3, 3>( 0, 0 )   = ground;\n"
    "        toBody.block<3, 3>( 3, 0 )   = -on.turn.transpose() * crossed( on.origin );\n"
    "        toBody.block<3, 3>( 3, 3 )   = on.turn.transpose();\n"
    "        toGround.block<3, 3>( 0, 0 ) = -ground;\n"
    "        toGround.block<3, 3>( 3, 3 ) = -ChMatrix33d::Identity();\n"
    "        Slopes own = steep * by.own, moved = steep * by.ground;\n"
    "        m_jacobians->K.block<6, 6>( onAt, byAt ) -= toBody * own;\n"
    "        m_jacobians->K.block<6, 6>( onAt, 6 )    -= toBody * moved;\n"
    "        m_jacobians->K.block<6, 6>( 6, byAt )    -= toGround * own;\n"
    "        m_jacobians->K.block<6, 6>( 6, 6 )       -= toGround * moved;\n"
    "    }\n"
    "\n"
    "    // And what a steady wrench on it does, as the frames it's given in turn.\n"
    "    void addTurning( const Frame &on, int onAt, const ChVector3d &force, const ChVector3d &moment )\n"
    "    {\n"
    "        const ChMatrix33d &ground = tire.ground->GetRotMat();\n"
    "        ChMatrix33d back  = on.turn.transpose(), push = crossed( force );\n"
    "        ChVector3d  about = moment - on.origin.Cross( force );\n"
    "        m_jacobians->K.block<3, 3>( onAt + 3, onAt )     -= back * push * ground.transpose();\n"
    "        m_jacobians->K.block<3, 3>( onAt + 3, onAt + 3 ) -= crossed( back * about );\n"
    "        m_jacobians->K.block<3, 3>( onAt, 9 )            += ground * push;\n"
    "        m_jacobians->K.block<3, 3>( onAt + 3, 6 )        += back * push * ground.transpose();\n"
    "        m_jacobians->K.block<3, 3>( onAt + 3, 9 )        -= back * ( push * crossed( on.origin ) - crossed( about ) );\n"
    "        m_jacobians->K.block<3, 3>( 6, 9 )               -= ground * push;\n"
    "    }\n"
    "\n"
    "    // The place's own slopes, by differences: it's cheap to find.\n"
    "    PatchPlaceOf<Slope> slopedPlace( const Frame &belt ) const\n"
    "    {\n"
    "        const double        delta = 1e-8;\n"
    "        PatchPlaceOf<Slope> place;\n"
    "        place.known    = now.place.known;\n"
    "        place.touching = now.place.touching;\n"
    "        PatchPlace base = beltPlace( belt.origin, belt.turn );\n"
    "        auto start = []( Slope &to, double from ) { to = Slope( from ); };\n"
    "        auto add   = [&]( Slope &to, double from, double moved, int k ) { to.each[k] = ( moved - from ) / delta; };\n"
    "        for ( int i = 0 ; i < 3 ; i++ )\n"
    "        {\n"
    "            start( place.origin[i], base.origin[i] );\n"
    "            start( place.x[i], base.x[i] );\n"
    "            start( place.y[i], base.y[i] );\n"
    "@U            start( place.normal[i], base.normal[i] );\n"
    "        }\n"
    "        start( place.angle, base.angle );\n"
    "        start( place.height, base.height );\n"
    "        start( place.lean, base.lean );\n"
    "        start( place.cosine, base.cosine );\n"
    "        start( place.low, base.low );\n"
    "        start( place.high, base.high );\n"
    "        for ( int k = 0 ; k < 6 ; k++ )\n"
    "        {\n"
    "            ChVector3d  center = belt.origin;\n"
    "            ChMatrix33d turn   = belt.turn;\n"
    "            if ( k < 3 ) center[k] += delta;\n"
    "            else\n"
    "            {\n"
    "                ChVector3d about( 0, 0, 0 );\n"
    "                about[k - 3] = delta;\n"
    "                turn = turn + crossed( about ) * turn;\n"
    "            }\n"
    "            PatchPlace p = beltPlace( center, turn );\n"
    "            for ( int i = 0 ; i < 3 ; i++ )\n"
    "            {\n"
    "                add( place.origin[i], base.origin[i], p.origin[i], k );\n"
    "                add( place.x[i], base.x[i], p.x[i], k );\n"
    "                add( place.y[i], base.y[i], p.y[i], k );\n"
    "@U                add( place.normal[i], base.normal[i], p.normal[i], k );\n"
    "            }\n"
    "            add( place.angle, 0, wrapped( p.angle - base.angle ), k );\n"
    "            add( place.height, base.height, p.height, k );\n"
    "            add( place.lean, base.lean, p.lean, k );\n"
    "            add( place.cosine, base.cosine, p.cosine, k );\n"
    "            if ( !p.touching ) continue;\n"
    "            add( place.low, base.low, p.low, k );\n"
    "            add( place.high, base.high, p.high, k );\n"
    "        }\n"
    "        return place;\n"
    "    }\n"
    "\n"
    "    // The load doesn't depend on the velocities, and only on how the bodies stand to each\n"
    "    // other. So its slopes are the tread's against the belt's place on the ground, found\n"
    "    // with its forces in one pass through the bristles, seen from each body.\n"
    "    void findSlopes()\n"
    "    {\n"
    "        m_jacobians->K.setZero();\n"
    "        m_jacobians->R.setZero();\n"
    "        m_jacobians->M.setZero();\n"
    "@I        Slopes insert = Slopes::Zero();                            // of the insert's wrench, against the wheel's place\n"
    "@I        Eigen::Matrix<double, 1, 6> push = Eigen::Matrix<double, 1, 6>::Zero();\n"
    "@I        Frame  wheel;\n"
    "@I        if ( tire.insert != nullptr )\n"
    "@I        {\n"
    "@I            const double delta = 1e-8;\n"
    "@I            wheel = frameOf( *tire.wheel );\n"
    "@I            ChVector3d reach = wheel.turn * tire.center, axis = wheel.turn * tire.axis;\n"
    "@I            for ( int k = 0 ; k < 6 ; k++ )\n"
    "@I            {\n"
    "@I                ChVector3d center = wheel.origin + reach, spin = axis, step( 0, 0, 0 ), place, normal;\n"
    "@I                step[k % 3] = delta;\n"
    "@I                if ( k < 3 ) center += step;\n"
    "@I                else\n"
    "@I                {\n"
    "@I                    center += step.Cross( reach );\n"
    "@I                    spin   += step.Cross( axis );\n"
    "@I                }\n"
    "@I                double     h     = insertAt( center, spin, &place, &normal );\n"
    "@I                ChVector3d force = normal * h - out * held, moment = place.Cross( normal * h ) - at.Cross( out * held );\n"
    "@I                push( k ) = ( h - held ) / delta;\n"
    "@I                insert.block<3, 1>( 0, k ) = force.eigen() / delta;\n"
    "@I                insert.block<3, 1>( 3, k ) = moment.eigen() / delta;\n"
    "@I            }\n"
    "@I            addSlopes( wheel, 12, wheel, 12, insert );\n"
    "@I            if ( held > 0 ) addTurning( wheel, 12, out * held, at.Cross( out * held ) );\n"
    "@I        }\n"
    "        if ( !now.place.touching ) return;\n"
    "\n"
    "        Frame               belt  = frameOf( *tire.belt );\n"
    "        PatchPlaceOf<Slope> place = slopedPlace( belt );\n"
    "@N        PatchLoadOf<Slope>  l     = patch.press( was, place, nullptr );\n"
    "@I        Slope               more( held );\n"
    "@I        more.each[6] = 1;\n"
    "@I        PatchLoadOf<Slope>  l     = patch.press( was, place, more, nullptr );\n"
    "        ChVector3<Slope>    force, moment;\n"
    "        wrench( place, l, tire.normal, &force, &moment );\n"
    "        Slopes steep;\n"
    "        for ( int i = 0 ; i < 3 ; i++ )\n"
    "        {\n"
    "            steep.row( i )     = force[i].each.head<6>().matrix().transpose();\n"
    "            steep.row( i + 3 ) = moment[i].each.head<6>().matrix().transpose();\n"
    "        }\n"
    "        addSlopes( belt, 0, belt, 0, steep );\n"
    "        addTurning( belt, 0, ChVector3d( force[0].value, force[1].value, force[2].value ), ChVector3d( moment[0].value, moment[1].value, moment[2].value ) );\n"
    "@I        if ( push.isZero() ) return;\n"
    "@I        Eigen::Matrix<double, 6, 1> pressed;                       // by the insert\n"
    "@I        for ( int i = 0 ; i < 3 ; i++ )\n"
    "@I        {\n"
    "@I            pressed( i )     = force[i].each[6];\n"
    "@I            pressed( i + 3 ) = moment[i].each[6];\n"
    "@I        }\n"
    "@I        addSlopes( belt, 0, wheel, 12, pressed * push );\n"
    "    }\n"
    "\n"
    "    void LoadKRMMatrices( double K, double R, double M ) override\n"
    "    {\n"
    "        if ( due ) findSlopes();\n"
    "        due = false;\n"
    "        ChLoadCustomMultiple::LoadKRMMatrices( K, R, M );\n"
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
    "    double from  = NAN;                      // when this step starts\n"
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
    "    // that its Jacobian and its rate agree on it. HHT also takes the rate where a step\n"
    "    // starts. AT_LIMIT's pull is huge until the integral is there, so nothing turns to\n"
    "    // it at that instant: an error that has jumped would throw the integral far off (U38).\n"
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
    "        // Chrono updates everything, what is drawn too, only once a step is done.\n"
    "        if ( isnan( from ) || ( flags & UpdateFlags::VISUAL_ASSETS ) != UpdateFlags::NONE ) from = t;\n"
    "        bool starts = fabs( t - from ) <= 1e-9;\n"
    "        if ( starts ) flips = 0;\n"
    "        if ( flips < 8 )                     // enough to settle, and it can't cycle for ever\n"
    "        {\n"
    "            Mode   was   = mode;\n"
    "            double past  = side * ( integral - full );\n"
    "            double needs = side * pull( integral );\n"
    "            if      ( mode == GROWS && past > 0 )   mode = starts ? PAUSED : AT_LIMIT;\n"
    "            else if ( mode == PAUSED && past < 0 )  mode = starts ? GROWS : AT_LIMIT;\n"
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
    "    system.StateScatterAcceleration( a );\n";

// Before start(), for a model that reads a joint's load and drives a motion or samples.
static const char chronoTextReactions[] =
    "// Find the joints' reactions now, and leave them in the links: from the forces now, and\n"
    "// constraints that hold a moment later too. No step has solved for them where a motion is\n"
    "// driven from the start, nor just after a sample's change (U32).\n"
    "static void findReactions( ChSystem &system )\n"
    "{\n"
    "    const double dt = 1e-6;\n"
    "    system.DescriptorPrepareInject();        // or a new system's first solve gives zeros\n"
    "    system.Setup();\n"
    "    system.Update();\n"
    "    ChState           x( system.GetNumCoordsPosLevel(), &system ), later( system.GetNumCoordsPosLevel(), &system );\n"
    "    ChStateDelta      v( system.GetNumCoordsVelLevel(), &system ), a( system.GetNumCoordsVelLevel(), &system );\n"
    "    ChStateDelta      clean( system.GetNumCoordsVelLevel(), &system ), speeds( system.GetNumCoordsVelLevel(), &system );\n"
    "    ChVectorDynamic<> momentum  = ChVectorDynamic<>::Zero( system.GetNumCoordsVelLevel() );\n"
    "    ChVectorDynamic<> driven    = ChVectorDynamic<>::Zero( system.GetNumConstraints() );\n"
    "    ChVectorDynamic<> reactions = driven;\n"
    "    double            t         = 0;\n"
    "    system.StateGather( x, v, t );\n"
    "    system.StateGatherAcceleration( a );\n"
    "\n"
    "    // The speeds that the constraints allow now, from the ones the bodies have.\n"
    "    system.LoadResidual_Mv( momentum, v, 1 );\n"
    "    system.LoadConstraint_Ct( driven, 1, 1 );\n"
    "    system.StateSolveCorrection( clean, reactions, momentum, driven, 1, 0, 0, x, v, t, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true );\n"
    "\n"
    "    // And the impulse of the reactions over dt.\n"
    "    momentum.setZero();\n"
    "    system.StateScatter( x, clean, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "    system.LoadResidual_Mv( momentum, clean, 1 );\n"
    "    system.LoadResidual_F( momentum, dt );\n"
    "    ChStateDelta moved = clean;\n"
    "    moved *= dt;\n"
    "    system.StateIncrementX( later, x, moved );\n";
static const char chronoTextReactionsDriven[] =
    "    system.StateScatter( later, clean, t + dt, UpdateFlags::UPDATE_ALL_NO_VISUAL );   // where the drivers are by then\n"
    "    driven.setZero();\n"
    "    system.LoadConstraint_Ct( driven, 1, 1 );\n"
    "    system.StateSolveCorrection( speeds, reactions, momentum, driven, 1, 0, 0, later, clean, t + dt, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true );\n";
static const char chronoTextReactionsFree[] =
    "    system.StateSolveCorrection( speeds, reactions, momentum, driven, 1, 0, 0, later, clean, t, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true );\n";
static const char chronoTextReactionsEnd[] =
    "    reactions *= 1 / dt;\n"
    "\n"
    "    // Everything else stays as it was.\n"
    "    system.StateScatter( x, v, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );\n"
    "    system.StateScatterAcceleration( a );\n"
    "    system.StateScatterReactions( reactions );\n"
    "}\n"
    "\n";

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

    case IR_SIGNAL_TIRE:
        ChronoEmit_append( w, "static_cast<const TreadLoad &>( *model->%s ).read().%s", ChronoNames_tread( names, s->tire ), s->port->name );
        break;

    case IR_SIGNAL_BASIC_TIRE:
        ChronoEmit_append( w, "static_cast<const BasicTireLoad &>( *model->%s ).read().%s", ChronoNames_basicLoad( names, s->tire ), s->port->name );
        break;

    case IR_SIGNAL_JOINT_LOAD:
    {
        // The mates and motors hold the follower as their body 1, the other two as body 2.
        IrJointKind     kind   = ir->joints[ s->joint ].kind;
        uint32_t        driver = 0;
        const IrDriver *d      = ChronoEmit_driverOf( ir, s->joint, &driver );
        bool            force  = strcmp( s->port->name, "force" ) == 0;
        ChronoEmit_append( w, "%s( *model->%s, %d", force ? "jointForce" : "jointTorque", ChronoNames_joint( names, s->joint ),
                           kind == IR_JOINT_UNIVERSAL || kind == IR_JOINT_DISTANCE ? 2 : 1 );
        if ( d != NULL && d->level == IR_LEVEL_EFFORT && force == ( kind == IR_JOINT_PRISMATIC ) )
        {
            ChronoEmit_append( w, ", s->s%u", d->signal );
        }
        ChronoEmit_append( w, " )" );
        break;
    }

    case IR_SIGNAL_VECTOR:
        ChronoEmit_append( w, "ChVector3d( s->s%u, s->s%u, s->s%u )", s->a, s->b, s->c );
        break;

    case IR_SIGNAL_MAP:
        ChronoEmit_append( w, "%s( Map_%u[0], Map_%u[1], %u, s->s%u )", ir->maps[ s->map ].extrapolates[0] ? "Map_extrapolate" : "Map_curve", s->map, s->map,
                           ir->maps[ s->map ].counts[0], s->a );
        break;

    case IR_SIGNAL_COMPONENT:
        ChronoEmit_append( w, "s->s%u.%s()", s->a, ChronoEmit_axis( s->component ) );
        break;

    case IR_SIGNAL_NEGATE:
        ChronoEmit_append( w, "-s->s%u", s->a );
        break;

    case IR_SIGNAL_BINARY:
        if ( s->op == OP_MOD ) ChronoEmit_append( w, "fmod( s->s%u, s->s%u )", s->a, s->b );
        else if ( s->op == OP_DOT )   ChronoEmit_append( w, "s->s%u.Dot( s->s%u )", s->a, s->b );
        else if ( s->op == OP_CROSS ) ChronoEmit_append( w, "s->s%u.Cross( s->s%u )", s->a, s->b );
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
    if ( s->name != NULL ) ChronoEmit_append( w, ";  // %.*s\n", (int)s->length, s->name );
    else                   ChronoEmit_append( w, ";\n" );
    if ( !s->checked ) return;
    if ( ChronoEmit_isScalar( s->type ) ) ChronoEmit_append( w, "    Signal_require( s->s%u, ", index );
    else ChronoEmit_append( w, "    Signal_require( s->s%u.x() + s->s%u.y() + s->s%u.z(), ", index, index, index );
    if ( s->name != NULL ) ChronoEmit_string( w, s->name, s->length, "" );
    else                   ChronoEmit_append( w, "\"signal #%u, a driver's source,\"", index );
    ChronoEmit_append( w, ", t );\n" );
}

// What a signal is, in a few words. `#5` is the signal s5.
static void ChronoEmit_describe( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t index )
{
    const IrSignal *s = &ir->signals[ index ];
    if ( s->name != NULL ) ChronoEmit_append( w, "%.*s: ", (int)s->length, s->name );
    switch ( s->kind )
    {
    case IR_SIGNAL_CONSTANT:
        for ( uint32_t k = 0 ; k < ( ChronoEmit_isScalar( s->type ) ? 1u : 3u ) ; k++ )
        {
            if ( k > 0 ) ChronoEmit_append( w, ", " );
            ChronoEmit_number( w, s->value[k] );
        }
        break;

    case IR_SIGNAL_TIME:
        ChronoEmit_append( w, "time, s" );
        break;

    case IR_SIGNAL_POINT:
        ChronoEmit_append( w, "the %s of a point on %.*s", s->level == IR_LEVEL_POS ? "position" : s->level == IR_LEVEL_VEL ? "velocity" : "acceleration",
                           (int)ir->bodies[ s->body ].length, ir->bodies[ s->body ].name );
        break;

    case IR_SIGNAL_DOF:
    {
        const IrJoint *j = &ir->joints[ s->joint ];
        ChronoEmit_append( w, "%.*s.%s.%s", (int)j->length, j->name, j->type->dofs[ s->dof ].name,
                           s->level == IR_LEVEL_POS ? "pos" : s->level == IR_LEVEL_VEL ? "vel" : "acc" );
        break;
    }

    case IR_SIGNAL_INPUT:
        ChronoEmit_append( w, "the input %.*s", (int)ir->inputs[ s->input ].length, ir->inputs[ s->input ].name );
        break;

    case IR_SIGNAL_SPIN:
        ChronoEmit_append( w, "how fast %s turns in %.*s, rad/s", ChronoNames_rotor( names, s->rotor ), (int)ir->bodies[ s->body ].length, ir->bodies[ s->body ].name );
        break;

    case IR_SIGNAL_TIRE:
        ChronoEmit_append( w, "%.*s.%s", (int)ir->tires[ s->tire ].length, ir->tires[ s->tire ].name, s->port->name );
        break;

    case IR_SIGNAL_BASIC_TIRE:
        ChronoEmit_append( w, "%.*s.%s", (int)ir->basicTires[ s->tire ].length, ir->basicTires[ s->tire ].name, s->port->name );
        break;

    case IR_SIGNAL_JOINT_LOAD:
        ChronoEmit_append( w, "%.*s.%s", (int)ir->joints[ s->joint ].length, ir->joints[ s->joint ].name, s->port->name );
        break;

    case IR_SIGNAL_VECTOR:
        ChronoEmit_append( w, "( #%u, #%u, #%u )", s->a, s->b, s->c );
        break;

    case IR_SIGNAL_MAP:
        ChronoEmit_append( w, "the map %.*s at #%u", (int)ir->maps[ s->map ].length, ir->maps[ s->map ].name, s->a );
        break;

    case IR_SIGNAL_COMPONENT:
        ChronoEmit_append( w, "#%u's %s", s->a, ChronoEmit_axis( s->component ) );
        break;

    case IR_SIGNAL_NEGATE:
        ChronoEmit_append( w, "-#%u", s->a );
        break;

    case IR_SIGNAL_BINARY:
        ChronoEmit_append( w, "#%u %s #%u", s->a, s->op == OP_MOD ? "mod" : s->op == OP_DOT ? "dot" : s->op == OP_CROSS ? "cross" : ChronoEmit_operator( s->op ), s->b );
        break;

    case IR_SIGNAL_CALL:
        if ( s->b != 0 ) ChronoEmit_append( w, "%s( #%u, #%u )", s->function, s->a, s->b );
        else             ChronoEmit_append( w, "%s( #%u )", s->function, s->a );
        break;

    case IR_SIGNAL_DEFAULT:
        ChronoEmit_append( w, "#%u, or #%u where that is undefined", s->a, s->b );
        break;

    case IR_SIGNAL_HELD:
    case IR_SIGNAL_CONTINUOUS:
    {
        uint32_t i = 0;
        while ( s->output >= ir->controllers[i].firstOutput + ir->controllers[i].outputCount ) i++;
        const IrControllerPort *port = &ir->controllerOutputs[ s->output ];
        ChronoEmit_append( w, "%.*s.%.*s", (int)ir->controllers[i].length, ir->controllers[i].name, (int)port->length, port->name );
        break;
    }

    default:
        break;
    }
}

// One more thing that reads a signal, after what it is.
static void ChronoEmit_reader( ChronoWriter *w, bool *any, const char *name, uint32_t length, const char *port, uint32_t portLength )
{
    ChronoEmit_append( w, "%s%.*s%s%.*s", *any ? ", " : "  -> ", (int)length, name, portLength > 0 ? "." : "", (int)portLength, port );
    *any = true;
}

// Where a signal goes, apart from into other signals.
static void ChronoEmit_readers( ChronoWriter *w, const IrModel *ir, uint32_t index )
{
    bool any = false;
    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        const IrDriver *d = &ir->drivers[i];
        const IrJoint  *j = &ir->joints[ d->joint ];
        if ( d->signal != index ) continue;
        ChronoEmit_reader( w, &any, j->name, j->length, j->type->dofs[ d->dof ].name, (uint32_t)strlen( j->type->dofs[ d->dof ].name ) );
        ChronoEmit_append( w, ".%s", ChronoEmit_levelName( j, d ) );
    }
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f = &ir->forces[i];
        if ( f->kind != IR_FORCE_LOAD ) continue;
        if ( f->force == index )  ChronoEmit_reader( w, &any, f->name, f->length, "force", 5 );
        if ( f->torque == index ) ChronoEmit_reader( w, &any, f->name, f->length, "torque", 6 );
    }
    for ( uint32_t i = 0 ; i < ir->engineCount ; i++ )
    {
        if ( ir->engines[i].throttle == index ) ChronoEmit_reader( w, &any, ir->engines[i].name, ir->engines[i].length, "throttle", 8 );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        const IrClutch *c = &ir->clutches[i];
        if ( c->cmd == index ) ChronoEmit_reader( w, &any, c->name, c->length, c->isLockup ? "lockup" : "cmd", c->isLockup ? 6 : 3 );
    }
    for ( uint32_t i = 0 ; i < ir->gearCount ; i++ )
    {
        if ( ir->gears[i].signal == index ) ChronoEmit_reader( w, &any, ir->gears[i].name, ir->gears[i].length, "gear", 4 );
    }
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        if ( ir->brakes[i].cmd == index ) ChronoEmit_reader( w, &any, ir->brakes[i].name, ir->brakes[i].length, "cmd", 3 );
    }
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController *c = &ir->controllers[i];
        for ( uint32_t p = 0 ; p < c->inputCount ; p++ )
        {
            const IrControllerPort *port = &ir->controllerInputs[ c->firstInput + p ];
            if ( port->signal == index ) ChronoEmit_reader( w, &any, c->name, c->length, port->name, port->length );
        }
    }
    for ( uint32_t i = 0 ; i < ir->outputCount ; i++ )
    {
        if ( ir->outputs[i].signal == index ) ChronoEmit_reader( w, &any, "outputs()", 9, "", 0 );
    }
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

static void ChronoEmit_numbers( ChronoWriter *w, const double *values, uint32_t count, uint32_t columns );
static void ChronoEmit_byRows( ChronoWriter *w, const IrMap *m, bool turned );

// A map over one axis, as a row of grid points and a row of values.
static void ChronoEmit_curve( ChronoWriter *w, const IrMap *m )
{
    ChronoEmit_append( w, "[2][%u] = { { ", m->counts[0] );
    ChronoEmit_numbers( w, m->grids[0], m->counts[0], m->counts[0] );
    ChronoEmit_append( w, " }, { " );
    ChronoEmit_numbers( w, m->values, m->counts[0], m->counts[0] );
    ChronoEmit_append( w, " } };\n" );
}

static bool ChronoEmit_curveUsed( const IrModel *ir, uint32_t map )
{
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        if ( ir->signals[i].kind == IR_SIGNAL_MAP && ir->signals[i].map == map ) return true;
    }
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( ir->forces[i].hasCurve && ir->forces[i].curve == map ) return true;
    }
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        if ( ir->tires[i].hasInsert && ir->tires[i].insert == map ) return true;
    }
    return false;
}

// What the TSDA `i` pulls with for its length and its speed, when its damper is a map
// (D245): a function for a spring with a rate, and the damper's curve, by length and then speed.
static void ChronoEmit_shock( ChronoWriter *w, const IrModel *ir, uint32_t i )
{
    const IrForce *f     = &ir->forces[i];
    const IrMap   *m     = &ir->maps[ f->damperCurve ];
    bool           both  = m->axisCount == 2;
    uint32_t       speed = both && f->lengthFirst ? 1 : 0;
    if ( f->rate != 0 )
    {
        ChronoEmit_append( w, "\n// %.*s's spring, N, over the length between its points, m\ndouble Spring_%u( double length ) { return ", (int)f->length, f->name, i );
        ChronoEmit_number( w, f->rate );
        ChronoEmit_append( w, " * ( length - " );
        ChronoEmit_number( w, f->free );
        ChronoEmit_append( w, " ); }\n" );
    }
    ChronoEmit_append( w, "\n// %.*s.damping: the map %.*s, N, over %s, m/s\nconst double Shock_%u_lengths[] = { ", (int)f->length, f->name,
                       (int)m->length, m->name, both ? "the length between its points, m, and how fast that grows" : "how fast the length between its points grows", i );
    if ( both ) ChronoEmit_numbers( w, m->grids[ 1 - speed ], m->counts[ 1 - speed ], m->counts[ 1 - speed ] );
    else        ChronoEmit_append( w, "0" );
    ChronoEmit_append( w, " };\nconst double Shock_%u_speeds[] = { ", i );
    ChronoEmit_numbers( w, m->grids[ speed ], m->counts[ speed ], m->counts[ speed ] );
    ChronoEmit_append( w, " };\nconst double Shock_%u_forces[] =\n{", i );
    ChronoEmit_byRows( w, m, speed == 0 && both );
    ChronoEmit_append( w, "\n};\nconst ShockCurve Shock_%u = { Shock_%u_lengths, Shock_%u_speeds, Shock_%u_forces, %u, %u, %s, %s };\n", i, i, i, i,
                       both ? m->counts[ 1 - speed ] : 1, m->counts[ speed ], both && m->extrapolates[ 1 - speed ] ? "true" : "false",
                       m->extrapolates[ speed ] ? "true" : "false" );
}

// The maps that drivers read at the time (D95), and the ones that TSDAs (D243, D245) and tires' inserts (D247) follow.
static void ChronoEmit_curves( ChronoWriter *w, const IrModel *ir )
{
    if ( !ChronoEmit_hasMapSignal( ir ) ) return;
    bool clamps       = false;
    bool extrapolates = false;
    for ( uint32_t m = 0 ; m < ir->mapCount ; m++ )
    {
        if ( !ChronoEmit_curveUsed( ir, m ) ) continue;
        if ( ir->maps[m].extrapolates[0] ) extrapolates = true;
        else                            clamps = true;
    }
    ChronoEmit_append( w, "\n%s", chronoTextMap );
    if ( clamps )       ChronoEmit_append( w, "\n%s", chronoTextMapCurve );
    if ( extrapolates ) ChronoEmit_append( w, "\n%s", chronoTextMapExtrapolate );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        if ( ir->signals[i].kind != IR_SIGNAL_MAP ) continue;
        const IrMap *m = &ir->maps[ ir->signals[i].map ];
        ChronoEmit_append( w, "\n// The map %.*s, over time, s\nconst double Map_%u", (int)m->length, m->name, ir->signals[i].map );
        ChronoEmit_curve( w, m );
    }
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f = &ir->forces[i];
        if ( !f->hasCurve ) continue;
        const IrMap *m = &ir->maps[ f->curve ];
        ChronoEmit_append( w, "\n// %.*s.force: the map %.*s, N, over the length between its points, m\n"
                              "double Spring_%u( double length )\n"
                              "{\n"
                              "    static const double curve", (int)f->length, f->name, (int)m->length, m->name, i );
        ChronoEmit_curve( w, m );
        ChronoEmit_append( w, "    return %s( curve[0], curve[1], %u, length );\n}\n", m->extrapolates[0] ? "Map_extrapolate" : "Map_curve", m->counts[0] );
    }
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        const IrTire *t = &ir->tires[i];
        if ( !t->hasInsert ) continue;
        const IrMap *m = &ir->maps[ t->insert ];
        ChronoEmit_append( w, "\n// %.*s's insert: the map %.*s, N, over how far the tire is squashed at the wheel, m\n"
                              "double Tire_%u_insert( double deflection )\n"
                              "{\n"
                              "    static const double curve", (int)t->length, t->name, (int)m->length, m->name, i );
        ChronoEmit_curve( w, m );
        ChronoEmit_append( w, "    return %s( curve[0], curve[1], %u, deflection );\n}\n", m->extrapolates[0] ? "Map_extrapolate" : "Map_curve", m->counts[0] );
    }
    if ( ChronoEmit_hasShock( ir ) ) ChronoEmit_append( w, "\n%s", chronoTextShock );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        if ( ir->forces[i].hasDamperCurve ) ChronoEmit_shock( w, ir, i );
    }
}

// The start of a function of `model` and `t` that reads these signals: they, and what they
// are worked out from, as members of *s. A law is evaluated many times a step, and the rest
// of the graph can cost more than all the laws together (U36). The checked signals are in
// it too: one that is undefined ends the run whether or not anything uses it (D73).
static void ChronoEmit_read( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const uint32_t *signals, uint32_t count )
{
    bool *used  = (bool *)calloc( ir->signalCount, sizeof( bool ) );
    bool *loads = ChronoEmit_loadReaders( ir );
    ChronoEmit_append( w, "    Signals all, *s = &all;\n"
                          "    (void)model;\n"
                          "    (void)t;\n" );
    if ( used != NULL && loads != NULL )
    {
        bool none = false;
        for ( uint32_t i = 0 ; i < count ; i++ )
        {
            used[ signals[i] ] = true;
            none = none || signals[i] == 0;
        }
        if ( none ) ChronoEmit_append( w, "    s->s0 = 0;\n" );
        for ( uint32_t i = ir->signalCount - 1 ; i > 0 ; i-- )   // operands come first
        {
            const IrSignal *s = &ir->signals[i];
            if ( s->checked && !loads[i] ) used[i] = true;
            if ( used[i] ) used[ s->a ] = used[ s->b ] = used[ s->c ] = true;
        }
        for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
        {
            if ( used[i] ) ChronoEmit_signal( w, ir, names, i );
        }
    }
    free( loads );
    free( used );
}

// The graph and the drivers, inside the source's anonymous namespace.
static void ChronoEmit_signals( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_append( w, "\n"
                          "// Every value that the .ombd's formulas work with (U17), at one instant.\n"
                          "//\n"
                          "// The .ombd says what drives a joint, a throttle or an output with a formula. ombdc\n"
                          "// breaks each formula into single operations, and each of those is one signal: a\n"
                          "// constant, the time, something measured on the model, or one operation on signals\n"
                          "// above it. So one pass from top to bottom works them all out. The comments call\n"
                          "// s5 `#5`. Each says what its signal is, by the .ombd's name if it has one, and\n"
                          "// after `->` which parts of the model read it.\n"
                          "//\n"
                          "// This is scratch paper: filled from `model` and the time whenever it's needed, and\n"
                          "// then forgotten. What a model must remember between steps is in Model.\n"
                          "// Signals_evaluate fills all of it, for outputs() and the controllers. A law that\n"
                          "// runs many times a step, as a driver or an engine does, works out only the signals\n"
                          "// that it needs, so the same lines come up again there (U36). All values are SI.\n"
                          "struct Signals\n"
                          "{\n"
                          "    double     s0;  // no signal\n" );
    for ( uint32_t i = 1 ; i < ir->signalCount ; i++ )
    {
        const IrSignal *s = &ir->signals[i];
        ChronoEmit_append( w, "    %s s%u;  // ", ChronoEmit_isScalar( s->type ) ? "double    " : "ChVector3d", i );
        ChronoEmit_describe( w, ir, names, i );
        ChronoEmit_readers( w, ir, i );
        ChronoEmit_append( w, "\n" );
    }
    ChronoEmit_append( w, "};\n\n" );
    if ( ChronoEmit_hasChecked( ir ) ) ChronoEmit_append( w, "%s\n", chronoTextRequire );
    ChronoEmit_append( w, "// Work out every signal at time t, from the system's current state.\n"
                          "void Signals_evaluate( const Model *model, double t, Signals *s )\n"
                          "{\n"
                          "    (void)model;\n"
                          "    (void)t;\n"
                          "    s->s0 = 0;\n" );
    if ( !ChronoEmit_hasJointLoad( ir ) )
    {
        for ( uint32_t i = 1 ; i < ir->signalCount ; i++ ) ChronoEmit_signal( w, ir, names, i );
        ChronoEmit_append( w, "}\n" );
    }
    else
    {
        // No driver reads a load (tryCheckLoadReaders), so the loads wait for a call of
        // their own: they aren't known while a step is being solved.
        bool *reads = ChronoEmit_loadReaders( ir );
        for ( uint32_t i = 1 ; i < ir->signalCount && reads != NULL ; i++ )
        {
            if ( !reads[i] ) ChronoEmit_signal( w, ir, names, i );
        }
        ChronoEmit_append( w, "}\n\n"
                              "// The rest of the graph: the joints' loads, and what is worked out from them. They are\n"
                              "// known between steps only, and no driver reads them. Call it after Signals_evaluate.\n"
                              "void Signals_evaluateLoads( const Model *model, double t, Signals *s )\n"
                              "{\n"
                              "    (void)t;\n" );
        for ( uint32_t i = 1 ; i < ir->signalCount && reads != NULL ; i++ )
        {
            if ( reads[i] ) ChronoEmit_signal( w, ir, names, i );
        }
        ChronoEmit_append( w, "}\n" );
        free( reads );
    }

    for ( uint32_t i = 0 ; i < ir->driverCount ; i++ )
    {
        const IrDriver *d = &ir->drivers[i];
        const IrJoint  *j = &ir->joints[ d->joint ];
        ChronoEmit_append( w, "\n// %.*s.%s.%s <- #%u\n", (int)j->length, j->name, j->type->dofs[ d->dof ].name,
                           ChronoEmit_levelName( j, d ), d->signal );
        ChronoEmit_append( w, "double Driver_%u( const Model *model, double t )\n"
                              "{\n", i );
        ChronoEmit_read( w, ir, names, &d->signal, 1 );
        ChronoEmit_append( w, "    return s->s%u;\n"
                              "}\n", d->signal );
    }
}

// Each `load`'s force and torque, now.
static void ChronoEmit_appliedLoads( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_append( w, "\n%s", chronoTextAppliedLoad );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f = &ir->forces[i];
        if ( f->kind != IR_FORCE_LOAD ) continue;
        ChronoEmit_append( w, "\n//" );
        if ( f->force != 0 )  ChronoEmit_append( w, " %.*s.force <- #%u", (int)f->length, f->name, f->force );
        if ( f->torque != 0 ) ChronoEmit_append( w, "%s %.*s.torque <- #%u", f->force != 0 ? ";" : "", (int)f->length, f->name, f->torque );
        ChronoEmit_append( w, "\n"
                              "void Load_%u( const Model *model, double t, ChVector3d *force, ChVector3d *torque )\n"
                              "{\n", i );
        const uint32_t signals[2] = { f->force, f->torque };
        if ( signals[0] == 0 )      ChronoEmit_read( w, ir, names, signals + 1, 1 );
        else if ( signals[1] == 0 ) ChronoEmit_read( w, ir, names, signals, 1 );
        else                        ChronoEmit_read( w, ir, names, signals, 2 );
        for ( uint32_t k = 0 ; k < 2 ; k++ )
        {
            ChronoEmit_append( w, "    %s = ", k == 0 ? "*force " : "*torque" );
            if ( signals[k] != 0 ) ChronoEmit_append( w, "s->s%u;\n", signals[k] );
            else                   ChronoEmit_append( w, "ChVector3d( 0, 0, 0 );\n" );
        }
        ChronoEmit_append( w, "}\n" );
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

// A map's values, a line for each entry of its first axis; or of its second, when turned.
static void ChronoEmit_byRows( ChronoWriter *w, const IrMap *m, bool turned )
{
    uint32_t rows    = m->counts[ turned ? 1 : 0 ];
    uint32_t columns = m->counts[ turned ? 0 : 1 ];
    if ( m->axisCount == 1 )                                     // one line of them
    {
        rows    = 1;
        columns = m->counts[0];
    }
    for ( uint32_t r = 0 ; r < rows ; r++ )
    {
        ChronoEmit_append( w, "\n    " );
        for ( uint32_t c = 0 ; c < columns ; c++ )
        {
            if ( c > 0 ) ChronoEmit_append( w, " " );
            ChronoEmit_number( w, m->values[ turned ? c * m->counts[1] + r : r * columns + c ] );
            ChronoEmit_append( w, "," );
        }
    }
}

// The engines' torque laws, inside the source's anonymous namespace.
static void ChronoEmit_engineLaws( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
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
        ChronoEmit_append( w, " };\n" );
        ChronoEmit_read( w, ir, names, &e->throttle, 1 );
        ChronoEmit_append( w, "    return Map_lookup( rows, %u, columns, %u, values, ", m->counts[0], m->counts[1] );
        ChronoEmit_append( w, e->speedFirst ? "spin, s->s%u );\n}\n" : "s->s%u, spin );\n}\n", e->throttle );
    }
}

// One of converter `i`'s curves, as a row of speed ratios and a row of values.
static void ChronoEmit_converterCurve( ChronoWriter *w, const IrModel *ir, uint32_t i, const char *curve, const char *unit, uint32_t map )
{
    const IrConverter *c = &ir->converters[i];
    const IrMap       *m = &ir->maps[ map ];
    ChronoEmit_append( w, "\n// %.*s's %s: the map %.*s, %s, over the speed ratio\n"
                          "const double Converter_%u_%s", (int)c->length, c->name, curve, (int)m->length, m->name, unit, i, curve );
    ChronoEmit_curve( w, m );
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
static void ChronoEmit_pidLoads( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_append( w, "\n%s", chronoTextPidLoad );
    for ( uint32_t i = 0 ; i < ir->controllerCount ; i++ )
    {
        const IrController     *c     = &ir->controllers[i];
        const IrControllerPort *ports = &ir->controllerInputs[ c->firstInput ];
        if ( !ChronoEmit_isContinuous( c ) ) continue;
        ChronoEmit_append( w, "\n// %.*s's error: its setpoint #%u less its input #%u\n"
                              "double Pid_%u_error( const Model *model, double t )\n"
                              "{\n", (int)c->length, c->name, ports[1].signal, ports[0].signal, i );
        const uint32_t signals[2] = { ports[1].signal, ports[0].signal };
        ChronoEmit_read( w, ir, names, signals, 2 );
        ChronoEmit_append( w, "    return s->s%u - s->s%u;\n"
                              "}\n", signals[0], signals[1] );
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
                          "%s"
                          "    bool changed = false;\n", ChronoEmit_hasJointLoad( ir ) ? "    Signals_evaluateLoads( model, t, &s );\n" : "" );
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
static void ChronoEmit_command( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const char *kind, uint32_t i, const char *name, uint32_t length, const char *port, uint32_t signal )
{
    ChronoEmit_append( w, "\n// %.*s.%s <- #%u\n"
                          "double %s_%u( const Model *model, double t )\n"
                          "{\n", (int)length, name, port, signal, kind, i );
    ChronoEmit_read( w, ir, names, &signal, 1 );
    ChronoEmit_append( w, "    return s->s%u;\n"
                          "}\n", signal );
}

// The brakes' and clutches' law and commands, inside the source's anonymous namespace.
static void ChronoEmit_frictionLaws( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    ChronoEmit_append( w, "\n%s", chronoTextStickSlip );
    if ( ir->brakeCount > 0 )  ChronoEmit_append( w, "\n%s", chronoTextBrake );
    if ( ir->clutchCount > 0 ) ChronoEmit_append( w, "\n%s", chronoTextClutch );
    if ( ChronoEmit_slippingGears( ir ) > 0 ) ChronoEmit_append( w, "\n%s", chronoTextGear );
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        ChronoEmit_command( w, ir, names, "Brake", i, ir->brakes[i].name, ir->brakes[i].length, "cmd", ir->brakes[i].cmd );
    }
    for ( uint32_t i = 0 ; i < ir->clutchCount ; i++ )
    {
        const IrClutch *c = &ir->clutches[i];
        ChronoEmit_command( w, ir, names, "Clutch", i, c->name, c->length, c->isLockup ? "lockup" : "cmd", c->cmd );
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
        ChronoEmit_append( w, " };  // of gear 1 on\n" );
        ChronoEmit_read( w, ir, names, &g->signal, 1 );
        ChronoEmit_append( w, "    return ratios[(int)s->s%u - 1];\n"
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
    return ir->engineCount > 0 || ir->converterCount > 0 || ChronoEmit_hasTires( ir ) || ChronoEmit_hasFriction( ir ) || ChronoEmit_hasForce( ir, IR_FORCE_BUSHING )
        || ChronoEmit_hasForce( ir, IR_FORCE_LOAD ) || ChronoEmit_hasShock( ir )
        || ChronoEmit_continuous( ir ) > 0;
}

// Do the parts that build() makes before the tires, or before the brakes, make it?
static bool ChronoEmit_madeLoads( const IrModel *ir, bool withBrakes )
{
    return ChronoEmit_hasForce( ir, IR_FORCE_BUSHING ) || ChronoEmit_hasForce( ir, IR_FORCE_LOAD ) || ChronoEmit_hasShock( ir ) || ir->engineCount > 0
        || ir->converterCount > 0 || ir->clutchCount > 0 || ChronoEmit_slippingGears( ir ) > 0 || ( withBrakes && ir->brakeCount > 0 );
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
                       ns, sources, ns, ns, ns, ns, ChronoEmit_sampled( ir ) > 0 ? "step( system, &model, h );       // not DoStepDynamics: the controllers' samples split it"
                       : ir->basicTireCount > 0 ? "step( system, &model, h );       // not DoStepDynamics: the tires work out their forces after each"
                                                : "system.DoStepDynamics( h );" );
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
    ChronoEmit_append( w, "#include \"chrono/physics/ChSystem.h\"\n" );
    if ( ir->basicTireCount > 0 ) ChronoEmit_append( w, "#include \"chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h\"\n" );
    ChronoEmit_append( w, "\n"
                          "namespace %s {\n"
                          "\n", ns );
    if ( ir->differentialCount > 0 ) ChronoEmit_append( w, "%s\n", chronoTextDifferential );
    if ( ChronoEmit_hasSampledPid( ir ) ) ChronoEmit_append( w, "%s\n", chronoTextPidState );
    ChronoEmit_append( w, "// The model's parts, by their names in %s. build() fills it.\n"
                          "struct Model\n"
                          "{",
                       sources );
    ChronoRegion region = ChronoEmit_region( w, true, "Bodies" );
    ChronoEmit_append( w, "\n    // Bodies. world is fixed.\n" );
    for ( uint32_t i = 0 ; i < ir->bodyCount ; i++ )
    {
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChBody> %s;\n", ChronoNames_body( names, i ) );
    }
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Kinematics: joints" );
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
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Force elements" );
    if ( ir->forceCount > 0 ) ChronoEmit_append( w, "\n    // Force elements: left body -> right.\n" );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ )
    {
        const IrForce *f = &ir->forces[i];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::%s> %s;  // %s, %.*s -> %.*s\n",
                           f->kind == IR_FORCE_TSDA && !f->hasDamperCurve ? "ChLinkTSDA" : "ChLoadCustomMultiple", ChronoNames_force( names, i ),
                           IrForceKind_name( f->kind ), (int)ir->bodies[ f->body1 ].length, ir->bodies[ f->body1 ].name,
                           (int)ir->bodies[ f->body2 ].length, ir->bodies[ f->body2 ].name );
    }
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Brakes" );
    if ( ir->brakeCount > 0 ) ChronoEmit_append( w, "\n    // Brakes: wheel -> carrier.\n" );
    for ( uint32_t i = 0 ; i < ir->brakeCount ; i++ )
    {
        const IrBrake *b = &ir->brakes[i];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // %.*s -> %.*s\n", ChronoNames_brake( names, i ),
                           (int)ir->bodies[ b->wheel ].length, ir->bodies[ b->wheel ].name,
                           (int)ir->bodies[ b->carrier ].length, ir->bodies[ b->carrier ].name );
    }
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Tires" );
    if ( ir->tireCount > 0 ) ChronoEmit_append( w, "\n    // Tires: a hidden belt, the sidewall that hangs it on its wheel, and its tread on the ground.\n" );
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        const IrTire *t      = &ir->tires[i];
        const IrBody *wheel  = &ir->bodies[ t->wheel ];
        const IrBody *ground = &ir->bodies[ ir->surfaces[ t->surface ].body ];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::ChBody> %s;\n"
                              "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // %.*s -> the belt\n"
                              "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // the belt -> %.*s\n", ChronoNames_belt( names, i ),
                           ChronoNames_sidewall( names, i ), (int)wheel->length, wheel->name, ChronoNames_tread( names, i ), (int)ground->length, ground->name );
    }
    if ( ir->basicTireCount > 0 ) ChronoEmit_append( w, "\n    // %sires: Chrono's TMeasy tire, and the load that it puts on its wheel and the ground.\n", ir->tireCount > 0 ? "Basic t" : "T" );
    for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ )
    {
        const IrBasicTire *t      = &ir->basicTires[i];
        const IrBody      *wheel  = &ir->bodies[ t->wheel ];
        const IrBody      *ground = &ir->bodies[ ir->surfaces[ t->surface ].body ];
        ChronoEmit_append( w, "    std::shared_ptr<chrono::vehicle::ChTMeasyTire> %s;\n"
                              "    std::shared_ptr<chrono::ChLoadCustomMultiple> %s;  // %.*s -> %.*s\n", ChronoNames_basicTire( names, i ),
                           ChronoNames_basicLoad( names, i ), (int)wheel->length, wheel->name, (int)ground->length, ground->name );
    }
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Powertrain" );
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
    ChronoEmit_endRegion( w, &region );
    if ( loads ) ChronoEmit_append( w, "\n    // What holds the generated loads.\n    std::shared_ptr<chrono::ChLoadContainer> %s;\n", names->members[ names->loads ] );

    region = ChronoEmit_region( w, true, "Controllers" );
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
    ChronoEmit_endRegion( w, &region );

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
                          "// bodies, joints%s%s. Its drivers read `model` as the system runs.\n"
                          "void build( chrono::ChSystem &system, Model *model );\n"
                          "\n"
                          "// The reference solver settings (U14, U23): HHT with light numerical damping,\n"
                          "// and a direct sparse solver. Optional, and numerics only (D35, D102).\n"
                          "%s"
                          "void configureSolver( chrono::ChSystem &system );\n"
                          "\n"
                          "// How often that solver has looked for an order to eliminate the matrix in, once if\n"
                          "// all goes well, and how often it has had to fall back on SparseQR, which is slow\n"
                          "// but copes with redundant joints (U36). Zeros if the system has another solver.\n"
                          "struct SolverCounts\n"
                          "{\n"
                          "    long long orders = 0, fallbacks = 0;\n"
                          "};\n"
                          "SolverCounts solverCounts( chrono::ChSystem &system );\n"
                          "\n"
                          "// The starting state's accelerations. Call it once, after build() and any\n"
                          "// change to the starting position, before the first step: HHT reads them,\n"
                          "// and left at zero the whole run lags by half a step (U21).\n"
                          "void start( chrono::ChSystem &system );\n", ir->brakeCount > 0 && ir->rotorCount > 0 ? ", force elements, driveline and brakes" : ir->rotorCount > 0 ? ", force elements and driveline"
                       : ir->brakeCount > 0 ? ", force elements and brakes" : " and force elements", ChronoEmit_hasTires( ir ) ? ", then the tires" : "",
                       ChronoEmit_hasFriction( ir ) ? "// Settings of your own must refresh the Jacobian at every iteration, as these do,\n"
                                                      "// or a brake or clutch may fail to converge as it starts to slip (U27).\n"
                     : ir->tireCount > 0 ? "// Settings of your own must refresh the Jacobian at every iteration, as these do,\n"
                                           "// or a tire may fail to converge as it starts to slide (U30).\n"
                     : ChronoEmit_continuous( ir ) > 0 ? "// Settings of your own must refresh the Jacobian at every iteration, as these do,\n"
                                                         "// or a continuous pid may fail to converge as it reaches its limit (U29).\n"
                     : ChronoEmit_hasCurvedSpring( ir ) ? "// Settings of your own must refresh the Jacobian at every iteration, as these do,\n"
                                                          "// or a step may fail to converge as a curved spring stiffens (U32).\n" : "" );
    if ( ir->tireCount > 0 )
    {
        ChronoEmit_append( w, "\n"
                              "// Put each tire's belt where it rests on its wheel%s. Call it after any change to the\n"
                              "// starting position%s, and before start().\n"
                              "void placeTires( Model *model );\n",
                           ir->basicTireCount > 0 ? ", and work out the basic tires' forces" : "", ir->basicTireCount > 0 ? " or speeds" : "" );
    }
    if ( ir->basicTireCount > 0 && ir->tireCount == 0 )
    {
        ChronoEmit_append( w, "\n"
                              "// Work out the tires' forces where the wheels stand. Call it after any change to the\n"
                              "// starting position or speeds, and before start().\n"
                              "void placeTires( Model *model );\n" );
    }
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
    else if ( ir->basicTireCount > 0 )
    {
        ChronoEmit_append( w, "\n"
                              "// Advance the system by h, instead of DoStepDynamics, and work out the tires' forces\n"
                              "// where it ends. The next step holds them (U38).\n"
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
            bool        xy   = kind != IR_JOINT_PLANAR;
            bool        z    = kind != IR_JOINT_PRISMATIC;
            bool        rxy  = kind != IR_JOINT_SPHERICAL;
            bool        rz   = kind == IR_JOINT_LOCK || kind == IR_JOINT_PRISMATIC;
            ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChLinkMateGeneric>( %s, %s, %s, %s, %s, %s );\n"
                                  "    model->%s->Initialize( model->%s, model->%s, ",
                               member, xy ? "true" : "false", xy ? "true" : "false", z ? "true" : "false", rxy ? "true" : "false", rxy ? "true" : "false", rz ? "true" : "false",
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

static void ChronoEmit_appliedLoad( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    const IrForce *f      = &ir->forces[i];
    const char    *member = ChronoNames_force( names, i );
    ChronoEmit_append( w, "\n    // %.*s: load, %.*s -> %.*s\n    model->%s = chrono_types::make_shared<AppliedLoad>( model, model->%s, model->%s, ",
                       (int)f->length, f->name, (int)ir->bodies[ f->body1 ].length, ir->bodies[ f->body1 ].name,
                       (int)ir->bodies[ f->body2 ].length, ir->bodies[ f->body2 ].name, member,
                       ChronoNames_body( names, f->body1 ), ChronoNames_body( names, f->body2 ) );
    ChronoEmit_vector( w, f->p1 );
    ChronoEmit_append( w, ", Load_%u );\n    model->%s->Add( model->%s );\n", i, names->members[ names->loads ], member );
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
    if ( f->kind == IR_FORCE_LOAD )
    {
        ChronoEmit_appliedLoad( w, ir, names, i );
        return;
    }

    ChronoEmit_append( w, "\n    // %.*s: %s from p1 on %.*s to p2 on %.*s\n", (int)f->length, f->name, IrForceKind_name( f->kind ),
                       (int)ir->bodies[ f->body1 ].length, ir->bodies[ f->body1 ].name,
                       (int)ir->bodies[ f->body2 ].length, ir->bodies[ f->body2 ].name );
    if ( f->hasDamperCurve )
    {
        ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ShockLoad>( model->%s, model->%s, ", member, ChronoNames_body( names, f->body1 ),
                           ChronoNames_body( names, f->body2 ) );
        ChronoEmit_vector( w, f->p1 );
        ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, f->p2 );
        if ( f->hasCurve || f->rate != 0 ) ChronoEmit_append( w, ", Spring_%u", i );
        else                               ChronoEmit_append( w, ", nullptr" );
        ChronoEmit_append( w, ", Shock_%u );\n    model->%s->Add( model->%s );\n", i, names->members[ names->loads ], member );
        return;
    }
    ChronoEmit_append( w, "    model->%s = chrono_types::make_shared<ChLinkTSDA>();\n"
                          "    model->%s->Initialize( model->%s, model->%s, false, ",
                       member, member, ChronoNames_body( names, f->body1 ), ChronoNames_body( names, f->body2 ) );
    ChronoEmit_vector( w, f->p1 );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, f->p2 );
    if ( f->hasCurve )
    {
        ChronoEmit_append( w, " );\n    model->%s->RegisterForceFunctor( chrono_types::make_shared<CurvedSpring>( Spring_%u, ", member, i );
        ChronoEmit_number( w, f->damping );
        ChronoEmit_append( w, " /* N s/m */ ) );\n" );
    }
    else
    {
        ChronoEmit_append( w, " );\n    model->%s->SetRestLength( ", member );
        ChronoEmit_number( w, f->free );
        ChronoEmit_append( w, " );  // m\n    model->%s->SetSpringCoefficient( ", member );
        ChronoEmit_number( w, f->rate );
        ChronoEmit_append( w, " );  // N/m\n    model->%s->SetDampingCoefficient( ", member );
        ChronoEmit_number( w, f->damping );
        ChronoEmit_append( w, " );  // N s/m\n" );
    }
    ChronoEmit_append( w, "    model->%s->IsStiff( true );  // its Jacobians reach HHT's Newton steps\n"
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
    if ( !ChronoEmit_hasForce( ir, IR_FORCE_BUSHING ) && !ChronoEmit_hasForce( ir, IR_FORCE_LOAD ) && !ChronoEmit_hasShock( ir ) ) ChronoEmit_loads( w, names );   // else it's made already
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
    if ( !ChronoEmit_madeLoads( ir, false ) ) ChronoEmit_loads( w, names );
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

// One tire, in build(): its belt, then its two loads (U30).
static void ChronoEmit_tire( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    const IrTire    *t       = &ir->tires[i];
    const IrSurface *s       = &ir->surfaces[ t->surface ];
    const IrBody    *wheel   = &ir->bodies[ t->wheel ];
    const IrBody    *ground  = &ir->bodies[ s->body ];
    const char      *belt    = ChronoNames_belt( names, i );
    const char      *loads   = names->members[ names->loads ];
    double           spins[3] = { t->beltTurn, t->beltSpin, t->beltTurn };
    double           center[3];
    double           point[3];
    IrFrame          frame;
    double           size    = 0;
    for ( uint32_t k = 0 ; k < 3 ; k++ )                         // each body's frame is the root's, at its cg
    {
        center[k]        = t->center[k] - wheel->cg[k];
        point[k]         = s->point[k] - ground->cg[k];
        frame.axis[1][k] = t->axis[k];
        frame.axis[0][k] = t->axis[ ( k + 1 ) % 3 ] * s->normal[ ( k + 2 ) % 3 ] - t->axis[ ( k + 2 ) % 3 ] * s->normal[ ( k + 1 ) % 3 ];
        size            += frame.axis[0][k] * frame.axis[0][k];
    }
    for ( uint32_t k = 0 ; k < 3 ; k++ ) frame.axis[0][k] /= sqrt( size );
    for ( uint32_t k = 0 ; k < 3 ; k++ )
    {
        frame.axis[2][k] = frame.axis[0][ ( k + 1 ) % 3 ] * frame.axis[1][ ( k + 2 ) % 3 ] - frame.axis[0][ ( k + 2 ) % 3 ] * frame.axis[1][ ( k + 1 ) % 3 ];
    }

    ChronoEmit_append( w, "\n    // %.*s: tire, %.*s -> %.*s. Its belt, whose y is the spin axis; then its sidewall and tread\n"
                          "    model->%s = chrono_types::make_shared<ChBody>();\n    model->%s->SetName( ", (int)t->length, t->name,
                       (int)wheel->length, wheel->name, (int)ground->length, ground->name, belt, belt );
    ChronoEmit_string( w, belt, (uint32_t)strlen( belt ), "" );
    ChronoEmit_append( w, " );\n    model->%s->SetMass( ", belt );
    ChronoEmit_number( w, t->beltMass );
    ChronoEmit_append( w, " );\n    model->%s->SetInertiaXX( ", belt );
    ChronoEmit_vector( w, spins );
    ChronoEmit_append( w, " );\n    model->%s->SetPos( ", belt );
    ChronoEmit_vector( w, t->center );
    ChronoEmit_append( w, " );\n    model->%s->SetRot( ChMatrix33d( ", belt );
    for ( uint32_t k = 0 ; k < 3 ; k++ )
    {
        if ( k > 0 ) ChronoEmit_append( w, ", " );
        ChronoEmit_vector( w, frame.axis[k] );
    }
    ChronoEmit_append( w, " ) );\n    system.AddBody( model->%s );\n    TireParts tire%u = { model->%s, model->%s, model->%s,\n        ", belt, i,
                       ChronoNames_body( names, t->wheel ), belt, ChronoNames_body( names, s->body ) );
    ChronoEmit_vector( w, center );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, t->axis );
    ChronoEmit_append( w, ",  // its center and axis on the wheel\n        " );
    ChronoEmit_vector( w, point );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, s->normal );
    if ( ChronoEmit_uneven( ir ) )
    {
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, t->radius );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, t->width );
        if ( s->hasMap ) ChronoEmit_append( w, ", &Ground_%u", t->surface );
        else             ChronoEmit_append( w, ", nullptr" );
    }
    if ( t->hasInsert )                  ChronoEmit_append( w, ", Tire_%u_insert", i );
    else if ( ChronoEmit_hasInsert( ir ) ) ChronoEmit_append( w, ", nullptr" );
    ChronoEmit_append( w, " };  // the ground%s\n    model->%s = chrono_types::make_shared<SidewallLoad>( tire%u", s->hasMap ? "" : "'s plane",
                       ChronoNames_sidewall( names, i ), i );
    static const char *const units[4]  = { "N/m", "N m/rad", "N s/m", "N m s/rad" };
    const double *const      values[4] = { t->spring, t->spring + 3, t->damper, t->damper + 3 };
    for ( uint32_t k = 0 ; k < 4 ; k++ )
    {
        ChronoEmit_append( w, ",\n        " );
        ChronoEmit_vector( w, values[k] );
        ChronoEmit_append( w, " /* %s */", units[k] );
    }
    ChronoEmit_append( w, " );\n    TirePatch patch%u = { { ", i );
    ChronoEmit_number( w, t->radius );
    ChronoEmit_append( w, ", " );
    ChronoEmit_number( w, t->width );
    if ( t->hasProfile ) ChronoEmit_append( w, ", %u, Tire_%u_profile[0], Tire_%u_profile[1] }, ", ir->maps[ t->profile ].counts[0], i, i );
    else                 ChronoEmit_append( w, ", 0, nullptr, nullptr }, " );
    ChronoEmit_number( w, t->pressure );
    ChronoEmit_append( w, " /* Pa */, { " );
    ChronoEmit_number( w, t->shear[0] );
    ChronoEmit_append( w, ", " );
    ChronoEmit_number( w, t->shear[1] );
    ChronoEmit_append( w, " } /* N/m3 */, " );
    ChronoEmit_number( w, s->mu * t->muScale );
    ChronoEmit_append( w, " };  // its shape: radius, width and profile; pressure; bristles; friction\n"
                          "    model->%s = chrono_types::make_shared<TreadLoad>( tire%u, patch%u, ", ChronoNames_tread( names, i ), i, i );
    ChronoEmit_string( w, t->name, t->length, "" );
    ChronoEmit_append( w, " );\n    model->%s->Add( model->%s );\n    model->%s->Add( model->%s );\n", loads, ChronoNames_sidewall( names, i ), loads,
                       ChronoNames_tread( names, i ) );
}

// One basic tire, in build(): Chrono's tire, then its load (U38).
static void ChronoEmit_basicTire( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, uint32_t i )
{
    const IrBasicTire *t      = &ir->basicTires[i];
    const IrSurface   *s      = &ir->surfaces[ t->surface ];
    const IrBody      *wheel  = &ir->bodies[ t->wheel ];
    const IrBody      *ground = &ir->bodies[ s->body ];
    double             center[3];
    double             point[3];
    for ( uint32_t k = 0 ; k < 3 ; k++ )                         // each body's frame is the root's, at its cg
    {
        center[k] = t->center[k] - wheel->cg[k];
        point[k]  = s->point[k] - ground->cg[k];
    }

    ChronoEmit_append( w, "\n    // %.*s: tire, %.*s -> %.*s: radius and width; mass and inertias; rated load, stiffness and damping; drag;\n"
                          "    // forward and then sideways: stiffness, peak, sliding, and the slips where those two come; and its trail\n"
                          "    TireNumbers numbers%u = { ", (int)t->length, t->name, (int)wheel->length, wheel->name, (int)ground->length, ground->name, i );
    const double      values[9] = { t->radius, t->width, t->mass, t->turn, t->spin, t->ratedLoad, t->stiffness, t->damping, t->rollingResistance };
    const char *const after[9]  = { ", ", ",\n        ", ", ", ", ", ",\n        ", " /* N */, ", " /* N/m */, ", " /* N s/m */, ", ",\n        { " };
    for ( uint32_t k = 0 ; k < 9 ; k++ )
    {
        ChronoEmit_number( w, values[k] );
        ChronoEmit_append( w, "%s", after[k] );
    }
    for ( uint32_t k = 0 ; k < 12 ; k++ )
    {
        const IrSlipCurve  *c         = k < 5 ? &t->forward : &t->side;
        const double *const pairs[12] = { c->stiffness, c->peak, c->sliding, c->peakSlip, c->slidingSlip, c->stiffness, c->peak, c->sliding, c->peakSlip,
                                          c->slidingSlip, t->trail, t->trailSlip };
        ChronoEmit_append( w, "{ " );
        ChronoEmit_number( w, pairs[k][0] );
        ChronoEmit_append( w, ", " );
        ChronoEmit_number( w, pairs[k][1] );
        ChronoEmit_append( w, "%s", k == 4 ? " } },\n        { " : k == 9 ? " } },\n        " : k == 11 ? " } };\n" : " }, " );
    }
    ChronoEmit_append( w, "    auto tmeasy%u = chrono_types::make_shared<BasicTire>( ", i );
    ChronoEmit_string( w, t->name, t->length, "" );
    ChronoEmit_append( w, ", numbers%u );\n    model->%s = tmeasy%u;\n    model->%s = chrono_types::make_shared<BasicTireLoad>( tmeasy%u, model->%s, model->%s,\n        ",
                       i, ChronoNames_basicTire( names, i ), i, ChronoNames_basicLoad( names, i ), i, ChronoNames_body( names, t->wheel ), ChronoNames_body( names, s->body ) );
    ChronoEmit_vector( w, center );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, t->axis );
    ChronoEmit_append( w, ",  // its center and axis on the wheel\n        " );
    ChronoEmit_vector( w, point );
    ChronoEmit_append( w, ", " );
    ChronoEmit_vector( w, s->normal );
    if ( ChronoEmit_basicUneven( ir ) )
    {
        if ( s->hasMap ) ChronoEmit_append( w, ", &Ground_%u", t->surface );
        else             ChronoEmit_append( w, ", nullptr" );
    }
    ChronoEmit_append( w, ", " );
    ChronoEmit_number( w, s->mu );
    ChronoEmit_append( w, " );  // the ground%s, and its mu\n    model->%s->Add( model->%s );\n", s->hasMap ? "" : "'s plane", names->members[ names->loads ],
                       ChronoNames_basicLoad( names, i ) );
}

// The heights of the uneven surface `i`, by x and then y whichever its map has first.
static void ChronoEmit_terrain( ChronoWriter *w, const IrModel *ir, uint32_t i )
{
    const IrSurface *s    = &ir->surfaces[i];
    const IrBody    *body = &ir->bodies[ s->body ];
    const IrMap     *m    = &ir->maps[ s->map ];
    uint32_t         x    = s->yFirst ? 1 : 0;
    uint32_t         y    = 1 - x;
    double           origin[3];
    for ( uint32_t k = 0 ; k < 3 ; k++ ) origin[k] = s->point[k] - body->cg[k];

    ChronoEmit_append( w, "\n// %.*s's surface: the map %.*s, its z over x and y, m\nconst double Ground_%u_x[] = { ", (int)body->length, body->name,
                       (int)m->length, m->name, i );
    ChronoEmit_numbers( w, m->grids[x], m->counts[x], 8 );
    ChronoEmit_append( w, " };\nconst double Ground_%u_y[] = { ", i );
    ChronoEmit_numbers( w, m->grids[y], m->counts[y], 8 );
    ChronoEmit_append( w, " };\nconst double Ground_%u_z[] =\n{", i );
    ChronoEmit_byRows( w, m, s->yFirst );
    ChronoEmit_append( w, "\n};\nconst Terrain Ground_%u = { Ground_%u_x, Ground_%u_y, Ground_%u_z, %u, %u, ", i, i, i, i, m->counts[x], m->counts[y] );
    ChronoEmit_vector( w, origin );
    ChronoEmit_append( w, ", %s };\n", s->normal[2] > 0 ? "1" : "-1" );
}

// A tire's text. A line that starts with @ and letters is only for some models: F for
// flat ground alone, U where some is uneven, I with an insert and N without one.
static void ChronoEmit_tireText( ChronoWriter *w, const char *text, bool uneven, bool insert )
{
    ChronoEmit_append( w, "\n" );
    for ( const char *line = text ; *line != '\0' ; )
    {
        const char *end   = strchr( line, '\n' ) + 1;
        bool        keeps = true;
        if ( *line == '@' )
        {
            for ( line++ ; *line == 'F' || *line == 'U' || *line == 'I' || *line == 'N' ; line++ )
            {
                keeps = keeps && ( *line == 'F' ? !uneven : *line == 'U' ? uneven : *line == 'I' ? insert : !insert );
            }
        }
        if ( keeps ) ChronoEmit_append( w, "%.*s", (int)( end - line ), line );
        line = end;
    }
}

// The tires' laws and profiles and the uneven ground, inside the source's anonymous namespace.
static void ChronoEmit_tireLaws( ChronoWriter *w, const IrModel *ir )
{
    bool uneven = ChronoEmit_uneven( ir );
    bool insert = ChronoEmit_hasInsert( ir );
    bool ground = uneven || ChronoEmit_basicUneven( ir );
    if ( ir->tireCount == 0 )
    {
        ChronoRegion basic = ChronoEmit_region( w, false, "Tires", "// The tire is Chrono::Vehicle's own, TMeasy. What is here gives it the .ombd's\n"
                                                                   "// numbers, tells it where its wheel is, and puts its force on the bodies.\n" );
        if ( ground ) ChronoEmit_append( w, "\n%s", chronoTextTerrain );
        ChronoEmit_tireText( w, chronoTextBasicTire, ground, false );
        for ( uint32_t i = 0 ; i < ir->surfaceCount ; i++ )
        {
            if ( ir->surfaces[i].hasMap ) ChronoEmit_terrain( w, ir, i );
        }
        ChronoEmit_endRegion( w, &basic );
        return;
    }
    ChronoRegion tire = ChronoEmit_region( w, false, "Tire model", "// OMBD's own tire (D86), and not one of Chrono's: a belt hung on the wheel by its\n"
                                                                   "// sidewall, and a tread of bristles that grip the ground. Its slip curves come out of\n"
                                                                   "// those parts, and it holds a parked vehicle on a slope. To Chrono it is one body\n"
                                                                   "// and two loads for each wheel. build() makes them.\n" );
    ChronoRegion part = ChronoEmit_region( w, false, "Tire model: uneven ground" );
    if ( ground ) ChronoEmit_append( w, "\n%s", chronoTextTerrain );
    ChronoEmit_endRegion( w, &part );
    part = ChronoEmit_region( w, false, "Tire model: the contact patch" );
    ChronoEmit_tireText( w, chronoTextTirePlace, uneven, insert );
    ChronoEmit_tireText( w, chronoTextTirePatch, uneven, insert );
    ChronoEmit_endRegion( w, &part );
    part = ChronoEmit_region( w, false, "Tire model: the sidewall" );
    ChronoEmit_tireText( w, chronoTextSidewall, uneven, insert );
    ChronoEmit_endRegion( w, &part );
    part = ChronoEmit_region( w, false, "Tire model: the tread" );
    ChronoEmit_tireText( w, chronoTextTread, uneven, insert );
    ChronoEmit_endRegion( w, &part );
    part = ChronoEmit_region( w, false, "Tire model: ground and tread data" );
    for ( uint32_t i = 0 ; i < ir->surfaceCount ; i++ )
    {
        if ( ir->surfaces[i].hasMap ) ChronoEmit_terrain( w, ir, i );
    }
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ )
    {
        const IrTire *t = &ir->tires[i];
        if ( !t->hasProfile ) continue;
        const IrMap *m = &ir->maps[ t->profile ];
        ChronoEmit_append( w, "\n// %.*s's profile: the map %.*s, m, from the offset to the drop in radius\nconst double Tire_%u_profile", (int)t->length,
                           t->name, (int)m->length, m->name, i );
        ChronoEmit_curve( w, m );
    }
    ChronoEmit_endRegion( w, &part );
    ChronoEmit_endRegion( w, &tire );
    if ( ir->basicTireCount == 0 ) return;
    part = ChronoEmit_region( w, false, "Basic tires", "// These wheels have Chrono::Vehicle's own tire, TMeasy. What is here gives it the .ombd's\n"
                                                       "// numbers, tells it where its wheel is, and puts its force on the bodies.\n" );
    ChronoEmit_tireText( w, chronoTextBasicTire, ChronoEmit_basicUneven( ir ), false );
    ChronoEmit_endRegion( w, &part );
}

// The continuous pids' integrals, in build().
static void ChronoEmit_integrals( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    const char *loads = names->members[ names->loads ];
    if ( !ChronoEmit_madeLoads( ir, true ) && !ChronoEmit_hasTires( ir ) ) ChronoEmit_loads( w, names );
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

// step(), which stops at each controller's samples, and brings the basic tires' forces up to date.
static void ChronoEmit_step( ChronoWriter *w, const IrModel *ir, const ChronoNames *names )
{
    bool friction = ChronoEmit_hasFriction( ir );
    bool motion   = ChronoEmit_motionDriver( ir ) != NULL;
    bool loads    = ChronoEmit_hasJointLoad( ir );
    bool basic    = ir->basicTireCount > 0;
    if ( basic )
    {
        ChronoEmit_append( w, "\n%s", chronoTextStepTires );
        for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ ) ChronoEmit_append( w, "    static_cast<BasicTireLoad &>( *model->%s ).find( h );\n", ChronoNames_basicLoad( names, i ) );
        ChronoEmit_append( w, "}\n" );
    }
    if ( ChronoEmit_sampled( ir ) == 0 )
    {
        ChronoEmit_append( w, "\nvoid step( ChSystem &system, Model *model, double h )\n{\n    advance( system, model, h );\n}\n" );
        return;
    }
    const char *next = basic ? "advance( system, model, next - t )" : "system.DoStepDynamics( next - t )";
    const char *last = basic ? "advance( system, model, end - t )" : "system.DoStepDynamics( end - t )";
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
                          "        %s;\n"
                          "        t = system.GetChTime();\n"
                          "    }\n"
                          "    %s;\n"
                          "}\n",
                       motion   ? "        Controllers_sample( model, t );      // a driven position or speed may jump: as at the start, no new accelerations\n"
                     : loads    ? friction ? "        if ( Controllers_sample( model, t ) )\n"
                                             "        {\n"
                                             "            restart( system, model );\n"
                                             "            findReactions( system );\n"
                                             "        }\n"
                                           : "        if ( Controllers_sample( model, t ) )\n"
                                             "        {\n"
                                             "            restart( system );\n"
                                             "            findReactions( system );\n"
                                             "        }\n"
                     : friction ? "        if ( Controllers_sample( model, t ) ) restart( system, model );\n"
                                : "        if ( Controllers_sample( model, t ) ) restart( system );\n", next, last );
}

// Which parts of the model are Chrono's own, and which are generated, as a comment.
static void ChronoEmit_provenance( ChronoWriter *w, const IrModel *ir )
{
    bool springs = false;
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ ) springs = springs || ( ir->forces[i].kind == IR_FORCE_TSDA && !ir->forces[i].hasDamperCurve );
    ChronoEmit_append( w, "// Chrono's own parts do this much of the model:\n"
                          "//   the bodies%s, and the time stepping (HHT)\n", ir->jointCount > 0 ? " and joints" : "" );
    if ( springs )                                    ChronoEmit_append( w, "//   the springs and dampers (ChLinkTSDA)\n" );
    if ( ir->rotorCount > 0 )                         ChronoEmit_append( w, "//   the shafts (ChShaft)\n" );
    if ( ir->gearCount > ChronoEmit_slippingGears( ir ) ) ChronoEmit_append( w, "//   the fixed gears (ChShaftsGearbox)\n" );
    if ( ir->differentialCount > 0 )                  ChronoEmit_append( w, "//   the differentials' gears (ChShaftsPlanetary)\n" );
    if ( ir->basicTireCount > 0 )                     ChronoEmit_append( w, "//   the %stires (ChTMeasyTire), given their numbers and their wheels' places here (U38)\n", ir->tireCount > 0 ? "basic " : "" );
    ChronoEmit_append( w, "// The rest is generated below%s:\n", ChronoEmit_hasLoads( ir ) ? ". Chrono sees the forces among it as loads (ChLoad)" : "" );
    if ( ir->tireCount > 0 )                          ChronoEmit_append( w, "//   the tires: Chrono::Vehicle has tires, but none with OMBD's law (U30)\n" );
    if ( ChronoEmit_hasForce( ir, IR_FORCE_BUSHING ) ) ChronoEmit_append( w, "//   the bushings: Chrono's puts a moment on the model that nothing reacts (U24)\n" );
    if ( ChronoEmit_hasShock( ir ) )                  ChronoEmit_append( w, "//   the shocks on measured curves: Newton's method never settles on them in a ChLinkTSDA (U34)\n" );
    if ( ChronoEmit_hasForce( ir, IR_FORCE_LOAD ) )   ChronoEmit_append( w, "//   the applied loads, which follow signals (U32)\n" );
    if ( ir->engineCount > 0 )                        ChronoEmit_append( w, "//   the engine: its torque is a map over throttle and speed (U23)\n" );
    if ( ir->converterCount > 0 )                     ChronoEmit_append( w, "//   the torque converter: Chrono's has no curve for coasting (U26)\n" );
    if ( ChronoEmit_hasFriction( ir ) )               ChronoEmit_append( w, "//   the friction in brakes, clutches and shifting: Chrono's clutch never slips under this solver (U27)%s\n",
                                                                          ChronoEmit_slippingGears( ir ) > 0 ? ",\n//     and its gearbox keeps the old speeds through a change of gear (U28)" : "" );
    if ( ir->controllerCount > 0 )                    ChronoEmit_append( w, "//   the controllers (U28, U29)\n" );
    ChronoEmit_append( w, "//   the solver: Chrono's SparseQR gives the same answers, far more slowly (U36)\n" );
}

static void ChronoEmit_source( ChronoWriter *w, const IrModel *ir, const ChronoNames *names, const char *sources )
{
    const char *ns      = names->space;
    bool        applied = ChronoEmit_hasForce( ir, IR_FORCE_LOAD );
    bool        curved  = ChronoEmit_hasCurvedSpring( ir );
    bool        shocks  = ChronoEmit_hasShock( ir );
    bool        springs = false;                                 // that are curves, in a ChLinkTSDA
    bool        graph   = applied || ir->driverCount > 0 || ir->outputCount > 0 || ir->engineCount > 0 || ChronoEmit_hasFriction( ir ) || ir->controllerCount > 0;
    bool        lists   = ChronoEmit_sampled( ir ) > 0 && ChronoEmit_hasFriction( ir );   // of the friction devices
    bool        dofs    = ChronoEmit_hasDofSignal( ir );
    bool        mounts  = ChronoEmit_hasForce( ir, IR_FORCE_BUSHING );
    bool        tires   = ir->tireCount > 0;
    bool        anyTire = ChronoEmit_hasTires( ir );
    uint32_t    columns = ChronoEmit_outputColumns( ir );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ ) springs = springs || ( ir->forces[i].hasCurve && !ir->forces[i].hasDamperCurve );

    ChronoEmit_append( w, "// %s_chrono.cpp -- %s on Chrono: the engine layer, written by `ombdc --backend chrono`\n"
                          "// (Unreal.md U22). Don't edit it.\n"
                          "//\n"
                          "// It depends on Chrono alone; %s_chrono.h says how to use it.\n"
                          "//\n", ns, sources, ns );
    ChronoEmit_provenance( w, ir );
    ChronoEmit_append( w, "\n"
                          "#include \"%s_chrono.h\"\n"
                          "\n"
                          "#include <algorithm>\n"
                          "#include <limits.h>\n"
                          "#include <math.h>\n"
                          "%s"
                          "#include <vector>\n"
                          "\n",
                       ns, ChronoEmit_hasChecked( ir ) || ChronoEmit_hasController( ir, IR_CONTROLLER_FSM ) || anyTire ? "#include <stdexcept>\n#include <string>\n"
                                            : ir->differentialCount > 0 ? "#include <string>\n" : "" );
    if ( ir->driverCount > 0 ) ChronoEmit_append( w, "#include \"chrono/functions/ChFunctionLambda.h\"\n" );
    ChronoEmit_append( w, "#include \"chrono/solver/ChDirectSolverLS.h\"\n"
                          "#include \"chrono/timestepper/ChTimestepperHHT.h\"\n"
                          "%s"
                          "\n"
                          "using namespace chrono;\n"
                          "\n"
                          "namespace %s {\n", ir->basicTireCount > 0 ? "#include \"chrono_vehicle/terrain/FlatTerrain.h\"\n#include \"chrono_vehicle/wheeled_vehicle/ChWheel.h\"\n" : "", ns );

    if ( graph || mounts || curved || anyTire || ir->differentialCount > 0 || ir->converterCount > 0 )
    {
        ChronoEmit_append( w, "\nnamespace {\n" );
        ChronoRegion region = ChronoEmit_region( w, false, "Kinematics: reading joints" );
        if ( dofs ) ChronoEmit_append( w, "\n%s\n%s", chronoTextLevel, chronoTextDof );
        if ( ChronoEmit_hasJointLoad( ir ) ) ChronoEmit_append( w, "\n%s", chronoTextJointLoad );
        ChronoEmit_endRegion( w, &region );
        if ( anyTire ) ChronoEmit_tireLaws( w, ir );               // before the signals, which may read them
        region = ChronoEmit_region( w, false, "Curves and controller settings" );
        if ( graph ) ChronoEmit_fsmOutputs( w, ir );
        if ( graph ) ChronoEmit_pidGains( w, ir );
        ChronoEmit_curves( w, ir );
        ChronoEmit_endRegion( w, &region );
        region = ChronoEmit_region( w, false, ir->driverCount > 0 ? "Signals and joint drivers" : "Signals" );
        if ( graph ) ChronoEmit_signals( w, ir, names );
        ChronoEmit_endRegion( w, &region );
        region = ChronoEmit_region( w, false, "Force elements" );
        if ( springs ) ChronoEmit_append( w, "\n%s", chronoTextCurvedSpring );
        if ( applied ) ChronoEmit_appliedLoads( w, ir, names );
        if ( mounts ) ChronoEmit_append( w, "\n%s", chronoTextBushing );
        ChronoEmit_endRegion( w, &region );
        ChronoRegion power = ChronoEmit_region( w, false, "Powertrain and brakes" );
        region = ChronoEmit_region( w, false, "Powertrain: differentials" );
        if ( ir->differentialCount > 0 ) ChronoEmit_append( w, "\n%s", chronoTextDifferentialBuild );
        ChronoEmit_endRegion( w, &region );
        region = ChronoEmit_region( w, false, ir->engineCount == 0 ? "Powertrain: torque converter" : ir->converterCount == 0 ? "Powertrain: engine"
                                                                                                                                  : "Powertrain: engine and torque converter" );
        if ( ( ir->engineCount > 0 || ir->converterCount > 0 ) && !ChronoEmit_hasMapSignal( ir ) ) ChronoEmit_append( w, "\n%s", chronoTextMap );
        if ( ir->engineCount > 0 ) ChronoEmit_engineLaws( w, ir, names );
        if ( ir->converterCount > 0 ) ChronoEmit_converterLaws( w, ir );
        ChronoEmit_endRegion( w, &region );
        region = ChronoEmit_region( w, false, "Powertrain: brakes, clutches and shifting" );
        if ( ChronoEmit_hasFriction( ir ) ) ChronoEmit_frictionLaws( w, ir, names );
        if ( lists ) ChronoEmit_frictions( w, ir, names );
        ChronoEmit_endRegion( w, &region );
        ChronoEmit_endRegion( w, &power );
        region = ChronoEmit_region( w, false, "Controllers" );
        if ( ChronoEmit_continuous( ir ) > 0 ) ChronoEmit_pidLoads( w, ir, names );
        if ( ChronoEmit_sampled( ir ) > 0 ) ChronoEmit_controllers( w, ir, names );
        ChronoEmit_endRegion( w, &region );
        ChronoEmit_append( w, "\n}  // namespace\n" );
    }

    ChronoRegion region = ChronoEmit_region( w, false, "Outputs" );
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
                              "    Signals_evaluate( model, t, &s );\n"
                              "%s", ChronoEmit_hasJointLoad( ir ) ? "    Signals_evaluateLoads( model, t, &s );\n" : "" );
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
    ChronoEmit_endRegion( w, &region );

    ChronoRegion build = ChronoEmit_region( w, false, "The model: build()" );
    ChronoEmit_append( w, "\nvoid build( ChSystem &system, Model *model )\n"
                          "{\n"
                          "    system.SetGravitationalAcceleration( " );
    ChronoEmit_vector( w, ir->gravity );
    ChronoEmit_append( w, " );\n" );
    region = ChronoEmit_region( w, true, "Bodies" );
    ChronoEmit_append( w, "\n"
                          "    // Bodies: mass, the inertia about the cg in root axes (diagonal, then\n"
                          "    // xy xz yz), and the cg.\n"
                          "    model->%s = chrono_types::make_shared<ChBody>();\n"
                          "    model->%s->SetName( \"world\" );\n"
                          "    model->%s->SetFixed( true );\n"
                          "    system.AddBody( model->%s );\n",
                       ChronoNames_body( names, 0 ), ChronoNames_body( names, 0 ), ChronoNames_body( names, 0 ), ChronoNames_body( names, 0 ) );
    for ( uint32_t i = 1 ; i < ir->bodyCount ; i++ ) ChronoEmit_body( w, ir, names, i );
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Kinematics: joints" );
    if ( ir->jointCount > 0 ) ChronoEmit_append( w, "\n    // Joints: kind, base -> follower, then the joint frame (origin; x, y and z axes).\n" );
    for ( uint32_t i = 0 ; i < ir->jointCount ; i++ ) ChronoEmit_joint( w, ir, names, i );
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, true, "Force elements" );
    if ( ir->forceCount > 0 ) ChronoEmit_append( w, "\n    // Force elements, placed in the root frame, as assembled.\n" );
    if ( mounts || applied || shocks ) ChronoEmit_loads( w, names );
    for ( uint32_t i = 0 ; i < ir->forceCount ; i++ ) ChronoEmit_force( w, ir, names, i );
    ChronoEmit_endRegion( w, &region );
    region = ChronoEmit_region( w, true, "Powertrain" );
    if ( ir->rotorCount > 0 ) ChronoEmit_driveline( w, ir, names );
    ChronoEmit_endRegion( w, &region );
    region = ChronoEmit_region( w, true, "Brakes" );
    if ( ir->brakeCount > 0 ) ChronoEmit_brakes( w, ir, names );
    ChronoEmit_endRegion( w, &region );
    region = ChronoEmit_region( w, true, "Tires" );
    if ( anyTire && !ChronoEmit_madeLoads( ir, true ) ) ChronoEmit_loads( w, names );
    for ( uint32_t i = 0 ; i < ir->tireCount ; i++ ) ChronoEmit_tire( w, ir, names, i );
    for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ ) ChronoEmit_basicTire( w, ir, names, i );
    ChronoEmit_endRegion( w, &region );
    region = ChronoEmit_region( w, true, "Controllers" );
    if ( ChronoEmit_continuous( ir ) > 0 ) ChronoEmit_integrals( w, ir, names );
    ChronoEmit_endRegion( w, &region );
    if ( ir->basicTireCount > 0 ) ChronoEmit_append( w, "\n    placeTires( model );                     // their forces as the model stands\n" );
    ChronoEmit_append( w, "}\n" );
    ChronoEmit_endRegion( w, &build );

    region = ChronoEmit_region( w, false, "Chrono: the solver" );
    ChronoEmit_append( w, "\n%s%s%s}\n", chronoTextSolver, chronoTextConfigureSolver, ChronoEmit_hasFriction( ir ) ? chronoTextConfigureFriction : tires ? chronoTextConfigureTire
                                                                        : ChronoEmit_continuous( ir ) > 0 ? chronoTextConfigurePid : curved ? chronoTextConfigureCurve : "" );
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, false, ChronoEmit_steps( ir ) ? "Chrono: starting and stepping" : "Chrono: starting" );
    ChronoEmit_append( w, "\n" );

    const IrDriver *motion    = ChronoEmit_motionDriver( ir );
    const char     *reactions = ChronoEmit_hasJointLoad( ir ) && motion != NULL ? "    findReactions( system );\n" : "";
    if ( ChronoEmit_hasJointLoad( ir ) && ( motion != NULL || ChronoEmit_sampled( ir ) > 0 ) )   // without a motion driver, start()'s assembly finds them
    {
        ChronoEmit_append( w, "%s%s%s", chronoTextReactions, motion != NULL ? chronoTextReactionsDriven : chronoTextReactionsFree, chronoTextReactionsEnd );
    }
    if ( motion == NULL )
    {
        ChronoEmit_append( w, "%s}\n", chronoTextStart );
    }
    else
    {
        const IrJoint *j = &ir->joints[ motion->joint ];
        ChronoEmit_append( w, "void start( ChSystem &system )\n"
                              "{\n"
                              "    // %.*s.%s.%s <- may ask for a position or speed the model isn't at,\n"
                              "    // which no finite acceleration reaches: the starting accelerations stay\n"
                              "    // at zero, and the run lags by half a step (Unreal.md U21, Open).\n"
                              "%s%s"
                              "}\n",
                           (int)j->length, j->name, j->type->dofs[ motion->dof ].name, ChronoEmit_levelName( j, motion ),
                           tires ? "    system.Update();                         // where the tires stand\n" : reactions[0] == '\0' ? "    (void)system;\n" : "", reactions );
    }
    if ( anyTire )
    {
        ChronoEmit_append( w, "\nvoid placeTires( Model *model )\n{\n" );
        for ( uint32_t i = 0 ; i < ir->tireCount ; i++ ) ChronoEmit_append( w, "    static_cast<SidewallLoad &>( *model->%s ).place();\n", ChronoNames_sidewall( names, i ) );
        for ( uint32_t i = 0 ; i < ir->basicTireCount ; i++ ) ChronoEmit_append( w, "    static_cast<BasicTireLoad &>( *model->%s ).start();\n", ChronoNames_basicLoad( names, i ) );
        ChronoEmit_append( w, "}\n" );
    }
    if ( ChronoEmit_steps( ir ) ) ChronoEmit_step( w, ir, names );
    ChronoEmit_endRegion( w, &region );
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
    case IR_JOINT_PLANAR:    return "JOINT_PLANAR";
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
                          "#include \"chrono/timestepper/ChTimestepperImplicit.h\"\n"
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

    ChronoRegion region = ChronoEmit_region( w, false, "Kinematics: joint motion, drift and starting positions" );
    if ( oneDof > 0 )   ChronoEmit_append( w, "\n%s\n%s", chronoTextLevel, chronoTextDof );
    if ( ir->jointCount > 0 ) ChronoEmit_append( w, "\n%s\n%s", chronoTextKind, chronoTextDrift );
    if ( settable > 0 ) ChronoEmit_append( w, "\n%s", chronoTextSetInitial );
    ChronoEmit_endRegion( w, &region );

    region = ChronoEmit_region( w, false, "What the model has" );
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
    ChronoEmit_append( w, "};\n" );
    ChronoEmit_endRegion( w, &region );
    ChronoEmit_append( w, "\n"
                          "// Say what went wrong: the interface returns only that something did.\n"
                          "int fail( const std::exception &error )\n"
                          "{\n"
                          "    fprintf( stderr, \"%%s: %%s\\n\", description.model, error.what() );\n"
                          "    return OMBD_ERROR;\n"
                          "}\n"
                          "\n"
                          "}  // namespace\n" );

    region = ChronoEmit_region( w, false, "Adapter functions" );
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
                                  "%s%s%s"
                                  "            return OMBD_OK;\n"
                                  "        }\n",
                               ChronoNames_joint( names, i ), ChronoNames_body( names, j->follower ), j->kind == IR_JOINT_REVOLUTE ? "true" : "false",
                               ChronoEmit_hasTires( ir ) ? "            " : "", ChronoEmit_hasTires( ir ) ? ns : "", ChronoEmit_hasTires( ir ) ? "::placeTires( &m );\n" : "" );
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
    if ( ChronoEmit_steps( ir ) ) snprintf( advance, sizeof( advance ), "%s::step( instance->system, &instance->model, h )", ns );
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
                          "}\n"
                          "\n"
                          "int OMBD_NAME( ombd_getUnconverged )( const OmbdInstance *instance, long long *steps )\n"
                          "{\n"
                          "    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>( instance->system.GetTimestepper() );\n"
                          "    *steps       = stepper ? stepper->GetNumTerminated() : 0;\n"
                          "    return OMBD_OK;\n"
                          "}\n" );
    ChronoEmit_endRegion( w, &region );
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
