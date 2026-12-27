// ombd_run.cpp -- the batch driver: runs any model through ombd_adapter.h (Unreal.md U22).
//
//     ombd_run model.dll [options]     loads a model's engine layer and adapter
//     <model>_run [options]            the same, built with the model linked in (OMBD_STATIC)
//
//     --horizon T              run to time T, s (default: the model's `simulation` horizon)
//     --step h                 the integration step, s (default 1e-3)
//     --period p               write a row every p, s (default: the model's `update:` period,
//                              else every step)
//     --set joint.dof=value    set a revolute or prismatic DOF before the run (rad or m);
//                              a harness hook for checks, until initial conditions are spelled (D32)
//     --input name=value[@T]   set one of the model's inputs (D80), from time T on (default 0), to the
//                              nearest step; give it again for later changes. An input starts at 0
//     --joints                 also write every revolute and prismatic DOF, as `joint.dof`
//     --drift                  also write the worst joint drift, as `drift.pos` (m) and
//                              `drift.rot` (rad)
//     --out file.csv           write the dataset there (default: stdout)
//
// The dataset is CSV: `time`, the model's `outputs` (D82) in order, then
// the joints with --joints, then the drift with --drift. Every value is SI,
// in the frame the IR gives it.
//
// A step whose solver didn't converge is kept, and the run goes on. The driver
// then says how many there were, on stderr, as the results can't be trusted.
//
// It knows nothing of any engine: the adapter brings the model's numerics
// (U14's reference settings for Chrono). Single-threaded, so the same
// options reproduce the same run.
//
// Hand-written, once, for every model and engine. It uses only the
// standard interface, so it builds with no engine's headers or flags.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../adapter/ombd_adapter.h"

#ifndef OMBD_STATIC
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#endif

static void Run_usage( void )
{
#ifdef OMBD_STATIC
    fprintf( stderr, "usage: model_run" );
#else
    fprintf( stderr, "usage: ombd_run model.dll" );
#endif
    fprintf( stderr, " [--horizon T] [--step h] [--period p] [--set joint.dof=value]... [--input name=value[@T]]... [--joints] [--drift] [--out file.csv]\n" );
}

static bool Run_number( const char *text, double *value )
{
    char *end = NULL;
    *value    = strtod( text, &end );
    return end != text && *end == '\0';
}

#ifdef OMBD_STATIC

// The model linked in, under its OMBD_FUNCTION_PREFIX.
static bool Run_bind( OmbdApi *api )
{
    api->version        = OMBD_NAME( ombd_version );
    api->describe       = OMBD_NAME( ombd_describe );
    api->instantiate    = OMBD_NAME( ombd_instantiate );
    api->free           = OMBD_NAME( ombd_free );
    api->setKnob        = OMBD_NAME( ombd_setKnob );
    api->setInitial     = OMBD_NAME( ombd_setInitial );
    api->start          = OMBD_NAME( ombd_start );
    api->setInputs      = OMBD_NAME( ombd_setInputs );
    api->step           = OMBD_NAME( ombd_step );
    api->time           = OMBD_NAME( ombd_time );
    api->getOutputs     = OMBD_NAME( ombd_getOutputs );
    api->getJointDofs   = OMBD_NAME( ombd_getJointDofs );
    api->getDrift       = OMBD_NAME( ombd_getDrift );
    api->getUnconverged = OMBD_NAME( ombd_getUnconverged );
    return true;
}

#else

// Find one function by name, or report it.
static void *Run_find( void *library, const char *path, const char *name, bool *ok )
{
#ifdef _WIN32
    void *f = (void *)GetProcAddress( (HMODULE)library, name );
#else
    void *f = dlsym( library, name );
#endif
    if ( f == NULL )
    {
        fprintf( stderr, "ombd_run: %s has no %s\n", path, name );
        *ok = false;
    }
    return f;
}

// Load the model's library. Its own dependencies (the engine's DLLs) are
// looked for beside it.
static bool Run_load( const char *path, OmbdApi *api )
{
#ifdef _WIN32
    char full[MAX_PATH];
    if ( GetFullPathNameA( path, sizeof( full ), full, NULL ) == 0 )
    {
        fprintf( stderr, "ombd_run: can't find %s\n", path );
        return false;
    }
    void *library = (void *)LoadLibraryExA( full, NULL, LOAD_WITH_ALTERED_SEARCH_PATH );
#else
    void *library = dlopen( path, RTLD_NOW | RTLD_LOCAL );
#endif
    if ( library == NULL )
    {
        fprintf( stderr, "ombd_run: can't load %s\n", path );
        return false;
    }

    bool ok = true;
    *(void **)&api->version         = Run_find( library, path, "ombd_version", &ok );
    *(void **)&api->describe        = Run_find( library, path, "ombd_describe", &ok );
    *(void **)&api->instantiate     = Run_find( library, path, "ombd_instantiate", &ok );
    *(void **)&api->free            = Run_find( library, path, "ombd_free", &ok );
    *(void **)&api->setKnob         = Run_find( library, path, "ombd_setKnob", &ok );
    *(void **)&api->setInitial      = Run_find( library, path, "ombd_setInitial", &ok );
    *(void **)&api->start           = Run_find( library, path, "ombd_start", &ok );
    *(void **)&api->setInputs       = Run_find( library, path, "ombd_setInputs", &ok );
    *(void **)&api->step            = Run_find( library, path, "ombd_step", &ok );
    *(void **)&api->time            = Run_find( library, path, "ombd_time", &ok );
    *(void **)&api->getOutputs      = Run_find( library, path, "ombd_getOutputs", &ok );
    *(void **)&api->getJointDofs    = Run_find( library, path, "ombd_getJointDofs", &ok );
    *(void **)&api->getDrift        = Run_find( library, path, "ombd_getDrift", &ok );
    *(void **)&api->getUnconverged  = Run_find( library, path, "ombd_getUnconverged", &ok );
    return ok;
}

#endif

// Returns false when an output is undefined (D73).
static bool Run_writeRow( FILE *out, const OmbdApi *api, const OmbdDescription *d, const OmbdInstance *instance, bool joints,
                          bool drift, double *values )
{
    if ( d->outputCount > 0 && api->getOutputs( instance, values ) != OMBD_OK ) return false;
    fprintf( out, "%.17g", api->time( instance ) );
    if ( d->outputCount > 0 )
    {
        for ( int i = 0 ; i < d->outputCount ; i++ ) fprintf( out, ",%.17g", values[i] );
    }
    if ( joints && d->jointCount > 0 )
    {
        api->getJointDofs( instance, values );
        for ( int i = 0 ; i < d->jointCount ; i++ ) fprintf( out, ",%.17g", values[i] );
    }
    if ( drift )
    {
        double pos = 0;
        double rot = 0;
        api->getDrift( instance, &pos, &rot );
        fprintf( out, ",%.17g,%.17g", pos, rot );
    }
    fprintf( out, "\n" );
    return true;
}

// One --input: the value that input `index` takes from `time` on.
struct RunInput
{
    int    index;
    double value;
    double time;
};

// Read `name=value[@T]`. False if it isn't of that form; *index is -1 for a name the model doesn't have.
static bool Run_readInput( const OmbdDescription *d, const char *text, RunInput *input )
{
    char        number[64];
    const char *equal = strchr( text, '=' );
    if ( equal == NULL ) return false;
    const char *at     = strchr( equal, '@' );
    size_t      length = at != NULL ? (size_t)( at - equal - 1 ) : strlen( equal + 1 );
    if ( length >= sizeof( number ) ) return false;
    memcpy( number, equal + 1, length );
    number[ length ] = '\0';
    input->time = 0;
    if ( !Run_number( number, &input->value ) ) return false;
    if ( at != NULL && ( !Run_number( at + 1, &input->time ) || !( input->time >= 0 ) ) ) return false;

    input->index = -1;
    for ( int i = 0 ; i < d->inputCount ; i++ )
    {
        if ( strlen( d->inputNames[i] ) == (size_t)( equal - text ) && strncmp( d->inputNames[i], text, (size_t)( equal - text ) ) == 0 ) input->index = i;
    }
    return true;
}

// Set the inputs for the step that starts after n steps: each takes its
// latest --input, or the later one given if two have the same time.
static bool Run_setInputs( const OmbdApi *api, const OmbdDescription *d, OmbdInstance *instance, const RunInput *inputs, int count,
                           double step, long long n, double *values )
{
    if ( d->inputCount == 0 ) return true;
    for ( int i = 0 ; i < d->inputCount ; i++ )
    {
        long long latest = -1;
        values[i] = 0;
        for ( int k = 0 ; k < count ; k++ )
        {
            long long from = llround( inputs[k].time / step );
            if ( inputs[k].index != i || from > n || from < latest ) continue;
            latest    = from;
            values[i] = inputs[k].value;
        }
    }
    return api->setInputs( instance, values ) == OMBD_OK;
}

int main( int argc, char *argv[] )
{
    OmbdApi api;
    int     first = 1;
#ifdef OMBD_STATIC
    Run_bind( &api );
#else
    if ( argc < 2 || argv[1][0] == '-' )
    {
        Run_usage();
        return 2;
    }
    if ( !Run_load( argv[1], &api ) ) return 1;
    first = 2;
#endif

    if ( api.version() != OMBD_ADAPTER_VERSION )
    {
        fprintf( stderr, "ombd_run: the model's adapter is version %d; this driver needs %d\n", api.version(), OMBD_ADAPTER_VERSION );
        return 1;
    }
    const OmbdDescription *d        = api.describe();
    OmbdInstance          *instance = api.instantiate();
    if ( instance == NULL )
    {
        fprintf( stderr, "%s: the engine failed to build the model\n", d->model );
        return 1;
    }

    double      horizon = d->horizon;
    double      step    = 1e-3;
    double      period  = d->outputPeriod;
    bool        joints  = false;
    bool        drift   = false;
    const char *outPath = NULL;
    RunInput    inputs[256];
    int         inputCount = 0;

    for ( int i = first ; i < argc ; i++ )
    {
        const char *arg   = argv[i];
        const char *value = i + 1 < argc ? argv[i + 1] : NULL;
        bool        ok    = true;
        if ( strcmp( arg, "--joints" ) == 0 )
        {
            joints = true;
            continue;
        }
        if ( strcmp( arg, "--drift" ) == 0 )
        {
            drift = true;
            continue;
        }
        if ( value == NULL )                        ok = false;
        else if ( strcmp( arg, "--horizon" ) == 0 ) ok = Run_number( value, &horizon );
        else if ( strcmp( arg, "--step" ) == 0 )    ok = Run_number( value, &step ) && step > 0;
        else if ( strcmp( arg, "--period" ) == 0 )  ok = Run_number( value, &period ) && period >= 0;
        else if ( strcmp( arg, "--out" ) == 0 )     outPath = value;
        else if ( strcmp( arg, "--input" ) == 0 )
        {
            ok = inputCount < 256 && Run_readInput( d, value, &inputs[ inputCount ] );
            if ( ok && inputs[ inputCount ].index < 0 )
            {
                fprintf( stderr, "%s: no input '%.*s'; its inputs are:", d->model, (int)( strchr( value, '=' ) - value ), value );
                for ( int k = 0 ; k < d->inputCount ; k++ ) fprintf( stderr, " %s", d->inputNames[k] );
                fprintf( stderr, "%s\n", d->inputCount == 0 ? " none" : "" );
                return 2;
            }
            inputCount++;
        }
        else if ( strcmp( arg, "--set" ) == 0 )
        {
            // joint.dof=value: the DOF name is checked only for its form, as
            // revolute and prismatic joints have one DOF each.
            char        name[256];
            const char *dot   = strchr( value, '.' );
            const char *equal = strchr( value, '=' );
            double      x     = 0;
            ok = dot != NULL && equal != NULL && dot < equal && (size_t)( dot - value ) < sizeof( name ) && Run_number( equal + 1, &x );
            if ( ok )
            {
                memcpy( name, value, (size_t)( dot - value ) );
                name[ dot - value ] = '\0';
                int status = api.setInitial( instance, name, x );
                if ( status == OMBD_UNKNOWN_NAME )
                {
                    fprintf( stderr, "%s: no revolute or prismatic joint '%s' with a moving follower\n", d->model, name );
                    return 2;
                }
                if ( status != OMBD_OK )
                {
                    fprintf( stderr, "%s: the engine failed to set '%s'\n", d->model, name );
                    return 1;
                }
            }
        }
        else ok = false;

        if ( !ok )
        {
            Run_usage();
            return 2;
        }
        i++;
    }

    if ( horizon <= 0 )
    {
        fprintf( stderr, "%s: the model gives no horizon; pass --horizon\n", d->model );
        return 2;
    }
    if ( period <= 0 ) period = step;

    FILE *out = outPath != NULL ? fopen( outPath, "w" ) : stdout;
    if ( out == NULL )
    {
        fprintf( stderr, "%s: can't write %s\n", d->model, outPath );
        return 1;
    }

    // The model starts as authored and at rest (D32), with its inputs as they
    // are at t = 0; the adapter settles the starting state.
    double *inputValues = (double *)calloc( (size_t)d->inputCount + 1, sizeof( double ) );
    if ( inputValues == NULL )
    {
        fprintf( stderr, "%s: out of memory\n", d->model );
        return 1;
    }
    if ( !Run_setInputs( &api, d, instance, inputs, inputCount, step, 0, inputValues ) || api.start( instance ) != OMBD_OK )
    {
        fprintf( stderr, "%s: the engine failed to start\n", d->model );
        return 1;
    }

    // The header.
    fprintf( out, "time" );
    for ( int i = 0 ; i < d->outputCount ; i++ ) fprintf( out, ",%s", d->outputNames[i] );
    if ( joints )
    {
        for ( int i = 0 ; i < d->jointCount ; i++ ) fprintf( out, ",%s", d->jointNames[i] );
    }
    if ( drift ) fprintf( out, ",drift.pos,drift.rot" );
    fprintf( out, "\n" );

    int     columns = d->outputCount > d->jointCount ? d->outputCount : d->jointCount;
    double *values  = (double *)calloc( (size_t)columns + 1, sizeof( double ) );
    if ( values == NULL )
    {
        fprintf( stderr, "%s: out of memory\n", d->model );
        return 1;
    }
    long long steps = (long long)llround( horizon / step );
    long long every = llround( period / step );
    if ( every < 1 ) every = 1;

    int status = Run_writeRow( out, &api, d, instance, joints, drift, values ) ? 0 : 1;
    for ( long long n = 1 ; n <= steps && status == 0 ; n++ )
    {
        if ( !Run_setInputs( &api, d, instance, inputs, inputCount, step, n - 1, inputValues ) || api.step( instance, step ) != OMBD_OK )
        {
            fprintf( stderr, "%s: the engine failed at t = %.17g s\n", d->model, api.time( instance ) );
            status = 1;
            break;
        }
        if ( n % every == 0 && !Run_writeRow( out, &api, d, instance, joints, drift, values ) ) status = 1;
    }

    long long unconverged = 0;
    if ( api.getUnconverged( instance, &unconverged ) == OMBD_OK && unconverged > 0 )
    {
        fprintf( stderr, "%s: warning: %lld of the engine's steps didn't converge, so don't trust these results; try a smaller --step\n", d->model, unconverged );
    }

    if ( out != stdout ) fclose( out );
    free( values );
    free( inputValues );
    api.free( instance );
    return status;
}
