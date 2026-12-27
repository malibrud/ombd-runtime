/* ombd_adapter.h -- the standard C interface between an OMBD model and a driver (Unreal.md U22).
 *
 * Every engine's generated adapter (<model>_ombd.cpp) implements these
 * functions over that engine's own code, so a driver -- a batch run, a
 * real-time loop, a Monte Carlo sweep, a UE plugin -- runs any model
 * without knowing which engine is underneath. It is shaped like FMI
 * co-simulation (describe, instantiate, set up, start, then set inputs,
 * step and read outputs) but speaks OMBD: signal paths, D80 open signals
 * and gap ports, D35 knobs.
 *
 * Hand-written, plain C, and the same for every engine and model. Two ways
 * to bind (U22):
 *   - Dynamic, the default: build a model's engine layer and adapter into a
 *     shared library with OMBD_EXPORTS defined. A driver loads it and finds
 *     each function by its name below; OmbdApi gathers them.
 *   - Static: define OMBD_FUNCTION_PREFIX (say, pendulum_) for both the
 *     adapter and the driver. Every name below gains the prefix, so several
 *     models link into one program.
 *
 * Every number is SI. A function that can fail returns an OmbdStatus. An
 * instance is used from one thread at a time. */

#ifndef OMBD_ADAPTER_H
#define OMBD_ADAPTER_H

#ifdef __cplusplus
extern "C" {
#endif

/* The version of this interface. A driver checks ombd_version() against
 * it before anything else; it changes whenever a signature or the
 * description's layout does. */
#define OMBD_ADAPTER_VERSION 2

#ifdef OMBD_FUNCTION_PREFIX
#define OMBD_PASTE2_( a, b ) a##b
#define OMBD_PASTE2( a, b )  OMBD_PASTE2_( a, b )
#define OMBD_NAME( name )    OMBD_PASTE2( OMBD_FUNCTION_PREFIX, name )
#else
#define OMBD_NAME( name )    name
#endif

#if defined( OMBD_EXPORTS ) && defined( _WIN32 )
#define OMBD_API __declspec( dllexport )
#elif defined( OMBD_EXPORTS )
#define OMBD_API __attribute__( ( visibility( "default" ) ) )
#else
#define OMBD_API
#endif

typedef enum OmbdStatus
{
    OMBD_OK           = 0,
    OMBD_ERROR        = 1,   /* the engine failed: an exception, or an undefined signal with no
                              * `default:` (D73). It says why on stderr */
    OMBD_UNKNOWN_NAME = 2,   /* no knob, joint or input by that name */
} OmbdStatus;

/* One run of a model: opaque; each adapter defines it. */
typedef struct OmbdInstance OmbdInstance;

/* What a model holds, for a driver that has never seen it. Static: it
 * lives as long as the adapter is loaded. */
typedef struct OmbdDescription
{
    int                version;        /* OMBD_ADAPTER_VERSION when the adapter was written */
    const char        *model;          /* the root system's name */
    const char        *source;         /* the .ombd file(s) it came from */
    const char        *engine;         /* "chrono", ... */
    double             horizon;        /* s: the default experiment's (`simulation`); 0 when none is given */
    double             outputPeriod;   /* s, from `update:`; 0 when none is given */
    int                outputCount;    /* the `outputs` dataset (D82), as columns: a point or vector is three */
    const char *const *outputNames;
    int                inputCount;     /* what the driver supplies before every step: D80 open signals and gap ports */
    const char *const *inputNames;
    int                knobCount;      /* numerics the host may set (D35, D102) */
    const char *const *knobNames;
    int                jointCount;     /* the revolute and prismatic joints' DOFs, as "jAxle.angle" */
    const char *const *jointNames;
} OmbdDescription;

/* Lifecycle: describe; instantiate; setKnob and setInitial, as needed;
 * start; then, each step, setInputs, step and getOutputs; free. */

OMBD_API int                    OMBD_NAME( ombd_version )( void );
OMBD_API const OmbdDescription *OMBD_NAME( ombd_describe )( void );

/* A new instance: the model as authored and at rest (D32), with the
 * engine's reference numerics (U14). NULL if the engine failed. */
OMBD_API OmbdInstance *OMBD_NAME( ombd_instantiate )( void );
OMBD_API void          OMBD_NAME( ombd_free )( OmbdInstance *instance );

/* Set a knob by its name in the description. Before ombd_start. */
OMBD_API int OMBD_NAME( ombd_setKnob )( OmbdInstance *instance, const char *name, double value );

/* Set a revolute or prismatic joint's DOF (rad or m) before ombd_start, by
 * the joint's name. A harness hook, until the language spells initial
 * conditions (D32). */
OMBD_API int OMBD_NAME( ombd_setInitial )( OmbdInstance *instance, const char *joint, double value );

/* Settle the starting state. Once, after set-up, before the first step. */
OMBD_API int OMBD_NAME( ombd_start )( OmbdInstance *instance );

/* inputCount values, in the description's order, held through the next step.
 * They start at 0. Set those at t = 0 before ombd_start too: the starting
 * state's accelerations depend on them. */
OMBD_API int OMBD_NAME( ombd_setInputs )( OmbdInstance *instance, const double *values );

/* Advance by h seconds. */
OMBD_API int    OMBD_NAME( ombd_step )( OmbdInstance *instance, double h );
OMBD_API double OMBD_NAME( ombd_time )( const OmbdInstance *instance );

/* outputCount values, for the current state. OMBD_ERROR if one is undefined (D73). */
OMBD_API int OMBD_NAME( ombd_getOutputs )( const OmbdInstance *instance, double *values );

/* Diagnostics. jointCount DOF positions, follower relative to base. The
 * worst joint drift, measured from the joint frames: *pos in m and *rot in
 * rad. */
OMBD_API int OMBD_NAME( ombd_getJointDofs )( const OmbdInstance *instance, double *values );
OMBD_API int OMBD_NAME( ombd_getDrift )( const OmbdInstance *instance, double *pos, double *rot );

/* How many of the engine's steps so far ended before its solver converged. Such
 * a step is kept and the run goes on, but its result can't be trusted. */
OMBD_API int OMBD_NAME( ombd_getUnconverged )( const OmbdInstance *instance, long long *steps );

/* The functions as pointers, for a driver that loads a model at run time. */
typedef struct OmbdApi
{
    int ( *version )( void );
    const OmbdDescription *( *describe )( void );
    OmbdInstance *( *instantiate )( void );
    void ( *free )( OmbdInstance *instance );
    int ( *setKnob )( OmbdInstance *instance, const char *name, double value );
    int ( *setInitial )( OmbdInstance *instance, const char *joint, double value );
    int ( *start )( OmbdInstance *instance );
    int ( *setInputs )( OmbdInstance *instance, const double *values );
    int ( *step )( OmbdInstance *instance, double h );
    double ( *time )( const OmbdInstance *instance );
    int ( *getOutputs )( const OmbdInstance *instance, double *values );
    int ( *getJointDofs )( const OmbdInstance *instance, double *values );
    int ( *getDrift )( const OmbdInstance *instance, double *pos, double *rot );
    int ( *getUnconverged )( const OmbdInstance *instance, long long *steps );
} OmbdApi;

#ifdef __cplusplus
}
#endif

#endif /* OMBD_ADAPTER_H */
