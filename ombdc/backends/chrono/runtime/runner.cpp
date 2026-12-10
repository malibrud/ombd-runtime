// runner.cpp -- runs a model built by a generated <model>_chrono.cpp (Unreal.md U20).
//
//     <model>.exe [options]
//
//     --horizon T              run to time T, s (default: the model's `simulation` horizon)
//     --step h                 the integration step, s (default 1e-3)
//     --period p               write a row every p, s (default: the model's `update:` period,
//                              else every step)
//     --set joint.dof=value    set a revolute or prismatic DOF before the run (rad or m);
//                              a harness hook for checks, until initial conditions are spelled (D32)
//     --joints                 also write every revolute and prismatic DOF, as `joint.dof`
//     --drift                  also write the worst joint drift (Ombd_drift), as `drift.pos` (m)
//                              and `drift.rot` (rad)
//     --out file.csv           write the dataset there (default: stdout)
//
// The dataset is CSV: `time`, the model's `outputs` (D82) in order, then
// the joints with --joints, then the drift with --drift. Every value is SI,
// in the frame the IR gives it.
//
// The integrator is HHT with a direct sparse solver: this is the offline
// reference (U14), so accuracy comes before speed. Single-threaded, so the
// same options reproduce the same run.

#include "ombd_chrono.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

using namespace chrono;

static void Runner_usage( void )
{
    fprintf( stderr, "usage: model [--horizon T] [--step h] [--period p] [--set joint.dof=value]... [--joints] [--drift] [--out file.csv]\n" );
}

static bool Runner_number( const char *text, double *value )
{
    char *end = NULL;
    *value    = strtod( text, &end );
    return end != text && *end == '\0';
}

static void Runner_writeRow( FILE *out, const OmbdModel *model, bool joints, bool drift, double *values )
{
    double t = model->system.GetChTime();
    fprintf( out, "%.17g", t );
    if ( model->outputs != nullptr ) model->outputs( model, t, values );
    for ( size_t i = 0 ; i < model->outputNames.size() ; i++ ) fprintf( out, ",%.17g", values[i] );
    if ( joints )
    {
        for ( size_t i = 0 ; i < model->joints.size() ; i++ )
        {
            OmbdJointKind kind = model->joints[i].kind;
            if ( kind == OMBD_JOINT_REVOLUTE || kind == OMBD_JOINT_PRISMATIC ) fprintf( out, ",%.17g", Ombd_dof( model, (int)i, OMBD_LEVEL_POS ) );
        }
    }
    if ( drift )
    {
        double worstPos = 0;
        double worstRot = 0;
        for ( size_t i = 0 ; i < model->joints.size() ; i++ )
        {
            double pos = 0;
            double rot = 0;
            Ombd_drift( model, (int)i, &pos, &rot );
            if ( pos > worstPos ) worstPos = pos;
            if ( rot > worstRot ) worstRot = rot;
        }
        fprintf( out, ",%.17g,%.17g", worstPos, worstRot );
    }
    fprintf( out, "\n" );
}

int main( int argc, char *argv[] )
{
    OmbdModel *model = new OmbdModel();
    OmbdModel_build( model );

    // The solver first, as --set re-assembles with it.
    ChSystemNSC &system = model->system;
    auto         solver = chrono_types::make_shared<ChSolverSparseQR>();
    system.SetSolver( solver );
    system.SetTimestepperType( ChTimestepper::Type::HHT );
    auto hht = std::static_pointer_cast<ChTimestepperHHT>( system.GetTimestepper() );
    hht->SetAlpha( 0 );                  // no numerical damping: the period check reads the free swing
    hht->SetMaxIters( 20 );
    hht->SetAbsTolerances( 1e-10 );
    hht->SetStepControl( false );


    double      horizon = model->horizon;
    double      step    = 1e-3;
    double      period  = model->outputPeriod;
    bool        joints  = false;
    bool        drift   = false;
    const char *outPath = NULL;

    for ( int i = 1 ; i < argc ; i++ )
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
        if ( value == NULL )                     ok = false;
        else if ( strcmp( arg, "--horizon" ) == 0 ) ok = Runner_number( value, &horizon );
        else if ( strcmp( arg, "--step" ) == 0 )    ok = Runner_number( value, &step ) && step > 0;
        else if ( strcmp( arg, "--period" ) == 0 )  ok = Runner_number( value, &period ) && period >= 0;
        else if ( strcmp( arg, "--out" ) == 0 )     outPath = value;
        else if ( strcmp( arg, "--set" ) == 0 )
        {
            // joint.dof=value: the DOF name is checked only for its form, as
            // revolute and prismatic joints have one DOF each.
            char        name[256];
            const char *dot   = strchr( value, '.' );
            const char *equal = strchr( value, '=' );
            double      x     = 0;
            ok = dot != NULL && equal != NULL && dot < equal && (size_t)( dot - value ) < sizeof( name ) && Runner_number( equal + 1, &x );
            if ( ok )
            {
                memcpy( name, value, (size_t)( dot - value ) );
                name[ dot - value ] = '\0';
                int joint = Ombd_findJoint( model, name );
                if ( joint < 0 || !Ombd_setInitial( model, joint, x ) )
                {
                    fprintf( stderr, "%s: no revolute or prismatic joint '%s' with a moving follower\n", model->name, name );
                    return 2;
                }
            }
        }
        else ok = false;

        if ( !ok )
        {
            Runner_usage();
            return 2;
        }
        i++;
    }

    if ( horizon <= 0 )
    {
        fprintf( stderr, "%s: the model gives no horizon; pass --horizon\n", model->name );
        return 2;
    }
    if ( period <= 0 ) period = step;

    FILE *out = outPath != NULL ? fopen( outPath, "w" ) : stdout;
    if ( out == NULL )
    {
        fprintf( stderr, "%s: can't write %s\n", model->name, outPath );
        return 1;
    }

    // No assembly at the start: the model starts as authored and at rest
    // (D32). A velocity-level assembly would start a `.vel <-` driver at
    // speed, but it desyncs the speed motor's integrated angle and the run
    // diverges; so such a driver reaches its speed over the first step.
    //
    // The accelerations at the start, though, follow from the forces, and
    // HHT takes them as given: left at zero, the whole run lags by half a
    // step. So they're computed, unless a motion driver makes the start
    // impulsive (Ombd_startAccelerations).
    Ombd_startAccelerations( model );

    // The header.
    fprintf( out, "time" );
    for ( size_t i = 0 ; i < model->outputNames.size() ; i++ ) fprintf( out, ",%s", model->outputNames[i] );
    if ( joints )
    {
        for ( size_t i = 0 ; i < model->joints.size() ; i++ )
        {
            const OmbdJoint &j = model->joints[i];
            if ( j.kind == OMBD_JOINT_REVOLUTE )  fprintf( out, ",%s.angle", j.name );
            if ( j.kind == OMBD_JOINT_PRISMATIC ) fprintf( out, ",%s.disp", j.name );
        }
    }
    if ( drift ) fprintf( out, ",drift.pos,drift.rot" );
    fprintf( out, "\n" );

    std::vector<double> values( model->outputNames.size() + 1 );
    long long           steps = (long long)llround( horizon / step );
    long long           every = llround( period / step );
    if ( every < 1 ) every = 1;

    Runner_writeRow( out, model, joints, drift, values.data() );
    for ( long long n = 1 ; n <= steps ; n++ )
    {
        system.DoStepDynamics( step );
        if ( n % every == 0 ) Runner_writeRow( out, model, joints, drift, values.data() );
    }

    if ( out != stdout ) fclose( out );
    return 0;
}
