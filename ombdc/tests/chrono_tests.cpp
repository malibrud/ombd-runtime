// chrono_tests.cpp -- tests of the Chrono back end's emitter (Unreal.md U20).
//
// Each case is a model lowered to the IR and written as <model>_chrono.cpp.
// A passing case lists lines the file must contain, each whole. A refused
// case gives a fragment of tryCheckChrono's message. The goldens are the
// whole files for Pendulum and SliderCrank. Compiling and running the files
// against Chrono is backends/chrono/m1.bat's job, not this suite's.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../backends/chrono/chrono_backend.h"
#include "unit_test.h"

// The file, which the caller frees.
static char *test_chronoFile( const IrModel *ir )
{
    uint32_t size = IrModel_formatChrono( ir, NULL, 0 );
    char    *file = (char *)malloc( (size_t)size + 1 );
    IrModel_formatChrono( ir, file, size + 1 );
    return file;
}

//////////////////////////////////////////////////////////////////////////////
// Models the back end writes
//////////////////////////////////////////////////////////////////////////////

struct ChronoCase
{
    const char *text;
    const char *lines;           // lines the file must hold, separated by '\n'
};

static ChronoCase chronoCases[] =
{
    // a body's inertia is its diagonal, then xy xz yz; the world is body 0
    { "system s { units: m; axes: FLU;\nbodies { a { mass: 2 kg; cg: (1, 2, 3); inertia: [[1 4 5; 4 2 6; 5 6 3]] kg-m2; } }\n}",
      "    model->name = \"s\";\n"
      "    Ombd_addWorld( model );\n"
      "    Ombd_addBody( model, \"a\", 2, ChVector3d( 1, 2, 3 ), ChMatrix33d( ChVector3d( 1, 2, 3 ), ChVector3d( 4, 5, 6 ) ) );  // 1" },

    // gravity and the simulation's numbers pass through in SI
    { "gravity: [0, 0, -9.81] m/s2;\nsystem s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n}\n"
      "simulation { horizon: 2 s; outputs { update: 50 Hz; j.angle.pos; } }",
      "    model->system.SetGravitationalAcceleration( ChVector3d( 0, 0, -9.81 ) );\n"
      "    model->horizon      = 2;\n"
      "    model->outputPeriod = 0.02;" },

    // each joint kind, with its base, follower and frame
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: distance, (0, 0, 0), (0, 0, 2);\n"
      "assembly { a <j> b; world <lock> a; }\n}",
      "    Ombd_addJoint( model, \"j\", OMBD_JOINT_DISTANCE, 1, 2, Ombd_frame( ChVector3d( 0, 0, 0 ), ChVector3d( 1, 0, 0 ), ChVector3d( 0, 1, 0 ), ChVector3d( 0, 0, 1 ) ), ChVector3d( 0, 0, 2 ) );\n"
      "    Ombd_addJoint( model, \"lock\", OMBD_JOINT_LOCK, 0, 1, Ombd_frame( ChVector3d( 0, 0, 0 ), ChVector3d( 1, 0, 0 ), ChVector3d( 0, 1, 0 ), ChVector3d( 0, 0, 1 ) ), ChVector3d( 0, 0, 0 ) );" },

    // a driven joint becomes a motor, fed by a compiled signal
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "w = 2 rad/s;\nj.angle.pos <- 0.1 rad * sin(w * time);\n}",
      "    double     s2;  // w\n"
      "    s->s1 = 0.1;\n"
      "    s->s2 = 2;\n"
      "    s->s3 = t;\n"
      "    s->s4 = s->s2 * s->s3;\n"
      "    s->s5 = sin( s->s4 );\n"
      "    s->s6 = s->s1 * s->s5;\n"
      "double Driver_0( const OmbdModel *model, double t )\n"
      "    return s.s6;\n"
      "    Ombd_addDrivenJoint( model, \"j\", OMBD_JOINT_REVOLUTE, 0, 1, Ombd_frame( ChVector3d( 0, 0, 0 ), ChVector3d( 1, 0, 0 ), ChVector3d( 0, 0, -1 ), ChVector3d( 0, 1, 0 ) ), OMBD_LEVEL_POS, Driver_0 );" },

    // an effort driver on a prismatic; min and max are fmin and fmax
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: prismatic, at: (0, 0, 0), axis: [0, 0, 1];\nassembly { world <j> a; }\n"
      "j.disp.force <- max(2 N, -1 N/s * time);\n}",
      "    s->s5 = fmax( s->s1, s->s4 );\n"
      "    Ombd_addDrivenJoint( model, \"j\", OMBD_JOINT_PRISMATIC, 0, 1, Ombd_frame( ChVector3d( 0, 0, 0 ), ChVector3d( 1, 0, 0 ), ChVector3d( 0, 1, 0 ), ChVector3d( 0, 0, 1 ) ), OMBD_LEVEL_EFFORT, Driver_0 );" },

    // readings: a DOF, a point on a body in the body's frame, and a point output as three columns
    { "system s { units: m, s; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, -1); inertia: diag(1, 1, 1) kg-m2; tip = (0, 0, -2); } }\n"
      "j: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n}\n"
      "simulation { horizon: 2 s; outputs { update: 50 Hz; j.angle.vel; a.tip.vel.x; a.cg.pos; } }",
      "    s->s1 = Ombd_dof( model, 0, OMBD_LEVEL_VEL );\n"
      "    s->s2 = Ombd_pointVel( model, 1, ChVector3d( 0, 0, -1 ) );\n"
      "    s->s3 = s->s2.x();\n"
      "    s->s4 = Ombd_pointPos( model, 1, ChVector3d( 0, 0, 0 ) );\n"
      "    values[0] = s.s1;\n"
      "    values[1] = s.s3;\n"
      "    values[2] = s.s4.x();\n"
      "    values[3] = s.s4.y();\n"
      "    values[4] = s.s4.z();\n"
      "    model->outputNames = { \"j.angle.vel\", \"a.tip.vel.x\", \"a.cg.pos.x\", \"a.cg.pos.y\", \"a.cg.pos.z\" };\n"
      "    model->outputs     = Outputs_evaluate;" },
};

static void test_chronoCases( void )
{
    ut_beginModule( "Chrono back end" );
    for ( uint32_t i = 0 ; i < sizeof( chronoCases ) / sizeof( chronoCases[0] ) ; i++ )
    {
        ChronoCase *kase = &chronoCases[i];

        char shown[512];
        test_showText( shown, sizeof( shown ), kase->text );

        Unit     units[2];
        uint32_t count = test_makeModelUnits( units, kase->text );
        if ( count == 0 )
        {
            ut_reportTestResult( false, "%s", shown );
            continue;
        }

        Model        model;
        IrModel      ir;
        LoadError    error;
        BackendError backendError;
        bool         loaded;
        bool         lowered;
        bool         ok   = test_lower( units, count, &model, &ir, &error, &loaded, &lowered );
        bool         fine = ok && tryCheckChrono( &ir, &backendError );
        bool         pass = fine;
        char        *file = NULL;
        if ( fine )
        {
            file = test_chronoFile( &ir );
            for ( const char *line = kase->lines ; *line != '\0' ; )
            {
                const char *end    = strchr( line, '\n' );
                size_t      length = end != NULL ? (size_t)( end - line ) : strlen( line );
                if ( !test_hasLine( file, line, length ) )
                {
                    if ( pass ) printf( "        file:\n%s", file );
                    printf( "        missing: %.*s\n", (int)length, line );
                    pass = false;
                }
                line += length;
                if ( *line == '\n' ) line++;
            }
        }

        ut_reportTestResult( pass, "%s", shown );
        if ( !ok )        printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        else if ( !fine ) printf( "        refused: %s\n", backendError.message );

        free( file );
        if ( lowered ) IrModel_free( &ir );
        if ( loaded )  Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Models the back end refuses
//////////////////////////////////////////////////////////////////////////////

struct ChronoErrorCase
{
    const char *text;
    const char *fragment;
};

static ChronoErrorCase chronoErrorCases[] =
{
    // Chrono's motors take a position, a speed or an effort
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "j.angle.acc <- 1 rad/s2;\n}",
      "not implemented yet: driving 'j' at .acc; Chrono's motors take a position, a speed or an effort" },

    // a body's inertia must be symmetric for Chrono's ChMatrix33 form
    { "system s { units: m; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, 0); inertia: [[1 2 0; 0 1 0; 0 0 1]] kg-m2; } }\n}",
      "the inertia of 'a' isn't symmetric" },
};

static void test_chronoErrorCases( void )
{
    ut_beginModule( "Chrono back end refusals" );
    for ( uint32_t i = 0 ; i < sizeof( chronoErrorCases ) / sizeof( chronoErrorCases[0] ) ; i++ )
    {
        ChronoErrorCase *kase = &chronoErrorCases[i];

        char shown[512];
        test_showText( shown, sizeof( shown ), kase->text );

        Unit     units[2];
        uint32_t count = test_makeModelUnits( units, kase->text );
        if ( count == 0 )
        {
            ut_reportTestResult( false, "%s", shown );
            continue;
        }

        Model        model;
        IrModel      ir;
        LoadError    error;
        BackendError backendError;
        bool         loaded;
        bool         lowered;
        bool         ok      = test_lower( units, count, &model, &ir, &error, &loaded, &lowered );
        bool         refused = ok && !tryCheckChrono( &ir, &backendError );
        bool         pass    = refused && strstr( backendError.message, kase->fragment ) != NULL;

        ut_reportTestResult( pass, "%s", shown );
        if ( !ok )           printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        else if ( !refused ) printf( "        written without refusal\n" );
        else if ( !pass )    printf( "        refused: %s\n", backendError.message );

        if ( lowered ) IrModel_free( &ir );
        if ( loaded )  Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Golden files
//////////////////////////////////////////////////////////////////////////////

// Write `examplesDir/name.ombd`'s file and compare it with `goldenDir/name.chrono`.
static void test_goldenChrono( const char *examplesDir, const char *goldenDir, const char *name )
{
    char modelPath[1024];
    char goldenPath[1024];
    snprintf( modelPath,  sizeof( modelPath ),  "%s/%s.ombd",   examplesDir, name );
    snprintf( goldenPath, sizeof( goldenPath ), "%s/%s.chrono", goldenDir,   name );

    Source source;
    Source golden;
    bool   haveModel  = tryReadFile( modelPath,  &source );
    bool   haveGolden = tryReadFile( goldenPath, &golden );
    bool   pass       = false;
    char  *file       = NULL;

    if ( haveModel && haveGolden )
    {
        Unit unit;
        if ( test_makeUnit( &unit, modelPath, source.text ) )
        {
            Model        model;
            IrModel      ir;
            LoadError    error;
            BackendError backendError;
            bool         loaded;
            bool         lowered;
            if ( !test_lower( &unit, 1, &model, &ir, &error, &loaded, &lowered ) )
            {
                printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
            }
            else if ( !tryCheckChrono( &ir, &backendError ) )
            {
                printf( "        refused: %s\n", backendError.message );
            }
            else
            {
                file = test_chronoFile( &ir );
                pass = strlen( file ) == golden.size && memcmp( file, golden.text, golden.size ) == 0;
            }
            if ( lowered ) IrModel_free( &ir );
            if ( loaded )  Model_free( &model );
            test_freeUnit( &unit );
        }
    }
    ut_reportTestResult( pass, "%s.ombd matches %s.chrono", name, name );

    free( file );
    if ( haveModel )  Source_free( &source );
    if ( haveGolden ) Source_free( &golden );
}

//////////////////////////////////////////////////////////////////////////////
// All Chrono back end tests
//////////////////////////////////////////////////////////////////////////////

void chrono_ut( const char *examplesDir, const char *goldenDir )
{
    test_chronoCases();
    test_chronoErrorCases();

    ut_beginModule( "Golden Chrono files" );
    test_goldenChrono( examplesDir, goldenDir, "Pendulum" );
    test_goldenChrono( examplesDir, goldenDir, "SliderCrank" );
    test_goldenChrono( examplesDir, goldenDir, "SpringMass" );
    ut_endModule();
}
