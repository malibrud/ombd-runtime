// m2_check.cpp -- milestone M2 (Unreal.md U16): SliderCrank, the first closed loop.
//
//     m2_check sliderCrank.csv
//
// Reads the runner's CSV (with --joints --drift) and accepts the run on two
// checks:
//
//   1. The slider. At every row, the piston's position along the stroke, both
//      as the model's own `piston_x` output and as the wrist pin plus
//      jGuide's displacement, matches the slider-crank formula at the crank
//      angle the run reached:
//
//          x(theta) = r cos(theta) + sqrt( L^2 - r^2 sin^2(theta) )
//
//      It's taken from jMain's measured angle rather than from w t, so the
//      crank's start from rest (the `.vel <-` Open item in Unreal.md) doesn't
//      enter it.
//   2. The drift. The worst joint gap (drift.pos, m) and the worst turn
//      between held axes (drift.rot, rad) stay within their tolerances over
//      the whole run.
//
// And on one guard, so a crank that never turned can't pass: jMain's mean
// speed from the first output row on matches 300 rpm. The first row is
// skipped because the crank starts from rest and reaches speed over the
// first step; after that the speed motor holds it.
//
// The constants are Examples/SliderCrank.ombd's: a 50 mm throw, a 200 mm rod,
// the wrist pin assembled at x = 0.25 m, the crank at 300 rpm.
//
// Exit status: 0 if every check passes, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M2_throw       = 0.05;     // m
static const double M2_rod         = 0.20;     // m
static const double M2_wrist0      = 0.25;     // m, jGuide's frame origin
static const double M2_crankSpeed  = 300.0 * 2 * 3.14159265358979323846 / 60;   // rad/s
static const double M2_slider      = 1e-6;     // m, the slider tolerance
static const double M2_driftPos    = 1e-6;     // m
static const double M2_driftRot    = 1e-6;     // rad
static const double M2_speed       = 1e-9;     // relative, the crank-speed guard

enum
{
    M2_TIME,
    M2_PISTON,
    M2_ANGLE,
    M2_DISP,
    M2_DRIFT_POS,
    M2_DRIFT_ROT,
    M2_COLUMNS
};

static const char *M2_names[ M2_COLUMNS ] = { "time", "piston_x", "jMain.angle", "jGuide.disp", "drift.pos", "drift.rot" };

int main( int argc, char *argv[] )
{
    if ( argc != 2 )
    {
        fprintf( stderr, "usage: m2_check sliderCrank.csv\n" );
        return 2;
    }
    FILE *in = fopen( argv[1], "r" );
    if ( in == NULL )
    {
        fprintf( stderr, "m2_check: can't read %s\n", argv[1] );
        return 2;
    }

    // The header: where each column is.
    static char line[4096];
    int         column[ M2_COLUMNS ];
    for ( int c = 0 ; c < M2_COLUMNS ; c++ ) column[c] = -1;
    if ( fgets( line, sizeof( line ), in ) != NULL )
    {
        int index = 0;
        for ( char *field = strtok( line, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ), index++ )
        {
            for ( int c = 0 ; c < M2_COLUMNS ; c++ )
            {
                if ( strcmp( field, M2_names[c] ) == 0 ) column[c] = index;
            }
        }
    }
    for ( int c = 0 ; c < M2_COLUMNS ; c++ )
    {
        if ( column[c] < 0 )
        {
            fprintf( stderr, "m2_check: %s has no %s column; run with --joints --drift\n", argv[1], M2_names[c] );
            fclose( in );
            return 2;
        }
    }

    double worstPiston = 0;
    double worstDisp   = 0;
    double worstPos    = 0;
    double worstRot    = 0;
    double tWorst      = 0;
    double angle       = 0;     // jMain's angle, unwrapped
    double previous    = 0;
    double angle1      = 0;     // ... and its time, at the first output row after t = 0
    double t1          = 0;
    double tEnd        = 0;
    int    rows        = 0;
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        // Every field of the row, by index.
        double field[64];
        int    count = 0;
        char  *p     = line;
        while ( count < 64 )
        {
            char *end = NULL;
            field[ count++ ] = strtod( p, &end );
            p = strchr( end, ',' );
            if ( p == NULL ) break;
            p++;
        }
        double value[ M2_COLUMNS ];
        bool   whole = true;
        for ( int c = 0 ; c < M2_COLUMNS ; c++ )
        {
            if ( column[c] >= count ) whole = false;
            else value[c] = field[ column[c] ];
        }
        if ( !whole ) continue;

        double theta    = value[ M2_ANGLE ];
        double s        = M2_throw * sin( theta );
        double expected = M2_throw * cos( theta ) + sqrt( M2_rod * M2_rod - s * s );
        double ePiston  = fabs( value[ M2_PISTON ] - expected );
        double eDisp    = fabs( M2_wrist0 + value[ M2_DISP ] - expected );
        if ( ePiston > worstPiston )
        {
            worstPiston = ePiston;
            tWorst      = value[ M2_TIME ];
        }
        if ( eDisp > worstDisp ) worstDisp = eDisp;
        if ( value[ M2_DRIFT_POS ] > worstPos ) worstPos = value[ M2_DRIFT_POS ];
        if ( value[ M2_DRIFT_ROT ] > worstRot ) worstRot = value[ M2_DRIFT_ROT ];

        // Unwrap the angle, which the runner gives in (-pi, pi].
        if ( rows > 0 )
        {
            double step = theta - previous;
            double pi   = 3.14159265358979323846;
            while ( step > pi )   step -= 2 * pi;
            while ( step <= -pi ) step += 2 * pi;
            angle += step;
        }
        else angle = theta;
        if ( rows == 1 )
        {
            angle1 = angle;
            t1     = value[ M2_TIME ];
        }
        previous = theta;
        tEnd     = value[ M2_TIME ];
        rows++;
    }
    fclose( in );

    if ( rows < 3 || tEnd <= t1 )
    {
        fprintf( stderr, "m2_check: no run in %s\n", argv[1] );
        return 2;
    }

    double pi        = 3.14159265358979323846;
    double turns     = fabs( angle ) / ( 2 * pi );
    double speed     = fabs( angle - angle1 ) / ( tEnd - t1 );
    double eSpeed    = fabs( speed - M2_crankSpeed ) / M2_crankSpeed;
    bool   speedOk   = eSpeed <= M2_speed;
    bool   sliderOk  = worstPiston <= M2_slider && worstDisp <= M2_slider;
    bool   driftOk   = worstPos <= M2_driftPos && worstRot <= M2_driftRot;

    printf( "M2 SliderCrank: %d rows over %.3f s\n", rows, tEnd );
    printf( "  crank    %.6f turns; %.9f rad/s from t = %.3f s, error %.3e, tolerance %.0e: %s\n", turns, speed, t1, eSpeed, M2_speed,
            speedOk ? "PASS" : "FAIL" );
    printf( "  slider   piston_x %.3e m (worst at t = %.3f s), wrist + jGuide.disp %.3e m, tolerance %.0e: %s\n",
            worstPiston, tWorst, worstDisp, M2_slider, sliderOk ? "PASS" : "FAIL" );
    printf( "  drift    %.3e m, %.3e rad, tolerances %.0e m, %.0e rad: %s\n", worstPos, worstRot, M2_driftPos, M2_driftRot,
            driftOk ? "PASS" : "FAIL" );
    return speedOk && sliderOk && driftOk ? 0 : 1;
}
