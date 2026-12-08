// m1_check.cpp -- milestone M1 (Unreal.md U16): Pendulum's period against its closed form.
//
//     m1_check pendulum.csv theta0
//
// Reads the runner's CSV (with --joints), finds the upward zero crossings of
// jAxle.angle, and compares the mean period with the compound pendulum's:
//
//     T0 = 2 pi sqrt( (I_cg + m d^2) / (m g d) )
//     T  = T0 (1 + theta0^2 / 16 + 11 theta0^4 / 3072)     the finite-amplitude series
//
// The constants are Examples/Pendulum.ombd's: a 10 kg rod, its cg 0.5 m below
// the axle, I_cg 0.833 kg-m2 about the axle's direction, g 9.81 m/s2.
//
// Exit status: 0 if the period is within the tolerance, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M1_mass      = 10.0;
static const double M1_inertia   = 0.833;
static const double M1_arm       = 0.5;
static const double M1_gravity   = 9.81;
static const double M1_tolerance = 1e-4;      // relative
static const char  *M1_column    = "jAxle.angle";

int main( int argc, char *argv[] )
{
    if ( argc != 3 )
    {
        fprintf( stderr, "usage: m1_check pendulum.csv theta0\n" );
        return 2;
    }
    double theta0 = atof( argv[2] );
    FILE  *in     = fopen( argv[1], "r" );
    if ( in == NULL )
    {
        fprintf( stderr, "m1_check: can't read %s\n", argv[1] );
        return 2;
    }

    // The header: find the column.
    static char line[4096];
    int         column = -1;
    if ( fgets( line, sizeof( line ), in ) != NULL )
    {
        int index = 0;
        for ( char *field = strtok( line, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ), index++ )
        {
            if ( strcmp( field, M1_column ) == 0 ) column = index;
        }
    }
    if ( column < 1 )
    {
        fprintf( stderr, "m1_check: %s has no %s column; run with --joints\n", argv[1], M1_column );
        fclose( in );
        return 2;
    }

    // Upward zero crossings, each placed by linear interpolation.
    double first     = 0;
    double last      = 0;
    int    crossings = 0;
    double tPrevious = 0;
    double aPrevious = 0;
    bool   havePrevious = false;
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        double t     = atof( line );
        double angle = 0;
        char  *p     = line;
        for ( int i = 0 ; i < column && p != NULL ; i++ )
        {
            p = strchr( p, ',' );
            if ( p != NULL ) p++;
        }
        if ( p == NULL ) continue;
        angle = atof( p );

        if ( havePrevious && aPrevious < 0 && angle >= 0 )
        {
            double crossing = tPrevious + ( t - tPrevious ) * ( -aPrevious ) / ( angle - aPrevious );
            if ( crossings == 0 ) first = crossing;
            last = crossing;
            crossings++;
        }
        tPrevious    = t;
        aPrevious    = angle;
        havePrevious = true;
    }
    fclose( in );

    if ( crossings < 2 )
    {
        fprintf( stderr, "m1_check: fewer than two full swings in %s; run longer, from a nonzero angle\n", argv[1] );
        return 2;
    }

    double pi       = 3.14159265358979323846;
    double t0       = 2 * pi * sqrt( ( M1_inertia + M1_mass * M1_arm * M1_arm ) / ( M1_mass * M1_gravity * M1_arm ) );
    double expected = t0 * ( 1 + theta0 * theta0 / 16 + 11 * pow( theta0, 4 ) / 3072 );
    double measured = ( last - first ) / ( crossings - 1 );
    double error    = fabs( measured - expected ) / expected;
    bool   pass     = error <= M1_tolerance;

    printf( "M1 Pendulum: %d periods from %.3f rad\n", crossings - 1, theta0 );
    printf( "  measured %.9f s\n", measured );
    printf( "  expected %.9f s  (small-angle %.9f s)\n", expected, t0 );
    printf( "  error    %.3e, tolerance %.0e: %s\n", error, M1_tolerance, pass ? "PASS" : "FAIL" );
    return pass ? 0 : 1;
}
