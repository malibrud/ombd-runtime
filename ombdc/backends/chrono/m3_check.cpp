// m3_check.cpp -- milestone M3 (Unreal.md U21): SpringMass, the first force element.
//
//     m3_check springMass.csv
//
// Reads the runner's CSV (with --joints). The mass starts at rest with the
// spring at its free length (D32), so it is released m g / k above its static
// rest and rings down as a damped oscillator. Measured from that rest,
//
//     x(t) = x0 e^(-zeta wn t) ( cos(wd t) + zeta wn / wd sin(wd t) )
//     x0   = m g / k,  wn = sqrt(k / m),  zeta = c / (2 sqrt(k m)),  wd = wn sqrt(1 - zeta^2)
//
// and the height is x(t) - x0. At every row, both the model's own `height`
// output and jGuide's displacement must match it within a tolerance relative
// to x0. One check covers the spring's rate and free length (where it rests),
// the damping (how fast it decays) and the mass (how fast it rings).
//
// The constants are Examples/SpringMass.ombd's: 1 kg, 100 N/m, 1 N-s/m,
// g 9.81 m/s2.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M3_mass      = 1.0;      // kg
static const double M3_rate      = 100.0;    // N/m
static const double M3_damping   = 1.0;      // N-s/m
static const double M3_gravity   = 9.81;     // m/s2
static const double M3_tolerance = 1e-3;     // relative to x0

enum
{
    M3_TIME,
    M3_HEIGHT,
    M3_DISP,
    M3_COLUMNS
};

static const char *M3_names[ M3_COLUMNS ] = { "time", "height", "jGuide.disp" };

int main( int argc, char *argv[] )
{
    if ( argc != 2 )
    {
        fprintf( stderr, "usage: m3_check springMass.csv\n" );
        return 2;
    }
    FILE *in = fopen( argv[1], "r" );
    if ( in == NULL )
    {
        fprintf( stderr, "m3_check: can't read %s\n", argv[1] );
        return 2;
    }

    // The header: where each column is.
    static char line[4096];
    int         column[ M3_COLUMNS ];
    for ( int c = 0 ; c < M3_COLUMNS ; c++ ) column[c] = -1;
    if ( fgets( line, sizeof( line ), in ) != NULL )
    {
        int index = 0;
        for ( char *field = strtok( line, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ), index++ )
        {
            for ( int c = 0 ; c < M3_COLUMNS ; c++ )
            {
                if ( strcmp( field, M3_names[c] ) == 0 ) column[c] = index;
            }
        }
    }
    for ( int c = 0 ; c < M3_COLUMNS ; c++ )
    {
        if ( column[c] < 0 )
        {
            fprintf( stderr, "m3_check: %s has no %s column; run with --joints\n", argv[1], M3_names[c] );
            fclose( in );
            return 2;
        }
    }

    double wn   = sqrt( M3_rate / M3_mass );
    double zeta = M3_damping / ( 2 * sqrt( M3_rate * M3_mass ) );
    double wd   = wn * sqrt( 1 - zeta * zeta );
    double x0   = M3_mass * M3_gravity / M3_rate;

    double worstHeight = 0;
    double worstDisp   = 0;
    double tWorst      = 0;
    double lowest      = 0;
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
        double value[ M3_COLUMNS ];
        bool   whole = true;
        for ( int c = 0 ; c < M3_COLUMNS ; c++ )
        {
            if ( column[c] >= count ) whole = false;
            else value[c] = field[ column[c] ];
        }
        if ( !whole ) continue;

        double t        = value[ M3_TIME ];
        double x        = x0 * exp( -zeta * wn * t ) * ( cos( wd * t ) + zeta * wn / wd * sin( wd * t ) );
        double expected = x - x0;
        double eHeight  = fabs( value[ M3_HEIGHT ] - expected ) / x0;
        double eDisp    = fabs( value[ M3_DISP ] - expected ) / x0;
        if ( eHeight > worstHeight )
        {
            worstHeight = eHeight;
            tWorst      = t;
        }
        if ( eDisp > worstDisp ) worstDisp = eDisp;
        if ( value[ M3_HEIGHT ] < lowest ) lowest = value[ M3_HEIGHT ];
        tEnd = t;
        rows++;
    }
    fclose( in );

    if ( rows < 2 || tEnd <= 0 )
    {
        fprintf( stderr, "m3_check: no run in %s\n", argv[1] );
        return 2;
    }

    bool pass = worstHeight <= M3_tolerance && worstDisp <= M3_tolerance;
    printf( "M3 SpringMass: %d rows over %.3f s; wn %.6f rad/s, zeta %.4f, x0 %.6f m\n", rows, tEnd, wn, zeta, x0 );
    printf( "  lowest   %.6f m, expected %.6f m (the first trough)\n", lowest,
            x0 * exp( -zeta * wn * 3.14159265358979323846 / wd ) * -1 - x0 );
    printf( "  error    height %.3e (worst at t = %.3f s), jGuide.disp %.3e, of x0; tolerance %.0e: %s\n", worstHeight, tWorst, worstDisp,
            M3_tolerance, pass ? "PASS" : "FAIL" );
    return pass ? 0 : 1;
}
