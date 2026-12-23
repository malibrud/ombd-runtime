// m6_check.cpp -- milestone M6 (Unreal.md U25): the first differential.
//
//     m6_check openDiff.csv            Examples/OpenDiff.ombd, whose housings are held
//     m6_check --free m6_free.csv      m6_free.ombd, whose housings turn on an oblique hinge
//
// Reads ombd_run's CSV of a run at full throttle from rest, closed at 3 s, with
// --drift; m6.bat says why the free model's steps are shorter. The engine's
// torque T is linear in its speed e, measured relative to the housings: at full
// throttle 200 N-m at rest falling to 0 at 6000 rpm, and closed 0 at rest
// falling to -60 N-m there.
//
// With the wheels' speeds L and R and the hinge's C, and the differential's
// law e = r (L + R) / 2 (D225), the kinetic energy is
//
//     1/2 Je (e + x C)^2 + 1/2 JL (L + y C)^2 + 1/2 JR (R + y C)^2 + 1/2 Jc C^2
//
// for the crank's Je, the wheels' JL and JR about their own axis, and the
// rest's Jc about the hinge; x and y are the hinge's components along the
// input's and the outputs' axes. T works only through e. So with M the 3 x 3
// matrix of that energy and g = (r/2, r/2, 0),
//
//     (L, R, C)' = M^-1 g T,   and   e' = T / J,   1/J = g . M^-1 g
//
// T is linear in e, so e is one exponential, and L, R and C are fixed
// multiples of it. Held housings are the same with C = 0. There the wheels'
// speeds are as JR to JL: that is the equal torque of an open differential.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M6_fullSpeed = 6000.0 * 2 * 3.14159265358979323846 / 60;    // rad/s
static const double M6_pull      = 200.0;    // N-m, at rest, full throttle
static const double M6_drag      = 60.0;     // N-m, at full speed, closed throttle
static const double M6_ratio     = 5.0;      // r
static const double M6_crank     = 0.2;      // Je, kg-m2
static const double M6_left      = 1.0;      // JL, kg-m2
static const double M6_right     = 1.5;      // JR, kg-m2
static const double M6_cut       = 3.0;      // s

// m6_free.ombd's hinge, (0.6, 0.8, 0), against an input axis of -x and an
// output axis of +y, and what turns with it apart from the spins above: the
// housings, diag(30, 38, .), and the wheels across their own axis, 0.6 + 0.9.
static const double M6_hingeInput  = -0.6;
static const double M6_hingeOutput = 0.8;
static const double M6_housings    = 0.36 * 30 + 0.64 * 38 + 0.36 * 1.5;

static const double M6_tolerance = 1e-3;     // speeds, relative to full speed: the engine's, or that over r
static const double M6_momentum  = 1e-5;     // angular momentum, relative to the crank's at full speed
static const double M6_drift     = 1e-6;     // m and rad

enum
{
    M6_TIME,
    M6_ENGINE,
    M6_WHEEL_LEFT,
    M6_WHEEL_RIGHT,
    M6_DRIFT_POS,
    M6_DRIFT_ROT,
    M6_CASE,                                 // with --free only
    M6_COLUMNS
};

static const char *M6_names[ M6_COLUMNS ] = { "time", "engine_speed", "left_speed", "right_speed", "drift.pos", "drift.rot", "case_speed" };

static void M6_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

// Solve m x = b, for the first n unknowns, by elimination. m is positive definite.
static void M6_solve( double m[3][3], const double b[3], int n, double x[3] )
{
    double a[3][4];
    for ( int i = 0 ; i < n ; i++ )
    {
        for ( int j = 0 ; j < n ; j++ ) a[i][j] = m[i][j];
        a[i][3] = b[i];
    }
    for ( int p = 0 ; p < n ; p++ )
    {
        for ( int i = 0 ; i < n ; i++ )
        {
            if ( i == p ) continue;
            double f = a[i][p] / a[p][p];
            for ( int j = p ; j < n ; j++ ) a[i][j] -= f * a[p][j];
            a[i][3] -= f * a[p][3];
        }
    }
    for ( int i = 0 ; i < 3 ; i++ ) x[i] = i < n ? a[i][3] / a[i][i] : 0;
}

int main( int argc, char *argv[] )
{
    bool isFree = argc == 3 && strcmp( argv[1], "--free" ) == 0;
    if ( argc != 2 && !isFree )
    {
        fprintf( stderr, "usage: m6_check [--free] model.csv\n" );
        return 2;
    }
    const char *path = argv[ argc - 1 ];
    FILE       *in   = fopen( path, "r" );
    if ( in == NULL )
    {
        fprintf( stderr, "m6_check: can't read %s\n", path );
        return 2;
    }

    // The header: where each column is.
    static char line[4096];
    int         columns = isFree ? M6_COLUMNS : M6_CASE;
    int         column[ M6_COLUMNS ];
    for ( int c = 0 ; c < M6_COLUMNS ; c++ ) column[c] = -1;
    if ( fgets( line, sizeof( line ), in ) != NULL )
    {
        int index = 0;
        for ( char *field = strtok( line, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ), index++ )
        {
            for ( int c = 0 ; c < columns ; c++ )
            {
                if ( strcmp( field, M6_names[c] ) == 0 ) column[c] = index;
            }
        }
    }
    for ( int c = 0 ; c < columns ; c++ )
    {
        if ( column[c] < 0 )
        {
            fprintf( stderr, "m6_check: %s has no %s column; run with --drift\n", path, M6_names[c] );
            fclose( in );
            return 2;
        }
    }

    // The closed form: J, and what L, R and C are of e.
    double x      = M6_hingeInput;
    double y      = M6_hingeOutput;
    double k      = M6_crank * M6_ratio * M6_ratio / 4;
    double kx     = M6_crank * M6_ratio * x / 2;
    double m[3][3] = {
        { k + M6_left, k, kx + M6_left * y },
        { k, k + M6_right, kx + M6_right * y },
        { kx + M6_left * y, kx + M6_right * y, M6_crank * x * x + ( M6_left + M6_right ) * y * y + M6_housings },
    };
    double g[3] = { M6_ratio / 2, M6_ratio / 2, 0 };
    double share[3];
    M6_solve( m, g, isFree ? 3 : 2, share );
    double J = 1 / ( g[0] * share[0] + g[1] * share[1] );
    for ( int i = 0 ; i < 3 ; i++ ) share[i] *= J;

    double b1    = M6_pull / M6_fullSpeed;
    double b0    = M6_drag / M6_fullSpeed;
    double wCut  = M6_fullSpeed * ( 1 - exp( -b1 * M6_cut / J ) );
    double wheel = M6_fullSpeed / M6_ratio;

    double worstUp       = 0;
    double worstCut      = 0;
    double worstLeft     = 0;
    double worstRight    = 0;
    double worstCase     = 0;
    double worstMomentum = 0;
    double worstPos      = 0;
    double worstRot      = 0;
    double highest[3]    = { 0, 0, 0 };
    double tEnd          = 0;
    int    rows          = 0;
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
        double value[ M6_COLUMNS ] = {};
        bool   whole = true;
        for ( int c = 0 ; c < columns ; c++ )
        {
            if ( column[c] >= count ) whole = false;
            else value[c] = field[ column[c] ];
        }
        if ( !whole ) continue;

        double t      = value[ M6_TIME ];
        bool   isUp   = t <= M6_cut + 1e-9;
        double w      = isUp ? M6_fullSpeed * ( 1 - exp( -b1 * t / J ) ) : wCut * exp( -b0 * ( t - M6_cut ) / J );
        double engine = value[ M6_ENGINE ];
        double left   = value[ M6_WHEEL_LEFT ];
        double right  = isFree ? -value[ M6_WHEEL_RIGHT ] : value[ M6_WHEEL_RIGHT ];     // the free model's bearing points along -y
        double hinge  = value[ M6_CASE ];
        M6_worst( isUp ? &worstUp : &worstCut, ( engine - w ) / M6_fullSpeed );
        M6_worst( &worstLeft, ( left - share[0] * w ) / wheel );
        M6_worst( &worstRight, ( right - share[1] * w ) / wheel );
        M6_worst( &worstCase, ( hinge - share[2] * w ) / wheel );
        if ( isFree )
        {
            double momentum = x * M6_crank * ( engine + x * hinge ) + y * ( M6_left * ( left + y * hinge ) + M6_right * ( right + y * hinge ) )
                            + M6_housings * hinge;
            M6_worst( &worstMomentum, momentum / ( M6_crank * M6_fullSpeed ) );
        }
        M6_worst( &worstPos, value[ M6_DRIFT_POS ] );
        M6_worst( &worstRot, value[ M6_DRIFT_ROT ] );
        if ( engine > highest[0] ) highest[0] = engine;
        if ( left > highest[1] ) highest[1] = left;
        if ( right > highest[2] ) highest[2] = right;
        tEnd = t;
        rows++;
    }
    fclose( in );

    if ( rows < 2 || tEnd <= M6_cut )
    {
        fprintf( stderr, "m6_check: no run past the throttle's cut at %.0f s in %s\n", M6_cut, path );
        return 2;
    }

    bool speeds   = worstUp <= M6_tolerance && worstCut <= M6_tolerance && worstLeft <= M6_tolerance && worstRight <= M6_tolerance
                 && worstCase <= M6_tolerance;
    bool momentum = worstMomentum <= M6_momentum;
    bool drifts   = worstPos <= M6_drift && worstRot <= M6_drift;
    printf( "M6 %s: %d rows over %.3f s; J %.6f kg-m2, up to %.3f rad/s at the engine, %.3f and %.3f at the wheels\n",
            isFree ? "free housings" : "OpenDiff", rows, tEnd, J, highest[0], highest[1], highest[2] );
    printf( "  engine   %.3e spinning up, %.3e after the cut, of full speed; tolerance %.0e\n", worstUp, worstCut, M6_tolerance );
    printf( "  wheels   %.3e left, %.3e right", worstLeft, worstRight );
    if ( isFree ) printf( ", housings %.3e", worstCase );
    printf( ": %s\n", speeds ? "PASS" : "FAIL" );
    if ( isFree ) printf( "  momentum %.3e of the crank's at full speed; tolerance %.0e: %s\n", worstMomentum, M6_momentum, momentum ? "PASS" : "FAIL" );
    printf( "  drift    %.3e m, %.3e rad; tolerance %.0e: %s\n", worstPos, worstRot, M6_drift, drifts ? "PASS" : "FAIL" );
    return speeds && momentum && drifts ? 0 : 1;
}
