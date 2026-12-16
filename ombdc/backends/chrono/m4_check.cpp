// m4_check.cpp -- milestone M4 (Unreal.md U23): the first driveline.
//
//     m4_check spinUp.csv              Examples/SpinUp.ombd, whose housings are held
//     m4_check --free m4_free.csv      m4_free.ombd, whose housings turn freely
//
// Reads ombd_run's CSV (with --drift) of a run at full throttle from rest,
// closed at 3 s. The engine's torque is linear in its speed w, measured
// relative to the housing: at full throttle 200 N-m at rest falling to 0 at
// 6000 rpm, and closed 0 at rest falling to -60 N-m there. With b1 and b0 the
// two slopes and J the inertia that w sees,
//
//     up to 3 s    w(t) = W (1 - e^(-b1 t / J)),         W = 6000 rpm
//     after        w(t) = w(3) e^(-b0 (t - 3) / J)
//
// With the housings held, J = Je + Jw / r^2, for the crank's Je, the wheel's
// Jw and the gear's ratio r. With them free, nothing outside turns the model,
// so its angular momentum about the crank's axis stays zero. That gives the
// housings' speed c, about the crank's axis, and takes inertia off J:
//
//     c = -(Je + Jw / r) w / (Je + Jw + Jc)
//     J = Je + Jw / r^2 - (Je + Jw / r)^2 / (Je + Jw + Jc)
//
// and the wheel turns at w / r + c. The engine's torque reaching the wrong
// body, the wrong way round, or about the wrong axis breaks all of these.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M4_fullSpeed = 6000.0 * 2 * 3.14159265358979323846 / 60;    // rad/s
static const double M4_pull      = 200.0;    // N-m, at rest, full throttle
static const double M4_drag      = 60.0;     // N-m, at full speed, closed throttle
static const double M4_crank     = 0.2;      // Je, kg-m2
static const double M4_wheel     = 0.8;      // Jw, kg-m2
static const double M4_case      = 7.0;      // Jc, kg-m2: the engine's and the gearbox's
static const double M4_cut       = 3.0;      // s

static const double M4_tolerance = 1e-3;     // speeds, relative to full speed
static const double M4_momentum  = 1e-5;     // angular momentum, relative to the crank's at full speed
static const double M4_drift     = 1e-6;     // m and rad

enum
{
    M4_TIME,
    M4_ENGINE,
    M4_WHEEL,
    M4_DRIFT_POS,
    M4_DRIFT_ROT,
    M4_CASE,                                 // with --free only
    M4_COLUMNS
};

static const char *M4_names[ M4_COLUMNS ] = { "time", "engine_speed", "wheel_speed", "drift.pos", "drift.rot", "case_speed" };

static void M4_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

int main( int argc, char *argv[] )
{
    bool isFree = argc == 3 && strcmp( argv[1], "--free" ) == 0;
    if ( argc != 2 && !isFree )
    {
        fprintf( stderr, "usage: m4_check [--free] model.csv\n" );
        return 2;
    }
    const char *path = argv[ argc - 1 ];
    FILE       *in   = fopen( path, "r" );
    if ( in == NULL )
    {
        fprintf( stderr, "m4_check: can't read %s\n", path );
        return 2;
    }

    // The header: where each column is.
    static char line[4096];
    int         columns = isFree ? M4_COLUMNS : M4_CASE;
    int         column[ M4_COLUMNS ];
    for ( int c = 0 ; c < M4_COLUMNS ; c++ ) column[c] = -1;
    if ( fgets( line, sizeof( line ), in ) != NULL )
    {
        int index = 0;
        for ( char *field = strtok( line, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ), index++ )
        {
            for ( int c = 0 ; c < columns ; c++ )
            {
                if ( strcmp( field, M4_names[c] ) == 0 ) column[c] = index;
            }
        }
    }
    for ( int c = 0 ; c < columns ; c++ )
    {
        if ( column[c] < 0 )
        {
            fprintf( stderr, "m4_check: %s has no %s column; run with --drift\n", path, M4_names[c] );
            fclose( in );
            return 2;
        }
    }

    // The free model's gearbox is in reverse, and its bearings' axis is
    // opposite to the crank's, so it writes the wheel's and housings' speeds
    // with the other sign.
    double ratio  = isFree ? -2.0 : 2.0;
    double sign   = isFree ? -1.0 : 1.0;
    double total  = M4_crank + M4_wheel + M4_case;
    double couple = M4_crank + M4_wheel / ratio;
    double drag   = isFree ? -couple / total : 0.0;  // the housings' speed over the engine's
    double J      = M4_crank + M4_wheel / ( ratio * ratio ) + drag * couple;
    double b1     = M4_pull / M4_fullSpeed;
    double b0     = M4_drag / M4_fullSpeed;
    double wCut   = M4_fullSpeed * ( 1 - exp( -b1 * M4_cut / J ) );

    double worstUp       = 0;
    double worstCut      = 0;
    double worstWheel    = 0;
    double worstCase     = 0;
    double worstMomentum = 0;
    double worstPos      = 0;
    double worstRot      = 0;
    double highest       = 0;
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
        double value[ M4_COLUMNS ] = {};
        bool   whole = true;
        for ( int c = 0 ; c < columns ; c++ )
        {
            if ( column[c] >= count ) whole = false;
            else value[c] = field[ column[c] ];
        }
        if ( !whole ) continue;

        double t        = value[ M4_TIME ];
        bool   isUp     = t <= M4_cut + 1e-9;
        double w        = isUp ? M4_fullSpeed * ( 1 - exp( -b1 * t / J ) ) : wCut * exp( -b0 * ( t - M4_cut ) / J );
        double engine   = value[ M4_ENGINE ];
        double wheel    = sign * value[ M4_WHEEL ];
        double housings = sign * value[ M4_CASE ];
        M4_worst( isUp ? &worstUp : &worstCut, ( engine - w ) / M4_fullSpeed );
        M4_worst( &worstWheel, ( wheel - ( w / ratio + drag * w ) ) / M4_fullSpeed );
        M4_worst( &worstCase, ( housings - drag * w ) / M4_fullSpeed );
        if ( isFree )
        {
            double momentum = M4_crank * ( engine + housings ) + M4_wheel * wheel + M4_case * housings;
            M4_worst( &worstMomentum, momentum / ( M4_crank * M4_fullSpeed ) );
        }
        M4_worst( &worstPos, value[ M4_DRIFT_POS ] );
        M4_worst( &worstRot, value[ M4_DRIFT_ROT ] );
        if ( engine > highest ) highest = engine;
        tEnd = t;
        rows++;
    }
    fclose( in );

    if ( rows < 2 || tEnd <= M4_cut )
    {
        fprintf( stderr, "m4_check: no run past the throttle's cut at %.0f s in %s\n", M4_cut, path );
        return 2;
    }

    bool speeds   = worstUp <= M4_tolerance && worstCut <= M4_tolerance && worstWheel <= M4_tolerance && worstCase <= M4_tolerance;
    bool momentum = worstMomentum <= M4_momentum;
    bool drifts   = worstPos <= M4_drift && worstRot <= M4_drift;
    printf( "M4 %s: %d rows over %.3f s; J %.6f kg-m2, engine up to %.3f rad/s, expected %.3f\n", isFree ? "free housings" : "SpinUp", rows, tEnd, J,
            highest, wCut );
    printf( "  engine   %.3e spinning up, %.3e after the cut, of full speed; tolerance %.0e\n", worstUp, worstCut, M4_tolerance );
    printf( "  wheel    %.3e", worstWheel );
    if ( isFree ) printf( ", housings %.3e", worstCase );
    printf( ": %s\n", speeds ? "PASS" : "FAIL" );
    if ( isFree ) printf( "  momentum %.3e of the crank's at full speed; tolerance %.0e: %s\n", worstMomentum, M4_momentum, momentum ? "PASS" : "FAIL" );
    printf( "  drift    %.3e m, %.3e rad; tolerance %.0e: %s\n", worstPos, worstRot, M4_drift, drifts ? "PASS" : "FAIL" );
    return speeds && momentum && drifts ? 0 : 1;
}
