// m5_check.cpp -- milestone M5 (Unreal.md U24): the first bushing.
//
//     m5_check engineMount.csv         Examples/EngineMount.ombd: an engine on one soft mount
//     m5_check --free m5_free.csv      m5_free.ombd: an engine and a subframe, floating free
//
// Reads ombd_run's CSV of a run at full throttle from rest.
//
// EngineMount has a closed form. The mount is at the case's cg and unloaded at
// the start, and then a constant load acts: gravity on the height, and the
// engine's reaction, -200 N-m, on the roll. Each is a damped oscillator alone,
//
//     x(t) = X (1 - e^(-z n t) (cos d t + (z n / d) sin d t)),   d = n sqrt(1 - z^2)
//
// about its static deflection X = load / k, with n = sqrt(k / m), z = c / (2 sqrt(k m)).
// The crank turns at 200 t / J, less the case's own rate of roll (D223).
//
// m5_free has none, so this integrates D224's law itself, in the plane the
// model moves in, with a fourth-order Runge-Kutta and a small step. It shares
// no code with the back end. The momentum is checked apart from that: nothing
// outside acts on the model, so it stays zero, linear and angular.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M5_tolerance = 1e-3;     // relative to the static deflection, or to the largest motion
static const double M5_momentum  = 1e-5;     // relative to the crank's angular momentum, or that over 1 m
static const double M5_pi        = 3.14159265358979323846;

static void M5_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

//////////////////////////////////////////////////////////////////////////////
// The CSV
//////////////////////////////////////////////////////////////////////////////

enum { M5_MAX_COLUMNS = 64 };

static bool tryReadHeader( FILE *in, const char *path, const char *const *names, int count, int *column )
{
    static char line[4096];
    for ( int c = 0 ; c < count ; c++ ) column[c] = -1;
    if ( fgets( line, sizeof( line ), in ) != NULL )
    {
        int index = 0;
        for ( char *field = strtok( line, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ), index++ )
        {
            for ( int c = 0 ; c < count ; c++ )
            {
                if ( strcmp( field, names[c] ) == 0 ) column[c] = index;
            }
        }
    }
    for ( int c = 0 ; c < count ; c++ )
    {
        if ( column[c] >= 0 ) continue;
        fprintf( stderr, "m5_check: %s has no %s column\n", path, names[c] );
        return false;
    }
    return true;
}

// The next whole row's wanted columns, in order. False at the end.
static bool tryReadRow( FILE *in, const int *column, int count, double *value )
{
    static char line[4096];
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        double field[ M5_MAX_COLUMNS ];
        int    fields = 0;
        char  *p      = line;
        while ( fields < M5_MAX_COLUMNS )
        {
            char *end = NULL;
            field[ fields++ ] = strtod( p, &end );
            p = strchr( end, ',' );
            if ( p == NULL ) break;
            p++;
        }
        bool whole = true;
        for ( int c = 0 ; c < count ; c++ )
        {
            if ( column[c] >= fields ) whole = false;
            else value[c] = field[ column[c] ];
        }
        if ( whole ) return true;
    }
    return false;
}

//////////////////////////////////////////////////////////////////////////////
// EngineMount: the closed form
//////////////////////////////////////////////////////////////////////////////

struct Oscillator
{
    double rest;                             // the static deflection
    double n, z, d;
};

static Oscillator Oscillator_make( double load, double m, double k, double c )
{
    Oscillator o;
    o.rest = load / k;
    o.n    = sqrt( k / m );
    o.z    = c / ( 2 * sqrt( k * m ) );
    o.d    = o.n * sqrt( 1 - o.z * o.z );
    return o;
}

static double Oscillator_at( const Oscillator *o, double t )
{
    return o->rest * ( 1 - exp( -o->z * o->n * t ) * ( cos( o->d * t ) + o->z * o->n / o->d * sin( o->d * t ) ) );
}

static double Oscillator_rate( const Oscillator *o, double t )
{
    return o->rest * exp( -o->z * o->n * t ) * o->n * o->n / o->d * sin( o->d * t );
}

static int M5_mount( FILE *in, const char *path )
{
    static const char *const names[4] = { "time", "height", "roll", "speed" };
    static const double      torque   = 200;     // N-m
    static const double      rotor    = 2;       // kg-m2

    int column[4];
    if ( !tryReadHeader( in, path, names, 4, column ) ) return 2;
    Oscillator sag  = Oscillator_make( -9.81 * 130, 130, 208000, 1040 );
    Oscillator roll = Oscillator_make( -torque, 6, 3750, 30 );

    double worstSag   = 0;
    double worstRoll  = 0;
    double worstSpeed = 0;
    double value[4];
    double tEnd       = 0;
    int    rows       = 0;
    while ( tryReadRow( in, column, 4, value ) )
    {
        double t = value[0];
        M5_worst( &worstSag, ( value[1] - Oscillator_at( &sag, t ) ) / sag.rest );
        M5_worst( &worstRoll, ( value[2] - Oscillator_at( &roll, t ) ) / roll.rest );
        M5_worst( &worstSpeed, ( value[3] - ( torque * t / rotor - Oscillator_rate( &roll, t ) ) ) / ( roll.n * roll.rest ) );
        tEnd = t;
        rows++;
    }
    if ( rows < 2 || tEnd * roll.n < 2 * M5_pi )
    {
        fprintf( stderr, "m5_check: no whole period of roll in %s\n", path );
        return 2;
    }

    bool pass = worstSag <= M5_tolerance && worstRoll <= M5_tolerance && worstSpeed <= M5_tolerance;
    printf( "M5 EngineMount: %d rows over %.3f s; static sag %.3f mm at %.0f rad/s, static roll %.3f deg at %.0f rad/s\n", rows, tEnd,
            -1000 * sag.rest, sag.n, -roll.rest * 180 / M5_pi, roll.n );
    printf( "  sag %.3e, roll %.3e, crank speed %.3e, of the static deflections; tolerance %.0e: %s\n", worstSag, worstRoll, worstSpeed,
            M5_tolerance, pass ? "PASS" : "FAIL" );
    return pass ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// m5_free: D224's law in the plane
//////////////////////////////////////////////////////////////////////////////

struct Vec
{
    double x, y;
};

static Vec    Vec_add( Vec a, Vec b )         { Vec r = { a.x + b.x, a.y + b.y }; return r; }
static Vec    Vec_subtract( Vec a, Vec b )    { Vec r = { a.x - b.x, a.y - b.y }; return r; }
static Vec    Vec_turn( Vec a, double angle ) { Vec r = { cos( angle ) * a.x - sin( angle ) * a.y, sin( angle ) * a.x + cos( angle ) * a.y }; return r; }
static Vec    Vec_spin( double w, Vec a )     { Vec r = { -w * a.y, w * a.x }; return r; }      // w z x a
static double Vec_cross( Vec a, Vec b )       { return a.x * b.y - a.y * b.x; }

// The numbers of m5_free.ombd. Body 0 is the subframe, the mount's left body, and 1 the engine's case.
static const double M5_mass[2]    = { 60, 130 };
static const double M5_inertia[2] = { 6, 9 };
static const Vec    M5_cg[2]      = { { 0, 0 }, { 0.5, 0.2 } };
static const Vec    M5_mountAt    = { 0.3, -0.1 };
static const double M5_angle      = 30 * 3.14159265358979323846 / 180;
static const Vec    M5_spring     = { 2000, 8000 };
static const Vec    M5_damper     = { 60, 200 };
static const double M5_springTurn = 400;
static const double M5_damperTurn = 8;
static const double M5_torque     = 100;
static const double M5_rotor      = 2;

// x, y and angle of each body, then their rates.
enum { M5_STATES = 12 };

static void M5_derivative( const double *s, double *rate )
{
    Vec    position[2], velocity[2], arm[2];
    double angle[2], spin[2];
    for ( int i = 0 ; i < 2 ; i++ )
    {
        position[i].x = s[ 3 * i ];
        position[i].y = s[ 3 * i + 1 ];
        angle[i]      = s[ 3 * i + 2 ];
        velocity[i].x = s[ 6 + 3 * i ];
        velocity[i].y = s[ 6 + 3 * i + 1 ];
        spin[i]       = s[ 6 + 3 * i + 2 ];
        arm[i]        = Vec_turn( Vec_subtract( M5_mountAt, M5_cg[i] ), angle[i] );
    }

    Vec    point  = Vec_add( position[1], arm[1] );                  // the right copy's origin
    Vec    reach  = Vec_subtract( point, position[0] );              // to it from the left body
    double axes   = angle[0] + M5_angle;                             // the left copy's
    Vec    moved  = Vec_turn( Vec_subtract( reach, arm[0] ), -axes );
    Vec    seen   = Vec_subtract( Vec_add( velocity[1], Vec_spin( spin[1], arm[1] ) ), Vec_add( velocity[0], Vec_spin( spin[0], reach ) ) );
    Vec    moving = Vec_turn( seen, -axes );
    Vec    local  = { -( M5_spring.x * moved.x + M5_damper.x * moving.x ), -( M5_spring.y * moved.y + M5_damper.y * moving.y ) };
    Vec    force  = Vec_turn( local, axes );                         // on the right body
    double torque = -( M5_springTurn * ( angle[1] - angle[0] ) + M5_damperTurn * ( spin[1] - spin[0] ) );

    memcpy( rate, s + 6, 6 * sizeof( double ) );
    rate[6]  = -force.x / M5_mass[0];
    rate[7]  = -force.y / M5_mass[0];
    rate[8]  = ( -torque - Vec_cross( reach, force ) ) / M5_inertia[0];
    rate[9]  = force.x / M5_mass[1];
    rate[10] = force.y / M5_mass[1];
    rate[11] = ( torque + Vec_cross( arm[1], force ) - M5_torque ) / M5_inertia[1];
}

static void M5_step( double *s, double h )
{
    static const double at[4]     = { 0, 0.5, 0.5, 1 };
    static const double weight[4] = { 1.0 / 6, 1.0 / 3, 1.0 / 3, 1.0 / 6 };
    double k[M5_STATES] = {};
    double next[M5_STATES];
    memcpy( next, s, sizeof( next ) );
    for ( int stage = 0 ; stage < 4 ; stage++ )
    {
        double probe[M5_STATES];
        for ( int i = 0 ; i < M5_STATES ; i++ ) probe[i] = s[i] + h * at[stage] * k[i];
        M5_derivative( probe, k );
        for ( int i = 0 ; i < M5_STATES ; i++ ) next[i] += h * weight[stage] * k[i];
    }
    memcpy( s, next, sizeof( next ) );
}

static int M5_free( FILE *in, const char *path )
{
    static const char *const names[] =
    {
        "time",
        "bSub.cg.pos.x", "bSub.cg.pos.y", "bSub.cg.vel.x", "bSub.cg.vel.y",
        "bSub.arm.pos.x", "bSub.arm.pos.y", "bSub.arm.vel.x", "bSub.arm.vel.y",
        "engine.case.cg.pos.x", "engine.case.cg.pos.y", "engine.case.cg.vel.x", "engine.case.cg.vel.y",
        "engine.case.arm.pos.x", "engine.case.arm.pos.y", "engine.case.arm.vel.x", "engine.case.arm.vel.y",
        "engine.crank.speed",
    };
    enum { COUNT = sizeof( names ) / sizeof( names[0] ) };
    int column[COUNT];
    if ( !tryReadHeader( in, path, names, COUNT, column ) ) return 2;

    const double h = 1e-4;
    double s[M5_STATES] = { M5_cg[0].x, M5_cg[0].y, 0, M5_cg[1].x, M5_cg[1].y, 0 };
    long   step = 0;

    double value[COUNT];
    double worstPlace   = 0;                 // m
    double worstTurn    = 0;                 // rad
    double worstLinear  = 0;                 // kg-m/s
    double worstAngular = 0;                 // kg-m2/s
    double worstCrank   = 0;                 // rad/s
    double far          = 0;                 // how far a cg moved, m
    double turned       = 0;                 // how far a body turned, rad
    double stretch      = 0;                 // how far the mount moved, m
    double tEnd         = 0;
    int    rows         = 0;
    while ( tryReadRow( in, column, COUNT, value ) )
    {
        double t = value[0];
        while ( step < (long)floor( t / h + 0.5 ) )
        {
            M5_step( s, h );
            step++;
        }

        Vec    linear  = { 0, 0 };
        double angular = 0;
        double spin    = 0;
        Vec    copy[2];
        for ( int i = 0 ; i < 2 ; i++ )
        {
            const double *v = value + 1 + 8 * i;
            Vec cg       = { v[0], v[1] };
            Vec velocity = { v[2], v[3] };
            Vec arm      = { v[4] - v[0], v[5] - v[1] };             // 1 m long
            Vec armRate  = { v[6] - v[2], v[7] - v[3] };
            double angle = atan2( arm.y, arm.x );
            spin = Vec_cross( arm, armRate );

            M5_worst( &worstPlace, cg.x - s[ 3 * i ] );
            M5_worst( &worstPlace, cg.y - s[ 3 * i + 1 ] );
            M5_worst( &worstTurn, remainder( angle - s[ 3 * i + 2 ], 2 * M5_pi ) );
            M5_worst( &far, cg.x - M5_cg[i].x );
            M5_worst( &far, cg.y - M5_cg[i].y );
            M5_worst( &turned, s[ 3 * i + 2 ] );

            linear.x += M5_mass[i] * velocity.x;
            linear.y += M5_mass[i] * velocity.y;
            angular  += M5_mass[i] * Vec_cross( cg, velocity ) + M5_inertia[i] * spin;
            copy[i]   = Vec_add( cg, Vec_turn( Vec_subtract( M5_mountAt, M5_cg[i] ), angle ) );
        }
        angular += M5_rotor * ( value[ COUNT - 1 ] + spin );         // the crank's speed is relative to the case (D223)
        M5_worst( &worstLinear, linear.x );
        M5_worst( &worstLinear, linear.y );
        M5_worst( &worstAngular, angular );
        M5_worst( &worstCrank, value[ COUNT - 1 ] + spin - M5_torque * t / M5_rotor );
        M5_worst( &stretch, hypot( copy[1].x - copy[0].x, copy[1].y - copy[0].y ) );
        tEnd = t;
        rows++;
    }
    double crank = M5_torque * tEnd;                                 // its angular momentum, at the end
    if ( rows < 2 || !( stretch > 0.01 ) || !( turned > 0.1 ) )
    {
        fprintf( stderr, "m5_check: the mount in %s hardly moves (%.4f m, %.4f rad), so this shows nothing\n", path, stretch, turned );
        return 2;
    }

    bool motion   = worstPlace <= M5_tolerance * far && worstTurn <= M5_tolerance * turned && worstCrank <= M5_tolerance * crank / M5_rotor;
    bool momentum = worstLinear <= M5_momentum * crank && worstAngular <= M5_momentum * crank;
    printf( "M5 free pair: %d rows over %.3f s; the mount moves %.1f mm, the bodies %.3f m and %.1f deg\n", rows, tEnd, 1000 * stretch, far,
            turned * 180 / M5_pi );
    printf( "  motion   %.3e of the distance, %.3e of the turn; tolerance %.0e: %s\n", worstPlace / far, worstTurn / turned, M5_tolerance,
            motion ? "PASS" : "FAIL" );
    printf( "  momentum %.3e linear, %.3e angular, of the crank's; tolerance %.0e: %s\n", worstLinear / crank, worstAngular / crank, M5_momentum,
            momentum ? "PASS" : "FAIL" );
    return motion && momentum ? 0 : 1;
}

int main( int argc, char *argv[] )
{
    bool isFree = argc == 3 && strcmp( argv[1], "--free" ) == 0;
    if ( argc != 2 && !isFree )
    {
        fprintf( stderr, "usage: m5_check [--free] model.csv\n" );
        return 2;
    }
    const char *path = argv[ argc - 1 ];
    FILE       *in   = fopen( path, "r" );
    if ( in == NULL )
    {
        fprintf( stderr, "m5_check: can't read %s\n", path );
        return 2;
    }
    int status = isFree ? M5_free( in, path ) : M5_mount( in, path );
    fclose( in );
    return status;
}
