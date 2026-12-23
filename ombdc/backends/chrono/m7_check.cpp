// m7_check.cpp -- milestone M7 (Unreal.md U26): the first torque converter.
//
//     m7_check TorqueConverter.csv     Examples/TorqueConverter.ombd, whose housings are held
//     m7_check --free m7_free.csv      m7_free.ombd, whose housings turn on an oblique hinge
//     m7_check --sweep m7_sweep.csv    m7_sweep.ombd, whose turbine's speed is prescribed
//
// Reads ombd_run's CSV of a run at full throttle from rest, closed at 4 s, with
// --drift. The converter's curves leave no closed form for the whole run, so
// this integrates D227's law itself, by RK4 at 1e-4 s steps, and
// compares every row. First it checks its own integrator against the one case
// with a closed form: a constant torque T against a constant K with the turbine
// held, where the pump's speed is
//
//     K sqrt(T) tanh( sqrt(T) t / (K J) )
//
// Every speed is relative to the housings. With the pump's P, the turbine's W
// and the hinge's C, and x the hinge's component along the spin axis, the
// kinetic energy is
//
//     1/2 Je (P + x C)^2 + 1/2 Jw (W + x C)^2 + 1/2 Jc C^2
//
// for the crank's Je, the flywheel's Jw about its own axis and the rest's Jc
// about the hinge. The engine's torque and the converter's two work only through P
// and W. So nothing turns the whole about the hinge, its momentum
//
//     Je x (P + x C) + Jw x (W + x C) + Jc C
//
// stays zero, and C follows from P and W. Held housings are the same with C = 0.
//
// The sweep's hinge is along the spin axis, and the turbine turns at a given
// speed over the ground, not the housings. So its two unknowns are P and C, and
// the housings take the opposite of the three torques on the shafts.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M7_fullSpeed = 6000.0 * 2 * 3.14159265358979323846 / 60;    // rad/s
static const double M7_crank     = 0.2;      // Je, kg-m2
static const double M7_wheel     = 2.0;      // Jw, kg-m2
static const double M7_cut       = 4.0;      // s

// m7_free.ombd's hinge, (0.6, 0.8, 0), against a spin axis of -x, and what turns
// with it apart from the spins: the three housings, diag(4, 5, .).
static const double M7_hinge    = -0.6;
static const double M7_housings = 0.36 * 4 + 0.64 * 5;
static const double M7_sweepHousings = 50.0;     // m7_sweep.ombd's, about the spin axis

static const double M7_tolerance = 1e-3;     // speeds, relative to the engine's full speed
static const double M7_momentum  = 1e-5;     // angular momentum, relative to the crank's at full speed
static const double M7_drift     = 1e-6;     // m and rad
static const double M7_closed    = 1e-9;     // the integrator, relative to its closed form

enum M7_Mode { M7_HELD, M7_FREE, M7_SWEEP };

// The law's regions (D227), and the two halves of the first two.
enum { M7_DRIVE, M7_ROLLBACK, M7_COAST, M7_COAST_BACKWARDS, M7_NEITHER, M7_REGIONS };

static const char *M7_regionNames[ M7_REGIONS ] = { "drive", "drive, turbine backwards", "coast", "coast, pump backwards", "neither forward" };

struct M7_Curve
{
    int    count;
    double s[4];
    double v[4];
};

static const M7_Curve M7_capacity = { 4, { 0, 0.5, 0.8, 0.9 }, { 12, 13, 16, 26 } };
static const M7_Curve M7_coast    = { 3, { 0.2, 0.7, 0.95 },   { 15, 20, 40 } };
static const M7_Curve M7_gain     = { 4, { 0, 0.5, 0.8, 0.9 }, { 2.0, 1.5, 1.05, 1.0 } };
static const M7_Curve M7_flat     = { 1, { 0.99 }, { 12 } };

static double M7_read( const M7_Curve *c, double s )
{
    if ( s <= c->s[0] ) return c->v[0];
    for ( int i = 1 ; i < c->count ; i++ )
    {
        if ( s <= c->s[i] ) return c->v[ i - 1 ] + ( c->v[i] - c->v[ i - 1 ] ) * ( s - c->s[ i - 1 ] ) / ( c->s[i] - c->s[ i - 1 ] );
    }
    return c->v[ c->count - 1 ];
}

// What the faster side loses to the slower one: C(s) times its speed squared.
static double M7_through( const M7_Curve *k, double fast, double slow )
{
    double s    = slow / fast;
    double last = k->s[ k->count - 1 ];
    double c    = pow( fast / M7_read( k, s ), 2 );
    return s <= last ? c : c * ( 1 - s ) / ( 1 - last );
}

static int M7_region( double pump, double turbine )
{
    if ( pump <= 0 && turbine <= 0 ) return M7_NEITHER;
    if ( pump >= turbine ) return turbine < 0 ? M7_ROLLBACK : M7_DRIVE;
    return pump < 0 ? M7_COAST_BACKWARDS : M7_COAST;
}

struct M7_Model
{
    M7_Mode         mode;
    const M7_Curve *drive;
    const M7_Curve *coast;
    bool            constant;                // the closed form's: a constant torque, and the turbine held
};

static double M7_engine( const M7_Model *m, bool open, double pump )
{
    if ( m->constant ) return 200;
    double x = pump / M7_fullSpeed;
    x = x < 0 ? 0 : x > 1 ? 1 : x;           // the map clamps
    if ( open ) return 200 * ( 1 - x );
    return m->mode == M7_SWEEP ? -10 : -60 * x;
}

// The turbine's speed over the ground in m7_sweep.ombd.
static double M7_sweep( double t )
{
    return 250 * sin( t );
}

// The hinge's speed, from a total momentum of zero.
static double M7_case( const M7_Model *m, double pump, double turbine )
{
    if ( m->mode != M7_FREE ) return 0;
    double x = M7_hinge;
    return -x * ( M7_crank * pump + M7_wheel * turbine ) / ( M7_housings + x * x * ( M7_crank + M7_wheel ) );
}

// y is the pump's speed and the turbine's, or in a sweep the housings'.
static void M7_rates( const M7_Model *m, double t, bool open, const double y[2], double dy[2] )
{
    double pump      = y[0];
    double turbine   = m->mode == M7_SWEEP ? M7_sweep( t ) - y[1] : y[1];
    double onPump    = M7_engine( m, open, pump );
    double onTurbine = 0;
    int    region    = M7_region( pump, turbine );
    if ( region == M7_DRIVE || region == M7_ROLLBACK )
    {
        double through = M7_through( m->drive, pump, turbine );
        onPump    -= through;
        onTurbine += through * M7_read( &M7_gain, turbine / pump );
    }
    else if ( region != M7_NEITHER )
    {
        double through = M7_through( m->coast, turbine, pump );
        onPump    += through;
        onTurbine -= through;
    }

    if ( m->mode == M7_SWEEP )
    {
        dy[1] = -( onPump + onTurbine ) / M7_sweepHousings;
        dy[0] = onPump / M7_crank - dy[1];
        return;
    }

    // Je (P' + x C') = onPump and Jw (W' + x C') = onTurbine, less what the hinge
    // takes: the momentum's rate gives C' = -x (onPump + onTurbine) / Jc.
    double x     = m->mode == M7_FREE ? M7_hinge : 0;
    double hinge = -x * ( onPump + onTurbine ) / M7_housings;
    dy[0] = onPump / M7_crank - x * hinge;
    dy[1] = m->constant ? 0 : onTurbine / M7_wheel - x * hinge;
}

static void M7_step( const M7_Model *m, double t, double h, bool open, double y[2] )
{
    static const double at[4]     = { 0, 0.5, 0.5, 1 };
    static const double weight[4] = { 1, 2, 2, 1 };
    double sum[2]  = { 0, 0 };
    double rate[2] = { 0, 0 };
    for ( int k = 0 ; k < 4 ; k++ )
    {
        double z[2] = { y[0] + at[k] * h * rate[0], y[1] + at[k] * h * rate[1] };
        M7_rates( m, t + at[k] * h, open, z, rate );
        for ( int i = 0 ; i < 2 ; i++ ) sum[i] += weight[k] * rate[i];
    }
    for ( int i = 0 ; i < 2 ; i++ ) y[i] += h / 6 * sum[i];
}

static void M7_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

static bool M7_report( const char *what, double worst, double limit )
{
    bool ok = worst <= limit;
    printf( "  %-34s %.3g (limit %.3g) %s\n", what, worst, limit, ok ? "ok" : "FAILED" );
    return ok;
}

static bool M7_checkIntegrator( void )
{
    M7_Model m     = { M7_HELD, &M7_flat, &M7_flat, true };
    double   y[2]  = { 0, 0 };
    double   h     = 1e-4;
    double   root  = sqrt( 200.0 );
    double   worst = 0;
    for ( int n = 0 ; n < 10000 ; n++ )
    {
        M7_step( &m, n * h, h, true, y );
        double exact = 12 * root * tanh( root * ( n + 1 ) * h / ( 12 * M7_crank ) );
        M7_worst( &worst, ( y[0] - exact ) / ( 12 * root ) );
    }
    return M7_report( "this check against its closed form", worst, M7_closed );
}

enum { M7_TIME, M7_PUMP, M7_TURBINE, M7_DRIFT_POS, M7_DRIFT_ROT, M7_CASE, M7_COLUMNS };

static const char *M7_names[ M7_COLUMNS ] = { "time", "pump_speed", "turbine_speed", "drift.pos", "drift.rot", "case_speed" };

int main( int argc, char **argv )
{
    M7_Mode mode = argc > 1 && strcmp( argv[1], "--free" ) == 0 ? M7_FREE : argc > 1 && strcmp( argv[1], "--sweep" ) == 0 ? M7_SWEEP : M7_HELD;
    if ( argc != ( mode == M7_HELD ? 2 : 3 ) )
    {
        fprintf( stderr, "usage: m7_check [--free | --sweep] <run>.csv\n" );
        return 2;
    }
    const char *path = argv[ argc - 1 ];
    FILE       *in   = fopen( path, "r" );
    char        line[1024];
    if ( in == NULL || fgets( line, sizeof( line ), in ) == NULL )
    {
        fprintf( stderr, "m7_check: can't read %s\n", path );
        return 2;
    }

    int column[ M7_COLUMNS ];
    for ( int c = 0 ; c < M7_COLUMNS ; c++ ) column[c] = -1;
    int count = 0;
    for ( char *name = strtok( line, ",\r\n" ) ; name != NULL ; name = strtok( NULL, ",\r\n" ), count++ )
    {
        for ( int c = 0 ; c < M7_COLUMNS ; c++ )
        {
            if ( strcmp( name, M7_names[c] ) == 0 ) column[c] = count;
        }
    }
    for ( int c = 0 ; c < M7_COLUMNS ; c++ )
    {
        if ( column[c] >= 0 || ( c == M7_CASE && mode == M7_HELD ) ) continue;
        fprintf( stderr, "m7_check: %s has no column '%s'\n", path, M7_names[c] );
        return 2;
    }

    M7_Model m = { mode, &M7_capacity, mode == M7_HELD ? &M7_capacity : &M7_coast, false };
    printf( "m7_check: %s\n", path );
    bool ok = M7_checkIntegrator();

    double y[2]                 = { 0, 0 };
    double now                  = 0;
    int    rows                 = 0;
    int    visits[ M7_REGIONS ] = { 0 };
    double worstPump = 0, worstTurbine = 0, worstCase = 0, worstMomentum = 0, worstDrift = 0;
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        double value[ M7_COLUMNS ] = { 0 };
        int    n = 0;
        for ( char *cell = strtok( line, ",\r\n" ) ; cell != NULL ; cell = strtok( NULL, ",\r\n" ), n++ )
        {
            for ( int c = 0 ; c < M7_COLUMNS ; c++ )
            {
                if ( column[c] == n ) value[c] = atof( cell );
            }
        }
        if ( n != count )
        {
            fprintf( stderr, "m7_check: row %d of %s has %d columns, not %d\n", rows + 1, path, n, count );
            return 2;
        }

        // Up to this row, in whole steps. The cut falls on a row, so on a step too.
        double span  = value[ M7_TIME ] - now;
        int    steps = (int)ceil( span / 1e-4 - 1e-6 );
        bool   open  = now < M7_cut - 1e-6;
        for ( int k = 0 ; k < steps ; k++ ) M7_step( &m, now + k * span / steps, span / steps, open, y );
        now = value[ M7_TIME ];

        double hinge   = mode == M7_SWEEP ? y[1] : M7_case( &m, y[0], y[1] );
        double turbine = mode == M7_SWEEP ? M7_sweep( now ) - hinge : y[1];
        double P     = value[ M7_PUMP ];
        double W     = value[ M7_TURBINE ];
        double C     = value[ M7_CASE ];
        M7_worst( &worstPump, ( P - y[0] ) / M7_fullSpeed );
        M7_worst( &worstTurbine, ( W - turbine ) / M7_fullSpeed );
        M7_worst( &worstCase, ( C - hinge ) / M7_fullSpeed );
        double momentum = M7_hinge * ( M7_crank * ( P + M7_hinge * C ) + M7_wheel * ( W + M7_hinge * C ) ) + M7_housings * C;
        if ( mode == M7_FREE ) M7_worst( &worstMomentum, momentum / ( M7_crank * M7_fullSpeed ) );
        M7_worst( &worstDrift, value[ M7_DRIFT_POS ] );
        M7_worst( &worstDrift, value[ M7_DRIFT_ROT ] );
        visits[ M7_region( P, W ) ]++;
        rows++;
    }
    fclose( in );
    if ( rows < 100 || now < M7_cut + 1 )
    {
        fprintf( stderr, "m7_check: %s stops at %g s, too soon to tell\n", path, now );
        return 2;
    }

    ok = M7_report( "pump speed / full speed", worstPump, M7_tolerance ) && ok;
    ok = M7_report( "turbine speed / full speed", worstTurbine, M7_tolerance ) && ok;
    if ( mode != M7_HELD ) ok = M7_report( "housings' speed / full speed", worstCase, M7_tolerance ) && ok;
    if ( mode == M7_FREE )
    {
        ok = M7_report( "angular momentum / the crank's", worstMomentum, M7_momentum ) && ok;
    }
    ok = M7_report( "joint drift (m, rad)", worstDrift, M7_drift ) && ok;

    // A run that never coasts, say, has not tested coasting.
    for ( int r = 0 ; r < M7_REGIONS ; r++ )
    {
        bool needed = r == M7_DRIVE || r == M7_COAST || mode == M7_SWEEP;
        if ( !needed ) continue;
        printf( "  %-34s %d rows %s\n", M7_regionNames[r], visits[r], visits[r] >= 10 ? "ok" : "FAILED" );
        ok = ok && visits[r] >= 10;
    }
    printf( "m7_check: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
