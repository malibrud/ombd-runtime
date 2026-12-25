// m9_check.cpp -- milestone M9 (Unreal.md U28): the first controllers, and gears that shift.
//
//     m9_check AutoShift.csv             Examples/AutoShift.ombd
//     m9_check --free m9_free.csv        m9_free.ombd, whose housing turns on an oblique hinge
//     m9_check --lockup m9_lockup.csv    m9_lockup.ombd, a lock-up that an fsm closes and opens
//     m9_check --pair m9_pair.csv        m9_pair.ombd, three fsms that read each other
//
// Reads ombd_run's CSV of a run with the inputs that m9.bat gives; the first three
// with --drift. The rows may fall anywhere: they needn't be at samples.
//
// The first three are compared with a separate integration. The controllers sample
// at their own times, from the values before each instant (D231), and between two
// samples the one device, a transmission or a clutch, either slips at its whole
// capacity or holds its two sides together, by whatever torque that takes (D76,
// D232). When a slip reaches zero, the integration stops there and starts again.
// AutoShift's rates are constant between two events, so for it this is exact, but
// for rounding; its first three gears are also worked out by hand, below.
//
// Every row's gear and states must be the same as here, with none excused.
//
// The unknowns are the input's and the output's speeds relative to the housing,
// about the spin axis, then the housing's own C about its hinge. With x the
// hinge's component along the spin axis, the momentum about the hinge,
//
//     the sum of Ji x (qi + x C) + Jc C
//
// stays zero, since everything works between the parts.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum M9_Mode { M9_EXAMPLE, M9_FREE, M9_LOCKUP, M9_PAIR };
enum { M9_SPEEDS = 3, M9_LOGS = 3 };

static const double M9_speedLimit    = 1e-3;     // relative to the run's highest speed
static const double M9_exactLimit    = 1e-4;     // likewise, for AutoShift: a gear that takes hold winds up the friction's spring (U27)
static const double M9_settledLimit  = 1e-6;     // likewise, 0.1 s after a gear last took hold
static const double M9_momentumLimit = 1e-5;     // relative to the engine's at its highest speed
static const double M9_driftLimit    = 1e-6;     // m and rad
static const double M9_ownLimit      = 1e-9;     // this check's integrator, against the hand-worked form
static const double M9_rpm           = 2 * 3.14159265358979323846 / 60;

//////////////////////////////////////////////////////////////////////////////
// The models
//////////////////////////////////////////////////////////////////////////////

struct M9_Change
{
    double at;
    double throttle;
};

struct M9_Model
{
    M9_Mode     mode;
    double      inertia[2];                  // the input's side, and the output's
    double      along;                       // x
    double      housing;                     // Jc, or 0 when it's held
    double      capacity;
    int         gears;
    double      ratios[3];
    double      up[2], down[2];              // rad/s
    int         changeCount;
    M9_Change   changes[8];                  // as m9.bat gives them
    const char *columns[ M9_SPEEDS ];        // the CSV's names for the speeds, and the housing's
    double      sign[ M9_SPEEDS ];           // which way each reads
    const char *logs[ M9_LOGS ];             // and for what the controllers hold
};

static const M9_Model M9_models[4] =
{
    {
        M9_EXAMPLE, { 0.2, 4.0 }, 0, 0, 150, 3, { 4, 2, 1 }, { 480 * M9_rpm, 980 * M9_rpm }, { 300 * M9_rpm, 680 * M9_rpm },
        0, {}, { "engine_speed", "wheel_speed" }, { 1, 1 }, { "shifter.gear", "governor.cutting", "foot.pedal" },
    },
    {   // the hinge is (0.6, 0.8, 0), and the speeds here are about -x, as the engine's is
        M9_FREE, { 0.5, 1.0 }, -0.6, 0.36 * ( 4 + 1 ) + 0.64 * ( 5 + 1.2 + 0.6 ), 20, 3, { 3, 1.8, -1.2 }, { 40, 90 }, { 5, 10 },
        3, { { 0, 1 }, { 1.5, 0 }, { 5.5, 0.3 } }, { "crank_speed", "wheel_speed", "case_speed" }, { 1, -1, 1 }, { "shifter.gear" },
    },
    {
        M9_LOCKUP, { 0.2, 2.0 }, 0, 0, 250, 1, { 1 }, {}, {},
        4, { { 0, 1 }, { 2, 0.5 }, { 4, 1 }, { 5, 0.6 } }, { "pump_speed", "turbine_speed" }, { 1, 1 }, { "lockupCtl.locked" },
    },
    { M9_PAIR, {}, 0, 0, 0, 0, {}, {}, {}, 0, {}, {}, {}, { "fast.number", "slow.gap", "echo.said" } },
};

struct M9_Curve
{
    double s[4];
    double v[4];
};

static const M9_Curve M9_converter = { { 0, 0.5, 0.8, 0.9 }, { 12, 13, 16, 26 } };
static const M9_Curve M9_gain      = { { 0, 0.5, 0.8, 0.9 }, { 2.0, 1.5, 1.05, 1.0 } };

static double M9_read( const M9_Curve *c, double s )
{
    if ( s <= c->s[0] ) return c->v[0];
    for ( int i = 1 ; i < 4 ; i++ )
    {
        if ( s <= c->s[i] ) return c->v[ i - 1 ] + ( c->v[i] - c->v[ i - 1 ] ) * ( s - c->s[ i - 1 ] ) / ( c->s[i] - c->s[ i - 1 ] );
    }
    return c->v[3];
}

// What the faster side loses to the slower one (D227).
static double M9_through( double fast, double slow )
{
    double s = slow / fast;
    double c = pow( fast / M9_read( &M9_converter, s ), 2 );
    return s <= 0.9 ? c : c * ( 1 - s ) / 0.1;
}

//////////////////////////////////////////////////////////////////////////////
// The motion between two samples
//////////////////////////////////////////////////////////////////////////////

struct M9_State
{
    double    q[ M9_SPEEDS ];
    int       slips;                         // which way the device slips, or 0 while it holds
    double    settled;                       // s since it last took hold
    double    ratio;
    double    limit;
    double    throttle;                      // as the engine gets it
    int       held[ M9_LOGS ];               // the controllers' states, or gear
    long long taken[ M9_LOGS ];              // how many samples each has taken
};

// The torques on the two sides from all but the device.
static void M9_torques( const M9_Model *m, const M9_State *s, const double q[ M9_SPEEDS ], double out[2] )
{
    out[1] = 0;
    if ( m->mode == M9_EXAMPLE ) out[0] = -60 + 160 * s->throttle;
    if ( m->mode == M9_FREE )    out[0] = -10 + 70 * s->throttle;
    if ( m->mode != M9_LOCKUP ) return;

    double x = q[0] / ( 6000 * M9_rpm );
    x = x < 0 ? 0 : x > 1 ? 1 : x;
    out[0] = s->throttle * 200 * ( 1 - x ) - ( 1 - s->throttle ) * 60 * x;
    if ( q[0] >= q[1] && q[0] > 0 )
    {
        double through = M9_through( q[0], q[1] );
        out[0] -= through;
        out[1] += through * M9_read( &M9_gain, q[1] / q[0] );
    }
    else if ( q[1] > q[0] && q[1] > 0 )
    {
        double through = M9_through( q[1], q[0] );
        out[0] += through;
        out[1] -= through;
    }
}

static double M9_slip( const M9_State *s, const double q[ M9_SPEEDS ] )
{
    return q[0] - s->ratio * q[1];
}

// The rates with torque T through the device. The housing's momentum stays zero,
// so its rate follows from the other two.
static void M9_rates( const M9_Model *m, const double torque[2], double ratio, double T, double rate[ M9_SPEEDS ] )
{
    // Each side: Ji (qi' + x C') = Qi. Then the sum of x Qi + Jc C' is 0.
    double Q[2] = { torque[0] - T, torque[1] + ratio * T };
    rate[2] = m->housing > 0 ? -m->along * ( Q[0] + Q[1] ) / m->housing : 0;
    for ( int i = 0 ; i < 2 ; i++ ) rate[i] = Q[i] / m->inertia[i] - m->along * rate[2];
}

// The torque that keeps the slip as it is: the slip's rate is linear in it.
static double M9_hold( const M9_Model *m, const M9_State *s, const double q[ M9_SPEEDS ] )
{
    double torque[2], none[ M9_SPEEDS ], one[ M9_SPEEDS ];
    M9_torques( m, s, q, torque );
    M9_rates( m, torque, s->ratio, 0, none );
    M9_rates( m, torque, s->ratio, 1, one );
    return M9_slip( s, none ) / ( M9_slip( s, none ) - M9_slip( s, one ) );
}

static void M9_step( const M9_Model *m, const M9_State *s, double h, double out[ M9_SPEEDS ] )
{
    static const double at[4]     = { 0, 0.5, 0.5, 1 };
    static const double weight[4] = { 1, 2, 2, 1 };
    double sum[ M9_SPEEDS ]  = { 0 };
    double rate[ M9_SPEEDS ] = { 0 };
    for ( int k = 0 ; k < 4 ; k++ )
    {
        double z[ M9_SPEEDS ], torque[2];
        for ( int i = 0 ; i < M9_SPEEDS ; i++ ) z[i] = s->q[i] + at[k] * h * rate[i];
        M9_torques( m, s, z, torque );
        M9_rates( m, torque, s->ratio, s->limit == 0 ? 0 : s->slips != 0 ? s->slips * s->limit : M9_hold( m, s, z ), rate );
        for ( int i = 0 ; i < M9_SPEEDS ; i++ ) sum[i] += weight[k] * rate[i];
    }
    for ( int i = 0 ; i < M9_SPEEDS ; i++ ) out[i] = s->q[i] + h / 6 * sum[i];
}

// Go on by h, with the controllers' outputs as they are.
static void M9_coast( const M9_Model *m, double h, M9_State *s )
{
    int steps = (int)ceil( h / 1e-3 - 1e-6 );
    for ( int k = 0 ; k < steps ; k++ )
    {
        double left = h / steps;
        for ( int events = 0 ; left > 0 && events < 20 ; events++ )
        {
            if ( s->slips == 0 && s->limit > 0 )
            {
                double hold = M9_hold( m, s, s->q );
                if ( fabs( hold ) > s->limit ) s->slips = hold > 0 ? 1 : -1;
            }
            double next[ M9_SPEEDS ];
            double step = left;
            bool   met  = false;
            M9_step( m, s, step, next );
            if ( s->slips != 0 && M9_slip( s, next ) * s->slips <= 0 )
            {
                double low = 0, high = step;
                for ( int b = 0 ; b < 60 ; b++ )
                {
                    double middle = 0.5 * ( low + high );
                    M9_step( m, s, middle, next );
                    if ( M9_slip( s, next ) * s->slips > 0 ) low = middle;
                    else                                     high = middle;
                }
                step = high;
                met  = true;
                M9_step( m, s, step, next );
            }
            memcpy( s->q, next, sizeof( next ) );
            if ( met ) s->slips = 0;
            left -= step;
            s->settled = met || s->slips != 0 ? 0 : s->settled + step;
        }
    }
}

//////////////////////////////////////////////////////////////////////////////
// The controllers
//////////////////////////////////////////////////////////////////////////////

// Each controller's period, in the order of the model's logs.
static double M9_period( const M9_Model *m, int i )
{
    static const double periods[4][ M9_LOGS ] = { { 0.02, 0.01, 0.1 }, { 0.025 }, { 0.02 }, { 0.01, 0.015, 0.01 } };
    return m->logs[i] != NULL ? periods[ m->mode ][i] : INFINITY;
}

static int M9_shift( const M9_Model *m, int gear, double speed )
{
    if ( gear < m->gears && speed > m->up[ gear - 1 ] ) return gear + 1;
    if ( gear > 1 && speed < m->down[ gear - 2 ] ) return gear - 1;
    return gear;
}

// What controller i holds next, from what everything held before this instant.
static int M9_sample( const M9_Model *m, const M9_State *s, int i, double t, double throttle )
{
    int now = s->held[i];
    switch ( m->mode )
    {
    case M9_EXAMPLE:
        if ( i == 0 ) return M9_shift( m, now, s->q[1] );
        if ( i == 1 ) return now == 0 ? s->q[1] > 1200 * M9_rpm : !( s->q[1] < 1140 * M9_rpm );
        return now == 0 || t > 4.45 ? 0 : 1;     // the pedal
    case M9_FREE:
        return M9_shift( m, now, s->q[0] );
    case M9_LOCKUP:
    {
        double ratio = s->q[0] != 0 ? s->q[1] / s->q[0] : 0;
        if ( now == 0 ) return ratio > 0.85 && throttle < 0.8 && throttle >= 0.1;
        return !( ratio < 0.7 || throttle > 0.9 );
    }
    default:
        break;
    }

    // m9_pair: fast is a, b, c or d, slow is 100, 200 or 300 mm, and echo is 0 or 1.
    static const int fastest[4][3] = { { 1, 0, 0 }, { 3, 2, 2 }, { 0, 0, 2 }, { 3, 0, 0 } };     // from a, b, c, d, by slow's gap
    int  fast = s->held[0];
    int  gap  = s->held[1];
    bool on   = fast == 1 || fast == 3;
    if ( i == 0 ) return fastest[ fast ][ gap / 100 - 1 ];
    if ( i == 1 ) return gap == 100 ? ( on ? 200 : 100 ) : on ? gap : gap == 200 ? 300 : 100;
    return on;
}

// Take the samples due at time t, all from the state before it, and then let the
// device be as the new outputs have it.
static void M9_sampleAll( const M9_Model *m, double t, M9_State *s )
{
    double throttle = 0;
    for ( int c = 0 ; c < m->changeCount ; c++ ) throttle = t > m->changes[c].at - 1e-6 ? m->changes[c].throttle : throttle;

    M9_State before = *s;
    for ( int i = 0 ; i < M9_LOGS ; i++ )
    {
        if ( m->logs[i] == NULL || (double)s->taken[i] * M9_period( m, i ) > t + 1e-9 ) continue;
        s->held[i] = M9_sample( m, &before, i, t, throttle );
        s->taken[i]++;
    }
    if ( m->mode == M9_PAIR ) return;

    s->throttle = m->mode == M9_EXAMPLE ? s->held[2] * ( 1 - s->held[1] ) : throttle;
    s->ratio    = m->mode == M9_LOCKUP ? 1 : m->ratios[ s->held[0] - 1 ];
    s->limit    = m->mode == M9_LOCKUP ? m->capacity * s->held[0] : m->capacity;
    if ( s->ratio == before.ratio && s->limit == before.limit ) return;
    double slip = M9_slip( s, s->q );
    s->slips = s->limit == 0 || slip == 0 ? 0 : slip > 0 ? 1 : -1;
}

static void M9_begin( const M9_Model *m, M9_State *s )
{
    memset( s, 0, sizeof( *s ) );
    if ( m->mode == M9_EXAMPLE || m->mode == M9_FREE ) s->held[0] = 1;       // the gear
    if ( m->mode == M9_EXAMPLE ) s->held[2] = 1;
    if ( m->mode == M9_PAIR )    s->held[1] = 100;
}

// From time t to `end`. A sample at `end` itself comes after it.
static void M9_advance( const M9_Model *m, double t, double end, M9_State *s )
{
    while ( t < end - 1e-9 )
    {
        M9_sampleAll( m, t, s );
        double next = end;
        for ( int i = 0 ; i < M9_LOGS ; i++ )
        {
            double due = m->logs[i] != NULL ? (double)s->taken[i] * M9_period( m, i ) : INFINITY;
            next = due < next - 1e-9 ? due : next;
        }
        if ( m->mode != M9_PAIR ) M9_coast( m, next - t, s );
        t = next;
    }
}

// AutoShift's speeds until its governor first cuts the fuel, by hand. The wheel
// passes 480 rpm in first gear at 0.905 s and 980 in second at 1.952 s, so the
// samples at 0.92 and 1.96 s shift. A new gear passes 150 N-m until it holds.
static void M9_closed( double t, double q[2] )
{
    double w1    = 4 * 100 / 7.2 * 0.92;     // first gear: 0.2 x 4^2 + 4 kg-m2 at the wheel
    double hold2 = 0.92 + 2 * w1 / ( 250 + 2 * 75 );             // the engine is at 4 w1, and must come to twice the wheel's
    double w2    = w1 + 75 * ( hold2 - 0.92 );
    double at3   = w2 + 2 * 100 / 4.8 * ( 1.96 - hold2 );
    double hold3 = 1.96 + at3 / ( 250 + 37.5 );                  // from twice the wheel's to the same
    double w3    = at3 + 37.5 * ( hold3 - 1.96 );
    if ( t < 0.92 )       { q[1] = 4 * 100 / 7.2 * t;                   q[0] = 4 * q[1]; }
    else if ( t < hold2 ) { q[1] = w1 + 75 * ( t - 0.92 );              q[0] = 4 * w1 - 250 * ( t - 0.92 ); }
    else if ( t < 1.96 )  { q[1] = w2 + 2 * 100 / 4.8 * ( t - hold2 );  q[0] = 2 * q[1]; }
    else if ( t < hold3 ) { q[1] = at3 + 37.5 * ( t - 1.96 );           q[0] = 2 * at3 - 250 * ( t - 1.96 ); }
    else                  { q[1] = w3 + 100 / 4.2 * ( t - hold3 );      q[0] = q[1]; }
}

//////////////////////////////////////////////////////////////////////////////
// The comparison
//////////////////////////////////////////////////////////////////////////////

static void M9_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

static bool M9_report( const char *what, double worst, double limit )
{
    bool ok = worst <= limit;
    printf( "  %-36s %.3g (limit %.3g) %s\n", what, worst, limit, ok ? "ok" : "FAILED" );
    return ok;
}

static bool M9_reportCount( const char *what, int count, int least )
{
    bool ok = count >= least;
    printf( "  %-36s %d (at least %d) %s\n", what, count, least, ok ? "ok" : "FAILED" );
    return ok;
}

// This check's integrator, against AutoShift worked by hand.
static bool M9_checkIntegrator( void )
{
    M9_State s;
    double   worst = 0;
    M9_begin( &M9_models[ M9_EXAMPLE ], &s );
    for ( int n = 0 ; n < 385 ; n++ )            // every 7 ms, to 2.7 s
    {
        double exact[2];
        M9_advance( &M9_models[ M9_EXAMPLE ], 0.007 * n, 0.007 * ( n + 1 ), &s );
        M9_closed( 0.007 * ( n + 1 ), exact );
        for ( int i = 0 ; i < 2 ; i++ ) M9_worst( &worst, ( s.q[i] - exact[i] ) / 200 );
    }
    return M9_report( "this check against a closed form", worst, M9_ownLimit );
}

enum { M9_TIME, M9_DRIFT_POS, M9_DRIFT_ROT, M9_SPEED_0, M9_LOG_0 = M9_SPEED_0 + M9_SPEEDS, M9_COLUMNS = M9_LOG_0 + M9_LOGS };

int main( int argc, char **argv )
{
    static const char *flags[4] = { "", "--free", "--lockup", "--pair" };
    const M9_Model    *m        = argc == 2 ? &M9_models[0] : NULL;
    for ( int i = 1 ; i < 4 && argc == 3 ; i++ ) m = strcmp( argv[1], flags[i] ) == 0 ? &M9_models[i] : m;
    if ( m == NULL )
    {
        fprintf( stderr, "usage: m9_check [--free | --lockup | --pair] <run>.csv\n" );
        return 2;
    }
    const char *path = argv[ argc - 1 ];
    FILE       *in   = fopen( path, "r" );
    char        line[1024];
    if ( in == NULL || fgets( line, sizeof( line ), in ) == NULL )
    {
        fprintf( stderr, "m9_check: can't read %s\n", path );
        return 2;
    }

    const char *names[ M9_COLUMNS ] = { "time" };
    if ( m->mode != M9_PAIR )
    {
        names[ M9_DRIFT_POS ] = "drift.pos";
        names[ M9_DRIFT_ROT ] = "drift.rot";
    }
    for ( int i = 0 ; i < M9_SPEEDS ; i++ ) names[ M9_SPEED_0 + i ] = m->columns[i];
    for ( int i = 0 ; i < M9_LOGS ; i++ )   names[ M9_LOG_0 + i ]   = m->logs[i];
    int column[ M9_COLUMNS ];
    int count = 0;
    for ( int c = 0 ; c < M9_COLUMNS ; c++ ) column[c] = -1;
    for ( char *name = strtok( line, ",\r\n" ) ; name != NULL ; name = strtok( NULL, ",\r\n" ), count++ )
    {
        for ( int c = 0 ; c < M9_COLUMNS ; c++ )
        {
            if ( names[c] != NULL && strcmp( name, names[c] ) == 0 ) column[c] = count;
        }
    }
    for ( int c = 0 ; c < M9_COLUMNS ; c++ )
    {
        if ( names[c] == NULL || column[c] >= 0 ) continue;
        fprintf( stderr, "m9_check: %s has no column '%s'\n", path, names[c] );
        return 2;
    }

    printf( "m9_check: %s\n", path );
    bool     ok       = M9_checkIntegrator();
    double   now      = 0;
    double   top      = 0;
    double   momentum = 0;
    double   drift    = 0;
    double   settled  = 0;
    double   worst[ M9_SPEEDS ] = { 0 };
    int      rows     = 0;
    int      wrong    = 0;                   // rows whose gear or states aren't as here
    int      changes  = 0;                   // of the first controller
    int      slipping = 0, holding = 0;
    int      last     = 0;
    M9_State s;
    M9_begin( m, &s );
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        double value[ M9_COLUMNS ] = { 0 };
        int    n = 0;
        for ( char *cell = strtok( line, ",\r\n" ) ; cell != NULL ; cell = strtok( NULL, ",\r\n" ), n++ )
        {
            for ( int c = 0 ; c < M9_COLUMNS ; c++ )
            {
                if ( column[c] == n ) value[c] = atof( cell );
            }
        }
        if ( n != count )
        {
            fprintf( stderr, "m9_check: row %d of %s has %d columns, not %d\n", rows + 1, path, n, count );
            return 2;
        }
        M9_advance( m, now, value[ M9_TIME ], &s );
        now = value[ M9_TIME ];

        bool same = true;
        for ( int i = 0 ; i < M9_LOGS ; i++ )
        {
            double unit = m->mode == M9_PAIR && i == 1 ? 1e-3 : 1;       // slow.gap is logged in m
            if ( m->logs[i] != NULL && !( fabs( value[ M9_LOG_0 + i ] - unit * s.held[i] ) < 1e-12 ) ) same = false;
        }
        if ( !same && wrong++ == 0 ) printf( "  the first wrong gear or state is at %g s\n", now );
        changes += rows > 0 && s.held[0] != last ? 1 : 0;
        last     = s.held[0];

        double q[ M9_SPEEDS ];
        for ( int i = 0 ; i < M9_SPEEDS ; i++ )
        {
            q[i] = m->columns[i] != NULL ? m->sign[i] * value[ M9_SPEED_0 + i ] : 0;
            M9_worst( &worst[i], q[i] - s.q[i] );
            M9_worst( &top, s.q[i] );
            if ( s.settled > 0.1 ) M9_worst( &settled, q[i] - s.q[i] );
        }
        double sum = m->housing * q[2];
        for ( int i = 0 ; i < 2 ; i++ ) sum += m->inertia[i] * m->along * ( q[i] + m->along * q[2] );
        M9_worst( &momentum, sum );
        M9_worst( &drift, value[ M9_DRIFT_POS ] );
        M9_worst( &drift, value[ M9_DRIFT_ROT ] );
        slipping += s.limit > 0 && s.slips != 0 ? 1 : 0;
        holding  += s.limit > 0 && s.slips == 0 ? 1 : 0;
        rows++;
    }
    fclose( in );
    static const double least[4] = { 9.9, 5.9, 7.9, 0.9 };
    if ( now < least[ m->mode ] )
    {
        fprintf( stderr, "m9_check: %s stops at %g s, too soon to tell\n", path, now );
        return 2;
    }

    ok = M9_report( "rows with a wrong gear or state", wrong, 0 ) && ok;
    for ( int i = 0 ; i < M9_SPEEDS ; i++ )
    {
        char what[64];
        if ( m->columns[i] == NULL ) continue;
        snprintf( what, sizeof( what ), "%s / the highest", m->columns[i] );
        ok = M9_report( what, worst[i] / top, m->mode == M9_EXAMPLE ? M9_exactLimit : M9_speedLimit ) && ok;
    }
    if ( m->mode == M9_EXAMPLE ) ok = M9_report( "the same, once each gear has settled", settled / top, M9_settledLimit ) && ok;
    if ( m->housing > 0 )     ok = M9_report( "angular momentum / the engine's", momentum / ( m->inertia[0] * top ), M9_momentumLimit ) && ok;
    if ( m->mode != M9_PAIR ) ok = M9_report( "joint drift (m, rad)", drift, M9_driftLimit ) && ok;

    // A gear that never changes, say, has not tested changing.
    static const int most[4] = { 4, 4, 3, 20 };
    static const int slip[4] = { 10, 10, 3, 0 };
    ok = M9_reportCount( "changes of gear or state", changes, most[ m->mode ] ) && ok;
    if ( m->mode != M9_PAIR ) ok = M9_reportCount( "rows slipping", slipping, slip[ m->mode ] ) && ok;
    if ( m->mode != M9_PAIR ) ok = M9_reportCount( "rows holding", holding, 10 ) && ok;
    printf( "m9_check: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
