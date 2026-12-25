// m8_check.cpp -- milestone M8 (Unreal.md U27): the first dry-friction devices.
//
//     m8_check ClutchBrake.csv           Examples/ClutchBrake.ombd
//     m8_check --lockup m8_lockup.csv    m8_lockup.ombd, a converter's lock-up clutch
//     m8_check --free m8_free.csv        m8_free.ombd, whose housing turns on an oblique hinge
//     m8_check --devices m9_devices.csv  m9_devices.ombd: the same, with its inputs from an fsm (U28).
//                                        At 1 ms, so with other limits
//
// Reads ombd_run's CSV of a run with the inputs that m8.bat gives, with --drift.
//
// ClutchBrake has a closed form: between two events, every speed changes at a
// constant rate. The other two are compared with a separate integration of
// D76's law, exact stick-slip, with no spring in it: each device either slips,
// at its full limit against the slip, or holds its two sides together, by
// whatever torque that takes. When a slip reaches zero, the step ends there, and
// the devices that can hold are found by trying every combination. The same
// integration also runs ClutchBrake, which checks it against the closed form.
//
// The unknowns are speeds relative to the housing about the spin axis, then the
// housing's own C about its hinge. With x the hinge's component along the
// spin axis, the kinetic energy is the sum of 1/2 Ji (qi + x C)^2 and 1/2 Jc C^2,
// where Jc is what turns with the hinge apart from the spins. Everything works
// between the parts, so the momentum about the hinge,
//
//     the sum of Ji x (qi + x C) + Jc C
//
// stays zero.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum M8_Mode { M8_EXAMPLE, M8_LOCKUP, M8_FREE };
enum { M8_SPEEDS = 4, M8_DEVICES = 3, M8_INPUTS = 3 };

static const double M8_speedLimit    = 1e-3;     // relative to the run's highest speed
static const double M8_momentumLimit = 1e-5;     // relative to the crank's at its highest speed
static const double M8_sampledSpeedLimit    = 1e-4;      // the same two, for m9_devices: its changes aren't half a step late,
static const double M8_sampledMomentumLimit = 1e-3;      // but its step is five times as long
static const double M8_holdLimit     = 1e-6;     // rad, over the second that ClutchBrake is held
static const double M8_openLimit     = 1e-12;    // rad/s, of the driven flywheel while ClutchBrake's clutch is open
static const double M8_driftLimit    = 1e-6;     // m and rad
static const double M8_ownLimit      = 1e-9;     // this check's integrator, against the closed form

//////////////////////////////////////////////////////////////////////////////
// The models
//////////////////////////////////////////////////////////////////////////////

// Two sides that a device joins: the slip is speed[a] - speed[b], and b is -1
// for the housing.
struct M8_Device
{
    int    a, b;
    double capacity;
    int    input;                            // whose value is its command, or -1 for always on
};

// An input's value from a time on.
struct M8_Change
{
    double at;
    int    input;
    double value;
};

struct M8_Model
{
    M8_Mode     mode;
    int         spins;                       // the speeds, less the housing's
    double      inertia[ M8_SPEEDS - 1 ];
    double      along;                       // x
    double      housing;                     // Jc, or 0 when it's held
    int         deviceCount;
    M8_Device   devices[ M8_DEVICES ];
    int         changeCount;
    M8_Change   changes[12];                 // as m8.bat gives them, held to 0 to 1 (D230)
    const char *columns[ M8_SPEEDS ];        // the CSV's names for the speeds, and the housing's
    double      sign[ M8_SPEEDS ];           // which way each reads
};

static const M8_Model M8_example =
{
    M8_EXAMPLE, 2, { 1.0, 2.0 }, 0, 0,
    2, { { 0, 1, 100, 1 }, { 1, -1, 80, 2 } },
    7, { { 0, 0, 1 }, { 1, 0, 0 }, { 1, 1, 0.5 }, { 2, 2, 1 }, { 3, 1, 1 }, { 3, 0, 1 }, { 4, 2, 0.25 } },
    { "drive_speed", "driven_speed" }, { 1, 1 },
};

static const M8_Model M8_lockup =
{
    M8_LOCKUP, 2, { 0.2, 2.0 }, 0, 0,
    1, { { 0, 1, 250, 1 } },
    7, { { 0, 0, 1 }, { 1.5, 1, 1 }, { 3, 1, 0 }, { 4, 0, 0 }, { 5, 1, 1 }, { 6, 1, 0.05 }, { 7, 1, 1 } },
    { "pump_speed", "turbine_speed" }, { 1, 1 },
};

// The hinge is (0.6, 0.8, 0), and the speeds here are about -x, as the engine's is.
static const M8_Model M8_free =
{
    M8_FREE, 3, { 1.0, 1.0, 0.5 }, -0.6, 0.36 * 4 + 0.64 * ( 5 + 0.6 + 0.4 ),
    3, { { 0, 1, 50, 1 }, { 1, 2, 100, 2 }, { 2, -1, 30, -1 } },
    7, { { 0, 0, 1 }, { 1, 1, 1 }, { 2, 2, 1 }, { 3, 0, 0 }, { 4, 0, 0.3 }, { 5, 0, 1 }, { 5, 2, 0.2 } },
    { "crank_speed", "wheel_speed", "bracket_speed", "case_speed" }, { 1, -1, -1, 1 },
};

struct M8_Curve
{
    double s[4];
    double v[4];
};

static const M8_Curve M8_capacity = { { 0, 0.5, 0.8, 0.9 }, { 12, 13, 16, 26 } };
static const M8_Curve M8_gain     = { { 0, 0.5, 0.8, 0.9 }, { 2.0, 1.5, 1.05, 1.0 } };

static double M8_read( const M8_Curve *c, double s )
{
    if ( s <= c->s[0] ) return c->v[0];
    for ( int i = 1 ; i < 4 ; i++ )
    {
        if ( s <= c->s[i] ) return c->v[ i - 1 ] + ( c->v[i] - c->v[ i - 1 ] ) * ( s - c->s[ i - 1 ] ) / ( c->s[i] - c->s[ i - 1 ] );
    }
    return c->v[3];
}

// What the faster side loses to the slower one (D227).
static double M8_through( double fast, double slow )
{
    double s = slow / fast;
    double c = pow( fast / M8_read( &M8_capacity, s ), 2 );
    return s <= 0.9 ? c : c * ( 1 - s ) / 0.1;
}

// The torque on each spin from all but the friction. None acts on the housing's
// own speed: each comes with its reaction.
static void M8_torques( const M8_Model *m, const double input[ M8_INPUTS ], const double q[ M8_SPEEDS ], double out[ M8_SPEEDS ] )
{
    for ( int i = 0 ; i < M8_SPEEDS ; i++ ) out[i] = 0;
    if ( m->mode == M8_EXAMPLE ) out[0] = 50 * input[0];
    if ( m->mode == M8_FREE )    out[0] = 60 * input[0];
    if ( m->mode != M8_LOCKUP ) return;

    double x = q[0] / ( 6000.0 * 2 * 3.14159265358979323846 / 60 );
    x = x < 0 ? 0 : x > 1 ? 1 : x;
    out[0] = input[0] * 200 * ( 1 - x ) - ( 1 - input[0] ) * 60 * x;
    if ( q[0] >= q[1] && q[0] > 0 )
    {
        double through = M8_through( q[0], q[1] );
        out[0] -= through;
        out[1] += through * M8_read( &M8_gain, q[1] / q[0] );
    }
    else if ( q[1] > q[0] && q[1] > 0 )
    {
        double through = M8_through( q[1], q[0] );
        out[0] += through;
        out[1] -= through;
    }
}

//////////////////////////////////////////////////////////////////////////////
// Stick-slip
//////////////////////////////////////////////////////////////////////////////

// Solve a n = b in place, by elimination. False when it's singular.
static bool M8_solve( int n, double a[7][8] )
{
    for ( int c = 0 ; c < n ; c++ )
    {
        int pivot = c;
        for ( int r = c + 1 ; r < n ; r++ ) pivot = fabs( a[r][c] ) > fabs( a[pivot][c] ) ? r : pivot;
        if ( fabs( a[pivot][c] ) < 1e-12 ) return false;
        for ( int k = 0 ; k <= n ; k++ )
        {
            double t = a[c][k];
            a[c][k]     = a[pivot][k];
            a[pivot][k] = t;
        }
        for ( int r = 0 ; r < n ; r++ )
        {
            double f = r != c ? a[r][c] / a[c][c] : 0;
            for ( int k = c ; k <= n && f != 0 ; k++ ) a[r][k] -= f * a[c][k];
        }
    }
    for ( int r = 0 ; r < n ; r++ ) a[r][n] /= a[r][r];
    return true;
}

static double M8_slip( const M8_Device *d, const double q[ M8_SPEEDS ] )
{
    return q[ d->a ] - ( d->b >= 0 ? q[ d->b ] : 0 );
}

// The rates, when device i slips one way (slips[i] is 1 or -1) or holds (0).
// *hold is each holding device's torque on its first side.
static bool M8_rates( const M8_Model *m, const double input[ M8_INPUTS ], const double limit[ M8_DEVICES ], const int slips[ M8_DEVICES ],
                      const double q[ M8_SPEEDS ], double rate[ M8_SPEEDS ], double hold[ M8_DEVICES ] )
{
    int    speeds  = m->spins + ( m->housing > 0 ? 1 : 0 );
    int    n       = speeds;
    double a[7][8] = { { 0 } };
    double torque[ M8_SPEEDS ];
    M8_torques( m, input, q, torque );
    for ( int i = 0 ; i < speeds ; i++ ) a[i][7] = torque[i];
    for ( int i = 0 ; i < m->spins ; i++ )
    {
        a[i][i] += m->inertia[i];
        if ( m->housing <= 0 ) continue;
        a[i][ m->spins ]          += m->inertia[i] * m->along;
        a[ m->spins ][i]          += m->inertia[i] * m->along;
        a[ m->spins ][ m->spins ] += m->inertia[i] * m->along * m->along;
    }
    if ( m->housing > 0 ) a[ m->spins ][ m->spins ] += m->housing;

    int row[ M8_DEVICES ];
    for ( int d = 0 ; d < m->deviceCount ; d++ )
    {
        const M8_Device *device = &m->devices[d];
        row[d] = -1;
        if ( slips[d] != 0 )
        {
            a[ device->a ][7] -= slips[d] * limit[d];
            if ( device->b >= 0 ) a[ device->b ][7] += slips[d] * limit[d];
            continue;
        }
        row[d] = n;                          // an unknown torque, and an equation: the slip's rate is 0
        a[ device->a ][n] = -1;
        a[n][ device->a ] = 1;
        if ( device->b >= 0 )
        {
            a[ device->b ][n] = 1;
            a[n][ device->b ] = -1;
        }
        n++;
    }
    for ( int r = 0 ; r < n ; r++ ) a[r][n] = a[r][7];
    if ( n < 7 )
    {
        for ( int r = 0 ; r < n ; r++ ) a[r][7] = 0;
    }
    if ( !M8_solve( n, a ) ) return false;
    for ( int i = 0 ; i < M8_SPEEDS ; i++ )      rate[i] = i < speeds ? a[i][n] : 0;
    for ( int d = 0 ; d < m->deviceCount ; d++ ) hold[d] = row[d] >= 0 ? -a[ row[d] ][n] : 0;
    return true;
}

// Of the devices whose slip is zero (still[i]), which hold? Try every
// combination, holding first, for one that agrees with itself.
static bool M8_choose( const M8_Model *m, const double input[ M8_INPUTS ], const double limit[ M8_DEVICES ], const bool still[ M8_DEVICES ],
                       const double q[ M8_SPEEDS ], int slips[ M8_DEVICES ] )
{
    static const int tries[3] = { 0, 1, -1 };
    for ( int k = 0 ; k < 27 ; k++ )
    {
        int  pick[3] = { k % 3, k / 3 % 3, k / 9 };
        int  way[ M8_DEVICES ] = { 0 };
        bool ok = true;
        for ( int d = 0 ; d < M8_DEVICES ; d++ )
        {
            bool choice = d < m->deviceCount && still[d];
            if ( !choice && pick[d] != 0 ) ok = false;           // the same as an earlier k
            way[d] = choice ? tries[ pick[d] ] : slips[d];
        }
        double rate[ M8_SPEEDS ], hold[ M8_DEVICES ];
        if ( !ok || !M8_rates( m, input, limit, way, q, rate, hold ) ) continue;
        for ( int d = 0 ; d < m->deviceCount && ok ; d++ )
        {
            if ( !still[d] ) continue;
            double grows = M8_slip( &m->devices[d], rate );
            ok = way[d] == 0 ? fabs( hold[d] ) <= limit[d] : grows * way[d] > 0;
        }
        if ( !ok ) continue;
        for ( int d = 0 ; d < m->deviceCount ; d++ ) slips[d] = way[d];
        return true;
    }
    return false;
}

static void M8_step( const M8_Model *m, const double input[ M8_INPUTS ], const double limit[ M8_DEVICES ], const int slips[ M8_DEVICES ],
                     double h, const double q[ M8_SPEEDS ], double out[ M8_SPEEDS ] )
{
    static const double at[4]     = { 0, 0.5, 0.5, 1 };
    static const double weight[4] = { 1, 2, 2, 1 };
    double sum[ M8_SPEEDS ]  = { 0 };
    double rate[ M8_SPEEDS ] = { 0 };
    for ( int k = 0 ; k < 4 ; k++ )
    {
        double z[ M8_SPEEDS ], hold[ M8_DEVICES ];
        for ( int i = 0 ; i < M8_SPEEDS ; i++ ) z[i] = q[i] + at[k] * h * rate[i];
        M8_rates( m, input, limit, slips, z, rate, hold );
        for ( int i = 0 ; i < M8_SPEEDS ; i++ ) sum[i] += weight[k] * rate[i];
    }
    for ( int i = 0 ; i < M8_SPEEDS ; i++ ) out[i] = q[i] + h / 6 * sum[i];
}

struct M8_State
{
    double q[ M8_SPEEDS ];
    int    slips[ M8_DEVICES ];              // each device's way of slipping, or 0 while it holds
    double limit[ M8_DEVICES ];
};

// The inputs from time t on. A change is at a row, and so at a step.
static void M8_inputs( const M8_Model *m, double t, double input[ M8_INPUTS ] )
{
    for ( int i = 0 ; i < M8_INPUTS ; i++ ) input[i] = 0;
    for ( int c = 0 ; c < m->changeCount ; c++ )
    {
        if ( t > m->changes[c].at - 1e-6 ) input[ m->changes[c].input ] = m->changes[c].value;
    }
}

// Go on by h, through every change between holding and slipping on the way.
static bool M8_advance( const M8_Model *m, double t, double h, M8_State *s )
{
    double input[ M8_INPUTS ];
    M8_inputs( m, t, input );
    for ( int d = 0 ; d < m->deviceCount ; d++ )
    {
        int from = m->devices[d].input;
        s->limit[d] = m->devices[d].capacity * ( from >= 0 ? input[ from ] : 1 );
    }

    double left = h;
    for ( int events = 0 ; left > 0 ; events++ )
    {
        if ( events > 20 ) return false;
        bool still[ M8_DEVICES ] = { false };
        for ( int d = 0 ; d < m->deviceCount ; d++ ) still[d] = s->slips[d] == 0;
        if ( !M8_choose( m, input, s->limit, still, s->q, s->slips ) ) return false;

        // The first device whose slip comes to zero, if any, ends the step there.
        double next[ M8_SPEEDS ];
        double step  = left;
        int    first = -1;
        M8_step( m, input, s->limit, s->slips, step, s->q, next );
        for ( int d = 0 ; d < m->deviceCount ; d++ )
        {
            if ( s->slips[d] == 0 || M8_slip( &m->devices[d], next ) * s->slips[d] > 0 ) continue;
            double low = 0, high = step;
            for ( int k = 0 ; k < 60 ; k++ )
            {
                double middle = 0.5 * ( low + high );
                double q[ M8_SPEEDS ];
                M8_step( m, input, s->limit, s->slips, middle, s->q, q );
                if ( M8_slip( &m->devices[d], q ) * s->slips[d] > 0 ) low = middle;
                else                                                  high = middle;
            }
            first = d;
            step  = high;
            M8_step( m, input, s->limit, s->slips, step, s->q, next );
        }
        for ( int i = 0 ; i < M8_SPEEDS ; i++ ) s->q[i] = next[i];
        if ( first >= 0 ) s->slips[ first ] = 0;
        left -= step;
        if ( first < 0 ) break;
    }
    return true;
}

// ClutchBrake's speeds, in closed form.
static void M8_closed( double t, double q[2] )
{
    double meet = 1 + 50.0 / 75;             // the clutch slips at 50 N-m: -50 and 25 rad/s2
    double both = 50 - 50 * ( meet - 1 );
    double stop = 2 + both / ( 80.0 / 3 );   // the brake's 80 N-m on 3 kg-m2
    q[0] = q[1] = 0;
    if ( t < 1 )         q[0] = 50 * t;
    else if ( t < meet ) { q[0] = 50 - 50 * ( t - 1 ); q[1] = 25 * ( t - 1 ); }
    else if ( t < 2 )    q[0] = q[1] = both;
    else if ( t < stop ) q[0] = q[1] = both - 80.0 / 3 * ( t - 2 );
    else if ( t > 4 )    q[0] = q[1] = ( 50 - 20 ) / 3.0 * ( t - 4 );
}

//////////////////////////////////////////////////////////////////////////////
// The comparison
//////////////////////////////////////////////////////////////////////////////

static void M8_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

static bool M8_report( const char *what, double worst, double limit )
{
    bool ok = worst <= limit;
    printf( "  %-36s %.3g (limit %.3g) %s\n", what, worst, limit, ok ? "ok" : "FAILED" );
    return ok;
}

// This check's integrator, against ClutchBrake's closed form.
static bool M8_checkIntegrator( void )
{
    M8_State s     = {};
    double   worst = 0;
    for ( int n = 0 ; n < 500 ; n++ )
    {
        double exact[2];
        if ( !M8_advance( &M8_example, 0.01 * n, 0.01, &s ) ) return M8_report( "this check against a closed form", NAN, M8_ownLimit );
        M8_closed( 0.01 * ( n + 1 ), exact );
        for ( int i = 0 ; i < 2 ; i++ ) M8_worst( &worst, ( s.q[i] - exact[i] ) / 50 );
    }
    return M8_report( "this check against a closed form", worst, M8_ownLimit );
}

enum { M8_TIME, M8_DRIFT_POS, M8_DRIFT_ROT, M8_ANGLE_0, M8_ANGLE_1, M8_SPEED_0, M8_COLUMNS = M8_SPEED_0 + M8_SPEEDS };

int main( int argc, char **argv )
{
    const M8_Model *m       = &M8_example;
    bool            sampled = argc == 3 && strcmp( argv[1], "--devices" ) == 0;
    if ( argc == 3 && strcmp( argv[1], "--lockup" ) == 0 )    m = &M8_lockup;
    else if ( argc == 3 && strcmp( argv[1], "--free" ) == 0 ) m = &M8_free;
    else if ( sampled ) m = &M8_free;
    else if ( argc != 2 )
    {
        fprintf( stderr, "usage: m8_check [--lockup | --free | --devices] <run>.csv\n" );
        return 2;
    }
    const char *path = argv[ argc - 1 ];
    FILE       *in   = fopen( path, "r" );
    char        line[1024];
    if ( in == NULL || fgets( line, sizeof( line ), in ) == NULL )
    {
        fprintf( stderr, "m8_check: can't read %s\n", path );
        return 2;
    }

    const char *names[ M8_COLUMNS ] = { "time", "drift.pos", "drift.rot" };
    if ( m->mode == M8_EXAMPLE )
    {
        names[ M8_ANGLE_0 ] = "drive_angle";
        names[ M8_ANGLE_1 ] = "driven_angle";
    }
    for ( int i = 0 ; i < M8_SPEEDS ; i++ ) names[ M8_SPEED_0 + i ] = m->columns[i];
    int column[ M8_COLUMNS ];
    int count = 0;
    for ( int c = 0 ; c < M8_COLUMNS ; c++ ) column[c] = -1;
    for ( char *name = strtok( line, ",\r\n" ) ; name != NULL ; name = strtok( NULL, ",\r\n" ), count++ )
    {
        for ( int c = 0 ; c < M8_COLUMNS ; c++ )
        {
            if ( names[c] != NULL && strcmp( name, names[c] ) == 0 ) column[c] = count;
        }
    }
    for ( int c = 0 ; c < M8_COLUMNS ; c++ )
    {
        if ( names[c] == NULL || column[c] >= 0 ) continue;
        fprintf( stderr, "m8_check: %s has no column '%s'\n", path, names[c] );
        return 2;
    }

    printf( "m8_check: %s\n", path );
    bool     ok       = M8_checkIntegrator();
    M8_State s        = {};
    double   now      = 0;
    double   top      = 0;
    double   momentum = 0;
    double   drift    = 0;
    double   hold     = 0;
    double   open     = 0;
    double   worst[ M8_SPEEDS ] = { 0 };
    double   held[2]  = { 0, 0 };
    int      rows     = 0;
    int      slipping[ M8_DEVICES ] = { 0 }, holding[ M8_DEVICES ] = { 0 };
    int      heldRows = 0;
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        double value[ M8_COLUMNS ] = { 0 };
        int    n = 0;
        for ( char *cell = strtok( line, ",\r\n" ) ; cell != NULL ; cell = strtok( NULL, ",\r\n" ), n++ )
        {
            for ( int c = 0 ; c < M8_COLUMNS ; c++ )
            {
                if ( column[c] == n ) value[c] = atof( cell );
            }
        }
        if ( n != count )
        {
            fprintf( stderr, "m8_check: row %d of %s has %d columns, not %d\n", rows + 1, path, n, count );
            return 2;
        }

        double span  = value[ M8_TIME ] - now;
        int    steps = (int)ceil( span / 1e-3 - 1e-6 );
        for ( int k = 0 ; k < steps ; k++ )
        {
            if ( M8_advance( m, now + k * span / steps, span / steps, &s ) ) continue;
            fprintf( stderr, "m8_check: its own integration failed at %g s\n", now );
            return 2;
        }
        now = value[ M8_TIME ];
        if ( m->mode == M8_EXAMPLE ) M8_closed( now, s.q );      // the exact one, now that the integrator has agreed

        double q[ M8_SPEEDS ];
        for ( int i = 0 ; i < M8_SPEEDS ; i++ )
        {
            q[i] = m->columns[i] != NULL ? m->sign[i] * value[ M8_SPEED_0 + i ] : 0;
            M8_worst( &worst[i], q[i] - s.q[i] );
            M8_worst( &top, s.q[i] );
        }
        if ( m->housing > 0 )
        {
            double C   = q[ m->spins ];
            double sum = m->housing * C;
            for ( int i = 0 ; i < m->spins ; i++ ) sum += m->inertia[i] * m->along * ( q[i] + m->along * C );
            M8_worst( &momentum, sum );
        }
        M8_worst( &drift, value[ M8_DRIFT_POS ] );
        M8_worst( &drift, value[ M8_DRIFT_ROT ] );
        for ( int d = 0 ; d < m->deviceCount ; d++ )
        {
            if ( s.limit[d] > 0 && s.slips[d] == 0 ) holding[d]++;
            if ( s.limit[d] > 0 && s.slips[d] != 0 ) slipping[d]++;
        }
        if ( m->mode == M8_EXAMPLE && now < 1 - 1e-6 ) M8_worst( &open, value[ M8_SPEED_0 + 1 ] );
        if ( m->mode == M8_EXAMPLE && now > 3.1 && now < 3.95 )  // settled, with the motor pulling
        {
            double angle[2] = { value[ M8_ANGLE_0 ], value[ M8_ANGLE_1 ] };
            for ( int i = 0 ; i < 2 && heldRows > 0 ; i++ ) M8_worst( &hold, angle[i] - held[i] );
            if ( heldRows++ == 0 ) memcpy( held, angle, sizeof( held ) );
        }
        rows++;
    }
    fclose( in );
    if ( rows < 100 || now < m->changes[ m->changeCount - 1 ].at + 0.5 )
    {
        fprintf( stderr, "m8_check: %s stops at %g s, too soon to tell\n", path, now );
        return 2;
    }

    for ( int i = 0 ; i < M8_SPEEDS ; i++ )
    {
        char what[64];
        if ( m->columns[i] == NULL ) continue;
        snprintf( what, sizeof( what ), "%s / the highest", m->columns[i] );
        ok = M8_report( what, worst[i] / top, sampled ? M8_sampledSpeedLimit : M8_speedLimit ) && ok;
    }
    if ( m->housing > 0 )        ok = M8_report( "angular momentum / the crank's", momentum / ( m->inertia[0] * top ), sampled ? M8_sampledMomentumLimit : M8_momentumLimit ) && ok;
    if ( m->mode == M8_EXAMPLE ) ok = M8_report( "driven while open (rad/s)", open, M8_openLimit ) && ok;
    if ( m->mode == M8_EXAMPLE ) ok = M8_report( "turned while held (rad)", heldRows > 50 ? hold : NAN, M8_holdLimit ) && ok;
    ok = M8_report( "joint drift (m, rad)", drift, M8_driftLimit ) && ok;

    // A device that never slips, say, has not tested slipping.
    for ( int d = 0 ; d < m->deviceCount && m->mode != M8_EXAMPLE ; d++ )
    {
        bool both = slipping[d] >= 10 && holding[d] >= 10;
        printf( "  device %d: %d rows slipping, %d holding %s\n", d, slipping[d], holding[d], both ? "ok" : "FAILED" );
        ok = ok && both;
    }
    printf( "m8_check: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
