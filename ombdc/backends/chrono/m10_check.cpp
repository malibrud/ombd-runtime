// m10_check.cpp -- milestone M10 (Unreal.md U29): the pid, sampled and continuous,
// and rear_driveline.ombd whole.
//
//     m10_check SpeedHold.csv            Examples/SpeedHold.ombd
//     m10_check --fine SpeedHold.csv     the same, run at a 0.1 ms step
//     m10_check --sampled m10_sampled.csv
//     m10_check --limits m10_limits.csv
//     m10_check --light m10_light.csv    a gearbox whose input weighs nothing
//     m10_check --rear rear.csv          Examples/wheeled/rear_driveline.ombd with its experiment
//     m10_check --idle idle.csv          the same model alone, idling
//     m10_check --same coarse.csv fine.csv <limit>
//
// Reads ombd_run's CSV of a run with the inputs that m10.bat gives. The rows may
// fall anywhere: they needn't be at samples.
//
//   SpeedHold    A closed form: a constant acceleration until the throttle comes off
//                its limit, and a damped second-order response after it.
//   sampled      The torque is constant between samples, so the motion is worked out
//                exactly. The slope comes from solving the least-squares fit itself
//                (D236), not from the weights that the generated code has.
//   limits       D235's law in steps of 2e-6 s, beside the motion.
//   light        The turbine weighs nothing, so its speed follows from the other two:
//                the gear's when the gear can hold, or else the one at which the
//                converter gives just what the gear passes (D227, D232).
//   rear, idle   Once settled, no net torque acts, so the speed is the setpoint and
//                the throttle is where the engine's map crosses zero.
//   same         One run at two steps: every column within the limit, relative to its
//                highest.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double M10_pi  = 3.14159265358979323846;
static const double M10_rpm = 2 * M10_pi / 60;
static const double M10_deg = M10_pi / 180;

//////////////////////////////////////////////////////////////////////////////
// The CSV
//////////////////////////////////////////////////////////////////////////////

enum { M10_COLUMNS = 10 };

struct M10_Run
{
    const char *path;
    int         columns;
    int         rows;
    char        header[1024];
    char       *names[ M10_COLUMNS ];
    double     *values;                      // rows of `columns`, the first of which is time
};

static bool M10_load( const char *path, M10_Run *run )
{
    memset( run, 0, sizeof( *run ) );
    run->path = path;
    FILE *in = fopen( path, "r" );
    if ( in == NULL || fgets( run->header, sizeof( run->header ), in ) == NULL )
    {
        fprintf( stderr, "m10_check: can't read %s\n", path );
        return false;
    }
    for ( char *name = strtok( run->header, ",\r\n" ) ; name != NULL && run->columns < M10_COLUMNS ; name = strtok( NULL, ",\r\n" ) )
    {
        run->names[ run->columns++ ] = name;
    }
    int  room = 0;
    char line[1024];
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        if ( run->rows == room )
        {
            room        = room * 2 + 1024;
            run->values = (double *)realloc( run->values, (size_t)room * run->columns * sizeof( double ) );
            if ( run->values == NULL ) return false;
        }
        int n = 0;
        for ( char *cell = strtok( line, ",\r\n" ) ; cell != NULL && n < run->columns ; cell = strtok( NULL, ",\r\n" ) )
        {
            run->values[ (size_t)run->rows * run->columns + n++ ] = atof( cell );
        }
        if ( n != run->columns )
        {
            fprintf( stderr, "m10_check: row %d of %s has %d columns, not %d\n", run->rows + 1, path, n, run->columns );
            return false;
        }
        run->rows++;
    }
    fclose( in );
    return run->rows > 0;
}

static const double *M10_row( const M10_Run *run, int i ) { return run->values + (size_t)i * run->columns; }

// The columns after time must be these, in this order, and the run this long.
static bool M10_expect( const M10_Run *run, const char *const names[], int count, double least )
{
    bool ok = run->columns == count + 1 && strcmp( run->names[0], "time" ) == 0;
    for ( int i = 0 ; i < count && ok ; i++ ) ok = strcmp( run->names[ i + 1 ], names[i] ) == 0;
    if ( !ok ) fprintf( stderr, "m10_check: %s hasn't the columns this reads\n", run->path );
    if ( ok && M10_row( run, run->rows - 1 )[0] < least )
    {
        fprintf( stderr, "m10_check: %s stops at %g s, too soon to tell\n", run->path, M10_row( run, run->rows - 1 )[0] );
        ok = false;
    }
    return ok;
}

static void M10_worst( double *worst, double value )
{
    value = fabs( value );
    if ( !( value <= *worst ) ) *worst = value;      // a NaN is the worst of all
}

static bool M10_report( const char *what, double worst, double limit )
{
    bool ok = worst <= limit;
    printf( "  %-38s %.3g (limit %.3g) %s\n", what, worst, limit, ok ? "ok" : "FAILED" );
    return ok;
}

static bool M10_reportCount( const char *what, int count, int least )
{
    bool ok = count >= least;
    printf( "  %-38s %d (at least %d) %s\n", what, count, least, ok ? "ok" : "FAILED" );
    return ok;
}

//////////////////////////////////////////////////////////////////////////////
// SpeedHold.ombd, in closed form
//////////////////////////////////////////////////////////////////////////////

// J w' = -40 + 200 u with J = 2. Until the error is 100 rpm, u = 1 and w' = 80.
// From there, with e the error and u = kp e + I: e'' + 100 kp e' + 100 ki e = 0,
// from e = 1 / kp and e' = -80, since I is still 0.
static void M10_speedHold( double t, double *speed, double *throttle )
{
    const double kp = 0.01 / M10_rpm, ki = 0.02 / M10_rpm, goal = 1500 * M10_rpm;
    const double off = ( goal - 1 / kp ) / 80;
    if ( t < off )
    {
        *speed    = 80 * t;
        *throttle = 1;
        return;
    }
    double root = sqrt( 2500 * kp * kp - 100 * ki );             // it's overdamped
    double r1   = -50 * kp + root, r2 = -50 * kp - root;
    double b    = ( -80 - r1 / kp ) / ( r2 - r1 );
    double a    = 1 / kp - b;
    double x1   = a * exp( r1 * ( t - off ) ), x2 = b * exp( r2 * ( t - off ) );
    *speed    = goal - x1 - x2;
    *throttle = 0.2 - ( r1 * x1 + r2 * x2 ) / 100;               // from e' = -w' = 20 - 100 u
}

// The integral starts growing at the first step after the throttle comes off its
// limit, so up to a step late. At ki e = 2 per second there, that's 2e-3 of
// throttle at a 1 ms step, and `fine`, at 0.1 ms, must be ten times closer.
static bool M10_compareSpeedHold( const M10_Run *run, double fine )
{
    double speed = 0, throttle = 0, top = 0;
    int    limited = 0;
    for ( int i = 0 ; i < run->rows ; i++ )
    {
        const double *v = M10_row( run, i );
        double w, u;
        M10_speedHold( v[0], &w, &u );
        M10_worst( &speed, ( v[1] - w ) / ( 1500 * M10_rpm ) );
        M10_worst( &throttle, v[2] - u );
        top      = fmax( top, v[1] / M10_rpm );
        limited += v[2] == 1 ? 1 : 0;
    }
    bool ok = M10_report( "engine_speed / 1500 rpm", speed, 1.5e-4 * fine );
    ok = M10_report( "engine.throttle", throttle, 2e-3 * fine ) && ok;
    ok = M10_report( "rpm past 1500, at the most", top - 1500, 5 ) && ok;
    ok = M10_reportCount( "rows at the limit", limited, 180 ) && ok;
    return ok;
}

static bool M10_checkSpeedHold( const M10_Run *run ) { return M10_compareSpeedHold( run, 1 ); }
static bool M10_checkFine( const M10_Run *run )      { return M10_compareSpeedHold( run, 0.1 ); }

//////////////////////////////////////////////////////////////////////////////
// The two cascades
//////////////////////////////////////////////////////////////////////////////

struct M10_Pid
{
    double kp, ki, kd;                       // SI
    double low, high;
    double period;                           // 0 for a continuous one
    double integral;
    double output;
    double errorBefore;
    double inputs[5];                        // oldest first
    int    count;
    int    taken;
};

static double M10_wanted( double a, double b, double t ) { return a * M10_deg * sin( 2 * t ) + b * M10_deg * sin( 9 * t ); }

// The slope at the newest of these inputs of the parabola closest to them, from
// its normal equations. Time is in samples, and 0 is the newest.
static double M10_slope( const double *inputs, int count )
{
    int    terms = count < 3 ? count : 3;
    double a[3][4] = {};
    for ( int i = 0 ; i < count ; i++ )
    {
        double t        = i - ( count - 1 );
        double power[3] = { 1, t, t * t };
        for ( int r = 0 ; r < terms ; r++ )
        {
            for ( int c = 0 ; c < terms ; c++ ) a[r][c] += power[r] * power[c];
            a[r][3] += power[r] * inputs[i];
        }
    }
    for ( int p = 0 ; p < terms ; p++ )
    {
        for ( int r = 0 ; r < terms ; r++ )
        {
            if ( r == p ) continue;
            double f = a[r][p] / a[p][p];
            for ( int c = 0 ; c < 4 ; c++ ) a[r][c] -= f * a[p][c];
        }
    }
    return terms > 1 ? a[1][3] / a[1][1] : 0;
}

static void M10_take( M10_Pid *p, double setpoint, double input )
{
    double error = setpoint - input;
    double grown = p->taken > 0 ? p->ki * p->period * 0.5 * ( error + p->errorBefore ) : 0;
    if ( p->count == 5 )
    {
        memmove( p->inputs, p->inputs + 1, 4 * sizeof( double ) );
        p->count--;
    }
    p->inputs[ p->count++ ] = input;
    double direct = p->kp * error - p->kd * M10_slope( p->inputs, p->count ) / p->period;
    double before = direct + p->integral;
    if ( ( grown > 0 && before < p->high ) || ( grown < 0 && before > p->low ) ) p->integral += grown;
    p->output      = fmin( p->high, fmax( p->low, direct + p->integral ) );
    p->errorBefore = error;
    p->taken++;
}

static bool M10_reportBoth( const char *name, const int at[2] )
{
    char what[64];
    snprintf( what, sizeof( what ), "rows with %s at each limit", name );
    return M10_reportCount( what, at[0] < at[1] ? at[0] : at[1], 10 );
}

static void M10_countLimits( const M10_Pid *p, double output, int at[2] )
{
    if ( output == p->low )  at[0]++;
    if ( output == p->high ) at[1]++;
}

static bool M10_checkSampled( const M10_Run *run )
{
    M10_Pid outer = { 1.5 * M10_rpm / M10_deg, 0.4 * M10_rpm / M10_deg, 0.06 * M10_rpm / M10_deg, -60 * M10_rpm, 50 * M10_rpm, 0.01 };
    M10_Pid inner = { 0.02 / M10_rpm, 0.15 / M10_rpm, 0, -0.5, 0.4, 0.005 };
    M10_Pid law   = { 0.3, 0.8, 0.1, -1, 0.8, 0.03 };
    M10_Pid slope = { 0, 0, -1, -INFINITY, INFINITY, 0.02 };
    M10_Pid *all[4]    = { &outer, &inner, &law, &slope };
    double   worst[6]  = { 0 };
    double   scale[6]  = { M10_pi, 60 * M10_rpm, 60 * M10_rpm, 0.5, 1, 7 };
    int      at[3][2]  = { { 0 } };
    double   t = 0, x = 0, w = 0;
    for ( int i = 0 ; i < run->rows ; i++ )
    {
        const double *v = M10_row( run, i );
        while ( t < v[0] - 1e-9 )            // a sample at the row's own time comes after it
        {
            double held = outer.output;
            if ( outer.taken * outer.period < t + 1e-9 ) M10_take( &outer, M10_wanted( 80, 30, t ), x );
            if ( inner.taken * inner.period < t + 1e-9 ) M10_take( &inner, held, w );
            if ( law.taken * law.period < t + 1e-9 )     M10_take( &law, 0.4, 3 * sin( 4 * t ) );
            if ( slope.taken * slope.period < t + 1e-9 ) M10_take( &slope, 0, sin( 7 * t ) );
            double next = v[0];
            for ( int k = 0 ; k < 4 ; k++ ) next = fmin( next, all[k]->taken * all[k]->period );
            double h = next - t, a = inner.output / 0.04;
            x += h * ( w + 0.5 * h * a );
            w += h * a;
            t  = next;
        }
        double exact[6] = { x, w, outer.output, inner.output, law.output, slope.output };
        for ( int k = 0 ; k < 6 ; k++ ) M10_worst( &worst[k], ( v[ k + 1 ] - exact[k] ) / scale[k] );
        for ( int k = 0 ; k < 3 ; k++ ) M10_countLimits( all[k], v[ k + 3 ], at[k] );
    }
    static const char *const names[6] = { "angle / pi", "speed / 60 rpm", "outer.output / 60 rpm", "inner.output / 0.5 N m", "law.output", "slope.output / 7" };
    bool ok = true;
    for ( int k = 0 ; k < 6 ; k++ ) ok = M10_report( names[k], worst[k], k < 4 ? 1e-7 : 1e-9 ) && ok;
    ok = M10_reportBoth( "outer", at[0] ) && ok;
    ok = M10_reportBoth( "inner", at[1] ) && ok;
    ok = M10_reportBoth( "law", at[2] ) && ok;
    return ok;
}

// A continuous pid's output now, and the rate its integral grows at.
static double M10_now( const M10_Pid *p, double setpoint, double input, double *rate )
{
    double error = setpoint - input;
    double free  = p->kp * error + p->integral;
    *rate = p->ki * error;
    if ( ( free >= p->high && *rate > 0 ) || ( free <= p->low && *rate < 0 ) ) *rate = 0;
    return fmin( p->high, fmax( p->low, free ) );
}

// Whether the integral is growing just to keep the output at its limit. In steps,
// it grows in some and waits in others, and the output stays a hair inside.
static bool M10_stays( const M10_Pid *p, double output, double rate )
{
    double near = 1e-5 * ( p->high - p->low );
    return ( rate > 0 && output > p->high - near ) || ( rate < 0 && output < p->low + near );
}

static bool M10_checkLimits( const M10_Run *run )
{
    M10_Pid outer = { 1.5 * M10_rpm / M10_deg, 2 * M10_rpm / M10_deg, 0, -60 * M10_rpm, 50 * M10_rpm };
    M10_Pid inner = { 0.02 / M10_rpm, 0.15 / M10_rpm, 0, -0.5, 0.4 };
    double  worst[4] = { 0 };
    double  scale[4] = { M10_pi, 60 * M10_rpm, 60 * M10_rpm, 0.5 };
    int     at[2][2] = { { 0 } };
    int     stays    = 0;                    // steps that an integral spent keeping its output at a limit
    double  t = 0, x = 0, w = 0;
    for ( int i = 0 ; i < run->rows ; i++ )
    {
        const double *v     = M10_row( run, i );
        int           steps = (int)ceil( ( v[0] - t ) / 2e-6 - 1e-6 );
        double        h     = steps > 0 ? ( v[0] - t ) / steps : 0;
        double        grow[2], out[2];
        for ( int k = 0 ; k < steps ; k++, t += h )
        {
            // The midpoint rule for the motion; the integrals switch, so theirs is Euler's.
            out[0] = M10_now( &outer, M10_wanted( 60, 20, t ), x, &grow[0] );
            out[1] = M10_now( &inner, out[0], w, &grow[1] );
            double middle = w + 0.5 * h * out[1] / 0.04;
            stays += M10_stays( &outer, out[0], grow[0] ) || M10_stays( &inner, out[1], grow[1] ) ? 1 : 0;
            outer.integral += h * grow[0];
            inner.integral += h * grow[1];
            double unused;
            out[0] = M10_now( &outer, M10_wanted( 60, 20, t + 0.5 * h ), x + 0.5 * h * w, &unused );
            out[1] = M10_now( &inner, out[0], middle, &unused );
            x += h * middle;
            w += h * out[1] / 0.04;
        }
        out[0] = M10_now( &outer, M10_wanted( 60, 20, t ), x, &grow[0] );
        out[1] = M10_now( &inner, out[0], w, &grow[1] );
        double exact[4] = { x, w, out[0], out[1] };
        for ( int k = 0 ; k < 4 ; k++ ) M10_worst( &worst[k], ( v[ k + 1 ] - exact[k] ) / scale[k] );
        M10_countLimits( &outer, v[3], at[0] );
        M10_countLimits( &inner, v[4], at[1] );
    }
    static const char *const names[4] = { "angle / pi", "speed / 60 rpm", "outer.output / 60 rpm", "inner.output / 0.5 N m" };
    bool ok = true;
    for ( int k = 0 ; k < 4 ; k++ ) ok = M10_report( names[k], worst[k], k < 2 ? 1e-3 : 2e-3 ) && ok;      // kp makes more of an output's error
    ok = M10_reportBoth( "outer", at[0] ) && ok;
    ok = M10_reportBoth( "inner", at[1] ) && ok;
    ok = M10_reportCount( "ms spent staying at a limit", stays / 500, 10 ) && ok;
    return ok;
}

//////////////////////////////////////////////////////////////////////////////
// m10_light.ombd
//////////////////////////////////////////////////////////////////////////////

struct M10_Curve
{
    double s[4];
    double v[4];
};

static const M10_Curve M10_converter = { { 0, 0.5, 0.8, 0.9 }, { 12, 13, 16, 26 } };
static const M10_Curve M10_gain      = { { 0, 0.5, 0.8, 0.9 }, { 2.0, 1.5, 1.05, 1.0 } };

static double M10_read( const M10_Curve *c, double s )
{
    if ( s <= c->s[0] ) return c->v[0];
    for ( int i = 1 ; i < 4 ; i++ )
    {
        if ( s <= c->s[i] ) return c->v[ i - 1 ] + ( c->v[i] - c->v[ i - 1 ] ) * ( s - c->s[ i - 1 ] ) / ( c->s[i] - c->s[ i - 1 ] );
    }
    return c->v[3];
}

// The converter's torque from the pump and to the turbine (D227).
static void M10_convert( double pump, double turbine, double *from, double *to )
{
    double fast = fmax( pump, turbine ), slow = fmin( pump, turbine );
    *from = *to = 0;
    if ( fast <= 0 ) return;
    double s       = slow / fast;
    double through = pow( fast / M10_read( &M10_converter, s ), 2 );
    if ( s > 0.9 ) through *= ( 1 - s ) / 0.1;
    *from = pump >= turbine ? through : -through;
    *to   = pump >= turbine ? through * M10_read( &M10_gain, s ) : -through;
}

static const double M10_ratios[4] = { 3.5, 2.1, 1.4, 1.0 };
static const double M10_capacity  = 250;

// The turbine's speed. More of it means less torque, so where the gear can't hold,
// halving finds the speed at which the converter gives what the gear passes.
static double M10_turbine( double pump, double held, bool *slips )
{
    double from, to;
    M10_convert( pump, held, &from, &to );
    *slips = fabs( to ) > M10_capacity;
    if ( !*slips ) return held;
    double wanted = to > 0 ? M10_capacity : -M10_capacity;
    double low    = to > 0 ? held : held - 1000;
    double high   = to > 0 ? held + 1000 : held;
    for ( int i = 0 ; i < 60 ; i++ )
    {
        double middle = 0.5 * ( low + high );
        M10_convert( pump, middle, &from, &to );
        if ( to > wanted ) low = middle;
        else               high = middle;
    }
    return 0.5 * ( low + high );
}

static void M10_lightRates( const double q[2], double throttle, double ratio, double rate[2] )
{
    bool   slips;
    double from, to;
    double x = fmin( fmax( q[0] / ( 6000 * M10_rpm ), 0 ), 1 );
    M10_convert( q[0], M10_turbine( q[0], ratio * q[1], &slips ), &from, &to );
    rate[0] = ( -10 - 120 * x + 340 * throttle - from ) / 0.2;
    rate[1] = ratio * to / 0.2;
}

static bool M10_checkLight( const M10_Run *run )
{
    static const double changes[4][2] = { { 0, 1 }, { 0.5, 0 }, { 3, 0.6 }, { 3.5, 0.2 } };          // as m10.bat gives them
    double worst[3] = { 0 };
    double top      = 0;
    double q[2]     = { 0, 0 };
    double t        = 0;
    int    gear = 1, taken = 0, wrong = 0, slipping = 0, shifts = 0;
    for ( int i = 0 ; i < run->rows ; i++ )
    {
        const double *v = M10_row( run, i );
        double throttle = 0;
        while ( t < v[0] - 1e-9 )
        {
            throttle = 0;
            for ( int c = 0 ; c < 4 ; c++ ) throttle = t > changes[c][0] - 1e-6 ? changes[c][1] : throttle;
            if ( taken * 0.05 < t + 1e-9 )
            {
                static const double up[3] = { 1700, 1800, 1900 }, down[3] = { 900, 1000, 1100 };
                int was = gear;
                if      ( gear < 4 && q[0] > up[ gear - 1 ] * M10_rpm )   gear++;
                else if ( gear > 1 && q[0] < down[ gear - 2 ] * M10_rpm ) gear--;
                shifts += gear != was ? 1 : 0;
                taken++;
            }
            double next  = fmin( v[0], taken * 0.05 );
            int    steps = (int)ceil( ( next - t ) / 1e-4 - 1e-6 );
            double h     = ( next - t ) / steps;
            for ( int k = 0 ; k < steps ; k++ )
            {
                static const double at[4] = { 0, 0.5, 0.5, 1 }, weight[4] = { 1, 2, 2, 1 };
                double sum[2] = { 0, 0 }, rate[2] = { 0, 0 };
                for ( int r = 0 ; r < 4 ; r++ )
                {
                    double z[2] = { q[0] + at[r] * h * rate[0], q[1] + at[r] * h * rate[1] };
                    M10_lightRates( z, throttle, M10_ratios[ gear - 1 ], rate );
                    sum[0] += weight[r] * rate[0];
                    sum[1] += weight[r] * rate[1];
                }
                q[0] += h / 6 * sum[0];
                q[1] += h / 6 * sum[1];
            }
            t = next;
        }
        bool   slips;
        double turbine = M10_turbine( q[0], M10_ratios[ gear - 1 ] * q[1], &slips );
        slipping += slips ? 1 : 0;
        wrong    += v[4] != gear ? 1 : 0;
        top       = fmax( top, q[0] );
        M10_worst( &worst[0], v[1] - q[0] );
        M10_worst( &worst[1], v[2] - turbine );
        M10_worst( &worst[2], v[3] - q[1] );
    }
    bool ok = M10_report( "rows in a wrong gear", wrong, 0 );
    ok = M10_report( "pump_speed / the highest", worst[0] / top, 1e-3 ) && ok;
    ok = M10_report( "turbine_speed / the highest", worst[1] / top, 1e-3 ) && ok;
    ok = M10_report( "wheel_speed / the highest", worst[2] / top, 1e-3 ) && ok;
    ok = M10_reportCount( "shifts", shifts, 4 ) && ok;
    ok = M10_reportCount( "rows with the gear slipping", slipping, 5 ) && ok;
    return ok;
}

//////////////////////////////////////////////////////////////////////////////
// rear_driveline.ombd, settled
//////////////////////////////////////////////////////////////////////////////

// Settled at 2500 rpm in 4th, which is 1:1, with the lock-up closed. The engine's
// map gives -18.5 N-m closed and 165 at half throttle there, so 0 between them.
static bool M10_checkRear( const M10_Run *run )
{
    const double *v    = M10_row( run, run->rows - 1 );
    double        goal = 2500 * M10_rpm;
    double        top  = 0;
    for ( int i = 0 ; i < run->rows ; i++ ) top = fmax( top, M10_row( run, i )[2] / goal );
    bool ok = M10_report( "dsh_rpm / 2500 rpm, less 1", fabs( v[2] / goal - 1 ), 1e-5 );
    ok = M10_report( "engine_rpm / 2500 rpm, less 1", fabs( v[1] / goal - 1 ), 1e-5 ) && ok;
    ok = M10_report( "sr, less 1", fabs( v[3] - 1 ), 1e-6 ) && ok;
    ok = M10_report( "gearbox.gear, less 4", fabs( v[4] - 4 ), 0 ) && ok;
    ok = M10_report( "lockupCtl.locked, less 1", fabs( v[5] - 1 ), 0 ) && ok;
    ok = M10_report( "throttle, by the engine's map", fabs( v[6] - 0.5 * 18.5 / 183.5 ), 1e-6 ) && ok;
    ok = M10_report( "past 2500 rpm, relative", top - 1, 0.01 ) && ok;
    return ok;
}

// Settled at 900 rpm in first, where the map's edge holds: -14 N-m closed and 120
// at half throttle. The gear is 3.5:1. The last of the error fades with kp / ki,
// 2.5 s, so some is left at 12 s.
static bool M10_checkIdle( const M10_Run *run )
{
    const double *v    = M10_row( run, run->rows - 1 );
    double        goal = 900 * M10_rpm;
    int           most = 0;
    for ( int i = 0 ; i < run->rows ; i++ ) most += M10_row( run, i )[3] == 0.25 ? 1 : 0;
    bool ok = M10_report( "engine_rpm / 900 rpm, less 1", fabs( v[1] / goal - 1 ), 3e-4 );
    ok = M10_report( "dsh_rpm by the gear, relative", fabs( v[2] * 3.5 / goal - 1 ), 3e-4 ) && ok;
    ok = M10_report( "idleGov.output, by the engine's map", fabs( v[3] - 0.5 * 14 / 134 ), 1e-5 ) && ok;
    ok = M10_report( "gearbox.gear, less 1", fabs( v[4] - 1 ), 0 ) && ok;
    ok = M10_reportCount( "rows at the upper limit", most, 10 ) && ok;
    return ok;
}

//////////////////////////////////////////////////////////////////////////////

static bool M10_checkSame( const M10_Run *a, const M10_Run *b, double limit )
{
    int  rows = a->rows < b->rows ? a->rows : b->rows;
    bool ok   = a->columns == b->columns;
    for ( int c = 1 ; c < a->columns && ok ; c++ ) ok = strcmp( a->names[c], b->names[c] ) == 0;
    for ( int i = 0 ; i < rows && ok ; i++ ) ok = fabs( M10_row( a, i )[0] - M10_row( b, i )[0] ) < 1e-6;
    if ( !ok )
    {
        printf( "  the two runs haven't the same columns and rows\n" );
        return false;
    }
    for ( int c = 1 ; c < a->columns ; c++ )
    {
        double worst = 0, top = 1e-300;
        for ( int i = 0 ; i < rows ; i++ )
        {
            M10_worst( &worst, M10_row( a, i )[c] - M10_row( b, i )[c] );
            top = fmax( top, fabs( M10_row( b, i )[c] ) );
        }
        char what[80];
        snprintf( what, sizeof( what ), "%s / its highest", a->names[c] );
        ok = M10_report( what, worst / top, limit ) && ok;
    }
    return M10_reportCount( "rows compared", rows, 100 ) && ok;
}

struct M10_Mode
{
    const char *flag;
    bool      ( *check )( const M10_Run *run );
    double      least;                       // the run's end, s
    int         count;
    const char *names[6];
};

static const M10_Mode M10_modes[7] =
{
    { "",          M10_checkSpeedHold, 4.99,  2, { "engine_speed", "engine.throttle" } },
    { "--fine",    M10_checkFine,      4.99,  2, { "engine_speed", "engine.throttle" } },
    { "--sampled", M10_checkSampled,   5.99,  6, { "angle", "speed", "outer.output", "inner.output", "law.output", "slope.output" } },
    { "--limits",  M10_checkLimits,    5.99,  4, { "angle", "speed", "outer.output", "inner.output" } },
    { "--light",   M10_checkLight,     3.99,  4, { "pump_speed", "turbine_speed", "wheel_speed", "shifter.gear" } },
    { "--rear",    M10_checkRear,      19.99, 6, { "engine_rpm", "dsh_rpm", "sr", "gearbox.gear", "lockupCtl.locked", "throttle" } },
    { "--idle",    M10_checkIdle,      11.99, 4, { "engine_rpm", "dsh_rpm", "idleGov.output", "gearbox.gear" } },
};

int main( int argc, char **argv )
{
    if ( argc == 5 && strcmp( argv[1], "--same" ) == 0 )
    {
        M10_Run a, b;
        if ( !M10_load( argv[2], &a ) || !M10_load( argv[3], &b ) ) return 2;
        printf( "m10_check: %s against %s\n", argv[2], argv[3] );
        bool same = M10_checkSame( &a, &b, atof( argv[4] ) );
        printf( "m10_check: %s\n", same ? "PASS" : "FAIL" );
        return same ? 0 : 1;
    }
    const M10_Mode *mode = argc == 2 ? &M10_modes[0] : NULL;
    for ( int i = 1 ; i < 7 && argc == 3 ; i++ ) mode = strcmp( argv[1], M10_modes[i].flag ) == 0 ? &M10_modes[i] : mode;
    if ( mode == NULL )
    {
        fprintf( stderr, "usage: m10_check [--fine | --sampled | --limits | --light | --rear | --idle] <run>.csv\n"
                         "       m10_check --same <run>.csv <finer>.csv <limit>\n" );
        return 2;
    }
    M10_Run run;
    if ( !M10_load( argv[ argc - 1 ], &run ) || !M10_expect( &run, mode->names, mode->count, mode->least ) ) return 2;
    printf( "m10_check: %s\n", run.path );
    bool ok = mode->check( &run );
    printf( "m10_check: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
