// m15_check.cpp -- milestone M15 (Unreal.md U34): uneven ground, and shocks that follow curves.
//
//     m15_check bump_rig.csv             Examples/wheeled/bump_rig.ombd: one corner over a bump
//     m15_check --half a.csv b.csv       the same run at half the step
//     m15_check --plane m15_plane.csv    level and sloping ground, as a map and without one
//     m15_check --rolls m15_bumps.csv    a guided wheel over bumps
//     m15_check --leans m15_bumps.csv    another, steered and leaning, where the ground twists
//     m15_check --shock m15_shock.csv    three weights on curved shocks
//
// Reads ombd_run's CSV. It shares no code with the back end, and works another way:
//
//   - a circle's ride on the ground (D246) is the highest of hundreds of places along it, where
//     the back end solves each piece of the ground for its highest point;
//   - every bristle is followed on its own, in small steps, where the back end keeps the bends
//     on a grid in the patch;
//   - the shocks and the rig are integrated here by hand-written equations, in small steps.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#define CHECK_NAME "m15_check"
#include "tire_check.h"

static const double PI   = 3.14159265358979323846;
static const double INCH = 0.0254, LB = 0.45359237, LBF = LB * 9.80665;

struct Vector
{
    double x, y, z;
};

static Vector operator+( Vector a, Vector b ) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static Vector operator-( Vector a, Vector b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static Vector operator*( double s, Vector a ) { return { s * a.x, s * a.y, s * a.z }; }
static double dot( Vector a, Vector b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vector cross( Vector a, Vector b ) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static Vector unit( Vector a ) { return ( 1 / sqrt( dot( a, a ) ) ) * a; }

//////////////////////////////////////////////////////////////////////////////
// Tables
//////////////////////////////////////////////////////////////////////////////

// Linear between the entries. Past the ends it holds, or with `on` follows the last segment.
static double Line_at( const std::vector<double> &grid, const std::vector<double> &values, double x, bool on )
{
    size_t last = grid.size() - 1, i = 1;
    if ( !on && x <= grid[0] )    return values[0];
    if ( !on && x >= grid[last] ) return values[last];
    while ( i < last && x > grid[i] ) i++;
    return values[i - 1] + ( values[i] - values[i - 1] ) * ( x - grid[i - 1] ) / ( grid[i] - grid[i - 1] );
}

// Over two axes: along the columns first, and then between the rows.
struct Sheet
{
    std::vector<double>              rows, columns;
    std::vector<std::vector<double>> values;
    bool                             rowsOn, columnsOn;
};

static double Sheet_at( const Sheet &s, double row, double column )
{
    std::vector<double> across;
    for ( const std::vector<double> &line : s.values ) across.push_back( Line_at( s.columns, line, column, s.columnsOn ) );
    return Line_at( s.rows, across, row, s.rowsOn );
}

//////////////////////////////////////////////////////////////////////////////
// The ground under a tire (D246)
//////////////////////////////////////////////////////////////////////////////

struct Ground
{
    std::vector<double> x, y;
    std::vector<double> z;                   // a row for each x
};

static double Ground_at( const Ground &g, double x, double y )
{
    size_t i = 1, j = 1;
    x = fmin( fmax( x, g.x.front() ), g.x.back() );
    y = fmin( fmax( y, g.y.front() ), g.y.back() );
    while ( i + 1 < g.x.size() && x > g.x[i] ) i++;
    while ( j + 1 < g.y.size() && y > g.y[j] ) j++;
    double        u = ( x - g.x[i - 1] ) / ( g.x[i] - g.x[i - 1] ), v = ( y - g.y[j - 1] ) / ( g.y[j] - g.y[j - 1] );
    const double *a = &g.z[( i - 1 ) * g.y.size() + j - 1], *b = a + g.y.size();
    return ( 1 - u ) * ( ( 1 - v ) * a[0] + v * a[1] ) + u * ( ( 1 - v ) * b[0] + v * b[1] );
}

// How high the center of a circle rides over (x, y), standing along (fx, fy).
static double Ground_ride( const Ground &g, double x, double y, double fx, double fy, double radius )
{
    const int places = 300;
    auto      height = [&]( double s ) { return Ground_at( g, x + fx * s, y + fy * s ) + sqrt( fmax( radius * radius - s * s, 0 ) ); };
    double    step = 2 * radius / places, best = -INFINITY, at = 0;
    for ( int i = 0 ; i <= places ; i++ )
    {
        double s = -radius + i * step, h = height( s );
        if ( h <= best ) continue;
        best = h;
        at   = s;
    }
    double low = fmax( at - step, -radius ), high = fmin( at + step, radius );
    for ( int i = 0 ; i < 40 ; i++ )
    {
        double a = low + ( high - low ) / 3, b = high - ( high - low ) / 3;
        if ( height( a ) < height( b ) ) low = a;
        else high = b;
    }
    return fmax( best, height( ( low + high ) / 2 ) );
}

// Where a tire meets the ground: the plane under it, and its own axes along that plane.
struct Stand
{
    Vector normal, x, y, origin;             // origin: straight down the wheel's plane from its center
    double height, camber;                   // the center's, square to the plane; and the lean, rad
};

static Stand Stand_at( const Ground &g, const Tire &tire, Vector center, Vector axis )
{
    const Vector up = { 0, 0, 1 };
    Vector ahead  = unit( cross( axis, up ) ), left = cross( up, ahead );
    Vector down   = unit( dot( axis, up ) * axis - up );
    Vector bottom = center + tire.radius * down;
    auto   ride   = [&]( double s, double t )
    {
        Vector p = bottom + s * ahead + t * left;
        return Ground_ride( g, p.x, p.y, ahead.x, ahead.y, tire.radius );
    };
    double squash = fmin( fmax( ride( 0, 0 ) - tire.radius - bottom.z, 0 ), tire.radius );
    double patch  = 2 * sqrt( tire.radius * tire.radius - pow( tire.radius - squash, 2 ) );
    if ( patch < tire.width / 2 ) patch = tire.width / 2;
    double fl = ride( patch / 2, tire.width / 4 ), fr = ride( patch / 2, -tire.width / 4 );
    double rl = ride( -patch / 2, tire.width / 4 ), rr = ride( -patch / 2, -tire.width / 4 );
    double climb = ( ( fl + fr ) / 2 - ( rl + rr ) / 2 ) / patch, bank = ( ( fl + rl ) / 2 - ( fr + rr ) / 2 ) / ( tire.width / 2 );
    double level = ( fl + fr + rl + rr ) / 4 - tire.radius * sqrt( 1 + climb * climb );

    Stand  s;
    Vector on = { bottom.x, bottom.y, level };
    s.normal = unit( cross( ahead + climb * up, left + bank * up ) );
    s.height = dot( center - on, s.normal );
    s.camber = asin( dot( axis, s.normal ) );
    s.x      = unit( cross( axis, s.normal ) );
    s.y      = cross( s.normal, s.x );
    s.origin = center + ( s.height / cos( s.camber ) ) * unit( dot( axis, s.normal ) * axis - s.normal );
    return s;
}

//////////////////////////////////////////////////////////////////////////////
// The tread
//////////////////////////////////////////////////////////////////////////////

// Every bristle of a tread, with its bend along the patch's own axes. They're 1 mm apart
// around the tire, in strips across it. With `half`, the strips cover y > 0 alone, and
// the other half does the same.
struct Tread
{
    enum { ACROSS = 6000 };
    int                 strips;
    bool                half;
    double              rolled;
    Stand               was;
    std::vector<double> bendX, bendY;
    std::vector<char>   down;
};

static void Tread_start( Tread *t, int strips, bool half, const Stand &here )
{
    t->strips = strips;
    t->half   = half;
    t->rolled = 0;
    t->was    = here;
    t->bendX.assign( (size_t)strips * Tread::ACROSS, 0 );
    t->bendY.assign( (size_t)strips * Tread::ACROSS, 0 );
    t->down.assign( (size_t)strips * Tread::ACROSS, 0 );
}

// The tire has turned by `turn` about its axis and stands at `now`: move its bristles, and
// add up the ground's force and its moment about the normal, at the place's origin.
static Forces Tread_move( Tread *t, const Tire &tire, const Stand &now, double turn )
{
    const double spacing = 1e-3;
    const Stand &was     = t->was;
    Forces       f       = {};
    double       pitched = -asin( dot( now.x, was.normal ) / cos( was.camber ) );  // the patch's own turn, about the spin axis
    double       turned  = turn - pitched;
    double       rolling = Tire_rolling( tire, fmin( now.height / cos( now.camber ), tire.radius ) );
    double       before  = t->rolled;
    t->rolled += rolling * turned;
    double dy   = ( t->half ? 0.5 : 1 ) * tire.width / t->strips;
    double cell = ( t->half ? 2 : 1 ) * spacing * dy / cos( now.camber );
    double xx = dot( was.x, now.x ), xy = dot( was.x, now.y ), yx = dot( was.y, now.x ), yy = dot( was.y, now.y );
    Vector shift = now.origin - was.origin;
    for ( int j = 0 ; j < t->strips ; j++ )
    {
        double y     = ( t->half ? 0 : -tire.width / 2 ) + ( j + 0.5 ) * dy;
        double a     = Tire_half( tire, y, now.height, now.camber );
        double side  = y / cos( now.camber ), sideWas = y / cos( was.camber );
        int    first = (int)ceil( ( t->rolled - a ) / spacing ), last = (int)floor( ( t->rolled + a ) / spacing );
        size_t row   = (size_t)j * Tread::ACROSS;
        for ( int i = first - 40 ; i <= last + 40 ; i++ )
        {
            size_t at = row + ( i + 10 * Tread::ACROSS ) % Tread::ACROSS;
            if ( a == 0 || i < first || i > last )
            {
                t->down[at] = 0;
                continue;
            }
            double x = i * spacing - t->rolled, ex = 0, ey = 0;
            if ( t->down[at] )
            {
                double xWas = i * spacing - before;
                Vector root = shift + x * now.x + side * now.y - xWas * was.x - sideWas * was.y;
                double bx = t->bendX[at], by = t->bendY[at];
                ex = bx * xx + by * yx + dot( root, now.x );
                ey = bx * xy + by * yy + dot( root, now.y ) + turned * sin( now.camber ) * x;
            }
            t->down[at] = 1;
            double u = x / a;
            if ( Bristle_slide( tire, tire.mu * 1.5 * tire.pressure * ( 1 - u * u ), &ex, &ey ) ) f.sliding += cell;
            t->bendX[at] = ex;
            t->bendY[at] = ey;
            double px = -tire.shear[0] * ex * cell, py = -tire.shear[1] * ey * cell;
            f.fx += px;
            f.fy += py;
            f.mz += x * py - side * px;
        }
    }
    t->was = now;
    return f;
}

//////////////////////////////////////////////////////////////////////////////
// Ground that is a plane
//////////////////////////////////////////////////////////////////////////////

static void checkSame( const Table &table, const char *other )
{
    static const char *const names[] = { "_x.disp.pos", "_z.disp.pos", "_j.angle.vel", ".Fx", ".Fy", ".Fz", ".Mx", ".My", ".Mz", ".deflection", ".camber",
                                         ".patch_length", ".slide_fraction" };
    printf( "%s against flat: the largest difference over the whole run\n", other );
    for ( const char *name : names )
    {
        const std::vector<double> &a = Table_column( table, "flat", name ), &b = Table_column( table, other, name );
        double worst = 0, most = 0;
        for ( size_t row = 0 ; row < table.rows ; row++ )
        {
            worst = fmax( worst, isnan( b[row] ) ? INFINITY : fabs( a[row] - b[row] ) );
            most  = fmax( most, fabs( a[row] ) );
        }
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", name + 1, most );
        expectBelow( what, worst, 1e-6 * most );
    }
}

static int checkPlane( const Table &table )
{
    checkSame( table, "level" );
    checkSame( table, "slope" );
    double slid = 0;
    for ( double v : Table_column( table, "", "flat.slide_fraction" ) ) slid = fmax( slid, v );
    expectAbove( "the most of the patch that slid", slid, 0.1 );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Guided wheels over bumps
//////////////////////////////////////////////////////////////////////////////

static void checkWheel( const Table &table, const char *name, Vector start, double steer, double lean )
{
    const Ground ground = { { 0, 0.8, 1.3, 1.6, 2.4, 3.0, 4.2 },
                            { -1, 0, 1, 2 },
                            { 0, 0, 0, 0,  0, 0, 0.02, -0.03,  0.2, 0.2, 0.15, 0.02,  0.2, 0.2, 0.24, 0.1,  0, 0, 0.05, 0.16,  0.15, 0.15, 0.03, 0.08,  0, 0, 0, 0 } };
    const Tire   tire     = { 240e3, 0.45, 0.3, { 6e7, 5e7 }, 0.8, 0, NULL, NULL };
    const int    substeps = 20;              // of 5 ms
    const double spin     = 5.68;
    const Vector axis     = { -sin( steer ) * cos( lean ), cos( steer ) * cos( lean ), sin( lean ) };
    static const char *const names[7] = { ".Fx", ".Fy", ".Fz", ".Mz", ".camber", ".loaded_radius", ".patch_length" };
    const std::vector<double> &time = Table_column( table, "", "time" );
    const std::vector<double> &x    = Table_column( table, name, "_x.disp.pos" );
    const std::vector<double> &z    = Table_column( table, name, "_z.disp.pos" );
    const std::vector<double> *seen[7];
    for ( int k = 0 ; k < 7 ; k++ ) seen[k] = &Table_column( table, name, names[k] );

    Tread  tread;
    double worst[7] = {}, most[7] = {}, climbs[2] = {}, airborne = 0;
    int    flights = 0;
    Tread_start( &tread, 50, false, Stand_at( ground, tire, start + Vector{ x[0], 0, z[0] }, axis ) );
    for ( size_t row = 1 ; row < table.rows ; row++ )
    {
        double dt = ( time[row] - time[row - 1] ) / substeps;
        Stand  s  = tread.was;
        Forces f  = {};
        for ( int n = 1 ; n <= substeps ; n++ )
        {
            double part = (double)n / substeps;
            s = Stand_at( ground, tire, start + Vector{ x[row - 1] + part * ( x[row] - x[row - 1] ), 0, z[row - 1] + part * ( z[row] - z[row - 1] ) }, axis );
            f = Tread_move( &tread, tire, s, spin * dt );
        }
        if ( time[row] < 0.25 ) continue;                    // it starts with a jolt, which the patch then rolls out of
        double lower   = s.height / cos( s.camber );
        bool   touches = Tire_rest( tire, s.height, s.camber, 2000 ).area > 0;
        Rest   rest    = {};
        if ( touches ) rest = Tire_rest( tire, s.height, s.camber, 20000 );
        const double here[7] = { f.fx, f.fy, rest.load, f.mz, s.camber, touches ? fmin( lower, tire.radius ) : tire.radius, rest.length };
        double       slope   = s.x.z / sqrt( 1 - s.x.z * s.x.z );
        climbs[0] = fmin( climbs[0], slope );
        climbs[1] = fmax( climbs[1], slope );
        for ( int k = 0 ; k < 7 ; k++ )
        {
            double v = ( *seen[k] )[row];
            worst[k] = fmax( worst[k], isnan( v ) ? INFINITY : fabs( v - here[k] ) );
            most[k]  = fmax( most[k], fabs( here[k] ) );
            if ( lower > tire.radius + 1e-3 && k < 4 ) airborne = fmax( airborne, fabs( v ) );
        }
        if ( lower > tire.radius + 1e-3 ) flights++;
    }
    printf( "%s: the largest difference, from 0.25 s on; the ground's slope runs from %.3f to %.3f\n", name, climbs[0], climbs[1] );
    double grip = tire.mu * most[2];
    // The back end cuts the patch into 8 rows, which costs it up to 1.3% of the grip here. With
    // 24 rows it comes to within 0.6% (U34).
    const double rooms[7] = { 0.02 * grip, 0.02 * grip, 3e-3 * most[2], 0.01 * grip * 0.1, 1e-5, 2e-5, 3e-3 };
    for ( int k = 0 ; k < 7 ; k++ )
    {
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", names[k] + 1, most[k] );
        expectBelow( what, worst[k], rooms[k] );
    }
    if ( strcmp( name, "rolls" ) != 0 ) return;
    expectAbove( "rows in the air", flights, 15 );
    expectBelow( "forces in the air", airborne, 0 );
}

static int checkBumps( const Table &table, bool leans )
{
    if ( leans ) checkWheel( table, "leans", { -0.5, 1.45, 0.422 }, 4 * PI / 180, 3 * PI / 180 );
    else         checkWheel( table, "rolls", { -0.5, -0.5, 0.42 }, 0, 0 );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Curved shocks
//////////////////////////////////////////////////////////////////////////////

// A weight that moves along z, and what its shock pulls with at a length and a speed.
struct Bob
{
    const char *name;
    double      mass, push;                  // kg, N
    double      length, sign;                // m at the start; and how the length changes with z
    double ( *pull )( double length, double speed );
};

static double Both_pull( double length, double speed )
{
    static const std::vector<double> at = { 0.20, 0.30, 0.45, 0.55 }, force = { -24000, -9000, 3000, 20000 };
    static const Sheet damping = { { -0.8, -0.01, 0, 0.8 }, { 0.28, 0.31, 0.44, 0.47 },
                                   { { -5200, -1200, -1200, -1200 }, { -3000, -15, -15, -15 }, { 0, 0, 0, 0 }, { 2400, 2400, 2400, 4800 } }, true, false };
    return Line_at( at, force, length, true ) + Sheet_at( damping, speed, length );
}

static double Blow_pull( double length, double speed )
{
    static const std::vector<double> at = { -0.5, -0.1, 0, 0.1, 0.6 }, force = { -1100, -900, 0, 600, 750 };
    return 3e4 * ( length - 0.45 ) + Line_at( at, force, speed, false );
}

static double Turned_pull( double length, double speed )
{
    static const Sheet damping = { { 0.33, 0.39 }, { -0.7, 0, 0.7 }, { { -2600, 0, 1500 }, { -1400, 0, 1300 } }, true, false };
    return 5e4 * ( length - 0.42 ) + Sheet_at( damping, length, speed );
}

static int checkShock( const Table &table )
{
    // The table's reach that each run must go past, by its length and its speed.
    static const Bob    bobs[3]     = { { "both", 300, 7000, 0.40, 1, Both_pull }, { "blow", 200, 2500, 0.50, -1, Blow_pull }, { "turned", 250, 4000, 0.40, 1, Turned_pull } };
    static const double reach[3][4] = { { 0.28, 0.47, -0.8, 0.8 }, { 1, 0, -0.5, 0.6 }, { 0.33, 0.39, -0.7, 0.7 } };
    const std::vector<double> &time = Table_column( table, "", "time" );
    for ( int b = 0 ; b < 3 ; b++ )
    {
        const Bob &k    = bobs[b];
        auto       rate = [&]( double t, double z, double v )
        {
            double pull = k.pull( k.length + k.sign * z, k.sign * v );
            return ( k.push * sin( 11 * t ) - k.sign * pull ) / k.mass - 9.81;
        };
        const std::vector<double> &pos = Table_column( table, k.name, "_z.disp.pos" ), &vel = Table_column( table, k.name, "_z.disp.vel" );
        const int substeps = 500;            // of 5 ms, since a curve is steep near 0 speed
        double z = 0, v = 0, worst[2] = {}, most[2] = {}, ends[4] = { INFINITY, -INFINITY, INFINITY, -INFINITY };
        for ( size_t row = 1 ; row < table.rows ; row++ )
        {
            double dt = ( time[row] - time[row - 1] ) / substeps;
            for ( int n = 0 ; n < substeps ; n++ )           // Runge-Kutta
            {
                double t  = time[row - 1] + n * dt;
                double v1 = v, a1 = rate( t, z, v1 );
                double v2 = v + dt / 2 * a1, a2 = rate( t + dt / 2, z + dt / 2 * v1, v2 );
                double v3 = v + dt / 2 * a2, a3 = rate( t + dt / 2, z + dt / 2 * v2, v3 );
                double v4 = v + dt * a3, a4 = rate( t + dt, z + dt * v3, v4 );
                z += dt / 6 * ( v1 + 2 * v2 + 2 * v3 + v4 );
                v += dt / 6 * ( a1 + 2 * a2 + 2 * a3 + a4 );
            }
            worst[0] = fmax( worst[0], isnan( pos[row] ) ? INFINITY : fabs( pos[row] - z ) );
            worst[1] = fmax( worst[1], isnan( vel[row] ) ? INFINITY : fabs( vel[row] - v ) );
            most[0]  = fmax( most[0], fabs( z ) );
            most[1]  = fmax( most[1], fabs( v ) );
            ends[0]  = fmin( ends[0], k.length + k.sign * z );
            ends[1]  = fmax( ends[1], k.length + k.sign * z );
            ends[2]  = fmin( ends[2], k.sign * v );
            ends[3]  = fmax( ends[3], k.sign * v );
        }
        printf( "%s: lengths %.3f to %.3f m, speeds %.2f to %.2f m/s\n", k.name, ends[0], ends[1], ends[2], ends[3] );
        expectBelow( "place, m", worst[0], 1e-3 * most[0] );
        expectBelow( "speed, m/s", worst[1], 2e-3 * most[1] );
        bool past = ends[0] < reach[b][0] && ends[1] > reach[b][1] && ends[2] < reach[b][2] && ends[3] > reach[b][3];
        if ( !past ) allGood = false;
        printf( "  %s\n", past ? "it goes past both ends of its curve" : "it stays within its curve, so this shows too little  <-- WRONG" );
    }
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// bump_rig
//////////////////////////////////////////////////////////////////////////////

// In the x-z plane. The cart's place is known; the body moves up and down on it, the arm turns
// about its pivot on the body, and the wheel spins at the arm's end. The belt hangs on the
// wheel by the sidewall. Turning is about +y.
struct Rig
{
    double up, upRate;                       // the body
    double angle, rate;                      // the arm
    double wheel, wheelRate;                 // the wheel's turn
    double x, z, vx, vz, belt, beltRate;     // the belt
};

static void turn( double angle, double x, double z, double *outX, double *outZ )
{
    *outX = x * cos( angle ) + z * sin( angle );
    *outZ = z * cos( angle ) - x * sin( angle );
}

static int checkRig( const Table &table )
{
    static const double treadY[11] = { -6.25 * INCH, -5.75 * INCH, -4.75 * INCH, -3.5 * INCH, -2 * INCH, 0, 2 * INCH, 3.5 * INCH, 4.75 * INCH, 5.75 * INCH, 6.25 * INCH };
    static const double treadDrop[11] = { 1.5 * INCH, 1.48 * INCH, 1.26 * INCH, 0.9 * INCH, 0.55 * INCH, 0, 0.55 * INCH, 0.9 * INCH, 1.26 * INCH, 1.48 * INCH, 1.5 * INCH };
    const double psi  = LBF / ( INCH * INCH ), square = LB * INCH * INCH, g = 386.1 * INCH;
    const Tire   tire = { 20 * psi, 18.15 * INCH, 12.5 * INCH, { 42 * psi / INCH, 50 * psi / INCH }, 0.8, 11, treadY, treadDrop };
    Ground       ground = { { 0, 2.52, 84.12, 128.28, 132.96, 174.84, 176.76, 219.60, 219.84, 293.16 }, { -108, 108 }, {} };
    for ( double z : { 0.0, -0.02, -0.60, 7.80, 9.18, 21.51, 22.08, 11.76, 11.72, -0.92 } )
    {
        ground.z.push_back( z * INCH );
        ground.z.push_back( z * INCH );
    }
    for ( double &v : ground.x ) v *= INCH;
    for ( double &v : ground.y ) v *= INCH;
    const Sheet damping = { { 13.635, 13.885, 15.725, 15.975 }, { -50, -0.5, 0, 50 },
                            { { -5787.5, -3374.4, 0, 10000 }, { -4150, -41.5, 0, 10000 }, { -4150, -41.5, 0, 10000 }, { -4150, -41.5, 0, 18250 } }, false, true };
    const std::vector<double> stopAt = { 12.66, 12.76, 16.48, 16.58 }, stop = { -15000, 0, 0, 15000 };

    // Masses, and places from the pivot, with the arm as it is assembled.
    const double bodyMass = 2497 * LB, armMass = 91 * LB, wheelMass = 72 * LB, beltMass = 80 * LB;
    const double armTurn = 3000 * square, wheelTurn = 2000 * square, beltTurn = 13444 * square;
    const double pivotX = -131.125 * INCH, pivotZ = 17.39 * INCH;
    const double armAt[2] = { -12.875 * INCH, -0.69 * INCH }, hubAt[2] = { -18.875 * INCH, -1.035 * INCH };
    const double feet[2][2] = { { -9.295 * INCH, -1.835 * INCH }, { -9.325 * INCH, -1.511 * INCH } };      // the coil's, then the shock's
    const double tops[2][2] = { { -7.657 * INCH, 10.098 * INCH }, { -7.508 * INCH, 12.722 * INCH } };
    const double wallX = 2700 * LBF / INCH, wallZ = 6300 * LBF / INCH, lossX = 20 * LBF / INCH, lossZ = 100 * LBF / INCH;
    const double windup = 600000 * LBF * INCH, unwind = 2500 * LBF * INCH;

    static const char *const names[8] = { "body_up", "arm_angle", "spin", "shock_length", "bArm.hub.pos.z", "tire1.Fx", "tire1.Fz", "tire1.deflection" };
    const std::vector<double> &time = Table_column( table, "", "time" );
    const int    substeps = 200, every = 5;                  // of 5 ms; and the tread's own steps, in those
    const double speed = 117 * INCH;                         // reached in a second
    const Vector axis  = { 0, 1, 0 };
    std::vector<double> loads;                               // of the patch, by its squash, a tenth of a mm apart
    for ( int i = 0 ; i * 1e-4 < tire.radius ; i++ ) loads.push_back( Tire_rest( tire, tire.radius - i * 1e-4, 0, 4000 ).load );

    Rig    r = {};
    r.x = pivotX + hubAt[0];
    r.z = pivotZ + hubAt[1];
    Stand  under = Stand_at( ground, tire, { r.x, 0, r.z }, axis ), below = under;          // the belt, and the wheel
    Tread  tread;
    Forces grip = {};
    double worst[8] = {}, most[8] = {}, shortest = INFINITY, longest = 0, lightest = INFINITY, beltWas = 0, work = 0, stored = 0;
    Tread_start( &tread, 24, true, under );
    for ( size_t row = 1 ; row < table.rows ; row++ )
    {
        double dt = ( time[row] - time[row - 1] ) / substeps;
        double hx = 0, hz = 0, length = 0, load = 0;
        for ( int n = 0 ; n < substeps ; n++ )
        {
            double t = time[row - 1] + n * dt;
            double px = pivotX + ( t < 1 ? speed * t * t / 2 : speed * ( t - 0.5 ) ), v = speed * fmin( t, 1 ), ahead = t < 1 ? speed : 0;
            double ax, az;
            turn( r.angle, armAt[0], armAt[1], &ax, &az );
            turn( r.angle, hubAt[0], hubAt[1], &hx, &hz );
            double wx = px + hx, wz = pivotZ + r.up + hz;                                  // the wheel's center
            double wvx = v + r.rate * hz, wvz = r.upRate - r.rate * hx;
            if ( n % every == 0 )
            {
                under   = Stand_at( ground, tire, { r.x, 0, r.z }, axis );
                below   = Stand_at( ground, tire, { wx, 0, wz }, axis );
                grip    = Tread_move( &tread, tire, under, r.belt - beltWas );
                beltWas = r.belt;
            }

            // The spring and the shock, between the arm and the body. A pull turns the arm.
            double armTorque = 0;
            for ( int k = 0 ; k < 2 ; k++ )
            {
                double fx, fz;
                turn( r.angle, feet[k][0], feet[k][1], &fx, &fz );
                double lx = tops[k][0] - fx, lz = tops[k][1] - fz;
                length = sqrt( lx * lx + lz * lz );
                double growing = -( r.rate * fz * lx - r.rate * fx * lz ) / length;
                double pull    = k == 0 ? 2108 * LBF / INCH * ( length - 15.03 * INCH )
                                        : LBF * ( Sheet_at( damping, length / INCH, growing / INCH ) + Line_at( stopAt, stop, length / INCH, true ) );
                armTorque += pull * ( fz * lx - fx * lz ) / length;
            }

            // The sidewall, along the ground under the wheel and square to it.
            double mx = r.x - wx, mz = r.z - wz, ux = r.vx - wvx, uz = r.vz - wvz;
            double along  = -( wallX * ( mx * below.x.x + mz * below.x.z ) + lossX * ( ux * below.x.x + uz * below.x.z ) );
            double square2 = -( wallZ * ( mx * below.normal.x + mz * below.normal.z ) + lossZ * ( ux * below.normal.x + uz * below.normal.z ) );
            double fx = along * below.x.x + square2 * below.normal.x, fz = along * below.x.z + square2 * below.normal.z;      // on the belt
            double back = -( windup * ( r.belt - r.wheel ) + unwind * ( r.beltRate - r.wheelRate ) );

            // The ground, on the belt.
            double height = ( r.x - under.origin.x ) * under.normal.x + ( r.z - under.origin.z ) * under.normal.z;
            double deep   = fmax( tire.radius - height, 0 ) / 1e-4;
            size_t at     = (size_t)deep;
            load = at + 1 < loads.size() ? loads[at] + ( loads[at + 1] - loads[at] ) * ( deep - (double)at ) : NAN;
            double gx = load * under.normal.x + grip.fx * under.x.x, gz = load * under.normal.z + grip.fx * under.x.z;
            work += load * ( under.normal.x * r.vx + under.normal.z * r.vz ) * dt;

            // The body and the arm, by the work done as each of the two moves.
            double all = bodyMass + armMass + wheelMass;
            double sx  = armMass * ax + wheelMass * hx, sz = armMass * az + wheelMass * hz;
            double about = armMass * ( ax * ax + az * az ) + wheelMass * ( hx * hx + hz * hz ) + armTurn;
            double down  = -fz - all * g + r.rate * r.rate * sz;                          // all * up'' - sx * angle''
            double round = armTorque + ( hz * -fx - hx * -fz ) + g * sx - ahead * sz;     // about * angle'' - sx * up''
            double det   = all * about - sx * sx;
            double upAcc = ( down * about + sx * round ) / det, angleAcc = ( all * round + sx * down ) / det;
            double wheelAcc = ( -back - ( mz * fx - mx * fz ) ) / wheelTurn;
            double beltAcc  = ( back - Tire_rolling( tire, fmin( height, tire.radius ) ) * grip.fx ) / beltTurn;

            r.upRate    += dt * upAcc;
            r.rate      += dt * angleAcc;
            r.wheelRate += dt * wheelAcc;
            r.vx        += dt * ( fx + gx ) / beltMass;
            r.vz        += dt * ( ( fz + gz ) / beltMass - g );
            r.beltRate  += dt * beltAcc;
            r.up        += dt * r.upRate;
            r.angle     += dt * r.rate;
            r.wheel     += dt * r.wheelRate;
            r.x         += dt * r.vx;
            r.z         += dt * r.vz;
            r.belt      += dt * r.beltRate;
        }
        turn( r.angle, hubAt[0], hubAt[1], &hx, &hz );
        double wx = pivotX + ( time[row] < 1 ? speed * time[row] * time[row] / 2 : speed * ( time[row] - 0.5 ) ) + hx, wz = pivotZ + r.up + hz;
        double tall = ( wx - below.origin.x ) * below.normal.x + ( wz - below.origin.z ) * below.normal.z;
        const double here[8]  = { r.up, r.angle, r.wheelRate - r.rate, length, wz, grip.fx, load, fmax( tire.radius - tall, 0 ) };
        for ( int k = 0 ; k < 8 ; k++ )
        {
            double seen = Table_column( table, "", names[k] )[row];
            worst[k] = fmax( worst[k], isnan( seen ) ? INFINITY : fabs( seen - here[k] ) );
            most[k]  = fmax( most[k], fabs( here[k] ) );
        }
        shortest = fmin( shortest, length );
        longest  = fmax( longest, length );
        if ( time[row] > 2 ) lightest = fmin( lightest, load );
        if ( row == 1 || time[row] <= 1.5 ) stored = work;                                 // on the flat before the bump
    }
    printf( "bump_rig: the largest difference over the whole run\n" );
    static const double rooms[8] = { 0.002, 0.004, 0.01, 0.002, 0.002, 0.01, 0.01, 0.01 };
    for ( int k = 0 ; k < 8 ; k++ )
    {
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", names[k], most[k] );
        expectBelow( what, worst[k], rooms[k] * ( k == 5 ? tire.mu * most[6] : most[k] ) );       // Fx: of the grip, since the wheel rolls freely
    }
    printf( "what it goes through\n" );
    expectBelow( "the shock's shortest, in", shortest / INCH, 13.76 );                     // in its hydraulic stop
    expectAbove( "its longest, in", longest / INCH, 16.48 );                               // on its metal one
    expectBelow( "the most squash, in", most[7] / INCH, 4.65 );                            // clear of the run-flat insert
    expectBelow( "the least load, lbf", lightest / LBF, 300 );
    // The ground's plane shifts as the tire goes, so its pressure isn't quite a spring (U34).
    double lift = ( bodyMass + armMass + wheelMass + beltMass ) * g * 22.08 * INCH;
    expectBelow( "energy from the pressure, J", fabs( work - stored ), 1e-2 * lift );
    return allGood ? 0 : 1;
}

static int checkHalf( const Table &table, const Table &half )
{
    static const char *const names[8] = { "body_up", "arm_angle", "spin", "shock_length", "bArm.hub.pos.z", "tire1.Fx", "tire1.Fz", "tire1.deflection" };
    printf( "half the step: the largest difference over the whole run\n" );
    if ( half.rows != table.rows ) return 2;
    const std::vector<double> &weight = Table_column( table, "", "tire1.Fz" );
    for ( int k = 0 ; k < 8 ; k++ )
    {
        const std::vector<double> &a = Table_column( table, "", names[k] ), &b = Table_column( half, "", names[k] );
        double worst = 0, most = 0, load = 0;
        for ( size_t row = 0 ; row < table.rows ; row++ )
        {
            load  = fmax( load, weight[row] );
            worst = fmax( worst, isnan( a[row] + b[row] ) ? INFINITY : fabs( a[row] - b[row] ) );
            most  = fmax( most, fabs( a[row] ) );
        }
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", names[k], most );
        expectBelow( what, worst, 0.005 * ( k == 5 ? 0.8 * load : most ) );    // Fx: of the grip
    }
    return allGood ? 0 : 1;
}

int main( int argc, char **argv )
{
    if ( argc < 2 )
    {
        fprintf( stderr, "usage: m15_check [--plane | --rolls | --leans | --shock] file.csv, or --half file.csv half.csv\n" );
        return 2;
    }
    const char *mode = argc > 2 ? argv[1] : "";
    int         status = 2;
    Table       table, half;
    if ( strcmp( mode, "--half" ) == 0 )
    {
        if ( argc == 4 && tryReadTable( argv[2], &table ) && tryReadTable( argv[3], &half ) ) status = checkHalf( table, half );
    }
    else if ( !tryReadTable( argv[argc - 1], &table ) ) return 2;
    else if ( strcmp( mode, "--plane" ) == 0 ) status = checkPlane( table );
    else if ( strcmp( mode, "--rolls" ) == 0 ) status = checkBumps( table, false );
    else if ( strcmp( mode, "--leans" ) == 0 ) status = checkBumps( table, true );
    else if ( strcmp( mode, "--shock" ) == 0 ) status = checkShock( table );
    else if ( mode[0] == '\0' )                status = checkRig( table );
    printf( "m15_check: %s\n", status == 0 ? "PASS" : "FAIL" );
    return status;
}
