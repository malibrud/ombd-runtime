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
#include "ground_check.h"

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

static int checkRig( const Table &table )
{
    RigStory s = Rig_check( table, { "bump_rig", 117, {}, {}, { 0.002, 0.004, 0.01, 0.002, 0.002, 0.01, 0.01, 0.01 } } );
    printf( "what it goes through\n" );
    expectBelow( "the shock's shortest, in", s.shortest / INCH, 13.76 );                   // in its hydraulic stop
    expectAbove( "its longest, in", s.longest / INCH, 16.48 );                             // on its metal one
    expectBelow( "the most squash, in", s.squash / INCH, 4.65 );                           // clear of the run-flat insert
    expectBelow( "the least load, lbf", s.lightest / LBF, 300 );
    // The ground's plane shifts as the tire goes, so its pressure isn't quite a spring (U34).
    expectBelow( "energy from the pressure, J", s.pressed, 1e-2 * s.lift );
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
        if ( argc == 4 && tryReadTable( argv[2], &table ) && tryReadTable( argv[3], &half ) ) status = Rig_checkHalf( table, half, 0.005 );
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
