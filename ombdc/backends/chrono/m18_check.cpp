// m18_check.cpp -- milestone M18 (Unreal.md U38): the basic tire, on Chrono's own.
//
//     m18_check --slip m18_slip.csv            the forces against the rules of D252 to D261
//     m18_check --rest m18_rest.csv            two parked wheels, and one that coasts
//     m18_check --land m18_land.csv            two hard landings
//     m18_check --plane m18_plane.csv          level and sloping ground, as a map and without one
//     m18_check --half-land a.csv b.csv        the landings at half the step
//     m18_check --half-drive a.csv b.csv       one of the vehicle's drives at half the step
//     m18_check --beside basic.csv ombd.csv    a drive on each tire: printed, but the engine must agree
//     m18_check --twins a.ombd b.ombd          two vehicles that may differ only in their tires
//
// Reads ombd_run's CSV. It shares no code with the back end: the rules are written out here again,
// from the decisions, for the numbers that the .ombd files give.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#define CHECK_NAME "m18_check"
#include "tire_check.h"

#include <string>

static const double PI = 3.14159265358979323846;

//////////////////////////////////////////////////////////////////////////////
// The rules
//////////////////////////////////////////////////////////////////////////////

// One direction's numbers, each at half the rated load and at it, on ground whose mu is `testMu`.
struct Curve
{
    double stiffness[2], peak[2], sliding[2], peakSlip[2], slidingSlip[2];
};

struct Basic
{
    double radius, rated, testMu;
    Curve  forward, side;
    double trail[2], trailSlip[2];
};

// D253, D255 and D261, for m18's tires with a radius of 0.5 m.
static const Basic PLAIN = { 0.5, 10000, 1,
    { { 13, 10 },  { 1.2, 1.0 },  { 0.84, 0.7 },  { 2.5 * 1.2 / 13, 2.5 * 1.0 / 10 }, { 1, 1 } },
    { { 8.4, 7 },  { 1.05, 1.0 }, { 0.945, 0.9 }, { 2.5 * 1.05 / 8.4, 2.5 * 1.0 / 7 }, { 1, 1 } },
    { 0.085 * 0.5, 0.12 * 0.5 }, { 3 * 1.05 / 8.4, 3 * 1.0 / 7 } };

// m18_slip.ombd's tOwn
static const Basic OWN = { 0.5, 10000, 0.85,
    { { 12, 9 },  { 0.90, 0.75 }, { 0.6, 0.55 }, { 0.2, 0.22 }, { 0.8, 0.7 } },
    { { 9, 7.5 }, { 0.85, 0.68 }, { 0.6, 0.6 },  { 0.25, 0.3 }, { 0.9, 0.8 } },
    { 0.03, 0.045 }, { 0.35, 0.4 } };

// D258: the same ratio at every doubling of the load, and level below a quarter of the rated load.
static double atLoad( const double pair[2], double share ) { return pair[1] * pow( pair[1] / pair[0], log( fmax( share, 0.25 ) ) / log( 2.0 ) ); }

// What a tire does under a load, N, on ground with this mu.
struct Rule
{
    double stiffness, peak, sliding;         // N per unit slip, N, N
    double peakSlip, slidingSlip;
    double trail, trailSlip;                 // m
};

static Rule Rule_of( const Basic &tire, bool side, double load, double mu )
{
    const Curve &c     = side ? tire.side : tire.forward;
    double       share = load / tire.rated, ground = mu / tire.testMu;       // D257
    Rule         r;
    r.stiffness   = atLoad( c.stiffness, share ) * load;
    r.peak        = atLoad( c.peak, share ) * ground * load;
    r.sliding     = fmin( atLoad( c.sliding, share ) * ground * load, r.peak );                     // D260
    r.peakSlip    = fmax( atLoad( c.peakSlip, share ) * ground, 2 * r.peak / r.stiffness );
    r.slidingSlip = fmax( atLoad( c.slidingSlip, share ) * ground, r.peakSlip );
    r.trail       = atLoad( tire.trail, share );
    r.trailSlip   = atLoad( tire.trailSlip, share ) * ground;
    return r;
}

//////////////////////////////////////////////////////////////////////////////
// The slip rig
//////////////////////////////////////////////////////////////////////////////

static size_t rowAt( const Table &table, double time )
{
    const std::vector<double> &t = Table_column( table, "", "time" );
    size_t row = 0;
    while ( row + 1 < table.rows && t[row] < time - 1e-6 ) row++;
    return row;
}

// How much `y` grows with `x`, over the rows in which x is within `reach` of zero.
static double slopeOf( const std::vector<double> &x, const std::vector<double> &y, size_t from, size_t to, double reach )
{
    double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    for ( size_t row = from ; row <= to ; row++ )
    {
        if ( fabs( x[row] ) > reach ) continue;
        n++;
        sx  += x[row];
        sy  += y[row];
        sxx += x[row] * x[row];
        sxy += x[row] * y[row];
    }
    return n > 10 ? ( n * sxy - sx * sy ) / ( n * sxx - sx * sx ) : NAN;
}

static void checkWheel( const Table &table, const char *name, const Basic &tire, double share, double mu, bool side, bool back )
{
    std::string n = name;
    std::vector<double>        slip  = Table_column( table, name, "_slip" );
    const std::vector<double> &force = Table_column( table, name, side ? ".Fy" : ".Fx" ), &load = Table_column( table, name, ".Fz" ), &twist = Table_column( table, name, ".Mz" );
    if ( side ) for ( double &s : slip ) s = tan( s );                // D255: the tangent of the slip angle

    size_t small = rowAt( table, 0.4 ), sweep = rowAt( table, 1.4 ), locked = rowAt( table, 6.5 ), last = table.rows - 1;
    double fz = load[last];
    Rule   r  = Rule_of( tire, side, share * tire.rated, mu );
    printf( "%s: %.0f N on a mu of %g\n", name, share * tire.rated, mu );
    expect( "load, N", fz, share * tire.rated, 1e-3 * share * tire.rated );

    // Sideways the force is against the slip. Forward, D240's slip ratio is the wheel's own, so it is along it.
    double sign = side ? -1 : 1;
    const double reach = 0.002;              // the curve bends from the start
    expect( "starting stiffness, N", sign * slopeOf( slip, force, small, sweep, reach ), r.stiffness, 0.02 * r.stiffness );

    size_t top = sweep;
    for ( size_t row = sweep ; row <= last ; row++ ) if ( fabs( force[row] ) > fabs( force[top] ) ) top = row;
    double way = slip[last] < 0 ? -1 : 1;
    expect( "peak force, N", sign * way * force[top], r.peak, 0.05 * r.peak );
    if ( r.sliding < 0.98 * r.peak ) expect( "slip at the peak", fabs( slip[top] ), r.peakSlip, 0.15 * r.peakSlip );
    double slides = 0;
    for ( size_t row = locked ; row <= last ; row++ ) slides += sign * way * force[row] / (double)( last - locked + 1 );
    expectAbove( "slip at the end", fabs( slip[last] ), r.slidingSlip - 1e-3 );
    expect( "sliding force, N", slides, r.sliding, 0.05 * r.sliding );
    if ( !side ) return;

    // The side force acts behind the middle, by a distance that is gone at the slip D255 says.
    double trail = -slopeOf( slip, twist, small, sweep, reach ) / slopeOf( slip, force, small, sweep, reach ) * ( back ? -1 : 1 );
    expect( "trail at no slip, m", trail, r.trail, 0.1 * r.trail );
    double beyond = 0, half = 0;
    for ( size_t row = sweep ; row <= last ; row++ )
    {
        double lever = -twist[row] / force[row] * ( back ? -1 : 1 );
        if ( fabs( slip[row] ) > 1.1 * r.trailSlip ) beyond = fmax( beyond, fabs( lever ) );
        if ( half == 0 && fabs( slip[row] ) > 0.5 * r.trailSlip ) half = lever;
    }
    expectBelow( "trail once it is gone, m", beyond, 0.02 * r.trail );
    expect( "trail half way there, m", half, r.trail / 2, 0.2 * r.trail );
}

static int checkSlip( const Table &table )
{
    static const char *const names[3]  = { "low", "rated", "heavy" };
    static const double      shares[3] = { 0.15, 1, 4 };
    for ( int side = 0 ; side < 2 ; side++ )
    {
        std::string kind = side ? "s" : "b";
        for ( int i = 0 ; i < 3 ; i++ ) checkWheel( table, ( kind + "_" + names[i] ).c_str(), PLAIN, shares[i], 0.5, side == 1, false );
        for ( int i = 0 ; i < 3 ; i++ ) checkWheel( table, ( kind + "o_" + names[i] ).c_str(), OWN, shares[i], 0.6, side == 1, false );
        checkWheel( table, ( kind + "_full" ).c_str(), PLAIN, 1, 1.0, side == 1, false );
        checkWheel( table, ( kind + "_back" ).c_str(), PLAIN, 1, 0.5, side == 1, true );
    }
    checkWheel( table, "b_drive", PLAIN, 1, 0.5, false, false );

    // A wheel in reverse does just what it does forwards, the other way about.
    printf( "in reverse, against forwards: the largest difference\n" );
    static const char *const twins[2][3] = { { "b_back", "b_rated", ".Fx" }, { "s_back", "s_rated", ".Fy" } };
    for ( const auto &t : twins )
    {
        const std::vector<double> &a = Table_column( table, t[0], t[2] ), &b = Table_column( table, t[1], t[2] );
        double worst = 0;
        for ( size_t row = 0 ; row < table.rows ; row++ ) worst = fmax( worst, isnan( a[row] ) ? INFINITY : fabs( a[row] + b[row] ) );
        expectBelow( t[0], worst, 1 );
    }
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// At rest, and coasting
//////////////////////////////////////////////////////////////////////////////

static int checkRest( const Table &table )
{
    const std::vector<double> &time = Table_column( table, "", "time" );
    size_t from = rowAt( table, 5 ), to = table.rows - 1;
    static const char *const parked[2][3] = { { "parks", "parks_x.disp.pos", "parks.Fx" }, { "leans", "leans_y.disp.pos", "leans.Fy" } };
    printf( "locked on 10 deg, from %.0f to %.2f s\n", time[from], time[to] );
    expectAbove( "that is, s", time[to] - time[from], 9.9 );
    for ( const auto &p : parked )
    {
        const std::vector<double> &x = Table_column( table, "", p[1] );
        double low = INFINITY, high = -INFINITY;
        for ( size_t row = from ; row <= to ; row++ )
        {
            low  = fmin( low, x[row] );
            high = fmax( high, x[row] );
        }
        printf( "%s: it has moved %.1f mm in all, to where its tread holds it\n", p[0], 1000 * x[to] );
        expectBelow( "it moves, m", high - low, 1e-4 );
        expect( "held by, N", Table_column( table, "", p[2] )[to], -1702.91, 1 );
    }

    // D259: the force that slows it is a share of the load. Its spin slows too, and pushes on.
    const double mass = 20 + 900 + 50 + 30, spin = 3 + 2;             // kg, kg m2, with the tire's
    double slower = -slopeOf( time, Table_column( table, "", "rolls_x.disp.vel" ), from, to, INFINITY );
    double load   = Table_column( table, "", "rolls.Fz" )[to];
    double inside = Table_column( table, "", "rolls.rolling_radius" )[to] * Table_column( table, "", "rolls.loaded_radius" )[to];
    printf( "coasting, from %.3f m/s to %.3f\n", Table_column( table, "", "rolls_x.disp.vel" )[from], Table_column( table, "", "rolls_x.disp.vel" )[to] );
    expect( "drag, of the load", ( mass + spin / inside ) * slower / load, 0.01, 0.02 * 0.01 );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Landing
//////////////////////////////////////////////////////////////////////////////

static int checkLand( const Table &table )
{
    const double mass = 1000, weight = 9806.65, stiffness = 400000, damping = 2000, radius = 0.5, start = 0.9;
    const std::vector<double> &time = Table_column( table, "", "time" );
    for ( const char *name : { "spins", "skids" } )
    {
        const std::vector<double> &fell = Table_column( table, name, "_z.disp.pos" ), &load = Table_column( table, name, ".Fz" );
        double z = start, v = 0, t = 0, off = 0, offLoad = 0, most = 0;
        int    bounces = 0;
        for ( size_t row = 0 ; row < table.rows ; row++ )
        {
            auto push = [&]( double at, double speed ) { return at < radius ? fmax( stiffness * ( radius - at ) - damping * speed, 0 ) : 0; };
            int    steps = (int)ceil( ( time[row] - t ) / 2e-6 - 1e-6 );
            double h     = steps > 0 ? ( time[row] - t ) / steps : 0;
            for ( int i = 0 ; i < steps ; i++ )
            {
                double middle = v + h / 2 * ( push( z, v ) - weight ) / mass, above = z;
                z += h * middle;
                v += h * ( push( z - h / 2 * middle, middle ) - weight ) / mass;
                if ( above >= radius && z < radius ) bounces++;
            }
            t       = time[row];
            off     = fmax( off, fabs( start + fell[row] - z ) );
            if ( fabs( z - radius ) > 6e-3 ) offLoad = fmax( offLoad, fabs( load[row] - push( z, v ) ) );     // the damper's part jumps as it touches
            most    = fmax( most, push( z, v ) );
        }
        printf( "%s: it lands %d times, and carries up to %.1f times its rated load\n", name, bounces, most / 10000 );
        expectAbove( "times its rated load", most / 10000, 5 );
        expectBelow( "height off by, m", off, 4e-3 );                  // 1% of the drop
        expectBelow( "load off by, N", offLoad, 0.03 * most );
    }

    // Locked, it slides all the way: the forward sliding force at each load (D258).
    const std::vector<double> &fx = Table_column( table, "", "skids.Fx" ), &fz = Table_column( table, "", "skids.Fz" );
    double worst = 0;
    for ( size_t row = 0 ; row < table.rows ; row++ )
    {
        if ( fz[row] > 2000 ) worst = fmax( worst, fabs( -fx[row] / Rule_of( PLAIN, false, fz[row], 0.8 ).sliding - 1 ) );
    }
    expectBelow( "sliding force off by, of it", worst, 0.05 );
    double spin = Table_column( table, "", "spins_j.angle.vel" )[ table.rows - 1 ];
    expect( "the free one ends up at, rad/s", spin, 10 / 0.49, 0.03 * 10 / 0.49 );      // about what rolling takes
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Two runs, or two rigs, that should be the same
//////////////////////////////////////////////////////////////////////////////

static int checkPlane( const Table &table )
{
    static const char *const names[] = { "_x.disp.pos", "_z.disp.pos", "_j.angle.vel", ".Fx", ".Fy", ".Fz", ".Mx", ".My", ".Mz", ".deflection", ".camber" };
    for ( const char *other : { "level", "slope" } )
    {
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
    return allGood ? 0 : 1;
}

// `names` in two runs whose rows come at the same times. A jump comes a step earlier or later at
// another step size, so the difference is a mean over the run, as a share of the largest value.
static void checkHalf( const Table &a, const Table &b, const char *const *names, size_t count, double room )
{
    if ( a.rows != b.rows )
    {
        printf( "  %zu rows, and %zu at half the step  <-- WRONG\n", a.rows, b.rows );
        allGood = false;
        return;
    }
    printf( "over %zu rows, root mean square, each by its largest value\n", a.rows );
    for ( size_t n = 0 ; n < count ; n++ )
    {
        const std::vector<double> &p = Table_column( a, "", names[n] ), &q = Table_column( b, "", names[n] );
        double sum = 0, most = 0;
        for ( size_t row = 0 ; row < a.rows ; row++ )
        {
            sum += ( p[row] - q[row] ) * ( p[row] - q[row] );
            most = fmax( most, fabs( q[row] ) );
        }
        expectBelow( names[n], sqrt( sum / (double)a.rows ) / most, room );
    }
}

static int checkHalfLand( const Table &a, const Table &b )
{
    static const char *const names[] = { "spins_z.disp.pos", "spins_z.disp.vel", "spins_j.angle.vel", "spins.Fz", "skids_z.disp.pos", "skids_z.disp.vel", "skids.Fx", "skids.Fz" };
    checkHalf( a, b, names, sizeof( names ) / sizeof( names[0] ), 0.02 );
    return allGood ? 0 : 1;
}

static int checkHalfDrive( const Table &a, const Table &b )
{
    static const char *const names[] = { "speed", "engine.crank.speed", "bChassis.cg.pos.x", "bChassis.cg.pos.z", "lf_jLCA.angle.pos", "rf_jLCA.angle.pos",
                                         "lr_jLCA.angle.pos", "rr_jLCA.angle.pos", "lf_tire.Fx", "rf_tire.Fx", "lr_tire.Fx", "rr_tire.Fx", "lf_tire.Fz", "rf_tire.Fz",
                                         "lr_tire.Fz", "rr_tire.Fz" };
    double fastest = 0;
    for ( double v : Table_column( a, "", "speed" ) ) fastest = fmax( fastest, fabs( v ) );
    size_t first = fastest < 0.5 ? 1 : 0;                // standing still, its speed is next to nothing
    size_t count = sizeof( names ) / sizeof( names[0] );
    checkHalf( a, b, names + first, first ? 7 : count, 0.01 );
    if ( first ) checkHalf( a, b, names + 12, 4, 0.01 );
    return allGood ? 0 : 1;
}

static int checkBeside( const Table &basic, const Table &ombd )
{
    static const double at[] = { 1, 2, 3, 4, 5, 6 };
    printf( "%28s   %-28s %-22s %s\n", "", "speed, m/s", "ahead, m", "to the left, m" );
    printf( "%28s   %9s %9s %11s %9s %11s %9s\n", "", "basic", "ombd", "basic", "ombd", "basic", "ombd" );
    double end = Table_column( basic, "", "time" )[ basic.rows - 1 ];
    for ( double t : at )
    {
        if ( t > end ) break;
        size_t p = rowAt( basic, t ), q = rowAt( ombd, t );
        auto   get = [&]( const Table &table, const char *name, size_t row ) { const std::vector<double> &v = Table_column( table, "", name ); return v[row] - ( strcmp( name, "speed" ) == 0 ? 0 : v[0] ); };
        printf( "%26.0f s   %9.3f %9.3f %11.3f %9.3f %11.3f %9.3f\n", t, get( basic, "speed", p ), get( ombd, "speed", q ), get( basic, "bChassis.cg.pos.x", p ),
                get( ombd, "bChassis.cg.pos.x", q ), get( basic, "bChassis.cg.pos.y", p ), get( ombd, "bChassis.cg.pos.y", q ) );
    }

    // The tires have no part in how the engine starts (U38), and little in what it does while the wheels are held.
    size_t row = rowAt( basic, 0.29 );
    double crank = Table_column( ombd, "", "engine.crank.speed" )[ rowAt( ombd, 0.29 ) ];
    expect( "the engine at 0.29 s, rad/s", Table_column( basic, "", "engine.crank.speed" )[row], crank, 0.01 * crank );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Two models that differ only in their tires
//////////////////////////////////////////////////////////////////////////////

static bool tryReadModel( const char *path, std::string *text )
{
    FILE *in = fopen( path, "rb" );
    if ( in == NULL )
    {
        fprintf( stderr, "m18_check: can't read %s\n", path );
        return false;
    }
    for ( int c = fgetc( in ) ; c != EOF ; c = fgetc( in ) ) if ( c != '\r' ) text->push_back( (char)c );
    fclose( in );

    // From the first line that isn't the header's, without the tires and the shape of their tread
    size_t start = text->find( "\ngravity:" );
    if ( start == std::string::npos ) return false;
    text->erase( 0, start );
    for ( const char *open : { "\n  tires {", "\n    treadShape = map {" } )
    {
        size_t from = text->find( open ), at = from;
        if ( from == std::string::npos ) continue;
        int depth = 0;
        do
        {
            char c = ( *text )[at++];
            if ( c == '{' ) depth++;
            if ( c == '}' && --depth == 0 ) break;
        } while ( at < text->size() );
        text->erase( from, at - from );
    }
    std::string squeezed;                                    // a map's comment may go with it, and spaces and blank lines say nothing
    size_t      at = 0;
    while ( at < text->size() )
    {
        size_t      end  = text->find( '\n', at );
        std::string line = text->substr( at, end == std::string::npos ? std::string::npos : end - at );
        size_t      note = line.find( "//" );
        if ( note != std::string::npos ) line.erase( note );
        for ( char c : line ) if ( c != ' ' && c != '\t' ) squeezed.push_back( c );
        if ( !squeezed.empty() && squeezed.back() != '\n' ) squeezed.push_back( '\n' );
        if ( end == std::string::npos ) break;
        at = end + 1;
    }
    size_t none = squeezed.find( "\nmaps{\n}\n" );               // the tread's shape may have been the only map
    if ( none != std::string::npos ) squeezed.erase( none, 8 );
    *text = squeezed;
    return true;
}

static int checkTwins( const char *a, const char *b )
{
    std::string p, q;
    if ( !tryReadModel( a, &p ) || !tryReadModel( b, &q ) ) return 2;
    size_t at = 0;
    while ( at < p.size() && at < q.size() && p[at] == q[at] ) at++;
    bool same = p == q && p.size() > 5000;
    printf( "  %s and its twin, but for their tires: %zu characters%s\n", a, p.size(), same ? ", the same" : "  <-- WRONG" );
    if ( !same ) printf( "    they part at: %s\n    and:          %s\n", p.substr( at, 60 ).c_str(), q.substr( at, 60 ).c_str() );
    return same ? 0 : 1;
}

int main( int argc, char **argv )
{
    Table       a, b;
    int         status = 2;
    const char *mode   = argc > 1 ? argv[1] : "";
    bool        two    = strcmp( mode, "--half-land" ) == 0 || strcmp( mode, "--half-drive" ) == 0 || strcmp( mode, "--beside" ) == 0 || strcmp( mode, "--twins" ) == 0;
    if ( argc != ( two ? 4 : 3 ) )
    {
        fprintf( stderr, "usage: m18_check [--slip | --rest | --land | --plane] run.csv\n"
                         "       m18_check [--half-land | --half-drive | --beside] a.csv b.csv\n"
                         "       m18_check --twins a.ombd b.ombd\n" );
        return 2;
    }
    if ( strcmp( mode, "--twins" ) == 0 ) status = checkTwins( argv[2], argv[3] );
    else
    {
        // tryReadTable keeps its header in one place, so the first one's names are copied before the second is read
        if ( !tryReadTable( argv[2], &a ) ) return 2;
        for ( char *&name : a.names ) name = _strdup( name );
        if ( two && !tryReadTable( argv[3], &b ) ) return 2;
        if      ( strcmp( mode, "--slip" ) == 0 )       status = checkSlip( a );
        else if ( strcmp( mode, "--rest" ) == 0 )       status = checkRest( a );
        else if ( strcmp( mode, "--land" ) == 0 )       status = checkLand( a );
        else if ( strcmp( mode, "--plane" ) == 0 )      status = checkPlane( a );
        else if ( strcmp( mode, "--half-land" ) == 0 )  status = checkHalfLand( a, b );
        else if ( strcmp( mode, "--half-drive" ) == 0 ) status = checkHalfDrive( a, b );
        else if ( strcmp( mode, "--beside" ) == 0 )     status = checkBeside( a, b );
    }
    printf( "m18_check: %s\n", status == 0 ? "PASS" : "FAIL" );
    return status;
}
