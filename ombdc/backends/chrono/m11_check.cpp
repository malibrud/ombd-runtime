// m11_check.cpp -- milestone M11 (Unreal.md U30): the first tire, on rigid ground.
//
//     m11_check tire_slope.csv           Examples/wheeled/tire_slope.ombd: brakes hold it on a slope
//     m11_check --press m11_press.csv    four wheels at rest under a known weight
//     m11_check --slip m11_slip.csv      steady braking, driving, cornering, camber and sliding
//     m11_check --steer m11_steer.csv    a sudden steer, and a wheel that leaves the road and returns
//     m11_check --free m11_free.csv      a wheel that drives over a free plate, and comes to rest
//
// Reads ombd_run's CSV. It shares no code with the back end, and works another way:
//
//   - at rest, the load is the pressure times the patch's area (D237), summed here over
//     thousands of narrow strips, and the wheel's height is solved for;
//   - in steady motion, one bristle in each strip is followed from the front of the patch
//     to its rear, in thousands of steps;
//   - in the transient, every bristle is followed by its tip, whose place on the road
//     stays put until it slides. The back end keeps the bends on a grid instead;
//   - the rig on the slope is integrated here as well, by hand-written equations.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

static const double PI = 3.14159265358979323846;

//////////////////////////////////////////////////////////////////////////////
// The CSV
//////////////////////////////////////////////////////////////////////////////

struct Table
{
    std::vector<char *>              names;
    std::vector<std::vector<double>> columns;
    size_t                           rows;
};

static bool tryReadTable( const char *path, Table *table )
{
    static char line[16384];
    static char header[16384];
    FILE *in = fopen( path, "r" );
    if ( in == NULL || fgets( header, sizeof( header ), in ) == NULL )
    {
        fprintf( stderr, "m11_check: can't read %s\n", path );
        return false;
    }
    for ( char *field = strtok( header, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ) ) table->names.push_back( field );
    table->columns.resize( table->names.size() );
    table->rows = 0;
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        char *p = line;
        for ( size_t c = 0 ; c < table->columns.size() ; c++ )
        {
            char *end = NULL;
            table->columns[c].push_back( p != NULL ? strtod( p, &end ) : NAN );
            p = p != NULL ? strchr( p, ',' ) : NULL;
            if ( p != NULL ) p++;
        }
        table->rows++;
    }
    fclose( in );
    return table->rows > 1;
}

static const std::vector<double> &Table_column( const Table &table, const char *prefix, const char *name )
{
    char whole[256];
    snprintf( whole, sizeof( whole ), "%s%s", prefix, name );
    for ( size_t c = 0 ; c < table.names.size() ; c++ )
    {
        if ( strcmp( table.names[c], whole ) == 0 ) return table.columns[c];
    }
    fprintf( stderr, "m11_check: the CSV has no %s column\n", whole );
    exit( 2 );
}

//////////////////////////////////////////////////////////////////////////////
// Reporting
//////////////////////////////////////////////////////////////////////////////

static bool allGood = true;

// `value` against `wanted`, whose difference may be `room`.
static void expect( const char *what, double value, double wanted, double room )
{
    bool ok = fabs( value - wanted ) <= room;        // false for a NaN
    if ( !ok ) allGood = false;
    printf( "  %-34s %13.6g  wanted %13.6g  off by %9.2g  (room %8.2g)%s\n", what, value, wanted, value - wanted, room, ok ? "" : "  <-- WRONG" );
}

static void expectBelow( const char *what, double value, double limit )
{
    bool ok = value <= limit;
    if ( !ok ) allGood = false;
    printf( "  %-34s %13.6g  at most %12.6g%s\n", what, value, limit, ok ? "" : "  <-- WRONG" );
}

static void expectAbove( const char *what, double value, double limit )
{
    bool ok = value >= limit;
    if ( !ok ) allGood = false;
    printf( "  %-34s %13.6g  at least %11.6g%s\n", what, value, limit, ok ? "" : "  <-- WRONG" );
}

//////////////////////////////////////////////////////////////////////////////
// The tire's shape and its patch at rest
//////////////////////////////////////////////////////////////////////////////

struct Tire
{
    double        pressure, radius, width;   // Pa, m
    double        shear[2];                  // N/m3
    double        mu;
    int           points;                    // of the profile, or 0 for the round one
    const double *y;
    const double *drop;
};

static double Tire_radiusAt( const Tire &tire, double y )
{
    if ( tire.points == 0 )
    {
        double r = tire.width / 2;
        return tire.radius - r + sqrt( r * r - y * y );
    }
    for ( int i = 1 ; i < tire.points ; i++ )
    {
        if ( y > tire.y[i] ) continue;
        double f = ( y - tire.y[i - 1] ) / ( tire.y[i] - tire.y[i - 1] );
        return tire.radius - ( tire.drop[i - 1] * ( 1 - f ) + tire.drop[i] * f );
    }
    return tire.radius - tire.drop[tire.points - 1];
}

// Half the length of the strip at y, for a center at `height` over the ground and
// a camber angle. The ground is that far below the axis in the wheel's own plane.
static double Tire_half( const Tire &tire, double y, double height, double camber )
{
    double r = Tire_radiusAt( tire, y );
    double d = ( height + y * sin( camber ) ) / cos( camber );
    return r > d ? sqrt( r * r - d * d ) : 0;
}

struct Rest
{
    double load, tilting;                    // N, and N m about x
    double length, width, area;
};

static Rest Tire_rest( const Tire &tire, double height, double camber, int strips = 200000 )
{
    Rest      rest   = {};
    double    dy     = tire.width / strips;
    for ( int j = 0 ; j < strips ; j++ )
    {
        double y = -tire.width / 2 + ( j + 0.5 ) * dy;
        double a = Tire_half( tire, y, height, camber );
        if ( a == 0 ) continue;
        double area = 2 * a * dy / cos( camber );
        rest.area    += area;
        rest.width   += dy / cos( camber );
        rest.length   = fmax( rest.length, 2 * a );
        rest.load    += tire.pressure * area;
        rest.tilting += tire.pressure * area * y / cos( camber );
    }
    return rest;
}

// The center's height at which the tire carries `load`.
static double Tire_heightUnder( const Tire &tire, double load, double camber )
{
    double low = tire.radius / 2, high = tire.radius;
    for ( int i = 0 ; i < 40 ; i++ )
    {
        double middle = ( low + high ) / 2;
        if ( Tire_rest( tire, middle, camber ).load > load ) low = middle;
        else high = middle;
    }
    return ( low + high ) / 2;
}

static double Tire_rolling( const Tire &tire, double height )
{
    return tire.radius - ( tire.radius - height ) / 3;       // D238
}

static int checkPress( const Table &table )
{
    static const double y[5]    = { -0.150, -0.110, 0, 0.110, 0.150 };
    static const double drop[5] = { 0.025, 0.002, 0, 0.002, 0.025 };
    const Tire   hard   = { 240e3, 0.45, 0.3, { 6e7, 5e7 }, 0.9, 0, NULL, NULL };
    Tire         soft   = hard;
    Tire         flat   = hard;
    const char  *names[4] = { "hard", "soft", "flat", "lean" };
    const double g      = 9.81;
    const double load   = ( 960 + 40 + 18 ) * g;
    size_t       last   = table.rows - 1;
    soft.pressure = 120e3;
    flat.points   = 5;
    flat.y        = y;
    flat.drop     = drop;

    for ( int i = 0 ; i < 4 ; i++ )
    {
        const Tire  &tire   = i == 1 ? soft : i == 2 ? flat : hard;
        double       camber = i == 3 ? 6 * PI / 180 : 0;
        double       wall   = i == 3 ? 1e9 : 1.4e6;          // N/m
        double       belt   = Tire_heightUnder( tire, load, camber );
        double       wheel  = belt - 1000 * g / wall;        // the belt's own weight isn't on the sidewall
        Rest         rest   = Tire_rest( tire, belt, camber );
        char         dot[16];
        snprintf( dot, sizeof( dot ), "%s.", names[i] );
        printf( "%s: %.0f N\n", names[i], load );
        const std::vector<double> &z = Table_column( table, names[i], "_z" );
        expect( "height of the wheel, m", z[last], wheel, 2e-5 );
        expect( "Fz, N", Table_column( table, dot, "Fz" )[last], load, 1e-4 * load );
        expect( "patch_length, m", Table_column( table, dot, "patch_length" )[last], rest.length, 3e-3 * rest.length );
        expect( "patch_width, m", Table_column( table, dot, "patch_width" )[last], rest.width, 2e-3 * rest.width );
        expect( "patch_area, m2", Table_column( table, dot, "patch_area" )[last], rest.area, 1e-3 * rest.area );
        if ( i == 3 )
        {
            expect( "camber, rad", Table_column( table, dot, "camber" )[last], camber, 1e-6 );
            expect( "loaded_radius, m", Table_column( table, dot, "loaded_radius" )[last], wheel / cos( camber ), 2e-5 );
            expect( "Mx, N m", Table_column( table, dot, "Mx" )[last], rest.tilting, 3e-3 * fabs( rest.tilting ) );
        }
        else
        {
            expect( "deflection, m", Table_column( table, dot, "deflection" )[last], tire.radius - wheel, 2e-5 );
            expect( "rolling_radius, m", Table_column( table, dot, "rolling_radius" )[last], Tire_rolling( tire, belt ), 1e-5 );
        }
        expectBelow( "still moving, m in 0.1 s", fabs( z[last] - z[last - 10] ), 1e-6 );
    }
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Bristles
//////////////////////////////////////////////////////////////////////////////

// Coulomb friction: past its limit a bristle's stress falls along its own direction,
// and the bends follow, whose stiffnesses differ. Found by bisection.
static bool Bristle_slide( const Tire &tire, double limit, double *ex, double *ey )
{
    double tx = tire.shear[0] * *ex, ty = tire.shear[1] * *ey;
    if ( sqrt( tx * tx + ty * ty ) <= limit ) return false;
    if ( limit <= 0 )
    {
        *ex = *ey = 0;
        return true;
    }
    double low = 0, high = 1;                // of s, the distance slid over the stress
    double k   = fmin( tire.shear[0], tire.shear[1] );
    high = sqrt( tx * tx + ty * ty ) / ( limit * k );
    for ( int i = 0 ; i < 60 && high - low > 1e-14 * high ; i++ )
    {
        double s  = ( low + high ) / 2;
        double px = tx / ( 1 + s * tire.shear[0] ), py = ty / ( 1 + s * tire.shear[1] );
        if ( sqrt( px * px + py * py ) > limit ) low = s;
        else high = s;
    }
    *ex /= 1 + high * tire.shear[0];
    *ey /= 1 + high * tire.shear[1];
    return true;
}

struct Forces
{
    double fx, fy, fz, mz, sliding, area;
};

// A tire rolling steadily at (vx, vy) in its own axes. Each bristle's root moves at
// (vx - spin rolling, vy + spin sin(camber) x) over the ground, from the front to the rear.
static Forces Tire_steady( const Tire &tire, double height, double camber, double vx, double vy, double spin )
{
    const int strips = 300, steps = 3000;
    Forces    f      = {};
    double    back   = spin * Tire_rolling( tire, height / cos( camber ) );
    double    dy     = tire.width / strips;
    for ( int j = 0 ; j < strips ; j++ )
    {
        double y = -tire.width / 2 + ( j + 0.5 ) * dy;
        double a = Tire_half( tire, y, height, camber );
        if ( a == 0 ) continue;
        double side = y / cos( camber );
        double dx   = 2 * a / steps;
        double cell = dx * dy / cos( camber );
        double dt   = back != 0 ? dx / back : 1;             // locked, a bristle has for ever, and slides
        double ex = 0, ey = 0;
        for ( int i = 0 ; i < steps ; i++ )
        {
            double x = a - ( i + 0.5 ) * dx;
            double u = x / a;
            ex += ( vx - back ) * dt;
            ey += ( vy + spin * sin( camber ) * x ) * dt;
            if ( Bristle_slide( tire, tire.mu * 1.5 * tire.pressure * ( 1 - u * u ), &ex, &ey ) ) f.sliding += cell;
            double px = -tire.shear[0] * ex * cell, py = -tire.shear[1] * ey * cell;
            f.fx   += px;
            f.fy   += py;
            f.mz   += x * py - side * px;
            f.fz   += tire.pressure * cell;
            f.area += cell;
        }
    }
    return f;
}

static int checkSlip( const Table &table )
{
    const Tire   tire = { 240e3, 0.45, 0.3, { 6e7, 5e7 }, 1.0 * 0.8, 0, NULL, NULL };
    const double hub  = 0.42, speed = 10, d = PI / 180;
    struct Case
    {
        const char *name;
        double      steer, camber, spin;
    };
    const Case cases[6] = { { "brakes", 0, 0, 21.6 }, { "drives", 0, 0, 25.0 }, { "turns", 3 * d, 0, 22.7 }, { "both", -4 * d, 0, 21.9 },
                            { "slides", 20 * d, 0, 0 }, { "leans", 0, 5 * d, 22.7 } };
    size_t last = table.rows - 1;
    for ( int c = 0 ; c < 6 ; c++ )
    {
        const Case &k      = cases[c];
        double      vx     = speed * cos( k.steer ), vy = -speed * sin( k.steer );
        double      height = hub;
        for ( int i = 0 ; i < 3 ; i++ ) height = hub + Tire_rest( tire, height, k.camber ).load / 1e9;    // the sidewall gives a little
        Forces f    = Tire_steady( tire, height, k.camber, vx, vy, k.spin );
        double grip = tire.mu * f.fz;
        double arm  = 0.2;                                   // m: how far off center a force may be
        char   dot[16];
        snprintf( dot, sizeof( dot ), "%s.", k.name );
        printf( "%s: at %.3g deg, camber %.3g deg, %.4g rad/s\n", k.name, k.steer / d, k.camber / d, k.spin );
        expect( "Fx, N", Table_column( table, dot, "Fx" )[last], f.fx, 3e-3 * grip );
        expect( "Fy, N", Table_column( table, dot, "Fy" )[last], f.fy, 3e-3 * grip );
        expect( "Fz, N", Table_column( table, dot, "Fz" )[last], f.fz, 1e-3 * f.fz );
        expect( "Mz, N m", Table_column( table, dot, "Mz" )[last], f.mz, 3e-3 * grip * arm );
        if ( k.camber == 0 )                                 // the tread's radius isn't the wheel's height, and My makes up the power
        {
            expect( "My, N m", Table_column( table, dot, "My" )[last], -( Tire_rolling( tire, height ) - hub ) * f.fx, 3e-3 * grip * arm );
        }
        expect( "slide_fraction", Table_column( table, dot, "slide_fraction" )[last], f.sliding / f.area, 0.03 );
        printf( "    %.1f%% of the grip is used\n", 100 * sqrt( f.fx * f.fx + f.fy * f.fy ) / grip );
    }

    // On its soft sidewall the belt sits higher than the hub, and is pulled forward.
    double low = hub, high = tire.radius;
    for ( int i = 0 ; i < 40 ; i++ )
    {
        double middle = ( low + high ) / 2;
        if ( Tire_rest( tire, middle, 0, 20000 ).load > 5e5 * ( middle - hub ) ) low = middle;
        else high = middle;
    }
    Forces f    = Tire_steady( tire, low, 0, speed, 0, 23.0 );
    double grip = tire.mu * f.fz, down = Table_column( table, "", "rolls.Fz" )[last], steady = 0;
    printf( "rolls: at 0 deg on a soft sidewall, the belt %.1f mm above the hub\n", 1000 * ( low - hub ) );
    expect( "Fx, N", Table_column( table, "", "rolls.Fx" )[last], f.fx, 3e-3 * grip );
    expect( "Fz, N", down, f.fz, 1e-3 * f.fz );
    expect( "My, N m", Table_column( table, "", "rolls.My" )[last], -( Tire_rolling( tire, low ) - low ) * f.fx - f.fx / 1.5e6 * f.fz, 3e-3 * grip * 0.2 );
    expect( "rolling_radius, m", Table_column( table, "", "rolls.rolling_radius" )[last], Tire_rolling( tire, low ), 1e-5 );
    for ( size_t row = last - 15 ; row < last ; row++ ) steady = fmax( steady, fabs( Table_column( table, "", "rolls.Fz" )[row] - down ) );
    expectBelow( "Fz's unsteadiness, N", steady, 1e-3 * f.fz );

    double rolling = Tire_rolling( tire, hub );
    printf( "slip\n" );
    expect( "brakes.slip_ratio", Table_column( table, "", "brake_ratio" )[last], 21.6 * rolling / speed - 1, 1e-4 );
    expect( "drives.slip_ratio", Table_column( table, "", "drive_ratio" )[last], 25.0 * rolling / speed - 1, 1e-4 );
    expect( "turns.slip_angle, rad", Table_column( table, "", "turn_angle" )[last], -3 * d, 1e-5 );
    expect( "both.slip_angle, rad", Table_column( table, "", "both_angle" )[last], 4 * d, 1e-5 );
    expect( "both.slip_ratio", Table_column( table, "", "both_ratio" )[last], 21.9 * rolling / ( speed * cos( 4 * d ) ) - 1, 1e-4 );
    expect( "slides.slip_ratio", Table_column( table, "", "slide_ratio" )[last], -1, 1e-9 );
    expect( "leans.camber, rad", Table_column( table, "", "lean_camber" )[last], 5 * d, 1e-6 );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// The transient
//////////////////////////////////////////////////////////////////////////////

static double Map_at( const double *t, const double *v, int count, double now )
{
    if ( now <= t[0] ) return v[0];
    for ( int i = 1 ; i < count ; i++ )
    {
        if ( now <= t[i] ) return v[i - 1] + ( v[i] - v[i - 1] ) * ( now - t[i - 1] ) / ( t[i] - t[i - 1] );
    }
    return v[count - 1];
}

// The path of a wheel over the road: where it is, which way it points, and how high.
struct Path
{
    double x, steer, height;
};

static Path Path_at( bool hops, double t )
{
    static const double steerTimes[6]  = { 0, 0.5, 0.52, 1.0, 1.02, 2 }, steers[6] = { 0, 0, 4, 4, -1, -1 };
    static const double heightTimes[7] = { 0, 0.5, 0.7, 0.9, 1.1, 1.3, 2 }, heights[7] = { 0, 0, 0.010, 0.040, 0.040, -0.005, -0.005 };
    Path p;
    p.x      = 2 * t;
    p.steer  = hops ? 2 * PI / 180 : Map_at( steerTimes, steers, 6, t ) * PI / 180;
    p.height = 0.42 + ( hops ? Map_at( heightTimes, heights, 7, t ) : 0 );
    return p;
}

// Compare a whole run. Each bristle has a place on the tread, `n` spacings along it, and a tip on the road.
static void checkPath( const Table &table, bool hops )
{
    const Tire   tire    = { 240e3, 0.45, 0.3, { 6e7, 5e7 }, 0.8, 0, NULL, NULL };
    const int    strips  = 120, across = 12000, substeps = 25;
    const double spacing = 1e-3, spin = hops ? 4.4 : 4.545;
    const char  *dot     = hops ? "hops." : "steers.";
    const std::vector<double> &time = Table_column( table, "", "time" );
    const std::vector<double> &fx   = Table_column( table, dot, "Fx" );
    const std::vector<double> &fy   = Table_column( table, dot, "Fy" );
    const std::vector<double> &fz   = Table_column( table, dot, "Fz" );
    const std::vector<double> &mz   = Table_column( table, dot, "Mz" );

    std::vector<double> tipX( strips * across ), tipY( strips * across );
    std::vector<char>   down( strips * across, 0 );
    double rolled = 0, worst[4] = {}, most[4] = {}, airborne = 0;
    int    flights = 0;
    for ( size_t row = 1 ; row < table.rows ; row++ )
    {
        double dt = ( time[row] - time[row - 1] ) / substeps;
        double sum[4] = {};
        for ( int n = 1 ; n <= substeps ; n++ )
        {
            Path   p = Path_at( hops, time[row - 1] + n * dt );
            double c = cos( p.steer ), s = sin( p.steer ), dy = tire.width / strips;
            rolled += spin * Tire_rolling( tire, fmin( p.height, tire.radius ) ) * dt;
            memset( sum, 0, sizeof( sum ) );
            for ( int j = 0 ; j < strips ; j++ )
            {
                double y     = -tire.width / 2 + ( j + 0.5 ) * dy;
                double a     = Tire_half( tire, y, p.height, 0 );
                int    first = (int)ceil( ( rolled - a ) / spacing ), last = (int)floor( ( rolled + a ) / spacing );
                double cell  = spacing * dy;
                for ( int i = first - 40 ; i <= last + 40 ; i++ )
                {
                    size_t at = (size_t)j * across + ( i + across ) % across;
                    if ( a == 0 || i < first || i > last )
                    {
                        down[at] = 0;
                        continue;
                    }
                    double x     = i * spacing - rolled;     // of its root, in the wheel's axes
                    double rootX = p.x + c * x - s * y, rootY = s * x + c * y;
                    if ( !down[at] )
                    {
                        down[at] = 1;
                        tipX[at] = rootX;
                        tipY[at] = rootY;
                    }
                    double wideX = rootX - tipX[at], wideY = rootY - tipY[at];
                    double ex = c * wideX + s * wideY, ey = -s * wideX + c * wideY;
                    double u  = x / a;
                    if ( Bristle_slide( tire, tire.mu * 1.5 * tire.pressure * ( 1 - u * u ), &ex, &ey ) )
                    {
                        tipX[at] = rootX - ( c * ex - s * ey );
                        tipY[at] = rootY - ( s * ex + c * ey );
                    }
                    double px = -tire.shear[0] * ex * cell, py = -tire.shear[1] * ey * cell;
                    sum[0] += px;
                    sum[1] += py;
                    sum[3] += x * py - y * px;
                }
            }
        }
        sum[2] = Path_at( hops, time[row] ).height < tire.radius ? Tire_rest( tire, Path_at( hops, time[row] ).height, 0 ).load : 0;
        if ( time[row] < 0.4 ) continue;                     // it starts with a jolt, which the patch then rolls out of
        const double seen[4] = { fx[row], fy[row], fz[row], mz[row] };
        for ( int k = 0 ; k < 4 ; k++ )
        {
            worst[k] = fmax( worst[k], isnan( seen[k] ) ? INFINITY : fabs( seen[k] - sum[k] ) );
            most[k]  = fmax( most[k], fabs( sum[k] ) );
        }
        if ( Path_at( hops, time[row] ).height < tire.radius + 1e-3 ) continue;
        flights++;
        for ( int k = 0 ; k < 4 ; k++ ) airborne = fmax( airborne, fabs( seen[k] ) );
    }
    printf( "%s: the largest difference, from 0.4 s on\n", hops ? "hops" : "steers" );
    const char *const names[4] = { "Fx, N", "Fy, N", "Fz, N", "Mz, N m" };
    double grip = 0.8 * most[2];
    for ( int k = 0 ; k < 4 ; k++ )
    {
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", names[k], most[k] );
        expectBelow( what, worst[k], k == 2 ? 2e-3 * most[2] : k == 3 ? 0.01 * grip * 0.1 : 0.01 * grip );
    }
    if ( !hops ) return;
    expectAbove( "rows in the air", flights, 30 );
    expectBelow( "forces in the air, N", airborne, 0 );
    const std::vector<double> &area = Table_column( table, dot, "patch_area" );
    const std::vector<double> &loaded = Table_column( table, dot, "loaded_radius" );
    const std::vector<double> &ratio = Table_column( table, "", "hop_ratio" );
    size_t up = 0;
    while ( time[up] < 1.0 ) up++;                           // in the air, where slip has no meaning (D240)
    expect( "patch_area in the air", area[up], 0, 0 );
    expect( "loaded_radius in the air", loaded[up], tire.radius, 0 );
    expect( "slip_ratio's default in the air", ratio[up], 7, 0 );
}

//////////////////////////////////////////////////////////////////////////////
// Floating free
//////////////////////////////////////////////////////////////////////////////

static double Table_length( const Table &table, const char *name, size_t row )
{
    return sqrt( pow( Table_column( table, name, ".x" )[row], 2 ) + pow( Table_column( table, name, ".y" )[row], 2 ) + pow( Table_column( table, name, ".z" )[row], 2 ) );
}

// Its momentum is m11_host.cpp's to check: these outputs can't show the hidden belt.
static int checkFree( const Table &table )
{
    const char *const names[5] = { "bPlate.cg.vel", "bPlate.corner.vel", "bAxle.cg.vel", "bAxle.corner.vel", "bWheel.cg.vel" };
    printf( "free: speeds, m/s, at their most and at the end\n" );
    for ( int i = 0 ; i < 5 ; i++ )
    {
        double fastest = 0;
        for ( size_t row = 0 ; row < table.rows ; row++ ) fastest = fmax( fastest, Table_length( table, names[i], row ) );
        expectAbove( names[i], fastest, 0.05 );
        expectBelow( "  at the end", Table_length( table, names[i], table.rows - 1 ), 1e-5 * fastest );
    }
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// tire_slope
//////////////////////////////////////////////////////////////////////////////

// The whole rig, integrated separately in the x-z plane. The brakes hold throughout, so
// the carrier and its wheels are one body. Each tire is a belt on its sidewall's springs,
// and a tread whose bristles are followed by their tips, as in `checkPath`: a tire that
// winds up rolls a little, which brings in bristles that aren't bent, and rocking makes
// some of them slide, so where the rig comes to rest depends on how it got there.
static const double INCH = 0.0254, LB = 0.45359237, G = 386.1 * 0.0254;
static const double LBF  = LB * 9.80665, PSI = LBF / ( INCH * INCH );

struct Mover
{
    double x, z, pitch;                      // m, rad about +y
    double vx, vz, spin;
    double fx, fz, turning;                  // what acts on it, at its center
};

// How a point (dx, dz) from its center moves, and a force there.
static void Mover_velocity( const Mover &m, double dx, double dz, double *vx, double *vz )
{
    *vx = m.vx + m.spin * dz;
    *vz = m.vz - m.spin * dx;
}

static void Mover_push( Mover *m, double dx, double dz, double fx, double fz )
{
    m->fx      += fx;
    m->fz      += fz;
    m->turning += dz * fx - dx * fz;
}

static void Mover_step( Mover *m, double mass, double inertia, double dt )
{
    m->vx    += dt * m->fx / mass;
    m->vz    += dt * ( m->fz / mass - G );
    m->spin  += dt * m->turning / inertia;
    m->x     += dt * m->vx;
    m->z     += dt * m->vz;
    m->pitch += dt * m->spin;
    m->fx = m->fz = m->turning = 0;
}

struct Rig
{
    enum { STRIPS = 30, ACROSS = 2400 };     // over half the width; the other half does the same
    Mover               body, belts[2];
    double              rolled[2];
    std::vector<double> tips[2];
    std::vector<char>   down[2];
    std::vector<double> loads;               // of the patch, by the belt's height, a tenth of a mm apart
    double              creep[2], fx[2], fz[2];
};

static const double TILT_TIMES[9] = { 0, 3, 4, 5, 6, 7, 8, 9, 14 }, TILTS[9] = { 0, 0, 1, 4, 7.5, 11, 14, 15, 15 };
static const double WHEELS[2] = { 65 * INCH, -65 * INCH };
static const double BODY_Z    = ( 5000 * 30 + 200 * 18.5 ) / 5200 * INCH;

static void Rig_start( Rig *rig, const Tire &tire )
{
    rig->body   = {};
    rig->body.z = BODY_Z;
    for ( int i = 0 ; i < 2 ; i++ )
    {
        rig->belts[i]   = {};
        rig->belts[i].x = WHEELS[i];
        rig->belts[i].z = tire.radius;
        rig->rolled[i]  = 0;
        rig->tips[i].assign( Rig::STRIPS * Rig::ACROSS, 0 );
        rig->down[i].assign( Rig::STRIPS * Rig::ACROSS, 0 );
    }
    for ( int i = 0 ; i <= 1000 ; i++ ) rig->loads.push_back( Tire_rest( tire, tire.radius - i * 1e-4, 0, 20000 ).load );
}

// The friction on one tire's patch, and where its bristles' tips are after it.
static double Rig_friction( Rig *rig, const Tire &tire, int side, double along, double height )
{
    const double spacing = 1e-3, dy = tire.width / 2 / Rig::STRIPS;
    double       rolled = rig->rolled[side], force = 0;
    for ( int j = 0 ; j < Rig::STRIPS ; j++ )
    {
        double  a     = Tire_half( tire, ( j + 0.5 ) * dy, height, 0 );
        int     first = (int)ceil( ( rolled - a ) / spacing ), last = (int)floor( ( rolled + a ) / spacing );
        double *tips  = &rig->tips[side][(size_t)j * Rig::ACROSS];
        char   *down  = &rig->down[side][(size_t)j * Rig::ACROSS];
        double  most  = tire.mu * 1.5 * tire.pressure / tire.shear[0], sum = 0;
        for ( int i = first - 5 ; i <= last + 5 ; i++ )
        {
            int at = i + Rig::ACROSS / 2;
            if ( a == 0 || i < first || i > last )
            {
                down[at] = 0;
                continue;
            }
            double x = i * spacing - rolled, root = along + x;
            if ( !down[at] ) tips[at] = root;
            down[at] = 1;
            double bend  = root - tips[at];
            double limit = most * ( 1 - x * x / ( a * a ) );
            if ( fabs( bend ) > limit )
            {
                bend     = bend > 0 ? limit : -limit;
                tips[at] = root - bend;
            }
            sum += bend;
        }
        force -= 2 * tire.shear[0] * sum * spacing * dy;
    }
    return force;
}

static void Rig_step( Rig *rig, const Tire &tire, double time, double dt )
{
    const double wall    = 8000 * LBF / INCH, loss = 20 * LBF / INCH, windup = 600000 * LBF * INCH, unwind = 2500 * LBF * INCH;
    const double carrier = 5000 * LB, wheel = 100 * LB, belt = 40 * LB, square = LB * INCH * INCH;
    double tilt  = Map_at( TILT_TIMES, TILTS, 9, time ) * PI / 180;
    double turns = ( tilt - Map_at( TILT_TIMES, TILTS, 9, time - dt ) * PI / 180 ) / dt;
    double c = cos( tilt ), s = sin( tilt );
    double cb = cos( rig->body.pitch ), sb = sin( rig->body.pitch );
    double inertia = ( 1.4e7 + 2 * 3500 ) * square + carrier * pow( 30 * INCH - BODY_Z, 2 ) + 2 * wheel * ( pow( WHEELS[0], 2 ) + pow( 18.5 * INCH - BODY_Z, 2 ) );
    for ( int i = 0 ; i < 2 ; i++ )
    {
        Mover &b  = rig->belts[i];
        double z0 = 18.5 * INCH - BODY_Z;
        double dx = WHEELS[i] * cb + z0 * sb, dz = z0 * cb - WHEELS[i] * sb;
        double vx, vz;
        Mover_velocity( rig->body, dx, dz, &vx, &vz );
        double mx = b.x - rig->body.x - dx, mz = b.z - rig->body.z - dz;          // the belt from its wheel
        double ux = b.vx - vx - turns * mz, uz = b.vz - vz + turns * mx;           // as seen from the table
        double px = -( wall * mx + loss * ux ), pz = -( wall * mz + loss * uz );
        double back = -( windup * ( b.pitch - rig->body.pitch ) + unwind * ( b.spin - rig->body.spin ) );
        Mover_push( &b, 0, 0, px, pz );
        Mover_push( &rig->body, b.x - rig->body.x, b.z - rig->body.z, -px, -pz );
        b.turning         += back;
        rig->body.turning -= back;

        double height = b.x * s + b.z * c, along = b.x * c - b.z * s;
        double roll   = Tire_rolling( tire, fmin( height, tire.radius ) );
        double deep   = fmax( tire.radius - height, 0 ) / 1e-4;
        int    n      = (int)deep;
        double load   = rig->loads[n] + ( rig->loads[n + 1] - rig->loads[n] ) * ( deep - n );
        double grip   = Rig_friction( rig, tire, i, along, height );
        Mover_push( &b, 0, 0, load * s + grip * c, load * c - grip * s );
        b.turning     -= roll * grip;
        rig->rolled[i] += dt * roll * ( b.spin - turns );
        rig->fx[i]    = grip;
        rig->fz[i]    = load;
        rig->creep[i] = ( rig->body.x + dx ) * c - ( rig->body.z + dz ) * s - WHEELS[i];

        double tz = 30 * INCH - BODY_Z;                       // the dashpot, from the world
        double ex = WHEELS[i] * cb + tz * sb, ez = tz * cb - WHEELS[i] * sb;
        double lx = rig->body.x + ex - WHEELS[i], lz = rig->body.z + ez - 90 * INCH, length = sqrt( lx * lx + lz * lz );
        Mover_velocity( rig->body, ex, ez, &vx, &vz );
        double pull = -80 * LBF / INCH * ( vx * lx + vz * lz ) / length;
        Mover_push( &rig->body, ex, ez, pull * lx / length, pull * lz / length );
    }
    Mover_step( &rig->body, carrier + 2 * wheel, inertia, dt );
    for ( int i = 0 ; i < 2 ; i++ ) Mover_step( &rig->belts[i], belt, 11500 * square, dt );
}

// The mean of a column from `from` to `to`, and how far it strays in between.
static double Table_mean( const Table &table, const char *name, double from, double to, double *range )
{
    const std::vector<double> &time = Table_column( table, "", "time" ), &v = Table_column( table, "", name );
    double sum = 0, low = INFINITY, high = -INFINITY;
    int    n   = 0;
    for ( size_t row = 0 ; row < table.rows ; row++ )
    {
        if ( time[row] < from - 1e-6 || time[row] > to + 1e-6 ) continue;
        sum += v[row];
        low  = fmin( low, v[row] );
        high = fmax( high, v[row] );
        n++;
    }
    if ( range != NULL ) *range = high - low;
    return n > 0 ? sum / n : NAN;
}

static int checkSlope( const Table &table )
{
    const Tire   tire     = { 35 * PSI, 18.5 * INCH, 12.5 * INCH, { 250 * PSI / INCH, 200 * PSI / INCH }, 0.85, 0, NULL, NULL };
    const int    substeps = 50;              // of 10 ms
    const char  *names[6] = { "f_creep", "r_creep", "f_Fx", "r_Fx", "f_Fz", "r_Fz" };
    const double weight   = ( 5000 + 2 * 100 + 2 * 40 ) * LB * G, slope = 15 * PI / 180;
    const std::vector<double> &time = Table_column( table, "", "time" );
    double     worst[6] = {}, most[6] = {};
    static Rig rig;
    Rig_start( &rig, tire );
    for ( size_t row = 1 ; row < table.rows ; row++ )
    {
        double dt = ( time[row] - time[row - 1] ) / substeps;
        for ( int n = 1 ; n <= substeps ; n++ ) Rig_step( &rig, tire, time[row - 1] + n * dt, dt );
        const double here[6] = { rig.creep[0], rig.creep[1], rig.fx[0], rig.fx[1], rig.fz[0], rig.fz[1] };
        for ( int k = 0 ; k < 6 ; k++ )
        {
            double seen = Table_column( table, "", names[k] )[row];
            worst[k] = fmax( worst[k], isnan( seen ) ? INFINITY : fabs( seen - here[k] ) );
            most[k]  = fmax( most[k], fabs( here[k] ) );
        }
    }
    printf( "tire_slope: the largest difference over the whole run\n" );
    for ( int k = 0 ; k < 6 ; k++ )
    {
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", names[k], most[k] );
        expectBelow( what, worst[k], ( k < 2 ? 0.006 : 0.005 ) * most[k] );
    }

    printf( "at rest at 15 degrees\n" );                      // it rocks for a while, but around one place, less and less
    double early, late;
    double before = Table_mean( table, "f_creep", 12, 13, &early ), after = Table_mean( table, "f_creep", 13, 14, &late );
    expect( "tilt, rad", Table_column( table, "", "tilt" )[table.rows - 1], slope, 1e-9 );
    expect( "both tires along the slope, N", Table_mean( table, "f_Fx", 13, 14, NULL ) + Table_mean( table, "r_Fx", 13, 14, NULL ), -weight * sin( slope ), 1e-3 * weight );
    expect( "both tires into the table, N", Table_mean( table, "f_Fz", 13, 14, NULL ) + Table_mean( table, "r_Fz", 13, 14, NULL ), weight * cos( slope ), 1e-3 * weight );
    expect( "the way down, in", after / INCH, 0.55, 0.05 );
    expectBelow( "drift in the last second, m", fabs( after - before ), 1e-5 );
    expectBelow( "rocking in the last second, m", late, 0.6 * early );
    double slid = 0;
    for ( double v : Table_column( table, "", "f_slide" ) ) slid = fmax( slid, v );
    expectBelow( "the most of the patch that slid", slid, 0.2 );
    expectBelow( "and in the last second", Table_mean( table, "f_slide", 13, 14, NULL ), 1e-3 );
    return allGood ? 0 : 1;
}

int main( int argc, char **argv )
{
    if ( argc < 2 )
    {
        fprintf( stderr, "usage: m11_check [--press | --slip | --steer | --free] file.csv\n" );
        return 2;
    }
    const char *mode = argc > 2 ? argv[1] : "";
    Table       table;
    if ( !tryReadTable( argv[argc - 1], &table ) ) return 2;
    int status = 2;
    if ( strcmp( mode, "--press" ) == 0 ) status = checkPress( table );
    else if ( strcmp( mode, "--slip" ) == 0 ) status = checkSlip( table );
    else if ( strcmp( mode, "--free" ) == 0 ) status = checkFree( table );
    else if ( strcmp( mode, "--steer" ) == 0 )
    {
        checkPath( table, false );
        checkPath( table, true );
        status = allGood ? 0 : 1;
    }
    else if ( mode[0] == '\0' ) status = checkSlope( table );
    printf( "m11_check: %s\n", status == 0 ? "PASS" : "FAIL" );
    return status;
}
