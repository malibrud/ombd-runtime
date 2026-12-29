// m16_check.cpp -- milestone M16 (Unreal.md U35): run-flat inserts, and a whole vehicle on an obstacle course.
//
//     m16_check m16_rig.csv              one corner over a bump at 264 in/s, onto its insert
//     m16_check --half a.csv b.csv       the same run at half the step
//     m16_check --press m16_press.csv    wheels at rest on their inserts
//     m16_check --slide m16_slide.csv    the grip that an insert's push gives, and a wheel on a slope
//     m16_check --free m16_free.csv      was the insert in use while m16_host.cpp watched the momentum?
//     m16_check --course m16_course.csv  Examples/wheeled/m1037_course.ombd
//     m16_check --course-half a.csv b.csv
//
// Reads ombd_run's CSV. It shares no code with the back end: ground_check.h says how it works. The course,
// its shocks and its insert are typed in here from TACOM report 13337, and not taken from the model.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#define CHECK_NAME "m16_check"
#include "ground_check.h"

//////////////////////////////////////////////////////////////////////////////
// Wheels at rest
//////////////////////////////////////////////////////////////////////////////

static const Tire testTire = { 80e3, 0.45, 0.3, { 6e7, 5e7 }, 0.9, 0, NULL, NULL };

static double Ring_push( double squash )     { return Line_at( { 0, 0.09, 0.1, 0.12 }, { 0, 0, 6e3, 30e3 }, squash, true ); }
static double Crisp_push( double squash )    { return Line_at( { 0, 0.03, 0.05 }, { 0, 0, 14e3 }, squash, false ); }
static double No_push( double )              { return 0; }

// The wheel sinks by `squash` below where its tire first touches, and its belt by less: the
// sidewall, `spring`, carries what the pressure does, less the belt's own weight.
struct Rested
{
    double squash;                           // the wheel's, m, in its own plane
    double push;                             // the insert's, N
    Rest   patch;
};

static Rested Rested_under( double load, double spring, double beltWeight, double camber, double ( *insert )( double ) )
{
    double low = 0, high = testTire.radius * 0.7;
    Rested r   = {};
    for ( int i = 0 ; i < 45 ; i++ )
    {
        double belt = ( low + high ) / 2;    // its center's drop, upright
        r.patch  = Tire_rest( testTire, testTire.radius * cos( camber ) - belt, camber, 20000 );
        r.squash = ( belt + ( r.patch.load - beltWeight ) / spring ) / cos( camber );
        r.push   = insert( r.squash );
        if ( r.patch.load + r.push > load ) high = belt;
        else low = belt;
    }
    return r;
}

static int checkPress( const Table &table )
{
    const double g = 9.81, belt = 18 * g;
    struct Case
    {
        const char *name;
        double      load, spring, camber;
        double ( *insert )( double );
    };
    static const Case cases[4] = { { "upright", 3018, 4e5, 0, Ring_push }, { "leans", 3018, 1e9, 6 * PI / 180, Ring_push }, { "capped", 3018, 4e5, 0, Crisp_push },
                                   { "bare", 1018, 4e5, 0, No_push } };
    size_t last = table.rows - 1;
    for ( const Case &c : cases )
    {
        Rested want = Rested_under( c.load * g, c.spring, belt, c.camber, c.insert );
        printf( "%s: %.0f N on the insert, %.0f on the pressure\n", c.name, want.push, want.patch.load );
        auto seen = [&]( const char *name ) { return Table_column( table, c.name, name )[last]; };
        expect( "center's height, m", seen( "_z" ), ( testTire.radius - want.squash ) * cos( c.camber ), 2e-5 );
        expect( "deflection, m", seen( ".deflection" ), want.squash, 2e-5 );
        expect( "Fz, N", seen( ".Fz" ), c.load * g, 1e-4 * c.load * g );
        expect( "Mx, N m", seen( ".Mx" ), want.patch.tilting, 0.02 * fabs( want.patch.tilting ) + 1e-3 );       // the pressure's alone: the insert is on the line under the center
        expect( "patch length, m", seen( ".patch_length" ), want.patch.length, 1e-3 );
        expect( "patch area, m2", seen( ".patch_area" ), want.patch.area, 1e-3 * want.patch.area );
    }
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Grip
//////////////////////////////////////////////////////////////////////////////

static int checkSlide( const Table &table )
{
    const double mu = 0.7, squash = 0.12, spring = 4e5;      // the hubs are held at 0.33 m
    size_t       last = table.rows - 1;
    auto         seen = [&]( const char *side, const char *name ) { return Table_column( table, side, name )[last]; };

    // the belt under a wheel that is held
    double low = 0, high = squash;
    for ( int i = 0 ; i < 45 ; i++ )
    {
        double belt = ( low + high ) / 2;
        if ( Tire_rest( testTire, testTire.radius - belt, 0, 20000 ).load > spring * ( squash - belt ) ) high = belt;
        else low = belt;
    }
    double pressed = spring * ( squash - low ), whole = pressed + Ring_push( squash );
    printf( "locked and sideways: %.0f N on the insert, %.0f on the pressure\n", Ring_push( squash ), pressed );
    for ( const char *side : { "locked", "sideways" } )
    {
        bool ahead = side[0] == 'l';
        expect( "deflection, m", seen( side, ".deflection" ), squash, 1e-6 );
        expect( "Fz, N", seen( side, ".Fz" ), whole, 1e-3 * whole );
        expect( "friction along the drag, N", seen( side, ahead ? ".Fx" : ".Fy" ), -mu * whole, 2e-3 * mu * whole );
        expect( "friction across it, N", seen( side, ahead ? ".Fy" : ".Fx" ), 0, 1e-4 * whole );
        expect( "slide fraction", seen( side, ".slide_fraction" ), 1, 1e-9 );
    }

    double slip = 8 * PI / 180;
    for ( const char *side : { "turns", "hollow" } )
    {
        Tire   tire   = { 80e3, 0.45, 0.3, { 6e6, 5e6 }, mu, 0, NULL, NULL };
        double rest   = Tire_rest( tire, 0.33, 0 ).load, push = side[0] == 't' ? Ring_push( squash ) : 0;
        tire.mu      *= 1 + push / rest;     // the limit alone
        Forces f = Tire_steady( tire, 0.33, 0, 2 * cos( slip ), -2 * sin( slip ), 4.83 );
        printf( "%s: at %.0f deg to its path, with %.0f N on the insert\n", side, slip * 180 / PI, push );
        double grip = mu * ( rest + push );
        expect( "Fx, N", seen( side, ".Fx" ), f.fx, 0.01 * grip );
        expect( "Fy, N", seen( side, ".Fy" ), f.fy, 0.01 * grip );
        expect( "Fz, N", seen( side, ".Fz" ), rest + push, 1e-3 * ( rest + push ) );
        expect( "Mz, N m", seen( side, ".Mz" ), f.mz, 0.01 * grip * 0.1 );
        expect( "slide fraction", seen( side, ".slide_fraction" ), f.sliding / f.area, 0.05 );
    }

    Rested want = Rested_under( 28e3, spring, 0, 0, Ring_push );
    printf( "hill: %.0f N on the insert, %.0f on the pressure\n", want.push, want.patch.load );
    expect( "deflection, m", seen( "hill", ".deflection" ), want.squash, 2e-5 );
    expect( "how far it sank, m", seen( "hill_z", ".disp.pos" ), 0.03 - want.squash, 2e-5 );
    expect( "Fz, N", seen( "hill", ".Fz" ), 28e3, 3 );
    expect( "Fx, N", seen( "hill", ".Fx" ), 0, 3 );
    expect( "Fy, N", seen( "hill", ".Fy" ), 0, 3 );
    return allGood ? 0 : 1;
}

static int checkFree( const Table &table )
{
    double most = 0, load = 0, carried = 0;
    for ( double v : Table_column( table, "tire1", ".deflection" ) )
    {
        carried += v > 0.025;
        most     = fmax( most, v );
    }
    for ( double v : Table_column( table, "tire1", ".Fz" ) ) load = fmax( load, v );
    printf( "m16_free: its insert starts at 0.025 m\n" );
    expectAbove( "the part of the run on it", carried / (double)table.rows, 0.9 );
    expectAbove( "the most squash, m", most, 0.03 );
    expectAbove( "the most load, N", load, 8e3 );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// The corner over a bump
//////////////////////////////////////////////////////////////////////////////

static int checkRig( const Table &table )
{
    RigStory s = Rig_check( table, { "m16_rig", 264, { 0, 4.65, 5.65 }, { 0, 0, 10000 }, { 0.0015, 0.005, 0.02, 0.0015, 0.0015, 0.005, 0.01, 0.008 } } );
    printf( "what it goes through\n" );
    expectAbove( "the most squash, in", s.squash / INCH, 6 );                              // over an inch into the insert
    expectAbove( "the most load, lbf", s.load / LBF, 15000 );
    expectBelow( "the shock's shortest, in", s.shortest / INCH, 12.76 );                   // on both metal stops
    expectAbove( "its longest, in", s.longest / INCH, 16.48 );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// The vehicle on the course
//////////////////////////////////////////////////////////////////////////////

// The report's pages E-30 and E-31, in: the station, the right track and the left.
static const double course[72][3] =
{
    { 0, 1.13, 0 }, { 2.52, 1.08, -0.02 }, { 84.12, -0.60, -0.60 }, { 128.28, 7.00, 7.80 }, { 132.96, 7.80, 9.18 }, { 174.84, 16.92, 21.51 },
    { 176.76, 16.62, 22.08 }, { 219.60, 9.88, 11.76 }, { 219.84, 9.84, 11.72 }, { 293.16, -0.12, -0.92 }, { 296.16, 0.27, -1.44 }, { 368.40, 9.57, 8.04 },
    { 372.36, 10.08, 8.87 }, { 418.08, 14.40, 18.44 }, { 420.00, 14.08, 18.84 }, { 455.40, 8.12, 9.72 }, { 457.32, 7.80, 9.43 }, { 523.56, -2.52, -0.57 },
    { 527.76, -2.32, -1.20 }, { 592.56, 0.70, -0.72 }, { 598.20, 0.96, -0.09 }, { 675.00, 6.84, 8.48 }, { 675.36, 6.90, 8.52 }, { 730.08, 16.56, 19.90 },
    { 732.48, 16.29, 20.40 }, { 778.56, 11.20, 8.76 }, { 778.92, 11.16, 8.72 }, { 854.28, 0.12, 0.15 }, { 856.68, 0.40, -0.12 }, { 927.48, 8.52, 6.24 },
    { 931.68, 9.00, 7.03 }, { 966.36, 14.72, 13.56 }, { 966.60, 14.76, 13.51 }, { 1023.24, 5.16, 2.39 }, { 1026.24, 4.91, 1.80 }, { 1081.68, 0.27, -0.84 },
    { 1082.04, 0.24, -0.83 }, { 1132.80, 1.32, 0.68 }, { 1138.32, 1.99, 0.84 }, { 1201.56, 9.72, 9.82 }, { 1204.20, 10.40, 10.20 }, { 1236.96, 18.84, 17.23 },
    { 1240.56, 18.80, 18.00 }, { 1276.68, 9.60, 9.93 }, { 1285.68, 8.73, 7.92 }, { 1378.44, -0.24, -0.11 }, { 1384.08, 0.57, -0.60 }, { 1460.40, 11.52, 7.91 },
    { 1462.68, 11.90, 8.16 }, { 1496.76, 17.52, 13.54 }, { 1500.72, 16.73, 14.16 }, { 1543.92, 8.09, 7.08 }, { 1544.16, 8.04, 7.05 }, { 1621.80, -2.76, -2.28 },
    { 1625.28, -3.24, -2.04 }, { 1690.20, -0.60, 2.47 }, { 1692.60, -0.21, 2.64 }, { 1760.40, 10.83, 13.56 }, { 1767.60, 12.00, 14.42 }, { 1805.40, 16.59, 18.96 },
    { 1806.12, 16.68, 18.86 }, { 1864.44, 8.93, 10.68 }, { 1869.36, 8.28, 10.18 }, { 1946.88, 1.08, 2.24 }, { 1951.20, 0.68, 1.80 }, { 2000, 1.00, 1.00 },
    { 3000, 1.00, 1.00 }, { 4000, 1.00, 1.00 }, { 5000, 1.00, 1.00 }, { 6000, 1.00, 1.00 }, { 7000, 1.00, 1.00 }, { 8000, 1.00, 1.00 },
};

struct Corner
{
    const char *side;
    bool        rear;
    Vector      hub, lbj, ubj;               // in, as assembled
    Vector      spindle;
};

static const double TOE = 0.246 * PI / 180;
static const Corner corners[4] =
{
    { "lf", false, { -39.370, 35.815, 29.735 },   { -39.180, 30.965, 26.120 },   { -39.868, 28.170, 39.254 },   { sin( TOE ), cos( TOE ), 0 } },
    { "rf", false, { -39.370, -35.815, 29.735 },  { -39.180, -30.965, 26.120 },  { -39.868, -28.170, 39.254 },  { -sin( TOE ), cos( TOE ), 0 } },
    { "lr", true,  { -169.370, 35.815, 29.735 },  { -169.370, 30.965, 26.120 },  { -169.370, 28.170, 39.270 },  { -sin( TOE ), cos( TOE ), 0 } },
    { "rr", true,  { -169.370, -35.815, 29.735 }, { -169.370, -30.965, 26.120 }, { -169.370, -28.170, 39.270 }, { sin( TOE ), cos( TOE ), 0 } },
};

// lbf, positive when it pulls its ends together; in and in/s.
static double Shock_pull( bool rear, double length, double speed )
{
    double rebound = rear ? 200 : 128.25, squeeze = rear ? 83 : 71.5, friction = rear ? 112 : 106;
    double eased   = fmin( fabs( speed ) / 0.5, 1 );             // the friction and the stops come in over 0.5 in/s
    double into    = fmin( fmax( ( 13.885 - length ) / 0.25, 0 ), 1 ), out = fmin( fmax( ( length - 15.725 ) / 0.25, 0 ), 1 );
    double pull    = 0;
    if ( speed > 0 ) pull = friction * eased + ( ( 1 - out ) * rebound + out * ( rear ? 365 : 343 ) ) * speed;
    if ( speed < 0 ) pull = -friction * eased + ( ( 1 - into ) * squeeze + into * ( rear ? 48.75 : 33.67 ) ) * speed - into * 3350 * eased;
    if ( length > 16.48 ) pull += 150000 * ( length - 16.48 );
    if ( length < 12.76 ) pull -= 150000 * ( 12.76 - length );
    return pull;
}

static Vector Table_vector( const Table &table, const char *side, const char *name, size_t row )
{
    char   whole[64];
    double v[3];
    for ( int k = 0 ; k < 3 ; k++ )
    {
        snprintf( whole, sizeof( whole ), "%s.%c", name, 'x' + k );
        v[k] = Table_column( table, side, whole )[row];
    }
    return { v[0], v[1], v[2] };
}

// `v`, fixed in a body, after two of the body's own directions went from (a, b) to (c, d).
static Vector carried( Vector v, Vector a, Vector b, Vector c, Vector d )
{
    Vector was[3], now[3];
    was[0] = unit( a );
    was[2] = unit( cross( a, b ) );
    was[1] = cross( was[2], was[0] );
    now[0] = unit( c );
    now[2] = unit( cross( c, d ) );
    now[1] = cross( now[2], now[0] );
    return dot( v, was[0] ) * now[0] + dot( v, was[1] ) * now[1] + dot( v, was[2] ) * now[2];
}

static double percentile( std::vector<double> values, double part )
{
    size_t at = (size_t)( part * (double)( values.size() - 1 ) );
    for ( double &v : values ) v = isnan( v ) ? INFINITY : v;
    qsort( values.data(), values.size(), sizeof( double ), []( const void *a, const void *b )
    {
        double x = *(const double *)a, y = *(const double *)b;
        return x < y ? -1 : x > y ? 1 : 0;
    } );
    return values[at];
}

static int checkCourse( const Table &table )
{
    static const double treadY[11]    = { -6.25 * INCH, -5.75 * INCH, -4.75 * INCH, -3.5 * INCH, -2 * INCH, 0, 2 * INCH, 3.5 * INCH, 4.75 * INCH, 5.75 * INCH, 6.25 * INCH };
    static const double treadDrop[11] = { 1.5 * INCH, 1.48 * INCH, 1.26 * INCH, 0.9 * INCH, 0.55 * INCH, 0, 0.55 * INCH, 0.9 * INCH, 1.26 * INCH, 1.48 * INCH, 1.5 * INCH };
    const double psi  = LBF / ( INCH * INCH ), gravity = 386.1 * INCH;
    const Tire   tire = { 20 * psi, 18.15 * INCH, 12.5 * INCH, { 42 * psi / INCH, 50 * psi / INCH }, 0.8, 11, treadY, treadDrop };
    Ground       ground = { {}, { -108 * INCH, 108 * INCH }, {} };
    for ( const double *row : course )
    {
        ground.x.push_back( ( 1300 + row[0] ) * INCH );
        ground.z.push_back( ( 13.38 + row[1] ) * INCH );
        ground.z.push_back( ( 13.38 + row[2] ) * INCH );
    }
    const std::vector<double> &time = Table_column( table, "", "time" );
    const double vehicle = ( 7747 + 25 + 4 * ( 12 + 36 + 43 + 72 ) ) * LB, belt = 80 * LB;

    size_t first = 0;
    while ( time[first] < 2 ) first++;                           // the push is over
    std::vector<Vector> force( table.rows, Vector{ 0, 0, 0 } ), momentum( table.rows );
    for ( size_t row = 0 ; row < table.rows ; row++ ) momentum[row] = Table_vector( table, "", "momentum", row );
    std::vector<double> offPull, offLine, offSquash, offCamber;
    double squashed = 0, load = 0, pulled = 0, shortest = INFINITY, longest = 0, aloft = INFINITY;
    for ( const Corner &c : corners )
    {
        const std::vector<double> &deflection = Table_column( table, c.side, "_tire.deflection" ), &camber = Table_column( table, c.side, "_tire.camber" );
        const std::vector<double> &fx = Table_column( table, c.side, "_tire.Fx" ), &fy = Table_column( table, c.side, "_tire.Fy" ), &fz = Table_column( table, c.side, "_tire.Fz" );
        const std::vector<double> &length = Table_column( table, c.side, "_shock_length" ), &rate = Table_column( table, c.side, "_shock_rate" );
        const std::vector<double> &bar = Table_column( table, "", "bar_force" );
        size_t off = 0;
        for ( size_t row = first ; row < table.rows ; row++ )
        {
            // The ground under the wheel, from where the wheel is and how it stands.
            Vector hub     = Table_vector( table, c.side, "_bUpr.hub.pos", row );
            Vector spindle = carried( c.spindle, c.hub - c.lbj, c.ubj - c.lbj, hub - Table_vector( table, c.side, "_bUpr.lbj.pos", row ),
                                      Table_vector( table, c.side, "_kingpin", row ) );
            Stand  s       = Stand_at( ground, tire, hub, spindle );
            double squash  = fmax( tire.radius - s.height / cos( s.camber ), 0 );
            if ( fz[row] > 0 ) offCamber.push_back( fabs( camber[row] - s.camber ) );
            if ( deflection[row] > 0 ) offSquash.push_back( fabs( deflection[row] - squash ) );      // it reads 0 once the belt is off the ground
            force[row]  = force[row] + fx[row] * s.x + fy[row] * s.y + fz[row] * s.normal;
            off        += fz[row] == 0;
            squashed    = fmax( squashed, deflection[row] );
            load        = fmax( load, fz[row] );

            // The belt, which the model hides, goes about where the wheel does.
            if ( row > 0 && row + 1 < table.rows )
            {
                Vector going  = ( 1 / ( time[row + 1] - time[row - 1] ) ) * ( Table_vector( table, c.side, "_bUpr.hub.pos", row + 1 ) - Table_vector( table, c.side, "_bUpr.hub.pos", row - 1 ) );
                momentum[row] = momentum[row] + belt * going;
            }

            // The shock's pull, from everything else that is on the lower arm.
            Vector line  = unit( Table_vector( table, c.side, "_shock_line", row ) ), coil = Table_vector( table, c.side, "_coil_line", row );
            double coilLength = sqrt( dot( coil, coil ) );
            Vector rest  = 36 * LB * ( Table_vector( table, c.side, "_bLCA.cg.acc", row ) + Vector{ 0, 0, gravity } );
            rest = rest - Table_vector( table, c.side, "_jLCA.force", row ) + Table_vector( table, c.side, "_jLBJ.force", row );
            rest = rest - ( LBF * ( c.rear ? 2108 * ( coilLength - 15.03 ) : 954 * ( coilLength - 13.36 ) ) / coilLength ) * coil;
            if ( !c.rear ) rest = rest + ( c.side[0] == 'l' ? 1 : -1 ) * bar[row] * Table_vector( table, "", "up", row );
            double pull = Shock_pull( c.rear, length[row] / INCH, rate[row] / INCH ) * LBF, seen = dot( rest, line );
            Vector aside = rest - seen * line;
            offPull.push_back( fabs( seen - pull ) );
            offLine.push_back( sqrt( dot( aside, aside ) ) );
            pulled   = fmax( pulled, fabs( pull ) );
            shortest = fmin( shortest, length[row] );
            longest  = fmax( longest, length[row] );
        }
        aloft = fmin( aloft, (double)off * ( time[1] - time[0] ) );
    }

    printf( "where the wheels stand on the course, from 2 s on\n" );
    expectBelow( "a wheel's squash, m", percentile( offSquash, 1 ), 1e-7 );
    expectBelow( "its camber, rad", percentile( offCamber, 1 ), 1e-7 );

    printf( "the shocks' pull, from what else is on the lower arms: up to %.4g N\n", pulled );
    expectBelow( "off by, at worst, N", percentile( offPull, 1 ), 0.003 * pulled );
    expectBelow( "99 in 100 are within, N", percentile( offPull, 0.99 ), 2e-4 * pulled );
    expectBelow( "half are within, N", percentile( offPull, 0.5 ), 5e-6 * pulled );
    expectBelow( "to the side: 99 in 100, N", percentile( offLine, 0.99 ), 2e-4 * pulled );

    // What the ground and gravity give the vehicle is what its momentum gains.
    Vector gained = { 0, 0, 0 }, worst = { 0, 0, 0 };
    const double mass = vehicle + 4 * belt;
    for ( size_t row = first + 1 ; row + 1 < table.rows ; row++ )
    {
        double dt = time[row] - time[row - 1];
        gained = gained + ( dt / 2 ) * ( force[row - 1] + force[row] ) - ( dt * mass * gravity ) * Vector{ 0, 0, 1 };
        Vector off = momentum[row] - momentum[first] - gained;
        worst = { fmax( worst.x, fabs( off.x ) ), fmax( worst.y, fabs( off.y ) ), fmax( worst.z, fabs( off.z ) ) };
    }
    printf( "the vehicle's momentum over 16 s, over its mass: the ground took %.1f in/s of its speed ahead\n", -gained.x / mass / INCH );
    expectBelow( "off by, ahead, in/s", worst.x / mass / INCH, 1 );
    expectBelow( "to the side, in/s", worst.y / mass / INCH, 1 );
    expectBelow( "up, in/s", worst.z / mass / INCH, 1 );

    printf( "what it goes through\n" );
    expectAbove( "the most squash, in", squashed / INCH, 5.5 );
    expectAbove( "the most load on a tire, lbf", load / LBF, 12000 );
    expectBelow( "a shock's shortest, in", shortest / INCH, 12.76 );
    expectAbove( "its longest, in", longest / INCH, 16.48 );
    expectAbove( "the least any wheel is aloft, s", aloft, 0.5 );
    expectAbove( "where it ends, in", Table_column( table, "", "bChassis.cg.pos.x" )[table.rows - 1] / INCH, 3251 );      // past the last bump
    return allGood ? 0 : 1;
}

// Half the step, as far as that run goes: over the first bump and its landings, where a tire's squash
// changes by up to 0.14 in in a millisecond.
static int checkCourseHalf( const Table &table, const Table &half )
{
    struct Part
    {
        const char *name;
        double      unit, room;
    };
    static const Part parts[7] = { { "bChassis.cg.pos.z", INCH, 0.15 }, { "pitch", 1, 0.004 }, { "roll", 1, 0.004 }, { "speed", INCH, 1.5 },
                                   { "_shock_length", INCH, 0.2 }, { "_tire.deflection", INCH, 0.35 }, { "bChassis.cg.pos.y", INCH, 0.3 } };
    const std::vector<double> &time = Table_column( half, "", "time" );
    printf( "half the step, to %.1f s: the largest difference\n", time[half.rows - 1] );
    if ( half.rows > table.rows || time[half.rows - 1] < 7.69 ) return 2;
    for ( const Part &p : parts )
    {
        double worst = 0;
        for ( int c = 0 ; c < ( p.name[0] == '_' ? 4 : 1 ) ; c++ )
        {
            const char *side = p.name[0] == '_' ? corners[c].side : "";
            const std::vector<double> &a = Table_column( table, side, p.name ), &b = Table_column( half, side, p.name );
            for ( size_t row = 0 ; row < half.rows ; row++ ) worst = fmax( worst, isnan( a[row] + b[row] ) ? INFINITY : fabs( a[row] - b[row] ) / p.unit );
        }
        expectBelow( p.name[0] == '_' ? p.name + 1 : p.name, worst, p.room );
    }
    return allGood ? 0 : 1;
}

// Did the run get to its end? One that stopped early may look right as far as it goes.
static bool isWhole( const Table &table, double horizon )
{
    double end = Table_column( table, "", "time" )[table.rows - 1];
    if ( end > horizon - 0.01 ) return true;
    printf( "the run stops at %g s, and not at %g  <-- WRONG\n", end, horizon );
    return false;
}

int main( int argc, char **argv )
{
    if ( argc < 2 )
    {
        fprintf( stderr, "usage: m16_check [--press | --slide | --free | --course] file.csv, or --half | --course-half file.csv half.csv\n" );
        return 2;
    }
    const char *mode = argc > 2 ? argv[1] : "";
    int         status = 2;
    double      horizon = 5;                 // s, of m16_rig.ombd and m16_press.ombd
    Table       table, half;
    if ( strcmp( mode, "--half" ) == 0 || strcmp( mode, "--course-half" ) == 0 )
    {
        if ( argc != 4 || !tryReadTable( argv[2], &table ) || !tryReadTable( argv[3], &half ) ) return 2;
        status = mode[2] == 'h' ? Rig_checkHalf( table, half, 0.01 ) : checkCourseHalf( table, half );
    }
    else if ( !tryReadTable( argv[argc - 1], &table ) ) return 2;
    else if ( strcmp( mode, "--press" ) == 0 )  status = checkPress( table );
    else if ( strcmp( mode, "--slide" ) == 0 )  status = checkSlide( table );
    else if ( strcmp( mode, "--free" ) == 0 )   status = checkFree( table );
    else if ( strcmp( mode, "--course" ) == 0 ) status = checkCourse( table );
    else if ( mode[0] == '\0' )                 status = checkRig( table );
    if ( strcmp( mode, "--slide" ) == 0 )     horizon = 2;
    if ( strcmp( mode, "--free" ) == 0 )      horizon = 6;
    if ( strncmp( mode, "--course", 8 ) == 0 ) horizon = 18;
    if ( !isWhole( table, horizon ) ) status = 1;
    if ( mode[0] == '-' && mode[2] == 'h' && !isWhole( half, horizon ) ) status = 1;
    printf( "m16_check: %s\n", status == 0 ? "PASS" : "FAIL" );
    return status;
}
