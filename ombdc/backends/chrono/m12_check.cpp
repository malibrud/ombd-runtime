// m12_check.cpp -- milestone M12 (Unreal.md U31): a full vehicle.
//
//     m12_check --corner m12_corner.csv    the suspension, against the linkage solved from its points
//     m12_check --drive m12_drive.csv      hmmwv.ombd in its own experiment: only that it goes, shifts and turns
//     m12_check --rest m12_rest.csv        hmmwv.ombd, standing on its brakes
//     m12_check --launch m12_launch.csv    from rest, at full throttle, through its first shift
//     m12_check --brake m12_brake.csv      a stop with the brakes full on
//     m12_check --turn m12_turn.csv        a steady turn at a held speed
//     m12_check --same a.csv b.csv room    one run at two step sizes
//
// Reads ombd_run's CSV. It shares no code with the back end. A whole vehicle has no closed
// form, so each layer is worked out from what the run measured of the others:
//
//   - each wheel's place and direction, from the chassis's, its arm's angle and the points;
//   - the vehicle's momentum, linear and angular, from the forces on its tires;
//   - each spring's force, from its tire's forces, by virtual work on the linkage;
//   - the torque at the wheels, from the engine's map and the converter's law;
//   - each tire's forces, from its own motion, by M11's bristles.

#define CHECK_NAME "m12_check"
#include "tire_check.h"

static const double PI   = 3.14159265358979323846;
static const double INCH = 0.0254, LB = 0.45359237, G = 386.1 * INCH;
static const double LBF  = LB * 9.80665;

//////////////////////////////////////////////////////////////////////////////
// Vectors
//////////////////////////////////////////////////////////////////////////////

struct Vec
{
    double x, y, z;
};

static Vec    operator+( Vec a, Vec b )    { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static Vec    operator-( Vec a, Vec b )    { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static Vec    operator*( double s, Vec a ) { return { s * a.x, s * a.y, s * a.z }; }
static double dot( Vec a, Vec b )          { return a.x * b.x + a.y * b.y + a.z * b.z; }
static double length( Vec a )              { return sqrt( dot( a, a ) ); }
static Vec    unit( Vec a )                { return ( 1 / length( a ) ) * a; }
static Vec    cross( Vec a, Vec b )        { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }

// `p` turned by `angle` about the line through `at` along the unit vector `axis`.
static Vec turn( Vec p, Vec at, Vec axis, double angle )
{
    Vec r = p - at;
    return at + cos( angle ) * r + sin( angle ) * cross( axis, r ) + ( ( 1 - cos( angle ) ) * dot( axis, r ) ) * axis;
}

//////////////////////////////////////////////////////////////////////////////
// A double wishbone, solved from its points
//////////////////////////////////////////////////////////////////////////////

struct Corner
{
    Vec upperFront, upperRear, upperOuter;   // m, at the design position
    Vec lowerFront, lowerRear, lowerOuter;
    Vec tieOuter, tieInner;
    Vec seat, top;                           // of the spring: on the lower arm and on the chassis
    Vec hub;
    Vec hang[4];                             // the cgs of the lower and upper arms, and the shock's ends, below and above
};

static Corner Corner_of( const double p[15][3] )
{
    Vec v[15];
    for ( int i = 0 ; i < 15 ; i++ ) v[i] = { p[i][0] * INCH, p[i][1] * INCH, p[i][2] * INCH };
    return { v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], { v[11], v[12], v[13], v[14] } };
}

// hmmwv.ombd's left corners, in inches.
static const double frontPoints[15][3] = {
    { -39.670, 17.558, 40.400 }, { -48.335, 18.808, 38.470 }, { -39.868, 28.170, 39.254 },
    { -28.990, 12.090, 30.770 }, { -46.570, 12.090, 30.770 }, { -39.180, 30.965, 26.120 },
    { -44.702, 32.327, 30.127 }, { -47.635, 17.655, 32.905 },
    { -33.953, 21.385, 28.935 }, { -33.685, 20.070, 38.545 }, { -39.370, 35.815, 29.735 },
    { -37.780, 21.5275, 28.445 }, { -41.935, 23.1765, 39.3445 }, { -33.953, 21.415, 29.259 }, { -33.685, 19.598, 43.492 } };
static const double rearPoints[15][3] = {
    { -156.990, 18.195, 39.655 }, { -167.770, 18.195, 39.655 }, { -169.370, 28.170, 39.270 },
    { -161.980, 12.090, 30.770 }, { -179.560, 12.090, 30.770 }, { -169.370, 30.965, 26.120 },
    { -164.066, 32.327, 30.405 }, { -161.980, 16.380, 33.080 },
    { -174.597, 21.385, 28.935 }, { -174.865, 19.747, 40.868 }, { -169.370, 35.815, 29.735 },
    { -170.770, 21.5275, 28.445 }, { -165.875, 23.1825, 39.4625 }, { -174.597, 21.415, 29.259 }, { -174.865, 19.598, 43.492 } };

struct Pose
{
    Vec    lower, upper;                     // the ball joints
    Vec    hub, spindle;                     // the wheel's center, and its axis, to the left
    Vec    seat;
    double upperAngle, steer;                // of the upper arm, and of the upright about its ball joints
};

// The root of f near 0, by Newton's method with a numerical slope.
template <typename F> static double solve( F f )
{
    double x = 0;
    for ( int i = 0 ; i < 50 ; i++ )
    {
        double slope = ( f( x + 1e-6 ) - f( x - 1e-6 ) ) / 2e-6;
        double step  = f( x ) / slope;
        x -= step;
        if ( fabs( step ) < 1e-14 ) break;
    }
    return x;
}

// Where everything goes when the lower arm turns by `arm`, about the axis from its front
// bushing to its rear one, and the tie rod's inner end moves by `rack` to the left.
static Pose Corner_solve( const Corner &c, double arm, double rack )
{
    Pose pose;
    Vec  lowerAxis = unit( c.lowerRear - c.lowerFront ), upperAxis = unit( c.upperRear - c.upperFront );
    Vec  inner     = c.tieInner + Vec{ 0, rack, 0 };
    pose.lower = turn( c.lowerOuter, c.lowerFront, lowerAxis, arm );
    pose.seat  = turn( c.seat, c.lowerFront, lowerAxis, arm );

    // the upper arm goes where the upright's two ball joints stay as far apart as they were
    double apart = length( c.upperOuter - c.lowerOuter );
    pose.upperAngle = solve( [&]( double a ) { return length( turn( c.upperOuter, c.upperFront, upperAxis, a ) - pose.lower ) - apart; } );
    pose.upper      = turn( c.upperOuter, c.upperFront, upperAxis, pose.upperAngle );

    // the upright tilts with its ball joints, then steers about them until the tie rod fits
    Vec    before = unit( c.upperOuter - c.lowerOuter ), after = unit( pose.upper - pose.lower );
    Vec    tilt   = cross( before, after );
    double s      = length( tilt ), angle = atan2( s, dot( before, after ) );
    Vec    about  = s > 1e-15 ? ( 1 / s ) * tilt : Vec{ 1, 0, 0 };
    auto   carry  = [&]( Vec p, double steer ) { return turn( pose.lower + turn( p - c.lowerOuter, {}, about, angle ), pose.lower, after, steer ); };
    double rod    = length( c.tieOuter - c.tieInner );
    pose.steer    = solve( [&]( double a ) { return length( carry( c.tieOuter, a ) - inner ) - rod; } );
    pose.hub      = carry( c.hub, pose.steer );
    pose.spindle  = carry( c.hub + Vec{ 0, 1, 0 }, pose.steer ) - pose.hub;
    return pose;
}

static Vec Table_vec( const Table &table, const char *name, size_t row )
{
    return { Table_column( table, name, ".pos.x" )[row], Table_column( table, name, ".pos.y" )[row], Table_column( table, name, ".pos.z" )[row] };
}

// The joints' worst gaps in the whole run, from ombd_run --drift.
static void expectDrift( const Table &table )
{
    double position = 0, angle = 0;
    for ( double v : Table_column( table, "", "drift.pos" ) ) position = fmax( position, v );
    for ( double v : Table_column( table, "", "drift.rot" ) ) angle = fmax( angle, v );
    expectBelow( "joint drift, m", position, 1e-9 );
    expectBelow( "joint drift, rad", angle, 1e-9 );
}

static double Spindle_camber( Vec spindle ) { return asin( spindle.z ); }              // positive when the outer end rises
static double Spindle_toe( Vec spindle )    { return atan2( -spindle.x, spindle.y ); } // to the left

static int checkCorner( const Table &table )
{
    for ( int c = 0 ; c < 2 ; c++ )
    {
        const char *side   = c == 0 ? "lf" : "lr";
        Corner      corner = Corner_of( c == 0 ? frontPoints : rearPoints );
        char        hub[32], tip[32], seat[32], arm[32];
        double      worstPlace = 0, worstCamber = 0, worstToe = 0, worstSpring = 0;
        double      low = 1, high = -1, least = 1, most = -1, camberLow = 1, camberHigh = -1;
        snprintf( hub, sizeof( hub ), "%s_bUpr.hub", side );
        snprintf( tip, sizeof( tip ), "%s_bUpr.tip", side );
        snprintf( seat, sizeof( seat ), "%s_bLCA.seat", side );
        snprintf( arm, sizeof( arm ), "%s_arm", side );
        for ( size_t row = 0 ; row < table.rows ; row++ )
        {
            Pose pose     = Corner_solve( corner, Table_column( table, "", arm )[row], c == 0 ? Table_column( table, "", "rack" )[row] : 0 );
            Vec  hubRun   = Table_vec( table, hub, row );
            Vec  spindle  = unit( Table_vec( table, tip, row ) - hubRun );
            Vec  seatRun  = Table_vec( table, seat, row );
            double toe    = Spindle_toe( spindle ), camber = Spindle_camber( spindle ), travel = hubRun.z - corner.hub.z;
            worstPlace    = fmax( worstPlace, length( hubRun - pose.hub ) );
            worstCamber   = fmax( worstCamber, fabs( camber - Spindle_camber( pose.spindle ) ) );
            worstToe      = fmax( worstToe, fabs( toe - Spindle_toe( pose.spindle ) ) );
            worstSpring   = fmax( worstSpring, fabs( length( seatRun - corner.top ) - length( pose.seat - corner.top ) ) );
            low = fmin( low, travel );  high = fmax( high, travel );
            least = fmin( least, toe ); most = fmax( most, toe );
            camberLow = fmin( camberLow, camber ); camberHigh = fmax( camberHigh, camber );
        }
        printf( "%s: travel %.1f to %.1f mm, toe %.2f to %.2f deg, camber %.2f to %.2f deg\n", c == 0 ? "front" : "rear",
                1000 * low, 1000 * high, least * 180 / PI, most * 180 / PI, camberLow * 180 / PI, camberHigh * 180 / PI );
        expectBelow( "wheel center off by, m", worstPlace, 1e-9 );
        expectBelow( "camber off by, rad", worstCamber, 1e-9 );
        expectBelow( "toe off by, rad", worstToe, 1e-9 );
        expectBelow( "spring length off by, m", worstSpring, 1e-9 );
        expectAbove( "travel in all, m", high - low, 0.12 );
    }
    expectDrift( table );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// hmmwv.ombd's data
//////////////////////////////////////////////////////////////////////////////

static const double LBIN2 = LB * INCH * INCH;            // kg m2
static const double GROUND = 13.38 * INCH;
static const double SPRUNG = 7772 * LB;                  // the chassis, the powertrain's housings and the rack
static const double ARM_UPPER = 12 * LB, ARM_LOWER = 36 * LB, UPRIGHT = 43 * LB, WHEEL = 72 * LB, BELT = 80 * LB;
static const double CORNER = ARM_UPPER + ARM_LOWER + UPRIGHT + WHEEL + BELT;
static const double MASS   = SPRUNG + 4 * CORNER;
static const double WHEEL_SPIN = ( 2000 + 13444 ) * LBIN2;           // about its axis, with the tire
static const double BELT_SPIN  = 13444 * LBIN2;
static const double WHEEL_TILT = ( 1450 + 7800 ) * LBIN2;            // across it
static const double CRANK  = 1.1;
static const double AXLE_RATIO = 2.73, HUB_RATIO = 1.92;
static const double GEARS[3] = { 2.48, 1.48, 1.00 };
static const double RPM    = PI / 30;
static const Vec    RACK_CG        = { -47.635 * INCH, 0, 32.905 * INCH };
static const Vec    REPORT_CG      = { -123.170 * INCH, -0.585 * INCH, 63.064 * INCH };         // the sprung mass, without the rack
static const Vec    SPRUNG_CG      = ( 1.0 / 7772 ) * ( 7747 * REPORT_CG + 25 * RACK_CG );
static const Vec    SPRUNG_INERTIA = { 13320 * LBF * INCH, 52680 * LBF * INCH, 56280 * LBF * INCH };    // the report's
static const Vec    NOSE = { -39.37 * INCH, 0, 38.96 * INCH };

// Its tires, whose profile is a measured one.
static const double treadY[11]    = { -6.25 * INCH, -5.75 * INCH, -4.75 * INCH, -3.50 * INCH, -2.00 * INCH, 0,
                                      2.00 * INCH, 3.50 * INCH, 4.75 * INCH, 5.75 * INCH, 6.25 * INCH };
static const double treadDrop[11] = { 1.50 * INCH, 1.48 * INCH, 1.26 * INCH, 0.90 * INCH, 0.55 * INCH, 0,
                                      0.55 * INCH, 0.90 * INCH, 1.26 * INCH, 1.48 * INCH, 1.50 * INCH };
static const double MU = 0.80;
static const Tire   tires[2] = {
    { 20 * LBF / ( INCH * INCH ), 18.15 * INCH, 12.5 * INCH, { 42 * LBF / ( INCH * INCH * INCH ), 50 * LBF / ( INCH * INCH * INCH ) }, MU, 11, treadY, treadDrop },
    { 30 * LBF / ( INCH * INCH ), 18.15 * INCH, 12.5 * INCH, { 42 * LBF / ( INCH * INCH * INCH ), 50 * LBF / ( INCH * INCH * INCH ) }, MU, 11, treadY, treadDrop } };
static const double WALL_SIDE = 900 * LBF / INCH, WALL_UP = 6300 * LBF / INCH, WALL_TURN = 600000 * LBF * INCH, WALL_DAMP = 2500 * LBF * INCH;
static const char  *sides[4] = { "lf", "rf", "lr", "rr" };

static double Curve_at( const double *x, const double *y, int count, double at )
{
    if ( at <= x[0] ) return y[0];
    for ( int i = 1 ; i < count ; i++ )
    {
        if ( at <= x[i] ) return y[i - 1] + ( y[i] - y[i - 1] ) * ( at - x[i - 1] ) / ( x[i] - x[i - 1] );
    }
    return y[count - 1];
}

static double Engine_torque( double throttle, double speed )
{
    static const double rpm[9]    = { 0, 800, 1000, 1300, 1600, 2000, 2300, 2500, 2700 };
    static const double closed[9] = { 0, -46, -50, -56, -62, -70, -76, -80, -84 };
    static const double open[9]   = { 309, 336, 529, 690, 731, 658, 552, 478, -484 };
    double t = fmin( fmax( throttle, 0 ), 1 );
    return ( 1 - t ) * Curve_at( rpm, closed, 9, speed / RPM ) + t * Curve_at( rpm, open, 9, speed / RPM );
}

// D227's law: what the converter takes from the engine, and gives to the turbine.
static void Converter_torques( double pump, double turbine, double *taken, double *given )
{
    static const double at[4]      = { 0, 0.5, 0.75, 0.9 }, factor[4] = { 15, 15, 16, 18 };
    static const double ratioAt[5] = { 0, 0.25, 0.5, 0.75, 1 }, ratio[5] = { 2, 1.8, 1.5, 1.15, 1 };
    bool   coasts = turbine > pump;
    double fast   = coasts ? turbine : pump, s = fast > 0 ? ( coasts ? pump : turbine ) / fast : 0;
    double k      = Curve_at( at, factor, 4, s );
    double c      = s > at[3] ? ( 1 - s ) / ( 1 - at[3] ) / ( factor[3] * factor[3] ) : 1 / ( k * k );
    double torque = fast > 0 ? c * fast * fast : 0;
    *taken = coasts ? -torque : torque;
    *given = coasts ? -torque : torque * Curve_at( ratioAt, ratio, 5, s );
}

//////////////////////////////////////////////////////////////////////////////
// The vehicle at one row of the CSV
//////////////////////////////////////////////////////////////////////////////

// A left corner's points, moved as the lower arm turns, with all that hangs on them.
struct Linkage
{
    Pose   pose;
    Vec    upper, lower, upright;            // the cgs of the arms, and of the upright with its hub
    Vec    mark[3];                          // three directions fixed in the upright
    double spring, shock;                    // m, their lengths
};

static Linkage Linkage_solve( const Corner &c, double arm, double rack )
{
    Linkage l;
    l.pose = Corner_solve( c, arm, rack );
    l.lower   = turn( c.hang[0], c.lowerFront, unit( c.lowerRear - c.lowerFront ), arm );
    l.upper   = turn( c.hang[1], c.upperFront, unit( c.upperRear - c.upperFront ), l.pose.upperAngle );
    l.upright = l.pose.hub;
    l.spring  = length( l.pose.seat - c.top );
    l.shock   = length( turn( c.hang[2], c.lowerFront, unit( c.lowerRear - c.lowerFront ), arm ) - c.hang[3] );

    // an orthogonal triad from the ball joints' line and the hub
    l.mark[0] = unit( l.pose.upper - l.pose.lower );
    l.mark[1] = unit( cross( l.mark[0], l.pose.hub - l.pose.lower ) );
    l.mark[2] = cross( l.mark[0], l.mark[1] );
    return l;
}

static Vec mirror( Vec v )      { return { v.x, -v.y, v.z }; }
static Vec mirrorAxial( Vec v ) { return { -v.x, v.y, -v.z }; }

struct Wheel
{
    Corner  corner;                          // of the left side
    bool    right;
    double  arm, rack;                       // in the left side's sense
    Linkage linkage;                         // on the left, in the chassis's axes
    Vec     hub, spindle;                    // measured; the spindle points to the left
    Vec     contact, force, moment;          // the ground's, on the tire
    double  fx, fy, fz, mz, heading;
    double  spin, halfShaft;                 // rad/s
};

struct State
{
    double time;
    Vec    x, y, z, at;                      // the chassis's axes, and where its design origin is
    Wheel  wheels[4];
    Vec    cg;                               // of the whole vehicle, from the linkages
    Vec    sprungCg;
};

static Vec State_place( const State &s, Vec p )    { return s.at + p.x * s.x + p.y * s.y + p.z * s.z; }
static Vec State_toWorld( const State &s, Vec v )  { return v.x * s.x + v.y * s.y + v.z * s.z; }
static Vec State_toBody( const State &s, Vec v )   { return { dot( v, s.x ), dot( v, s.y ), dot( v, s.z ) }; }

static double Wheel_read( const Table &table, const char *side, const char *name, size_t row )
{
    return Table_column( table, side, name )[row];
}

static State State_at( const Table &table, size_t row )
{
    State s;
    Vec   nose = Table_vec( table, "bChassis.nose", row ), tail = Table_vec( table, "bChassis.tail", row );
    Vec   side = Table_vec( table, "bChassis.side", row );
    s.time = Table_column( table, "", "time" )[row];
    s.x    = unit( nose - tail );
    s.y    = unit( ( side - tail ) - dot( side - tail, s.x ) * s.x );
    s.z    = cross( s.x, s.y );
    s.at   = nose - State_toWorld( s, NOSE );
    s.sprungCg = State_place( s, SPRUNG_CG );
    Vec sum = SPRUNG * s.sprungCg;
    for ( int i = 0 ; i < 4 ; i++ )
    {
        Wheel      &w    = s.wheels[i];
        const char *name = sides[i];
        char        hub[32], tip[32];
        snprintf( hub, sizeof( hub ), "%s_bUpr.hub", name );
        snprintf( tip, sizeof( tip ), "%s_bUpr.tip", name );
        w.right   = i % 2 == 1;
        w.corner  = Corner_of( i < 2 ? frontPoints : rearPoints );
        w.arm     = ( w.right ? -1 : 1 ) * Wheel_read( table, name, "_jLCA.angle.pos", row );
        w.rack    = i < 2 ? ( w.right ? -1 : 1 ) * Table_column( table, "", "jRack.disp.pos" )[row] : 0;
        w.linkage = Linkage_solve( w.corner, w.arm, w.rack );
        w.hub     = Table_vec( table, hub, row );
        w.spindle = unit( Table_vec( table, tip, row ) - w.hub );
        Vec up  = { 0, 0, 1 };
        Vec fwd = unit( cross( w.spindle, up ) ), left = cross( up, fwd );
        w.fx = Wheel_read( table, name, "_tire.Fx", row );
        w.fy = Wheel_read( table, name, "_tire.Fy", row );
        w.fz = Wheel_read( table, name, "_tire.Fz", row );
        w.mz = Wheel_read( table, name, "_tire.Mz", row );
        w.heading = atan2( fwd.y, fwd.x );
        w.force   = w.fx * fwd + w.fy * left + w.fz * up;
        w.moment  = Wheel_read( table, name, "_tire.Mx", row ) * fwd + Wheel_read( table, name, "_tire.My", row ) * left + w.mz * up;
        w.contact = w.hub - Wheel_read( table, name, "_tire.loaded_radius", row ) * cross( fwd, w.spindle );
        w.spin      = Wheel_read( table, name, "_hub.output.speed", row );
        w.halfShaft = Wheel_read( table, name, "_hub.input.speed", row );
        auto place = [&]( Vec p ) { return State_place( s, w.right ? mirror( p ) : p ); };
        sum = sum + ARM_UPPER * place( w.linkage.upper ) + ARM_LOWER * place( w.linkage.lower ) + UPRIGHT * place( w.linkage.upright ) + ( WHEEL + BELT ) * w.hub;
    }
    s.cg = ( 1 / MASS ) * sum;
    return s;
}

static size_t rowAt( const Table &table, double time )
{
    const std::vector<double> &t = Table_column( table, "", "time" );
    size_t row = 0;
    while ( row + 1 < t.size() && t[row] < time - 1e-6 ) row++;
    return row;
}

//////////////////////////////////////////////////////////////////////////////
// The layers
//////////////////////////////////////////////////////////////////////////////

// Every wheel is where its linkage puts it on the chassis, at every row.
static void checkLinkages( const Table &table )
{
    double place = 0, axis = 0;
    for ( size_t row = 0 ; row < table.rows ; row++ )
    {
        State s = State_at( table, row );
        for ( const Wheel &w : s.wheels )
        {
            Vec hub = w.linkage.pose.hub, spindle = w.linkage.pose.spindle;
            if ( w.right )
            {
                hub     = mirror( hub );
                spindle = -1 * mirror( spindle );            // the mirrored one points to the right
            }
            place = fmax( place, length( State_place( s, hub ) - w.hub ) );
            axis  = fmax( axis, length( State_toWorld( s, spindle ) - w.spindle ) );
        }
    }
    expectBelow( "wheels off their linkages, m", place, 1e-7 );
    expectBelow( "their axes off, rad", axis, 1e-7 );
}

// The linear and angular momentum about the vehicle's cg, from positions a row apart. The
// crank isn't in it: it is a rotor with one axis (D223), which passes on the torque that spins
// it, and nothing when its housing turns.
static void State_momentum( const Table &table, size_t row, Vec *linear, Vec *angular )
{
    State  a = State_at( table, row - 1 ), b = State_at( table, row + 1 ), s = State_at( table, row );
    double dt = b.time - a.time;
    Vec    v  = ( 1 / dt ) * ( b.cg - a.cg );
    Vec    dx = ( 1 / dt ) * ( b.x - a.x ), dy = ( 1 / dt ) * ( b.y - a.y ), dz = ( 1 / dt ) * ( b.z - a.z );
    Vec    w  = { dot( dy, s.z ), dot( dz, s.x ), dot( dx, s.y ) };              // about the chassis's axes
    *linear   = MASS * v;
    *angular  = State_toWorld( s, { SPRUNG_INERTIA.x * w.x, SPRUNG_INERTIA.y * w.y, SPRUNG_INERTIA.z * w.z } );
    *angular  = *angular + SPRUNG * cross( s.sprungCg - s.cg, ( 1 / dt ) * ( b.sprungCg - a.sprungCg ) - v );
    for ( int i = 0 ; i < 4 ; i++ )
    {
        const Wheel &wheel = s.wheels[i];
        Vec about = ( 1 / dt ) * cross( wheel.spindle, b.wheels[i].spindle - a.wheels[i].spindle );
        *angular  = *angular + CORNER * cross( wheel.hub - s.cg, ( 1 / dt ) * ( b.wheels[i].hub - a.wheels[i].hub ) - v );
        *angular  = *angular + ( WHEEL_SPIN * wheel.spin ) * wheel.spindle + WHEEL_TILT * about;
    }
}

// Between two times, the tires' forces make up the change of momentum. `room` is a part of
// the weight, and of the weight times the cg's height.
static void checkMomentum( const Table &table, double from, double to, double room )
{
    size_t first = rowAt( table, from ), last = rowAt( table, to );
    Vec    p0, h0, p1, h1, force = {}, moment = {};
    State_momentum( table, first, &p0, &h0 );
    State_momentum( table, last, &p1, &h1 );
    double span = 0, height = 0;
    State  a    = State_at( table, first );
    for ( size_t row = first ; row < last ; row++ )
    {
        State  b    = State_at( table, row + 1 );
        double half = ( b.time - a.time ) / 2;
        for ( const State *s : { &a, &b } )
        {
            height += half * ( s->cg.z - GROUND );
            force   = force - ( half * MASS * G ) * Vec{ 0, 0, 1 };
            for ( const Wheel &w : s->wheels )
            {
                force  = force + half * w.force;
                moment = moment + half * ( w.moment + cross( w.contact - s->cg, w.force ) );
            }
        }
        moment = moment - ( CRANK * ( Table_column( table, "", "engine.crank.speed" )[row + 1] - Table_column( table, "", "engine.crank.speed" )[row] ) ) * b.x;
        span += 2 * half;
        a     = b;
    }
    height /= span;
    Vec    rate   = ( 1 / span ) * ( p1 - p0 ), spin = ( 1 / span ) * ( h1 - h0 );
    double weight = MASS * G;
    force  = ( 1 / span ) * force;
    moment = ( 1 / span ) * moment;
    printf( "momentum, from %.2f to %.2f s\n", from, to );
    expect( "force along x, N", force.x, rate.x, room * weight );
    expect( "force along y, N", force.y, rate.y, room * weight );
    expect( "force up, less the weight, N", force.z, rate.z, room * weight );
    expect( "moment about x, N m", moment.x, spin.x, room * weight * height );
    expect( "moment about y, N m", moment.y, spin.y, room * weight * height );
    expect( "moment about z, N m", moment.z, spin.z, room * weight * height );
}

static double Table_speed( const Table &table, const char *name, size_t row ) { return Table_column( table, "", name )[row]; }

// The torque on each half-shaft: the converter's and its lock-up clutch's, through the gears and
// three open differentials. The clutch carries what the engine makes, less what the converter
// takes and what the crank needs to speed up.
static double halfShaft( const Table &table, size_t row )
{
    double taken, given, crank = Table_speed( table, "engine.crank.speed", row );
    int    gear = (int)Table_speed( table, "gearbox.gear", row );
    Converter_torques( crank, Table_speed( table, "converter.turbine.speed", row ), &taken, &given );
    if ( Table_speed( table, "lockupCtl.locked", row ) > 0.5 )
    {
        size_t before = row > 0 ? row - 1 : row, after = row + 1 < table.rows ? row + 1 : row;
        double faster = ( Table_speed( table, "engine.crank.speed", after ) - Table_speed( table, "engine.crank.speed", before ) )
                      / ( Table_speed( table, "time", after ) - Table_speed( table, "time", before ) );
        given += Engine_torque( Table_speed( table, "throttle_cmd", row ), crank ) - taken - CRANK * faster;
    }
    return given * GEARS[ gear - 1 ] * AXLE_RATIO / 4;
}

// How fast `place`, a point that each wheel's linkage carries, speeds up: from where it is a row
// either side.
template <typename F> static Vec Wheel_acceleration( const State around[3], int i, F place )
{
    Vec    p[3];
    double span = ( around[2].time - around[0].time ) / 2;
    for ( int k = 0 ; k < 3 ; k++ )
    {
        const Wheel &w = around[k].wheels[i];
        Vec          v = place( w.linkage );
        p[k] = State_place( around[k], w.right ? mirror( v ) : v );
    }
    return ( 1 / ( span * span ) ) * ( p[0] + p[2] - 2 * p[1] );
}

// Each spring's force over a stretch, against what its tire's forces ask of it by virtual
// work: move the lower arm a little with the chassis held, and all the work adds to nothing.
static void checkSprings( const Table &table, double from, double to, double room )
{
    size_t first = rowAt( table, from ), last = rowAt( table, to );
    double span = Table_speed( table, "time", last ) - Table_speed( table, "time", first );
    double yaw  = ( Table_speed( table, "yaw", last ) - Table_speed( table, "yaw", first ) ) / span;
    double asked[4] = {}, gives[4] = {}, count = 0;
    State  around[3] = { State_at( table, first - 1 ), State_at( table, first ), State_at( table, first + 1 ) };
    for ( size_t row = first ; row <= last ; row++, count++ )
    {
        const State &s = around[1];
        double drive = halfShaft( table, row );
        for ( int i = 0 ; i < 4 ; i++ )
        {
            const Wheel &w    = s.wheels[i];
            const double step = 1e-5;
            Linkage      a    = Linkage_solve( w.corner, w.arm - step, w.rack ), b = Linkage_solve( w.corner, w.arm + step, w.rack );
            auto         left = [&]( Vec v ) { Vec body = State_toBody( s, v ); return w.right ? mirror( body ) : body; };
            Vec force  = left( w.force ), arm = left( w.contact - w.hub );
            Vec moment = State_toBody( s, w.moment - ( WHEEL_SPIN * w.spin * yaw ) * cross( { 0, 0, 1 }, w.spindle ) );    // less what turns the wheel's spin
            if ( w.right ) moment = mirrorAxial( moment );
            Vec weight = { 0, 0, -G };
            Vec hubPull   = left( weight - Wheel_acceleration( around, i, []( const Linkage &l ) { return l.pose.hub; } ) );
            Vec lowerPull = left( weight - Wheel_acceleration( around, i, []( const Linkage &l ) { return l.lower; } ) );
            Vec upperPull = left( weight - Wheel_acceleration( around, i, []( const Linkage &l ) { return l.upper; } ) );
            Vec turned = {};
            for ( int k = 0 ; k < 3 ; k++ ) turned = turned + 0.5 * cross( w.linkage.mark[k], b.mark[k] - a.mark[k] );
            Vec    hub    = b.pose.hub - a.pose.hub;
            double faster = 0;                                                    // the wheel's angular acceleration
            if ( row > first && row < last )
            {
                faster = ( Wheel_read( table, sides[i], "_hub.output.speed", row + 1 ) - Wheel_read( table, sides[i], "_hub.output.speed", row - 1 ) )
                       / ( Table_speed( table, "time", row + 1 ) - Table_speed( table, "time", row - 1 ) );
            }
            double work = dot( force, hub + cross( turned, arm ) ) + dot( moment, turned )
                        + ( drive - WHEEL_SPIN * faster ) * dot( turned, w.linkage.pose.spindle )
                        + ( UPRIGHT + WHEEL + BELT ) * dot( hubPull, hub )
                        + ARM_LOWER * dot( lowerPull, b.lower - a.lower ) + ARM_UPPER * dot( upperPull, b.upper - a.upper );
            double longer = b.spring - a.spring;
            double speed  = ( w.right ? -1 : 1 ) * Wheel_read( table, sides[i], "_jLCA.angle.vel", row ) * longer / ( 2 * step );
            asked[i] += -work / longer;
            // the shock pulls along its own line, whose length changes by its own amount
            double shock  = ( b.shock - a.shock ) / longer;
            double coil   = ( i < 2 ? 954 : 2108 ) * LBF / INCH, damping = ( i < 2 ? 99.9 : 141.5 ) * LBF / INCH;
            gives[i] += coil * ( ( i < 2 ? 13.36 : 15.03 ) * INCH - w.linkage.spring ) - damping * shock * shock * speed;
        }
        around[0] = around[1];
        around[1] = around[2];
        if ( row + 2 < table.rows ) around[2] = State_at( table, row + 2 );
    }
    printf( "springs, from %.2f to %.2f s\n", from, to );
    for ( int i = 0 ; i < 4 ; i++ )
    {
        char what[48];
        snprintf( what, sizeof( what ), "%s spring and damper, N", sides[i] );
        expect( what, gives[i] / count, asked[i] / count, room * asked[i] / count );
    }
}

// The spins agree through each gearbox and differential, whose spins are all relative to its
// own housing. A shaft between two housings isn't as exact: they turn a little against each other.
static void checkGears( const Table &table, double from, double to )
{
    double inside = 0, between = 0;
    auto   worst  = []( double *most, double difference ) { *most = fmax( *most, fabs( difference ) ); };
    for ( size_t row = rowAt( table, from ) ; row <= rowAt( table, to ) ; row++ )
    {
        auto   read = [&]( const char *name ) { return Table_column( table, "", name )[row]; };
        double out  = read( "gearbox.output.speed" ), front = read( "transfer.left.speed" ), rear = read( "transfer.right.speed" );
        worst( &inside, read( "converter.turbine.speed" ) - GEARS[ (int)read( "gearbox.gear" ) - 1 ] * out );      // welded together
        worst( &inside, front + rear - 2 * out );
        worst( &inside, read( "diffFront.input.speed" ) - AXLE_RATIO * ( read( "diffFront.left.speed" ) + read( "diffFront.right.speed" ) ) / 2 );
        worst( &inside, read( "diffRear.input.speed" ) - AXLE_RATIO * ( read( "diffRear.left.speed" ) + read( "diffRear.right.speed" ) ) / 2 );
        worst( &between, front - read( "diffFront.input.speed" ) );
        worst( &between, rear - read( "diffRear.input.speed" ) );
        static const char *axle[4] = { "diffFront.left.speed", "diffFront.right.speed", "diffRear.left.speed", "diffRear.right.speed" };
        for ( int i = 0 ; i < 4 ; i++ )
        {
            double half = Wheel_read( table, sides[i], "_hub.input.speed", row );
            worst( &inside, half - HUB_RATIO * Wheel_read( table, sides[i], "_hub.output.speed", row ) );
            worst( &between, half - read( axle[i] ) );
        }
    }
    expectBelow( "spins off the ratios, rad/s", inside, 1e-3 );            // a gear is a clutch that sticks, not a rigid tie
    expectBelow( "off along the shafts, rad/s", between, 0.5 );
}

// The engine's map and the converter's law, against how the crank and the wheels speed up.
static void checkTorques( const Table &table, double from, double to, double room, double wheelRoom )
{
    size_t first = rowAt( table, from ), last = rowAt( table, to );
    double crank = 0, wheels = 0, asked = 0, burnt = 0, span = 0;
    for ( size_t row = first ; row < last ; row++ )
    {
        double half = ( Table_speed( table, "time", row + 1 ) - Table_speed( table, "time", row ) ) / 2;
        for ( size_t r : { row, row + 1 } )
        {
            double pump = Table_speed( table, "engine.crank.speed", r ), taken, given;
            double burn = Engine_torque( Table_speed( table, "throttle_cmd", r ), pump );
            Converter_torques( pump, Table_speed( table, "converter.turbine.speed", r ), &taken, &given );
            crank  += half * ( burn - taken );
            burnt  += half * burn;
            wheels += half * 4 * halfShaft( table, r ) * HUB_RATIO;
            State s = State_at( table, r );
            for ( const Wheel &w : s.wheels ) asked -= half * dot( w.moment + cross( w.contact - w.hub, w.force ), w.spindle );
        }
        span += 2 * half;
    }
    for ( int i = 0 ; i < 4 ; i++ )
    {
        asked += WHEEL_SPIN * ( Wheel_read( table, sides[i], "_hub.output.speed", last ) - Wheel_read( table, sides[i], "_hub.output.speed", first ) );
    }
    double faster = CRANK * ( Table_speed( table, "engine.crank.speed", last ) - Table_speed( table, "engine.crank.speed", first ) );
    printf( "torques, from %.2f to %.2f s\n", from, to );
    expect( "on the crank, N m", crank / span, faster / span, room * fabs( burnt / span ) );
    expect( "on the wheels, N m", wheels / span, asked / span, wheelRoom * fabs( asked / span ) );
}

static int checkDrive( const Table &table )
{
    size_t last = table.rows - 1;
    double gear = 0;
    for ( double g : Table_column( table, "", "gearbox.gear" ) ) gear = fmax( gear, g );
    expectAbove( "the highest gear", gear, 2 );
    expectAbove( "it goes at, m/s", Table_speed( table, "speed", last ), 5 );
    expectAbove( "it has turned left by, rad", Table_speed( table, "yaw", last ), 0.1 );
    expectDrift( table );
    return allGood ? 0 : 1;
}

static int checkRest( const Table &table )
{
    size_t last   = table.rows - 1;
    State  s      = State_at( table, last );
    double weight = MASS * G, rear = rearPoints[10][0] * INCH, base = frontPoints[10][0] * INCH - rear, track = 2 * frontPoints[10][1] * INCH;

    // The masses' places say how the axles share the weight, and how the two sides do. The high
    // cg leans over a little as the chassis rolls.
    double front = SPRUNG * ( SPRUNG_CG.x - rear ), left = SPRUNG * ( s.sprungCg.y + track / 2 );
    for ( int i = 0 ; i < 2 ; i++ )
    {
        const double ( *p )[3] = i == 0 ? frontPoints : rearPoints;
        front += 2 * ( ARM_LOWER * ( p[11][0] * INCH - rear ) + ARM_UPPER * ( p[12][0] * INCH - rear ) + ( UPRIGHT + WHEEL + BELT ) * ( p[10][0] * INCH - rear ) );
        left  += CORNER * track;                             // the right side's, over half the track, and the left's
    }
    printf( "at rest: %.0f N, the sprung mass's cg at %.3f in\n", weight, s.sprungCg.z / INCH );
    expect( "the front tires carry, N", s.wheels[0].fz + s.wheels[1].fz, front / base * G, 3e-3 * weight );
    expect( "the left tires carry, N", s.wheels[0].fz + s.wheels[2].fz, left / track * G, 3e-3 * weight );
    for ( int i = 0 ; i < 4 ; i++ )
    {
        const Wheel &w = s.wheels[i];
        char what[48];
        snprintf( what, sizeof( what ), "%s wheel's height, m", sides[i] );
        expect( what, w.hub.z - GROUND, Tire_heightUnder( tires[ i / 2 ], w.fz, asin( w.spindle.z ) ) - ( w.fz - BELT * G ) / WALL_UP, 1e-4 );
    }
    checkLinkages( table );
    checkMomentum( table, 3.4, 3.8, 5e-4 );
    checkSprings( table, 3.4, 3.8, 1e-3 );
    expectDrift( table );
    return allGood ? 0 : 1;
}

static int checkLaunch( const Table &table )
{
    // the first shift, at the first tick past 2200 rpm
    size_t row = 1;
    while ( row < table.rows && Table_speed( table, "gearbox.gear", row ) < 1.5 ) row++;
    if ( row == table.rows )
    {
        printf( "  it never shifts  <-- WRONG\n" );
        return 1;
    }
    double tick = Table_speed( table, "time", row - 1 );         // a row holds what came before its tick
    printf( "it shifts at %.2f s\n", tick );
    expect( "off a 50 ms tick, s", tick - 0.05 * floor( tick / 0.05 + 0.5 ), 0, 1e-6 );
    double before = Table_speed( table, "converter.turbine.speed", rowAt( table, tick - 0.05 ) ) / RPM;
    double then   = Table_speed( table, "converter.turbine.speed", row - 1 ) / RPM;
    expectBelow( "turbine a tick earlier, rpm", before, 2200 );
    expectAbove( "turbine at the tick, rpm", then, 2200 );

    double end = Table_speed( table, "time", table.rows - 2 );
    checkLinkages( table );
    checkGears( table, 0.1, tick - 0.02 );
    // First the engine runs up through its whole map. The wheels' spins are recorded against
    // their uprights, which pitch as the vehicle squats, so over so short a time they're less exact.
    checkTorques( table, 0.35, 0.8, 1e-3, 4e-3 );
    checkTorques( table, 0.8, tick - 0.05, 1e-3, 1e-3 );
    checkMomentum( table, 0.8, tick - 0.05, 2e-3 );
    checkSprings( table, 1.0, tick - 0.05, 2e-3 );
    checkMomentum( table, tick - 0.05, end, 2e-3 );              // through the shift
    expectDrift( table );
    return allGood ? 0 : 1;
}

static double Table_middle( const Table &table, double from, double to )
{
    double sum = 0, count = 0;
    for ( size_t row = rowAt( table, from ) ; row < rowAt( table, to ) ; row++, count++ ) sum += State_at( table, row ).cg.x;
    return sum / count;
}

static int checkBrake( const Table &table )
{
    size_t first = 0, stop, last = table.rows - 1;
    while ( first < last && Table_speed( table, "brake", first ) > 0.5 ) first++;       // it starts on its brakes
    while ( first < last && Table_speed( table, "brake", first ) < 0.5 ) first++;
    stop = first + 1;
    while ( stop < last && Table_speed( table, "speed", stop ) > 0.5 ) stop++;
    double from = Table_speed( table, "time", first ) + 0.2, to = Table_speed( table, "time", stop );
    printf( "it brakes at %.2f s, from %.2f m/s, and has all but stopped at %.2f s\n", from - 0.2, Table_speed( table, "speed", first ), to );

    // A wheel that still turns takes the brake's whole capacity. One that is locked slides on
    // every bristle, and gets all the friction there is. Each front wheel does one, then the other.
    for ( int i = 0 ; i < 4 ; i++ )
    {
        double torque = 0, turns = 0, worst = 0, slides = 0;
        for ( size_t row = rowAt( table, from ) ; row < stop ; row++ )
        {
            auto spin = [&]( size_t at ) { return Wheel_read( table, sides[i], "_hub.output.speed", at ); };
            State        s = State_at( table, row );
            const Wheel &w = s.wheels[i];
            if ( spin( row - 1 ) > 1 && spin( row + 1 ) > 1 )
            {
                double slower = -( spin( row + 1 ) - spin( row - 1 ) ) / ( Table_speed( table, "time", row + 1 ) - Table_speed( table, "time", row - 1 ) );
                torque += dot( w.moment + cross( w.contact - w.hub, w.force ), w.spindle ) + halfShaft( table, row ) * HUB_RATIO + WHEEL_SPIN * slower;
                turns++;
            }
            else if ( fabs( spin( row - 5 ) ) < 0.1 && fabs( spin( row + 1 ) ) < 0.1 )
            {
                worst = fmax( worst, fabs( sqrt( w.fx * w.fx + w.fy * w.fy ) / w.fz - MU ) );
                slides++;
            }
        }
        char what[48];
        if ( turns > 10 )
        {
            snprintf( what, sizeof( what ), "%s brake's torque, N m", sides[i] );
            expect( what, torque / turns, 35400 * LBF * INCH, 0.01 * 35400 * LBF * INCH );
        }
        if ( i > 1 ) expectAbove( "rows in which it is locked", slides, 50 );
        else         expectAbove( "rows in which it turns", turns, 50 );
        snprintf( what, sizeof( what ), "%s locked, friction off by", sides[i] );
        if ( slides > 0 ) expectBelow( what, worst, 2e-3 );
    }
    checkLinkages( table );
    checkMomentum( table, from, to, 2e-3 );

    // while the nose dives, the dampers carry a good part of the load
    checkSprings( table, from - 0.17, from - 0.05, 5e-3 );

    // then it rocks on its tires, about one place
    const double rock = 0.97;                                    // s, that one takes
    double       end  = Table_speed( table, "time", last - 1 );
    checkMomentum( table, end - rock, end, 2e-3 );
    expectBelow( "it creeps, m in a rock", fabs( Table_middle( table, end - rock, end ) - Table_middle( table, end - 2 * rock, end - rock ) ), 1e-3 );
    expectDrift( table );
    return allGood ? 0 : 1;
}

static int checkTurn( const Table &table )
{
    // the body still rolls a little about its lean, once in 1.6 s, so all of this is a mean over one roll
    double end   = Table_speed( table, "time", table.rows - 2 ), from = end - 1.6;
    size_t first = rowAt( table, from ), last = rowAt( table, end );
    double span  = Table_speed( table, "time", last ) - Table_speed( table, "time", first );
    double yaw   = ( Table_speed( table, "yaw", last ) - Table_speed( table, "yaw", first ) ) / span;
    State  s = State_at( table, last ), a = State_at( table, last - 1 ), b = State_at( table, last + 1 );
    Vec    v = ( 1 / ( b.time - a.time ) ) * ( b.cg - a.cg );
    double speed = sqrt( v.x * v.x + v.y * v.y );
    printf( "it turns at %.3f m/s and %.4f rad/s, on a radius of %.2f m\n", speed, yaw, speed / yaw );
    expect( "speed held, m/s", Table_speed( table, "speed", last ), 5, 0.02 );

    // across the way it goes, mass x speed x yaw rate; and nose to tail, in the inverse of the distances
    Vec    across = { -v.y / speed, v.x / speed, 0 };
    double pull = 0, front = 0, rear = 0, ahead = 0, behind = 0;
    for ( int i = 0 ; i < 4 ; i++ )
    {
        const Wheel &w = s.wheels[i];
        pull += dot( w.force, across );
        ( i < 2 ? front : rear ) += dot( w.force, s.y );
        if ( i < 2 ) ahead  += dot( w.contact - s.cg, s.x ) / 2;
        else         behind -= dot( w.contact - s.cg, s.x ) / 2;
    }
    expect( "force across, N", pull, MASS * speed * yaw, 2e-3 * MASS * speed * yaw );
    printf( "  the front tires carry %.3f of it; by the distances alone it would be %.3f\n", front / ( front + rear ), behind / ( ahead + behind ) );
    checkLinkages( table );
    checkGears( table, from, end );
    checkMomentum( table, from, end, 5e-4 );
    checkSprings( table, from, end, 1e-3 );

    const int samples = 16;
    for ( int i = 0 ; i < 4 ; i++ )
    {
        double fx = 0, fy = 0, fz = 0, ranX = 0, ranY = 0, ranZ = 0;
        for ( int k = 0 ; k < samples ; k++ )
        {
            size_t       row  = first + ( last - first ) * k / samples + 1;
            State        now  = State_at( table, row ), before = State_at( table, row - 1 ), after = State_at( table, row + 1 );
            const Wheel &w    = now.wheels[i];

            // the belt, moved and tilted against the wheel by the tire's own forces
            double camber = asin( w.spindle.z ), radius = length( w.contact - w.hub );
            Vec    hub    = ( 1 / ( after.time - before.time ) ) * ( after.wheels[i].hub - before.wheels[i].hub );
            double c      = cos( w.heading ), d = sin( w.heading );
            double vx     = c * hub.x + d * hub.y, vy = c * hub.y - d * hub.x;
            double side   = w.fy - BELT * speed * yaw, up = w.fz - BELT * G;
            double out    = ( side * cos( camber ) + up * sin( camber ) ) / WALL_SIDE;           // along the spindle
            double lift   = ( up * cos( camber ) - side * sin( camber ) ) / WALL_UP;             // across it
            // the ground's moment about the belt's center, where the sidewall holds it
            double armY   = ( radius + lift ) * sin( camber ) - out * cos( camber );
            double armZ   = -( radius + lift ) * cos( camber ) - out * sin( camber );
            double roll   = Wheel_read( table, sides[i], "_tire.Mx", row ) + armY * w.fz - armZ * w.fy + BELT_SPIN * w.spin * yaw;
            double tilt   = 0, toe = 0;
            for ( int n = 0 ; n < 20 ; n++ )                 // a tilted belt spins against its wheel, whose damping turns it the other way
            {
                tilt = ( roll + WALL_DAMP * w.spin * toe ) / WALL_TURN;
                toe  = ( w.mz - WALL_DAMP * w.spin * tilt ) / WALL_TURN;
            }
            double height = w.hub.z - GROUND + lift * cos( camber ) + out * sin( camber );
            double aside  = height * tan( camber + tilt ) + out * cos( camber );                 // the patch's center, to the left of the wheel's
            vx -= yaw * aside;
            Forces f = Tire_steady( tires[ i / 2 ], height, camber + tilt, vx + vy * toe, vy - vx * toe, w.spin, yaw );
            fx += f.fx / samples;  ranX += w.fx / samples;
            fy += f.fy / samples;  ranY += w.fy / samples;
            fz += f.fz / samples;  ranZ += w.fz / samples;
            if ( k == samples - 1 )
            {
                printf( "%s tire: slip %.2f deg, camber %.2f deg and %.2f more in the belt\n", sides[i],
                        atan2( vy, vx ) * 180 / PI, camber * 180 / PI, tilt * 180 / PI );
            }
        }
        double grip = MU * ranZ;
        char   what[48];
        snprintf( what, sizeof( what ), "%s Fx, N", sides[i] );
        expect( what, ranX, fx, 4e-3 * grip );
        snprintf( what, sizeof( what ), "%s Fy, N", sides[i] );
        expect( what, ranY, fy, 3e-3 * grip );
        snprintf( what, sizeof( what ), "%s Fz, N", sides[i] );
        expect( what, ranZ, fz, 1e-3 * ranZ );
    }
    expectDrift( table );
    return allGood ? 0 : 1;
}

// One drive at two step sizes. Only what the drive is about: what stays near zero in a
// straight launch, such as the forces sideways, has nothing to be compared with.
static int checkSame( const Table &a, const Table &b, double room )
{
    static const char *names[] = { "speed", "engine.crank.speed", "converter.turbine.speed", "bChassis.cg.pos.x", "bChassis.cg.pos.z",
                                   "lf_jLCA.angle.pos", "rf_jLCA.angle.pos", "lr_jLCA.angle.pos", "rr_jLCA.angle.pos",
                                   "lf_tire.Fx", "rf_tire.Fx", "lr_tire.Fx", "rr_tire.Fx", "lf_tire.Fz", "rf_tire.Fz", "lr_tire.Fz", "rr_tire.Fz" };
    size_t rows = a.rows < b.rows ? a.rows : b.rows;
    printf( "over %zu rows, each by its largest value\n", rows );
    // The brakes let go all at once at 0.3 s, while the vehicle still settles. For 0.1 s after
    // it, how finely each run cuts that jump shows: there the difference halves with the step.
    const double jump = 0.305, over = 0.4, more = 4;
    for ( const char *name : names )
    {
        const std::vector<double> &p = Table_column( a, "", name ), &q = Table_column( b, "", name );
        double off = 0, offAfter = 0, most = 0;
        for ( size_t row = rowAt( a, 0.15 ) ; row < rows ; row++ )       // once the belts have settled on their sidewalls
        {
            double time = Table_speed( a, "time", row );
            double &worst = time > jump && time < over ? offAfter : off;
            worst = fmax( worst, fabs( p[row] - q[row] ) );
            most  = fmax( most, fabs( p[row] ) );
        }
        char what[64];
        snprintf( what, sizeof( what ), "%s, at the jump", name );
        expectBelow( name, off / most, room );
        expectBelow( what, offAfter / most, more * room );
    }
    return allGood ? 0 : 1;
}

// All that doesn't depend on the kind of tire: M18 runs this vehicle on another (U38).
static int checkAny( const Table &table, double from, double to )
{
    checkLinkages( table );
    checkGears( table, from, to );
    checkMomentum( table, from, to, 2e-3 );
    checkSprings( table, from, to, 5e-3 );
    expectDrift( table );
    return allGood ? 0 : 1;
}

int main( int argc, char **argv )
{
    Table table, other;
    int   status = 2;
    bool  same   = argc == 5 && strcmp( argv[1], "--same" ) == 0;
    bool  any    = argc == 5 && strcmp( argv[1], "--any" ) == 0;
    if ( argc != 3 && !same && !any )
    {
        fprintf( stderr, "usage: m12_check [--corner | --drive | --rest | --launch | --brake | --turn] run.csv\n"
                         "       m12_check --same a.csv b.csv room\n"
                         "       m12_check --any run.csv from to\n" );
        return 2;
    }
    if ( !tryReadTable( argv[2], &table ) ) return 2;
    if ( same )
    {
        if ( !tryReadTable( argv[3], &other ) ) return 2;
        status = checkSame( table, other, atof( argv[4] ) );
    }
    else if ( any )                                status = checkAny( table, atof( argv[3] ), atof( argv[4] ) );
    else if ( strcmp( argv[1], "--corner" ) == 0 ) status = checkCorner( table );
    else if ( strcmp( argv[1], "--drive" ) == 0 )  status = checkDrive( table );
    else if ( strcmp( argv[1], "--rest" ) == 0 )   status = checkRest( table );
    else if ( strcmp( argv[1], "--launch" ) == 0 ) status = checkLaunch( table );
    else if ( strcmp( argv[1], "--brake" ) == 0 )  status = checkBrake( table );
    else if ( strcmp( argv[1], "--turn" ) == 0 )   status = checkTurn( table );
    printf( "m12_check: %s\n", status == 0 ? "PASS" : "FAIL" );
    return status;
}
