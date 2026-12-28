// tacom_flat.cpp -- a run of Examples/wheeled/m1037.ombd, settled on the flat, against TACOM report 13337.
//
//     tacom_flat run.csv [finer.csv]
//
// For any back end (Unreal.md U33): it reads only the CSV that ombd_run writes for m1037.ombd with its
// experiment, m1037_sim.ombd, and takes the last row. `finer.csv` is the same run at a smaller step.
//
// The report is J. Aardema, "Failure Analysis of the Lower Rear Ball Joint on the HMMWV", U.S. Army
// TACOM report 13337, August 1988. Its vehicle drives a course at 15 mph. Past the last obstacle the
// ground is flat, and the vehicle has settled when the run ends at 12 s. (Before the first one the
// ground leans, by 1.13 in over 216.) The 43 values here are read off Figs. 5-16 to 5-83 at 11.9 s.
//
// It makes three comparisons, by a statics solution worked out here from the report's points, masses,
// springs and roll bar. That shares nothing with any back end.
//
//   1. The run, with the statics under the loads that the run's own tires report. Close. A back end's
//      mistake shows here.
//   2. The statics under the report's own tire curves, with the report. To a few pixels of its plots.
//      This doesn't use the run at all. It shows that the vehicle here is the report's.
//   3. The run, with the report. Looser: what is left between 1 and 2 is the tire. OMBD's is a tread and a
//      sidewall, and the report's is a table. At under half a degree of slip they push sideways by
//      different amounts, which the springs and the ball joints feel.
//
// Exit status: 0 if everything matches, 1 if not, 2 on bad input.

#include "tacom.h"

#include <initializer_list>

enum { FL, FR, RL, RR, CORNERS };
enum { SPRING, SHOCK, SQUASH, LOAD, SLIP, SIDE, UPPER_TENSION, UPPER_SHEAR, LOWER_TENSION, LOWER_SHEAR, QUANTITIES };
enum { HEIGHT, PITCH, ROLL, BODY, VALUES = BODY + QUANTITIES * CORNERS };

// Every value is in lbf, in or rad. A side force and a slip angle are positive to the right, as the
// report has them. A tension pulls the ball out of its arm.
struct Settled
{
    double value[VALUES];
};

static int at( int quantity, int corner )    { return BODY + quantity * CORNERS + corner; }

//////////////////////////////////////////////////////////////////////////////
// The report's numbers
//////////////////////////////////////////////////////////////////////////////

// Read off the scanned plots by finding the curve between the frame's edges. Where a plot has its zero line
// drawn, the value is measured from that.
struct Reading
{
    int    figure;                           // 5-...
    double value;                            // at 11.9 s
    double pixel;                            // what one pixel of the scan is worth
    double moved;                            // since 11.0 s: the report's vehicle isn't quite at rest
};

static const Reading report[VALUES] =
{
    { 16, 63.646, 0.0131, 0.033 },                  // 64.646, less the 1.00 in by which the ground there is higher
    { 19, 0.01157, 0.00026, 0.00026 }, { 22, 0.00368, 0.000066, 0.0001 },
    { 28, 2886.1, 2.4, 18.9 }, { 29, 2957.4, 2.6, 21.0 }, { 30, 5720.4, 6.6, 0 }, { 31, 5908.0, 6.6, 6.6 },             // springs
    { 32, 14.997, 0.0026, 0.0197 }, { 33, 14.914, 0.0032, 0.0221 }, { 34, 14.623, 0.0032, 0.0016 }, { 35, 14.535, 0.0032, 0.0032 }, // shocks
    { 48, 1.460, 0.0034, 0.0034 }, { 49, 1.498, 0.0037, 0.0037 }, { 50, 2.198, 0.0042, 0.0021 }, { 51, 2.243, 0.0047, 0.0047 },     // tires
    { 56, 1549, 6.6, 0 }, { 57, 1631, 10.5, 10.5 }, { 58, 2673, 17.1, 0 }, { 59, 2784, 21.0, 21.0 },
    { 60, 0.00853, 0.00021, 0.0001 }, { 61, -0.00827, 0.00017, 0.00035 }, { 62, -0.00488, 0.00017, 0.00008 }, { 63, 0.00488, 0.00016, 0.00007 },
    { 64, 126.4, 1.6, 4.0 }, { 65, -126.7, 1.6, 3.9 }, { 66, -85.4, 1.6, 0.8 }, { 67, 86.6, 1.6, 0.8 },
    { 68, -179.9, 1.2, 0.6 }, { 70, -179.2, 1.05, 0.5 }, { 72, -305.8, 0.66, 0.3 }, { 74, -298.4, 1.2, 0.6 },           // upper ball joints
    { 69, 365.4, 2.4, 2.4 }, { 71, 392.1, 4.2, 0 }, { 73, 986.2, 7.9, 11.8 }, { 75, 1012.1, 10.5, 5.2 },
    { 76, 1243.4, 4.7, 4.7 }, { 78, 1305.3, 10.5, 0 }, { 80, 2147.4, 17.1, 8.6 }, { 82, 2276.7, 21.1, 10.5 },          // lower ones
    { 77, 477.8, 4.2, 6.3 }, { 79, 508.2, 6.6, 9.8 }, { 81, 1604.2, 15.7, 15.7 }, { 83, 1614.2, 15.7, 7.9 },
};

static const char *const sideNames[CORNERS]       = { "lf", "rf", "lr", "rr" };
static const char *const bodyNames[BODY]          = { "chassis cg height, in", "pitch, nose up, rad", "roll, right down, rad" };
static const char *const quantityNames[QUANTITIES] = { "spring, lbf", "shock length, in", "tire squash, in", "tire load, lbf", "slip angle, rad",
                                                      "side force, lbf", "upper tension, lbf", "upper shear, lbf", "lower tension, lbf", "lower shear, lbf" };

// What the statics may miss a plot by: these pixels, and what the curve moved in its last 0.9 s. Two kinds get
// more. The report's four tire loads add up to 107 lbf less than its vehicle weighs, and each gets a quarter
// of that. A ball joint's force follows from the tire's load and side force, and a few pixels of those are
// worth up to these parts of it.
static const double PlotRoom  = 5;
static const double JointRoom = 0.04;

// What the run may miss by. The tire sets it.
struct Room
{
    double ofStatics;                        // in the value's own unit
    double ofStep;                           // between the two step sizes
    double ofReport;                         // in parts of the report's value
};

static const Room bodyRooms[BODY] = { { 0.002, 0.001, 0.001 }, { 2e-5, 1e-5, 0.05 }, { 2e-5, 1e-5, 0.07 } };

static const Room rooms[QUANTITIES] =
{
    { 1.5,   0.5,   0.022 },                 // spring
    { 0.002, 0.001, 0.005 },                 // shock
    { 0.002, 0.001, 0.02 },                  // squash
    { 1.0,   0.5,   0.03 },                  // load
    { 5e-5,  5e-5,  0.13 },                  // slip
    { 1.0,   0.5,   0.95 },                  // side force: the rear's is 161 for 85
    { 1.0,   0.5,   0.05 },
    { 2.0,   1.0,   0.09 },
    { 1.5,   1.0,   0.05 },
    { 2.0,   1.0,   0.16 },
};

//////////////////////////////////////////////////////////////////////////////
// The run
//////////////////////////////////////////////////////////////////////////////

// The ground's load on a tire, at the point under the wheel's center in the wheel's plane, in axes
// with x along the wheel's heading, y to the left and z up. lbf and lbf-in.
struct TireLoad
{
    Vec force, moment;
};

struct Run
{
    Settled  settled;
    TireLoad tires[CORNERS];
    Vec      hubs[CORNERS];                  // in, and how far each came in the last 0.1 s
    Vec      ways[CORNERS];
    double   drift;                          // lbf: the most any spring's push moved in the last 0.5 s
    double   speed;                          // in/s
};

static bool tryReadRun( const char *path, Run *run )
{
    enum { TAIL = 6 };
    static char header[32768], lines[TAIL][32768];
    char       *names[MAX_COLUMNS], *fields[TAIL][MAX_COLUMNS];
    FILE       *in = fopen( path, "r" );
    if ( in == NULL || fgets( header, sizeof( header ), in ) == NULL )
    {
        fprintf( stderr, "tacom_flat: can't read %s\n", path );
        return false;
    }
    int columns = CSV_split( header, names ), rows = 0;
    while ( fgets( lines[rows % TAIL], sizeof( lines[0] ), in ) != NULL ) rows++;
    fclose( in );
    if ( rows <= TAIL )
    {
        fprintf( stderr, "tacom_flat: %s has too few rows\n", path );
        return false;
    }
    int  last = ( rows - 1 ) % TAIL, before = ( rows - 2 ) % TAIL, first = rows % TAIL;     // at 0.1 s a row
    bool found = true;
    for ( int row : { last, before, first } ) found = CSV_split( lines[row], fields[row] ) == columns && found;

    auto read = [&]( int row, const char *side, const char *name, double unit )
    {
        char whole[64];
        snprintf( whole, sizeof( whole ), "%s%s", side, name );
        int c = CSV_find( names, columns, whole );
        if ( c < 0 ) fprintf( stderr, "tacom_flat: %s has no %s column\n", path, whole );
        if ( c < 0 || !found )
        {
            found = false;
            return 0.0;
        }
        return atof( fields[row][c] ) / unit;
    };

    double *v = run->settled.value;
    double  time = read( last, "", "time", 1 );
    if ( found && ( fabs( time - 7 ) > 1e-6 || fabs( time - read( first, "", "time", 1 ) - 0.5 ) > 1e-6 ) )
    {
        fprintf( stderr, "tacom_flat: %s doesn't end at 7 s with a row every 0.1 s\n", path );
        return false;
    }
    v[HEIGHT]  = read( last, "", "bChassis.cg.pos.z", Inch );
    v[PITCH]   = read( last, "", "pitch", 1 );
    v[ROLL]    = read( last, "", "roll", 1 );
    run->speed = read( last, "", "speed", Inch );
    run->drift = 0;
    for ( int c = 0 ; c < CORNERS ; c++ )
    {
        const char *side = sideNames[c];
        v[ at( SPRING, c ) ]        = read( last, side, "_spring", PoundForce );
        v[ at( SHOCK, c ) ]         = read( last, side, "_shock_length", Inch );
        v[ at( SQUASH, c ) ]        = read( last, side, "_tire.deflection", Inch );
        v[ at( LOAD, c ) ]          = read( last, side, "_tire.Fz", PoundForce );
        v[ at( SLIP, c ) ]          = read( last, side, "_tire.slip_angle", 1 );
        v[ at( SIDE, c ) ]          = -read( last, side, "_tire.Fy", PoundForce );
        v[ at( UPPER_TENSION, c ) ] = read( last, side, "_upper_tension", PoundForce );
        v[ at( UPPER_SHEAR, c ) ]   = read( last, side, "_upper_shear", PoundForce );
        v[ at( LOWER_TENSION, c ) ] = read( last, side, "_lower_tension", PoundForce );
        v[ at( LOWER_SHEAR, c ) ]   = read( last, side, "_lower_shear", PoundForce );
        run->tires[c].force  = { read( last, side, "_tire.Fx", PoundForce ), read( last, side, "_tire.Fy", PoundForce ), read( last, side, "_tire.Fz", PoundForce ) };
        run->tires[c].moment = { read( last, side, "_tire.Mx", PoundForce * Inch ), read( last, side, "_tire.My", PoundForce * Inch ),
                                 read( last, side, "_tire.Mz", PoundForce * Inch ) };
        run->hubs[c] = { read( last, side, "_bUpr.hub.pos.x", Inch ), read( last, side, "_bUpr.hub.pos.y", Inch ), read( last, side, "_bUpr.hub.pos.z", Inch ) };
        run->ways[c] = run->hubs[c] - Vec{ read( before, side, "_bUpr.hub.pos.x", Inch ), read( before, side, "_bUpr.hub.pos.y", Inch ),
                                           read( before, side, "_bUpr.hub.pos.z", Inch ) };
        double moved = fabs( v[ at( SPRING, c ) ] - read( first, side, "_spring", PoundForce ) );
        if ( !( moved <= run->drift ) ) run->drift = moved;
    }
    return found;
}

//////////////////////////////////////////////////////////////////////////////
// The report's tires
//////////////////////////////////////////////////////////////////////////////

// Load against squash at 20 psi (p. E-26), which its run used at all four wheels.
static double Report_load( double squash )
{
    static const double in[21]  = { 0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2 };
    static const double lbf[21] = { 0, 66.67, 125, 175, 250, 375, 475, 600, 700, 975, 1250, 1500, 1800, 2100, 2425, 2700, 3125, 3350, 3675, 3975, 4300 };
    if ( squash <= 0 ) return 0;
    int i = 0;
    while ( i < 19 && squash > in[i + 1] ) i++;
    return lbf[i] + ( lbf[i + 1] - lbf[i] ) * ( squash - in[i] ) / ( in[i + 1] - in[i] );
}

// Side force against slip angle and load (p. E-29).
static double Report_side( double slip, double load )
{
    static const double rad[6] = { 0, 0.01745, 0.03491, 0.06981, 0.1396, 0.2793 };
    static const double up[6]  = { 0, 500, 800, 1700, 2600, 5000 };
    static const double side[6][6] =
    {
        { 0, 0, 0, 0, 0, 0 }, { 0, 84.5, 157.5, 271, 367.5, 416.5 }, { 0, 139, 254.5, 424.5, 577, 642.5 },
        { 0, 277.5, 511, 880.5, 1215.5, 1378 }, { 0, 313, 578, 1042, 1580, 1958 }, { 0, 224.5, 411, 751, 1397.5, 2447 },
    };
    double s = fmin( fabs( slip ), rad[5] ), f = fmin( load, up[5] );
    int    i = 0, j = 0;
    while ( i < 4 && f > up[i + 1] ) i++;
    while ( j < 4 && s > rad[j + 1] ) j++;
    double u = ( f - up[i] ) / ( up[i + 1] - up[i] ), v = ( s - rad[j] ) / ( rad[j + 1] - rad[j] );
    double force = ( 1 - u ) * ( ( 1 - v ) * side[i][j] + v * side[i][j + 1] ) + u * ( ( 1 - v ) * side[i + 1][j] + v * side[i + 1][j + 1] );
    return slip < 0 ? -force : force;
}

//////////////////////////////////////////////////////////////////////////////
// The vehicle, apart from any engine: inches and pounds; x forward, y left, z up
//////////////////////////////////////////////////////////////////////////////

struct Corner
{
    Vec    upperFront, upperRear, upperOuter;
    Vec    lowerFront, lowerRear, lowerOuter;
    Vec    rodOuter, rodInner;
    Vec    coilLow, coilUp, shockLow, shockUp;
    Vec    hub, upperCenter, lowerCenter;
    double rate, free;                       // the coil's, lbf/in and in
    Vec    spindle;                          // the wheel's axis, to the left
};

static const double Toe = 0.246 * 3.14159265358979323846 / 180;

static const Corner leftFront =
{
    { -39.670, 17.558, 40.400 }, { -48.335, 18.808, 38.470 }, { -39.868, 28.170, 39.254 },
    { -28.990, 12.090, 30.770 }, { -46.570, 12.090, 30.770 }, { -39.180, 30.965, 26.120 },
    { -44.702, 32.327, 30.127 }, { -47.635, 17.655, 32.905 },
    { -33.953, 21.385, 28.935 }, { -33.685, 20.070, 38.545 }, { -33.953, 21.415, 29.259 }, { -33.685, 19.598, 43.492 },
    { -39.370, 35.815, 29.735 }, { -41.935, 23.1765, 39.3445 }, { -37.780, 21.5275, 28.445 },
    954, 13.36, { sin( Toe ), cos( Toe ), 0 },
};

static const Corner leftRear =
{
    { -156.990, 18.195, 39.655 }, { -167.770, 18.195, 39.655 }, { -169.370, 28.170, 39.270 },
    { -161.980, 12.090, 30.770 }, { -179.560, 12.090, 30.770 }, { -169.370, 30.965, 26.120 },
    { -164.066, 32.327, 30.405 }, { -161.980, 16.380, 33.080 },
    { -174.597, 21.385, 28.935 }, { -174.865, 19.747, 40.868 }, { -174.597, 21.415, 29.259 }, { -174.865, 19.598, 43.492 },
    { -169.370, 35.815, 29.735 }, { -165.875, 23.1825, 39.4625 }, { -170.770, 21.5275, 28.445 },
    2108, 15.03, { -sin( Toe ), cos( Toe ), 0 },
};

static const Vec    chassisCenter = { -123.170, -0.585, 63.064 }, steeringCenter = { -51.034, 1.956, 32.593 };
static const double chassisWeight = 7747 * gravityRatio, steeringWeight = 25 * gravityRatio;
static const double upperWeight = 12 * gravityRatio, lowerWeight = 36 * gravityRatio, wheelWeight = 195 * gravityRatio;
static const double Ground = 13.38, Radius = 18.15;      // in
static const double RollBar = 14692, BarSpan = 43.055;   // lbf/rad, in

static Vec mirror( Vec a ) { return { a.x, -a.y, a.z }; }

static Corner Corner_of( int c )
{
    Corner k = c == FL || c == FR ? leftFront : leftRear;
    if ( c == FL || c == RL ) return k;
    for ( Vec *p : { &k.upperFront, &k.upperRear, &k.upperOuter, &k.lowerFront, &k.lowerRear, &k.lowerOuter, &k.rodOuter, &k.rodInner,
                     &k.coilLow, &k.coilUp, &k.shockLow, &k.shockUp, &k.hub, &k.upperCenter, &k.lowerCenter } ) *p = mirror( *p );
    k.spindle.x = -k.spindle.x;              // it still points left
    return k;
}

static Vec about( Vec from, Vec to, double angle, Vec p )    { return from + turn( angle * unit( to - from ), p - from ); }

// Where a corner's parts are, once its lower arm has turned.
struct Linkage
{
    Vec    lower, upper, rodOuter, rodInner, upperFront, upperRear;
    Vec    hub, spindle, forward, top;       // the last three turn with the wheel
    Vec    upperCenter, lowerCenter;
    double coil, shock;                      // lengths
};

// In the chassis's axes. Two lengths close it: between the ball joints, by the upper arm's angle, and the
// rod's, by the wheel's turn about the kingpin.
static Linkage Linkage_solve( const Corner &k, double arm )
{
    Linkage g;
    g.lower = about( k.lowerRear, k.lowerFront, arm, k.lowerOuter );
    auto root = []( auto miss )
    {
        double x = 0;
        for ( int i = 0 ; i < 50 ; i++ )
        {
            double slope = ( miss( x + 1e-6 ) - miss( x - 1e-6 ) ) / 2e-6, step = miss( x ) / slope;
            x -= step;
            if ( fabs( step ) < 1e-15 ) break;
        }
        return x;
    };
    double high = root( [&]( double a ) { return length( about( k.upperRear, k.upperFront, a, k.upperOuter ) - g.lower ) - length( k.upperOuter - k.lowerOuter ); } );
    g.upper = about( k.upperRear, k.upperFront, high, k.upperOuter );

    Vec  before = unit( k.upperOuter - k.lowerOuter ), after = unit( g.upper - g.lower ), across = cross( before, after );
    double lean = asin( length( across ) );
    Vec  tilt   = lean > 1e-14 ? ( lean / length( across ) ) * across : Vec{ 0, 0, 0 };
    auto wheel  = [&]( double steer, Vec v ) { return turn( steer * after, turn( tilt, v ) ); };
    double steer = root( [&]( double a ) { return length( g.lower + wheel( a, k.rodOuter - k.lowerOuter ) - k.rodInner ) - length( k.rodOuter - k.rodInner ); } );

    g.rodOuter    = g.lower + wheel( steer, k.rodOuter - k.lowerOuter );
    g.hub         = g.lower + wheel( steer, k.hub - k.lowerOuter );
    g.spindle     = wheel( steer, k.spindle );
    g.forward     = wheel( steer, cross( k.spindle, { 0, 0, 1 } ) );
    g.top         = cross( g.forward, g.spindle );
    g.rodInner    = k.rodInner;
    g.upperFront  = k.upperFront;
    g.upperRear   = k.upperRear;
    g.upperCenter = about( k.upperRear, k.upperFront, high, k.upperCenter );
    g.lowerCenter = about( k.lowerRear, k.lowerFront, arm, k.lowerCenter );
    g.coil        = length( k.coilUp - about( k.lowerRear, k.lowerFront, arm, k.coilLow ) );
    g.shock       = length( k.shockUp - about( k.lowerRear, k.lowerFront, arm, k.shockLow ) );
    return g;
}

enum { UNKNOWNS = 7 };                       // the chassis's height, roll and pitch, and the four arms' angles

struct Pose
{
    Vec     center, steering, barLeft, barRight;     // the last two in the chassis's axes
    Linkage corners[CORNERS];                // in the world's
    double  roll, pitch;
};

static Pose Pose_make( const double *u )
{
    Pose p;
    Vec  lean = { u[1], u[2], 0 };
    auto place = [&]( Vec v ) { return chassisCenter + Vec{ 0, 0, u[0] } + turn( lean, v - chassisCenter ); };
    p.center   = place( chassisCenter );
    p.steering = place( steeringCenter );
    p.pitch    = asin( turn( lean, { 1, 0, 0 } ).z );
    p.roll     = asin( turn( lean, { 0, 1, 0 } ).z );
    for ( int c = 0 ; c < CORNERS ; c++ )
    {
        Linkage &g = p.corners[c];
        g = Linkage_solve( Corner_of( c ), u[3 + c] );
        if ( c == FL ) p.barLeft = g.lowerCenter;
        if ( c == FR ) p.barRight = g.lowerCenter;
        for ( Vec *v : { &g.lower, &g.upper, &g.rodOuter, &g.rodInner, &g.upperFront, &g.upperRear, &g.hub, &g.upperCenter, &g.lowerCenter } ) *v = place( *v );
        for ( Vec *v : { &g.spindle, &g.forward, &g.top } ) *v = turn( lean, *v );
    }
    return p;
}

static double Linkage_squash( const Linkage &g )    { return Radius - ( g.hub.z - Ground ) / length( { g.spindle.x, g.spindle.y, 0 } ); }

static double Linkage_slip( const Linkage &g )      // to the right of straight ahead
{
    Vec heading = cross( g.spindle, { 0, 0, 1 } );
    return atan2( -heading.y, heading.x );
}

// The ground's load on one wheel, moved to its hub, less the part of the moment that spins it.
static TireLoad Linkage_load( const Linkage &g, const Run *run, int c )
{
    Vec    up = { 0, 0, 1 }, ahead = unit( cross( g.spindle, up ) ), left = cross( up, ahead );
    double squash = Linkage_squash( g );
    Vec    force, moment = { 0, 0, 0 };
    if ( run != NULL )
    {
        // the run's own, with a load that grows as the tire is squashed further than the run's is
        const TireLoad &t = run->tires[c];
        double more = 1500 * ( squash - run->settled.value[ at( SQUASH, c ) ] );
        force  = t.force.x * ahead + t.force.y * left + ( t.force.z + more ) * up;
        moment = t.moment.x * ahead + t.moment.y * left + t.moment.z * up;
    }
    else
    {
        double load = Report_load( squash );
        force = load * up - Report_side( Linkage_slip( g ), load ) * left;
    }
    Vec      contact = ( squash - Radius ) * cross( ahead, g.spindle );
    TireLoad result;
    result.force  = force;
    result.moment = moment + cross( contact, force );
    result.moment = result.moment - dot( result.moment, g.spindle ) * g.spindle;
    return result;
}

// The work that every force does as each unknown changes, per unit of it: zero at rest.
static void unbalance( const double *u, const Run *run, double *work )
{
    Pose     p = Pose_make( u );
    TireLoad loads[CORNERS];
    for ( int c = 0 ; c < CORNERS ; c++ ) loads[c] = Linkage_load( p.corners[c], run, c );
    double lean = ( p.barLeft.z - p.barRight.z ) / BarSpan;
    for ( int i = 0 ; i < UNKNOWNS ; i++ )
    {
        const double h = 1e-5;
        double more[UNKNOWNS], less[UNKNOWNS];
        memcpy( more, u, sizeof( more ) );
        memcpy( less, u, sizeof( less ) );
        more[i] += h;
        less[i] -= h;
        Pose a = Pose_make( more ), b = Pose_make( less );
        double w = -chassisWeight * ( a.center.z - b.center.z ) - steeringWeight * ( a.steering.z - b.steering.z )
                 - RollBar * lean * ( ( a.barLeft.z - a.barRight.z ) - ( b.barLeft.z - b.barRight.z ) );
        for ( int c = 0 ; c < CORNERS ; c++ )
        {
            const Linkage &g = p.corners[c], &ga = a.corners[c], &gb = b.corners[c];
            Corner k = Corner_of( c );
            Vec twist = 0.5 * ( cross( g.forward, ga.forward - gb.forward ) + cross( g.spindle, ga.spindle - gb.spindle ) + cross( g.top, ga.top - gb.top ) );
            w += dot( loads[c].force, ga.hub - gb.hub ) + dot( loads[c].moment, twist ) - wheelWeight * ( ga.hub.z - gb.hub.z );
            w += k.rate * ( k.free - g.coil ) * ( ga.coil - gb.coil );
            w -= upperWeight * ( ga.upperCenter.z - gb.upperCenter.z ) + lowerWeight * ( ga.lowerCenter.z - gb.lowerCenter.z );
        }
        work[i] = w / ( 2 * h );
    }
}

// The loads of a corner's two ball joints and its rod: the wheel's balance, and the upper arm's about its hinge.
static void Linkage_joints( const Linkage &g, const TireLoad &load, double *upperTension, double *upperShear, double *lowerTension, double *lowerShear )
{
    enum { N = 7 };                          // the force on the wheel at the lower and the upper joint, and the rod's tension
    double a[N][N] = {}, b[N];
    Vec    rod   = unit( g.rodInner - g.rodOuter ), hinge = unit( g.upperFront - g.upperRear );
    Vec    axes[3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
    Vec    force = load.force - Vec{ 0, 0, wheelWeight };
    for ( int i = 0 ; i < 3 ; i++ )
    {
        for ( int j = 0 ; j < 3 ; j++ )
        {
            a[i][j]         = i == j;
            a[i][3 + j]     = i == j;
            a[3 + i][j]     = dot( axes[i], cross( g.lower - g.hub, axes[j] ) );
            a[3 + i][3 + j] = dot( axes[i], cross( g.upper - g.hub, axes[j] ) );
        }
        a[i][6]     = dot( axes[i], rod );
        a[3 + i][6] = dot( axes[i], cross( g.rodOuter - g.hub, rod ) );
        b[i]        = -dot( axes[i], force );
        b[3 + i]    = -dot( axes[i], load.moment );
        a[6][3 + i] = dot( hinge, cross( g.upper - g.upperRear, axes[i] ) );
    }
    b[6] = dot( hinge, cross( g.upperCenter - g.upperRear, { 0, 0, -upperWeight } ) );
    solveLinear( N, a[0], b );
    Vec    lower = { b[0], b[1], b[2] }, upper = { b[3], b[4], b[5] }, kingpin = unit( g.upper - g.lower );
    double low   = dot( lower, kingpin ), high = dot( upper, kingpin );
    *lowerTension = -low;
    *lowerShear   = length( lower - low * kingpin );
    *upperTension = high;
    *upperShear   = length( upper - high * kingpin );
}

// The angle, to the left, between the way a wheel of the run went and the way the run's chassis points. The
// statics' vehicle goes straight ahead. The run's drifts a little, as its side forces balance. Its heading is how far
// the lines between its hubs, front to rear, are turned from the statics' ones.
static double Run_drift( const Run &run, const Pose &p, int c )
{
    auto turned = []( Vec lf, Vec rf, Vec lr, Vec rr )
    {
        Vec ahead = lf + rf - lr - rr;
        return atan2( ahead.y, ahead.x );
    };
    double heading = turned( run.hubs[FL], run.hubs[FR], run.hubs[RL], run.hubs[RR] )
                   - turned( p.corners[FL].hub, p.corners[FR].hub, p.corners[RL].hub, p.corners[RR].hub );
    return atan2( run.ways[c].y, run.ways[c].x ) - heading;
}

// Newton's method from the design position. `run` gives the tires' loads, or NULL for the report's tires.
static bool trySettle( const Run *run, Settled *settled )
{
    double u[UNKNOWNS] = {};
    double size = 1;
    for ( int pass = 0 ; pass < 60 && size > 1e-5 ; pass++ )
    {
        double r[UNKNOWNS], slope[UNKNOWNS][UNKNOWNS];
        unbalance( u, run, r );
        for ( int j = 0 ; j < UNKNOWNS ; j++ )
        {
            double keep = u[j], more[UNKNOWNS], less[UNKNOWNS];
            u[j] = keep + 1e-4;
            unbalance( u, run, more );
            u[j] = keep - 1e-4;
            unbalance( u, run, less );
            u[j] = keep;
            for ( int i = 0 ; i < UNKNOWNS ; i++ ) slope[i][j] = ( more[i] - less[i] ) / 2e-4;
        }
        size = 0;
        for ( int i = 0 ; i < UNKNOWNS ; i++ ) size = fmax( size, fabs( r[i] ) );       // lbf and lbf-in
        solveLinear( UNKNOWNS, slope[0], r );
        double largest = 0;
        for ( int i = 1 ; i < UNKNOWNS ; i++ ) largest = fmax( largest, fabs( r[i] ) );
        double part = largest > 0.05 ? 0.05 / largest : 1;
        for ( int i = 0 ; i < UNKNOWNS ; i++ ) u[i] -= part * r[i];
    }
    if ( !( size <= 1e-3 ) )
    {
        fprintf( stderr, "tacom_flat: the statics have no solution\n" );
        return false;
    }
    Pose    p = Pose_make( u );
    double *v = settled->value;
    v[HEIGHT] = p.center.z;
    v[PITCH]  = p.pitch;
    v[ROLL]   = p.roll;
    for ( int c = 0 ; c < CORNERS ; c++ )
    {
        const Linkage &g    = p.corners[c];
        Corner         k    = Corner_of( c );
        TireLoad       load = Linkage_load( g, run, c );
        Vec            left = cross( { 0, 0, 1 }, unit( cross( g.spindle, { 0, 0, 1 } ) ) );
        v[ at( SPRING, c ) ] = k.rate * ( k.free - g.coil );
        v[ at( SHOCK, c ) ]  = g.shock;
        v[ at( SQUASH, c ) ] = Linkage_squash( g );
        v[ at( LOAD, c ) ]   = load.force.z;
        v[ at( SLIP, c ) ]   = Linkage_slip( g ) + ( run != NULL ? Run_drift( *run, p, c ) : 0 );
        v[ at( SIDE, c ) ]   = -dot( load.force, left );
        Linkage_joints( g, load, &v[ at( UPPER_TENSION, c ) ], &v[ at( UPPER_SHEAR, c ) ], &v[ at( LOWER_TENSION, c ) ], &v[ at( LOWER_SHEAR, c ) ] );
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// The comparisons
//////////////////////////////////////////////////////////////////////////////

int main( int argc, char **argv )
{
    if ( argc != 2 && argc != 3 )
    {
        fprintf( stderr, "usage: tacom_flat run.csv [finer.csv]\n" );
        return 2;
    }
    Run     run, finer;
    Settled fromRun, fromReport;
    if ( !tryReadRun( argv[1], &run ) || ( argc == 3 && !tryReadRun( argv[2], &finer ) ) ) return 2;
    if ( !trySettle( &run, &fromRun ) || !trySettle( NULL, &fromReport ) ) return 2;

    printf( "settled on the flat: the run, the statics here under its tires' loads, the report,\n" );
    printf( "and the statics under the report's tires, with its miss in the plot's pixels\n\n" );
    printf( "%-26s %5s | %10s %10s %9s | %10s %8s | %10s %6s\n", "", "Fig.", "run", "statics", "off by", "report", "run off", "statics", "pixels" );
    double shortfall = chassisWeight + steeringWeight + CORNERS * ( upperWeight + lowerWeight + wheelWeight );
    for ( int c = 0 ; c < CORNERS ; c++ ) shortfall -= report[ at( LOAD, c ) ].value;
    int    wrong[4] = {};
    double pixels[VALUES];
    for ( int i = 0 ; i < VALUES ; i++ )
    {
        int         q    = ( i - BODY ) / CORNERS;
        const Room &room = i < BODY ? bodyRooms[i] : rooms[q];
        const Reading &r = report[i];
        double value = run.settled.value[i], apart = value - fromRun.value[i], miss = fromReport.value[i] - r.value;
        double plot  = PlotRoom * r.pixel + r.moved;
        if ( i >= BODY && q == LOAD ) plot += 0.25 * shortfall;
        if ( i >= at( UPPER_TENSION, 0 ) ) plot += JointRoom * fabs( r.value );
        double off   = ( value - r.value ) / fabs( r.value );
        bool   bad[4] =
        {
            !( fabs( apart ) <= room.ofStatics ),                            // true for a NaN
            !( fabs( miss ) <= plot ),
            !( fabs( off ) <= room.ofReport ),
            argc == 3 && !( fabs( value - finer.settled.value[i] ) <= room.ofStep ),
        };
        for ( int k = 0 ; k < 4 ; k++ ) wrong[k] += bad[k];
        pixels[i] = fabs( miss ) / r.pixel;
        char name[40];
        if ( i < BODY ) snprintf( name, sizeof( name ), "%s", bodyNames[i] );
        else snprintf( name, sizeof( name ), "%s %s", sideNames[ ( i - BODY ) % CORNERS ], quantityNames[q] );
        printf( "%-26s  5-%-2d | %10.5g %10.5g %9.2g%s| %10.5g %6.1f %%%s| %10.5g %6.1f%s%s\n", name, r.figure, value, fromRun.value[i], apart, bad[0] ? "<" : " ",
                r.value, 100 * off, bad[2] ? "<" : " ", fromReport.value[i], miss / r.pixel, bad[1] ? "<" : " ", bad[3] ? "  the finer step differs" : "" );
    }
    printf( "\n(<: too far off.)\n" );
    printf( "tacom_flat: half of the report's %d values are within %.1f pixels of the statics under its own tires\n", VALUES, median( pixels, VALUES ) );
    printf( "  the run, against the statics:           %d wrong\n", wrong[0] );
    printf( "  the statics, against the report:        %d wrong\n", wrong[1] );
    printf( "  the run, against the report:            %d wrong\n", wrong[2] );
    if ( argc == 3 ) printf( "  the run, against a finer step:          %d wrong\n", wrong[3] );
    bool still = run.drift <= 0.5, rolls = fabs( run.speed - 264 ) <= 5;
    printf( "  still settling, over the last 0.5 s:    %.2f lbf  at most 0.5%s\n", run.drift, still ? "" : "  <-- WRONG" );
    printf( "  speed:                                  %.1f in/s  within 5 of 264%s\n", run.speed, rolls ? "" : "  <-- WRONG" );
    bool good = wrong[0] + wrong[1] + wrong[2] + wrong[3] == 0 && still && rolls;
    printf( good ? "tacom_flat: the run matches the report\n" : "tacom_flat: FAILED\n" );
    return good ? 0 : 1;
}
