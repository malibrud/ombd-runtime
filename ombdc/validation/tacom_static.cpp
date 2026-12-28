// tacom_static.cpp -- a run of Examples/wheeled/rear_suspension.ombd against TACOM report 13337.
//
//     tacom_static vertical.csv forward.csv rearward.csv outward.csv inward.csv both.csv
//
// For any back end (Unreal.md U32): it reads only the CSV files that ombd_run writes, one for each
// of the report's six load cases, run with rear_suspension_sim.ombd and
//
//     (nothing) | --input forward=0.5 | --input forward=-0.5 | --input outward=0.5 |
//     --input outward=-0.5 | --input forward=0.5 --input outward=0.5
//
// It makes two comparisons.
//
//   - With the report: J. Aardema, "Failure Analysis of the Lower Rear Ball Joint on the HMMWV",
//     U.S. Army TACOM report 13337, August 1988, Figs. 5-92 to 5-97 (printed pages 139 to 144). Its
//     plots have 148 forces written on them. All are here, as printed. Two don't fit the
//     rest of their own curves, and are shown but not judged.
//   - With a statics solution worked out here from the same points, masses and springs. It shares
//     nothing with any back end, and it is far closer than the report's plots allow. So a wrong model
//     and a wrong back end can be told apart: a back end's mistake misses both.
//
// The report's vertical case isn't a test on its own: the shock's stop, whose stiffness the report
// doesn't give, was worked out from it. The other five cases are.
//
// Exit status: 0 if everything matches, 1 if not, 2 on bad input.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double ReportRoom   = 20;       // lbf: the largest miss is 16.5, on numbers up to 19,197
static const double ReportMedian = 1;        // lbf: half the numbers are within 0.4
static const double StaticsRoom  = 0.05;     // lbf
static const double PoundForce   = 4.4482216152605;    // N
static const double Inch         = 0.0254;             // m

enum { LOADS = 8, FORCES = 5 };              // 2,500 to 20,000 lbf by 2,500

enum { LOWER_TENSION, LOWER_SHEAR, UPPER_SHEAR, ROD, UPPER_TENSION };

static const char *const forceNames[FORCES] = { "lower_tension", "lower_shear", "upper_shear", "rod_force", "upper_tension" };

//////////////////////////////////////////////////////////////////////////////
// The report's numbers
//////////////////////////////////////////////////////////////////////////////

// lbf. 0: none is printed. The upper joint's tension is only said to be negligible.
struct Case
{
    const char *name;
    const char *figure;
    double      forward, outward;            // as parts of the vertical load
    double      printed[ROD + 1][LOADS];
};

static const Case cases[6] =
{
    { "vertical alone", "Fig. 5-92, p. 139", 0, 0,
      { {   1800,   4593,  7008,  9429, 11856, 14290, 16733, 19197 },
        {   1800,   4014,  6114,  8216, 10321, 12431, 14546, 16671 },
        {   1354,   2717,  4126,  5534,  6940,  8344,  9746, 11142 },
        {      0,      0,     0,     0,     0,     0,     0,     0 } } },
    { "forward", "Fig. 5-93, p. 140", 0.5, 0,
      { {   1187,   3697,  5674,  7657,  9650, 11652,     0, 15714 },
        {   3044,   6691,  9342, 13578,     0,     0,     0,     0 },
        {  797.3,   1577,  2413,  3247,  4082,  4913,  5743,  6568 },
        {   2075,   3895,  5837,  7779,  9718, 11656, 13592, 15523 } } },
    { "rearward", "Fig. 5-94, p. 141", -0.5, 0,
      { {   2404,   5490,  8345, 11202, 14063, 16928,     0,     0 },
        {    823,   2065,  3168,  4274,  5383,  6496,  7615,  8743 },
        {   2087,   4002,  6049,  8092, 10132, 12171, 14204, 16229 },
        {   2076,   3907,  5858,  7807,  9754, 11700, 13644, 15635 } } },
    { "outward", "Fig. 5-95, p. 142", 0, 0.5,
      { {   1408,   3904,  5986,  8078, 10184, 12305, 14462, 16652 },
        {   4237,   8694, 13125, 17558,     0,     0,     0,     0 },
        {   2523,   4992,  7534, 10073, 12608, 15137, 17657,     0 },
        {      0,      0,     0,     0,     0,     0,     0,     0 } } },
    { "inward", "Fig. 5-96, p. 143", 0, -0.5,
      { {   2409,   5286,  8040, 10793, 13547,     0,     0,     0 },
        {    668,    680,   903,  1133,  1359,  1581,  1796,  2005 },
        {    161,    441,   716,   991,  1265,  1540,  1815,  2089 },
        {      0,      0,     0,     0,     0,     0,     0,     0 } } },
    { "forward and outward", "Fig. 5-97, p. 144", 0.5, 0.5,
      { {    857,   3009,  4653,  6310,  7983, 9677.3, 11415, 13195 },
        {   5487,  11306, 17047,     0,     0,     0,     0,     0 },
        {   1899,   3792,  5735,  7676,  9614, 11548, 13473, 15391 },
        {   2025,   3888,  5827,  7764,  9700, 11632, 13560, 15482 } } },
};

// The two that don't fit. Each stands off a curve that is otherwise smooth to a pound or two:
// 9,342 for about 10,130, and 15,635 for about 15,585.
static bool isSlip( int kase, int force, int load )
{
    return ( kase == 1 && force == LOWER_SHEAR && load == 2 ) || ( kase == 2 && force == ROD && load == 7 );
}

//////////////////////////////////////////////////////////////////////////////
// The CSV
//////////////////////////////////////////////////////////////////////////////

struct Settled
{
    double force[LOADS][FORCES];             // lbf, at the end of each second
    double rise[LOADS];                      // in
    double drift;                            // lbf: the most any force still moved in the last 0.1 s
};

enum { MAX_COLUMNS = 256 };

static int CSV_split( char *line, char **fields )
{
    int count = 0;
    for ( char *field = strtok( line, ",\r\n" ) ; field != NULL && count < MAX_COLUMNS ; field = strtok( NULL, ",\r\n" ) ) fields[count++] = field;
    return count;
}

static int CSV_find( char *const *names, int count, const char *name )
{
    for ( int i = 0 ; i < count ; i++ )
    {
        if ( strcmp( names[i], name ) == 0 ) return i;
    }
    return -1;
}

static bool tryReadRun( const char *path, Settled *run )
{
    static char header[16384], line[16384];
    char       *names[MAX_COLUMNS], *fields[MAX_COLUMNS];
    int         column[FORCES + 3];
    FILE       *in = fopen( path, "r" );
    if ( in == NULL || fgets( header, sizeof( header ), in ) == NULL )
    {
        fprintf( stderr, "tacom_static: can't read %s\n", path );
        return false;
    }
    int count = CSV_split( header, names );
    for ( int f = 0 ; f < FORCES + 3 ; f++ )
    {
        const char *name = f < FORCES ? forceNames[f] : f == FORCES ? "wheel_rise" : f == FORCES + 1 ? "time" : "up";
        column[f] = CSV_find( names, count, name );
        if ( column[f] >= 0 ) continue;
        fprintf( stderr, "tacom_static: %s has no %s column\n", path, name );
        fclose( in );
        return false;
    }

    bool   found[LOADS] = {};
    double before[LOADS][FORCES] = {};
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        if ( CSV_split( line, fields ) < count ) continue;
        double time = atof( fields[ column[FORCES + 1] ] );
        for ( int l = 0 ; l < LOADS ; l++ )
        {
            bool last    = fabs( time - ( l + 1 ) ) < 1e-6;
            bool earlier = fabs( time - ( l + 0.9 ) ) < 1e-6;
            if ( !last && !earlier ) continue;
            for ( int f = 0 ; f < FORCES ; f++ ) ( last ? run->force : before )[l][f] = atof( fields[ column[f] ] ) / PoundForce;
            if ( !last ) continue;
            run->rise[l] = atof( fields[ column[FORCES] ] ) / Inch;
            double up    = atof( fields[ column[FORCES + 2] ] ) / PoundForce;
            found[l]     = fabs( up - 2500 * ( l + 1 ) ) < 1e-3;
        }
    }
    fclose( in );
    run->drift = 0;
    for ( int l = 0 ; l < LOADS ; l++ )
    {
        if ( !found[l] )
        {
            fprintf( stderr, "tacom_static: %s has no row at %d s with %d lbf upward\n", path, l + 1, 2500 * ( l + 1 ) );
            return false;
        }
        for ( int f = 0 ; f < FORCES ; f++ )
        {
            double moved = fabs( run->force[l][f] - before[l][f] );
            if ( !( moved <= run->drift ) ) run->drift = moved;
        }
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// The statics, apart from any engine
//////////////////////////////////////////////////////////////////////////////

// Inches and pounds, in the example's axes: x forward, y left, z up.
struct Vec
{
    double x, y, z;
};

static Vec    operator+( Vec a, Vec b ) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static Vec    operator-( Vec a, Vec b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static Vec    operator*( double k, Vec a ) { return { k * a.x, k * a.y, k * a.z }; }
static double dot( Vec a, Vec b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec    cross( Vec a, Vec b ) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static double length( Vec a ) { return sqrt( dot( a, a ) ); }
static Vec    unit( Vec a ) { return ( 1 / length( a ) ) * a; }

// v turned by the rotation vector r.
static Vec turn( Vec r, Vec v )
{
    double angle = length( r );
    if ( angle < 1e-15 ) return v;
    Vec n = ( 1 / angle ) * r;
    return cos( angle ) * v + sin( angle ) * cross( n, v ) + ( ( 1 - cos( angle ) ) * dot( n, v ) ) * n;
}

static const Vec upperPivot = { -162.380, -18.195, 39.655 }, upperJoint = { -169.370, -28.170, 39.270 };
static const Vec lowerPivot = { -170.770, -12.090, 30.770 }, lowerJoint = { -169.370, -30.965, 26.120 };
static const Vec rodOuter   = { -164.066, -32.327, 30.405 }, rodInner   = { -161.980, -16.380, 33.080 };
static const Vec coilLow    = { -174.597, -21.385, 28.935 }, coilUp     = { -174.865, -19.747, 40.868 };
static const Vec shockLow   = { -174.597, -21.415, 29.259 }, shockUp    = { -174.865, -19.598, 43.492 };
static const Vec hub        = { -169.370, -38.815, 29.735 };
static const Vec upperCenter = { -165.875, -23.1825, 39.4625 }, lowerCenter = { -170.770, -21.5275, 28.4450 };

static const double gravityRatio = 386.1 / 386.08858267716535;       // the model's gravity over the standard one
static const double upperWeight = 12.008 * gravityRatio, lowerWeight = 35.985 * gravityRatio, wheelWeight = 194.826 * gravityRatio;
static const double torqueArm = 16.355;      // in
static const double toe       = 0.247 * 3.14159265358979323846 / 180;

// What the shock's stop pushes with, lbf, at a length, in.
static double stopPush( double l )
{
    static const double at[8]   = { 12.6236, 12.6592, 12.6850, 12.7100, 12.7358, 12.7663, 12.8116, 12.8292 };
    static const double push[8] = {   39198,   33036,   26876,   20723,   14579,    8452,    2362,       0 };
    if ( l >= at[7] ) return 0;
    int i = 0;
    while ( i < 6 && l > at[i + 1] ) i++;
    return push[i] + ( push[i + 1] - push[i] ) * ( l - at[i] ) / ( at[i + 1] - at[i] );
}

enum { UNKNOWNS = 12 };

// The unknowns: the lower and the upper arm's angle about x, the wheel's rotation vector, the
// forces on the wheel at the lower and the upper ball joint, and the rod's tension, in 1,000 lbf.
struct Pose
{
    Vec lower, upper, rod, hub;              // on the wheel
    Vec lowerForce, upperForce;              // lbf
    double tension;
};

static Pose Pose_make( const double *u )
{
    Pose p;
    Vec  spin = { u[2], u[3], u[4] };
    p.lower   = lowerPivot + turn( { u[0], 0, 0 }, lowerJoint - lowerPivot );
    p.upper   = p.lower + turn( spin, upperJoint - lowerJoint );
    p.rod     = p.lower + turn( spin, rodOuter - lowerJoint );
    p.hub     = p.lower + turn( spin, hub - lowerJoint );
    p.lowerForce = 1000 * Vec{ u[5], u[6], u[7] };
    p.upperForce = 1000 * Vec{ u[8], u[9], u[10] };
    p.tension    = 1000 * u[11];
    return p;
}

// What must be zero: the upper joint on the upper arm and the rod's length, in; the forces
// and moments on the wheel; and each arm's moment about its pivot. The last eight are in 1,000 lbf.
static void residuals( const double *u, double vertical, double forward, double outward, double *r )
{
    Pose p    = Pose_make( u );
    Vec  gap  = p.upper - upperPivot - turn( { u[1], 0, 0 }, upperJoint - upperPivot );
    Vec  rod  = rodInner - p.rod;
    Vec  spin = { u[2], u[3], u[4] };
    r[0] = gap.x;
    r[1] = gap.y;
    r[2] = gap.z;
    r[3] = length( rod ) - length( rodInner - rodOuter );

    Vec pull   = p.tension * unit( rod );
    Vec load   = vertical * Vec{ forward, -outward, 1 };
    Vec torque = ( -torqueArm * outward * vertical ) * turn( spin, { cos( toe ), -sin( toe ), 0 } );
    Vec force  = p.lowerForce + p.upperForce + pull + load + Vec{ 0, 0, -wheelWeight };
    Vec moment = cross( p.lower - p.hub, p.lowerForce ) + cross( p.upper - p.hub, p.upperForce ) + cross( p.rod - p.hub, pull ) + torque;
    r[4] = force.x / 1000;
    r[5] = force.y / 1000;
    r[6] = force.z / 1000;
    r[7] = moment.x / 10000;
    r[8] = moment.y / 10000;
    r[9] = moment.z / 10000;

    Vec    arm      = { u[0], 0, 0 };
    Vec    coil     = lowerPivot + turn( arm, coilLow - lowerPivot ), shock = lowerPivot + turn( arm, shockLow - lowerPivot );
    double coilPush = 2108 * ( 15.030 - length( coilUp - coil ) );
    Vec    lower    = cross( p.lower - lowerPivot, -1 * p.lowerForce ) + cross( coil - lowerPivot, coilPush * unit( coil - coilUp ) )
                    + cross( shock - lowerPivot, stopPush( length( shockUp - shock ) ) * unit( shock - shockUp ) )
                    + cross( turn( arm, lowerCenter - lowerPivot ), { 0, 0, -lowerWeight } );
    Vec    upper    = cross( p.upper - upperPivot, -1 * p.upperForce ) + cross( turn( { u[1], 0, 0 }, upperCenter - upperPivot ), { 0, 0, -upperWeight } );
    r[10] = lower.x / 10000;
    r[11] = upper.x / 10000;
}

// Solve a x = b in place, with pivoting.
static void solveLinear( double a[UNKNOWNS][UNKNOWNS], double *b )
{
    for ( int k = 0 ; k < UNKNOWNS ; k++ )
    {
        int best = k;
        for ( int i = k + 1 ; i < UNKNOWNS ; i++ ) best = fabs( a[i][k] ) > fabs( a[best][k] ) ? i : best;
        for ( int j = 0 ; j < UNKNOWNS ; j++ )
        {
            double keep = a[k][j];
            a[k][j]     = a[best][j];
            a[best][j]  = keep;
        }
        double keep = b[k];
        b[k]        = b[best];
        b[best]     = keep;
        for ( int i = k + 1 ; i < UNKNOWNS ; i++ )
        {
            double m = a[i][k] / a[k][k];
            for ( int j = k ; j < UNKNOWNS ; j++ ) a[i][j] -= m * a[k][j];
            b[i] -= m * b[k];
        }
    }
    for ( int k = UNKNOWNS - 1 ; k >= 0 ; k-- )
    {
        for ( int j = k + 1 ; j < UNKNOWNS ; j++ ) b[k] -= a[k][j] * b[j];
        b[k] /= a[k][k];
    }
}

// Newton's method from the pose in `u`, with its slopes by differences.
static bool tryBalance( double *u, double vertical, double forward, double outward )
{
    for ( int pass = 0 ; pass < 100 ; pass++ )
    {
        double r[UNKNOWNS], slope[UNKNOWNS][UNKNOWNS], size = 0;
        residuals( u, vertical, forward, outward, r );
        for ( int i = 0 ; i < UNKNOWNS ; i++ ) size = fmax( size, fabs( r[i] ) );
        if ( size < 1e-10 ) return true;
        for ( int j = 0 ; j < UNKNOWNS ; j++ )
        {
            double keep = u[j], more[UNKNOWNS], less[UNKNOWNS];
            u[j] = keep + 1e-7;
            residuals( u, vertical, forward, outward, more );
            u[j] = keep - 1e-7;
            residuals( u, vertical, forward, outward, less );
            u[j] = keep;
            for ( int i = 0 ; i < UNKNOWNS ; i++ ) slope[i][j] = ( more[i] - less[i] ) / 2e-7;
        }
        solveLinear( slope, r );
        double largest = fmax( fabs( r[0] ), fabs( r[1] ) );                 // the arms' turns, rad
        double part    = largest > 0.02 ? 0.02 / largest : 1;
        for ( int i = 0 ; i < UNKNOWNS ; i++ ) u[i] -= part * r[i];
    }
    return false;
}

static bool trySolve( const Case &kase, Settled *run )
{
    double u[UNKNOWNS] = {};
    for ( int step = 10 ; step <= LOADS * 10 ; step++ )                      // the load a little at a time
    {
        if ( !tryBalance( u, 250.0 * step, kase.forward, kase.outward ) )
        {
            fprintf( stderr, "tacom_static: the statics have no solution for %s at %g lbf\n", kase.name, 250.0 * step );
            return false;
        }
        if ( step % 10 != 0 ) continue;
        int    l     = step / 10 - 1;
        Pose   p     = Pose_make( u );
        Vec    k     = unit( p.upper - p.lower );
        double low   = dot( p.lowerForce, k ), high = dot( p.upperForce, k );
        run->force[l][LOWER_TENSION] = -low;
        run->force[l][LOWER_SHEAR]   = length( p.lowerForce - low * k );
        run->force[l][UPPER_TENSION] = high;
        run->force[l][UPPER_SHEAR]   = length( p.upperForce - high * k );
        run->force[l][ROD]           = fabs( p.tension );
        run->rise[l]                 = p.hub.z - hub.z;
    }
    return true;
}

//////////////////////////////////////////////////////////////////////////////
// The comparisons
//////////////////////////////////////////////////////////////////////////////

static int compare( const void *a, const void *b )
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

static double median( double *values, int count )
{
    if ( count == 0 ) return 0;
    qsort( values, count, sizeof( double ), compare );
    return ( values[ ( count - 1 ) / 2 ] + values[ count / 2 ] ) / 2;
}

int main( int argc, char **argv )
{
    if ( argc != 7 )
    {
        fprintf( stderr, "usage: tacom_static vertical.csv forward.csv rearward.csv outward.csv inward.csv both.csv\n" );
        return 2;
    }
    static const char *const headings[FORCES] = { "lower tension", "lower shear", "upper shear", "radius rod", "upper tension" };
    double all[ 6 * LOADS * FORCES ];
    int    total = 0, slips = 0;
    bool   good  = true;
    double worstReport = 0, worstStatics = 0, worstRise = 0, worstDrift = 0;
    for ( int c = 0 ; c < 6 ; c++ )
    {
        const Case &kase = cases[c];
        Settled     run, statics;
        if ( !tryReadRun( argv[c + 1], &run ) || !trySolve( kase, &statics ) ) return 2;

        printf( "%s, %s: lbf, the run and what the report prints\n    up  ", kase.name, kase.figure );
        for ( int f = 0 ; f <= ROD ; f++ ) printf( " | %-24s", headings[f] );
        printf( "\n" );
        double misses[ LOADS * FORCES ];
        int    count    = 0;
        double apart    = 0;                                     // from the statics
        for ( int l = 0 ; l < LOADS ; l++ )
        {
            printf( "%6d  ", 2500 * ( l + 1 ) );
            for ( int f = 0 ; f < FORCES ; f++ )
            {
                double off = fabs( run.force[l][f] - statics.force[l][f] );
                if ( !( off <= apart ) ) apart = off;
                if ( f > ROD ) continue;
                double printed = kase.printed[f][l];
                if ( printed == 0 )
                {
                    printf( " | %8.1f                ", run.force[l][f] );
                    continue;
                }
                double miss = run.force[l][f] - printed;
                bool   slip = isSlip( c, f, l );
                bool   ok   = fabs( miss ) <= ReportRoom;        // false for a NaN
                printf( " | %8.1f %7g %6.1f%s", run.force[l][f], printed, miss, slip ? "s" : ok ? " " : "<" );
                if ( slip )
                {
                    slips++;
                    continue;
                }
                if ( !ok ) good = false;
                misses[count++] = all[total++] = fabs( miss );
                if ( !( fabs( miss ) <= worstReport ) ) worstReport = fabs( miss );
            }
            double rise = fabs( run.rise[l] - statics.rise[l] );
            if ( !( rise <= worstRise ) ) worstRise = rise;
            printf( "\n" );
        }
        if ( !( apart <= worstStatics ) ) worstStatics = apart;
        if ( !( run.drift <= worstDrift ) ) worstDrift = run.drift;
        printf( "        %d numbers, half within %.2f lbf. Largest miss from the separate statics: %.3f lbf\n\n", count, median( misses, count ), apart );
    }
    double middle = median( all, total );
    printf( "(s: a slip in the report, not judged. <: too far off.)\n" );
    printf( "tacom_static: the report's %d numbers, and %d slips\n", total, slips );
    struct { const char *what; double value, room; const char *unit; } checks[5] =
    {
        { "largest miss from the report", worstReport, ReportRoom, "lbf" },
        { "middle miss from the report", middle, ReportMedian, "lbf" },
        { "largest miss from the statics", worstStatics, StaticsRoom, "lbf" },
        { "the wheel's height, from the statics", worstRise, 1e-3, "in" },
        { "still settling, over the last 0.1 s", worstDrift, StaticsRoom, "lbf" },
    };
    for ( int i = 0 ; i < 5 ; i++ )
    {
        bool ok = checks[i].value <= checks[i].room;
        if ( !ok ) good = false;
        printf( "  %-38s %9.4f %-3s  at most %g%s\n", checks[i].what, checks[i].value, checks[i].unit, checks[i].room, ok ? "" : "  <-- WRONG" );
    }
    printf( good ? "tacom_static: the run matches the report\n" : "tacom_static: FAILED\n" );
    return good ? 0 : 1;
}
