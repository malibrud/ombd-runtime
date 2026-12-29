// tacom_course.cpp -- the vehicle on its obstacle course against TACOM report 13337 (Unreal.md U35).
//
//     tacom_course course.csv [--all]
//
// The CSV is the batch driver's, of ../OMBD_Specification/Examples/wheeled/m1037_course.ombd with
// m1037_course_sim.ombd, from any engine: nothing here knows which one. `--all` prints every compared row.
//
// The report is J. Aardema, "Failure Analysis of the Lower Rear Ball Joint on the HMMWV", August 1988. Its
// chapter 5 plots the run. Its time starts with the chassis's cg 473.17 in before the first station, and so
// does the time here.
//
// WHAT IS JUDGED
//   - the vehicle rolling up to the course, settled: all eleven plots;
//   - its body and its shocks over the first bump, to 3 s;
//   - each tire's flight off that bump: when it leaves, when it is back, and how hard it lands.
//
// WHAT ISN'T, AND WHY
//   - A tire's squash while it climbs. The report's tire has a damper that resists the wheel's own vertical
//     speed, whether or not the tire is being squashed. A wheel climbing at 60 in/s is held back by 6,000 lbf,
//     so the report's tires squash 5 in there and these 3.
//   - Anything after 3.3 s. The report's tire pushes straight up, even on a slope, so its vehicle climbs for
//     nothing and stays near 264 in/s. This one is slowed by each bump, and gets to the next one later.
// Both are printed.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#include "tacom.h"

enum { CORNERS = 4, BODY = 3, CURVES = BODY + CORNERS };

static const char *const sideNames[CORNERS] = { "lf", "rf", "lr", "rr" };

//////////////////////////////////////////////////////////////////////////////
// The report's plots
//////////////////////////////////////////////////////////////////////////////

// Figures 5-16, 5-19, 5-22 and 5-32 to 5-35, read off the scans by following each curve between its frame's
// edges: s, then the cg's height, in; pitch and roll, rad; and the shocks' lengths, in.
static const double report[][1 + CURVES] =
{
    { 0.60, 64.21, 0.0096, -0.0043, 14.89, 14.87, 14.61, 14.58 },
    { 0.65, 64.20, 0.0096, -0.0041, 14.90, 14.87, 14.60, 14.57 },
    { 0.70, 64.19, 0.0099, -0.0040, 14.91, 14.87, 14.60, 14.56 },
    { 0.75, 64.20, 0.0099, -0.0039, 14.91, 14.88, 14.60, 14.56 },
    { 0.80, 64.19, 0.0100, -0.0037, 14.92, 14.88, 14.60, 14.56 },
    { 0.85, 64.18, 0.0101, -0.0036, 14.92, 14.88, 14.60, 14.55 },
    { 0.90, 64.18, 0.0104, -0.0035, 14.93, 14.89, 14.60, 14.55 },
    { 0.95, 64.19, 0.0104, -0.0035, 14.93, 14.89, 14.60, 14.55 },
    { 1.00, 64.19, 0.0105, -0.0034, 14.94, 14.89, 14.60, 14.55 },
    { 1.05, 64.21, 0.0107, -0.0034, 14.94, 14.89, 14.60, 14.54 },
    { 1.10, 64.21, 0.0107, -0.0034, 14.94, 14.89, 14.60, 14.55 },
    { 1.15, 64.20, 0.0105, -0.0033, 14.95, 14.90, 14.60, 14.55 },
    { 1.20, 64.20, 0.0104, -0.0033, 14.95, 14.90, 14.60, 14.55 },
    { 1.25, 64.20, 0.0105, -0.0033, 14.95, 14.90, 14.60, 14.55 },
    { 1.30, 64.20, 0.0107, -0.0033, 14.96, 14.90, 14.60, 14.55 },
    { 1.35, 64.19, 0.0108, -0.0033, 14.96, 14.91, 14.60, 14.55 },
    { 1.40, 64.20, 0.0107, -0.0033, 14.96, 14.91, 14.60, 14.55 },
    { 1.45, 64.20, 0.0108, -0.0033, 14.96, 14.91, 14.60, 14.55 },
    { 1.50, 64.21, 0.0109, -0.0033, 14.97, 14.92, 14.60, 14.55 },
    { 1.55, 64.20, 0.0107, -0.0032, 14.98, 14.94, 14.60, 14.55 },
    { 1.60, 64.18, 0.0100, -0.0031, 14.99, 14.96, 14.60, 14.55 },
    { 1.65, 64.13, 0.0088, -0.0030, 14.99, 14.97, 14.61, 14.55 },
    { 1.70, 64.08, 0.0075, -0.0026, 14.99, 14.98, 14.62, 14.54 },
    { 1.75, 64.02, 0.0061, -0.0023, 14.99, 14.99, 14.62, 14.54 },
    { 1.80, 63.95, 0.0045, -0.0018, 14.95, 14.97, 14.63, 14.54 },
    { 1.85, 63.90, 0.0037, -0.0014, 14.68, 14.69, 14.63, 14.53 },
    { 1.90, 63.97, 0.0072, -0.0009, 14.14, 14.17, 14.63, 14.51 },
    { 1.95, 64.26, 0.0160, 0.0003, 13.68, 13.74, 14.61, 14.47 },
    { 2.00, 64.95, 0.0381, 0.0025, 13.35, 13.50, 14.59, 14.39 },
    { 2.05, 66.11, 0.0672, 0.0053, 13.27, 13.55, 14.58, 14.31 },
    { 2.10, 67.51, 0.1021, 0.0083, 13.49, 13.87, 14.59, 14.27 },
    { 2.15, 68.81, 0.1335, 0.0110, 14.17, 14.49, 14.63, 14.27 },
    { 2.20, 69.81, 0.1621, 0.0131, 15.30, 15.50, 14.68, 14.30 },
    { 2.25, 70.41, 0.1815, 0.0141, 15.99, 16.03, 14.73, 14.34 },
    { 2.30, 70.68, 0.1916, 0.0141, 16.23, 16.28, 14.50, 14.13 },
    { 2.35, 70.80, 0.1956, 0.0135, 16.39, 16.43, 13.93, 13.66 },
    { 2.40, 71.11, 0.1861, 0.0113, 16.41, 16.43, 13.40, 13.13 },
    { 2.45, 71.68, 0.1551, 0.0098, 16.41, 16.43, 13.13, 12.98 },
    { 2.50, 72.52, 0.0944, 0.0119, 16.41, 16.43, 13.20, 13.12 },
    { 2.55, 73.38, 0.0347, 0.0145, 16.41, 16.43, 13.36, 13.36 },
    { 2.60, 73.89, -0.0400, 0.0178, 16.42, 16.43, 13.91, 13.99 },
    { 2.65, 74.04, -0.1024, 0.0206, 16.05, 15.35, 14.52, 14.58 },
    { 2.70, 74.37, -0.1589, 0.0203, 13.72, 13.26, 15.15, 15.26 },
    { 2.75, 75.06, -0.1948, 0.0020, 12.86, 12.70, 15.86, 16.00 },
    { 2.80, 76.51, -0.1889, -0.0247, 12.83, 13.16, 16.21, 16.33 },
    { 2.85, 77.69, -0.1557, -0.0377, 13.25, 14.22, 16.43, 16.43 },
    { 2.90, 78.23, -0.1088, -0.0474, 13.84, 15.01, 16.43, 16.43 },
    { 2.95, 78.13, -0.0525, -0.0538, 14.35, 15.58, 16.43, 16.43 },
    { 3.00, 77.07, 0.0061, -0.0537, 14.65, 15.99, 16.43, 16.43 },
};

enum { ROWS = sizeof( report ) / sizeof( report[0] ) };

// Figures 5-48 to 5-51: how far each tire is squashed.
struct Flight
{
    const char *side;
    double      rest, climb;                 // in: before the course, and the most on the way up
    double      leaves, returns;             // s
    double      landing, when;               // in and s: the most squash as it lands
};

static const Flight flights[CORNERS] =
{
    { "lf", 1.46, 5.00, 2.21, 2.62, 5.00, 2.78 },
    { "rf", 1.48, 4.95, 2.22, 2.62, 5.57, 2.77 },
    { "lr", 2.21, 5.01, 2.76, 3.06, 6.36, 3.23 },
    { "rr", 2.22, 4.92, 2.77, 3.09, 6.72, 3.23 },
};

//////////////////////////////////////////////////////////////////////////////
// What may differ
//////////////////////////////////////////////////////////////////////////////

struct Curve
{
    const char *name;
    double      flat;                        // before the course: a few pixels of the plots, and what M14 found
    double      bump;                        // over the bump. OMBD's tire sets these: it isn't the report's
};

static const Curve curves[CURVES] =
{
    { "cg height, in", 0.05, 3.0 },          // it is thrown 3 in higher, of 17
    { "pitch, nose up, rad", 0.003, 0.035 }, // of 0.4 from end to end
    { "roll, right down, rad", 0.0015, 0.008 },
    { "lf shock, in", 0.1, 0.75 },           // of 3.7 from stop to stop
    { "rf shock, in", 0.1, 0.75 },
    { "lr shock, in", 0.1, 0.75 },
    { "rr shock, in", 0.1, 0.75 },
};

static const double FlatEnd  = 1.45;         // s: the front wheels are at the first station
static const double Early    = 0.05;         // s: over the bump a curve may be this much early or late
static const double RestRoom = 0.05;         // in
static const double TimeRoom = 0.1;          // s
static const double LandRoom = 0.12;         // of the report's

//////////////////////////////////////////////////////////////////////////////
// The run
//////////////////////////////////////////////////////////////////////////////

enum { SPEED, AHEAD, ASIDE, FIRST_CURVE, FIRST_SQUASH = FIRST_CURVE + CURVES, SERIES = FIRST_SQUASH + CORNERS };

struct Run
{
    int     rows;
    double *time;                            // s, from the report's start
    double *values[SERIES];
};

static bool tryReadRun( const char *path, Run *run )
{
    enum { ROOM = 200000 };
    static char header[32768], line[32768];
    static char columnNames[SERIES][64] = { "speed", "bChassis.cg.pos.x", "bChassis.cg.pos.y", "bChassis.cg.pos.z", "pitch", "roll" };
    char       *names[MAX_COLUMNS], *fields[MAX_COLUMNS];
    int         where[SERIES];
    double      units[SERIES];
    FILE       *in = fopen( path, "r" );
    if ( in == NULL || fgets( header, sizeof( header ), in ) == NULL )
    {
        fprintf( stderr, "tacom_course: can't read %s\n", path );
        return false;
    }
    int  columns = CSV_split( header, names ), timeColumn = CSV_find( names, columns, "time" );
    bool found   = timeColumn >= 0;
    for ( int c = 0 ; c < CORNERS ; c++ )
    {
        snprintf( columnNames[FIRST_CURVE + BODY + c], sizeof( columnNames[0] ), "%s_shock_length", sideNames[c] );
        snprintf( columnNames[FIRST_SQUASH + c], sizeof( columnNames[0] ), "%s_tire.deflection", sideNames[c] );
    }
    for ( int s = 0 ; s < SERIES ; s++ )
    {
        where[s] = CSV_find( names, columns, columnNames[s] );
        units[s] = s == FIRST_CURVE + 1 || s == FIRST_CURVE + 2 ? 1 : Inch;
        if ( where[s] < 0 ) fprintf( stderr, "tacom_course: %s has no %s column\n", path, columnNames[s] );
        found = found && where[s] >= 0;
        run->values[s] = (double *)malloc( ROOM * sizeof( double ) );
    }
    run->time = (double *)malloc( ROOM * sizeof( double ) );
    run->rows = 0;
    while ( found && run->rows < ROOM && fgets( line, sizeof( line ), in ) != NULL )
    {
        if ( CSV_split( line, fields ) != columns ) found = false;
        else
        {
            run->time[run->rows] = atof( fields[timeColumn] );
            for ( int s = 0 ; s < SERIES ; s++ ) run->values[s][run->rows] = atof( fields[where[s]] ) / units[s];
            run->rows++;
        }
    }
    fclose( in );
    if ( !found ) return false;

    const double start = 1300 - 473.17;      // in: where the report's cg starts
    int          row   = 1;
    while ( row < run->rows && run->values[AHEAD][row] < start ) row++;
    if ( row == run->rows )
    {
        fprintf( stderr, "tacom_course: the vehicle in %s never gets to the course\n", path );
        return false;
    }
    const double *x    = run->values[AHEAD];
    double        zero = run->time[row - 1] + ( run->time[row] - run->time[row - 1] ) * ( start - x[row - 1] ) / ( x[row] - x[row - 1] );
    for ( int i = 0 ; i < run->rows ; i++ ) run->time[i] -= zero;
    if ( run->time[0] <= 0 && run->time[run->rows - 1] >= 4 ) return true;
    fprintf( stderr, "tacom_course: the run in %s ends too soon\n", path );
    return false;
}

static double Run_at( const Run *run, int series, double time )
{
    int low = 0, high = run->rows - 1;
    while ( high - low > 1 )
    {
        int middle = ( low + high ) / 2;
        if ( run->time[middle] <= time ) low = middle;
        else high = middle;
    }
    double f = ( time - run->time[low] ) / ( run->time[high] - run->time[low] );
    return ( 1 - f ) * run->values[series][low] + f * run->values[series][high];
}

// How far `value` is from what the run passes through within `early` of the time.
static double Run_miss( const Run *run, int series, double time, double value, double early )
{
    double least = Run_at( run, series, time ), most = least;
    for ( int k = -20 ; early > 0 && k <= 20 ; k++ )
    {
        double v = Run_at( run, series, time + early * k / 20 );
        least = fmin( least, v );
        most  = fmax( most, v );
    }
    return fmax( fmax( least - value, value - most ), 0 );
}

//////////////////////////////////////////////////////////////////////////////

static bool allGood = true;

static const char *judge( double miss, double room )
{
    if ( miss <= room ) return "";           // false for a NaN
    allGood = false;
    return "  <-- WRONG";
}

int main( int argc, char **argv )
{
    if ( argc < 2 )
    {
        fprintf( stderr, "usage: tacom_course course.csv [--all]\n" );
        return 2;
    }
    Run  run;
    bool all = argc > 2 && strcmp( argv[2], "--all" ) == 0;
    if ( !tryReadRun( argv[1], &run ) ) return 2;

    printf( "%-24s %20s %36s\n", "", "before the course", "over the first bump, to 3 s" );
    printf( "%-24s %10s %9s %10s %9s %15s\n", "", "off by", "room", "off by", "room", "at once" );
    for ( int c = 0 ; c < CURVES ; c++ )
    {
        double flat = 0, bump = 0, once = 0;
        for ( int i = 0 ; i < ROWS ; i++ )
        {
            double time = report[i][0], value = report[i][1 + c];
            double miss = Run_miss( &run, FIRST_CURVE + c, time, value, time < FlatEnd ? 0 : Early );
            if ( isnan( miss ) ) miss = INFINITY;
            if ( time < FlatEnd ) flat = fmax( flat, miss );
            else
            {
                bump = fmax( bump, miss );
                once = fmax( once, fabs( Run_at( &run, FIRST_CURVE + c, time ) - value ) );
            }
            if ( all ) printf( "    %5.2f s  report %9.4f  run %9.4f\n", time, value, Run_at( &run, FIRST_CURVE + c, time ) );
        }
        const char *a = judge( flat, curves[c].flat ), *b = judge( bump, curves[c].bump );
        printf( "%-24s %10.4f %9.4f %10.4f %9.4f %15.4f%s\n", curves[c].name, flat, curves[c].flat, bump, curves[c].bump, once, a[0] != '\0' ? a : b );
    }
    printf( "(\"at once\" compares the same instants. The others allow %.2f s over the bump.)\n\n", Early );

    printf( "each tire: report, run\n" );
    printf( "    %-15s %-15s %-15s %-15s %-15s %-15s\n", "at rest, in", "leaves, s", "returns, s", "lands, in", "at, s", "(climbs, in)" );
    for ( int c = 0 ; c < CORNERS ; c++ )
    {
        const Flight &f = flights[c];
        const double *squash = run.values[FIRST_SQUASH + c];
        Flight        r = { f.side, Run_at( &run, FIRST_SQUASH + c, 1.2 ), 0, NAN, NAN, 0, NAN };
        for ( int i = 0 ; i < run.rows ; i++ )
        {
            double t = run.time[i];
            if ( t < FlatEnd ) continue;
            if ( isnan( r.leaves ) )
            {
                r.climb = fmax( r.climb, squash[i] );
                if ( squash[i] < 0.05 ) r.leaves = t;
            }
            else if ( isnan( r.returns ) )
            {
                if ( squash[i] > 0.05 && t > r.leaves + 0.1 ) r.returns = t;
            }
            else if ( t < r.returns + 0.3 && squash[i] > r.landing )
            {
                r.landing = squash[i];
                r.when    = t;
            }
        }
        const double miss[5]  = { r.rest - f.rest, r.leaves - f.leaves, r.returns - f.returns, r.landing - f.landing, r.when - f.when };
        const double rooms[5] = { RestRoom, TimeRoom, TimeRoom, LandRoom * f.landing, TimeRoom };
        const char  *bad      = "";
        for ( int k = 0 ; k < 5 ; k++ )
        {
            const char *one = judge( fabs( miss[k] ), rooms[k] );
            if ( one[0] != '\0' ) bad = one;
        }
        printf( "%s  %5.2f %5.2f     %5.2f %5.2f     %5.2f %5.2f     %5.2f %5.2f     %5.2f %5.2f     (%4.2f %5.2f)%s\n", f.side, f.rest, r.rest, f.leaves, r.leaves, f.returns, r.returns,
                f.landing, r.landing, f.when, r.when, f.climb, r.climb, bad );
    }

    // The rest of the course, for the record.
    printf( "\nafter that, not judged: the report's vehicle is over the last bump at about 9.5 s, near 264 in/s\n" );
    for ( double t = 0 ; t <= run.time[run.rows - 1] ; t += 1.5 )
    {
        printf( "    %5.1f s  %6.0f in along the course, %5.1f to the left, at %5.1f in/s\n", t, Run_at( &run, AHEAD, t ) - 1300, Run_at( &run, ASIDE, t ), Run_at( &run, SPEED, t ) );
    }
    printf( "tacom_course: %s\n", allGood ? "PASS" : "FAIL" );
    return allGood ? 0 : 1;
}
