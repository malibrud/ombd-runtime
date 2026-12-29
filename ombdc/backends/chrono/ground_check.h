// ground_check.h -- what the checks of tires on uneven ground share (m15_check, m16_check): tables,
// the ground under a tire, every bristle of a tread, and one corner of a vehicle driven over a bump,
// all worked out apart from the back end (Unreal.md U34, U35).
//
// Define CHECK_NAME, the program's name, before including it.

#ifndef GROUND_CHECK_H
#define GROUND_CHECK_H

#include "tire_check.h"

static const double PI   = 3.14159265358979323846;
static const double INCH = 0.0254, LB = 0.45359237, LBF = LB * 9.80665;

struct Vector
{
    double x, y, z;
};

inline Vector operator+( Vector a, Vector b ) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline Vector operator-( Vector a, Vector b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline Vector operator*( double s, Vector a ) { return { s * a.x, s * a.y, s * a.z }; }
inline double dot( Vector a, Vector b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vector cross( Vector a, Vector b ) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
inline Vector unit( Vector a ) { return ( 1 / sqrt( dot( a, a ) ) ) * a; }

//////////////////////////////////////////////////////////////////////////////
// Tables
//////////////////////////////////////////////////////////////////////////////

// Linear between the entries. Past the ends it holds, or with `on` follows the last segment.
inline double Line_at( const std::vector<double> &grid, const std::vector<double> &values, double x, bool on )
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

inline double Sheet_at( const Sheet &s, double row, double column )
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

inline double Ground_at( const Ground &g, double x, double y )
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
inline double Ground_ride( const Ground &g, double x, double y, double fx, double fy, double radius )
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

inline Stand Stand_at( const Ground &g, const Tire &tire, Vector center, Vector axis )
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

inline void Tread_start( Tread *t, int strips, bool half, const Stand &here )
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
// add up the ground's force and its moment about the normal, at the place's origin. `crowd` is
// how many times the tire's own pressure presses the tread, with an insert (D247).
inline Forces Tread_move( Tread *t, const Tire &tire, const Stand &now, double turn, double crowd = 1 )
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
            if ( Bristle_slide( tire, tire.mu * 1.5 * tire.pressure * crowd * ( 1 - u * u ), &ex, &ey ) ) f.sliding += cell;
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
// The rig of bump_rig.ombd and m16_rig.ombd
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

inline void turn( double angle, double x, double z, double *outX, double *outZ )
{
    *outX = x * cos( angle ) + z * sin( angle );
    *outZ = z * cos( angle ) - x * sin( angle );
}

// What a run is, and what it went through.
struct RigRun
{
    const char         *name;
    double              speed;               // in/s, reached in a second
    std::vector<double> insertAt, insert;    // in, lbf: the insert's curve, or nothing (D247)
    double              rooms[8];            // for what the check reads, in parts of the most each reaches
};

struct RigStory
{
    double shortest, longest;                // m, the shock
    double squash, load, lightest;           // m, N: the most, and the least load after 2 s
    double lift;                             // J: what raises the rig by the bump's height
    double pressed;                          // J: what the pressure gave from 1.5 s on
};

inline RigStory Rig_check( const Table &table, const RigRun &run )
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
    const double speed = run.speed * INCH;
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
    double load = 0, push = 0;               // the pressure's and the insert's
    Tread_start( &tread, 24, true, under );
    for ( size_t row = 1 ; row < table.rows ; row++ )
    {
        double dt = ( time[row] - time[row - 1] ) / substeps;
        double hx = 0, hz = 0, length = 0;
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
                grip    = Tread_move( &tread, tire, under, r.belt - beltWas, load > 0 ? 1 + push / load : 1 );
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

            // The insert, on the wheel, by the wheel's own squash.
            double tall = ( wx - below.origin.x ) * below.normal.x + ( wz - below.origin.z ) * below.normal.z;
            push = run.insert.empty() ? 0 : LBF * Line_at( run.insertAt, run.insert, fmax( tire.radius - tall, 0 ) / INCH, true );
            double wheelX = push * below.normal.x - fx, wheelZ = push * below.normal.z - fz;

            // The body and the arm, by the work done as each of the two moves.
            double all = bodyMass + armMass + wheelMass;
            double sx  = armMass * ax + wheelMass * hx, sz = armMass * az + wheelMass * hz;
            double about = armMass * ( ax * ax + az * az ) + wheelMass * ( hx * hx + hz * hz ) + armTurn;
            double down  = wheelZ - all * g + r.rate * r.rate * sz;                          // all * up'' - sx * angle''
            double round = armTorque + ( hz * wheelX - hx * wheelZ ) + g * sx - ahead * sz;     // about * angle'' - sx * up''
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
        const double here[8]  = { r.up, r.angle, r.wheelRate - r.rate, length, wz, grip.fx, load + push, fmax( tire.radius - tall, 0 ) };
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
    printf( "%s: the largest difference over the whole run\n", run.name );
    for ( int k = 0 ; k < 8 ; k++ )
    {
        char what[64];
        snprintf( what, sizeof( what ), "%s, of up to %.4g", names[k], most[k] );
        expectBelow( what, worst[k], run.rooms[k] * ( k == 5 ? tire.mu * most[6] : most[k] ) );       // Fx: of the grip, since the wheel rolls freely
    }
    return { shortest, longest, most[7], most[6], lightest, ( bodyMass + armMass + wheelMass + beltMass ) * g * 22.08 * INCH, fabs( work - stored ) };
}

// The same run at half the step. `room` is in parts of the most each reaches.
inline int Rig_checkHalf( const Table &table, const Table &half, double room )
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
        expectBelow( what, worst, room * ( k == 5 ? 0.8 * load : most ) );    // Fx: of the grip
    }
    return allGood ? 0 : 1;
}

#endif
