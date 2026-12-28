// m13_check.cpp -- milestone M13 (Unreal.md U32): joint loads, applied loads and curved springs.
//
//     m13_check m13_joints.csv            every sort of joint, against what it must carry
//     m13_check --switch m13_switch.csv   a joint whose load a controller samples, and changes
//     m13_check --driven m13_driven.csv   joints whose motion is driven
//     m13_check --free m13_free.csv       loads and curved springs on bodies that float free
//
// Reads ombd_run's CSV. The rear suspension is checked apart, by validation/tacom_static.cpp.
//
// A joint's load follows from the motion of the body it holds. By Newton and Euler, with the
// body's center at c from the joint's point P, and an inertia that is the same about every axis,
//
//     force = m (a - g)          torque about P = c x force + I alpha
//
// For a pendulum, a and alpha follow from where it is: the speed from its energy, alpha from
// the moments about its axis. The CSV gives only where it is.
//
// Exit status: 0 if the run matches, 1 if not, 2 on bad input.

#define CHECK_NAME "m13_check"
#include "tire_check.h"                      // the CSV and the reports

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

static Vec at( const Table &table, const char *name, size_t row )
{
    return { Table_column( table, name, ".x" )[row], Table_column( table, name, ".y" )[row], Table_column( table, name, ".z" )[row] };
}

static double worse( double worst, double value )
{
    return value <= worst ? worst : value;           // a NaN is the worst of all
}

//////////////////////////////////////////////////////////////////////////////
// The joints
//////////////////////////////////////////////////////////////////////////////

static const Vec M13_gravity = { 1.5, -2, -9.3 };

struct Load
{
    Vec force, torque;
};

// How far a joint's load is from the wanted one, over the run.
struct Match
{
    const char *joint;
    double      force = 0, torque = 0;       // the largest misses
    double      forceSize = 0, torqueSize = 0;
    double      startForce = 0;              // the miss in the first row, before any step
};

static void Match_row( Match *m, const Table &table, size_t row, Load wanted, bool withTorque = true )
{
    char name[64];
    snprintf( name, sizeof( name ), "%s.force", m->joint );
    double miss  = length( at( table, name, row ) - wanted.force );
    m->force     = worse( m->force, miss );
    m->forceSize = fmax( m->forceSize, length( wanted.force ) );
    if ( row == 0 ) m->startForce = miss;
    if ( !withTorque ) return;
    snprintf( name, sizeof( name ), "%s.torque", m->joint );
    m->torque     = worse( m->torque, length( at( table, name, row ) - wanted.torque ) );
    m->torqueSize = fmax( m->torqueSize, length( wanted.torque ) );
}

static void Match_report( const Match &m, double room, double startRoom )
{
    char what[96];
    snprintf( what, sizeof( what ), "%s.force", m.joint );
    expectBelow( what, m.force / m.forceSize, room );
    snprintf( what, sizeof( what ), "%s.force at the start", m.joint );
    expectBelow( what, m.startForce / m.forceSize, startRoom );
    snprintf( what, sizeof( what ), "%s.torque", m.joint );
    if ( m.torqueSize > 1e-9 ) expectBelow( what, m.torque / m.torqueSize, room );
    else                       expectBelow( what, m.torque / m.forceSize, room );   // none is wanted: against the force, over 1 m
}

// The wanted load turned round, for a joint with the world on its right.
static Load opposite( Load l )
{
    return { -1 * l.force, -1 * l.torque };
}

// What a joint at P puts on bodies of masses m, at c from P, which turn about n through P as one.
static Load carry( int count, const double *mass, const Vec *c, double inertia, Vec n, double rate2, double alpha )
{
    Load l = { { 0, 0, 0 }, ( inertia * alpha ) * n };
    for ( int i = 0 ; i < count ; i++ )
    {
        Vec off   = c[i] - dot( c[i], n ) * n;
        Vec force = mass[i] * ( alpha * cross( n, c[i] ) - rate2 * off - M13_gravity );
        l.force  = l.force + force;
        l.torque = l.torque + cross( c[i], force );
    }
    return l;
}

// The same load, with its torque about the point q instead.
static Load about( Load l, Vec q )
{
    return { l.force, l.torque - cross( q, l.force ) };
}

// v turned by `angle` about the unit vector n.
static Vec rotated( Vec v, Vec n, double angle )
{
    return cos( angle ) * v + sin( angle ) * cross( n, v ) + ( ( 1 - cos( angle ) ) * dot( n, v ) ) * n;
}

// How a pendulum let go from rest moves, from where it is: `work` is what a torque T
// about n has done on it so far. Its bodies were at `from` at the start.
static void swing( int count, const double *mass, const Vec *from, const Vec *c, double inertia, Vec n, double T, double work, double *rate2, double *alpha )
{
    double J = inertia, moment = T;
    for ( int i = 0 ; i < count ; i++ )
    {
        Vec off = c[i] - dot( c[i], n ) * n;
        J      += mass[i] * dot( off, off );
        moment += dot( n, cross( c[i], mass[i] * M13_gravity ) );
        work   += mass[i] * dot( M13_gravity, c[i] - from[i] );
    }
    *alpha = moment / J;
    *rate2 = 2 * work / J;
}

// The turn about n that takes `from` to `to`, whole turns included: the one nearest `last`.
static double turned( Vec from, Vec to, Vec n, double last )
{
    const double round = 6.283185307179586;
    Vec    a     = from - dot( from, n ) * n, b = to - dot( to, n ) * n;
    double angle = atan2( dot( n, cross( a, b ) ), dot( a, b ) );
    return angle + round * floor( ( last - angle ) / round + 0.5 );
}

// One body on one joint, let go from rest. `T` is a steady torque about n on the body.
static void checkPendulum( const Table &table, const char *joint, const char *body, bool worldOnRight, Vec P, Vec n, double mass, double inertia, double T, double room = 2e-5 )
{
    Match  m;
    double reach = 0, angle = 0;
    m.joint = joint;
    char name[64];
    snprintf( name, sizeof( name ), "%s.cg.pos", body );
    Vec from = at( table, name, 0 ) - P;
    for ( size_t r = 0 ; r < table.rows ; r++ )
    {
        Vec    c     = at( table, name, r ) - P;
        angle        = turned( from, c, n, angle );
        double rate2, alpha;
        swing( 1, &mass, &from, &c, inertia, n, T, T * angle, &rate2, &alpha );
        Load l = carry( 1, &mass, &c, inertia, n, rate2, alpha );
        Match_row( &m, table, r, worldOnRight ? opposite( l ) : l );
        reach = fmax( reach, fabs( angle ) );
    }
    Match_report( m, room, 1e-6 );
    expectAbove( "  its swing, rad", reach, 1 );
}

static int checkJoints( const char *path )
{
    Table table;
    if ( !tryReadTable( path, &table ) ) return 2;
    printf( "m13_joints: each joint's load, as a part of its largest (%zu rows)\n", table.rows );

    const Vec g = M13_gravity;
    checkPendulum( table, "jRev",   "bRev",   false, {  0, 0, 0 }, unit( { 1, 2, 2 } ),  2,   0.05, 0 );
    checkPendulum( table, "jRevW",  "bRevW",  true,  {  0, 5, 0 }, unit( { 2, -1, 2 } ), 1.5, 0.04, -4, 3e-4 );   // 4 N m on the world, and it spins fast
    checkPendulum( table, "jSph",   "bSph",   false, {  5, 0, 0 }, unit( cross( {  0.3, 0.1, 0.2 }, g ) ), 2, 0.05, 0 );
    checkPendulum( table, "jSphW",  "bSphW",  true,  {  5, 5, 0 }, unit( cross( { -0.2, 0.3, 0.1 }, g ) ), 1, 0.02, 0 );
    checkPendulum( table, "jUni",   "bUni",   false, { 10, 0, 0 }, { 0.8, 0.6, 0 }, 2, 0.05, 0 );
    checkPendulum( table, "jUniW",  "bUniW",  true,  { 10, 5, 0 }, { 0.8, 0.6, 0 }, 3, 0.06, 0 );
    checkPendulum( table, "jDist",  "bDist",  false, { 15, 0, 0 }, unit( cross( { 0.4, 0.2, -0.1 }, g ) ), 2, 0, 0 );   // the body doesn't turn
    checkPendulum( table, "jDistW", "bDistW", true,  { 15, 5, 0 }, unit( cross( { 0.1, 0.4, 0.2 }, g ) ), 1, 0, 0 );

    // The rest, whose motion isn't a free swing.
    Match twist, pri, pla, plaW, arm, nearer, farther, bare;
    twist.joint   = "jTwist";
    pri.joint     = "jPri";
    pla.joint     = "jPla";
    plaW.joint    = "jPlaW";
    arm.joint     = "jArm";
    nearer.joint  = "kNear";
    farther.joint = "kFar";
    bare.joint    = "kBare";

    const double masses[3] = { 2, 1, 0.5 };
    const Vec    armFrom[3] = { { 0.2, 0.1, 0 }, { 0.4, 0.1, 0.1 }, { 0.3, 0.5, -0.2 } };
    const Vec    nearFrom = { 0.35, 0.15, -0.05 }, farFrom = { 0.2, 0.3, 0.1 };   // the locks' points, which go with the arm
    double       armAngle = 0;
    for ( size_t r = 0 ; r < table.rows ; r++ )
    {
        Match_row( &twist, table, r, { -3 * g, -4 * unit( { 0.48, -0.64, 0.6 } ) } );

        // pushed along with 5 N; the point goes with the body
        {
            Vec u     = unit( { 1, 2, 2 } );
            Vec force = 2 * ( ( dot( u, g ) + 5 / 2.0 ) * u - g );
            Match_row( &pri, table, r, { force, cross( { 0.1, -0.2, 0.3 }, force ) } );
        }
        // sliding down a plane
        {
            Vec n     = unit( { 1, 2, 2 } );
            Vec force = ( -2 * dot( g, n ) ) * n;
            Match_row( &pla, table, r, { force, cross( { 0.1, 0.2, 0.3 }, force ) } );
            n         = unit( { 2, -1, 2 } );
            force     = ( -3 * dot( g, n ) ) * n;
            Match_row( &plaW, table, r, opposite( { force, cross( at( table, "bPlaW.cg.pos", r ) - Vec{ 25, 5, 0 }, force ) } ) );
        }
        Match_row( &bare, table, r, { -2 * g, { 0, 0, 0 } }, false );   // still
        // an arm with two weights locked to it
        {
            Vec    P    = { 30, 0, 0 };
            Vec    n    = unit( { 1, 2, 2 } );
            Vec    c[3] = { at( table, "bArm.cg.pos", r ) - P, at( table, "bNear.cg.pos", r ) - P, at( table, "bFar.cg.pos", r ) - P };
            double rate2, alpha;
            swing( 3, masses, armFrom, c, 0.08, n, 0, 0, &rate2, &alpha );
            Match_row( &arm, table, r, carry( 3, masses, c, 0.08, n, rate2, alpha ) );
            armAngle = turned( armFrom[0], c[0], n, armAngle );
            Match_row( &nearer, table, r, about( carry( 1, &masses[1], &c[1], 0.01, n, rate2, alpha ), rotated( nearFrom, n, armAngle ) ) );
            Match_row( &farther, table, r, about( opposite( carry( 1, &masses[2], &c[2], 0.02, n, rate2, alpha ) ), rotated( farFrom, n, armAngle ) ) );
        }
    }
    Match_report( twist, 1e-6, 1e-6 );
    Match_report( pri, 1e-6, 1e-6 );
    Match_report( pla, 1e-6, 1e-6 );
    Match_report( plaW, 1e-6, 1e-6 );
    Match_report( arm, 2e-5, 1e-6 );
    // The locks' points are across zero from their bodies' centers, so each lock starts a last bit open, 3e-17 m.
    // Finding the starting accelerations magnifies that to 1e-5 N, whatever the load. It dies out in a few steps.
    Match_report( nearer, 2e-5, 1e-5 );
    Match_report( farther, 2e-5, 1e-5 );
    expectBelow( "kBare.force", bare.force / bare.forceSize, 1e-6 );
    printf( allGood ? "m13_check: the joints' loads are right\n" : "m13_check: FAILED\n" );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// A torque that a controller changes
//////////////////////////////////////////////////////////////////////////////

static int checkSwitch( const char *path )
{
    Table table;
    if ( !tryReadTable( path, &table ) ) return 2;
    printf( "m13_switch: each joint's load, as a part of its largest (%zu rows)\n", table.rows );
    const std::vector<double> &torque = Table_column( table, "", "turn.torque" );
    const std::vector<double> &pull   = Table_column( table, "", "pull" );

    // Finding the accelerations again leaves HHT a small ripple, which dies out in 100 steps.
    checkPendulum( table, "jRev", "bRev", false, { 35, 0, 0 }, unit( { 1, 2, 2 } ), 2, 0.05, 0, 3e-3 );

    Match        turn;
    const double mass = 2;
    const Vec    n    = unit( { 1, 2, 2 } ), from = { 0.3, 0.1, 0.2 };
    double       work = 0, last = 0, jump = 0;
    size_t       first = 0, switched = 0;                        // rows
    turn.joint = "jSwitch";
    for ( size_t r = 0 ; r < table.rows ; r++ )
    {
        if ( switched == 0 && torque[r] < 0 ) switched = r;
        if ( first == 0 && r % 10 == 0 && pull[r] > 30 ) first = r;

        // A row at a sample's time has the torque from before it.
        Vec    c     = at( table, "bSwitch.cg.pos", r );
        double angle = turned( from, c, n, last );
        double rate2, alpha;
        work += torque[r] * ( angle - last );
        last  = angle;
        swing( 1, &mass, &from, &c, 0.05, n, torque[r], work, &rate2, &alpha );
        Load wanted = carry( 1, &mass, &c, 0.05, n, rate2, alpha );
        Match_row( &turn, table, r, wanted );
        if ( r > 0 && r == switched ) jump = length( wanted.force - at( table, "jSwitch.force", r - 1 ) );
    }
    Match_report( turn, 3e-3, 1e-6 );
    expect( "the torque turns round after row", (double)switched - 1, (double)first, 0 );
    expectAbove( "  and that row", (double)first, 10 );
    expectAbove( "the force jumps, as a part of it", jump / turn.forceSize, 0.1 );
    printf( allGood ? "m13_check: the load that a controller changes is right\n" : "m13_check: FAILED\n" );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Driven joints
//////////////////////////////////////////////////////////////////////////////

static int checkDriven( const char *path )
{
    Table table;
    if ( !tryReadTable( path, &table ) ) return 2;
    const std::vector<double> &time = Table_column( table, "", "time" );
    printf( "m13_driven: each joint's load, as a part of its largest (%zu rows)\n", table.rows );
    Match turned, pushed, spun, settled;
    turned.joint  = "jRevM";
    spun.joint    = "jSpun";
    settled.joint = "jSpun";
    pushed.joint  = "jPriM";
    for ( size_t r = 0 ; r < table.rows ; r++ )
    {
        double phase = 6 * time[r];
        double mass  = 2;                                        // the angle is (phase - sin phase) / 2
        double rate  = 3 * ( 1 - cos( phase ) ), alpha = 18 * sin( phase );
        Vec    c     = at( table, "bRevM.cg.pos", r ) - Vec{ 0, 10, 0 };
        Match_row( &turned, table, r, carry( 1, &mass, &c, 0.05, unit( { 2, 2, -1 } ), rate * rate, alpha ) );

        // The world is driven along the body's axis, so the body goes back. The point stays on the world.
        Vec u     = unit( { 2, -1, 2 } );
        Vec force = 4 * ( -( 0.05 * 36 * sin( phase ) ) * u - M13_gravity );
        c         = at( table, "bPriM.cg.pos", r ) - Vec{ 20, 5, 0 };
        Match_row( &pushed, table, r, opposite( { force, cross( c, force ) } ) );

        // At a steady speed at once. The ripple from the jump has died out after half a second.
        c = at( table, "bSpun.cg.pos", r ) - Vec{ 30, 0, 0 };
        Load steady = carry( 1, &mass, &c, 0.05, unit( { 1, 2, 2 } ), 49, 0 );
        if ( r == 0 )         Match_row( &spun, table, r, steady );
        if ( time[r] >= 0.5 ) Match_row( &settled, table, r, steady );
    }
    Match_report( turned, 4e-3, 1e-4 );
    Match_report( pushed, 4e-3, 1e-4 );
    expectBelow( "jSpun.force at the start", spun.force / spun.forceSize, 1e-4 );
    expectBelow( "jSpun.torque at the start", spun.torque / spun.torqueSize, 1e-4 );
    expectBelow( "jSpun.force after 0.5 s", settled.force / settled.forceSize, 1e-3 );
    expectBelow( "jSpun.torque after 0.5 s", settled.torque / settled.torqueSize, 1e-3 );
    printf( allGood ? "m13_check: the driven joints' loads are right\n" : "m13_check: FAILED\n" );
    return allGood ? 0 : 1;
}

//////////////////////////////////////////////////////////////////////////////
// Loads and curved springs, floating free
//////////////////////////////////////////////////////////////////////////////

// A body's motion at a row, its spin from three points 1 m from its center.
struct Motion
{
    Vec position, velocity, spin;
};

static Motion Motion_read( const Table &table, const char *body, size_t row )
{
    char   name[64];
    Motion m;
    snprintf( name, sizeof( name ), "%s.cg.pos", body );
    m.position = at( table, name, row );
    snprintf( name, sizeof( name ), "%s.cg.vel", body );
    m.velocity = at( table, name, row );
    m.spin     = { 0, 0, 0 };
    static const char *const points[3] = { "px", "py", "pz" };
    for ( int i = 0 ; i < 3 ; i++ )
    {
        snprintf( name, sizeof( name ), "%s.%s.pos", body, points[i] );
        Vec arm = at( table, name, row ) - m.position;
        snprintf( name, sizeof( name ), "%s.%s.vel", body, points[i] );
        m.spin = m.spin + 0.5 * cross( arm, at( table, name, row ) - m.velocity );
    }
    return m;
}

// The angular momentum about `about`, for an inertia that is the same about every axis.
static Vec Motion_angular( const Motion &m, double mass, double inertia, Vec about )
{
    return inertia * m.spin + mass * cross( m.position - about, m.velocity );
}

// The curves of m13_free.ombd, N over m, positive pulling.
static double stopCurve( double length )
{
    if ( length < 0.8 ) return -40 + 16000 * ( length - 0.8 );
    return 200 * ( length - 1 );                                 // the two softer segments are one line
}

static double slackCurve( double length )
{
    return length < 0.9 ? -20 : length > 1.1 ? 20 : 200 * ( length - 1 );
}

// Follow 2 kg on a spring and a damper along a line from rest, with a fourth-order
// Runge-Kutta, and say how far it is ever from where the CSV has it.
static double followSpring( const Table &table, const char *body, Vec post, double ( *curve )( double ), double damping, double *shortest )
{
    const std::vector<double> &time = Table_column( table, "", "time" );
    const double h      = 1e-6;
    double       length0 = length( at( table, body, 0 ) - post ), v = 0, x = length0, worst = 0, t = 0;
    *shortest = x;
    for ( size_t r = 0 ; r < table.rows ; r++ )
    {
        for ( ; t < time[r] - h / 2 ; t += h )
        {
            double x1 = v,                    v1 = -( curve( x ) + damping * v ) / 2;
            double x2 = v + h / 2 * v1,       v2 = -( curve( x + h / 2 * x1 ) + damping * x2 ) / 2;
            double x3 = v + h / 2 * v2,       v3 = -( curve( x + h / 2 * x2 ) + damping * x3 ) / 2;
            double x4 = v + h * v3,           v4 = -( curve( x + h * x3 ) + damping * x4 ) / 2;
            x += h / 6 * ( x1 + 2 * x2 + 2 * x3 + x4 );
            v += h / 6 * ( v1 + 2 * v2 + 2 * v3 + v4 );
        }
        *shortest = fmin( *shortest, x );
        worst     = worse( worst, fabs( length( at( table, body, r ) - post ) - x ) );
    }
    return worst;
}

static int checkFree( const char *path )
{
    Table table;
    if ( !tryReadTable( path, &table ) ) return 2;
    const std::vector<double> &time = Table_column( table, "", "time" );
    printf( "m13_free: applied loads and curved springs (%zu rows)\n", table.rows );

    const Vec none  = { 0, 0, 0 };
    const Vec along = { 1, 2, -2 };
    const Vec barge = { 5.3, 4.1, -0.2 };                        // where `tow` holds the world
    double linear = 0, angular = 0, linearSize = 0, angularSize = 0;
    double craftSpeed = 0, craftEnergy = 0, craftTurn = 0, topSpin = 0, topStay = 0, bargeSpeed = 0, bargeTurn = 0, sled = 0;
    Vec    nozzle = at( table, "bCraft.nozzle.pos", 0 );
    for ( size_t r = 0 ; r < table.rows ; r++ )
    {
        double t = time[r];
        Motion left = Motion_read( table, "bLeft", r ), right = Motion_read( table, "bRight", r );
        Vec    a = Motion_angular( left, 2, 0.2, none ), b = Motion_angular( right, 3, 0.1, none );
        linear      = worse( linear, length( 2 * left.velocity + 3 * right.velocity ) );
        linearSize  = fmax( linearSize, length( 2 * left.velocity ) );
        angular     = worse( angular, length( a + b ) );
        angularSize = fmax( angularSize, length( a ) );

        // A steady force F at a corner: the center moves as F says, and the work is F times how far the corner went.
        Motion craft  = Motion_read( table, "bCraft", r );
        Vec    F      = 0.5 * along;
        double energy = dot( craft.velocity, craft.velocity ) + 0.05 * dot( craft.spin, craft.spin );
        craftSpeed  = worse( craftSpeed, length( craft.velocity - ( t / 2 ) * F ) );
        craftEnergy = worse( craftEnergy, fabs( energy - dot( F, at( table, "bCraft.nozzle.pos", r ) - nozzle ) ) );
        craftTurn   = fmax( craftTurn, length( craft.spin ) );

        // A steady torque and no force.
        Motion top = Motion_read( table, "bTop", r );
        topSpin = worse( topSpin, length( top.spin - t * along ) );
        topStay = worse( topStay, length( top.velocity ) );

        // The load is on the world, so the body takes the opposite, at a place the world carries.
        Motion towed = Motion_read( table, "bBarge", r );
        bargeSpeed = worse( bargeSpeed, length( towed.velocity + ( t / 2 ) * F ) );
        bargeTurn  = worse( bargeTurn, length( Motion_angular( towed, 2, 0.1, barge ) + ( 0.05 * t ) * Vec{ 2, -1, 0 } ) );

        sled = worse( sled, length( at( table, "bSled.cg.vel", r ) - ( 0.75 * ( 1 - exp( -2 * t ) ) ) * along ) );
    }
    expectAbove( "the pair moves, kg m/s", linearSize, 1 );
    expectBelow( "  their momentum together", linear / linearSize, 1e-6 );
    expectAbove( "  and turns, kg m2/s", angularSize, 0.5 );
    expectBelow( "  their angular momentum together", angular / angularSize, 1e-4 );
    expectBelow( "thrust: the center's speed, m/s", craftSpeed, 1e-6 );
    expectBelow( "  the work done, J", craftEnergy, 1e-5 );
    expectAbove( "  it turns, rad/s", craftTurn, 1 );
    expectBelow( "twist: the spin, rad/s", topSpin, 1e-5 );
    expectBelow( "  and it stays put, m/s", topStay, 1e-9 );
    expectBelow( "tow: the center's speed, m/s", bargeSpeed, 1e-6 );
    expectBelow( "  the angular momentum, kg m2/s", bargeTurn, 1e-5 );
    expectBelow( "drag: the speed, m/s", sled, 1e-5 );

    double shortest;
    expectBelow( "stop: the length, m", followSpring( table, "bStop.cg.pos", { 10, 0, 0 }, stopCurve, 0, &shortest ), 1e-3 );
    expectBelow( "  shorter than its table, m", shortest, 0.795 );
    expectBelow( "slack: the length, m", followSpring( table, "bSlack.cg.pos", { 10, 2, 0 }, slackCurve, 3, &shortest ), 1e-4 );
    expectBelow( "  shorter than its table, m", shortest, 0.9 );
    printf( allGood ? "m13_check: the loads and the curved springs are right\n" : "m13_check: FAILED\n" );
    return allGood ? 0 : 1;
}

int main( int argc, char **argv )
{
    if ( argc == 2 ) return checkJoints( argv[1] );
    if ( argc == 3 && strcmp( argv[1], "--driven" ) == 0 ) return checkDriven( argv[2] );
    if ( argc == 3 && strcmp( argv[1], "--switch" ) == 0 ) return checkSwitch( argv[2] );
    if ( argc == 3 && strcmp( argv[1], "--free" ) == 0 ) return checkFree( argv[2] );
    fprintf( stderr, "usage: m13_check m13_joints.csv | --switch m13_switch.csv | --driven m13_driven.csv | --free m13_free.csv\n" );
    return 2;
}
