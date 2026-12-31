// ir.h -- the IR every back end consumes (Unreal.md U17, U18, U19).
//
// The stage after assembly. It lowers a checked model to two things:
//
//   - the static model, as plain numbers in flat arrays: systems, bodies,
//     joints, the driveline and gravity, every value in SI and in the root
//     system's frame (U19), with every point and orientation already
//     evaluated (U17);
//   - a signal graph for what varies at run time: a flat array of nodes
//     linked by index, which drivers and outputs refer to.
//
// The IR stays in memory, and back ends are compiled into ombdc (U18).
// `ombdc --ir` prints it for tests and review; the dump is not a contract.
//
// Not implemented yet, each with its own error: nested systems (their
// placement waits on instantiation, D218), soil and ground that isn't a plane,
// maps that aren't linear and clamped, neutral,
// controllers outside a system, frame ports (.att, .angvel), and signal
// arithmetic on anything but scalars.

#pragma once
#include <stdint.h>
#include "resolve.h"
#include "types.h"
#include "units.h"

// A pose in the root frame: an origin, and the frame's three unit axes.
// axis[0] is x, axis[1] is y and axis[2] is z, each written in the root
// frame, so the rotation matrix's columns are axis[0], axis[1] and axis[2].
struct IrFrame
{
    double origin[3];
    double axis[3][3];
};

// A system and its pose in the root. systems[0] is always the root, whose
// pose is the identity.
struct IrSystem
{
    const char *name;            // a view of the source text
    uint32_t    length;
    uint32_t    parent;          // the root's is 0, itself
    char        axes[4];         // its `axes:` code, as "FLU" (D219)
    IrFrame     pose;            // its frame in the root's
};

// bodies[0] is always the world: it has no mass, and joints and readings
// name it as body 0.
enum { IR_WORLD = 0 };

struct IrBody
{
    const char *name;
    uint32_t    length;
    uint32_t    system;          // the system that owns it (D221)
    double      mass;            // kg
    double      cg[3];           // m, root frame
    double      inertia[9];      // kg·m², about the cg, row by row, in the root frame's axes (§4.2, D221)
};

enum IrJointKind
{
    IR_JOINT_LOCK,
    IR_JOINT_REVOLUTE,
    IR_JOINT_PRISMATIC,
    IR_JOINT_SPHERICAL,
    IR_JOINT_UNIVERSAL,
    IR_JOINT_DISTANCE,
    IR_JOINT_PLANAR,

    IR_JOINT_KIND_COUNT          // the number of kinds; not a kind
};

// A joint and its one link (D162). Its frame depends on the kind:
//   lock        origin at `at:`, the point its torque is about (D244), or at the root's origin without one; it
//               welds the two bodies as assembled
//   revolute    origin at `at:`, z along `axis:`; x and y are a perpendicular pair
//   prismatic   chosen the same way, as the joint means the same for any of them
//   spherical   origin at `at:`; the axes are the root's
//   universal   the joint frame of D208/D209: x the base body's pin, y the follower's
//   distance    origin at p; `point` is q
//   planar      origin at `at:`, x along `axis:`, z along `normal:`; u, v and the angle are along x, along y and about z (D96)
struct IrJoint
{
    const char        *name;
    uint32_t           length;
    uint32_t           system;
    IrJointKind        kind;
    const ElementInfo *type;     // the catalog's entry, for its DOFs
    uint32_t           base;     // the first endpoint (D159): a body index, or IR_WORLD
    uint32_t           follower; // the second
    IrFrame            frame;
    double             point[3]; // distance: q; else unused
};

enum IrForceKind
{
    IR_FORCE_TSDA,
    IR_FORCE_BUSHING,
    IR_FORCE_LOAD,

    IR_FORCE_KIND_COUNT          // the number of kinds; not a kind
};

// A force element and its one link (D44–D46). It constrains nothing: its
// type classifies it, not the section it is written in (D22).
//   TSDA   a force along the line from p1 to p2, as the two bodies carry
//          them: -rate (length - free) - damping (d length / dt), positive
//          pushing the points apart. An absent `rate` or `damping` is 0 (D158).
//          With `hasCurve`, -curve(length) stands in for the first term (D243).
//          With `hasDamperCurve`, -damperCurve(speed) stands in for the second, or
//          -damperCurve(speed, length) in either order: speed is d length / dt (D245).
//   bushing  a force and a torque between a copy of `frame` fixed to each body.
//          In the axes of body1's copy, with u and θ body2's displacement and
//          rotation vector, and v and ω its velocities as body1 sees them, body2
//          gets the force -(spring u + damper v) and the torque
//          -(spring θ + damper ω), axis by axis, the linear three entries first.
//          body1 gets the opposite, at the same point: the origin of body2's
//          copy (D224). An absent `stiffness` or `damping` is 0 (D165).
//   load   the vectors `force` and `torque`, in the system's axes, on body2 at p1 as
//          body2 carries it. body1 gets the opposite, at the same place (D242).
// (A brake is its own array, below: its law switches between slipping and locked.)
struct IrForce
{
    const char  *name;
    uint32_t     length;
    uint32_t     system;
    IrForceKind  kind;
    uint32_t     body1;          // the body that carries p1: the left endpoint (D159), or IR_WORLD
    uint32_t     body2;          // the body that carries p2
    double       p1[3];          // m, root frame, at assembly
    double       p2[3];
    double       rate;           // N/m
    double       damping;        // N·s/m
    double       free;           // m; 0 when there is no `rate`
    bool         hasCurve;       // TSDA: its spring is a map, and `rate` is 0
    uint32_t     curve;          // into maps: N over m, positive pulling the points together
    bool         hasDamperCurve; // TSDA: its damper is a map, and `damping` is 0
    bool         lengthFirst;    // of the damper's two axes, the length is the first
    uint32_t     damperCurve;    // into maps: N over m/s, or over m/s and m, positive pulling them together
    uint32_t     force;          // load: vector signals, or 0 for none
    uint32_t     torque;
    IrFrame      frame;          // bushing: root frame, at assembly, where it's unloaded; the rest are 0
    double       spring[6];      // N/m three times, then N·m/rad
    double       damper[6];      // N·s/m three times, then N·m·s/rad
};

// A body's `surface:` (§4.10): the rigid plane through `point`, fixed to the body.
//
// With `hasMap` it is uneven (D91): at x and y in the root frame at assembly, the
// ground's z there is the map's, which clamps past its edges. `point` is then the
// origin. What a tire takes for the plane under it (D89, D246), in the body's frame,
// with n the `normal`, R the tire's radius and w its width:
//   - f is the spin axis crossed with n, and l is n crossed with f, both unit;
//   - p is the lowest point of the circle of radius R about the tire's center, in the
//     wheel's own plane: the center less R times n's part square to the spin axis,
//     made unit;
//   - H(q) is how high along n the center of a circle of radius R rides, in the plane of
//     f and n, when it comes down over the horizontal place q until it touches the ground;
//   - s is H(p) - R less p's own height, at least 0 and at most R, and the patch is as long
//     as L = 2 sqrt(s (2 R - s)), but at least w / 2;
//   - from the four rides at p ± f L/2 ± l w/4, the plane rises along f by b, the mean
//     front ride less the mean rear one, over L; along l by d, likewise over w/2;
//     and under p its height is the mean of the four less R sqrt(1 + b²).
struct IrSurface
{
    uint32_t body;
    double   point[3];           // m, root frame, at assembly
    double   normal[3];          // unit, out of the ground
    double   mu;                 // pavement's friction coefficient, at least 0
    bool     hasMap;
    bool     yFirst;             // of the map's two axes, y is the first
    uint32_t map;                // into maps: m over m and m
};

// OMBD's detailed tire, `tire_ombd` (§4.9, D86, D250): a belt body that `spring` and `damper` hang on the wheel,
// and a tread of bristles between the belt and the ground.
//
// The tire's frame doesn't turn with the wheel (D97): y is the wheel's spin axis,
// x is y cross the ground's normal, and z is x cross y. In it, with u and θ the
// belt's displacement and rotation vector from the wheel, and v and ω their
// rates as the frame sees them, the belt gets the force -(spring u + damper v)
// and the torque -(spring θ + damper ω) at its center, and the wheel the
// opposite, at the same point. On uneven ground the normal is that of the plane under
// the wheel, and the frame's turning with that plane isn't among the rates.
//
// The tread (D111, D113, D237 to D239) is a surface of revolution about the belt's
// y axis, of radius R(y): `radius` less `profile`, or with no profile a
// half-circle as wide as the tire. Where the ground cuts it, at the offset y, the
// patch is a strip of half length a(y), along which the pressure is
// 1.5 pressure (1 - (x/a)²). A bristle comes in straight at one end of its strip,
// its root moves back at the spin times the rolling radius, `radius` less a third
// of the squash, and its tip stays on the ground until `shear` times its bend
// reaches mu mu_scale times the pressure there: then it slides. The patch is
// continuous: how finely a back end cuts it up is numerics (D238).
//
// An insert (D247) carries the wheel straight onto the ground: with the deflection
// `radius` less the distance h from the wheel's center to the ground in the
// wheel's plane, or 0 when that is negative, it puts the force insert(deflection)
// on the wheel along the ground's normal, at the point h away, and the
// opposite on the ground. It pinches the tread between them, so all the patch's
// pressure is multiplied, for the friction limit alone, by 1 + insert / (pressure * area).
struct IrTire
{
    const char *name;
    uint32_t    length;
    uint32_t    wheel;           // bodies
    uint32_t    surface;         // into surfaces
    double      center[3];       // m, root frame, at assembly: on the spin axis
    double      axis[3];         // unit: the spin axis, the wheel's revolute's, sign included
    double      pressure;        // Pa
    double      radius;          // m, unloaded
    double      width;           // m
    double      beltMass;        // kg
    double      beltSpin;        // kg·m², about the spin axis
    double      beltTurn;        // about any line across it
    double      spring[6];       // N/m three times, then N·m/rad
    double      damper[6];       // N·s/m three times, then N·m·s/rad
    double      shear[2];        // N/m³, along x and y
    double      muScale;
    bool        hasProfile;
    uint32_t    profile;         // a map from y to the drop in radius, both m
    bool        hasInsert;
    uint32_t    insert;          // a map from the wheel's deflection, m, to the insert's force, N
};

// How a basic tire's force grows with its slip in one direction (D249, D256), as its
// author gave it or from the defaults (D253, D255, D261). Each pair is at half the
// rated load and at the rated load, for a ground whose mu is 1. On another, `peak`,
// `sliding` and the slips are times its mu, and `stiffness` is not (D257). At another
// load a value is IrPair_at's (D258). With the slips `s` there, the force is
//     load stiffness s           from no slip,
//     load peak                  at peakSlip, and
//     load sliding               from slidingSlip on.
// Between these the curve is the engine's own.
struct IrSlipCurve
{
    double stiffness[2];         // per unit slip, times the load
    double peak[2];              // times the load
    double sliding[2];           // the same
    double peakSlip[2];
    double slidingSlip[2];
};

// The basic tire, `tire` (§4.9, D248, D251): a spring and damper along the ground's
// normal, never pulling, and a slip curve in each direction. Its mass is the wheel's:
// `mass` and the inertia are already in bodies[ wheel ] (D263).
//
// Forward slip is (spin · rolling radius − forward speed) / |forward speed|, and
// sideways slip the tangent of the slip angle (D240, D255). The side force acts behind
// the middle of the contact, by `trail` at no slip and by nothing at `trailSlip` (D254).
// Rolling resistance is a moment on the wheel, against its spin (D259). The
// ground is the plane that IrSurface says, and the wheel holds up when it's parked (D249).
//
// Where two pairs conflict at some load, `sliding` is lowered to the peak, `peakSlip`
// raised to IR_PEAK_SLIP_LEAST times peak / stiffness, or `slidingSlip` raised to
// `peakSlip` (D260). They don't at the two given loads.
struct IrBasicTire
{
    const char *name;
    uint32_t    length;
    const char *law;             // the name of what gives its numbers: itself or a definition
    uint32_t    lawLength;
    uint32_t    wheel;           // bodies
    uint32_t    surface;         // into surfaces
    double      center[3];       // m, root frame, at assembly: on the spin axis
    double      axis[3];         // unit: the spin axis, the wheel's revolute's, sign included
    double      radius;          // m, unloaded
    double      width;           // m
    double      mass;            // kg
    double      spin;            // kg·m², about the spin axis
    double      turn;            // about any line across it
    double      ratedLoad;       // N
    double      stiffness;       // N/m, along the ground's normal
    double      damping;         // N·s/m
    double      rollingResistance;   // times the load
    IrSlipCurve forward;
    IrSlipCurve side;
    double      trail[2];        // m
    double      trailSlip[2];
    uint32_t    defaults;        // which numbers the author left out: a bit for each of IrBasicTire_numbers, in order
};

#define IR_PEAK_SLIP_LEAST 2.0   // D255: below it, the curve would start stiffer than `stiffness`
#define IR_LIGHTEST_LOAD   0.25  // of the rated load: below it the pairs stay as they are there (D258)

// A pair's value at `load` times the rated load: the same ratio at each doubling (D258).
double IrPair_at( const double pair[2], double load );

// Dry friction (D75, D76), exactly as a brake and a clutch share it. With
// `slip` the relative spin and limit = capacity * min(max(cmd, 0), 1) (D230):
//     slipping   the torque on the first side is -limit, by the sign of slip
//     locked     slip stays 0, by whatever torque holds it, up to limit
// The second side takes the opposite, so no housing does. A back end may
// regularize the law within a tolerance, as numerics (D35, D75). A
// transmission with a `capacity:` slips by the same law, through its ratio (D232).

// A brake (D60, D228): slip is the wheel's angular velocity less the
// carrier's, about `axis`, the wheel's own bearing's, which stays fixed to
// the wheel.
struct IrBrake
{
    const char *name;
    uint32_t    length;
    uint32_t    wheel;           // bodies: the first endpoint
    uint32_t    carrier;         // or IR_WORLD
    double      axis[3];         // unit, root frame, at assembly
    double      capacity;        // N·m, positive
    uint32_t    cmd;             // a signal; a `bool` is the constant 0 or 1
};

// A clutch (D74, D229), or the one that a torque converter's `lockup:` makes
// between its pump and turbine: slip is spin(a) - spin(b).
struct IrClutch
{
    const char *name;            // the converter's, for a lock-up
    uint32_t    length;
    bool        isLockup;
    uint32_t    a;               // rotors, not the same, whose axes point the same way
    uint32_t    b;
    double      capacity;        // N·m, positive
    uint32_t    cmd;             // a signal; a `bool` is the constant 0 or 1
};

// A part of the driveline that spins as one: every component flange and body
// that `<shaft>` joins, directly or through others (§4.5). Its spin is absolute,
// about `axis`, which every member shares (D223, D225), and which passes through a
// clutch to what is beyond it (D229). A body among them keeps its
// own inertia; `inertia` is what the components add.
struct IrRotor
{
    const char     *name;        // its first flange's component, or its first body when it has no flange
    uint32_t        length;
    const PortInfo *port;        // that flange, or NULL
    double          axis[3];     // unit, root frame, at assembly
    double          inertia;     // kg·m², the crank and flywheel of each engine on it; 0 for a massless shaft
};

// A body whose spin about its rotor's axis is that rotor's (§4.5, D65).
struct IrTie
{
    uint32_t rotor;
    uint32_t body;
};

// A transmission (D59), held in one gear or following a gear signal. Relative
// to its case, in a gear of ratio r:
//     without a capacity   spin(input) = r spin(output), and the case takes the
//                          torque's difference
//     with one             dry friction with slip = spin(input) - r spin(output)
//                          and limit = capacity: with T the torque that slows a
//                          positive slip, the input takes -T, the output r T,
//                          and the case (1 - r) T (D232)
// When the gear changes, the spins don't: the new gear slips until they fit it.
struct IrGear
{
    const char *name;
    uint32_t    length;
    const char *label;           // the gear's label, as "2" or "R", when it's held in one
    uint32_t    labelLength;
    uint32_t    input;           // rotors
    uint32_t    output;
    uint32_t    ratioCount;      // 1 when it's held in one gear
    double     *ratios;          // of gear 1, 2, ...; never 0
    uint32_t    signal;          // the gear, from 1 to ratioCount, or 0 when it's held in one
    double      capacity;        // N·m, at the input; 0 for none, and then the gear never changes
    uint32_t    body;            // the case
};

// An open differential (D51, D53, D225). Relative to its case, with the
// input's spin about the input rotor's axis and the others' about the left
// rotor's, which is the right's too:
//     spin(left) + spin(right) = 2 spin(input) / ratio
// left and right take equal torque, and the case takes what the three leave,
// about both axes. A `bias` torque isn't lowered yet.
struct IrDifferential
{
    const char *name;
    uint32_t    length;
    uint32_t    input;           // rotors, no two the same
    uint32_t    left;
    uint32_t    right;
    double      ratio;           // input over carrier, never 0
    uint32_t    body;            // the case
};

// A torque converter (D58, D227). With the spins p of the pump and t of the
// turbine relative to its case, and C(s) = 1 / K(s)^2 from a capacity map K,
// falling linearly to 0 from the map's last point to s = 1:
//     drive, p > 0 and p >= t   s = t / p, T = C(s) p^2: the pump takes -T, the turbine TR(s) T
//     coast, t > 0 and t > p    s = p / t, T = C(s) t^2 from `coast`: the pump takes T, the turbine -T
//     otherwise                 nothing
// The case takes the opposite of the two torques' sum. The lowering has
// checked each curve as D227 asks: 0 <= s < 1 and K > 0 for a capacity.
struct IrConverter
{
    const char *name;
    uint32_t    length;
    uint32_t    pump;            // rotors, not the same
    uint32_t    turbine;
    uint32_t    capacity;        // maps over the speed ratio: rad/s per (N·m)^½
    uint32_t    coast;           // `capacity` again when no `coast_capacity` is given
    uint32_t    torqueRatio;
    uint32_t    body;            // the case
};

// A map (§4.6), linear between its entries, in SI. Beyond them it is clamped, or
// along an axis with `extrapolates` goes on along its end segments. Nothing else is
// lowered yet.
struct IrMap
{
    const char *name;
    uint32_t    length;
    uint32_t    axisCount;       // 1 or 2
    uint32_t    counts[2];       // the entries along each `in` axis; counts[1] is 1 for one axis
    double     *grids[2];        // strictly increasing; grids[1] is NULL for one axis
    double     *values;          // counts[0] rows of counts[1]
    bool        extrapolates[2];
};

// An engine (D57): torque(throttle, spin) on its rotor, about the rotor's
// axis, and the opposite torque on its case (D50). Its spin is relative to
// the case (D223).
struct IrEngine
{
    const char *name;
    uint32_t    length;
    uint32_t    rotor;
    uint32_t    body;            // the case
    uint32_t    map;
    bool        speedFirst;      // the map's first axis is the spin and its second the throttle
    uint32_t    throttle;        // a signal
};

// A joint DOF's level (§4.3, §4.8, D215).
enum IrLevel
{
    IR_LEVEL_POS,
    IR_LEVEL_VEL,
    IR_LEVEL_ACC,
    IR_LEVEL_EFFORT,             // .force for a translational DOF, .torque for a rotational one
};

enum IrSignalKind
{
    IR_SIGNAL_NONE,              // signals[0]: no signal
    IR_SIGNAL_CONSTANT,          // value[0], or value[0..2] for a point or vector
    IR_SIGNAL_TIME,              // the global time
    IR_SIGNAL_POINT,             // a placed point's .pos, .vel or .acc, in its system's frame (D94, D221)
    IR_SIGNAL_DOF,               // a joint DOF's .pos, .vel or .acc (§4.8)
    IR_SIGNAL_INPUT,             // an open signal, which the host sets (D80)
    IR_SIGNAL_SPIN,              // a rotor's spin about its axis, relative to a component's case (§4.8, D223)
    IR_SIGNAL_TIRE,              // a detailed tire's own measurement (§4.8, D118, D240)
    IR_SIGNAL_BASIC_TIRE,        // a basic tire's
    IR_SIGNAL_JOINT_LOAD,        // the whole force or torque of joint `joint` on its follower, drivers' included, at its point as
                                 // the follower carries it (a distance's is `point`), in the system's axes (§4.3, D241)
    IR_SIGNAL_MAP,               // map `map` of one axis at signal a (D95)
    IR_SIGNAL_VECTOR,            // [a, b, c]
    IR_SIGNAL_COMPONENT,         // .x, .y or .z of signal a
    IR_SIGNAL_NEGATE,            // -a
    IR_SIGNAL_BINARY,            // a op b, of any types that §3.4 has a scalar, point or vector result for
    IR_SIGNAL_CALL,              // a built-in function of a (and b, for atan2)
    IR_SIGNAL_DEFAULT,           // a, or b when a is undefined: not a finite number (D73)
    IR_SIGNAL_HELD,              // a controller's output, which only its samples change (§3.9, D231)
    IR_SIGNAL_CONTINUOUS,        // a continuous pid's output: of its input a and its setpoint b now, and its integral (D70)
};

// One node of the signal graph. Its operands come before it in the array,
// so a back end can evaluate the graph in index order.
struct IrSignal
{
    IrSignalKind kind;
    ValueType    type;           // scalar, point or vector; a bool, as 0 or 1; or a gear, as its number
    Dimension    dimension;
    const char  *name;           // a named value's name, or NULL
    uint32_t     length;
    double       value[3];       // CONSTANT: in SI
    uint32_t     a;              // operands: signal indices
    uint32_t     b;
    uint32_t     c;              // VECTOR
    BinaryOp     op;             // BINARY
    const char  *function;       // CALL: the function's name, as "sin"
    uint32_t     body;           // POINT: the body the point is fixed to; SPIN: the case
    double       point[3];       // POINT: where it is at assembly, root frame
    uint32_t     system;         // POINT: the frame it reports in (D221)
    uint32_t     joint;          // DOF, JOINT_LOAD
    uint32_t     dof;            // DOF: an index into the joint type's DOFs
    IrLevel      level;          // POINT, DOF: never IR_LEVEL_EFFORT
    uint32_t     component;      // COMPONENT: 0, 1 or 2
    uint32_t     input;          // INPUT
    uint32_t     rotor;          // SPIN
    uint32_t     tire;           // TIRE: into tires; BASIC_TIRE: into basicTires
    const PortInfo *port;        // TIRE, BASIC_TIRE: which measurement; JOINT_LOAD: `force` or `torque`
    uint32_t     map;            // MAP
    uint32_t     output;         // HELD, CONTINUOUS: an index into controllerOutputs
    bool         partial;        // it may be undefined (D73), and nothing before its use catches that
    bool         checked;        // being undefined is a run-time error here: it has no `default:` (D73)
};

// An open signal of the model (D80): a value the host sets, dimensionless.
// Every one is listed, in the order declared, whether or not anything uses it.
struct IrInput
{
    const char *name;
    uint32_t    length;
    uint32_t    signal;
};

// A guard of an fsm (§4.7), as a tree: its operands come before it in the array.
enum IrGuardKind
{
    IR_GUARD_CONSTANT,           // value: 0 or 1
    IR_GUARD_BOOL,               // signal a, a `bool`
    IR_GUARD_COMPARE,            // signal a, op, and signal b, or `value` when b is 0
    IR_GUARD_NOT,                // not guard a
    IR_GUARD_AND,                // guard a and guard b
    IR_GUARD_OR,
};

enum IrComparison
{
    IR_LESS,
    IR_GREATER,
    IR_LESS_EQUAL,
    IR_GREATER_EQUAL,
    IR_EQUAL,
    IR_NOT_EQUAL,
};

struct IrGuard
{
    IrGuardKind  kind;
    IrComparison op;
    uint32_t     a;
    uint32_t     b;
    double       value;          // SI
};

// `when guard -> target;`
struct IrTransition
{
    const char *text;            // the guard as written, for the error of D157
    uint32_t    length;
    uint32_t    guard;
    uint32_t    target;          // a state of the same fsm, counted from its first
};

struct IrState
{
    const char *name;
    uint32_t    length;
    uint32_t    firstTransition;
    uint32_t    transitionCount;
    uint32_t    firstValue;      // into controllerValues: one for each of the fsm's outputs, in order
};

// A signal that a controller samples, or one that it holds.
struct IrControllerPort
{
    const char *name;
    uint32_t    length;
    uint32_t    signal;
};

enum IrControllerKind
{
    IR_CONTROLLER_FSM,
    IR_CONTROLLER_SHIFT,
    IR_CONTROLLER_PID,
};

// A controller (§4.7), which samples its inputs at 0, period, 2 period, ...
// Everything that samples at one instant reads the values from before it, and
// the outputs change just after (D231).
//   fsm           Its one current state gives the outputs. At a sample, a guard
//                 of that state that is true moves it to the guard's target, and
//                 two that are true are a run-time error (D157).
//   shift_logic   Its output is the gear, from 1. At a sample in gear g, with v
//                 its one input: g + 1 when v > up[g-1], or g - 1 when
//                 v < down[g-2] (D68, D233). Never both, as down[g-2] < up[g-1].
//   pid           With e = setpoint - input, its output is kp e + I - kd s, held
//                 to `limits`. I starts at 0 and grows by ki e per second, but
//                 not while the output is at a limit and that would push it
//                 further past (D235). Sampled, I grows by the mean of this
//                 error and the last, and s is the slope at this sample of the
//                 parabola fitted to the last five inputs (D236). Continuous,
//                 kd is 0 and the output follows the inputs at once.
struct IrController
{
    const char      *name;
    uint32_t         length;
    IrControllerKind kind;
    double           period;     // s, or 0 for a continuous pid
    uint32_t         firstInput; // into controllerInputs
    uint32_t         inputCount;
    uint32_t         firstOutput;// into controllerOutputs
    uint32_t         outputCount;
    uint32_t         firstState; // fsm
    uint32_t         stateCount;
    uint32_t         initial;    // the state it starts in, counted from its first
    uint32_t         thresholds; // shift_logic: how many `up` and `down` each have, one less than the gears
    double          *up;         // SI
    double          *down;
    double           kp;         // pid: output per input, in SI
    double           ki;         // the same, per second
    double           kd;         // the same, times seconds
    bool             limited;
    double           limits[2];  // SI
};

// `joint.dof.level <- source` (§3.7, D20).
struct IrDriver
{
    uint32_t joint;
    uint32_t dof;
    IrLevel  level;
    uint32_t signal;
};

// One entry of `simulation`'s `outputs` dataset (D82).
struct IrOutput
{
    const char *name;            // the path as written, as "piston_x"
    uint32_t    length;
    uint32_t    signal;
};

struct IrModel
{
    IrSystem *systems;   uint32_t systemCount;
    IrBody   *bodies;    uint32_t bodyCount;     // bodies[0] is the world
    IrJoint  *joints;    uint32_t jointCount;
    IrForce  *forces;    uint32_t forceCount;
    IrBrake  *brakes;    uint32_t brakeCount;
    IrSurface *surfaces; uint32_t surfaceCount;
    IrTire   *tires;     uint32_t tireCount;     // detailed
    IrBasicTire *basicTires; uint32_t basicTireCount;
    IrRotor  *rotors;    uint32_t rotorCount;
    IrTie    *ties;      uint32_t tieCount;
    IrGear   *gears;     uint32_t gearCount;
    IrDifferential *differentials; uint32_t differentialCount;
    IrConverter *converters; uint32_t converterCount;
    IrClutch *clutches;  uint32_t clutchCount;   // lock-ups too
    IrMap    *maps;      uint32_t mapCount;      // those that something uses, once for each use
    IrEngine *engines;   uint32_t engineCount;
    IrController     *controllers;       uint32_t controllerCount;
    IrControllerPort *controllerInputs;  uint32_t controllerInputCount;
    IrControllerPort *controllerOutputs; uint32_t controllerOutputCount;
    IrState          *states;            uint32_t stateCount;
    IrTransition     *transitions;       uint32_t transitionCount;
    IrGuard          *guards;            uint32_t guardCount;
    double           *controllerValues;  uint32_t controllerValueCount;
    IrInput  *inputs;    uint32_t inputCount;
    IrSignal *signals;   uint32_t signalCount;   // signals[0] is unused
    IrDriver *drivers;   uint32_t driverCount;
    IrOutput *outputs;   uint32_t outputCount;

    double gravity[3];           // m/s², root frame (D220)
    double rootInFlu[3][3];      // the root's axes, written in FLU: rootInFlu[0] is its x (U19)
    double horizon;              // s; 0 when `simulation` gives none
    double outputPeriod;         // s, from `update:`; 0 when none is given
};

// Lower a model that has passed tryCheckAssembly. On the first error, fills
// `error`, frees what it made and returns false.
bool tryLowerModel( const Model *model, IrModel *ir, LoadError *error );

void IrModel_free( IrModel *ir );

// Write the `ombdc --ir` dump. Like snprintf: writes at most `size` bytes and
// returns the size of the whole dump, NUL excluded.
uint32_t IrModel_format( const IrModel *ir, char *buffer, uint32_t size );

// Say which numbers of its basic tires the author left out, with the ones filled in
// (D252), and at which loads some give way to others (D260). A line each, none for
// a model with nothing to say. Measures and writes as IrModel_format does.
uint32_t IrModel_formatNotes( const IrModel *ir, char *buffer, uint32_t size );

const char *IrJointKind_name( IrJointKind kind );
const char *IrForceKind_name( IrForceKind kind );

// Write x as the shortest decimal that reads back as the same double, as
// the dump does: 10 as "10", 0.1 as "0.1", and -0 as "0". Back ends use it
// to emit numbers that round-trip exactly.
void Ir_formatNumber( double x, char *text, uint32_t size );
