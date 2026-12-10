// ir.h -- the IR every back end consumes (Unreal.md U17, U18, U19).
//
// The stage after assembly. It lowers a checked model to two things:
//
//   - the static model, as plain numbers in flat arrays: systems, bodies,
//     joints and gravity, every value in SI and in the root system's frame
//     (U19), with every point and orientation already evaluated (U17);
//   - a signal graph for what varies at run time: a flat array of nodes
//     linked by index, which drivers and outputs refer to.
//
// The IR stays in memory, and back ends are compiled into ombdc (U18).
// `ombdc --ir` prints it for tests and review; the dump is not a contract.
//
// Not implemented yet, each with its own error: nested systems (their
// placement waits on instantiation, D218), force elements other than TSDA,
// maps, controls and inputs, frame ports (.att, .angvel), and signal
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

    IR_JOINT_KIND_COUNT          // the number of kinds; not a kind
};

// A joint and its one link (D162). Its frame depends on the kind:
//   lock        unused: the identity at the origin; it welds the two bodies as assembled
//   revolute    origin at `at:`, z along `axis:`; x and y are a perpendicular pair
//   prismatic   chosen the same way, as the joint means the same for any of them
//   spherical   origin at `at:`; the axes are the root's
//   universal   the joint frame of D208/D209: x the base body's pin, y the follower's
//   distance    origin at p; `point` is q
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

    IR_FORCE_KIND_COUNT          // the number of kinds; not a kind
};

// A force element and its one link (D44–D46). It constrains nothing: its
// type classifies it, not the section it is written in (D22).
//   TSDA   a force along the line from p1 to p2, as the two bodies carry
//          them: -rate (length - free) - damping (d length / dt), positive
//          pushing the points apart. An absent `rate` or `damping` is 0 (D158).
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
    IR_SIGNAL_COMPONENT,         // .x, .y or .z of signal a
    IR_SIGNAL_NEGATE,            // -a
    IR_SIGNAL_BINARY,            // a op b
    IR_SIGNAL_CALL,              // a built-in function of a (and b, for atan2)
};

// One node of the signal graph. Its operands come before it in the array,
// so a back end can evaluate the graph in index order.
struct IrSignal
{
    IrSignalKind kind;
    ValueType    type;           // scalar, point or vector
    Dimension    dimension;
    const char  *name;           // a named value's name, or NULL
    uint32_t     length;
    double       value[3];       // CONSTANT: in SI
    uint32_t     a;              // operands: signal indices
    uint32_t     b;
    BinaryOp     op;             // BINARY
    const char  *function;       // CALL: the function's name, as "sin"
    uint32_t     body;           // POINT: the body the point is fixed to
    double       point[3];       // POINT: where it is at assembly, root frame
    uint32_t     system;         // POINT: the frame it reports in (D221)
    uint32_t     joint;          // DOF
    uint32_t     dof;            // DOF: an index into the joint type's DOFs
    IrLevel      level;          // POINT, DOF: never IR_LEVEL_EFFORT
    uint32_t     component;      // COMPONENT: 0, 1 or 2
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

const char *IrJointKind_name( IrJointKind kind );
const char *IrForceKind_name( IrForceKind kind );

// Write x as the shortest decimal that reads back as the same double, as
// the dump does: 10 as "10", 0.1 as "0.1", and -0 as "0". Back ends use it
// to emit numbers that round-trip exactly.
void Ir_formatNumber( double x, char *text, uint32_t size );
