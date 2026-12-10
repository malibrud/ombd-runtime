// ombd_chrono.h -- what a generated <model>_chrono.cpp and the runner share (Unreal.md U20).
//
// `ombdc --backend chrono` writes one C++ file per model. It defines
// OmbdModel_build, which fills an OmbdModel through the helpers below: the
// bodies, the joints, the motors that realize drivers (D20), and the
// `outputs` dataset (D82), with the signal graph (U17) compiled to C++.
// runner.cpp owns main: the solver, the step loop and the CSV.
//
// Hand-written C++ against Chrono's API, so ombdc's style rules (U15) don't
// bind it; ombdc itself never includes this file (U18).
//
// Every number is SI, in the root system's frame (U19), which is Chrono's
// absolute frame here. Bodies start with their reference frame at the cg and
// their axes along the root's, so the IR's inertia (about the cg, in root
// axes) is the body-frame inertia as given.

#pragma once
#include <memory>
#include <vector>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLink.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"

enum OmbdJointKind
{
    OMBD_JOINT_LOCK,
    OMBD_JOINT_REVOLUTE,
    OMBD_JOINT_PRISMATIC,
    OMBD_JOINT_SPHERICAL,
    OMBD_JOINT_UNIVERSAL,
    OMBD_JOINT_DISTANCE,
};

enum OmbdLevel
{
    OMBD_LEVEL_POS,
    OMBD_LEVEL_VEL,
    OMBD_LEVEL_ACC,
    OMBD_LEVEL_EFFORT,
};

struct OmbdModel;

// A compiled signal: its value at time t, in SI, for the model's current state.
typedef double ( *OmbdSignal )( const OmbdModel *model, double t );

// The values of every output at time t, in the order of OmbdModel::outputNames.
typedef void ( *OmbdOutputs )( const OmbdModel *model, double t, double *values );

struct OmbdJoint
{
    const char   *name;
    OmbdJointKind kind;
    int           base;          // an index into OmbdModel::bodies; 0 is the world
    int           follower;
    chrono::ChFramed frame;      // the joint frame at assembly, root frame
    std::shared_ptr<chrono::ChLink> link;
    bool             driven;     // a driver realized as a Chrono motor (D20)
    OmbdLevel        level;      // its level, when driven
};

// A force element (D44). It constrains nothing, so it has no drift.
struct OmbdForce
{
    const char                          *name;
    int                                  body1;  // carries p1; 0 is the world
    int                                  body2;  // carries p2
    std::shared_ptr<chrono::ChLinkTSDA>  link;
};

struct OmbdModel
{
    const char         *name;    // the root system's name
    chrono::ChSystemNSC system;

    std::vector<const char *>                     bodyNames;
    std::vector<std::shared_ptr<chrono::ChBody>> bodies;     // [0] is the world
    std::vector<OmbdJoint>                        joints;    // in IR order
    std::vector<OmbdForce>                        forces;    // in IR order

    std::vector<const char *> outputNames;
    OmbdOutputs               outputs = nullptr;

    double horizon      = 0;     // s; 0 when the model gives none
    double outputPeriod = 0;     // s; 0 when the model gives none
};

// Written by ombdc, one per model.
void OmbdModel_build( OmbdModel *model );

// --- Helpers the generated file calls, in ombd_chrono.cpp -------------------

// Add the fixed world as bodies[0].
void Ombd_addWorld( OmbdModel *model );

// Add a body; returns its index. `inertia` is about the cg, in root axes.
int Ombd_addBody( OmbdModel *model, const char *name, double mass, const chrono::ChVector3d &cg,
                  const chrono::ChMatrix33d &inertia );

// A joint frame from its origin and three unit axes, all in the root frame.
chrono::ChFramed Ombd_frame( const chrono::ChVector3d &origin, const chrono::ChVector3d &x, const chrono::ChVector3d &y,
                             const chrono::ChVector3d &z );

// Add a joint. `q` is a distance joint's second point; other kinds ignore it.
void Ombd_addJoint( OmbdModel *model, const char *name, OmbdJointKind kind, int base, int follower,
                    const chrono::ChFramed &frame, const chrono::ChVector3d &q );

// Add a revolute or prismatic joint whose one DOF is driven at `level` by
// `source` (D20): a Chrono motor in place of the plain joint.
void Ombd_addDrivenJoint( OmbdModel *model, const char *name, OmbdJointKind kind, int base, int follower,
                          const chrono::ChFramed &frame, OmbdLevel level, OmbdSignal source );

// Add a TSDA between p1 on body1 and p2 on body2, both in the root frame as
// assembled (D44–D46): a force -rate (length - free) - damping (d length/dt)
// along the line between them, positive pushing them apart.
void Ombd_addTsda( OmbdModel *model, const char *name, int body1, int body2, const chrono::ChVector3d &p1,
                   const chrono::ChVector3d &p2, double rate, double damping, double free );

// A point fixed to a body, given in the body's own frame: where it is, and
// its velocity and acceleration, in the root frame.
chrono::ChVector3d Ombd_pointPos( const OmbdModel *model, int body, const chrono::ChVector3d &local );
chrono::ChVector3d Ombd_pointVel( const OmbdModel *model, int body, const chrono::ChVector3d &local );
chrono::ChVector3d Ombd_pointAcc( const OmbdModel *model, int body, const chrono::ChVector3d &local );

// A revolute or prismatic joint's one DOF, follower relative to base: the
// angle (wrapped to (-pi, pi]) or the distance along z, and their rates.
double Ombd_dof( const OmbdModel *model, int joint, OmbdLevel level );

// How far a joint has drifted from what it constrains, measured from the
// two joint frames rather than from Chrono's own residuals: `pos` in m (the
// gap in the directions it holds) and `rot` in rad (the angle by which the
// axes it holds have turned apart). Zero for a joint that is exactly closed.
void Ombd_drift( const OmbdModel *model, int joint, double *pos, double *rot );

// Give the integrator the accelerations the forces imply at the start, with
// positions and velocities as authored (D32). Chrono's HHT reads them as the
// first step's starting accelerations; left at zero, the run lags by half a
// step. Skipped, leaving them at zero, when a `.pos <-` or `.vel <-` driver
// is present: it may ask for a position or speed the model isn't at, which
// no finite acceleration reaches (the `.vel <-` Open item in Unreal.md).
// Returns whether they were computed.
bool Ombd_startAccelerations( OmbdModel *model );

// Find a joint by name; -1 if there is none.
int Ombd_findJoint( const OmbdModel *model, const char *name );

// Set a revolute or prismatic joint's DOF before the run starts, by moving
// its follower about or along the joint axis, then re-assembling. A harness
// hook for the M1 check, until the language spells initial conditions (D32).
bool Ombd_setInitial( OmbdModel *model, int joint, double value );
