// ombd_chrono.cpp -- the helpers a generated <model>_chrono.cpp calls (Unreal.md U20).
//
// Joint conventions, each matched to what the IR's frame means (ir.h):
//   - Chrono constrains frame 1 on body 1 relative to frame 2 on body 2, so
//     body 1 is the follower and body 2 the base: a positive angle turns the
//     follower about the base's z by the right-hand rule.
//   - revolute, prismatic, spherical and lock are ChLinkMateGeneric with the
//     frame's z as the free axis; a motor (rotation or linear) also acts on z.
//   - universal is ChLinkUniversal, whose x on body 1 stays perpendicular to
//     y on body 2: body 1 is the base, as D208's x is the base body's pin.
//   - distance is ChLinkDistance between p on the base and q on the follower.

#include "ombd_chrono.h"

#include <math.h>
#include <string.h>
#include <stdexcept>
#include <string>

#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorLinearForce.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChLinkUniversal.h"

using namespace chrono;

void Ombd_addWorld( OmbdModel *model )
{
    auto world = chrono_types::make_shared<ChBody>();
    world->SetName( "world" );
    world->SetFixed( true );
    model->system.AddBody( world );
    model->bodies.push_back( world );
    model->bodyNames.push_back( "world" );
}

int Ombd_addBody( OmbdModel *model, const char *name, double mass, const ChVector3d &cg, const ChMatrix33d &inertia )
{
    auto body = chrono_types::make_shared<ChBody>();
    body->SetName( name );
    body->SetMass( mass );
    body->SetInertia( inertia );
    body->SetPos( cg );
    model->system.AddBody( body );
    model->bodies.push_back( body );
    model->bodyNames.push_back( name );
    return (int)model->bodies.size() - 1;
}

ChFramed Ombd_frame( const ChVector3d &origin, const ChVector3d &x, const ChVector3d &y, const ChVector3d &z )
{
    return ChFramed( origin, ChMatrix33d( x, y, z ) );
}

static void Ombd_pushJoint( OmbdModel *model, const char *name, OmbdJointKind kind, int base, int follower,
                            const ChFramed &frame, std::shared_ptr<ChLink> link )
{
    link->SetName( name );
    model->system.AddLink( link );

    OmbdJoint joint;
    joint.name     = name;
    joint.kind     = kind;
    joint.base     = base;
    joint.follower = follower;
    joint.frame    = frame;
    joint.link     = link;
    joint.driven   = false;
    joint.level    = OMBD_LEVEL_POS;
    model->joints.push_back( joint );
}

void Ombd_addJoint( OmbdModel *model, const char *name, OmbdJointKind kind, int base, int follower,
                    const ChFramed &frame, const ChVector3d &q )
{
    std::shared_ptr<ChBody> b = model->bodies[ base ];
    std::shared_ptr<ChBody> f = model->bodies[ follower ];
    std::shared_ptr<ChLink> link;

    switch ( kind )
    {
    case OMBD_JOINT_LOCK:
    case OMBD_JOINT_REVOLUTE:
    case OMBD_JOINT_PRISMATIC:
    case OMBD_JOINT_SPHERICAL:
    {
        // Which of x, y, z, rx, ry, rz each kind constrains.
        bool z     = kind != OMBD_JOINT_PRISMATIC;
        bool rxy   = kind != OMBD_JOINT_SPHERICAL;
        bool rz    = kind == OMBD_JOINT_LOCK || kind == OMBD_JOINT_PRISMATIC;
        auto mate  = chrono_types::make_shared<ChLinkMateGeneric>( true, true, z, rxy, rxy, rz );
        mate->Initialize( f, b, frame );
        link = mate;
        break;
    }
    case OMBD_JOINT_UNIVERSAL:
    {
        auto universal = chrono_types::make_shared<ChLinkUniversal>();
        universal->Initialize( b, f, frame );
        link = universal;
        break;
    }
    case OMBD_JOINT_DISTANCE:
    {
        auto distance = chrono_types::make_shared<ChLinkDistance>();
        distance->Initialize( b, f, false, frame.GetPos(), q );
        link = distance;
        break;
    }
    }
    Ombd_pushJoint( model, name, kind, base, follower, frame, link );
}

void Ombd_addDrivenJoint( OmbdModel *model, const char *name, OmbdJointKind kind, int base, int follower,
                          const ChFramed &frame, OmbdLevel level, OmbdSignal source )
{
    std::shared_ptr<ChLinkMotor> motor;
    if ( kind == OMBD_JOINT_REVOLUTE )
    {
        switch ( level )
        {
        case OMBD_LEVEL_POS:    motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();  break;
        case OMBD_LEVEL_VEL:    motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();  break;
        case OMBD_LEVEL_EFFORT: motor = chrono_types::make_shared<ChLinkMotorRotationTorque>(); break;
        default:                break;
        }
    }
    else if ( kind == OMBD_JOINT_PRISMATIC )
    {
        switch ( level )
        {
        case OMBD_LEVEL_POS:    motor = chrono_types::make_shared<ChLinkMotorLinearPosition>(); break;
        case OMBD_LEVEL_VEL:    motor = chrono_types::make_shared<ChLinkMotorLinearSpeed>();    break;
        case OMBD_LEVEL_EFFORT: motor = chrono_types::make_shared<ChLinkMotorLinearForce>();    break;
        default:                break;
        }
    }
    // ombdc refuses every other kind and level, so this is a bug in the emitter.
    if ( !motor ) throw std::runtime_error( std::string( "no Chrono motor for joint " ) + name );

    const OmbdModel *m        = model;
    auto             function = chrono_types::make_shared<ChFunctionLambda>();
    function->SetFunction( [m, source]( double t ) { return source( m, t ); } );
    motor->SetMotorFunction( function );
    motor->Initialize( model->bodies[ follower ], model->bodies[ base ], frame );
    Ombd_pushJoint( model, name, kind, base, follower, frame, motor );
    model->joints.back().driven = true;
    model->joints.back().level  = level;
}

void Ombd_addTsda( OmbdModel *model, const char *name, int body1, int body2, const ChVector3d &p1, const ChVector3d &p2,
                   double rate, double damping, double free )
{
    // Chrono's linear TSDA is the IR's law, sign for sign: -k (l - l0) - r l'.
    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->Initialize( model->bodies[ body1 ], model->bodies[ body2 ], false, p1, p2 );
    tsda->SetRestLength( free );
    tsda->SetSpringCoefficient( rate );
    tsda->SetDampingCoefficient( damping );
    tsda->IsStiff( true );               // its Jacobians go to HHT's Newton steps
    tsda->SetName( name );
    model->system.AddLink( tsda );

    OmbdForce force;
    force.name  = name;
    force.body1 = body1;
    force.body2 = body2;
    force.link  = tsda;
    model->forces.push_back( force );
}

ChVector3d Ombd_pointPos( const OmbdModel *model, int body, const ChVector3d &local )
{
    return model->bodies[ body ]->TransformPointLocalToParent( local );
}

ChVector3d Ombd_pointVel( const OmbdModel *model, int body, const ChVector3d &local )
{
    return model->bodies[ body ]->PointSpeedLocalToParent( local );
}

ChVector3d Ombd_pointAcc( const OmbdModel *model, int body, const ChVector3d &local )
{
    return model->bodies[ body ]->PointAccelerationLocalToParent( local );
}

double Ombd_dof( const OmbdModel *model, int index, OmbdLevel level )
{
    const OmbdJoint &joint = model->joints[ index ];
    const ChBody    &f     = *model->bodies[ joint.follower ];
    const ChBody    &b     = *model->bodies[ joint.base ];

    // Frame 1 rides on the follower, frame 2 on the base, coincident at assembly.
    ChFramed   frame1 = joint.link->GetFrame1Abs();
    ChFramed   frame2 = joint.link->GetFrame2Abs();
    ChVector3d z      = frame2.GetRotMat().GetAxisZ();
    ChVector3d w2     = b.GetAngVelParent();
    ChVector3d a2     = b.GetAngAccParent();
    ChVector3d zDot   = w2.Cross( z );
    ChVector3d zDdot  = a2.Cross( z ) + w2.Cross( zDot );

    if ( joint.kind == OMBD_JOINT_REVOLUTE )
    {
        ChVector3d w = f.GetAngVelParent() - w2;
        ChVector3d a = f.GetAngAccParent() - a2;
        switch ( level )
        {
        case OMBD_LEVEL_POS:
        {
            ChMatrix33d r = frame2.GetRotMat().transpose() * frame1.GetRotMat();
            return atan2( r( 1, 0 ), r( 0, 0 ) );
        }
        case OMBD_LEVEL_VEL: return w.Dot( z );
        case OMBD_LEVEL_ACC: return a.Dot( z ) + w.Dot( zDot );
        default:             return 0;
        }
    }

    // Prismatic: s = r . z, with r from frame 2's origin to frame 1's.
    ChVector3d local1 = joint.link->GetFrame1Rel().GetPos();
    ChVector3d local2 = joint.link->GetFrame2Rel().GetPos();
    ChVector3d r      = frame1.GetPos() - frame2.GetPos();
    ChVector3d v      = f.PointSpeedLocalToParent( local1 ) - b.PointSpeedLocalToParent( local2 );
    ChVector3d a      = f.PointAccelerationLocalToParent( local1 ) - b.PointAccelerationLocalToParent( local2 );
    switch ( level )
    {
    case OMBD_LEVEL_POS: return r.Dot( z );
    case OMBD_LEVEL_VEL: return v.Dot( z ) + r.Dot( zDot );
    case OMBD_LEVEL_ACC: return a.Dot( z ) + 2 * v.Dot( zDot ) + r.Dot( zDdot );
    default:             return 0;
    }
}

// The angle between two directions, rad; robust near 0 and pi.
static double Ombd_angleBetween( const ChVector3d &a, const ChVector3d &b )
{
    return atan2( a.Cross( b ).Length(), a.Dot( b ) );
}

// The angle of the rotation that takes frame 2's axes to frame 1's, rad.
static double Ombd_rotationAngle( const ChMatrix33d &r1, const ChMatrix33d &r2 )
{
    ChMatrix33d r   = r2.transpose() * r1;
    double      sx  = r( 2, 1 ) - r( 1, 2 );
    double      sy  = r( 0, 2 ) - r( 2, 0 );
    double      sz  = r( 1, 0 ) - r( 0, 1 );
    double      sin = 0.5 * sqrt( sx * sx + sy * sy + sz * sz );
    double      cos = 0.5 * ( r( 0, 0 ) + r( 1, 1 ) + r( 2, 2 ) - 1 );
    return atan2( sin, cos );
}

void Ombd_drift( const OmbdModel *model, int index, double *pos, double *rot )
{
    const OmbdJoint &joint = model->joints[ index ];
    *pos = 0;
    *rot = 0;

    if ( joint.kind == OMBD_JOINT_DISTANCE )
    {
        const ChLinkDistance *distance = static_cast<const ChLinkDistance *>( joint.link.get() );
        *pos = fabs( distance->GetCurrentDistance() - distance->GetImposedDistance() );
        return;
    }

    ChFramed    frame1 = joint.link->GetFrame1Abs();
    ChFramed    frame2 = joint.link->GetFrame2Abs();
    ChMatrix33d r1     = frame1.GetRotMat();
    ChMatrix33d r2     = frame2.GetRotMat();
    ChVector3d  gap    = frame1.GetPos() - frame2.GetPos();

    switch ( joint.kind )
    {
    case OMBD_JOINT_LOCK:
        *pos = gap.Length();
        *rot = Ombd_rotationAngle( r1, r2 );
        break;
    case OMBD_JOINT_REVOLUTE:
        // The axes stay parallel; the angle about them is the free DOF.
        *pos = gap.Length();
        *rot = Ombd_angleBetween( r1.GetAxisZ(), r2.GetAxisZ() );
        break;
    case OMBD_JOINT_PRISMATIC:
    {
        // The gap off the axis, and any turn at all (rz is held too).
        ChVector3d z = r2.GetAxisZ();
        *pos = ( gap - z * gap.Dot( z ) ).Length();
        *rot = Ombd_rotationAngle( r1, r2 );
        break;
    }
    case OMBD_JOINT_SPHERICAL:
        *pos = gap.Length();
        break;
    case OMBD_JOINT_UNIVERSAL:
        // Frame 1 is the base: its x pin stays square to the follower's y pin.
        *pos = gap.Length();
        *rot = fabs( Ombd_angleBetween( r1.GetAxisX(), r2.GetAxisY() ) - CH_PI_2 );
        break;
    case OMBD_JOINT_DISTANCE:
        break;
    }
}

bool Ombd_startAccelerations( OmbdModel *model )
{
    for ( const OmbdJoint &joint : model->joints )
    {
        if ( joint.driven && ( joint.level == OMBD_LEVEL_POS || joint.level == OMBD_LEVEL_VEL ) ) return false;
    }

    // Chrono's acceleration-level assembly finds them by finite differences,
    // which moves the state a little: keep the accelerations, and put the
    // positions and velocities back exactly.
    ChSystem &system = model->system;
    system.Setup();
    system.Update();
    ChState      x( system.GetNumCoordsPosLevel(), &system );
    ChStateDelta v( system.GetNumCoordsVelLevel(), &system );
    ChStateDelta a( system.GetNumCoordsVelLevel(), &system );
    double       t = 0;
    system.StateGather( x, v, t );
    system.DoAssembly( AssemblyAnalysis::Level::ACCELERATION );
    system.StateGatherAcceleration( a );
    system.StateScatter( x, v, t, UpdateFlags::UPDATE_ALL_NO_VISUAL );
    system.StateScatterAcceleration( a );
    return true;
}

int Ombd_findJoint( const OmbdModel *model, const char *name )
{
    for ( size_t i = 0 ; i < model->joints.size() ; i++ )
    {
        if ( strcmp( model->joints[i].name, name ) == 0 ) return (int)i;
    }
    return -1;
}

bool Ombd_setInitial( OmbdModel *model, int index, double value )
{
    const OmbdJoint &joint = model->joints[ index ];
    if ( joint.kind != OMBD_JOINT_REVOLUTE && joint.kind != OMBD_JOINT_PRISMATIC ) return false;
    if ( joint.follower == 0 ) return false;

    ChBody    &f      = *model->bodies[ joint.follower ];
    ChFramed   frame2 = joint.link->GetFrame2Abs();
    ChVector3d origin = frame2.GetPos();
    ChVector3d z      = frame2.GetRotMat().GetAxisZ();

    if ( joint.kind == OMBD_JOINT_REVOLUTE )
    {
        ChQuaterniond turn;
        turn.SetFromAngleAxis( value, z );
        f.SetPos( origin + turn.Rotate( f.GetPos() - origin ) );
        f.SetRot( turn * f.GetRot() );
    }
    else
    {
        f.SetPos( f.GetPos() + z * value );
    }

    // The motor of a driven DOF would fight this, and other joints on the
    // follower may now be violated: let Chrono close them.
    model->system.DoAssembly( AssemblyAnalysis::Level::POSITION );
    return true;
}
