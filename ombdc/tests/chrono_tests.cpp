// chrono_tests.cpp -- tests of the Chrono back end's emitter (Unreal.md U20, U22).
//
// Each case is a model lowered to the IR and written as its three files --
// the engine layer's header and source, then the adapter -- as `ombdc
// --backend chrono --adapter` prints them. A passing case lists lines the
// files must contain, each whole, and every file of the engine layer must
// depend on Chrono alone (U22). A refused case gives a fragment of
// tryCheckChrono's message. The goldens are the whole output for Pendulum,
// SliderCrank, SpringMass and SpinUp. Compiling and running the files against
// Chrono is the job of backends/chrono/m1.bat, m2.bat and m3.bat.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../backends/chrono/chrono_backend.h"
#include "unit_test.h"

// Every file, the adapter's too, as `ombdc --backend chrono --adapter`
// prints them; the caller frees it.
static char *test_chronoFile( const IrModel *ir, const char *sources )
{
    uint32_t size = IrModel_formatChronoAll( ir, sources, true, NULL, 0 );
    char    *file = (char *)malloc( (size_t)size + 1 );
    IrModel_formatChronoAll( ir, sources, true, file, size + 1 );
    return file;
}

//////////////////////////////////////////////////////////////////////////////
// Models the back end writes
//////////////////////////////////////////////////////////////////////////////

struct ChronoCase
{
    const char *text;
    const char *lines;           // lines the file must hold, separated by '\n'
};

static ChronoCase chronoCases[] =
{
    // a joint's load (D241): on the right-hand body, which is a mate's or motor's body 1 and a
    // distance's body 2; an effort motor's driver goes with it, whatever order they are written in
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: spherical, at: (0, 0, 0);\nd: distance, (0, 0, 0), (0, 0, 1);\nk: revolute, at: (0, 0, 0), axis: [0, 1, 0];\np: prismatic, at: (0, 0, 0), axis: [0, 1, 0];\n"
      "bodies { e " TEST_IR_BODY " f " TEST_IR_BODY " }\nassembly { world <j> a; world <d> b; world <k> e; world <p> f; }\n"
      "k.angle.torque <- 3 N-m;\np.disp.force <- 4 N;\n}\n"
      "simulation { outputs { j.force; d.force; d.torque; k.force; k.torque; p.force; p.torque; } }",
      "    s->s3 = jointForce( *model->j, 1 );\n"
      "    s->s4 = jointForce( *model->d, 2 );\n"
      "    s->s5 = jointTorque( *model->d, 2 );\n"
      "    s->s6 = jointForce( *model->k, 1 );\n"
      "    s->s7 = jointTorque( *model->k, 1, s->s1 );\n"
      "    s->s8 = jointForce( *model->p, 1, s->s2 );\n"
      "    s->s9 = jointTorque( *model->p, 1 );\n"
      "void Signals_evaluateLoads( const Model *model, double t, Signals *s )\n"
      "    Signals_evaluateLoads( model, t, &s );" },

    // a load (D242), and vectors
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nw: load, at: (0, 1, 2);\nassembly { a <w> b; }\nu: open;\nw.force <- u * [0, 1, u] N;\nx = a.cg.vel \\. b.cg.vel;\ny = a.cg.vel \\x b.cg.vel;\n}\nsimulation { outputs { x; y; } }",
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> w;  // load, a -> b\n"
      "    std::shared_ptr<chrono::ChLoadContainer> loads;\n"
      "// w.force <- #5\n"
      "    s->s4 = ChVector3d( s->s2, s->s3, s->s1 );\n"
      "    s->s5 = s->s1 * s->s4;\n"
      "    s->s8 = s->s6.Dot( s->s7 );  // x\n"
      "    s->s11 = s->s9.Cross( s->s10 );  // y\n"
      "    *torque = ChVector3d( 0, 0, 0 );\n"
      "    model->w = chrono_types::make_shared<AppliedLoad>( model, model->a, model->b, ChVector3d( 0, 1, 2 ), Load_0 );\n"
      "    model->loads->Add( model->w );" },

    // a TSDA whose spring is a curve (D243), and a table that goes on past its ends beside one that doesn't
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nq = map { in l: [1, 2] m; out f: [-5, 0] N; edges: extrapolate; }\nr = map { in l: [1, 3] m; out f: [-5, 0] N; }\n"
      "c: TSDA, force: q, damping: 7 N-s/m, p1: (0, 0, 1), p2: (0, 0, 0);\nd: TSDA, force: r, p1: (0, 0, 1), p2: (0, 0, 0);\nassembly { world <c> a; world <d> b; }\n}",
      "    static const double curve[2][2] = { { 1, 2 }, { -5, 0 } };\n"
      "    return Map_extrapolate( curve[0], curve[1], 2, length );\n"
      "    return Map_curve( curve[0], curve[1], 2, length );\n"
      "    model->c->RegisterForceFunctor( chrono_types::make_shared<CurvedSpring>( Spring_0, 7 /* N s/m */ ) );\n"
      "    model->d->RegisterForceFunctor( chrono_types::make_shared<CurvedSpring>( Spring_1, 0 /* N s/m */ ) );\n"
      "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );" },

    // a TSDA whose damper is a curve (D245) is a load. Its forces go in by length and then speed, whichever axis came first
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nq = map { in v: [-1, 0, 1] m/s; in l: [1, 2] m, edges: clamp; out f: [[-5, -6 ; 0, 0 ; 7, 8]] N; edges: extrapolate; }\n"
      "c: TSDA, rate: 3 N/m, free: 2 m, damping: q, p1: (0, 0, 1), p2: (0, 0, 0);\nassembly { world <c> a; }\n}",
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> c;  // TSDA, world -> a\n"
      "double Spring_0( double length ) { return 3 * ( length - 2 ); }\n"
      "const double Shock_0_lengths[] = { 1, 2 };\n"
      "const double Shock_0_speeds[] = { -1, 0, 1 };\n"
      "const double Shock_0_forces[] =\n{\n    -5, 0, 7,\n    -6, 0, 8,\n};\n"
      "const ShockCurve Shock_0 = { Shock_0_lengths, Shock_0_speeds, Shock_0_forces, 2, 3, false, true };\n"
      "    model->loads->Add( model->c );" },

    // a body's inertia is its diagonal, then xy xz yz; the world is body 0
    { "system s { units: m; axes: FLU;\nbodies { a { mass: 2 kg; cg: (1, 2, 3); inertia: [[1 4 5; 4 2 6; 5 6 3]] kg-m2; } }\n}",
      "namespace s {\n"
      "    std::shared_ptr<chrono::ChBody> world;\n"
      "    std::shared_ptr<chrono::ChBody> a;\n"
      "    model->world->SetFixed( true );\n"
      "    model->a = chrono_types::make_shared<ChBody>();\n"
      "    model->a->SetName( \"a\" );\n"
      "    model->a->SetMass( 2 );\n"
      "    model->a->SetInertia( ChMatrix33d( ChVector3d( 1, 2, 3 ), ChVector3d( 4, 5, 6 ) ) );\n"
      "    model->a->SetPos( ChVector3d( 1, 2, 3 ) );\n"
      "    system.AddBody( model->a );" },

    // gravity in build(); the simulation's numbers in the adapter's description, in SI
    { "gravity: [0, 0, -9.81] m/s2;\nsystem s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n}\n"
      "simulation { horizon: 2 s; outputs { update: 50 Hz; j.angle.pos; } }",
      "    system.SetGravitationalAcceleration( ChVector3d( 0, 0, -9.81 ) );\n"
      "    2,  // horizon, s (0: none given)\n"
      "    0.02,  // output period, s (0: none given)\n"
      "    s::outputCount, s::outputNames,\n"
      "const char *const jointNames[] = { \"j.angle\" };\n"
      "    values[0] = dof( *m.j, *m.world, *m.a, true, LEVEL_POS );" },

    // each joint kind, with its base and follower; Chrono's body 1 is the follower but a distance's
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: distance, (0, 0, 0), (0, 0, 2);\n"
      "assembly { a <j> b; world <lock> a; }\n}",
      "#include \"chrono/physics/ChLinkMate.h\"\n"
      "#include \"chrono/physics/ChLinkDistance.h\"\n"
      "    std::shared_ptr<chrono::ChLinkDistance> j;  // distance, a -> b\n"
      "    model->j = chrono_types::make_shared<ChLinkDistance>();\n"
      "    model->j->Initialize( model->a, model->b, false, ChVector3d( 0, 0, 0 ), ChVector3d( 0, 0, 2 ) );\n"
      "    model->lock = chrono_types::make_shared<ChLinkMateGeneric>( true, true, true, true, true, true );\n"
      "    model->lock->Initialize( model->a, model->world, ChFramed( ChVector3d( 0, 0, 0 ), ChMatrix33d( ChVector3d( 1, 0, 0 ), ChVector3d( 0, 1, 0 ), ChVector3d( 0, 0, 1 ) ) ) );\n"
      "    model->lock->SetName( \"lock\" );\n"
      "    worstDrift( *m.j, JOINT_DISTANCE, pos, rot );\n"
      "    worstDrift( *m.lock, JOINT_LOCK, pos, rot );" },

    // a driven joint becomes a motor, fed by a compiled signal; a motion driver leaves start() empty
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "w = 2 rad/s;\nj.angle.pos <- 0.1 rad * sin(w * time);\n}",
      "    double     s2;  // w: 2\n"
      "    double     s3;  // time, s\n"
      "    double     s4;  // #2 * #3\n"
      "    double     s5;  // sin( #4 )\n"
      "    double     s6;  // #1 * #5  -> j.angle.pos\n"
      "    s->s1 = 0.1;\n"
      "    s->s2 = 2;  // w\n"
      "    s->s3 = t;\n"
      "    s->s4 = s->s2 * s->s3;\n"
      "    s->s5 = sin( s->s4 );\n"
      "    s->s6 = s->s1 * s->s5;\n"
      "double Driver_0( const Model *model, double t )\n"
      "    return s->s6;\n"
      "    std::shared_ptr<chrono::ChLinkMotorRotationAngle> j;  // revolute, world -> a; driven at .pos\n"
      "    model->j = chrono_types::make_shared<ChLinkMotorRotationAngle>();\n"
      "    driver0->SetFunction( [model]( double t ) { return Driver_0( model, t ); } );\n"
      "    model->j->SetMotorFunction( driver0 );\n"
      "    model->j->Initialize( model->a, model->world, ChFramed( ChVector3d( 0, 0, 0 ), ChMatrix33d( ChVector3d( 1, 0, 0 ), ChVector3d( 0, 0, -1 ), ChVector3d( 0, 1, 0 ) ) ) );\n"
      "    // j.angle.pos <- may ask for a position or speed the model isn't at,\n"
      "    (void)system;" },

    // an effort driver on a prismatic; min and max are fmin and fmax; start() computes the accelerations
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: prismatic, at: (0, 0, 0), axis: [0, 0, 1];\nassembly { world <j> a; }\n"
      "j.disp.force <- max(2 N, -1 N/s * time);\n}",
      "    s->s5 = fmax( s->s1, s->s4 );\n"
      "    model->j = chrono_types::make_shared<ChLinkMotorLinearForce>();\n"
      "    model->j->Initialize( model->a, model->world, ChFramed( ChVector3d( 0, 0, 0 ), ChMatrix33d( ChVector3d( 1, 0, 0 ), ChVector3d( 0, 1, 0 ), ChVector3d( 0, 0, 1 ) ) ) );\n"
      "    system.DoAssembly( AssemblyAnalysis::Level::ACCELERATION );\n"
      "        if ( strcmp( joint, \"j\" ) == 0 )\n"
      "            setInitial( instance->system, *m.j, *m.a, false, value );" },

    // readings: a DOF, a point on a body in the body's frame, and a point output as three columns
    { "system s { units: m, s; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, -1); inertia: diag(1, 1, 1) kg-m2; tip = (0, 0, -2); } }\n"
      "j: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n}\n"
      "simulation { horizon: 2 s; outputs { update: 50 Hz; j.angle.vel; a.tip.vel.x; a.cg.pos; } }",
      "    s->s1 = dof( *model->j, *model->world, *model->a, true, LEVEL_VEL );\n"
      "    s->s2 = model->a->PointSpeedLocalToParent( ChVector3d( 0, 0, -1 ) );\n"
      "    s->s3 = s->s2.x();\n"
      "    s->s4 = model->a->TransformPointLocalToParent( ChVector3d( 0, 0, 0 ) );\n"
      "    values[0] = s.s1;\n"
      "    values[1] = s.s3;\n"
      "    values[2] = s.s4.x();\n"
      "    values[3] = s.s4.y();\n"
      "    values[4] = s.s4.z();\n"
      "const int outputCount = 5;\n"
      "const char *const outputNames[outputCount] = { \"j.angle.vel\", \"a.tip.vel.x\", \"a.cg.pos.x\", \"a.cg.pos.y\", \"a.cg.pos.z\" };\n"
      "        s::outputs( &instance->model, instance->system.GetChTime(), values );" },

    // names become C++ identifiers: a keyword gets a '_', and a repeated name a "_2"
    { "system s { units: m; axes: FLU;\nbodies { new " TEST_IR_BODY " b " TEST_IR_BODY " }\nassembly { world <lock> new; new <lock> b; }\n}",
      "    std::shared_ptr<chrono::ChBody> new_;\n"
      "    std::shared_ptr<chrono::ChLinkMateGeneric> lock;  // lock, world -> new\n"
      "    std::shared_ptr<chrono::ChLinkMateGeneric> lock_2;  // lock, new -> b\n"
      "    model->new_->SetName( \"new\" );\n"
      "    model->lock_2->SetName( \"lock\" );" },

    // the driveline (U23): shafts, a tie, a gearbox whose ratio Chrono takes upside down, an engine's map and load, an input
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ng: " TEST_GEARBOX "\nu: open;\nbodies { a " TEST_IR_BODY " }\n"
      "j: revolute, at: (0, 0, 0), axis: [1, 0, 0];\nassembly { world <lock> e.case <fixed> g.case; world <j> a; e.crank <shaft> g.input; g.output <shaft> a; }\n"
      "e.throttle <- u;\ng.gear <- R;\nw = e.crank.speed;\n}\nsimulation { outputs { w; } }",
      "#include \"chrono/physics/ChShaftsGearbox.h\"\n"
      "    std::shared_ptr<chrono::ChBody> e_case;\n"
      "    std::shared_ptr<chrono::ChShaft> e_crank;\n"
      "    std::shared_ptr<chrono::ChShaftBodyRotation> g_output_a;  // g_output turns with a\n"
      "    std::shared_ptr<chrono::ChShaftsGearbox> g;  // in R: e_crank -> g_output\n"
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> e;  // the engine's torque on e_crank\n"
      "    double u = 0;\n"
      "    s->s1 = model->u;  // u\n"
      "    s->s2 = model->e_crank->GetPosDt() - model->e_case->GetAngVelLocal().Dot( ChVector3d( 1, 0, 0 ) );  // w\n"
      "// e.torque: the map q, N m, over throttle and spin (rad/s); e.throttle <- #1\n"
      "    static const double columns[] = { 0, 100 };\n"
      "    static const double values[]  = { 0, -1,  10, 0 };\n"
      "    return Map_lookup( rows, 2, columns, 2, values, s->s1, spin );\n"
      "    model->e_crank->SetInertia( 0.1 );  // kg m2\n"
      "    model->g_output->SetInertia( 1e-06 );  // kg m2: massless, but Chrono ignores a zero (U23)\n"
      "    system.AddShaft( model->g_output );\n"
      "    model->g_output_a->Initialize( model->g_output, model->a, ChVector3d( 1, 0, 0 ) );\n"
      "    // g in R: input = -3 output, relative to g.case. Chrono's ratio is output over input.\n"
      "    model->g->Initialize( model->e_crank, model->g_output, model->g_case, axis0 );\n"
      "    model->g->SetTransmissionRatio( 1 / ( -3.0 ) );\n"
      "    model->e = chrono_types::make_shared<EngineLoad>( model, model->e_crank, model->e_case, ChVector3d( 1, 0, 0 ), Engine_0 );\n"
      "    model->loads->Add( model->e );\n"
      "const char *const inputNames[] = { \"u\" };\n"
      "    1, inputNames,\n"
      "    instance->model.u = values[0];" },

    // the map's spin may come first (D160), and an input's name may be taken
    { "system s { units: m, kg, s; axes: FLU;\nq = map { in w: [0, 100] rad/s; in t: [0, 1]; out T: [[0, 1 ; 2, 3]] N-m; }\ne: " TEST_ENGINE "\nloads: open;\n"
      "e.throttle <- loads;\n}",
      "    double loads = 0;\n"
      "    std::shared_ptr<chrono::ChLoadContainer> loads_2;\n"
      "    return Map_lookup( rows, 2, columns, 2, values, spin, s->s1 );\n"
      "    model->loads_2->Add( model->e );" },

    // a differential (U25): its own shafts and gears in a struct, built from the shafts it joins, its case and both axes
    { "system s { units: m, kg, s; axes: FLU;\nDifferential: " TEST_DIFF "\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\n"
      "assembly { world <lock> Differential.case; world <j> a; Differential.left <shaft> a; }\n}",
      "#include \"chrono/physics/ChShaftBodyConstraint.h\"\n"
      "#include \"chrono/physics/ChShaftsPlanetary.h\"\n"
      "struct Differential\n"
      "    Differential Differential_;  // Differential_input -> Differential_left, Differential_right\n"
      "#include <string>\n"
      "    d->relative      = Differential_gear( system, d->pinion, input, d->caseInput, -1, 1, -1 );\n"
      "    // Differential: left + right = 2 input / 4, relative to Differential.case, which takes the reaction\n"
      "    Differential_build( system, &model->Differential_, \"Differential\", model->Differential_input, model->Differential_left, model->Differential_right, model->Differential_case,\n"
      "                        ChVector3d( 1, 0, 0 ), ChVector3d( 0, 1, 0 ), 4 );" },

    // a torque converter (U26) with no engine: its law and curves, the map's search but not its two-axis lookup
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nb = map { in s: [0.5]; out f: [30] rad/s-N^0.5-m^0.5; }\nc: " TEST_TC( "coast_capacity: b; " ) "\n"
      "assembly { world <lock> c.case; }\n}",
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> c;  // the torque converter between c_pump and c_turbine\n"
      "void Map_locate( const double *grid, int count, double x, int *i, int *j, double *f )\n"
      "struct ConverterLoad : public ChLoadCustomMultiple\n"
      "const double Converter_0_capacity[2][2] = { { 0, 0.8 }, { 10, 20 } };\n"
      "const double Converter_0_coast_capacity[2][1] = { { 0.5 }, { 30 } };\n"
      "const double Converter_0_torque_ratio[2][2] = { { 0, 0.8 }, { 2, 1 } };\n"
      "    model->c = chrono_types::make_shared<ConverterLoad>( model->c_pump, model->c_turbine, model->c_case, ChVector3d( 1, 0, 0 ),\n"
      "        ConverterCurve{ Converter_0_coast_capacity[0], Converter_0_coast_capacity[1], 1 },\n"
      "    model->loads->Add( model->c );" },

    // a brake with no driveline (U27): the friction core and its load, with a fresh Jacobian at every iteration
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nd: brake, capacity: 5 N-m;\nu: open;\n"
      "assembly { world <j> a <d> world; }\nd.cmd <- u;\n}",
      "#include \"chrono/physics/ChLoadContainer.h\"\n"
      "    // Brakes: wheel -> carrier.\n"
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> d;  // a -> world\n"
      "// bodies, joints, force elements and brakes. Its drivers read `model` as the system runs.\n"
      "// or a brake or clutch may fail to converge as it starts to slip (U27).\n"
      "struct StickSlip\n"
      "struct BrakeLoad : public ChLoadCustomMultiple\n"
      "double Brake_0( const Model *model, double t )\n"
      "    return s->s1;\n"
      "    system.Add( model->loads );\n"
      "    model->d = chrono_types::make_shared<BrakeLoad>( model, model->a, model->world, ChVector3d( 0, 1, 0 ), 5 /* N m */, Brake_0 );\n"
      "    model->loads->Add( model->d );\n"
      "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );" },

    // a lock-up clutch (U27) is named after its converter, and its law follows the converter's
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "lockup: { capacity: 400 N-m; } " ) "\nc.lockup <- true;\nassembly { world <lock> c.case; }\n}",
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> c_lockup;  // the lock-up clutch between c_pump and c_turbine\n"
      "struct ClutchLoad : public ChLoadCustomMultiple\n"
      "// c.lockup <- #1\n"
      "double Clutch_0( const Model *model, double t )\n"
      "    // c's lock-up: c_pump to c_turbine, up to its capacity\n"
      "    model->c_lockup = chrono_types::make_shared<ClutchLoad>( model, model->c_pump, model->c_turbine, 400 /* N m */, Clutch_0 );\n"
      "    model->loads->Add( model->c_lockup );" },

    // an undefined signal (D73): the default stands in, and with none the run stops, even through max, which drops a NaN
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "w = j.angle.vel;\nx = w / w, default: 0;\nz = max(w / w, 1);\n}\nsimulation { outputs { x; z; } }",
      "#include <stdexcept>\n"
      "void Signal_require( double value, const char *name, double t )\n"
      "    s->s4 = isfinite( s->s2 ) ? s->s2 : s->s3;  // x\n"
      "    s->s7 = s->s5 > s->s6 || isnan( s->s5 ) ? s->s5 : s->s6;  // z\n"
      "    Signal_require( s->s7, \"z\", t );\n"
      "    catch ( const std::exception &error )\n"
      "        return fail( error );" },

    // a bushing (U24): a generated load between its two bodies, with no signals to evaluate
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nm: bushing, frame: <[ (0, 0, 1), <1> ]>, stiffness: [| 1 2 3 N/m ; 4 5 6 N-m/rad |];\n"
      "assembly { a <m> b; }\n}",
      "#include \"chrono/physics/ChLoadContainer.h\"\n"
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> m;  // bushing, a -> b\n"
      "    std::shared_ptr<chrono::ChLoadContainer> loads;\n"
      "struct BushingLoad : public ChLoadCustomMultiple\n"
      "    system.Add( model->loads );\n"
      "        ChVector3d( 1, 2, 3 ) /* N/m */,\n"
      "        ChVector3d( 4, 5, 6 ) /* N m/rad */,\n"
      "        ChVector3d( 0, 0, 0 ) /* N s/m */,\n"
      "    model->loads->Add( model->m );" },

    // an fsm (U28): its state in the model, its outputs by state, its guards, and a step() that the adapter calls; two true guards stop the run (D157)
    { "system s { units: m, kg, s; axes: FLU;\nf: fsm { inputs { x: m; b: bool; c: bool; } outputs { on: bool; y: mm; } update: 50 Hz; initial: q;\n"
      "states { p { on: true; y: 2; when not (b or 3 mm >= x) and x != 1 -> q; when true -> p; } q { y: 1 m; on: false; when b == c -> p; } } }\n"
      "f.x <- f.y;\nf.b <- true;\nf.c <- f.on;\n}\nsimulation { outputs { update: 1 s; f.on; f.y; } }",
      "//     step( system, &model, h );       // not DoStepDynamics: the controllers' samples split it\n"
      "#include <stdexcept>\n"
      "    int f = 1;  // its state: 0 p, 1 q\n"
      "    long long samples[1] = {};\n"
      "void step( chrono::ChSystem &system, Model *model, double h );\n"
      "// f's outputs, by its state: on, y\n"
      "const double Fsm_0_outputs[2][2] =\n"
      "    { 1, 0.002 },  // p\n"
      "    s->s2 = Fsm_0_outputs[model->f][1];\n"
      "int Controller_0( const Signals &s, int state, double t )\n"
      "        static const char *const texts[]   = { \"not (b or 3 mm >= x) and x != 1\", \"true\" };\n"
      "        static const int         targets[] = { 1, 0 };\n"
      "        const bool               guards[]  = { ( !( ( s.s3 != 0 ) || ( s.s2 <= 0.003 ) ) ) && ( s.s2 != 1 ), true };\n"
      "        return Fsm_take( \"f\", \"p\", state, guards, texts, targets, 2, t );\n"
      "    due[0] = Sample_isDue( &model->samples[0], 0.02, t );\n"
      "        int next = Controller_0( s, model->f, t );\n"
      "        if ( Controllers_sample( model, t ) ) restart( system );\n"
      "        s::step( instance->system, &instance->model, h );\n"
      "        return fail( error );" },

    // a transmission that follows a shift_logic (U28): a load that slips, on its shafts and one that rides on its case, and what a restart puts back
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 2: 1.5; 1: 3; R: -4; } capacity: 7 N-m; axis: [1, 0, 0]; " TEST_CASE " }\nl: shift_logic, speed: rpm, up: [60], down: [30], update: 20 ms;\n"
      "l.speed <- g.output.speed;\ng.gear <- l.gear;\n}",
      "#include \"chrono/physics/ChShaftBodyConstraint.h\"\n"
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> g;  // the transmission between g_input and g_output, which can slip\n"
      "    int l = 1;  // its gear\n"
      "#include <vector>\n"
      "    s->s1 = model->l;\n"
      "struct GearLoad : public ChLoadCustomMultiple\n"
      "    static const double ratios[] = { 3, 1.5 };  // of gear 1 on\n"
      "    return ratios[(int)s->s1 - 1];\n"
      "    all.push_back( &static_cast<GearLoad &>( *model->g ).friction );\n"
      "    static const double up[]   = { 6.283185307179586 };\n"
      "    return Shift_take( gear, s.s2, up, down, 1 );\n"
      "    case0Tie->Initialize( case0, model->g_case, ChVector3d( 1, 0, 0 ) );\n"
      "    model->g = chrono_types::make_shared<GearLoad>( model, model->g_input, model->g_output, case0, 7 /* N m */, Gear_0 );\n"
      "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );\n"
      "        if ( Controllers_sample( model, t ) ) restart( system, model );" },

    // two pids (U29): a sampled one's state in the model, taken in step(); a continuous one's integral on a shaft of its own, with its load
    { "system s { units: m, kg, s; axes: FLU;\n"
      "c: pid { input: rpm; output: kN; kp: 3; ki: 0.5; kd: 0.25; limits: -1 .. 2000 N; update: 10 ms; }\n"
      "d: pid { kp: 2; ki: 1; kd: 0; update: continuous; }\n"
      "u: open;\n"
      "c.setpoint <- 30 rpm;\n"
      "c.input <- 60 rpm;\n"
      "d.setpoint <- u;\n"
      "d.input <- time / 1 s;\n"
      "}\n"
      "simulation { outputs { update: 1 s; c.output; d.output; d.input; } }",
      "struct PidState\n"
      "    PidState c = PidState( 0 );  // a pid\n"
      "    std::shared_ptr<chrono::ChShaft> d;\n"
      "const PidGains Pid_0 = { 28647.88975654116, 4774.64829275686, 2387.32414637843, -1000, 2000 };\n"
      "const PidGains Pid_1 = { 2, 1, 0, -INFINITY, INFINITY };\n"
      "    s->s2 = model->c.output;\n"
      "    s->s8 = Pid_limit( Pid_1, Pid_1.kp * ( s->s1 - s->s7 ) + model->d->GetPosDt() );\n"
      "struct PidLoad : public ChLoadCustom\n"
      "double Pid_1_error( const Model *model, double t )\n"
      "    return s->s1 - s->s7;\n"
      "    if ( due[0] && Pid_take( Pid_0, 0.01, s.s4, s.s3, &model->c ) ) changed = true;\n"
      "    model->loads->Add( chrono_types::make_shared<PidLoad>( model, model->d, Pid_1, Pid_1_error ) );\n"
      "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );" },

    // with a driven motion, start() does nothing, and so a sample finds no accelerations either
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "f: fsm { inputs { t: s; } outputs { w: rad/s; } update: 1 ms; initial: a; states { a { w: 1; when t > 1 -> b; } b { w: 2; } } }\nf.t <- time;\nj.angle.vel <- f.w;\n}",
      "        Controllers_sample( model, t );      // a driven position or speed may jump: as at the start, no new accelerations" },

    // the files, by the root system's name
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\n}",
      "//// s_chrono.h\n"
      "//// s_chrono.cpp\n"
      "//// s_ombd.cpp\n"
      "#include \"s_chrono.h\"\n"
      "#include \"ombd_adapter.h\"\n"
      "    s::Model model;\n"
      "const int outputCount = 0;\n"
      "    0, nullptr,  // outputs: none" },

    // a tire's insert (U35): on the wheel, the opposite on the ground, and in what the tread grips with
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100, 120] mm; out force: [0, 0, 5] kN; edges: extrapolate; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ),
      "    TireParts tire0 = { model->w, model->t_belt, model->r,\n"
      "        ChVector3d( 0, 0, 0 ), ChVector3d( 0, 0, 1 ), Tire_0_insert };  // the ground's plane\n"
      "double Map_extrapolate( const double *grid, const double *values, int count, double x )\n"
      "// t's insert: the map q, N, over how far the tire is squashed at the wheel, m\n"
      "    static const double curve[2][3] = { { 0, 0.1, 0.12 }, { 0, 0, 5000 } };\n"
      "    PatchLoadOf<Real> press( const PatchState &was, const PatchPlaceOf<Real> &place, const Real &insert, PatchState *now ) const\n"
      "            if ( valueOf( whole ) > 0 ) press = pressure + insert / whole;\n"
      "                                std::static_pointer_cast<ChLoadable>( parts.wheel ) ),\n"
      "            load_Q.segment( 12, 3 ) = push.eigen();\n"
      "            load_Q.segment( 6, 3 )  = ( -push ).eigen();" },
    // a tire (U30): its hidden belt, the sidewall and the tread, and its ground's friction times mu_scale
    { TEST_TIRE_RIG( "q = map { in y: [-150, 0, 150] mm; out drop: [5, 0, 5] mm; }\n", TEST_GROUND, "(0, 0, 0.45)",
                     TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL "tread: { shear_stiffness: [6, 5] N/m3; mu_scale: 1.5; } profile: q; ", "x = t.slip_ratio, default: 0;" )
      "\nsimulation { outputs { x; } }",
      "    std::shared_ptr<chrono::ChBody> t_belt;\n"
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> t_sidewall;  // w -> the belt\n"
      "    std::shared_ptr<chrono::ChLoadCustomMultiple> t_tread;  // the belt -> r\n"
      "void placeTires( Model *model );\n"
      "    model->t_belt->SetMass( 18 );\n"
      "    model->t_belt->SetInertiaXX( ChVector3d( 1.5, 3, 1.5 ) );\n"
      "    TireParts tire0 = { model->w, model->t_belt, model->r,\n"
      "    TirePatch patch0 = { { 0.45, 0.3, 3, Tire_0_profile[0], Tire_0_profile[1] }, 240000 /* Pa */, { 6, 5 } /* N/m3 */, 1.2000000000000002 };  // its shape: radius, width and profile; pressure; bristles; friction\n"
      "    model->t_tread = chrono_types::make_shared<TreadLoad>( tire0, patch0, \"t\" );\n"
      "    model->loads->Add( model->t_tread );\n"
      "    hht->SetAbsTolerances( 1e-6, 1e-4 );    // of the accelerations, and of the joints' forces: below these, rounding decides whether a step converges (U30)\n"
      "    hht->SetJacobianUpdateMethod( ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION );\n"
      "            s::placeTires( &m );\n"
      "struct SidewallLoad : public ChLoadCustomMultiple\n"
      "struct TreadLoad : public ChLoadCustomMultiple\n"
      "    s->s1 = static_cast<const TreadLoad &>( *model->t_tread ).read().slip_ratio;" },
};

// U22: the engine layer depends on Chrono alone. In each <model>_chrono.h
// and <model>_chrono.cpp of `all`, with `//` comments stripped, no line
// names OMBD in any case, and every #include is a standard header, one of
// Chrono's, or the model's own header. Prints the lines that break it if
// `report`.
static bool test_chronoEngineOnly( const char *all, bool report )
{
    bool        pass   = true;
    bool        engine = false;
    const char *line   = all;
    while ( *line != '\0' )
    {
        const char *end    = strchr( line, '\n' );
        size_t      length = end != NULL ? (size_t)( end - line ) : strlen( line );
        if ( length >= 5 && memcmp( line, "//// ", 5 ) == 0 )
        {
            // A file's banner: is it the engine layer?
            engine = ( length >= 14 && memcmp( line + length - 9, "_chrono.h", 9 ) == 0 )
                  || ( length >= 16 && memcmp( line + length - 11, "_chrono.cpp", 11 ) == 0 );
        }
        else if ( engine )
        {
            size_t code = length;
            for ( size_t i = 0 ; i + 1 < length ; i++ )
            {
                if ( line[i] == '/' && line[i + 1] == '/' )
                {
                    code = i;
                    break;
                }
            }
            bool named = false;
            for ( size_t i = 0 ; i + 4 <= code && !named ; i++ )
            {
                named = ( line[i] | 0x20 ) == 'o' && ( line[i + 1] | 0x20 ) == 'm' && ( line[i + 2] | 0x20 ) == 'b' && ( line[i + 3] | 0x20 ) == 'd';
            }
            bool included = true;
            if ( code >= 10 && memcmp( line, "#include ", 9 ) == 0 )
            {
                const char *what = line + 9;
                size_t      size = code - 9;
                while ( size > 0 && what[size - 1] == ' ' ) size--;
                included = what[0] == '<'
                        || ( size >= 8 && memcmp( what, "\"chrono/", 8 ) == 0 )
                        || ( size >= 16 && memcmp( what, "\"chrono_vehicle/", 16 ) == 0 )     // Chrono's too (U38)
                        || ( size >= 11 && memcmp( what + size - 10, "_chrono.h\"", 10 ) == 0 );
            }
            if ( named || !included )
            {
                if ( report ) printf( "        not Chrono alone: %.*s\n", (int)length, line );
                pass = false;
            }
        }
        line += length;
        if ( *line == '\n' ) line++;
    }
    return pass;
}

// Each file's regions, one inside another, are all closed, by name, and hold something. A
// title has no quotes, which a compiler could take for the start of a literal.
static bool test_chronoRegions( const char *all, bool report )
{
    const char *titles[8];
    size_t      sizes[8];
    uint32_t    depth = 0;
    bool        empty = false;   // is the innermost one, so far?
    bool        pass  = true;
    for ( const char *line = all ; *line != '\0' ; )
    {
        const char *end    = strchr( line, '\n' );
        size_t      length = end != NULL ? (size_t)( end - line ) : strlen( line );
        const char *text   = line;
        while ( *text == ' ' ) text++;
        size_t size = length - (size_t)( text - line );
        bool   good = true;
        if ( size > 15 && memcmp( text, "#pragma region ", 15 ) == 0 )
        {
            good = depth < 8 && memchr( text, '\'', size ) == NULL && memchr( text, '"', size ) == NULL;
            if ( depth < 8 )
            {
                titles[ depth ]  = text + 15;
                sizes[ depth++ ] = size - 15;
            }
            empty = true;
        }
        else if ( size > 21 && memcmp( text, "#pragma endregion  // ", 22 ) == 0 )
        {
            good  = depth > 0 && !empty && sizes[ depth - 1 ] == size - 22 && memcmp( titles[ depth - 1 ], text + 22, size - 22 ) == 0;
            depth = depth > 0 ? depth - 1 : 0;
            empty = false;
        }
        else if ( size >= 5 && memcmp( text, "//// ", 5 ) == 0 ) good = depth == 0;
        else if ( size > 0 && !( size >= 2 && memcmp( text, "//", 2 ) == 0 ) ) empty = false;
        if ( !good )
        {
            if ( report ) printf( "        a region is wrong: %.*s\n", (int)length, line );
            pass = false;
        }
        line += length;
        if ( *line == '\n' ) line++;
    }
    return pass && depth == 0;
}

static void test_chronoCases( void )
{
    ut_beginModule( "Chrono back end" );
    for ( uint32_t i = 0 ; i < sizeof( chronoCases ) / sizeof( chronoCases[0] ) ; i++ )
    {
        ChronoCase *kase = &chronoCases[i];

        char shown[512];
        test_showText( shown, sizeof( shown ), kase->text );

        Unit     units[2];
        uint32_t count = test_makeModelUnits( units, kase->text );
        if ( count == 0 )
        {
            ut_reportTestResult( false, "%s", shown );
            continue;
        }

        Model        model;
        IrModel      ir;
        LoadError    error;
        BackendError backendError;
        bool         loaded;
        bool         lowered;
        bool         ok   = test_lower( units, count, &model, &ir, &error, &loaded, &lowered );
        bool         fine = ok && tryCheckChrono( &ir, &backendError );
        bool         pass = fine;
        char        *file = NULL;
        if ( fine )
        {
            file = test_chronoFile( &ir, "test.ombd" );
            for ( const char *line = kase->lines ; *line != '\0' ; )
            {
                const char *end    = strchr( line, '\n' );
                size_t      length = end != NULL ? (size_t)( end - line ) : strlen( line );
                if ( !test_hasLine( file, line, length ) )
                {
                    if ( pass ) printf( "        file:\n%s", file );
                    printf( "        missing: %.*s\n", (int)length, line );
                    pass = false;
                }
                line += length;
                if ( *line == '\n' ) line++;
            }
            if ( !test_chronoEngineOnly( file, true ) || !test_chronoRegions( file, true ) ) pass = false;
        }

        ut_reportTestResult( pass, "%s", shown );
        if ( !ok )        printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        else if ( !fine ) printf( "        refused: %s\n", backendError.message );

        free( file );
        if ( lowered ) IrModel_free( &ir );
        if ( loaded )  Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

// A law evaluates the signals it reads, and what they are worked out from, and the checked
// ones, whose failure ends a run (D73). It leaves the rest of the graph alone (U36).
static void test_chronoReads( void )
{
    const char *text = "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
                       "w = 2 rad/s;\nz = 7 * time;\nq = 1 / time;\nj.angle.pos <- w * time;\n}\nsimulation { outputs { z; q; } }";
    Unit         units[2];
    Model        model;
    IrModel      ir;
    LoadError    error;
    BackendError backendError;
    bool         loaded = false, lowered = false;
    uint32_t     count  = test_makeModelUnits( units, text );
    bool         ok     = count > 0 && test_lower( units, count, &model, &ir, &error, &loaded, &lowered ) && tryCheckChrono( &ir, &backendError );
    bool         used = false, checked = false, rest = true, whole = false;
    if ( ok )
    {
        char *file = test_chronoFile( &ir, "test.ombd" );
        whole      = strstr( file, " = 7;\n" ) != NULL;            // outputs() still reads them all
        char *law  = strstr( file, "double Driver_0(" );
        char *end  = law != NULL ? strstr( law, "\n}\n" ) : NULL;
        if ( end != NULL )
        {
            *end    = '\0';
            used    = strstr( law, " = 2;  // w\n" ) != NULL;
            checked = strstr( law, "Signal_require( " ) != NULL;
            rest    = strstr( law, " = 7;\n" ) != NULL;
        }
        free( file );
    }
    ut_beginModule( "What a law reads" );
    ut_reportTestResult( ok && whole && used, "a law evaluates the signals it reads" );
    ut_reportTestResult( ok && checked, "and the ones that may not be undefined" );
    ut_reportTestResult( ok && !rest, "and no others" );
    ut_endModule();
    if ( lowered ) IrModel_free( &ir );
    if ( loaded )  Model_free( &model );
    test_freeUnits( units, count );
}

//////////////////////////////////////////////////////////////////////////////
// Models the back end refuses
//////////////////////////////////////////////////////////////////////////////

struct ChronoErrorCase
{
    const char *text;
    const char *fragment;
};

static ChronoErrorCase chronoErrorCases[] =
{
    // a driver that depends on a joint's load at the same instant (U32), however far round it goes
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\nk = j.torque.x;\nj.angle.torque <- 2 * k;\n}",
      "not implemented yet: the driver of 'j' depends on a joint's load, which depends on it at the same instant; a sampled controller between them would break the loop" },
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: spherical, at: (0, 0, 0);\nw: load, at: (0, 0, 0);\nassembly { world <j> a; world <w> b; }\nw.torque <- j.torque;\n}",
      "the torque of 'w' depends on a joint's load" },
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: spherical, at: (0, 0, 0);\nk: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; world <k> b; }\nc: pid { input: N; output: N-m; kp: 1; ki: 0; kd: 0; update: continuous; }\n"
      "c.input <- j.force.x;\nc.setpoint <- 1 N;\nk.angle.torque <- c.output;\n}",
      "the input of 'c' depends on a joint's load" },

    // Chrono's motors take a position, a speed or an effort
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "j.angle.acc <- 1 rad/s2;\n}",
      "not implemented yet: driving 'j' at .acc; Chrono's motors take a position, a speed or an effort" },

    // a body's inertia must be symmetric for Chrono's ChMatrix33 form
    { "system s { units: m; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, 0); inertia: [[1 2 0; 0 1 0; 0 0 1]] kg-m2; } }\n}",
      "the inertia of 'a' isn't symmetric" },

    // two samples nearer than step() can tell apart
    { "system s { units: m, s; axes: FLU;\nf: fsm { outputs { y; } update: 5e-7 s; initial: a; states { a { y: 1; } } }\n}",
      "'f' updates more often than once a microsecond" },
    { "system s { units: m, s; axes: FLU;\nc: pid { kp: 1; ki: 1; kd: 0; update: 5e-7 s; }\nc.input <- 1;\nc.setpoint <- 2;\n}",
      "'c' updates more often than once a microsecond" },

    // a planar joint holds a body to its plane (U30), and nothing reads or drives it yet
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\np: planar, at: (0, 0, 0), normal: [0, 0, 1], axis: [1, 0, 0];\nassembly { world <p> a; }\nx = p.u.pos;\n}\n"
      "simulation { outputs { x; } }",
      "not implemented yet: reading a DOF of the planar 'p'" },
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\np: planar, at: (0, 0, 0), normal: [0, 0, 1], axis: [1, 0, 0];\nassembly { world <p> a; }\np.angle.vel <- 1 rad/s;\n}",
      "not implemented yet: driving the planar 'p'" },
};

static void test_chronoErrorCases( void )
{
    ut_beginModule( "Chrono back end refusals" );
    for ( uint32_t i = 0 ; i < sizeof( chronoErrorCases ) / sizeof( chronoErrorCases[0] ) ; i++ )
    {
        ChronoErrorCase *kase = &chronoErrorCases[i];

        char shown[512];
        test_showText( shown, sizeof( shown ), kase->text );

        Unit     units[2];
        uint32_t count = test_makeModelUnits( units, kase->text );
        if ( count == 0 )
        {
            ut_reportTestResult( false, "%s", shown );
            continue;
        }

        Model        model;
        IrModel      ir;
        LoadError    error;
        BackendError backendError;
        bool         loaded;
        bool         lowered;
        bool         ok      = test_lower( units, count, &model, &ir, &error, &loaded, &lowered );
        bool         refused = ok && !tryCheckChrono( &ir, &backendError );
        bool         pass    = refused && strstr( backendError.message, kase->fragment ) != NULL;

        ut_reportTestResult( pass, "%s", shown );
        if ( !ok )           printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        else if ( !refused ) printf( "        written without refusal\n" );
        else if ( !pass )    printf( "        refused: %s\n", backendError.message );

        if ( lowered ) IrModel_free( &ir );
        if ( loaded )  Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Golden files
//////////////////////////////////////////////////////////////////////////////

// Write `examplesDir/name.ombd`'s files and compare them with `goldenDir/name.chrono`.
static void test_goldenChrono( const char *examplesDir, const char *goldenDir, const char *name )
{
    char modelPath[1024];
    char goldenPath[1024];
    snprintf( modelPath,  sizeof( modelPath ),  "%s/%s.ombd",   examplesDir, name );
    snprintf( goldenPath, sizeof( goldenPath ), "%s/%s.chrono", goldenDir,   test_fileName( name ) );

    Source source;
    Source golden;
    bool   haveModel  = tryReadFile( modelPath,  &source );
    bool   haveGolden = tryReadFile( goldenPath, &golden );
    bool   pass       = false;
    char  *file       = NULL;

    if ( haveModel && haveGolden )
    {
        Unit unit;
        if ( test_makeUnit( &unit, modelPath, source.text ) )
        {
            Model        model;
            IrModel      ir;
            LoadError    error;
            BackendError backendError;
            bool         loaded;
            bool         lowered;
            if ( !test_lower( &unit, 1, &model, &ir, &error, &loaded, &lowered ) )
            {
                printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
            }
            else if ( !tryCheckChrono( &ir, &backendError ) )
            {
                printf( "        refused: %s\n", backendError.message );
            }
            else
            {
                char sources[256];
                snprintf( sources, sizeof( sources ), "%s.ombd", test_fileName( name ) );
                file = test_chronoFile( &ir, sources );
                pass = strlen( file ) == golden.size && memcmp( file, golden.text, golden.size ) == 0;
                if ( !test_chronoEngineOnly( file, true ) || !test_chronoRegions( file, true ) ) pass = false;
            }
            if ( lowered ) IrModel_free( &ir );
            if ( loaded )  Model_free( &model );
            test_freeUnit( &unit );
        }
    }
    ut_reportTestResult( pass, "%s.ombd matches %s.chrono", name, name );

    free( file );
    if ( haveModel )  Source_free( &source );
    if ( haveGolden ) Source_free( &golden );
}

//////////////////////////////////////////////////////////////////////////////
// All Chrono back end tests
//////////////////////////////////////////////////////////////////////////////

// The check itself: it passes what's allowed, and catches OMBD in code but
// not in comments, and an include from outside Chrono.
static void test_chronoEngineOnlyCases( void )
{
    ut_beginModule( "Chrono alone" );
    ut_reportTestResult( test_chronoEngineOnly( "//// a_chrono.h\n#include <memory>\n#include \"chrono/physics/ChBody.h\"\n"
                                                "// from Pendulum.ombd, by ombdc\n"
                                                "//// a_chrono.cpp\n#include \"a_chrono.h\"\n//// a_ombd.cpp\n#include \"ombd_adapter.h\"\n", false ),
                         "an engine layer of Chrono and comments passes; the adapter may include ombd_adapter.h" );
    ut_reportTestResult( !test_chronoEngineOnly( "//// a_chrono.cpp\n#include \"ombd_chrono.h\"\n", false ), "an OMBD header in the engine layer fails" );
    ut_reportTestResult( !test_chronoEngineOnly( "//// a_chrono.cpp\n    Ombd_addBody( model ); // a body\n", false ), "an OMBD call in the engine layer fails" );
    ut_reportTestResult( !test_chronoEngineOnly( "//// a_chrono.h\n#include \"runner.h\"\n", false ), "an include from outside Chrono fails" );
    ut_endModule();

    ut_beginModule( "Regions" );
    ut_reportTestResult( test_chronoRegions( "//// a\n#pragma region A\n// a\n    #pragma region B\nint b;\n    #pragma endregion  // B\n#pragma endregion  // A\n//// b\n", false ),
                         "one inside another pass" );
    ut_reportTestResult( !test_chronoRegions( "#pragma region A\nint a;\n//// b\n#pragma endregion  // A\n", false ), "one left open at the end of its file fails" );
    ut_reportTestResult( !test_chronoRegions( "#pragma region A\nint a;\n#pragma endregion  // B\n", false ), "one closed under another name fails" );
    ut_reportTestResult( !test_chronoRegions( "#pragma region A\n\n// a\n#pragma endregion  // A\n", false ), "an empty one fails" );
    ut_reportTestResult( !test_chronoRegions( "#pragma region A's\nint a;\n#pragma endregion  // A's\n", false ), "a quote in a title fails" );
    ut_endModule();
}

void chrono_ut( const char *examplesDir, const char *goldenDir )
{
    test_chronoEngineOnlyCases();
    test_chronoCases();
    test_chronoReads();
    test_chronoErrorCases();

    ut_beginModule( "Golden Chrono files" );
    test_goldenChrono( examplesDir, goldenDir, "Pendulum" );
    test_goldenChrono( examplesDir, goldenDir, "SliderCrank" );
    test_goldenChrono( examplesDir, goldenDir, "SpringMass" );
    test_goldenChrono( examplesDir, goldenDir, "SpinUp" );
    test_goldenChrono( examplesDir, goldenDir, "EngineMount" );
    test_goldenChrono( examplesDir, goldenDir, "OpenDiff" );
    test_goldenChrono( examplesDir, goldenDir, "TorqueConverter" );
    test_goldenChrono( examplesDir, goldenDir, "ClutchBrake" );
    test_goldenChrono( examplesDir, goldenDir, "AutoShift" );
    test_goldenChrono( examplesDir, goldenDir, "SpeedHold" );
    test_goldenChrono( examplesDir, goldenDir, "wheeled/tire_slope" );
    test_goldenChrono( examplesDir, goldenDir, "wheeled/hmmwv" );
    test_goldenChrono( examplesDir, goldenDir, "wheeled/rear_suspension" );
    test_goldenChrono( examplesDir, goldenDir, "wheeled/bump_rig" );
    test_goldenChrono( examplesDir, goldenDir, "wheeled/m1037_course" );

    // The basic tire's two are small models of its milestone's: on flat ground, and on a height map.
    char testModels[1024];
    snprintf( testModels, sizeof( testModels ), "%s/../backends/chrono", goldenDir );
    test_goldenChrono( testModels, goldenDir, "m18_free" );
    test_goldenChrono( testModels, goldenDir, "m18_plane" );
    ut_endModule();
}
