// ir_tests.cpp -- tests of lowering to the IR (Unreal.md U17, U18, U19).
//
// Each case is a model run through every stage and lowered. A passing case
// lists lines its `--ir` dump must contain, each whole. A failing case gives
// where the first error is, and a fragment of its message.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/assembly.h"
#include "../src/ir.h"
#include "../src/types.h"
#include "unit_test.h"

// Well-typed fillers, so that each case shows only what it lowers.
#define TEST_IR_BODY "{ mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; }"

// Run every stage and lower. `loaded` says whether the model needs freeing,
// and `lowered` whether the IR does.
static bool test_lower( Unit *units, uint32_t count, Model *model, IrModel *ir, LoadError *error, bool *loaded, bool *lowered )
{
    *lowered = false;
    *loaded  = tryLoadModel( units, count, model, error );
    if ( !*loaded || !tryCheckTypes( model, error ) || !tryCheckAssembly( model, error ) ) return false;
    *lowered = tryLowerModel( model, ir, error );
    return *lowered;
}

// The dump, which the caller frees.
static char *test_irDump( const IrModel *ir )
{
    uint32_t size = IrModel_format( ir, NULL, 0 );
    char    *dump = (char *)malloc( (size_t)size + 1 );
    IrModel_format( ir, dump, size + 1 );
    return dump;
}

// Is `line` one whole line of `dump`?
static bool test_hasLine( const char *dump, const char *line, size_t length )
{
    const char *p = dump;
    while ( *p != '\0' )
    {
        const char *end = strchr( p, '\n' );
        size_t      n   = end != NULL ? (size_t)( end - p ) : strlen( p );
        if ( n == length && memcmp( p, line, length ) == 0 ) return true;
        if ( end == NULL ) break;
        p = end + 1;
    }
    return false;
}

//////////////////////////////////////////////////////////////////////////////
// Models that lower
//////////////////////////////////////////////////////////////////////////////

struct IrCase
{
    const char *text;
    const char *lines;           // lines the dump must hold, separated by '\n'
};

static IrCase irCases[] =
{
    // the world is body 0, so the first body is 1; values are in SI (U19)
    { "system s { units: mm, g; axes: FLU;\nbodies { a { mass: 500; cg: (10, 20, 30); inertia: diag(1, 2, 3) kg-m2; } }\n}",
      "body 1 a system 0 mass 0.5 cg (0.01 0.02 0.03) inertia (1 0 0) (0 2 0) (0 0 3)" },

    // mid and avg are centroids (D40); a grid's unit scales every entry
    { "system s { units: m; axes: FLU;\np = (0, 0, 0); q = (2, 4, 6); r = (1, 2, 0);\n"
      "bodies { a { mass: 1 kg; cg: avg(p, q, r); inertia: [[1 0 0; 0 2 0; 0 0 4]] g-m2; } }\n}",
      "body 1 a system 0 mass 1 cg (1 2 2) inertia (0.001 0 0) (0 0.002 0) (0 0 0.004)" },

    // the root's axes, written in FLU (U19); gravity is read in them as written (D220)
    { "gravity: [0, 0, 9.81] m/s2;\nsystem s { units: m; axes: FRD;\n}",
      "root in FLU x (1 0 0) y (0 -1 0) z (0 0 -1)\ngravity (0 0 9.81)\nsystem 0 s axes FRD parent 0 origin (0 0 0) x (1 0 0) y (0 1 0) z (0 0 1)" },

    // a revolute's z is its axis, normalized; a prismatic's the same way
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (1, 2, 3), axis: [0, 0, 2];\nassembly { world <j> a; }\n}",
      "joint 0 j revolute world -> a origin (1 2 3) x (1 0 0) y (0 1 0) z (0 0 1)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: prismatic { at: (0, 0, 0); axis: [1, 0, 0]; }\nassembly { world <j> a; }\n}",
      "joint 0 j prismatic world -> a origin (0 0 0) x (0 1 0) y (0 0 1) z (1 0 0)" },

    // a universal by its frame, a point triad (§2.9, D208)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: universal, frame: <[ (1, 0, 0), <| (1, 0, 0), (1, 0, 5), (2, 0, 0), \"OZX\" |> ]>;\nassembly { a <j> b; }\n}",
      "joint 0 j universal a -> b origin (1 0 0) x (1 0 0) y (0 1 0) z (0 0 1)" },

    // a universal by points (D209): x along u × w, y along w × x
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: universal, (0, 0, 0), (0, 0, 1), (1, 0, 0);\nassembly { a <j> b; }\n}",
      "joint 0 j universal a -> b origin (0 0 0) x (0 1 0) y (0 0 1) z (1 0 0)" },

    // orientations: an axis and an angle, a quaternion, and Euler angles, intrinsic and fixed (D140)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: universal, frame: <[ (0, 0, 0), <| 90 deg, [0, 0, 1] |> ]>;\nassembly { a <j> b; }\n}",
      "joint 0 j universal a -> b origin (0 0 0) x (6.123233995736766e-17 1 0) y (-1 6.123233995736766e-17 0) z (0 0 1)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: universal, frame: <[ (0, 0, 0), <| <0; 1 0 0> |> ]>;\nassembly { a <j> b; }\n}",
      "joint 0 j universal a -> b origin (0 0 0) x (1 0 0) y (0 -1 0) z (0 0 -1)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: universal, frame: <[ (0, 0, 0), <| Z: 90, Y': 0, X'': 180 |> deg ]>;\nassembly { a <j> b; }\n}",
      "joint 0 j universal a -> b origin (0 0 0) x (6.123233995736766e-17 1 0) y (1 -6.123233995736766e-17 1.2246467991473532e-16) z (1.2246467991473532e-16 -7.498798913309288e-33 -1)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: universal, frame: <[ (0, 0, 0), <| Z: 90, Y: 0, X: 180 |> deg ]>;\nassembly { a <j> b; }\n}",
      "joint 0 j universal a -> b origin (0 0 0) x (6.123233995736766e-17 -1 1.2246467991473532e-16) y (-1 -6.123233995736766e-17 7.498798913309288e-33) z (0 -1.2246467991473532e-16 -1)" },

    // a distance joins p on the base to q on the follower (§4.3)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "j: distance, (0, 0, 0), (0, 0, 2);\nassembly { a <j> b; }\n}",
      "joint 0 j distance a -> b origin (0 0 0) x (1 0 0) y (0 1 0) z (0 0 1) to (0 0 2)" },

    // a fresh lock in a slot (D170), and joints in the assembly's order
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: spherical, at: (0, 0, 1);\n"
      "assembly { a <j> b; world <lock> a; }\n}",
      "joint 0 j spherical a -> b origin (0 0 1) x (1 0 0) y (0 1 0) z (0 0 1)\n"
      "joint 1 lock lock world -> a origin (0 0 0) x (1 0 0) y (0 1 0) z (0 0 1)" },

    // a driver's source becomes a signal graph: named values keep their names, `time` is one node
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\n"
      "assembly { world <j> a; }\nw = 2 rad/s;\nj.angle.pos <- 0.1 rad * sin(w * time) + 0.1 rad * cos(w * time);\n}",
      "signal 1 = 0.1 : scalar A\nsignal 2 w = 2 : scalar T-1 A\nsignal 3 = time : scalar T\nsignal 4 = #2 * #3 : scalar A\n"
      "signal 5 = sin(#4) : scalar 1\nsignal 6 = #1 * #5 : scalar A\nsignal 8 = #2 * #3 : scalar A\nsignal 9 = cos(#8) : scalar 1\n"
      "signal 11 = #6 + #10 : scalar A\ndriver j.angle.pos <- #11" },

    // a static source is folded to one constant; an effort driver (D215)
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: prismatic, at: (0, 0, 0), axis: [0, 0, 1];\n"
      "assembly { world <j> a; }\nj.disp.force <- 2 * 3 N;\n}",
      "signal 1 = 6 : scalar L M T-2\ndriver j.disp.force <- #1" },

    // outputs read DOFs and placed points (§4.8, D82); `update:` as a rate is a period of 1/rate (D77)
    { "system s { units: m, s; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, -1); inertia: diag(1, 1, 1) kg-m2; tip = (0, 0, -2); } }\n"
      "j: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n}\n"
      "simulation { horizon: 2 s; outputs { update: 50 Hz; j.angle.vel; a.tip.vel.x; a.cg.pos; } }",
      "signal 1 = j.angle.vel : scalar T-1 A\nsignal 2 = a (0 0 -2).vel in s : vector L T-1\nsignal 3 = #2.x : scalar L T-1\n"
      "signal 4 = a (0 0 -1).pos in s : point L\noutput j.angle.vel <- #1\noutput a.tip.vel.x <- #3\noutput a.cg.pos <- #4\n"
      "horizon 2\noutput period 0.02" },

    // a TSDA is a force, not a joint (D22): an inline damper, its absent spring 0 (D158)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nc: TSDA, damping: 3 N-s/m, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}",
      "force 0 c TSDA world -> a p1 (0 0 1) p2 (0 0 0) rate 0 damping 3 free 0" },

    // an instance of a definition takes its law (D45); the left body carries p1 (D159);
    // forces don't take joint indices
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\ncoil = TSDA, rate: 100 N/m, free: 500 mm;\n"
      "c: coil, p1: (0, 0, 0) m, p2: (0, 0, 1) m;\nj: prismatic, at: (0, 0, 0), axis: [0, 0, 1];\nassembly { a <c> world; world <j> a; }\n}",
      "force 0 c TSDA a -> world p1 (0 0 0) p2 (0 0 1) rate 100 damping 0 free 0.5\n"
      "joint 0 j prismatic world -> a origin (0 0 0) x (1 0 0) y (0 1 0) z (0 0 1)" },

    // a refinement overrides what it lists and keeps the rest of its base's law (D200)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\ncoil = TSDA, rate: 100 N/m, damping: 1 N-s/m, free: 0.5 m;\n"
      "stiff = coil, rate: 200 N/m;\nc: stiff, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\nassembly { world <c> a; }\n}",
      "force 0 c TSDA world -> a p1 (0 0 1) p2 (0 0 0) rate 200 damping 1 free 0.5" },

    // a bushing (D62, D224): its frame turned from the root's, each half in its own unit, its absent damping 0 (D165)
    { "system s { units: mm; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\n"
      "m: bushing, frame: <[ (100, 0, 50), <0.5; 0.5, 0.5, 0.5> ]>, stiffness: [| 1 2 3 N/mm ; 4 5 6 N-m/rad |];\nassembly { a <m> b; }\n}",
      "force 0 m bushing a -> b origin (0.1 0 0.05) x (0 1 0) y (0 0 1) z (1 0 0) stiffness (1000 2000 3000) ; (4 5 6) damping (0 0 0) ; (0 0 0)" },

    // through definitions and a named value (D45, D200)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nk = [| 1 2 3 N/m ; 4 5 6 N-m/rad |];\nsoft = bushing, stiffness: k;\n"
      "damped = soft, damping: [| 7 8 9 N-s/m ; 1 2 3 N-m-s/rad |];\nm: damped, frame: <[ (0, 0, 1), <1> ]>;\nassembly { world <m> a; }\n}",
      "force 0 m bushing world -> a origin (0 0 1) x (1 0 0) y (0 1 0) z (0 0 1) stiffness (1 2 3) ; (4 5 6) damping (7 8 9) ; (1 2 3)" },

    // min and max of more than two fold left
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\n"
      "assembly { world <j> a; }\nj.angle.vel <- max(1 rad/s2 * time, -1 rad/s2 * time, 0.5 rad/s);\n}",
      "signal 6 = 0.5 : scalar T-1 A\nsignal 7 = max(#3, #5) : scalar T-1 A\nsignal 8 = max(#7, #6) : scalar T-1 A\ndriver j.angle.vel <- #8" },

    // the driveline (§4.5): a <shaft> joins flanges into one rotor, whose inertia is the engine's; the gear is held (D59),
    // and an open signal is an input, the graph's first (D80)
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ng: " TEST_GEARBOX "\nu: open;\n"
      "assembly { world <lock> e.case <fixed> g.case; e.crank <shaft> g.input; }\n"
      "e.throttle <- 0.5 * u;\ng.gear <- R;\nw = g.output.speed;\n}\nsimulation { outputs { w; } }",
      "joint 1 fixed lock e.case -> g.case origin (0 0 0) x (1 0 0) y (0 1 0) z (0 0 1)\n"
      "rotor 0 e.crank axis (1 0 0) inertia 0.1\nrotor 1 g.output axis (1 0 0) inertia 0\n"
      "gear g rotor 0 -> 1 in R ratio -3 case g.case\nmap 0 q linear clamp in [0 1] in [0 100] out [0 -1 ; 10 0]\n"
      "engine e rotor 0 case e.case torque map 0 of (throttle, spin) throttle #3\ninput u #1\n"
      "signal 1 u = input : scalar 1\nsignal 3 = #2 * #1 : scalar 1\nsignal 4 w = spin of rotor 1 in g.case : scalar T-1 A" },

    // a body on a shaft is tied to its rotor, on a bearing of either sign (D65, D223); the map's axes in either order
    // (D160), in SI; a refinement that says what is the default
    { "system s { units: m, kg, s; axes: FLU;\nq0 = map { in w: [0, 60] rpm, edges: clamp; in t: [0, 1]; out T: [[0, 1 ; 2, 3]] kN-m; edges: error; }\n"
      "q = q0, edges: clamp;\n"
      "e: engine { torque: q; inertia: 2 kg-m2; axis: [0, 3, 0]; " TEST_CASE " }\nbodies { a " TEST_IR_BODY " }\n"
      "j: revolute, at: (0, 0, 0), axis: [0, -1, 0];\nassembly { world <lock> e.case; world <j> a; a <shaft> e.crank; }\ne.throttle <- 1;\n}",
      "rotor 0 e.crank axis (0 1 0) inertia 2\ntie rotor 0 to a\nmap 0 q linear clamp in [0 6.283185307179586] in [0 1] out [0 1000 ; 2000 3000]\n"
      "engine e rotor 0 case e.case torque map 0 of (spin, throttle) throttle #1" },

    // a differential (D225): left and right spin about `output_axis`, whichever way the wheel's bearing points; no `bias` is
    // open (D161), and a negative ratio turns the outputs the other way
    { "system s { units: m, kg, s; axes: FLU;\nd: differential { ratio: -4; axis: [2, 0, 0]; output_axis: [0, -3, 0]; " TEST_CASE " }\n"
      "bodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <lock> d.case; world <j> a; a <shaft> d.left; }\n"
      "w = d.left.speed;\n}\nsimulation { outputs { w; } }",
      "rotor 0 d.input axis (1 0 0) inertia 0\nrotor 1 d.left axis (0 -1 0) inertia 0\nrotor 2 d.right axis (0 -1 0) inertia 0\n"
      "tie rotor 1 to a\ndifferential d rotor 0 -> 1, 2 ratio -4 open case d.case\nsignal 1 w = spin of rotor 1 in d.case : scalar T-1 A" },

    // a torque converter (D227): with no `coast_capacity` it coasts on `capacity`, and a turbine tied to a body
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "" ) "\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [1, 0, 0];\n"
      "assembly { world <lock> c.case; world <j> a; c.turbine <shaft> a; }\n}",
      "rotor 0 c.pump axis (1 0 0) inertia 0\nrotor 1 c.turbine axis (1 0 0) inertia 0\ntie rotor 1 to a\n"
      "map 0 k linear clamp in [0 0.8] out [10 20]\nmap 1 r linear clamp in [0 0.8] out [2 1]\n"
      "converter c rotor 0 -> 1 case c.case capacity map 0 coast map 0 torque ratio map 1" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nb = map { in s: [0.5]; out f: [30] rad/s-N^0.5-m^0.5; }\nc: " TEST_TC( "coast_capacity: b; " ) "\n}",
      "map 1 b linear clamp in [0.5] out [30]\nconverter c rotor 0 -> 1 case c.case capacity map 0 coast map 1 torque ratio map 2" },

    // a brake (D228): the wheel's own bearing gives the axis, whichever body that joins it to; its law may be shared (D152), and a `bool` is 0 or 1 (D230)
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 0, -2];\nk: revolute, at: (0, 0, 0), axis: [1, 0, 0];\ndisc = brake, capacity: 2 kN-m;\n"
      "d: disc;\nh: brake, capacity: 3 N-m;\nu: open;\nassembly { world <j> a <d> b; world <k> b <h> world; }\nd.cmd <- u;\nh.cmd <- false;\n}",
      "brake d a -> b axis (0 0 -1) capacity 2000 cmd #1\n"
      "brake h b -> world axis (1 0 0) capacity 3 cmd #2\n"
      "signal 2 = 0 : scalar 1" },

    // an fsm (D231): its outputs are held signals, before what reads them, so its own input may follow them; a state's outputs come in the fsm's order, in SI
    { "system s { units: m, kg, s; axes: FLU;\nf: fsm { inputs { x: m; b: bool; c: bool; } outputs { on: bool; y: mm; } update: 50 Hz; initial: q;\n"
      "states { p { on: true; y: 2; when not (b or 3 mm >= x) and x != 1 -> q; when true -> p; } q { y: 1 m; on: false; when b == c -> p; } } }\n"
      "f.x <- f.y;\nf.b <- true;\nf.c <- f.on;\n}\nsimulation { outputs { update: 1 s; f.on; f.y; } }",
      "signal 1 = f.on held : bool 1\n"
      "signal 2 = f.y held : scalar L\n"
      "signal 3 = 1 : bool 1\n"
      "fsm f period 0.02 x #2 b #3 c #1 initial q\n"
      "state f.p on 1 y 0.002\n"
      "when (not ((#3) or (#2 <= 0.003))) and (#2 != 1) -> q\n"
      "when true -> p\n"
      "state f.q on 0 y 1\n"
      "when #3 == #1 -> p\n"
      "output f.on <- #1" },

    // a gear that follows a shift_logic (D232, D233): the ratios of gears 1 on, by number and not by the order written, and the thresholds in SI
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 2: 1.5; 1: 3; R: -4; } capacity: 7 N-m; axis: [1, 0, 0]; " TEST_CASE " }\nl: shift_logic, speed: rpm, up: [60], down: [30], update: 20 ms;\n"
      "l.speed <- g.output.speed;\ng.gear <- l.gear;\n}",
      "gear g rotor 0 -> 1 by #1 ratios [3 1.5] capacity 7 case g.case\n"
      "signal 1 = l.gear held : gear 1\n"
      "shift_logic l period 0.02 speed #2 up [6.283185307179586] down [3.141592653589793]" },

    // two pids (D235): gains and limits go from their bases to SI, a sampled one's output is held, and a continuous one's comes after what it reads. An input
    // may be recorded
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
      "input u #1\n"
      "signal 1 u = input : scalar 1\n"
      "signal 2 = c.output held : scalar L M T-2\n"
      "signal 3 = 3.141592653589793 : scalar T-1 A\n"
      "signal 4 = 6.283185307179586 : scalar T-1 A\n"
      "signal 5 = time : scalar T\n"
      "signal 6 = 1 : scalar T\n"
      "signal 7 = #5 / #6 : scalar 1 checked\n"
      "signal 8 = d.output continuous(#7, #1) : scalar 1\n"
      "pid c period 0.01 input #4 setpoint #3 kp 28647.88975654116 ki 4774.64829275686 kd 2387.32414637843 limits [-1000 2000]\n"
      "pid d continuous input #7 setpoint #1 kp 2 ki 1 kd 0\n"
      "output c.output <- #2\n"
      "output d.output <- #8\n"
      "output d.input <- #10" },

    // the experiment binds the open signal, so it's no input to the run (D80)
    { "system s { units: m, kg, s; axes: FLU;\n"
      "c: pid { input: rpm; output: kN; kp: 3; ki: 0.5; kd: 0.25; limits: -1 .. 2000 N; update: 10 ms; }\n"
      "d: pid { kp: 2; ki: 1; kd: 0; update: continuous; }\n"
      "u: open;\n"
      "c.setpoint <- 30 rpm;\n"
      "c.input <- 60 rpm;\n"
      "d.setpoint <- u;\n"
      "d.input <- time / 1 s;\n"
      "}\n"
      "simulation { u <- 0.25; outputs { update: 1 s; c.output; d.output; d.input; } }",
      "signal 7 u = 0.25 : scalar 1\n"
      "signal 8 = d.output continuous(#6, #7) : scalar 1" },

    // a fixed gear may slip too
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 2: 1.5; 1: 3; R: -4; } capacity: 7 N-m; axis: [1, 0, 0]; " TEST_CASE " }\ng.gear <- R;\n}",
      "gear g rotor 0 -> 1 in R ratio -4 capacity 7 case g.case" },

    // clutches (D229): they pass the engine's axis on to a body whose bearing points the other way, and their flanges spin apart
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TORQUE_MAP "\ne: engine { torque: q; inertia: 2 kg-m2; axis: [-1, 0, 0]; " TEST_CASE " }\ne.throttle <- 1;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [1, 0, 0];\nc: clutch, capacity: 5 N-m;\n"
      "d: clutch { capacity: 6 N-m; }\nassembly { world <lock> e.case; world <j> a; a <shaft> d.b; d.a <shaft> c.b; c.a <shaft> e.crank; }\nc.cmd <- true;\nd.cmd <- 0.5;\n}",
      "rotor 0 e.crank axis (-1 0 0) inertia 2\n"
      "rotor 1 c.b axis (-1 0 0) inertia 0\n"
      "rotor 2 d.b axis (-1 0 0) inertia 0\n"
      "tie rotor 2 to a\n"
      "clutch c rotor 0 -> 1 capacity 5 cmd #2\n"
      "clutch d rotor 1 -> 2 capacity 6 cmd #3\n"
      "signal 2 = 1 : scalar 1\n"
      "signal 3 = 0.5 : scalar 1" },

    // a clutch between two bodies, with no flange but its own: the first body gives the axis
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nk: revolute, at: (0, 0, 0), axis: [0, -1, 0];\nc: clutch, capacity: 5 N-m;\n"
      "assembly { world <j> a; world <k> b; a <shaft> c.a; b <shaft> c.b; }\nc.cmd <- 1;\n}",
      "rotor 0 c.a axis (0 1 0) inertia 0\n"
      "rotor 1 c.b axis (0 1 0) inertia 0\n"
      "clutch c rotor 0 -> 1 capacity 5 cmd #1" },

    // a torque converter's `lockup:` is a clutch between its pump and turbine (D74)
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "lockup: { capacity: 400 N-m; } " ) "\nc.lockup <- true;\n}",
      "converter c rotor 0 -> 1 case c.case capacity map 0 coast map 0 torque ratio map 1\n"
      "clutch c.lockup rotor 0 -> 1 capacity 400 cmd #1\n"
      "signal 1 = 1 : scalar 1" },

    // an undefined value (D73): its `default:` stands in, a static one is settled here, and with none it is a run-time error where
    // it is used. `y` is never undefined, as `x` has a default.
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "w = j.angle.vel;\nx = w / w, default: 0;\ny = 2 * x;\nz = 2 * (w / w);\nv = z + 1;\n}\nsimulation { outputs { x; y; z; v; } }",
      "signal 4 x = #2 default #3 : scalar 1\nsignal 6 y = #5 * #4 : scalar 1\nsignal 9 z = #7 * #8 : scalar 1 checked\n"
      "signal 11 v = #9 + #10 : scalar 1" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: prismatic, at: (0, 0, 0), axis: [0, 0, 1];\nassembly { world <j> a; }\n"
      "j.disp.force <- 1 N-m / j.disp.pos;\n}", "signal 3 = #1 / #2 : scalar L M T-2 checked\ndriver j.disp.force <- #3" },
    { "system s { units: m, s; axes: FLU;\nn = 0;\nx = n / n, default: 3;\nbodies { a { mass: x * 1 kg; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; } }\n}\nsimulation { outputs { x; } }",
      "body 1 a system 0 mass 3 cg (0 0 0) inertia (1 0 0) (0 1 0) (0 0 1)\nsignal 1 x = 3 : scalar 1" },

    // one differential drives another's input, on axes that agree
    { "system s { units: m, kg, s; axes: FLU;\nd: " TEST_DIFF "\nf: differential { ratio: 1; bias: open; axis: [0, 1, 0]; output_axis: [0, 0, 1]; " TEST_CASE " }\n"
      "assembly { d.left <shaft> f.input; }\n}",
      "rotor 1 d.left axis (0 1 0) inertia 0\nrotor 3 f.left axis (0 0 1) inertia 0\ndifferential d rotor 0 -> 1, 2 ratio 4 open case d.case\n"
      "differential f rotor 1 -> 3, 4 ratio 1 open case f.case" },

    // two bodies on a shaft with no flange: the first gives the axis
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 0, 1];\n"
      "k: revolute, at: (0, 0, 1), axis: [0, 0, -1];\nassembly { world <j> a; world <k> b; a <shaft> b; }\n}",
      "rotor 0 a axis (0 0 1) inertia 0\ntie rotor 0 to a\ntie rotor 0 to b" },

    // a housing is read like any body (D61)
    { "system s { units: m, kg, s; axes: FLU;\ng: " TEST_GEARBOX "\nassembly { world <lock> g.case; }\ng.gear <- 1;\n}\nsimulation { outputs { g.case.cg.pos; } }",
      "signal 1 = g.case (0 0 0).pos in s : point L" },

    // a tire (D86): its axis is its wheel's revolute's, its ground's plane is in the ground body, and mu_scale is 1 unless given
    { TEST_TIRE_RIG( "q = map { in y: [-150, 0, 150] mm; out drop: [5, 0, 5] mm; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "profile: q; ", "x = t.slip_ratio, default: 0;\ny = t.Fz;" )
      "\nsimulation { outputs { x; y; } }",
      "surface 0 on r point (0 0 0) normal (0 0 1) mu 0.8\n"
      "tire 0 t w -> surface 0 center (0 0 0.45) axis (0 1 0) pressure 240000 radius 0.45 width 0.3 belt mass 18 spin 3 turn 1.5 shear 6 5 mu scale 1 "
      "stiffness (1 2 3) ; (4 5 6) damping (0 1 2) ; (3 4 5) profile map 0\n"
      "signal 1 = t.slip_ratio : scalar 1\n"
      "signal 3 x = #1 default #2 : scalar 1\n"
      "signal 4 y = t.Fz : scalar L M T-2" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL "tread: { shear_stiffness: [6, 5] N/m3; mu_scale: 1.5; } ", "" ),
      "tire 0 t w -> surface 0 center (0 0 0.45) axis (0 1 0) pressure 240000 radius 0.45 width 0.3 belt mass 18 spin 3 turn 1.5 shear 6 5 mu scale 1.5 "
      "stiffness (1 2 3) ; (4 5 6) damping (0 1 2) ; (3 4 5) profile round" },

    // a basic tire (D251): its defaults (D253, D255, D261), and its mass in its wheel's (D263)
    { TEST_BASIC_RIG( "", "x = t.camber;" ) "\nsimulation { outputs { x; } }",
      "body 2 w system 0 mass 8 cg (0 0.30000000000000004 0.45) inertia (2.24 0 0) (0 3 0) (0 0 2.24)\n"
      "basic tire 0 t w -> surface 0 center (0 0 0.45) axis (0 1 0) radius 0.5 width 0.3 mass 2 spin 2 turn 1 rated load 10000 stiffness 200000 damping 1000 rolling resistance 0.01\n"
      "  forward stiffness 13 10 peak 1.2 1 sliding 0.84 0.7 peak slip 0.23076923076923078 0.25 sliding slip 1 1\n"
      "  side stiffness 8.4 7 peak 1.05 1 sliding 0.9450000000000001 0.9 peak slip 0.3125 0.35714285714285715 sliding slip 1 1 trail 0.0425 0.06 trail slip 0.375 0.42857142857142855\n"
      "signal 1 x = t.camber : scalar A" },
    // numbers of its own, measured where mu was 0.5 (D257): peaks, slidings and slips are kept for a mu of 1, and stiffness and trail as given
    { TEST_BASIC_RIG( "test_mu: 0.5; rolling_resistance: 0; longitudinal: { stiffness: [8, 4]; peak: [0.5, 0.4]; peak_slip: [0.25, 0.5]; } "
                      "lateral: { sliding: [0.25, 0.25]; sliding_slip: [0.5, 1]; trail: [10, 20] mm; trail_slip: [0.25, 0.5]; } ", "" ),
      "basic tire 0 t w -> surface 0 center (0 0 0.45) axis (0 1 0) radius 0.5 width 0.3 mass 2 spin 2 turn 1 rated load 10000 stiffness 200000 damping 1000 rolling resistance 0\n"
      "  forward stiffness 8 4 peak 1 0.8 sliding 0.7 0.5599999999999999 peak slip 0.5 1 sliding slip 1 1\n"
      "  side stiffness 8.4 7 peak 1.05 1 sliding 0.5 0.5 peak slip 0.3125 0.35714285714285715 sliding slip 1 2 trail 0.01 0.02 trail slip 0.5 1" },

    // a run-flat insert (D247): straight past the end of its curve, or held there
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100, 120] mm; out force: [0, 0, 5] kN; edges: extrapolate; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ),
      "tire 0 t w -> surface 0 center (0 0 0.45) axis (0 1 0) pressure 240000 radius 0.45 width 0.3 belt mass 18 spin 3 turn 1.5 shear 6 5 mu scale 1 "
      "stiffness (1 2 3) ; (4 5 6) damping (0 1 2) ; (3 4 5) profile round insert map 0\n"
      "map 0 q linear extrapolate in [0 0.1 0.12] out [0 0 5000]" },
    { TEST_TIRE_RIG( "q = map { in deflection: [50, 100] mm; out force: [0, 7] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ),
      "tire 0 t w -> surface 0 center (0 0 0.45) axis (0 1 0) pressure 240000 radius 0.45 width 0.3 belt mass 18 spin 3 turn 1.5 shear 6 5 mu scale 1 "
      "stiffness (1 2 3) ; (4 5 6) damping (0 1 2) ; (3 4 5) profile round insert map 0\n"
      "map 0 q linear clamp in [0.05 0.1] out [0 7]" },

    // uneven ground (D246), with its axes in either order
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; in y: [0, 1, 2] m; out z: [[0, 1, 2 ; 3, 4, 5]] mm; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ),
      "surface 0 on r point (0 0 0) normal (0 0 1) z map 0 mu 1\n"
      "map 0 q linear clamp in [0 1] in [0 1 2] out [0 0.001 0.002 ; 0.003 0.004 0.005]" },
    { TEST_TIRE_RIG( "q = map { in y: [0, 1] m; in x: [0, 1, 2] m; out z: [[0, 1, 2 ; 3, 4, 5]] mm; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ),
      "surface 0 on r point (0 0 0) normal (0 0 1) z map 0 y first mu 1\n"
      "map 0 q linear clamp in [0 1] in [0 1 2] out [0 0.001 0.002 ; 0.003 0.004 0.005]" },

    // a planar joint (D96): z is its normal, and x its axis
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\np: planar, at: (1, 2, 3), normal: [0, 2, 0], axis: [1, 0, 0];\nassembly { world <p> a; }\n}",
      "joint 0 p planar world -> a origin (1 2 3) x (1 0 0) y (0 0 -1) z (0 1 0)" },

    // a joint's load (D241), a vector whose parts the type algebra takes
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: spherical, at: (0, 0, 0);\nassembly { a <j> b; }\n"
      "signals { f = j.force; h = j.torque.y; w = [0, 0, 2]; q = f \\. w; r = f \\x w; n = -f / 2 + 3 * f; k = w \\. (w \\x [1, 0, 0] + w); }\n}\n"
      "simulation { outputs { h; q; r; n; k; } }",
      "signal 1 = j.torque : vector L2 M T-2\nsignal 2 h = #1.y : scalar L2 M T-2\nsignal 3 f = j.force : vector L M T-2\nsignal 4 w = (0 0 2) : vector 1\n"
      "signal 5 q = #3 \\. #4 : scalar L M T-2\nsignal 6 r = #3 \\x #4 : vector L M T-2\nsignal 7 = -#3 : vector L M T-2\n"
      "signal 9 = #7 / #8 : vector L M T-2\nsignal 11 = #10 * #3 : vector L M T-2\nsignal 12 n = #9 + #11 : vector L M T-2 checked\nsignal 13 k = 4 : scalar 1" },

    // a lock's `at:` is the point its torque is about (D244), in either form; without one, only its force is read
    { "system s { units: mm; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " c " TEST_IR_BODY " }\nP = (1000, 2000, 0);\n"
      "j: lock, at: P;\nk: lock { at: (0, 0, 500); }\nn: lock;\nassembly { world <j> a <k> b; b <n> c; }\n}\nsimulation { outputs { j.torque; k.torque; n.force; } }",
      "joint 0 j lock world -> a origin (1 2 0) x (1 0 0) y (0 1 0) z (0 0 1)\njoint 1 k lock a -> b origin (0 0 0.5) x (1 0 0) y (0 1 0) z (0 0 1)\n"
      "joint 2 n lock b -> c origin (0 0 0) x (1 0 0) y (0 1 0) z (0 0 1)\nsignal 1 = j.torque : vector L2 M T-2" },

    // points and vectors: a difference of points, a point moved, and a literal with a signal in it, whose unit scales it
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: spherical, at: (0, 0, 0);\nassembly { a <j> b; }\nu: open;\n"
      "signals { k = a.cg.pos - b.cg.pos; p = a.cg.pos + 2 * k; v = [u, 0, 1] mm; }\n}\nsimulation { outputs { p; v; } }",
      "signal 6 k = #4 - #5 : vector L\nsignal 7 = #3 * #6 : vector L\nsignal 8 p = #2 + #7 : point L\nsignal 11 = [#1 #9 #10] : vector 1\n"
      "signal 12 = 0.001 : scalar L\nsignal 13 v = #12 * #11 : vector L" },

    // a load (D242): its two inputs, of which one may be left out, and recorded all the same
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nw: load, at: (1, 2, 3);\nassembly { a <w> b; }\nw.force <- [0, 0, 5] N;\n}\nsimulation { outputs { w.force; w.torque; } }",
      "force 0 w load a -> b at (1 2 3) force #1 torque #0\nsignal 1 = (0 0 5) : vector L M T-2\noutput w.force <- #2\n"
      "signal 3 = (0 0 0) : vector L2 M T-2\noutput w.torque <- #3" },

    // a TSDA's spring as a curve (D243), from a shared definition and with a damper beside it
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nq = map { in length: [10, 20] mm; out force: [-5, 0] N; edges: extrapolate; }\nd = TSDA, force: q, damping: 3 N-s/m;\n"
      "c: d, p1: (0, 0, 0), p2: (0, 0, 1);\nassembly { a <c> b; }\n}",
      "force 0 c TSDA a -> b p1 (0 0 0) p2 (0 0 1) force map 0 damping 3\nmap 0 q linear extrapolate in [0.01 0.02] out [-5 0]" },

    // its damper as a curve (D245): over the speed; and over the length first, with a rule for each axis
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nq = map { in v: [-1, 1] m/s; out f: [-5, 7] N; }\n"
      "r = map { in l: [10, 20] mm, edges: clamp; in v: [-1, 0, 1] m/s; out f: [[-1, 0, 1 ; -2, 0, 2]] kN; edges: extrapolate; }\n"
      "c: TSDA, damping: q, p1: (0, 0, 0), p2: (0, 0, 1);\nd: TSDA, damping: r, rate: 3 N/m, free: 1 m, p1: (0, 0, 0), p2: (0, 0, 1);\nassembly { a <c> b; a <d> b; }\n}",
      "force 0 c TSDA a -> b p1 (0 0 0) p2 (0 0 1) rate 0 damping map 0 free 0\n"
      "force 1 d TSDA a -> b p1 (0 0 0) p2 (0 0 1) rate 3 damping map 1 length first free 1\n"
      "map 0 q linear clamp in [-1 1] out [-5 7]\n"
      "map 1 r linear clamp extrapolate in [0.01 0.02] in [-1 0 1] out [-1000 0 1000 ; -2000 0 2000]" },

    // a map over time that goes on along its last segment
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " b " TEST_IR_BODY " }\nj: prismatic, at: (0, 0, 0), axis: [0, 0, 1];\nassembly { a <j> b; }\nq = map { in time: [0, 1] s; out x: [0, 2] m; edges: extrapolate; }\n"
      "j.disp.pos <- q;\n}",
      "map 0 q linear extrapolate in [0 1] out [0 2]" },
};

static void test_irCases( void )
{
    ut_beginModule( "IR" );
    for ( uint32_t i = 0 ; i < sizeof( irCases ) / sizeof( irCases[0] ) ; i++ )
    {
        IrCase *kase = &irCases[i];

        char shown[512];
        test_showText( shown, sizeof( shown ), kase->text );

        Unit     units[2];
        uint32_t count = test_makeModelUnits( units, kase->text );
        if ( count == 0 )
        {
            ut_reportTestResult( false, "%s", shown );
            continue;
        }

        Model     model;
        IrModel   ir;
        LoadError error;
        bool      loaded;
        bool      lowered;
        bool      pass    = test_lower( units, count, &model, &ir, &error, &loaded, &lowered );
        char     *dump    = pass ? test_irDump( &ir ) : NULL;
        const char *missing = NULL;
        size_t      missingLength = 0;
        for ( const char *line = kase->lines ; pass && *line != '\0' ; )
        {
            const char *end    = strchr( line, '\n' );
            size_t      length = end != NULL ? (size_t)( end - line ) : strlen( line );
            if ( !test_hasLine( dump, line, length ) )
            {
                pass          = false;
                missing       = line;
                missingLength = length;
            }
            line = end != NULL ? end + 1 : line + length;
        }

        ut_reportTestResult( pass, "%s", shown );
        if ( !lowered )        printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        else if ( !pass )      printf( "        no line: %.*s\n        dump:\n%s", (int)missingLength, missing, dump );

        free( dump );
        if ( lowered ) IrModel_free( &ir );
        if ( loaded )  Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Models that don't
//////////////////////////////////////////////////////////////////////////////

struct IrErrorCase
{
    const char *text;
    uint32_t    line;
    uint32_t    col;
    const char *fragment;
};

static IrErrorCase irErrorCases[] =
{
    // nested systems wait on instantiation (D218)
    { "system s { units: m; axes: FLU;\nsystem t { units: m; axes: FLU;\n}\n}",
      2, 8, "not implemented yet: the nested system 't' in the IR; its placement in its parent waits on instantiation (D218)" },

    // a TSDA acts along p1 -> p2, so they must differ (D46)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nc: TSDA, rate: 1 N/m, free: 1 m, p1: (0, 0, 0) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 3, 1, "the TSDA 'c' has no line of action: its p1 and p2 are the same point (D46)" },

    // D158: at least one of rate and damping, and free exactly with rate
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nc: TSDA, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 3, 1, "the TSDA 'c' gives neither 'rate' nor 'damping', nor 'force'; it needs at least one (D158, D243)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nq = map { in l: [1, 2] m; out f: [-5, 0] N; }\nc: TSDA, rate: 1 N/m, free: 1 m, force: q, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 4, 1, "the TSDA 'c' gives both 'force' and 'rate'; its spring is a curve, or a 'rate' with its 'free' length (D243)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nq = map { in l: [1, 2] m; out f: [-5, 0] N; }\nc: TSDA, free: 1 m, force: q, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 4, 1, "the TSDA 'c' gives both 'force' and 'free'" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nq = map { in l: [1, 2] m; out f: [-5, 0] N; edges: error; }\nc: TSDA, force: q, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 4, 17, "not implemented yet: 'edges: error' in the IR, for the map 'q'; only clamp is, and extrapolate" },
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; in y: [0, 1] m; out z: [[0, 1 ; 2, 3]] m; edges: extrapolate; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 3, 85,
      "not implemented yet: 'edges: extrapolate' in the IR, for the map 'q'; only clamp is" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\ncoil = TSDA, rate: 1 N/m;\nc: coil, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 4, 1, "the TSDA 'c' gives 'rate' without 'free'; a spring needs its free length (D158)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nc: TSDA, damping: 1 N-s/m, free: 1 m, p1: (0, 0, 1) m, p2: (0, 0, 0) m;\n"
      "assembly { world <c> a; }\n}", 3, 1, "the TSDA 'c' gives 'free' without 'rate'; only a spring has a free length (D158)" },

    // D165: a bushing gives at least one of stiffness and damping
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nm: bushing, frame: <[ (0, 0, 1), <1> ]>;\nassembly { world <m> a; }\n}", 3, 1,
      "the bushing 'm' gives neither 'stiffness' nor 'damping'; it needs at least one (D165)" },

    // signal arithmetic is on scalars, points and vectors only, for now
    { "system s { units: m, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nassembly { world <j> a; }\n"
      "signals { v = <| 90 deg, [0, 0, 1] |> \\> a.cg.vel; }\n}\nsimulation { outputs { v; } }", 5, 15, "not implemented yet: lowering this BINARY to a signal in the IR" },

    // D223: the two ends of a <shaft> spin about one axis
    { "system s { units: m, kg, s; axes: FLU;\ng: " TEST_GEARBOX "\nh: transmission { ratios: { 1: 1; } axis: [-1, 0, 0]; " TEST_CASE " }\ng.gear <- 1;\nh.gear <- 1;\n"
      "assembly { g.output <shaft> h.input; }\n}", 6, 12, "this <shaft> joins 'g.output' and 'h.input', whose axes point opposite ways" },
    { "system s { units: m, kg, s; axes: FLU;\ng: " TEST_GEARBOX "\nh: transmission { ratios: { 1: 1; } axis: [1, 0.01, 0]; " TEST_CASE " }\ng.gear <- 1;\nh.gear <- 1;\n"
      "assembly { g.output <shaft> h.input; }\n}", 6, 12, "which spin about different axes; a shaft's two ends spin as one" },
    { "system s { units: m, kg, s; axes: FLU;\ng: " TEST_GEARBOX "\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\ng.gear <- 1;\n"
      "assembly { world <j> a; g.output <shaft> a; }\n}", 6, 25, "this <shaft> joins 'g.output' and 'a', which spin about different axes" },
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 1: 1; } axis: [0, 0, 0]; " TEST_CASE " }\ng.gear <- 1;\n}", 2, 43,
      "a component's axis must not be zero (§4.5, D223)" },
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 1: 0; } axis: [1, 0, 0]; " TEST_CASE " }\ng.gear <- 1;\n}", 2, 32,
      "a gear's ratio must not be 0; 'N' is the gear that disconnects input and output" },

    // D225: a differential's outputs have an axis of their own, checked like any flange's
    { "system s { units: m, kg, s; axes: FLU;\nd: " TEST_DIFF "\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [1, 0, 0];\nassembly { world <j> a; d.left <shaft> a; }\n}", 5, 25,
      "this <shaft> joins 'd.left' and 'a', which spin about different axes" },
    { "system s { units: m, kg, s; axes: FLU;\nd: " TEST_DIFF "\nf: differential { ratio: 1; axis: [0, -1, 0]; output_axis: [0, 0, 1]; " TEST_CASE " }\nassembly { d.right <shaft> f.input; }\n}", 4, 12,
      "this <shaft> joins 'd.right' and 'f.input', whose axes point opposite ways" },
    { "system s { units: m, kg, s; axes: FLU;\nd: differential { ratio: 1; axis: [1, 0, 0]; output_axis: [0, 0, 0]; " TEST_CASE " }\n}", 2, 59, "a component's axis must not be zero (§4.5, D223)" },
    { "system s { units: m, kg, s; axes: FLU;\nd: differential { ratio: 0; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }\n}", 2, 26, "a differential's ratio must not be 0 (§4.5, D225)" },

    // D227's limits on a torque converter's curves
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nb = map { in s: [0, 1]; out f: [10, 20] rad/s-N^0.5-m^0.5; }\nc: " TEST_TC( "coast_capacity: b; " ) "\n}", 4, 69,
      "'coast_capacity' covers speed ratios from 0 to below 1, where the torque is zero, and a point of 'b' is outside (§4.5, D227)" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nb = map { in s: [-0.5, 0]; out f: [10, 20] rad/s-N^0.5-m^0.5; }\nc: " TEST_TC( "coast_capacity: b; " ) "\n}", 4, 69,
      "'coast_capacity' covers speed ratios from 0 to below 1" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nb = map { in s: [0, 0.5]; out f: [10, 0] rad/s-N^0.5-m^0.5; }\nc: " TEST_TC( "coast_capacity: b; " ) "\n}", 4, 69,
      "entry 2 of 'b' must be positive: it is a torque converter's 'coast_capacity' (§4.5, D227)" },
    { "system s { units: m, kg, s; axes: FLU;\nk = map { in s: [0]; out f: [10] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0, 1.5]; out g: [2, 0.5]; }\nc: " TEST_TC( "" ) "\n}", 4, 50,
      "'torque_ratio' covers speed ratios from 0 to 1, and a point of 'r' is outside" },
    { "system s { units: m, kg, s; axes: FLU;\nk = map { in s: [0]; out f: [10] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0, 1]; out g: [2, -1]; }\nc: " TEST_TC( "" ) "\n}", 4, 50,
      "entry 2 of 'r' must not be negative" },
    { "system s { units: m, kg, s; axes: FLU;\nk = map { in s: [0]; out f: [10] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0, 0.8]; out g: [2, 1.1]; }\nc: " TEST_TC( "" ) "\n}", 4, 50,
      "this 'torque_ratio' creates energy: at a speed ratio of 1 its efficiency, the torque ratio times the speed ratio, is 1.1, and it must not exceed 1 (§4.5, D227)" },
    // inside a segment, with both of its ends allowed: 5 - 5 s, times s, peaks at 1.25
    { "system s { units: m, kg, s; axes: FLU;\nk = map { in s: [0]; out f: [10] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0, 1]; out g: [5, 0]; }\nc: " TEST_TC( "" ) "\n}", 4, 50,
      "at a speed ratio of 0.5 its efficiency, the torque ratio times the speed ratio, is 1.25" },
    { "system s { units: m, kg, s; axes: FLU;\nk = map { in s: [0, 0.5], edges: extrapolate; out f: [10, 20] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0]; out g: [1]; }\nc: " TEST_TC( "" ) "\n}", 4, 33,
      "a torque converter's maps take 'edges: clamp', the default, and 'k' has 'extrapolate' (§4.5, D227)" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "" ) "\nassembly { c.pump <shaft> c.turbine; }\n}", 3, 1,
      "not implemented yet: the torque converter 'c', whose pump and turbine a <shaft> joins" },

    // friction devices (D228-D230)
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [1, 0, 0];\nd: brake, capacity: 0 N-m;\nassembly { world <j> a <d> world; }\nd.cmd <- 1;\n}", 4, 21, "a 'capacity' must be positive (§4.4, §4.5, D228, D232)" },
    { "system s { units: m, kg, s; axes: FLU;\nn = 0;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ne.throttle <- 1;\nc: clutch, capacity: (n - 1) * 1 N-m;\nc.cmd <- 1;\nassembly { c.a <shaft> e.crank; }\n}", 6, 23, "a 'capacity' must be positive" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "lockup: { capacity: -5 N-m; } " ) "\nc.lockup <- 1;\n}", 3, 73, "a 'capacity' must be positive" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "lockup: { capacity: 5 N-m; } " ) "\nc.lockup <- 1.5;\n}", 4, 13, "'c.lockup' takes a command from 0 to 1, and this is always 1.5 (§3.8, D230)" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [1, 0, 0];\nd: brake, capacity: 1 N-m;\nassembly { world <j> a <d> world; }\nx = -0.25;\nd.cmd <- x;\n}", 7, 10, "'d.cmd' takes a command from 0 to 1, and this is always -0.25" },
    { "system s { units: m, kg, s; axes: FLU;\nc: clutch, capacity: 1 N-m;\nc.cmd <- 1;\n}", 2, 1, "nothing gives the clutch 'c' an axis: it takes the axis of what its flanges join, and they join only clutches, or nothing (§4.5, D229)" },
    { "system s { units: m, kg, s; axes: FLU;\nc: clutch, capacity: 1 N-m;\nd: clutch, capacity: 1 N-m;\nc.cmd <- 1;\nd.cmd <- 1;\nassembly { c.b <shaft> d.a; }\n}", 2, 1, "nothing gives the clutch 'c' an axis" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ne.throttle <- 1;\nd: " TEST_DIFF "\nc: clutch, capacity: 1 N-m;\nc.cmd <- 1;\nassembly { e.crank <shaft> c.a; c.b <shaft> d.left; }\n}", 6, 1, "the clutch 'c' joins 'e.crank' and 'd.left', which spin about different axes; a clutch passes the axis through, so they must agree as if a <shaft> joined them (§4.5, D229)" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ne.throttle <- 1;\nf: engine { torque: q; inertia: 1 kg-m2; axis: [-1, 0, 0]; " TEST_CASE " }\nf.throttle <- 1;\nc: clutch, capacity: 1 N-m;\nc.cmd <- 1;\nassembly { e.crank <shaft> c.a; c.b <shaft> f.crank; }\n}", 7, 1, "the clutch 'c' joins 'e.crank' and 'f.crank', whose axes point opposite ways, so each would read the same spin with its own sign; turn one 'axis:' around (§4.5, D229)" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a " TEST_IR_BODY " }\nj: revolute, at: (0, 0, 0), axis: [0, 0, 1];\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ne.throttle <- 1;\nc: clutch, capacity: 1 N-m;\nd: clutch, capacity: 1 N-m;\nc.cmd <- 1;\nd.cmd <- 1;\n"
      "assembly { world <j> a; e.crank <shaft> c.a; c.b <shaft> d.a; d.b <shaft> a; }\n}", 7, 1, "the clutch 'c' joins 'e.crank' and 'a', which spin about different axes" },
    { "system s { units: m, kg, s; axes: FLU;\nc: clutch, capacity: 1 N-m;\nc.cmd <- 1;\nd: " TEST_DIFF "\nassembly { c.a <shaft> c.b; c.b <shaft> d.left; }\n}", 2, 1, "not implemented yet: the clutch 'c', whose two flanges a <shaft> joins" },

    // a static value that is undefined, with no `default:` (D73)
    { "system s { units: m, s; axes: FLU;\nn = 0;\nx = n / n;\n}\nsimulation { outputs { x; } }", 3, 5, "this is undefined, as 0 / 0 is, and no 'default:' says what to use instead (§3.8, D73)" },

    // controllers and gears that change (D59, D77, D232)
    { "system s { units: m, kg, s; axes: FLU;\nl: shift_logic, speed: rpm, up: [60], down: [30], update: 0 ms;\nl.speed <- 1 rpm;\n}", 2, 59, "a controller's 'update' must be positive (§3.9, D77)" },
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 1: 3; 2: 0; } capacity: 7 N-m; axis: [1, 0, 0]; " TEST_CASE " }\nl: shift_logic, speed: rpm, up: [60], down: [30], update: 1 ms;\nl.speed <- 1 rpm;\ng.gear <- l.gear;\n}", 2, 38,
      "a gear's ratio must not be 0" },
    { "system s { units: m, kg, s; axes: FLU;\ng: transmission { ratios: { 1: 3; } capacity: 0 N-m; axis: [1, 0, 0]; " TEST_CASE " }\ng.gear <- 1;\n}", 2, 47, "a 'capacity' must be positive" },

    // the driveline: not implemented yet
    { "system s { units: m, kg, s; axes: FLU;\nd: differential { ratio: 1; bias: 50 N-m; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }\n}", 2, 35,
      "not implemented yet: a bias torque in the IR, for the differential 'd'; only 'open' is" },
    { "system s { units: m, kg, s; axes: FLU;\nd: " TEST_DIFF "\nassembly { d.left <shaft> d.right; }\n}", 2, 1, "not implemented yet: the differential 'd', two of whose own flanges a <shaft> joins" },
    { "system s { units: m, kg, s; axes: FLU;\ng: " TEST_GEARBOX "\ng.gear <- N;\n}", 3, 11, "not implemented yet: neutral, 'N', in the IR" },
    { "system s { units: m, kg, s; axes: FLU;\ng: " TEST_GEARBOX "\ng.gear <- 1;\nassembly { g.input <shaft> g.output; }\n}", 2, 1,
      "not implemented yet: the transmission 'g', whose input and output a <shaft> joins" },
    { "system s { units: m, kg, s; axes: FLU;\n" TEST_TORQUE_MAP "\nr = q, interp: step;\ne: engine { torque: r; inertia: 1 kg-m2; axis: [1, 0, 0]; " TEST_CASE " }\ne.throttle <- 1;\n}", 4, 21,
      "not implemented yet: 'interp: step' in the IR, for the map 'r'; only linear is" },
    { "system s { units: m, kg, s; axes: FLU;\nq = map { in t: [0, 1]; in w: [0, 1] rpm, edges: error; out T: [[0, 1 ; 2, 3]] N-m; }\ne: " TEST_ENGINE "\ne.throttle <- 1;\n}", 3, 21,
      "not implemented yet: 'edges: error' in the IR, for the map 'q'; only clamp is" },

    { "system s { units: m, kg, s; axes: FLU;\nq = map { in t: [0, 1]; in w: [0, 1] rpm; out T: [[0, 1 ; 2, 3]] N-m; edges: extrapolate; }\ne: " TEST_ENGINE "\ne.throttle <- 1;\n}", 3, 21,
      "not implemented yet: 'edges: extrapolate' in the IR, for the map 'q'; only clamp is" },

    // a pid: a loop at one instant, and its period (D77, D84)
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: continuous; }\nc.input <- c.output;\nc.setpoint <- 1;\n}", 5, 12, "'c' depends on itself at the same instant; a loop needs a state in it, as a sampled controller or a body's speed is (§3.9, D84)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: continuous; }\nd: pid { kp: 1; ki: 2; kd: 0; update: continuous; }\nc.input <- 1;\nc.setpoint <- 2 * d.output;\nd.input <- c.output;\nd.setpoint <- 1;\n}", 8, 12, "'c' depends on itself at the same instant; a loop needs a state in it, as a sampled controller or a body's speed is (§3.9, D84)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 0 ms; }\nc.input <- 1;\nc.setpoint <- 1;\n}", 4, 39, "a controller's 'update' must be positive (§3.9, D77)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nu: open;\n}\nsimulation {\nu <- c.output;\nc: pid { kp: 1; ki: 2; kd: 0; update: continuous; }\nc.input <- u;\nc.setpoint <- 1;\n}", 9, 12, "'u' depends on itself at the same instant; a loop needs a state in it, as a sampled controller or a body's speed is (§3.9, D84)" },

    // tires, the ground and planar joints (D96, D237-D239)
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.5)", TEST_TIRE, "" ), 4, 20,
      "the 'at:' of the tire 't' is 0.05 m off its wheel's spin axis, and must be on it (§4.9, D97)" },
    { TEST_TIRE_RIG( "", "surface: { z: 0; mu: -1; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 2, 92,
      "a surface's 'mu' must not be negative (§4.10)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", "pressure: 0 kPa; unloaded_radius: 450 mm; section_width: 300 mm; " TEST_TIRE_BELT TEST_TIRE_WALL TEST_TIRE_TREAD, "" ), 4, 44,
      "a tire's 'pressure' must be positive (§4.9)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", "pressure: 240 kPa; unloaded_radius: 100 mm; section_width: 300 mm; " TEST_TIRE_BELT TEST_TIRE_WALL TEST_TIRE_TREAD, "" ), 4, 1,
      "the tire 't' has no 'profile:', so its tread is a half-circle as wide as the tire, and its radius is less than half its width (§4.9, D237)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE "belt: { mass: 18 kg; inertia: diag(1.5, 3, 1.6) kg-m2; } " TEST_TIRE_WALL TEST_TIRE_TREAD, "" ), 4, 131,
      "a tire's belt spins about its own y, so its inertia is diag(a, b, a), with a and b positive (§4.9, D154)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT "sidewall: { stiffness: [| 1 0 3 N/m ; 4 5 6 N-m/rad |]; damping: [| 0 1 2 N-s/m ; 3 4 5 N-m-s/rad |]; } " TEST_TIRE_TREAD, "" ), 4, 181,
      "all six of a sidewall's stiffnesses must be positive: nothing else holds the belt to its wheel (§4.9, D86)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT "sidewall: { stiffness: [| 1 2 3 N/m ; 4 5 6 N-m/rad |]; damping: [| 0 -1 2 N-s/m ; 3 4 5 N-m-s/rad |]; } " TEST_TIRE_TREAD, "" ), 4, 223,
      "a sidewall's damping must not be negative (§4.9)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL "tread: { shear_stiffness: [6, 5, 4] N/m3; } ", "" ), 4, 288,
      "'shear_stiffness' takes two, [along, across] the tread (§4.9, D113)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL "tread: { shear_stiffness: [6, 0] N/m3; } ", "" ), 4, 288,
      "both of a tread's shear stiffnesses must be positive (§4.9, D113)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL "tread: { shear_stiffness: [6, 5] N/m3; mu_scale: 0; } ", "" ), 4, 311,
      "a tire's 'mu_scale' must be positive (§4.9)" },
    { TEST_TIRE_RIG( "q = map { in y: [-100, 150] mm; out drop: [0, 1] mm; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "profile: q; ", "" ), 5, 312,
      "the 'y' of a tire's profile runs over exactly its 'section_width', from minus half of it to plus half, and that of 'q' doesn't (§4.9, D111)" },
    { TEST_TIRE_RIG( "q = map { in y: [-150, 150] mm; out drop: [0, -1] mm; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "profile: q; ", "" ), 5, 312,
      "the 'drop' of a tire's profile is from 0 to less than its 'unloaded_radius', and entry 2 of 'q' isn't (§4.9, D111)" },
    { TEST_TIRE_RIG( "q = map { in y: [-150, 150] mm; out drop: [2, 1] mm; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "profile: q; ", "" ), 5, 312,
      "the 'drop' of a tire's profile reaches 0 somewhere, at its 'unloaded_radius', and that of 'q' doesn't (§4.9, D111)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100] mm; out force: [1, 5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "a tire's insert pushes with nothing until the tire is squashed, and that of 'q' has a 'force' at 0 'deflection' (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [-10, 10] mm; out force: [0, 5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "a tire's insert pushes with nothing until the tire is squashed, and that of 'q' has a 'force' at 0 'deflection' (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [50, 100] mm; out force: [2, 5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "a tire's insert pushes with nothing until the tire is squashed, and that of 'q' has a 'force' at 0 'deflection' (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100] mm; out force: [0, -5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "a tire's insert only pushes back, so its 'force' is never negative, and that of 'q' is somewhere (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 50, 100] mm; out force: [0, 5, 4] N; edges: extrapolate; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "a tire's insert only pushes back, so its 'force' is never negative, and that of 'q' is somewhere (§4.9, D247)" },
    // the basic tire (D256, D257, D259, D260)
    { TEST_BASIC_RIG( "lateral: { peak: [1, 0.8, 0.7]; } ", "" ), 4, 46, "'peak' takes two, [at half the rated load, at the rated load] (§4.9, D256)" },
    { TEST_BASIC_RIG( "lateral: { peak: [1, 0]; } ", "" ), 4, 46, "both of a tire's 'peak' must be positive (§4.9, D256)" },
    { TEST_BASIC_RIG( "test_mu: 0; ", "" ), 4, 38, "a tire's 'test_mu' must be positive (§4.9)" },
    { TEST_BASIC_RIG( "rolling_resistance: -1; ", "" ), 4, 49, "a tire's 'rolling_resistance' must not be negative (§4.9, D259)" },
    { TEST_BASIC_RIG( "lateral: { sliding: [0.5, 1.5]; } ", "" ), 4, 49,
      "the numbers of the tire 't' conflict at its rated load: its sideways 'sliding' is above its 'peak', 1.5 and 1 (§4.9, D260)" },
    { TEST_BASIC_RIG( "longitudinal: { peak_slip: [0.1, 0.5]; } ", "" ), 4, 56,
      "the numbers of the tire 't' conflict at half its rated load: its forward 'peak_slip' is 0.1, and must be at least 2 * peak / stiffness, 0.1846, or the curve would have to start stiffer than its 'stiffness' (§4.9, D260)" },
    { TEST_BASIC_RIG( "longitudinal: { sliding_slip: [0.1, 0.5]; } ", "" ), 4, 59,
      "the numbers of the tire 't' conflict at half its rated load: its forward 'sliding_slip' is below its 'peak_slip', 0.1 and 0.2308 (§4.9, D260)" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\np: planar, at: (0, 0, 0), normal: [0, 0, 1], axis: [1, 0, 1];\nassembly { world <p> a; }\n}", 3, 52,
      "a planar joint's 'axis' lies in its plane, perpendicular to 'normal' (§4.3, D96)" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { a { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\np: planar, at: (0, 0, 0), normal: [0, 0, 0], axis: [1, 0, 1];\nassembly { world <p> a; }\n}", 3, 35,
      "a planar joint's normal must not be zero (§4.3)" },
};

static void test_irErrorCases( void )
{
    ut_beginModule( "IR errors" );
    for ( uint32_t i = 0 ; i < sizeof( irErrorCases ) / sizeof( irErrorCases[0] ) ; i++ )
    {
        IrErrorCase *kase = &irErrorCases[i];

        char shown[512];
        test_showText( shown, sizeof( shown ), kase->text );

        Unit     units[2];
        uint32_t count = test_makeModelUnits( units, kase->text );
        if ( count == 0 )
        {
            ut_reportTestResult( false, "%s", shown );
            continue;
        }

        Model     model;
        IrModel   ir;
        LoadError error;
        bool      loaded;
        bool      lowered;
        bool      ok   = test_lower( units, count, &model, &ir, &error, &loaded, &lowered );
        bool      pass = !ok
                      && error.unit == 0
                      && error.line == kase->line
                      && error.col  == kase->col
                      && strstr( error.message, kase->fragment ) != NULL;

        ut_reportTestResult( pass, "%s  at %u:%u", shown, kase->line, kase->col );
        if ( ok )         printf( "        lowered without error\n" );
        else if ( !pass ) printf( "        got %u:%u: %s\n", error.line, error.col, error.message );

        if ( lowered ) IrModel_free( &ir );
        if ( loaded )  Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Golden dump
//////////////////////////////////////////////////////////////////////////////

// Lower `examplesDir/name.ombd` and compare its dump with `goldenDir/name.ir`.
static void test_goldenIr( const char *examplesDir, const char *goldenDir, const char *name )
{
    char modelPath[1024];
    char goldenPath[1024];
    snprintf( modelPath,  sizeof( modelPath ),  "%s/%s.ombd", examplesDir, name );
    snprintf( goldenPath, sizeof( goldenPath ), "%s/%s.ir",   goldenDir,   test_fileName( name ) );

    Source source;
    Source golden;
    bool   haveModel  = tryReadFile( modelPath,  &source );
    bool   haveGolden = tryReadFile( goldenPath, &golden );
    bool   pass       = false;
    char  *dump       = NULL;

    if ( haveModel && haveGolden )
    {
        Unit unit;
        if ( test_makeUnit( &unit, modelPath, source.text ) )
        {
            Model     model;
            IrModel   ir;
            LoadError error;
            bool      loaded;
            bool      lowered;
            if ( test_lower( &unit, 1, &model, &ir, &error, &loaded, &lowered ) )
            {
                dump = test_irDump( &ir );
                pass = strlen( dump ) == golden.size && memcmp( dump, golden.text, golden.size ) == 0;
            }
            else
            {
                printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
            }
            if ( lowered ) IrModel_free( &ir );
            if ( loaded )  Model_free( &model );
            test_freeUnit( &unit );
        }
    }
    ut_reportTestResult( pass, "%s.ombd matches %s.ir", name, name );

    free( dump );
    if ( haveModel )  Source_free( &source );
    if ( haveGolden ) Source_free( &golden );
}

//////////////////////////////////////////////////////////////////////////////
// All IR tests
//////////////////////////////////////////////////////////////////////////////

void ir_ut( const char *examplesDir, const char *goldenDir )
{
    test_irCases();
    test_irErrorCases();

    ut_beginModule( "Golden IR" );
    test_goldenIr( examplesDir, goldenDir, "Pendulum" );
    test_goldenIr( examplesDir, goldenDir, "SliderCrank" );
    test_goldenIr( examplesDir, goldenDir, "SpringMass" );
    test_goldenIr( examplesDir, goldenDir, "SpinUp" );
    test_goldenIr( examplesDir, goldenDir, "EngineMount" );
    test_goldenIr( examplesDir, goldenDir, "OpenDiff" );
    test_goldenIr( examplesDir, goldenDir, "TorqueConverter" );
    test_goldenIr( examplesDir, goldenDir, "ClutchBrake" );
    test_goldenIr( examplesDir, goldenDir, "AutoShift" );
    test_goldenIr( examplesDir, goldenDir, "SpeedHold" );
    test_goldenIr( examplesDir, goldenDir, "wheeled/tire_slope" );
    test_goldenIr( examplesDir, goldenDir, "wheeled/hmmwv" );
    test_goldenIr( examplesDir, goldenDir, "wheeled/rear_suspension" );
    test_goldenIr( examplesDir, goldenDir, "wheeled/bump_rig" );
    test_goldenIr( examplesDir, goldenDir, "wheeled/m1037_course" );
    ut_endModule();
}
