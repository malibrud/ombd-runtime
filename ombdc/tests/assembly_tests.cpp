// assembly_tests.cpp -- tests of connectors and assembly (Specification.md §3.7).
//
// Each case is a model run through loading, type checking and the assembly
// stage. A passing case is compared on a summary of its links, in order:
//     connector from->to ; connector from->to
// A failing case gives where the first error is, and a fragment of its message.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/assembly.h"
#include "../src/types.h"
#include "unit_test.h"

// Well-typed fillers, so that each case shows only its wiring.
#define TEST_BODY   "{ mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; }"
#define TEST_JOINT  "revolute, at: (0, 0, 0) m, axis: [0, 1, 0]"
#define TEST_SPRING "TSDA, rate: 1 N/m, free: 1 m, p1: (0, 0, 0) m, p2: (0, 0, 0) m"

// The model's links, as above.
static void test_linkSummary( const Model *m, char *out, uint32_t size )
{
    uint32_t used = 0;
    out[0] = '\0';
    for ( uint32_t i = 0 ; i < m->linkCount ; i++ )
    {
        const Link   *link = &m->links[i];
        const Symbol *c    = &m->symbols[ link->connector ];
        const Symbol *from = &m->symbols[ link->from ];
        const Symbol *to   = &m->symbols[ link->to ];
        int n = snprintf( out + used, size - used, "%s%.*s %.*s%s%s->%.*s%s%s", i > 0 ? " ; " : "", (int)c->length, c->name,
                          (int)from->length, from->name, link->fromPort != NULL ? "." : "", link->fromPort != NULL ? link->fromPort->name : "",
                          (int)to->length, to->name, link->toPort != NULL ? "." : "", link->toPort != NULL ? link->toPort->name : "" );
        if ( n > 0 && used + (uint32_t)n < size ) used += (uint32_t)n;
    }
}

// Run every stage through §3.7. `loaded` says whether the model needs freeing.
static bool test_checkAssembly( Unit *units, uint32_t count, Model *model, LoadError *error, bool *loaded )
{
    *loaded = tryLoadModel( units, count, model, error );
    return *loaded && tryCheckTypes( model, error ) && tryCheckAssembly( model, error );
}

//////////////////////////////////////////////////////////////////////////////
// Models that check
//////////////////////////////////////////////////////////////////////////////

struct AssemblyCase
{
    const char *text;
    const char *links;
};

static AssemblyCase assemblyCases[] =
{
    // no connectors, no links
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\n}", "" },

    // one link, in endpoint order (D159)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a; }\n}", "j world->a" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { a <j> world; }\n}", "j a->world" },

    // a chain line is a link per slot (D30)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\n"
      "assembly { world <j> a <k> b; }\n}", "j world->a ; k a->b" },

    // a closed loop is lines meeting at the same bodies, and a TSDA joins two bodies (§4.4)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nc: " TEST_SPRING ";\n"
      "assembly { world <j> a; a <k> b; b <c> world; }\n}", "j world->a ; k a->b ; c b->world" },

    // a bushing joins two bodies (D62)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nm: bushing, frame: <[ (0, 0, 0) m, <1> ]>, stiffness: [| 1 1 1 N/m ; 1 1 1 N-m/rad |];\n"
      "assembly { a <m> b; }\n}", "m a->b" },

    // so does a brake, whose wheel's bearing may join it to another body than the carrier (D228)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nd: brake, capacity: 1 N-m;\n"
      "assembly { a <d> b; b <lock> world <j> a; }\nd.cmd <- true;\n}", "d a->b ; lock b->world ; j world->a" },

    // an instance of a shared definition is a connector too (D152)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\ncoil = TSDA, rate: 1 N/m, free: 1 m;\n"
      "c: coil, p1: (0, 0, 0) m, p2: (0, 0, 0) m;\nassembly { world <c> a; }\n}", "c world->a" },

    // sections carry no meaning, so links pool across `assembly` blocks, in any order (D22, §0)
    { "system s { units: m; axes: FLU;\nassembly { a <k> b; }\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\n"
      "assembly { world <j> a; }\n}", "k a->b ; j world->a" },

    // a nested system wires its own connectors
    { "system s { units: m; axes: FLU;\nsystem t { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a; }\n}\n}", "j world->a" },

    // or an enclosing system wires them, and its bodies, by path (D181, D182)
    { "system s { units: m; axes: FLU;\nsystem t { units: m; axes: FLU;\nj: " TEST_JOINT ";\n}\nbodies { b " TEST_BODY " }\nassembly { world <t.j> b; }\n}",
      "j world->b" },
    { "system s { units: m; axes: FLU;\nsystem t { units: m; axes: FLU;\nbodies { u " TEST_BODY " }\nj: " TEST_JOINT ";\n}\nbodies { b " TEST_BODY " }\n"
      "assembly { b <t.j> t.u; }\n}", "j b->u" },
    { "system s { units: m; axes: FLU;\nsystem t { units: m; axes: FLU;\nsystem v { units: m; axes: FLU;\nbodies { u " TEST_BODY " }\nj: " TEST_JOINT ";\n}\n}\n"
      "assembly { world <t.v.j> t.v.u; }\n}", "j world->u" },

    // a built-in connector type with no properties, written in the slot, is a fresh instance at each use (D170)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nassembly { world <lock> a; a <lock> b; }\n}",
      "lock world->a ; lock a->b" },

    // the new joints are body-to-body connectors (§4.3)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: spherical, at: (0, 0, 0);\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\n"
      "u: universal, (0, 0, 0), (1, 0, 0), (0, 1, 0);\nassembly { world <k> a <j> b; a <u> b; }\n}", "k world->a ; j a->b ; u a->b" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: lock;\nd: distance, (0, 0, 0), (1, 0, 0);\n"
      "assembly { world <j> a <d> b; }\n}", "j world->a ; d a->b" },

    // force drivers on one DOF add; a motion driver may sit beside drivers of other DOFs (D20, D21)
    { "system s {\nunits: m, s; axes: FLU;\nbodies { a " TEST_BODY " }\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\nj: revolute, at: (0, 0, 0), axis: [0, 0, 1];\n"
      "assembly { world <k> a; a <j> world; }\nk.disp.force <- 1 N;\nk.disp.force <- 2 N;\nj.angle.vel <- 1 rad/s;\n}", "k world->a ; j a->world" },

    // each link is checked on its own, so a chain may close a loop (D179)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\n"
      "assembly { world <lock> a; a <j> b <k> a; }\n}", "lock world->a ; j a->b ; k b->a" },

    // the driveline (§4.5): a housing is a body by its `case` port or an alias, and a <shaft> joins flanges, or a body on its own revolute
    { "system s { units: m; axes: FLU;\n" TEST_TORQUE_MAP "\nengine: " TEST_ENGINE "\ng: " TEST_GEARBOX "\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\n"
      "engine.throttle <- 1;\ng.gear <- 2;\nassembly { world <lock> engine.block <fixed> g.case; world <j> a; engine.crank <shaft> g.input; g.output <shaft> a; }\n}",
      "lock world->engine.case ; fixed engine.case->g.case ; j world->a ; shaft engine.crank->g.input ; shaft g.output->a" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\ng.gear <- N;\nassembly { g.input <shaft> g.output; }\n}", "shaft g.input->g.output" },   // two ports of one component differ
};

static void test_assemblyCases( void )
{
    ut_beginModule( "Assembly" );
    for ( uint32_t i = 0 ; i < sizeof( assemblyCases ) / sizeof( assemblyCases[0] ) ; i++ )
    {
        AssemblyCase *kase = &assemblyCases[i];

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
        LoadError error;
        bool      loaded;
        bool      checked = test_checkAssembly( units, count, &model, &error, &loaded );
        char      summary[512];
        summary[0] = '\0';
        if ( checked ) test_linkSummary( &model, summary, sizeof( summary ) );

        bool pass = checked && strcmp( summary, kase->links ) == 0;
        ut_reportTestResult( pass, "%s", shown );
        if ( !checked )
        {
            printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        }
        else if ( !pass )
        {
            printf( "        expected %s\n", kase->links );
            printf( "        got      %s\n", summary );
        }

        if ( loaded ) Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Models that don't
//////////////////////////////////////////////////////////////////////////////

struct AssemblyErrorCase
{
    const char *text;
    uint32_t    line;
    uint32_t    col;
    const char *fragment;
};

static AssemblyErrorCase assemblyErrorCases[] =
{
    // exactly one link (D162)
    { "system s { units: m;\nj: " TEST_JOINT ";\n}",                                                        2, 1,  "'j' is declared but never wired (D162)" },
    { "system s { units: m;\nc: " TEST_SPRING ";\n}",                                                       2, 1,  "'c' is declared but never wired" },
    { "system s { units: m;\nsystem t { units: m;\nj: " TEST_JOINT ";\n}\n}",                                         3, 1,  "'j' is declared but never wired" },
    { "system s { units: m;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a <j> b; }\n}",
      4, 25, "'j' is already wired at 4:19; a connector is in exactly one link (D162)" },
    { "system s { units: m;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a; }\nassembly { a <j> world; }\n}",
      5, 15, "'j' is already wired at 4:19" },

    // endpoints against the signature (§3.7, D159)
    { "system s { units: m;\np = 1;\nj: " TEST_JOINT ";\nassembly { world <j> p; }\n}",
      4, 22, "'p' is a value, but the second endpoint of the revolute 'j' must be a body or 'world'" },
    { "system s { units: m;\np = 1;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { p <j> a; }\n}",
      5, 12, "'p' is a value, but the first endpoint of the revolute 'j' must be a body or 'world'" },
    { "system s { units: m;\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nassembly { world <j> k; }\n}",
      4, 22, "'k' is a revolute, but the second endpoint" },
    { "system s { units: m;\nj: " TEST_JOINT ";\nassembly { world <j> time; }\n}",
      3, 22, "'time' is a built-in value, but the second endpoint" },
    { "system s { units: m;\ncoil = TSDA, rate: 1 N/m, free: 1 m;\nc: coil, p1: (0, 0, 0) m, p2: (0, 0, 0) m;\nassembly { world <c> coil; }\n}",
      4, 22, "'coil' is a shared definition, but the second endpoint of the TSDA 'c' must be a body or 'world'" },

    // lookup stops at a nested system, so a bare name doesn't reach its connector; a path does (D169, D181)
    { "system s { units: m;\nsystem t { units: m;\nj: " TEST_JOINT ";\n}\nbodies { a " TEST_BODY " }\nassembly { world <j> a; }\n}",
      6, 19, "'j' is neither a declared connector nor a built-in connector type" },

    // exactly one link spans the system tree (D162, D181)
    { "system s { units: m;\nsystem t { units: m;\nbodies { u " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> u; }\n}\n"
      "assembly { world <t.j> t.u; }\n}", 7, 19, "'j' is already wired at 5:19" },

    // a path endpoint is checked against the signature like any other (D182)
    { "system s { units: m;\nsystem t { units: m;\nk: " TEST_JOINT ";\n}\nj: " TEST_JOINT ";\nassembly { world <j> t.k; }\n}",
      6, 22, "'k' is a revolute, but the second endpoint of the revolute 'j' must be a body or 'world'" },

    // a link's two endpoints differ (D179)
    { "system s { units: m;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { a <j> a; }\n}",
      4, 15, "'j' links 'a' to itself; a link's two endpoints must differ (D179)" },
    { "system s { units: m;\nj: " TEST_JOINT ";\nassembly { world <j> world; }\n}",
      3, 19, "'j' links 'world' to itself" },
    { "system s { units: m;\nsystem t { units: m;\nbodies { u " TEST_BODY " }\nj: " TEST_JOINT ";\n}\nassembly { t.u <t.j> t.u; }\n}",
      6, 17, "'j' links 'u' to itself" },

    // a built-in type in a slot has no properties, so it must need none (D170, §4)
    { "system s { units: m;\nbodies { a " TEST_BODY " }\nassembly { world <revolute> a; }\n}",
      3, 19, "a 'revolute' written in a slot is a fresh instance with no properties, and it requires 'at'" },

    // a DOF takes at most one motion driver, and a prescribed one no force driver (§3.7, D20, D21)
    { "system s {\nunits: m, s;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a; }\n"
      "j.angle.vel <- 1 rad/s;\nj.angle.pos <- 1 rad;\n}", 7, 1, "'j.angle' is already prescribed at 6:1; a DOF takes at most one motion driver (§3.7, D20)" },
    { "system s {\nunits: m, s;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a; }\n"
      "j.angle.torque <- 1 N-m;\nj.angle.acc <- 1 rad/s2;\n}", 7, 1, "'j.angle' has a force driver at 6:1, and a prescribed DOF takes no force driver (§3.7, D21)" },
    { "system s {\nunits: m, s;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a; }\n"
      "j.angle.pos <- 1 rad;\n}\nsimulation {\nj.angle.torque <- 1 N-m;\n}", 9, 1, "'j.angle' has a motion driver at 6:1" },

    // the driveline (§4.5): signatures, a body in the power path, and signal inputs
    // a brake's wheel has one revolute of its own (D228), and a command is bound once, as any signal input is
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nd: brake, capacity: 1 N-m;\nd.cmd <- 1;\nassembly { world <j> b; world <lock> a; a <d> b; b <k> world; }\n}", 7, 41, "the brake 'd' acts about the axis of its wheel's one revolute, and 'a' has 0; the wheel is the first endpoint (§4.4, D228)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nd: brake, capacity: 1 N-m;\nd.cmd <- 1;\nassembly { world <j> a <k> b; a <d> world; }\n}", 7, 31, "the brake 'd' acts about the axis of its wheel's one revolute, and 'a' has 2" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nd: brake, capacity: 1 N-m;\nd.cmd <- 1;\nassembly { world <j> a; world <k> b; world <d> a; }\n}", 7, 38, "the brake 'd' has 'world' as its wheel; the wheel is the first endpoint, and the body it's braked against the second (§4.4, D228)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nd: brake, capacity: 1 N-m;\nassembly { world <j> a; world <k> b; a <d> b; }\n}", 5, 1, "'d.cmd' is never bound; a signal input is bound exactly once, as in 'd.cmd <- s;' (§3.7, D80)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " b " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\nd: brake, capacity: 1 N-m;\nd.cmd <- 1;\nd.cmd <- true;\nassembly { world <j> a; world <k> b; a <d> b; }\n}", 7, 1, "'d.cmd' is already bound at 6:1" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nassembly { world <brake> a; }\n}", 3, 19, "a 'brake' written in a slot is a fresh instance with no properties, and it requires 'capacity'" },
    { "system s { units: m; axes: FLU;\nc: clutch, capacity: 1 N-m;\n}", 2, 1, "'c.cmd' is never bound" },
    { "system s { units: m; axes: FLU;\nc: clutch, capacity: 1 N-m;\nassembly { c.cmd <shaft> c.a; }\n}", 3, 12, "'c.cmd' is a signal input, but" },
    { "system s { units: m, s, kg; axes: FLU;\n" TEST_TC_MAPS "\nc: " TEST_TC( "lockup: { capacity: 1 N-m; } " ) "\n}", 3, 1, "'c.lockup' is never bound" },

    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\nassembly { g.foo <shaft> g.input; }\n}", 3, 12, "the transmission 'g' has no port 'foo' (§4.5)" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\nassembly { g.case <shaft> world; }\n}", 3, 27, "'world' is the ground, but the second endpoint of the shaft 'shaft' must be a rotational port or a body" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\nassembly { world <fixed> g.input; }\n}", 3, 26, "'g.input' is a rotational port, but the second endpoint of the fixed 'fixed' must be a body or 'world'" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\nassembly { g.gear <shaft> g.input; }\n}", 3, 12, "'g.gear' is a signal input, but" },
    { "system s { units: m; axes: FLU;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\nassembly { world <lock> e; }\n}", 4, 25, "'e' is an engine, but the second endpoint" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\nassembly { g.input <shaft> g.input; }\n}", 3, 21, "'shaft' links 'g' to itself" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\ng: " TEST_GEARBOX "\ng.gear <- 1;\nassembly { g.output <shaft> a; }\n}", 5, 12,
      "a <shaft> ties only the spin of 'a', so the body must be located by its own revolute, such as a bearing, and it has none (§4.5, D65)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nk: " TEST_JOINT ";\ng: " TEST_GEARBOX "\ng.gear <- 1;\n"
      "assembly { g.output <shaft> a; world <j> a; a <k> g.case; }\n}", 7, 12, "not implemented yet: a <shaft> on 'a', which has 2 revolutes" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\n}",                  2, 1,  "'g.gear' is never bound; a signal input is bound exactly once, as in 'g.gear <- s;' (§3.7, D80)" },
    { "system s { units: m; axes: FLU;\ng: " TEST_GEARBOX "\ng.gear <- 1;\ng.gear <- 2;\n}", 4, 1, "'g.gear' is already bound at 3:1; a signal input is bound exactly once (§3.7)" },

    // every system states its axes, checked after every other error, and never takes its parent's (D219)
    { "system s { units: m;\nbodies { a " TEST_BODY " }\n}",                                    1, 8, "the system 's' states no 'axes:'; every system names its axis convention, as 'axes: FLU;' (D219)" },
    { "system s { units: m; axes: FLU;\nsystem t { units: m;\nbodies { a " TEST_BODY " }\n}\n}", 2, 8, "the system 't' states no 'axes:'" },

    // not implemented yet
    { "system s { units: m;\nbodies { a " TEST_BODY " }\nj: " TEST_JOINT ";\nassembly { world <j> a.flange; }\n}",
      4, 22, "not implemented yet: a path as an endpoint, other than a component's port" },

    // a load has its force or its torque bound, or both, each once (D242)
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nw: load, at: (0, 0, 0);\nassembly { world <w> a; }\n}", 3, 1, "nothing binds the load 'w'; it needs a force or a torque, or both, as in 'w.force <- F;' (§4.4, D242)" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nw: load, at: (0, 0, 0);\nw.force <- [0, 0, 1] N;\nw.force <- [0, 0, 2] N;\nassembly { world <w> a; }\n}", 5, 1, "'w.force' is already bound at 4:1" },
    { "system s { units: m; axes: FLU;\nbodies { a " TEST_BODY " }\nassembly { world <load> a; }\n}", 3, 19, "a 'load' written in a slot is a fresh instance with no properties, and it requires 'at'" },

    // a pid's inputs, and an open signal that the experiment binds (§3.7, §3.8)
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 10 Hz; }\nc.input <- 1;\n}", 4, 1, "'c.setpoint' is never bound; a signal input is bound exactly once, as in 'c.setpoint <- s;' (§3.7, D80)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 10 Hz; }\nc.input <- 1;\nc.setpoint <- 1;\nc.input <- 2;\n}", 7, 1, "'c.input' is already bound at 5:1; a signal input is bound exactly once (§3.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nu: open;\n}\nsimulation {\nu <- 1;\nu <- 2;\n}", 8, 1, "'u' is already bound at 7:1; an open signal is bound at most once (§3.8, D80)" },

    // a tire goes from a wheel with a revolute to a body with a surface (D90, D97)
    { TEST_TIRE_RIG( "", "", "(0, 0, 0.45)", TEST_TIRE, "" ), 5, 22,
      "the tire 't' rolls on 'r', which has no 'surface:'; say where its ground is, as in 'surface: { z: 0; mu: 0.85; }' (§4.10, D90)" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { w { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nt: tire_ombd { at: (0, 0, 0); pressure: 240 kPa; unloaded_radius: 450 mm; section_width: 300 mm; belt: { mass: 18 kg; inertia: diag(1.5, 3, 1.5) kg-m2; } sidewall: { stiffness: [| 1 2 3 N/m ; 4 5 6 N-m/rad |]; damping: [| 0 1 2 N-s/m ; 3 4 5 N-m-s/rad |]; } tread: { shear_stiffness: [6, 5] N/m3; } }\nassembly { world <j> w <t> world; }\n}", 5, 22,
      "the tire 't' rolls on 'world', which has no 'surface:'; give one to a body, such as a road locked to world (§4.10, D90)" },
    { "system s { units: m, kg, s; axes: FLU;\nbodies { w { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } r { mass: 1 kg; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; surface: { z: 0; mu: 1; } } }\nj: prismatic, at: (0, 0, 0), axis: [0, 1, 0];\nt: tire_ombd { at: (0, 0, 0); pressure: 240 kPa; unloaded_radius: 450 mm; section_width: 300 mm; belt: { mass: 18 kg; inertia: diag(1.5, 3, 1.5) kg-m2; } sidewall: { stiffness: [| 1 2 3 N/m ; 4 5 6 N-m/rad |]; damping: [| 0 1 2 N-s/m ; 3 4 5 N-m-s/rad |]; } tread: { shear_stiffness: [6, 5] N/m3; } }\nassembly { world <j> w <t> r; }\n}", 5, 22,
      "the tire 't' spins about its wheel's one revolute, and 'w' has 0; the wheel is the first endpoint, and the ground the second (§4.9, D97)" },
};

static void test_assemblyErrorCases( void )
{
    ut_beginModule( "Assembly errors" );
    for ( uint32_t i = 0 ; i < sizeof( assemblyErrorCases ) / sizeof( assemblyErrorCases[0] ) ; i++ )
    {
        AssemblyErrorCase *kase = &assemblyErrorCases[i];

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
        LoadError error;
        bool      loaded;
        bool      checked = test_checkAssembly( units, count, &model, &error, &loaded );
        bool      pass    = !checked
                         && error.unit == 0
                         && error.line == kase->line
                         && error.col  == kase->col
                         && strstr( error.message, kase->fragment ) != NULL;

        ut_reportTestResult( pass, "%s  at %u:%u", shown, kase->line, kase->col );
        if ( checked )    printf( "        checked without error\n" );
        else if ( !pass ) printf( "        got %u:%u: %s\n", error.line, error.col, error.message );

        if ( loaded ) Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Golden dump
//////////////////////////////////////////////////////////////////////////////

// Check `examplesDir/name.ombd` and compare its dump with `goldenDir/name.assembly`.
static void test_goldenAssembly( const char *examplesDir, const char *goldenDir, const char *name )
{
    char modelPath[1024];
    char goldenPath[1024];
    snprintf( modelPath,  sizeof( modelPath ),  "%s/%s.ombd",     examplesDir, name );
    snprintf( goldenPath, sizeof( goldenPath ), "%s/%s.assembly", goldenDir,   test_fileName( name ) );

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
            LoadError error;
            bool      loaded;
            if ( test_checkAssembly( &unit, 1, &model, &error, &loaded ) )
            {
                uint32_t size = Model_formatAssembly( &model, NULL, 0 );
                dump = (char *)malloc( (size_t)size + 1 );
                Model_formatAssembly( &model, dump, size + 1 );
                pass = size == golden.size && memcmp( dump, golden.text, size ) == 0;
            }
            else
            {
                printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
            }
            if ( loaded ) Model_free( &model );
            test_freeUnit( &unit );
        }
    }
    ut_reportTestResult( pass, "%s.ombd matches %s.assembly", name, name );

    free( dump );
    if ( haveModel )  Source_free( &source );
    if ( haveGolden ) Source_free( &golden );
}

//////////////////////////////////////////////////////////////////////////////
// All assembly tests
//////////////////////////////////////////////////////////////////////////////

void assembly_ut( const char *examplesDir, const char *goldenDir )
{
    test_assemblyCases();
    test_assemblyErrorCases();

    ut_beginModule( "Golden assembly" );
    test_goldenAssembly( examplesDir, goldenDir, "Pendulum" );
    test_goldenAssembly( examplesDir, goldenDir, "SliderCrank" );
    test_goldenAssembly( examplesDir, goldenDir, "SpringMass" );
    test_goldenAssembly( examplesDir, goldenDir, "SpinUp" );
    test_goldenAssembly( examplesDir, goldenDir, "EngineMount" );
    test_goldenAssembly( examplesDir, goldenDir, "OpenDiff" );
    test_goldenAssembly( examplesDir, goldenDir, "TorqueConverter" );
    test_goldenAssembly( examplesDir, goldenDir, "ClutchBrake" );
    test_goldenAssembly( examplesDir, goldenDir, "AutoShift" );
    test_goldenAssembly( examplesDir, goldenDir, "SpeedHold" );
    test_goldenAssembly( examplesDir, goldenDir, "wheeled/tire_slope" );
    test_goldenAssembly( examplesDir, goldenDir, "wheeled/hmmwv" );
    test_goldenAssembly( examplesDir, goldenDir, "wheeled/rear_suspension" );
    test_goldenAssembly( examplesDir, goldenDir, "wheeled/bump_rig" );
    test_goldenAssembly( examplesDir, goldenDir, "wheeled/m1037_course" );
    ut_endModule();
}
