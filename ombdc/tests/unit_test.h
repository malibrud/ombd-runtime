// unit_test.h -- a small test reporter (after compilerExperiments).
//
// Tests are grouped in modules. Each test reports pass or fail with a
// printf-style description; the totals give the failure count.

#pragma once

void ut_beginModule( const char *name );
void ut_endModule( void );
void ut_reportTestResult( bool passed, const char *format, ... );

// Print the totals and return the number of failed tests.
int ut_reportTotals( void );

// Well-formed driveline parts (§4.5), so that a case shows only what it tests.
// TEST_TORQUE_MAP defines `q`, the map that TEST_ENGINE names, and
// TEST_TC_MAPS the two that TEST_TC does. No line ends.
#define TEST_CASE       "case: { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; }"
#define TEST_TORQUE_MAP "q = map { in t: [0, 1]; in w: [0, 100] rad/s; out T: [[0, -1 ; 10, 0]] N-m; } "
#define TEST_ENGINE     "engine { torque: q; inertia: 0.1 kg-m2; axis: [1, 0, 0]; " TEST_CASE " }"
#define TEST_DIFF       "differential { ratio: 4; bias: open; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }"
#define TEST_TC_MAPS    "k = map { in s: [0, 0.8]; out f: [10, 20] rad/s-N^0.5-m^0.5; } r = map { in s: [0, 0.8]; out g: [2, 1]; } "
#define TEST_TC(more)   "torque_converter { capacity: k; torque_ratio: r; " more "axis: [1, 0, 0]; " TEST_CASE " }"
#define TEST_GEARBOX    "transmission { ratios: { 1: 4; 2: 2; R: -3; } axis: [1, 0, 0]; " TEST_CASE " }"

// A tire on a ground body, for the stages' tests (§4.9). `before` goes ahead of the bodies,
// `ground` in the body the tire rolls on, and `rest` after the assembly.
#define TEST_TIRE_SIZE  "pressure: 240 kPa; unloaded_radius: 450 mm; section_width: 300 mm; "
#define TEST_TIRE_BELT  "belt: { mass: 18 kg; inertia: diag(1.5, 3, 1.5) kg-m2; } "
#define TEST_TIRE_WALL  "sidewall: { stiffness: [| 1 2 3 N/m ; 4 5 6 N-m/rad |]; damping: [| 0 1 2 N-s/m ; 3 4 5 N-m-s/rad |]; } "
#define TEST_TIRE_TREAD "tread: { shear_stiffness: [6, 5] N/m3; } "
#define TEST_TIRE       TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL TEST_TIRE_TREAD
#define TEST_GROUND     "surface: { z: 0; mu: 0.8; }"
#define TEST_TIRE_RIG( before, ground, at, tire, rest )                                                                   \
    "system s { units: m, kg, s; axes: FLU;\n" before "bodies { r { mass: 1 kg; inertia: diag(1, 1, 1) kg-m2; cg: (0, 0, 0); " ground " } "  \
    "w { mass: 1 kg; inertia: diag(1, 1, 1) kg-m2; cg: (0, 0, 0.45); } }\nj: revolute, at: (0, 0, 0.45), axis: [0, 1, 0];\n"                  \
    "t: tire_ombd { at: " at "; " tire "}\nassembly { world <j> w <t> r; }\n" rest "\n}"

// The same with a basic tire (D251), whose slip numbers `more` may give.
#define TEST_BASIC       "unloaded_radius: 500 mm; section_width: 300 mm; mass: 2 kg; inertia: diag(1, 2, 1) kg-m2; rated_load: 10 kN; vertical: { stiffness: 2e5 N/m; damping: 1000 N-s/m; } "
#define TEST_BASIC_RIG( more, rest )                                                                                      \
    "system s { units: m, kg, s; axes: FLU;\nbodies { r { mass: 1 kg; inertia: diag(1, 1, 1) kg-m2; cg: (0, 0, 0); " TEST_GROUND " } "  \
    "w { mass: 6 kg; inertia: diag(1, 1, 1) kg-m2; cg: (0, 0.4, 0.45); } }\nj: revolute, at: (0, 0, 0.45), axis: [0, 1, 0];\n"        \
    "t: tire { at: (0, 0, 0.45); " more TEST_BASIC "}\nassembly { world <j> w <t> r; }\n" rest "\n}"
