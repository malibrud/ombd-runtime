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
// TEST_TORQUE_MAP defines `q`, the map that TEST_ENGINE names. No line ends.
#define TEST_CASE       "case: { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; }"
#define TEST_TORQUE_MAP "q = map { in t: [0, 1]; in w: [0, 100] rad/s; out T: [[0, -1 ; 10, 0]] N-m; } "
#define TEST_ENGINE     "engine { torque: q; inertia: 0.1 kg-m2; axis: [1, 0, 0]; " TEST_CASE " }"
#define TEST_DIFF       "differential { ratio: 4; bias: open; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }"
#define TEST_GEARBOX    "transmission { ratios: { 1: 4; 2: 2; R: -3; } axis: [1, 0, 0]; " TEST_CASE " }"
