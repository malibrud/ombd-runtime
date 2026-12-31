// catalog.cpp -- the vocabulary tables (Specification.md §4).

#include "catalog.h"
#include <string.h>

#define CATALOG_COUNT( table ) ( sizeof( table ) / sizeof( table[0] ) )

//////////////////////////////////////////////////////////////////////////////
// Elements and their properties
//////////////////////////////////////////////////////////////////////////////

static const PropertyInfo catalogTopLevelProperties[] =
{
    { "gravity", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_VECTOR, DIM_ACCELERATION, NULL },   // §4.11; once per model (D184), checked by the loader
};

static const PropertyInfo catalogSystemProperties[] =
{
    { "units", VALUE_UNIT, false, REQ_OPTIONAL, TYPE_NONE, DIM_NONE, NULL }, // §3.5
    { "axes",  VALUE_AXES, false, REQ_OPTIONAL, TYPE_NONE, DIM_NONE, NULL }, // §3.6; required, but checked last, by the assembly stage (D219)
};

static const PropertyInfo catalogSimulationProperties[] = // §4.11
{
    { "units",   VALUE_UNIT,       false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE, NULL },   // overrides the root system's, here only (D176)
    { "horizon", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_SCALAR, DIM_TIME, NULL },
};

static const PropertyInfo catalogOutputsProperties[] =    // §4.11, D82
{
    { "update", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_SCALAR, DIM_RATE_OR_PERIOD, NULL },
};

static const PropertyInfo catalogBodyProperties[] =      // §4.2
{
    { "mass",    VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_MASS,    NULL },
    { "cg",      VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH,  NULL },
    { "inertia", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_MATRIX, DIM_INERTIA, NULL },
    { "surface", VALUE_BLOCK,      false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,    NULL },   // the ground it carries (§4.10)
};

static const PropertyInfo catalogSurfaceProperties[] =   // §4.10, D91. `z` is also a map; one for `mu`, and `soil:`, aren't implemented yet
{
    { "z",  VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_LENGTH, NULL },
    { "mu", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_NONE,   NULL },
};

// §4.3: every joint property is placement, and all but a lock's are required.
static const PropertyInfo catalogLockProperties[] =      // D244: only its torque's point, so it may be left out
{
    { "at",   VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_POINT,  DIM_LENGTH, NULL },
};

static const PropertyInfo catalogRevoluteProperties[] =  // also prismatic and spline
{
    { "at",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH, NULL },
    { "axis", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,    NULL },
};

static const PropertyInfo catalogSphericalProperties[] =
{
    { "at",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH, NULL },
};

// `frame:`, or in its place three positional points c, a, b (D208, D209).
static const PropertyInfo catalogUniversalProperties[] =
{
    { "frame", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_FRAME, DIM_NONE, NULL },
};

// D96: `normal:` and `axis:` are perpendicular, checked as the IR is lowered.
static const PropertyInfo catalogPlanarProperties[] =
{
    { "at",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH, NULL },
    { "normal", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,    NULL },
    { "axis",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,    NULL },
};

static const DofInfo catalogPlanarDofs[]    = { { "u", false }, { "v", false }, { "angle", true } };
static const DofInfo catalogRevoluteDofs[]  = { { "angle", true  } };
static const DofInfo catalogPrismaticDofs[] = { { "disp",  false } };

static const PropertyInfo catalogTsdaProperties[] =      // §4.4
{
    { "rate",    VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_STIFFNESS, NULL },   // D158 is checked as the IR is lowered
    { "damping", VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_DAMPING,   NULL },   // or a map from speed to force (D245)
    { "free",    VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_LENGTH,    NULL },   // required exactly when `rate` is given (D158)
    { "force",   VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_MAP,    DIM_FORCE,     NULL },   // over the length, in place of `rate` and `free` (D243)
    { "p1",      VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH,    NULL },
    { "p2",      VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH,    NULL },
};

// §4.4, D62, D64. For a spatial vector, the dimension listed is its linear half's.
static const PropertyInfo catalogBushingProperties[] =
{
    { "stiffness", VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SPATIAL, DIM_STIFFNESS, NULL },   // D165 is checked as the IR is lowered
    { "damping",   VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SPATIAL, DIM_DAMPING,   NULL },
    { "frame",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_FRAME,   DIM_NONE,      NULL },
};

// D242. No law, so it can't be a shared definition (D152).
static const PropertyInfo catalogLoadProperties[] =
{
    { "at", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT, DIM_LENGTH, NULL },
};

static const PropertyInfo catalogBrakeProperties[] =     // D60, D76, D228
{
    { "capacity", VALUE_EXPRESSION, true, REQ_REQUIRED, TYPE_SCALAR, DIM_TORQUE, NULL },   // positive, checked as the IR is lowered
};

// §4.9: the basic tire (D251, D256). Every property but `at:` is law, so tires share definitions (D92, D98).
static const PropertyInfo catalogTireProperties[] =
{
    { "unloaded_radius",    VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_LENGTH,  NULL },
    { "section_width",      VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_LENGTH,  NULL },
    { "mass",               VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_MASS,    NULL },
    { "inertia",            VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_MATRIX, DIM_INERTIA, NULL },   // y along the spin axis (D154)
    { "rated_load",         VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_FORCE,   NULL },
    { "vertical",           VALUE_BLOCK,      true,  REQ_REQUIRED, TYPE_NONE,   DIM_NONE,    NULL },
    { "longitudinal",       VALUE_BLOCK,      true,  REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,    NULL },   // absent lines are D253's, D255's and D261's
    { "lateral",            VALUE_BLOCK,      true,  REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,    NULL },
    { "test_mu",            VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_NONE,    NULL },   // D257; absent is 1
    { "rolling_resistance", VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_NONE,    NULL },   // D259; absent is 0.01
    { "at",                 VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH,  NULL },   // D97
};

static const PropertyInfo catalogVerticalProperties[] =
{
    { "stiffness", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_STIFFNESS, NULL },
    { "damping",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_DAMPING,   NULL },
};

// D256. Each is a pair, at half the rated load and at the rated load. The first five are in both blocks.
static const PropertyInfo catalogSlipProperties[] =
{
    { "stiffness",    VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_NONE,   NULL },
    { "peak",         VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_NONE,   NULL },
    { "sliding",      VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_NONE,   NULL },
    { "peak_slip",    VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_NONE,   NULL },
    { "sliding_slip", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_NONE,   NULL },
    { "trail",        VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_LENGTH, NULL },
    { "trail_slip",   VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_LIST, DIM_NONE,   NULL },
};
#define CATALOG_LONGITUDINAL_COUNT 5

// §4.9: OMBD's detailed tire (D86, D250). The same holds of its properties.
static const PropertyInfo catalogTireOmbdProperties[] =
{
    { "pressure",        VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_PRESSURE, NULL },   // D88
    { "unloaded_radius", VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_LENGTH,   NULL },
    { "section_width",   VALUE_EXPRESSION, true,  REQ_REQUIRED, TYPE_SCALAR, DIM_LENGTH,   NULL },
    { "belt",            VALUE_BLOCK,      true,  REQ_REQUIRED, TYPE_NONE,   DIM_NONE,     NULL },
    { "sidewall",        VALUE_BLOCK,      true,  REQ_REQUIRED, TYPE_NONE,   DIM_NONE,     NULL },
    { "tread",           VALUE_BLOCK,      true,  REQ_REQUIRED, TYPE_NONE,   DIM_NONE,     NULL },
    { "profile",         VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_MAP,    DIM_LENGTH,   NULL },   // D111; absent is a half-circle (D237)
    { "insert",          VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_MAP,    DIM_FORCE,    NULL },   // D247; a run-flat ring
    { "at",              VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_POINT,  DIM_LENGTH,   NULL },   // D97
};

static const PropertyInfo catalogBeltProperties[] =      // D86, D154
{
    { "mass",    VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_MASS,    NULL },
    { "inertia", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_MATRIX, DIM_INERTIA, NULL },
};

static const PropertyInfo catalogSidewallProperties[] =  // D86, D97
{
    { "stiffness", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SPATIAL, DIM_STIFFNESS, NULL },
    { "damping",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SPATIAL, DIM_DAMPING,   NULL },
};

static const PropertyInfo catalogTreadProperties[] =     // D113, D239
{
    { "shear_stiffness", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_LIST,   DIM_SHEAR_STIFFNESS, NULL },   // [long, lat]
    { "mu_scale",        VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_SCALAR, DIM_NONE,            NULL },   // on pavement only; absent is 1
};

// §4.5. A component's properties are none of them law or placement, so none
// can be a shared definition (D152).
static const PropertyInfo catalogEngineProperties[] =    // D57, D160, D223
{
    { "torque",  VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_MAP,    DIM_TORQUE,  NULL },   // over throttle and speed, in either order
    { "inertia", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_INERTIA, NULL },   // the rotor's, about `axis`
    { "axis",    VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,     NULL },
    { "case",    VALUE_BODY,       false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,    NULL },
};

static const PropertyInfo catalogConverterProperties[] =      // D58, D223, D227
{
    { "capacity",       VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_MAP,    DIM_CAPACITY_FACTOR, NULL },   // over turbine over pump speed
    { "torque_ratio",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_MAP,    DIM_NONE,            NULL },   // over the same
    { "coast_capacity", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_MAP,    DIM_CAPACITY_FACTOR, NULL },   // over pump over turbine speed; absent is `capacity`
    { "lockup",         VALUE_BLOCK,      false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,            NULL },   // a clutch between pump and turbine (D74)
    { "axis",           VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,             NULL },
    { "case",           VALUE_BODY,       false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,            NULL },
};

static const PropertyInfo catalogTransmissionProperties[] =   // D59, D223, D232
{
    { "ratios",   VALUE_RATIOS,     false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,   NULL },
    { "capacity", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_SCALAR, DIM_TORQUE, NULL },   // at the input; required to change gear (D232)
    { "axis",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,    NULL },
    { "case",     VALUE_BODY,       false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,   NULL },
};

static const PropertyInfo catalogDifferentialProperties[] =   // D51, D53, D161, D223, D225
{
    { "ratio",       VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_NONE,   NULL },   // input over carrier
    { "bias",        VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_SCALAR, DIM_TORQUE, "open" }, // absent is `open`
    { "axis",        VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,    NULL },   // the input's
    { "output_axis", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_VECTOR, DIM_ANY,    NULL },   // left's and right's
    { "case",        VALUE_BODY,       false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,   NULL },
};

static const PropertyInfo catalogClutchProperties[] =         // D74, D75, D229
{
    { "capacity", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_TORQUE, NULL },   // positive, checked as the IR is lowered
};

static const PortInfo catalogEnginePorts[] =
{
    { "crank",    NULL,    PORT_ROTATIONAL, DIM_NONE, "axis", NULL, 0 },
    { "case",     "block", PORT_BODY,       DIM_NONE, NULL, NULL, 0 },
    { "throttle", NULL,    PORT_SIGNAL,     DIM_NONE, NULL, NULL, 0 },
};

static const PortInfo catalogConverterPorts[] =
{
    { "pump",    NULL, PORT_ROTATIONAL, DIM_NONE, "axis", NULL, 0 },
    { "turbine", NULL, PORT_ROTATIONAL, DIM_NONE, "axis", NULL, 0 },
    { "case",    NULL, PORT_BODY,       DIM_NONE, NULL, NULL, 0 },
    { "lockup",  NULL, PORT_COMMAND,    DIM_NONE, NULL, "lockup", 0 },
};

static const PortInfo catalogTransmissionPorts[] =
{
    { "input",  NULL, PORT_ROTATIONAL, DIM_NONE, "axis", NULL, 0 },
    { "output", NULL, PORT_ROTATIONAL, DIM_NONE, "axis", NULL, 0 },
    { "case",   NULL, PORT_BODY,       DIM_NONE, NULL, NULL, 0 },
    { "gear",   NULL, PORT_GEAR,       DIM_NONE, NULL, NULL, 0 },
};

static const PortInfo catalogDifferentialPorts[] =
{
    { "input",  NULL, PORT_ROTATIONAL, DIM_NONE, "axis", NULL, 0 },
    { "left",   NULL, PORT_ROTATIONAL, DIM_NONE, "output_axis", NULL, 0 },
    { "right",  NULL, PORT_ROTATIONAL, DIM_NONE, "output_axis", NULL, 0 },
    { "case",   NULL, PORT_BODY,       DIM_NONE, NULL, NULL, 0 },
};

static const PortInfo catalogClutchPorts[] =            // no case, and no axis of its own (D74, D229)
{
    { "a",   NULL, PORT_ROTATIONAL, DIM_NONE, NULL, NULL, 0 },
    { "b",   NULL, PORT_ROTATIONAL, DIM_NONE, NULL, NULL, 0 },
    { "cmd", NULL, PORT_COMMAND,    DIM_NONE, NULL, NULL, 0 },
};

// D118, D240. Forces and moments are on the tire, in its contact frame. The last four are the detailed
// tire's alone: the basic one has no patch (D263).
static const PortInfo catalogTirePorts[] =
{
    { "Fx",             NULL, PORT_READING, DIM_FORCE,  NULL, NULL, 0 },
    { "Fy",             NULL, PORT_READING, DIM_FORCE,  NULL, NULL, 0 },
    { "Fz",             NULL, PORT_READING, DIM_FORCE,  NULL, NULL, 0 },
    { "Mx",             NULL, PORT_READING, DIM_TORQUE, NULL, NULL, 0 },
    { "My",             NULL, PORT_READING, DIM_TORQUE, NULL, NULL, 0 },
    { "Mz",             NULL, PORT_READING, DIM_TORQUE, NULL, NULL, 0 },
    { "slip_ratio",     NULL, PORT_READING, DIM_NONE,   NULL, NULL, 0 },
    { "slip_angle",     NULL, PORT_READING, DIM_ANGLE,  NULL, NULL, 0 },
    { "camber",         NULL, PORT_READING, DIM_ANGLE,  NULL, NULL, 0 },
    { "deflection",     NULL, PORT_READING, DIM_LENGTH, NULL, NULL, 0 },
    { "loaded_radius",  NULL, PORT_READING, DIM_LENGTH, NULL, NULL, 0 },
    { "rolling_radius", NULL, PORT_READING, DIM_LENGTH, NULL, NULL, 0 },
    { "contact",        NULL, PORT_FRAME,   DIM_NONE,   NULL, NULL, 0 },
    { "patch_length",   NULL, PORT_READING, DIM_LENGTH, NULL, NULL, 0 },
    { "slide_fraction", NULL, PORT_READING, DIM_NONE,   NULL, NULL, 0 },
    { "patch_width",    NULL, PORT_READING, DIM_LENGTH, NULL, NULL, 0 },
    { "patch_area",     NULL, PORT_READING, DIM_AREA,   NULL, NULL, 0 },
};

static const PortInfo catalogLoadPorts[] =               // D242
{
    { "force",  NULL, PORT_VECTOR, DIM_FORCE,  NULL, NULL, 0 },
    { "torque", NULL, PORT_VECTOR, DIM_TORQUE, NULL, NULL, 0 },
};

static const PortInfo catalogJointLoads[] =              // D241
{
    { "force",  NULL, PORT_LOAD, DIM_FORCE,  NULL, NULL, 0 },
    { "torque", NULL, PORT_LOAD, DIM_TORQUE, NULL, NULL, 0 },
};

static const PortInfo catalogBrakePorts[] =
{
    { "cmd", NULL, PORT_COMMAND,    DIM_NONE, NULL, NULL, 0 },
};

// §4.7. `continuous` is a label everywhere, so that an fsm that states it is told why not (D77).
static const PropertyInfo catalogFsmProperties[] =            // D77, D78
{
    { "update",  VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_RATE_OR_PERIOD, "continuous" },
    { "initial", VALUE_STATE,      false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,           NULL },
};

static const PropertyInfo catalogShiftLogicProperties[] =     // D68, D81, D233
{
    { "speed",  VALUE_BASIS,      false, REQ_REQUIRED, TYPE_NONE,   DIM_NONE,           NULL },
    { "up",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_LIST,   DIM_ANY,            NULL },   // in the `speed` basis
    { "down",   VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_LIST,   DIM_ANY,            NULL },
    { "update", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_RATE_OR_PERIOD, "continuous" },
};

static const PropertyInfo catalogPidProperties[] =            // D67, D70, D79, D235, D236
{
    { "input",  VALUE_BASIS,      false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,           NULL },   // default dimensionless
    { "output", VALUE_BASIS,      false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,           NULL },
    { "kp",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_NONE,           NULL },   // output per input
    { "ki",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_NONE,           NULL },   // the same, per second
    { "kd",     VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_NONE,           NULL },   // the same, times seconds
    { "limits", VALUE_RANGE,      false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,           NULL },   // default none
    { "update", VALUE_EXPRESSION, false, REQ_REQUIRED, TYPE_SCALAR, DIM_RATE_OR_PERIOD, "continuous" },
};

// §4.6. A map's law is its axis lines, `in` and `out` (§2.4), which are no
// properties, and these two labels. A per-axis `edges:` takes the same labels.
static const PropertyInfo catalogMapProperties[] =
{
    { "interp", VALUE_LABEL, true, REQ_OPTIONAL, TYPE_NONE, DIM_NONE, "linear cubic step" },               // default linear
    { "edges",  VALUE_LABEL, true, REQ_OPTIONAL, TYPE_NONE, DIM_NONE, "clamp extrapolate periodic error" }, // default clamp
};

static_assert( CATALOG_COUNT( catalogTopLevelProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogSystemProperties )   <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogBodyProperties )     <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogSimulationProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogOutputsProperties )  <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogLockProperties )     <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogRevoluteProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogSphericalProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogUniversalProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogTsdaProperties )     <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogBushingProperties )  <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogEngineProperties )   <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogConverterProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogTransmissionProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogDifferentialProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogPlanarProperties )   <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogTireProperties )     <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogTireOmbdProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogLoadProperties )     <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogBrakeProperties )    <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogClutchProperties )   <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogMapProperties )      <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogFsmProperties )      <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogShiftLogicProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogPidProperties )      <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );

#define CATALOG_NOT_A_CONNECTOR 0, { ENDPOINT_NONE, ENDPOINT_NONE }, NULL, 0, 0, NULL, NULL, 0
#define CATALOG_BODY_TO_BODY    2, { ENDPOINT_BODY, ENDPOINT_BODY }
#define CATALOG_SPIN_TO_SPIN    2, { ENDPOINT_ROTATIONAL, ENDPOINT_ROTATIONAL }

extern const ElementInfo Catalog_topLevel = { "the top level", catalogTopLevelProperties, CATALOG_COUNT( catalogTopLevelProperties ), CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_system   = { "a system",      catalogSystemProperties,   CATALOG_COUNT( catalogSystemProperties ),   CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_body     = { "a body",        catalogBodyProperties,     CATALOG_COUNT( catalogBodyProperties ),     CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_surface  = { "a surface",     catalogSurfaceProperties,  CATALOG_COUNT( catalogSurfaceProperties ),  CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_simulation = { "the simulation", catalogSimulationProperties, CATALOG_COUNT( catalogSimulationProperties ), CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_outputs  = { "outputs",       catalogOutputsProperties,  CATALOG_COUNT( catalogOutputsProperties ),  CATALOG_NOT_A_CONNECTOR };

// `lock` requires no property, so it can also be written directly in a slot (§4.3, D170).
// `spline` aliases `prismatic` (D48). No DOF of `spherical` or `universal` is
// addressable (Appendix B). `distance` has no properties at all, only its two
// positional points, so it has no block form (D152).
static const ElementInfo catalogLock      = { "lock",      catalogLockProperties,      CATALOG_COUNT( catalogLockProperties ),      CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogRevolute  = { "revolute",  catalogRevoluteProperties,  CATALOG_COUNT( catalogRevoluteProperties ),  CATALOG_BODY_TO_BODY, catalogRevoluteDofs,  1, 0, NULL, NULL, 0 };
static const ElementInfo catalogPrismatic = { "prismatic", catalogRevoluteProperties,  CATALOG_COUNT( catalogRevoluteProperties ),  CATALOG_BODY_TO_BODY, catalogPrismaticDofs, 1, 0, NULL, NULL, 0 };
static const ElementInfo catalogSpline    = { "spline",    catalogRevoluteProperties,  CATALOG_COUNT( catalogRevoluteProperties ),  CATALOG_BODY_TO_BODY, catalogPrismaticDofs, 1, 0, NULL, NULL, 0 };
static const ElementInfo catalogSpherical = { "spherical", catalogSphericalProperties, CATALOG_COUNT( catalogSphericalProperties ), CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogUniversal = { "universal", catalogUniversalProperties, CATALOG_COUNT( catalogUniversalProperties ), CATALOG_BODY_TO_BODY, NULL, 0, 3, "frame", NULL, 0 };
static const ElementInfo catalogDistance  = { "distance",  NULL,                       0,                                           CATALOG_BODY_TO_BODY, NULL, 0, 2, NULL, NULL, 0 };   // only positional points, p and q
static const ElementInfo catalogPlanar    = { "planar",    catalogPlanarProperties,    CATALOG_COUNT( catalogPlanarProperties ),    CATALOG_BODY_TO_BODY, catalogPlanarDofs, 3, 0, NULL, NULL, 0 };
static const ElementInfo catalogTsda      = { "TSDA",      catalogTsdaProperties,      CATALOG_COUNT( catalogTsdaProperties ),      CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogBushing   = { "bushing",   catalogBushingProperties,   CATALOG_COUNT( catalogBushingProperties ),   CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogLoad      = { "load",      catalogLoadProperties,      CATALOG_COUNT( catalogLoadProperties ),      CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, catalogLoadPorts, CATALOG_COUNT( catalogLoadPorts ) };
static const ElementInfo catalogBrake     = { "brake",     catalogBrakeProperties,     CATALOG_COUNT( catalogBrakeProperties ),     CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, catalogBrakePorts, CATALOG_COUNT( catalogBrakePorts ) };   // wheel, then carrier

// §4.9: from the wheel to the body that carries the ground (D17).
extern const ElementInfo Catalog_tire     = { "tire",      catalogTireProperties,      CATALOG_COUNT( catalogTireProperties ),      CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, catalogTirePorts, CATALOG_COUNT( catalogTirePorts ) - 4 };
extern const ElementInfo Catalog_tireOmbd = { "tire_ombd", catalogTireOmbdProperties,  CATALOG_COUNT( catalogTireOmbdProperties ),  CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, catalogTirePorts, CATALOG_COUNT( catalogTirePorts ) };
static const ElementInfo catalogVertical  = { "'vertical'",     catalogVerticalProperties, CATALOG_COUNT( catalogVerticalProperties ), CATALOG_NOT_A_CONNECTOR };
static const ElementInfo catalogLongitudinal = { "'longitudinal'", catalogSlipProperties, CATALOG_LONGITUDINAL_COUNT,             CATALOG_NOT_A_CONNECTOR };
static const ElementInfo catalogLateral   = { "'lateral'",      catalogSlipProperties,     CATALOG_COUNT( catalogSlipProperties ),     CATALOG_NOT_A_CONNECTOR };
static const ElementInfo catalogBelt      = { "a belt",    catalogBeltProperties,      CATALOG_COUNT( catalogBeltProperties ),      CATALOG_NOT_A_CONNECTOR };
static const ElementInfo catalogSidewall  = { "a sidewall", catalogSidewallProperties, CATALOG_COUNT( catalogSidewallProperties ),  CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_tread    = { "a tread",   catalogTreadProperties,     CATALOG_COUNT( catalogTreadProperties ),     CATALOG_NOT_A_CONNECTOR };

// §4.5. Both connectors have no properties, so they're written directly in a slot (D170).
static const ElementInfo catalogShaft        = { "shaft",        NULL, 0, CATALOG_SPIN_TO_SPIN, NULL, 0, 0, NULL, NULL, 0 };   // D65
static const ElementInfo catalogFixed        = { "fixed",        NULL, 0, CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };   // D50
static const ElementInfo catalogEngine       = { "engine",       catalogEngineProperties,       CATALOG_COUNT( catalogEngineProperties ),
                                                 0, { ENDPOINT_NONE, ENDPOINT_NONE }, NULL, 0, 0, NULL, catalogEnginePorts, CATALOG_COUNT( catalogEnginePorts ) };
static const ElementInfo catalogConverter    = { "torque_converter", catalogConverterProperties, CATALOG_COUNT( catalogConverterProperties ),
                                                 0, { ENDPOINT_NONE, ENDPOINT_NONE }, NULL, 0, 0, NULL, catalogConverterPorts, CATALOG_COUNT( catalogConverterPorts ) };
static const ElementInfo catalogTransmission = { "transmission", catalogTransmissionProperties, CATALOG_COUNT( catalogTransmissionProperties ),
                                                 0, { ENDPOINT_NONE, ENDPOINT_NONE }, NULL, 0, 0, NULL, catalogTransmissionPorts, CATALOG_COUNT( catalogTransmissionPorts ) };
static const ElementInfo catalogDifferential = { "differential", catalogDifferentialProperties, CATALOG_COUNT( catalogDifferentialProperties ),
                                                 0, { ENDPOINT_NONE, ENDPOINT_NONE }, NULL, 0, 0, NULL, catalogDifferentialPorts, CATALOG_COUNT( catalogDifferentialPorts ) };
extern const ElementInfo Catalog_clutch      = { "clutch",       catalogClutchProperties,       CATALOG_COUNT( catalogClutchProperties ),
                                                 0, { ENDPOINT_NONE, ENDPOINT_NONE }, NULL, 0, 0, NULL, catalogClutchPorts, CATALOG_COUNT( catalogClutchPorts ) };

// The one property of a value (§3.8, D73). It has the value's own type and dimension.
extern const PropertyInfo Catalog_valueDefault = { "default", VALUE_EXPRESSION, false, REQ_OPTIONAL, TYPE_SCALAR, DIM_ANY, NULL };

// §4.7. The loader gives each controller a copy with its own ports.
extern const ElementInfo Catalog_fsm        = { "fsm",         catalogFsmProperties,        CATALOG_COUNT( catalogFsmProperties ),        CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_shiftLogic = { "shift_logic", catalogShiftLogicProperties, CATALOG_COUNT( catalogShiftLogicProperties ), CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_pid        = { "pid",         catalogPidProperties,        CATALOG_COUNT( catalogPidProperties ),        CATALOG_NOT_A_CONNECTOR };

// A map is no connector. It is defined with `=`, or written inline as a property value.
extern const ElementInfo Catalog_map = { "map", catalogMapProperties, CATALOG_COUNT( catalogMapProperties ), CATALOG_NOT_A_CONNECTOR };

extern const ElementInfo *const Catalog_types[] =
{
    &catalogLock,
    &catalogRevolute,
    &catalogPrismatic,
    &catalogSpline,
    &catalogSpherical,
    &catalogUniversal,
    &catalogDistance,
    &catalogPlanar,
    &catalogTsda,
    &catalogBushing,
    &catalogLoad,
    &catalogBrake,
    &Catalog_tire,
    &Catalog_tireOmbd,
    &catalogShaft,
    &catalogFixed,
    &catalogEngine,
    &catalogConverter,
    &catalogTransmission,
    &catalogDifferential,
    &Catalog_clutch,
    &Catalog_fsm,
    &Catalog_shiftLogic,
    &Catalog_pid,
    &Catalog_map,
};
extern const uint32_t Catalog_typeCount = CATALOG_COUNT( Catalog_types );

static const BlockInfo catalogBlocks[] =
{
    { "lockup",   &Catalog_clutch,  "{ capacity: 400 N-m; }",                                  "§4.5, D74" },
    { "belt",     &catalogBelt,     "{ mass: 18 kg; inertia: diag(1.7, 3.4, 1.7) kg-m2; }",    "§4.9, D86" },
    { "sidewall", &catalogSidewall, "{ stiffness: [| 9e5, 7e5, 9e5 N/m ; 2e4, 5e4, 2e4 N-m/rad |]; "
                                    "damping: [| 900, 700, 900 N-s/m ; 40, 40, 40 N-m-s/rad |]; }", "§4.9, D86" },
    { "tread",    &Catalog_tread,   "{ shear_stiffness: [4e8, 3e8] N/m3; }",                   "§4.9, D113" },
    { "vertical", &catalogVertical, "{ stiffness: 2.1e5 N/m; damping: 2000 N-s/m; }",          "§4.9, D256" },
    { "longitudinal", &catalogLongitudinal, "{ stiffness: [13, 10]; peak: [1.2, 1.0]; }",      "§4.9, D256" },
    { "lateral",  &catalogLateral,  "{ stiffness: [8.4, 7.0]; peak: [1.05, 1.0]; }",           "§4.9, D256" },
    { "surface",  &Catalog_surface, "{ z: 0 m; mu: 0.85; }",                                   "§4.10, D91" },
};

//////////////////////////////////////////////////////////////////////////////
// Built-in names (§4.1, D144)
//////////////////////////////////////////////////////////////////////////////

extern const BuiltinValue Catalog_builtinValues[] =
{
    { "world", TYPE_NONE,   DIM_NONE },
    { "time",  TYPE_SCALAR, DIM_TIME },
    { "pi",    TYPE_SCALAR, DIM_NONE },
};
extern const uint32_t Catalog_builtinValueCount = CATALOG_COUNT( Catalog_builtinValues );

extern const char *const Catalog_builtinFunctions[] =
{
    "avg", "mid", "diag", "frame",
    "sin", "cos", "tan", "asin", "acos", "atan2", "sqrt", "exp", "log", "abs", "min", "max",
};
extern const uint32_t Catalog_builtinFunctionCount = CATALOG_COUNT( Catalog_builtinFunctions );

//////////////////////////////////////////////////////////////////////////////
// Sections (§3.2)
//////////////////////////////////////////////////////////////////////////////

static const char *const catalogSystemSections[] =
{
    "points", "frames", "bodies", "forces", "tires", "joints",
    "components", "maps", "controls", "signals", "drivers", "assembly",
};

static const char *const catalogBodySections[] = { "points", "frames" };

static const char *const catalogSimulationSections[] = { "controls", "signals", "drivers", "outputs" };   // §3.2, D36, D82

//////////////////////////////////////////////////////////////////////////////
// Lookups
//////////////////////////////////////////////////////////////////////////////

static bool catalogIsName( const char *word, const char *name, uint32_t length )
{
    return strlen( word ) == length && memcmp( word, name, length ) == 0;
}

const PropertyInfo *ElementInfo_findProperty( const ElementInfo *element, const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < element->propertyCount ; i++ )
    {
        if ( catalogIsName( element->properties[i].name, name, length ) ) return &element->properties[i];
    }
    return NULL;
}

const PortInfo *ElementInfo_findPort( const ElementInfo *element, const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < element->portCount ; i++ )
    {
        const PortInfo *port = &element->ports[i];
        if ( catalogIsName( port->name, name, length ) ) return port;
        if ( port->alias != NULL && catalogIsName( port->alias, name, length ) ) return port;
    }
    return NULL;
}

const PortInfo *ElementInfo_findLoad( const ElementInfo *element, const char *name, uint32_t length )
{
    static const ElementInfo *const joints[] = { &catalogLock, &catalogRevolute, &catalogPrismatic, &catalogSpline, &catalogSpherical,
                                                 &catalogUniversal, &catalogDistance, &catalogPlanar };
    bool isJoint = false;
    for ( uint32_t i = 0 ; i < CATALOG_COUNT( joints ) ; i++ ) isJoint = isJoint || element == joints[i];
    for ( uint32_t i = 0 ; i < CATALOG_COUNT( catalogJointLoads ) && isJoint ; i++ )
    {
        if ( catalogIsName( catalogJointLoads[i].name, name, length ) ) return &catalogJointLoads[i];
    }
    return NULL;
}

const BlockInfo *PropertyInfo_block( const PropertyInfo *property )
{
    if ( property->space != VALUE_BLOCK ) return NULL;
    uint32_t i = 0;
    while ( strcmp( catalogBlocks[i].property, property->name ) != 0 ) i++;
    return &catalogBlocks[i];
}

bool PropertyInfo_hasLabel( const PropertyInfo *property, const char *name, uint32_t length )
{
    if ( property->labels == NULL ) return false;
    for ( const char *at = property->labels ; *at != '\0' ; )
    {
        const char *end = strchr( at, ' ' );
        if ( end == NULL ) end = at + strlen( at );
        if ( (uint32_t)( end - at ) == length && memcmp( at, name, length ) == 0 ) return true;
        at = *end == ' ' ? end + 1 : end;
    }
    return false;
}

bool PortInfo_isInput( const PortInfo *port )
{
    return port->kind == PORT_SIGNAL || port->kind == PORT_GEAR || port->kind == PORT_COMMAND || port->kind == PORT_BOOL
        || port->kind == PORT_VECTOR;
}

const DofInfo *ElementInfo_findDof( const ElementInfo *element, const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < element->dofCount ; i++ )
    {
        if ( catalogIsName( element->dofs[i].name, name, length ) ) return &element->dofs[i];
    }
    return NULL;
}

bool ElementInfo_hasLaw( const ElementInfo *element )
{
    for ( uint32_t i = 0 ; i < element->propertyCount ; i++ )
    {
        if ( element->properties[i].law ) return true;
    }
    return false;
}

bool ElementInfo_isFsm( const ElementInfo *element )
{
    return element->properties == catalogFsmProperties;
}

bool ElementInfo_isShiftLogic( const ElementInfo *element )
{
    return element->properties == catalogShiftLogicProperties;
}

bool ElementInfo_isPid( const ElementInfo *element )
{
    return element->properties == catalogPidProperties;
}

bool ElementInfo_isController( const ElementInfo *element )
{
    return ElementInfo_isFsm( element ) || ElementInfo_isShiftLogic( element ) || ElementInfo_isPid( element );
}

const BuiltinValue *Catalog_findBuiltinValue( const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < Catalog_builtinValueCount ; i++ )
    {
        if ( catalogIsName( Catalog_builtinValues[i].name, name, length ) ) return &Catalog_builtinValues[i];
    }
    return NULL;
}

Dimension ExpectedDimension_value( ExpectedDimension expected )
{
    switch ( expected )
    {
    case DIM_LENGTH:       return Dimension_make( 1, 0,  0, 0 );
    case DIM_MASS:         return Dimension_make( 0, 1,  0, 0 );
    case DIM_TIME:         return Dimension_make( 0, 0,  1, 0 );
    case DIM_ACCELERATION: return Dimension_make( 1, 0, -2, 0 );
    case DIM_INERTIA:      return Dimension_make( 2, 1,  0, 0 );
    case DIM_STIFFNESS:    return Dimension_make( 0, 1, -2, 0 );
    case DIM_DAMPING:      return Dimension_make( 0, 1, -1, 0 );
    case DIM_TORQUE:       return Dimension_make( 2, 1, -2, 0 );
    case DIM_FORCE:           return Dimension_make(  1, 1, -2, 0 );
    case DIM_AREA:            return Dimension_make(  2, 0,  0, 0 );
    case DIM_ANGLE:           return Dimension_make(  0, 0,  0, 1 );
    case DIM_PRESSURE:        return Dimension_make( -1, 1, -2, 0 );
    case DIM_SHEAR_STIFFNESS: return Dimension_make( -2, 1, -2, 0 );
    case DIM_ANGULAR_SPEED: return Dimension_make( 0, 0, -1, 1 );
    case DIM_CAPACITY_FACTOR:                                    // time cancels: angle/time over (mass·length²/time²)^½
    {
        Dimension factor = Dimension_make( -1, 0, 0, 1 );
        factor.power[ BASE_MASS ] = { -1, 2 };
        return factor;
    }
    default:               return Dimension_none();
    }
}

Dimension ExpectedDimension_rotational( ExpectedDimension expected )
{
    Dimension linear = ExpectedDimension_value( expected );
    Dimension lever  = Dimension_make( 2, 0, 0, -1 );            // length²/angle
    return Dimension_multiply( &linear, &lever );
}

const char *ValueType_name( ValueType type )
{
    static const char *const names[] =
    {
        "none", "scalar", "point", "vector", "orientation", "matrix", "frame", "spatial", "list", "grid", "string", "map",
        "bool", "gear",
    };
    static_assert( CATALOG_COUNT( names ) == TYPE_COUNT, "names must have one entry per ValueType" );

    if ( type < 0 || type >= TYPE_COUNT ) return "?";
    return names[ type ];
}

bool Catalog_isSystemSection( const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < CATALOG_COUNT( catalogSystemSections ) ; i++ )
    {
        if ( catalogIsName( catalogSystemSections[i], name, length ) ) return true;
    }
    return false;
}

bool Catalog_isBodySection( const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < CATALOG_COUNT( catalogBodySections ) ; i++ )
    {
        if ( catalogIsName( catalogBodySections[i], name, length ) ) return true;
    }
    return false;
}

bool Catalog_isSimulationSection( const char *name, uint32_t length )
{
    for ( uint32_t i = 0 ; i < CATALOG_COUNT( catalogSimulationSections ) ; i++ )
    {
        if ( catalogIsName( catalogSimulationSections[i], name, length ) ) return true;
    }
    return false;
}
