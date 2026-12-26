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
};

// §4.3: every joint property is placement, and every listed one is required.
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

static const DofInfo catalogRevoluteDofs[]  = { { "angle", true  } };
static const DofInfo catalogPrismaticDofs[] = { { "disp",  false } };

static const PropertyInfo catalogTsdaProperties[] =      // §4.4
{
    { "rate",    VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_STIFFNESS, NULL },   // D158 is checked as the IR is lowered
    { "damping", VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_DAMPING,   NULL },
    { "free",    VALUE_EXPRESSION, true,  REQ_OPTIONAL, TYPE_SCALAR, DIM_LENGTH,    NULL },   // required exactly when `rate` is given (D158)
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

static const PropertyInfo catalogBrakeProperties[] =     // D60, D76, D228
{
    { "capacity", VALUE_EXPRESSION, true, REQ_REQUIRED, TYPE_SCALAR, DIM_TORQUE, NULL },   // positive, checked as the IR is lowered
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
    { "lockup",         VALUE_CLUTCH,     false, REQ_OPTIONAL, TYPE_NONE,   DIM_NONE,            NULL },   // a clutch between pump and turbine (D74)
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
static_assert( CATALOG_COUNT( catalogRevoluteProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogSphericalProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogUniversalProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogTsdaProperties )     <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogBushingProperties )  <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogEngineProperties )   <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogConverterProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogTransmissionProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
static_assert( CATALOG_COUNT( catalogDifferentialProperties ) <= CATALOG_MAX_PROPERTIES, "raise CATALOG_MAX_PROPERTIES" );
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
extern const ElementInfo Catalog_simulation = { "the simulation", catalogSimulationProperties, CATALOG_COUNT( catalogSimulationProperties ), CATALOG_NOT_A_CONNECTOR };
extern const ElementInfo Catalog_outputs  = { "outputs",       catalogOutputsProperties,  CATALOG_COUNT( catalogOutputsProperties ),  CATALOG_NOT_A_CONNECTOR };

// `lock` has no properties, so it can also be written directly in a slot (§4.3, D170).
// `spline` aliases `prismatic` (D48). No DOF of `spherical` or `universal` is
// addressable (Appendix B). `distance` has no properties at all, only its two
// positional points, so it has no block form (D152).
static const ElementInfo catalogLock      = { "lock",      NULL,                       0,                                           CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogRevolute  = { "revolute",  catalogRevoluteProperties,  CATALOG_COUNT( catalogRevoluteProperties ),  CATALOG_BODY_TO_BODY, catalogRevoluteDofs,  1, 0, NULL, NULL, 0 };
static const ElementInfo catalogPrismatic = { "prismatic", catalogRevoluteProperties,  CATALOG_COUNT( catalogRevoluteProperties ),  CATALOG_BODY_TO_BODY, catalogPrismaticDofs, 1, 0, NULL, NULL, 0 };
static const ElementInfo catalogSpline    = { "spline",    catalogRevoluteProperties,  CATALOG_COUNT( catalogRevoluteProperties ),  CATALOG_BODY_TO_BODY, catalogPrismaticDofs, 1, 0, NULL, NULL, 0 };
static const ElementInfo catalogSpherical = { "spherical", catalogSphericalProperties, CATALOG_COUNT( catalogSphericalProperties ), CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogUniversal = { "universal", catalogUniversalProperties, CATALOG_COUNT( catalogUniversalProperties ), CATALOG_BODY_TO_BODY, NULL, 0, 3, "frame", NULL, 0 };
static const ElementInfo catalogDistance  = { "distance",  NULL,                       0,                                           CATALOG_BODY_TO_BODY, NULL, 0, 2, NULL, NULL, 0 };   // only positional points, p and q
static const ElementInfo catalogTsda      = { "TSDA",      catalogTsdaProperties,      CATALOG_COUNT( catalogTsdaProperties ),      CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogBushing   = { "bushing",   catalogBushingProperties,   CATALOG_COUNT( catalogBushingProperties ),   CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, NULL, 0 };
static const ElementInfo catalogBrake     = { "brake",     catalogBrakeProperties,     CATALOG_COUNT( catalogBrakeProperties ),     CATALOG_BODY_TO_BODY, NULL, 0, 0, NULL, catalogBrakePorts, CATALOG_COUNT( catalogBrakePorts ) };   // wheel, then carrier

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
    &catalogTsda,
    &catalogBushing,
    &catalogBrake,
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
    return port->kind == PORT_SIGNAL || port->kind == PORT_GEAR || port->kind == PORT_COMMAND || port->kind == PORT_BOOL;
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
