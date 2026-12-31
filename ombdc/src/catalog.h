// catalog.h -- what the loader knows about the language's vocabulary (Specification.md §4).
//
// The grammar is vocabulary-free, so the words `revolute` and `mass` first
// mean something here. The tables are flat, and they grow as models need
// them: today they hold what Pendulum and SliderCrank use, the joints of
// §4.3, TSDA, bushing, brake and load, `tire`, `tire_ombd` and a body's `surface:` (§4.9, §4.10), maps, and the driveline's `engine`, `torque_converter`,
// `transmission`, `differential`, `clutch`, `shaft` and `fixed` (§4.5), and the controllers `fsm` and
// `shift_logic` (§4.7). Only §4.1's built-in names are complete, because the no-shadowing rule needs
// all of them.

#pragma once
#include <stdint.h>
#include "units.h"

// The space a property's value is looked up in (§3.2). Each new kind of
// property value (labels, state names) adds a member here.
enum ValueSpace
{
    VALUE_EXPRESSION,            // user values and elements, then built-in values
    VALUE_UNIT,                  // units (§3.5); `units: m, kg;`
    VALUE_LABEL,                 // one of the property's own labels (§3.2, D124); `interp: linear;`
    VALUE_AXES,                  // a right-handed axis code, read letter by letter (§3.6, D219); `axes: FLU;`
    VALUE_BODY,                  // a block of a body's properties (§4.5, D61); `case: { mass: …; cg: …; inertia: …; }`
    VALUE_RATIOS,                // a block of `label: ratio` (§4.5, D59, D134); `ratios: { 1: 3.5; R: -3.3; }`
    VALUE_BLOCK,                 // a block of properties of its own, which PropertyInfo_block gives; `lockup: { capacity: …; }` (D74)
    VALUE_BASIS,                 // the unit basis of a port (§3.9, D79); `speed: rpm;`
    VALUE_STATE,                 // one of an fsm's own states (§4.7, D150); `initial: open;`
    VALUE_RANGE,                 // `lo .. hi`, in the basis of a pid's output (§4.7, D79); `limits: 0 .. 1;`
};

// The value types (§3.4), and the discrete ones (§3.8, D59).
enum ValueType
{
    TYPE_NONE,                   // not a value
    TYPE_SCALAR,
    TYPE_POINT,
    TYPE_VECTOR,
    TYPE_ORIENTATION,
    TYPE_MATRIX,
    TYPE_FRAME,
    TYPE_SPATIAL,
    TYPE_LIST,
    TYPE_GRID,
    TYPE_STRING,
    TYPE_MAP,                    // a map (§4.6); its dimension is its `out` grid's
    TYPE_BOOL,                   // `false` or `true`
    TYPE_GEAR,                   // one of the gears 1 to `rows`, as a shift_logic picks (§4.7)

    TYPE_COUNT                   // the number of types; not a type
};

// The dimension a property expects (§4).
enum ExpectedDimension
{
    DIM_NONE,                    // dimensionless
    DIM_ANY,                     // the catalog lists no dimension, as for `axis:`
    DIM_LENGTH,
    DIM_MASS,
    DIM_TIME,
    DIM_ACCELERATION,
    DIM_INERTIA,                 // mass·length²
    DIM_STIFFNESS,               // force/length
    DIM_DAMPING,                 // force·time/length
    DIM_TORQUE,                  // force·length, with no angle (D215)
    DIM_ANGULAR_SPEED,           // angle/time
    DIM_CAPACITY_FACTOR,         // angular speed per torque^½ (D58)
    DIM_FORCE,
    DIM_AREA,
    DIM_ANGLE,
    DIM_PRESSURE,                // force/length²
    DIM_SHEAR_STIFFNESS,         // force/length³: a tread's stress per bend of its bristles (D113)
    DIM_RATE_OR_PERIOD,          // a frequency or a period, as `update:` takes (D77)

    DIM_COUNT                    // the number of entries; not an entry
};

// Whether an element must set a property (§4's "Req." column, D161).
enum Requirement
{
    REQ_OPTIONAL,                // a method choice or an optional contribution
    REQ_REQUIRED,                // a defining parameter
};

struct PropertyInfo
{
    const char       *name;
    ValueSpace        space;
    bool              law;       // law (true) or placement (false), for a type that can be defined (D152)
    Requirement       requirement;
    ValueType         type;      // TYPE_NONE when `space` is not VALUE_EXPRESSION
    ExpectedDimension dimension;
    const char       *labels;    // the labels it takes, space-separated, as "linear cubic step", or NULL. A
                                 // VALUE_LABEL takes only these; a VALUE_EXPRESSION may take them too, as `bias: open;`
};

// What one end of a connector attaches to (§3.7, D50, D52).
enum EndpointKind
{
    ENDPOINT_NONE,
    ENDPOINT_BODY,               // a body, a component's `case` port, or `world`
    ENDPOINT_ROTATIONAL,         // a component's rotational port, or a body located by its own revolute (§4.5, D65)
};

enum PortKind
{
    PORT_ROTATIONAL,             // a spinning flange (D50); it reads `.speed` (§4.8)
    PORT_BODY,                   // the housing, a body (D61)
    PORT_SIGNAL,                 // a signal input, bound with `<-` exactly once (§3.7)
    PORT_GEAR,                   // a discrete signal input: its labels are the component's `ratios` plus `N` (§3.8, D59)
    PORT_COMMAND,                // a friction device's command: a dimensionless signal input, held to 0 to 1, that takes a `bool` too (D230)
    PORT_BOOL,                   // a `bool` signal input, of an fsm (D234)
    PORT_OUTPUT,                 // a controller's signal output (§4.7)
    PORT_BOOL_OUTPUT,            // a `bool` one
    PORT_GEAR_OUTPUT,            // a gear, 1 to G
    PORT_READING,                // a tire's own measurement, a scalar (§4.8, D118, D240)
    PORT_FRAME,                  // a tire's `contact` frame (D118)
    PORT_VECTOR,                 // a vector signal input, of a `load`, which needs only one of its two bound (§4.4, D242)
    PORT_LOAD,                   // a joint's whole load on its right-hand body, a vector (§4.3, D241)
};

// A component's port (§4.5), addressed as `component.port`.
struct PortInfo
{
    const char       *name;
    const char       *alias;     // a second name for it, or NULL
    PortKind          kind;
    ExpectedDimension dimension; // PORT_SIGNAL: the signal's
    const char       *axis;      // PORT_ROTATIONAL: the component's property that is its spin axis (D223, D225), or NULL for a clutch's (D229); else NULL
    const char       *property;  // the optional property that adds this port, as `lockup` does its own (D74), or NULL for one that's always there
    uint32_t          node;      // a controller's: the unit basis in its text, or 0 for a dimensionless or discrete port
};

// A joint DOF (§4.3), addressed as `joint.dof.level` (D20). A rotational DOF
// has the levels .pos, .vel, .acc and .torque; a translational one has .pos,
// .vel, .acc and .force.
struct DofInfo
{
    const char *name;
    bool        rotational;
};

// A built-in value (§4.1). `world` is not a number of any kind: its type is TYPE_NONE.
struct BuiltinValue
{
    const char       *name;
    ValueType         type;
    ExpectedDimension dimension;
};

// Anything that has properties: a built-in type, or the top level, a system
// or a body, whose statements are checked the same way. A connector is an
// element with an endpoint signature, listed in endpoint order (D159).
//
// A type may also take positional points in its line form, as `universal`
// does (§4.3, D209). Where that form stands in for a property, exactly one of
// the two is used. Where it stands in for none, as for `distance`, the points
// are required, and the type has only the line form (D152).
//
// A component is an element with ports that is no connector (§4.5). A brake is
// a connector with one port, its command (§4.4), and a tire one with measurements (§4.8). A controller, `fsm`, `shift_logic`
// or `pid`, is a component with signal ports alone and no housing (§4.7).
// Its ports come from its text, so each one gets a copy of its type's entry
// with ports of its own, which the loader makes; the entry's properties are shared.
struct ElementInfo
{
    const char         *name;
    const PropertyInfo *properties;
    uint32_t            propertyCount;
    uint32_t            endpointCount;   // 2 for a connector, else 0
    EndpointKind        endpoints[2];
    const DofInfo      *dofs;            // a joint's addressable DOFs, or NULL
    uint32_t            dofCount;
    uint32_t            positionalPoints;   // the count of the positional form, or 0 for none
    const char         *positionalReplaces; // the property that form stands in for, or NULL
    const PortInfo     *ports;           // a component's or a brake's ports, or NULL
    uint32_t            portCount;
};

// No element has more properties than this.
#define CATALOG_MAX_PROPERTIES 16

extern const ElementInfo Catalog_topLevel;
extern const ElementInfo Catalog_system;
extern const ElementInfo Catalog_body;
extern const ElementInfo Catalog_simulation;   // §4.11
extern const ElementInfo Catalog_outputs;      // `outputs { }` in `simulation` (D82)
extern const PropertyInfo Catalog_valueDefault; // `name = expr, default: v;` (§3.8, D73)
extern const ElementInfo Catalog_map;          // §4.6: its axis lines are checked apart from its properties
extern const ElementInfo Catalog_clutch;       // §4.5: a `lockup:` block has its properties (D74)
extern const ElementInfo Catalog_surface;      // §4.10: a body's `surface:` block
extern const ElementInfo Catalog_tread;        // §4.9
extern const ElementInfo Catalog_tire;         // the basic one (D251)
extern const ElementInfo Catalog_tireOmbd;     // the detailed one (D250)
extern const ElementInfo Catalog_fsm;          // §4.7: without its ports; its `inputs`, `outputs` and `states` are blocks, not properties
extern const ElementInfo Catalog_shiftLogic;   // §4.7: without its ports, too
extern const ElementInfo Catalog_pid;          // the same

// The built-in names (§4.1, D144) and the built-in types (§4).
extern const BuiltinValue Catalog_builtinValues[];
extern const uint32_t    Catalog_builtinValueCount;
extern const char *const Catalog_builtinFunctions[];
extern const uint32_t    Catalog_builtinFunctionCount;
extern const ElementInfo *const Catalog_types[];
extern const uint32_t    Catalog_typeCount;

// The properties that a VALUE_BLOCK property's block takes, with an example of one
// and the section that defines it. For a property of another space, NULL.
struct BlockInfo
{
    const char        *property;
    const ElementInfo *element;
    const char        *example;
    const char        *section;
};
const BlockInfo *PropertyInfo_block( const PropertyInfo *property );

// Is `name` one of the property's own labels?
bool PropertyInfo_hasLabel( const PropertyInfo *property, const char *name, uint32_t length );

// The DOF of `element` with this name, or NULL.
const DofInfo *ElementInfo_findDof( const ElementInfo *element, const char *name, uint32_t length );

// The port of `element` with this name or alias, or NULL.
const PortInfo *ElementInfo_findPort( const ElementInfo *element, const char *name, uint32_t length );

// The property of `element` with this name, or NULL.
const PropertyInfo *ElementInfo_findProperty( const ElementInfo *element, const char *name, uint32_t length );

// A joint's load of this name, `force` or `torque` (§4.3, D241), or NULL. It's
// apart from ElementInfo_findPort, as a joint is no component.
const PortInfo *ElementInfo_findLoad( const ElementInfo *element, const char *name, uint32_t length );

// Does this port take a signal, bound with `<-`?
bool PortInfo_isInput( const PortInfo *port );

// Does any property of `element` belong to its law? A type with none can't
// be a shared definition (D152).
bool ElementInfo_hasLaw( const ElementInfo *element );

// Is `element` this controller's type, or one controller's own copy of it?
bool ElementInfo_isFsm( const ElementInfo *element );
bool ElementInfo_isShiftLogic( const ElementInfo *element );
bool ElementInfo_isPid( const ElementInfo *element );
bool ElementInfo_isController( const ElementInfo *element );

// The built-in value with this name, or NULL.
const BuiltinValue *Catalog_findBuiltinValue( const char *name, uint32_t length );

// The dimension an entry stands for. DIM_ANY stands for none, so test for it first.
Dimension ExpectedDimension_value( ExpectedDimension expected );

// A spatial vector's entry gives its linear half's dimension (§4.4, D64). The
// rotational half of a stiffness or damping has that times length²/angle:
// force/length beside torque/angle.
Dimension ExpectedDimension_rotational( ExpectedDimension expected );

// "scalar", "point", ...
const char *ValueType_name( ValueType type );

// The bare blocks recognized in a system, in a body and in `simulation` (§3.2).
bool Catalog_isSystemSection( const char *name, uint32_t length );
bool Catalog_isBodySection( const char *name, uint32_t length );
bool Catalog_isSimulationSection( const char *name, uint32_t length );
