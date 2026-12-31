// types_tests.cpp -- table-driven tests of value types and units.
//
// A checked model is compared as one string: every named value in the order
// declared, as `name=type dimension`, with the literal's factor added when it
// carries one, joined by " ; ". A failing model gives the position of the
// error and a fragment of its message.
//
// The helpers test_makeUnit, test_freeUnit and test_showText come from
// resolve_tests.cpp, in the same translation unit.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/file.h"
#include "../src/resolve.h"
#include "../src/types.h"
#include "unit_test.h"

//////////////////////////////////////////////////////////////////////////////
// The closure table, transcribed from §3.4
//////////////////////////////////////////////////////////////////////////////

static const ValueType testAlgebraTypes[] =
{
    TYPE_SCALAR, TYPE_POINT, TYPE_VECTOR, TYPE_ORIENTATION, TYPE_MATRIX, TYPE_FRAME,
};

static const char testAlgebraLetters[] = "sPVOMF";

static ValueType test_typeOfLetter( char letter )
{
    const char *found = strchr( testAlgebraLetters, letter );
    return testAlgebraTypes[ found - testAlgebraLetters ];
}

struct ClosureRow
{
    BinaryOp      op;
    char          left;
    char          right;
    char          result;
    DimensionRule rule;
};

static ClosureRow closureRows[] =
{
    // s ± s -> s
    { OP_ADD,      's', 's', 's', RULE_SAME },
    { OP_SUBTRACT, 's', 's', 's', RULE_SAME },
    // s*s, s/s -> s
    { OP_MULTIPLY, 's', 's', 's', RULE_PRODUCT },
    { OP_DIVIDE,   's', 's', 's', RULE_QUOTIENT },
    // s mod s -> s
    { OP_MOD,      's', 's', 's', RULE_SAME },
    // P - P -> V
    { OP_SUBTRACT, 'P', 'P', 'V', RULE_SAME },
    // P + V, V + P, P - V -> P
    { OP_ADD,      'P', 'V', 'P', RULE_SAME },
    { OP_ADD,      'V', 'P', 'P', RULE_SAME },
    { OP_SUBTRACT, 'P', 'V', 'P', RULE_SAME },
    // V ± V -> V
    { OP_ADD,      'V', 'V', 'V', RULE_SAME },
    { OP_SUBTRACT, 'V', 'V', 'V', RULE_SAME },
    // s*V, V*s, V/s -> V
    { OP_MULTIPLY, 's', 'V', 'V', RULE_PRODUCT },
    { OP_MULTIPLY, 'V', 's', 'V', RULE_PRODUCT },
    { OP_DIVIDE,   'V', 's', 'V', RULE_QUOTIENT },
    // M ± M, s*M, M*s, M/s -> M
    { OP_ADD,      'M', 'M', 'M', RULE_SAME },
    { OP_SUBTRACT, 'M', 'M', 'M', RULE_SAME },
    { OP_MULTIPLY, 's', 'M', 'M', RULE_PRODUCT },
    { OP_MULTIPLY, 'M', 's', 'M', RULE_PRODUCT },
    { OP_DIVIDE,   'M', 's', 'M', RULE_QUOTIENT },
    // V \. V -> s, V \x V -> V
    { OP_DOT,      'V', 'V', 's', RULE_PRODUCT },
    { OP_CROSS,    'V', 'V', 'V', RULE_PRODUCT },
    // O * O -> O, F * F -> F, M * M -> M, O * M, M * O -> M
    { OP_MULTIPLY, 'O', 'O', 'O', RULE_PRODUCT },
    { OP_MULTIPLY, 'F', 'F', 'F', RULE_PRODUCT },
    { OP_MULTIPLY, 'M', 'M', 'M', RULE_PRODUCT },
    { OP_MULTIPLY, 'O', 'M', 'M', RULE_PRODUCT },
    { OP_MULTIPLY, 'M', 'O', 'M', RULE_PRODUCT },
    // O \> V -> V, M \> V -> V, O \> M -> M
    { OP_APPLY,    'O', 'V', 'V', RULE_PRODUCT },
    { OP_APPLY,    'M', 'V', 'V', RULE_PRODUCT },
    { OP_APPLY,    'O', 'M', 'M', RULE_PRODUCT },
    // F \> P -> P, F \> V -> V, F \> M -> M
    { OP_APPLY,    'F', 'P', 'P', RULE_PRODUCT },
    { OP_APPLY,    'F', 'V', 'V', RULE_PRODUCT },
    { OP_APPLY,    'F', 'M', 'M', RULE_PRODUCT },
};

static const char *const testOpNames[ OP_COUNT ] = { "+", "-", "*", "/", "mod", "\\.", "\\x", "\\>" };

// Every combination of each operator: the rows above are legal, and only they.
static void test_binaryClosure( void )
{
    ut_beginModule( "Closure table" );

    for ( uint32_t op = 0 ; op < OP_COUNT ; op++ )
    {
        uint32_t wrong = 0;
        for ( uint32_t l = 0 ; l < 6 ; l++ )
        {
            for ( uint32_t r = 0 ; r < 6 ; r++ )
            {
                const ClosureRow *row = NULL;
                for ( uint32_t i = 0 ; i < sizeof( closureRows ) / sizeof( closureRows[0] ) ; i++ )
                {
                    const ClosureRow *candidate = &closureRows[i];
                    if ( (uint32_t)candidate->op == op && candidate->left == testAlgebraLetters[l] && candidate->right == testAlgebraLetters[r] )
                    {
                        row = candidate;
                    }
                }

                ValueType     result = TYPE_NONE;
                DimensionRule rule   = RULE_SAME;
                bool          legal  = tryBinaryType( (BinaryOp)op, testAlgebraTypes[l], testAlgebraTypes[r], &result, &rule );
                bool          right  = row == NULL ? !legal
                                                   : legal && result == test_typeOfLetter( row->result ) && rule == row->rule;
                if ( !right )
                {
                    printf( "        %c %s %c is wrong\n", testAlgebraLetters[l], testOpNames[op], testAlgebraLetters[r] );
                    wrong++;
                }
            }
        }
        ut_reportTestResult( wrong == 0, "every combination of '%s'", testOpNames[op] );
    }

    // -s, -V, -M keep their type, and nothing else negates.
    uint32_t wrong = 0;
    for ( uint32_t i = 0 ; i < 6 ; i++ )
    {
        ValueType result = TYPE_NONE;
        char      letter = testAlgebraLetters[i];
        bool      legal  = tryUnaryType( UNARY_NEGATE, testAlgebraTypes[i], &result );
        bool      should = letter == 's' || letter == 'V' || letter == 'M';
        if ( legal != should || ( legal && result != testAlgebraTypes[i] ) ) wrong++;
    }
    ut_reportTestResult( wrong == 0, "unary '-'" );

    // ^O, ^M, ^F keep their type; ^s, ^P, ^V are errors.
    wrong = 0;
    for ( uint32_t i = 0 ; i < 6 ; i++ )
    {
        ValueType result = TYPE_NONE;
        char      letter = testAlgebraLetters[i];
        bool      legal  = tryUnaryType( UNARY_INVERSE, testAlgebraTypes[i], &result );
        bool      should = letter == 'O' || letter == 'M' || letter == 'F';
        if ( legal != should || ( legal && result != testAlgebraTypes[i] ) ) wrong++;
    }
    ut_reportTestResult( wrong == 0, "unary '^'" );

    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Helpers
//////////////////////////////////////////////////////////////////////////////

// Every named value, as described at the top of this file.
static void test_typeSummary( const Model *m, char *out, uint32_t size )
{
    uint32_t used = 0;
    out[0] = '\0';
    for ( uint32_t i = 1 ; i < m->symbolCount ; i++ )
    {
        const Symbol *s = &m->symbols[i];
        if ( s->kind != SYM_VALUE && !( s->kind == SYM_DEFINITION && s->type == &Catalog_map ) ) continue;

        const Unit      *u     = &m->units[ s->unit ];
        const ValueInfo *named = &u->values[ s->node ];
        uint32_t         key   = u->ast.nodes[ s->node ].child;
        uint32_t         items = u->ast.nodes[ key ].next;
        double           factor = u->values[ u->ast.nodes[ items ].child ].factor;

        char type[64];
        char dimension[ DIMENSION_TEXT_SIZE ];
        char factorText[64] = "";
        ValueInfo_formatType( named, type, sizeof( type ) );
        Dimension_format( &named->dimension, dimension, sizeof( dimension ) );
        if ( factor != 0.0 ) snprintf( factorText, sizeof( factorText ), " factor %g", factor );

        int n = snprintf( out + used, size - used, "%s%.*s=%s %s%s", used > 0 ? " ; " : "", (int)s->length, s->name, type, dimension, factorText );
        if ( n > 0 ) used += (uint32_t)n;
    }
}

//////////////////////////////////////////////////////////////////////////////
// Models that check
//////////////////////////////////////////////////////////////////////////////

struct TypeCase
{
    const char *text;
    const char *summary;
};

static TypeCase typeCases[] =
{
    // literals, and the defaults of `units:` (D147)
    { "system s {\nunits: m, kg;\np = (0, 0, 1);\n}",              "p=point L factor 1" },
    { "system s {\nunits: in, lb;\np = (0, 0, 1);\n}",             "p=point L factor 0.0254" },
    { "system s { units: m;\np = (0, 0, 1) mm;\n}",                          "p=point L factor 0.001" },
    { "system s { units: m;\nx = 5;\n}",                                     "x=scalar 1" },
    { "system s { units: m;\nx = 5 kg;\n}",                                  "x=scalar M factor 1" },
    { "system s { units: m;\nv = [1, 2, 3];\n}",                             "v=list[3] 1" },
    { "system s { units: m;\nv = [1, 2, 3] m/s;\n}",                         "v=list[3] L T-1 factor 1" },
    { "system s { units: m;\nv = [1, 2] mm;\n}",                             "v=list[2] L factor 0.001" },
    { "system s { units: m;\ng = [[1 2; 3 4; 5 6]] N;\n}",                   "g=grid[3x2] L M T-2 factor 1" },
    { "system s { units: m;\nd = diag(1, 2, 3) kg-m2;\n}",                   "d=matrix L2 M factor 1" },
    { "system s { units: m;\nd = diag(1, 2, 3);\n}",                         "d=matrix 1" },
    { "system s { units: m;\nt = \"abc\";\n}",                               "t=string 1" },

    // `units:` is order-independent, and a system's bodies and blocks inherit it
    { "system s {\np = (0, 0, 1);\nunits: m;\n}",                  "p=point L factor 1" },
    { "system s {\npoints { units: ft; p = (0, 0, 1); }\n}",       "p=point L factor 0.3048" },
    { "system s {\nunits: in, lb;\nbodies { b { points { q = (0, 0, 1); } mass: 12; cg: q; inertia: diag(1, 2, 3) lb-in2; } }\n}",
      "q=point L factor 0.0254" },

    // a nested system states its own, and never takes its parent's (D186)
    { "system a {\nunits: in;\nsystem b { units: mm; p = (0, 0, 1); }\n}", "p=point L factor 0.001" },
    { "system a {\nunits: in, lb;\nsystem b {\nunits: mm, kg;\nbodies { c { mass: 2; cg: (0, 0, 0); inertia: diag(1, 2, 3) kg-m2; } }\np = (0, 0, 1);\n}\n}",
      "p=point L factor 0.001" },

    // `simulation` takes the root system's, and its own override them for its literals only (D176)
    { "system s {\nunits: mm;\n}\nsimulation {\np = (1, 2, 3);\n}", "p=point L factor 0.001" },
    { "system s {\nunits: m;\n}\nsimulation {\nunits: in;\np = (1, 2, 3);\n}", "p=point L factor 0.0254" },
    { "system s {\nunits: m;\nq = (1, 2, 3);\n}\nsimulation {\nunits: in;\n}", "q=point L factor 1" },
    { "system s {\nunits: m, s;\n}\nsimulation {\nhorizon: 2;\noutputs { update: 10 ms; }\n}", "" },
    { "system s {\nunits: m;\n}\nsimulation {\noutputs { update: 50 Hz; }\n}", "" },

    // named values, in any order; a name carries no unit of its own
    { "system s {\nunits: m;\nq = p;\np = (0, 0, 1);\n}",          "q=point L ; p=point L factor 1" },
    { "system s { units: m;\na = 2 m;\nb = a;\nc = b;\n}",                   "a=scalar L factor 1 ; b=scalar L ; c=scalar L" },

    // arithmetic on scalars (§3.4)
    { "system s { units: m;\na = 2 m;\nb = 3 m;\nc = a + b;\n}",             "a=scalar L factor 1 ; b=scalar L factor 1 ; c=scalar L" },
    { "system s { units: m;\na = 2 m;\nb = 3 mm;\nc = a - b;\n}",            "a=scalar L factor 1 ; b=scalar L factor 0.001 ; c=scalar L" },
    { "system s { units: m;\na = 2 m;\nb = 3 s;\nc = a * b;\n}",             "a=scalar L factor 1 ; b=scalar T factor 1 ; c=scalar L T" },
    { "system s { units: m;\na = 2 m;\nb = 3 s;\nc = a / b;\n}",             "a=scalar L factor 1 ; b=scalar T factor 1 ; c=scalar L T-1" },
    { "system s { units: m;\nx = 7 mod 3;\n}",                               "x=scalar 1" },
    { "system s { units: m;\nx = 7 m mod 3 m;\n}",                           "x=scalar L" },
    { "system s { units: m;\nx = -5 kg;\n}",                                 "x=scalar M" },
    { "system s { units: m;\nx = +5 kg;\n}",                                 "x=scalar M" },             // prefix '+' (D191)
    { "system s { units: m;\nv = +[1, 2, 3] m;\n}",                          "v=vector L" },
    { "system s { units: m;\nx = 2 * 3;\n}",                                 "x=scalar 1" },
    { "system s { units: m;\nx = pi;\n}",                                    "x=scalar 1" },
    { "system s { units: m;\nx = time;\n}",                                  "x=scalar T" },
    { "system s { units: m;\nx = 2 * pi * time;\n}",                         "x=scalar T" },

    // beside a value with a dimension, a bare literal takes that dimension in
    // a sum, and stays dimensionless in a product
    { "system s {\nunits: m;\nx = 2 m;\ny = x + 1;\n}",            "x=scalar L factor 1 ; y=scalar L" },
    { "system s {\nunits: m;\nx = 2 m;\ny = 1 + x;\n}",            "x=scalar L factor 1 ; y=scalar L" },
    { "system s {\nunits: m;\nx = 2 m;\ny = x mod 3;\n}",          "x=scalar L factor 1 ; y=scalar L" },
    { "system s { units: m;\nx = 2 m;\ny = 3 * x;\n}",                       "x=scalar L factor 1 ; y=scalar L" },
    { "system s { units: m;\nx = 1 + 2;\n}",                                 "x=scalar 1" },

    // points and vectors
    { "system s {\nunits: m;\np = (0, 0, 0);\nq = (0, 0, 1);\nv = q - p;\n}",
      "p=point L factor 1 ; q=point L factor 1 ; v=vector L" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nq = p + [0, 0, 1];\n}",
      "p=point L factor 1 ; q=point L" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nq = [0, 0, 1] + p;\n}",
      "p=point L factor 1 ; q=point L" },
    { "system s {\nunits: m;\nq = [0, 0, 1] + (1, 2, 3);\n}",      "q=point L" },
    { "system s {\nunits: in;\np = (0, 0, 0);\nq = p - [0, 0, 1];\n}",
      "p=point L factor 0.0254 ; q=point L" },
    { "system s { units: m;\nv = [1, 2, 3] + [4, 5, 6];\n}",                 "v=vector 1" },
    { "system s { units: m;\nv = 2 * [1, 2, 3] m;\n}",                       "v=vector L" },
    { "system s { units: m;\nv = [1, 2, 3] m / 2 s;\n}",                     "v=vector L T-1" },
    { "system s { units: m;\nv = -[1, 2, 3] m;\n}",                          "v=vector L" },
    { "system s { units: m;\nx = [1, 2, 3] N \\. [0, 1, 0] m;\n}",           "x=scalar L2 M T-2" },
    { "system s { units: m;\nv = [1, 2, 3] m \\x [0, 1, 0] N;\n}",           "v=vector L2 M T-2" },

    // matrices (D42, D143)
    { "system s { units: m;\nm = ^diag(1, 2, 3) kg-m2;\n}",                  "m=matrix L-2 M-1" },
    { "system s { units: m;\nv = diag(1, 2, 3) kg-m2 \\> [0, 0, 1] rad/s;\n}", "v=vector L2 M T-1 A" },
    { "system s { units: m;\nm = [[1 0 0; 0 1 0; 0 0 1]] + diag(1, 2, 3);\n}", "m=matrix 1" },

    // built-in functions (§4.1)
    { "system s {\nunits: m;\np = mid((0, 0, 0), (0, 0, 1));\n}",  "p=point L" },
    { "system s {\nunits: m;\na = (0, 0, 0);\np = avg(a, a, a);\n}", "a=point L factor 1 ; p=point L" },
    { "system s { units: m;\nx = sin(90 deg);\n}",                           "x=scalar 1" },
    { "system s {\nunits: deg;\nx = sin(90);\n}",                  "x=scalar 1" },
    { "system s { units: m;\nx = sin(360 deg * 0.25 Hz * time);\n}",         "x=scalar 1" },   // a frequency turned into an angle (D178)

    // inverse trig takes a dimensionless scalar, and atan2 two that agree, all to an angle (D205)
    { "system s { units: m;\nx = acos(-1);\n}",                              "x=scalar A" },
    { "system s { units: m;\nk = 0.5;\nx = asin(k);\n}",                     "k=scalar 1 ; x=scalar A" },
    { "system s { units: m;\nx = atan2(1 m, 2);\n}",                         "x=scalar A" },   // the bare 2 takes the metre (D174)
    { "system s { units: m;\nx = atan2(0 m, 1 mm);\n}",                      "x=scalar A" },
    { "system s { units: m, s;\nx = asin(sin(30 deg) * time / 1 s);\n}",      "x=scalar A" },   // not static: checked at run time

    // ^M has the reciprocal dimension (D204)
    { "system s { units: m;\nM = diag(1, 2, 3) kg-m2;\nN = ^M;\n}",           "M=matrix L2 M factor 1 ; N=matrix L-2 M-1" },
    { "system s { units: m;\nN = ^[[1 2 0; 0 1 0; 0 0 1]];\n}",               "N=matrix 1" },

    // orientations, in each form, and frames (§2.9)
    { "system s { units: m;\nq = <1>;\n}",                                   "q=orientation 1" },
    { "system s { units: m;\nq = <0.7071; 0 0 0.7071>;\n}",                  "q=orientation 1" },   // within 1e-3 of length 1 (D213)
    { "system s { units: m;\no = <| [[1 0 0; 0 1 0; 0 0 1]] |>;\n}",          "o=orientation 1" },
    { "system s { units: m;\no = <| <1; 0, 0, 0> |>;\n}",                     "o=orientation 1" },
    { "system s { units: m;\no = <| 90 deg, [1, 2, 4] |>;\n}",                "o=orientation 1" },
    { "system s { units: m;\no = <| Z: 6, Y': 3, X'': 6 |> deg;\n}",          "o=orientation 1 factor 0.0174533" },
    { "system s {\nunits: m, deg;\no = <| Z: 6, Y: 3 deg, X: 0.1 rad |>;\n}", "o=orientation 1" },
    { "system s { units: m;\no = <| (1, 2, 3), (-6, 0, 3.8), (0.34, 5.93, 77.2), \"OZX\" |>;\n}", "o=orientation 1" },
    { "system s { units: m;\np = (1, 0, 0) in;\nf = <[ p, <1> ]>;\n}",         "p=point L factor 0.0254 ; f=frame 1" },
    { "system s { units: m;\nf = <[ (0, 0, 0), <| 90 deg, [0, 0, 1] |> ]>;\n}", "f=frame 1" },

    // every orientation is a rotation: near ones pass, run-time ones wait (D213)
    { "system s { units: m;\no = <| [[0.8660 -0.5000 0; 0.5000 0.8660 0; 0 0 1]] |>;\n}", "o=orientation 1" },   // four decimals
    { "system s { units: m;\nh = cos(45 deg);\nq = <h; 0, 0, h>;\n}",       "h=scalar 1 ; q=orientation 1" },
    { "system s { units: m, s;\nq = <cos(1 rad/s * time); 0, 0, sin(1 rad/s * time)>;\n}", "q=orientation 1" },
    { "system s { units: m;\nc = (0, 0, 0);\no = <| c, c + [1, 0, 0], c + [0, 1, 0], \"OXY\" |>;\n}", "c=point L factor 1 ; o=orientation 1" },
    { "system s { units: m;\na = (0, 0, 0);\nb = (0, 0, 2);\no = <| 90 deg, b - a |>;\n}", "a=point L factor 1 ; b=point L factor 1 ; o=orientation 1" },

    // ports of placed geometry, a joint DOF's levels and components (§4.8)
    { "system s { units: m;\nbodies { b { mass: 1 kg; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; points { q = (0, 0, 1); } frames { f = <[ q, <1> ]>; } } }\n"
      "x = b.cg.pos;\nv = b.cg.vel;\na = b.q.acc.z;\nw = b.f.angvel;\no = b.f.att;\n}",
      "q=point L factor 1 ; f=frame 1 ; x=point L ; v=vector L T-1 ; a=scalar L T-2 ; w=vector T-1 A ; o=orientation 1" },
    { "system s { units: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\n"
      "a = j.angle.pos;\nw = j.angle.vel;\nd = k.disp.acc;\n}", "a=scalar A ; w=scalar T-1 A ; d=scalar L T-2" },
    { "system s { units: m;\np = (1, 2, 3);\nx = p.y;\nv = (p - (0, 0, 0)).z;\n}", "p=point L factor 1 ; x=scalar L ; v=scalar L" },

    // a driver's source has the dimension its level sets (§3.7)
    { "system s {\nunits: m, kg;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nw = 300 rpm;\nj.angle.vel <- w;\nj.angle.torque <- 2 N-m;\n}",
      "w=scalar T-1 A factor 0.10472" },
    { "system s {\nunits: m, s;\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\nk.disp.pos <- 0.1 m * sin(90 deg / 1 s * time);\nk.disp.force <- 3 N;\n}", "" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\n}\nsimulation {\nunits: deg;\nj.angle.pos <- 10;\n}", "" },   // a default from simulation

    // the joints of §4.3, and a universal's two forms (D208, D209)
    { "system s { units: m;\nc = (0, 0, 0);\nj: spherical, at: c;\nk: spline, at: c, axis: [0, 0, 1];\n}", "c=point L factor 1" },
    { "system s { units: m;\nc = (0, 0, 0);\nf = <[ c, <1> ]>;\nj: universal, frame: f;\n}", "c=point L factor 1 ; f=frame 1" },
    { "system s { units: m;\nj: universal, (0, 0, 0), (1, 0, 0), (0, 1, 0) in;\n}", "" },
    { "system s { units: m;\nc = (0, 0, 0);\nj: universal, c, c + [1, 0, 0], (0, 0, 2);\n}", "c=point L factor 1" },   // not static: no check
    { "system s { units: m;\nc = (0, 0, 0);\nj: distance, c, (1, 0, 0);\n}", "c=point L factor 1" },

    // maps: each `in` a strictly increasing list, the `out` grid shaped by the axes in order (§4.6, D160)
    { "system s { units: m;\nq = map { in time: [0, 5, 10] s; out angle: [0, 15, 15] deg; interp: linear; }\n}", "q=map A" },
    { "system s { units: m;\nq = map { in throttle: [0, 0.5, 1]; in w: [1000, 3000] rpm; out torque: [[1, 2; 3, 4; 5, 6]] N-m; }\n}", "q=map L2 M T-2" },
    { "system s { units: m;\nq = map { in x: [0, 1]; out y: [2, 3]; }\nn = q, edges: extrapolate;\n}", "q=map 1 ; n=map 1" },
    { "system s { units: m;\nt = [0, 1, 2] s;\nq = map { in time: t; out y: [1, 2, 3]; }\n}", "t=list[3] T factor 1 ; q=map 1" },
    { "system s { units: m;\nq = map { in x: [-1000, 1000]; out y: [0, 0]; }\n}", "q=map 1" },
    // a map of time drives a joint DOF (§3.8, D95)
    { "system s { units: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nq = map { in time: [0, 10] s; out a: [0, 15] deg; }\nj.angle.pos <- q;\n}", "q=map A" },
    { "system s { units: m;\nq = map { in time: [0, 10] min; out f: [0, 1] N; }\nn = q, interp: step;\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\nk.disp.force <- n;\n}",
      "q=map L M T-2 ; n=map L M T-2" },
    { "system s { units: m;\nx = 0.5 in * cos(1 rad);\n}",                   "x=scalar L" },
    { "system s { units: m;\nx = asin(0.5);\n}",                             "x=scalar A" },
    { "system s { units: m;\nx = atan2(1 m, 2 m);\n}",                       "x=scalar A" },
    { "system s { units: m;\nx = atan2(1, 2);\n}",                           "x=scalar A" },
    { "system s { units: m;\nx = sqrt(4);\n}",                               "x=scalar 1" },
    { "system s { units: m;\nx = sqrt(4) m;\n}",                             "x=scalar L factor 1" },
    { "system s { units: m;\nx = abs(-2 m);\n}",                             "x=scalar L" },
    { "system s { units: m;\nx = min(1 m, 2 m, 3 m);\n}",                    "x=scalar L" },
    { "system s {\nunits: m;\nx = max(2, 1 m);\n}",                "x=scalar L" },

    // properties against the catalog (§4)
    { "gravity: [0, 0, -9.81] m/s2;\nsystem s { units: m; }",                "" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nj: revolute, at: p, axis: [0, 1, 0];\n}", "p=point L factor 1" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nj: revolute { at: p; axis: [1, 0, 0]; }\n}", "p=point L factor 1" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nq = (0, 0, 1);\nj: revolute, at: p, axis: q - p;\n}",
      "p=point L factor 1 ; q=point L factor 1" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nv = [0, 1, 0];\nj: revolute, at: p, axis: v;\n}",
      "p=point L factor 1 ; v=list[3] 1" },
    { "system s { units: m;\nbodies { b { mass: 1 kg; cg: (0, 0, 0) m; inertia: [[1 0 0; 0 1 0; 0 0 1]] kg-m2; } }\n}", "" },
    { "system s {\nunits: m;\np = (0, 0, 0);\nc = TSDA, rate: 10 N/m, damping: 2 N-s/m, free: 0.3;\nk: c, p1: p, p2: p;\n}",
      "p=point L factor 1" },
    { "system s {\nunits: m;\nc = TSDA { rate: 10 N/m; free: 300 mm; }\n}", "" },

    // a spatial vector (D64), as a bushing's stiffness or damping and as a value; each half has its own unit, or none (D217)
    { "system s {\nunits: m;\np = (0, 0, 0);\nm: bushing, frame: <[ p, <1> ]>, stiffness: [| 1, 2, 3 kN/m ; 4 5 6 N-m/deg |], damping: [| 1 2 3 N-s/m ; 4 5 6 N-m-s/rad |];\n}",
      "p=point L factor 1" },
    { "system s {\nunits: in;\np = (0, 0, 0);\nm: bushing, frame: <[ p, <1> ]>, stiffness: [| 1 2 3 lb/in ; 4 5 6 lb-in/rad |];\n}", "p=point L factor 0.0254" },
    { "system s {\nunits: m;\nk = [| 1 2 3 N/m ; 4 5 6 N-m/rad |];\nj = k;\nsoft = bushing, stiffness: j;\n}", "k=spatial M T-2 ; j=spatial M T-2" },
    { "system s {\nunits: m;\nw = [| 1 2 3 N ; 4 5 6 N-m |];\nn = [| 1 2 3 ; 4 5 6 |];\n}", "w=spatial L M T-2 ; n=spatial 1" },

    // a housing is a body, so it may hold points (§4.5)
    { "system s {\nunits: m, kg, s;\ng: transmission { ratios: { 1: 1; } axis: [1, 0, 0];\n"
      "case: { mass: 1; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; points { arm = (0, 1, 0); } } }\nh = g.case.arm.pos.z;\n}", "h=scalar L ; arm=point L factor 1" },

    // a differential's bias is a label or a torque, and `open` stays the label where a value has its name (D124, D161)
    { "system s {\nunits: m, kg, s;\nd: " TEST_DIFF "\nw = d.left.speed + d.right.speed;\n}", "w=scalar T-1 A" },
    { "system s {\nunits: m, kg, s;\nopen = 3 m;\nd: " TEST_DIFF "\n}", "open=scalar L factor 1" },
    { "system s {\nunits: m, kg, s;\nb = 5 N-m;\nd: differential { ratio: 4; bias: 2 * b; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }\n}", "b=scalar L2 M T-2 factor 1" },

    // a torque converter's ports and curves, and a value's `default:` in its own dimension (D73, D227)
    { "system s {\nunits: m, kg, s;\n" TEST_TC_MAPS "\nc: " TEST_TC( "" ) "\nsr = c.turbine.speed / c.pump.speed, default: 0;\nw = c.pump.speed, default: 60 rpm;\n}",
      "k=map L-1 M(-1/2) A ; r=map 1 ; sr=scalar 1 ; w=scalar T-1 A" },

    // a friction device's command takes a dimensionless signal or a `bool`, and `true` stays the label where a value has its name (D230)
    { "system s {\nunits: m, kg, s;\ntrue = 3 m;\nu: open;\nb: brake, capacity: 3 N-m;\nc: clutch, capacity: 3 N-m;\nb.cmd <- 0.5 * u;\nc.cmd <- true;\n}", "true=scalar L factor 1" },

    // the pound, by the property that expects it (D145)
    { "system s {\nunits: in;\nbodies { b { mass: 12 lb; cg: (0, 0, 0); inertia: diag(1, 2, 3) lb-in2; } }\n}", "" },
    { "system s {\nunits: in;\np = (0, 0, 0);\nc: TSDA, rate: 250 lb/in, damping: 15 lb-s/in, free: 8, p1: p, p2: p;\n}",
      "p=point L factor 0.0254" },

    // the driveline (§4.5): a component's ports, its housing, an open signal and a gear
    { "system s {\nunits: m, kg, s;\n" TEST_TORQUE_MAP "\nengine: " TEST_ENGINE "\ng: " TEST_GEARBOX "\nu: open;\n"
      "engine.throttle <- 0.5 * u;\ng.gear <- R;\nw = engine.crank.speed;\nh = engine.block.cg.pos.z;\n}", "q=map L2 M T-2 ; w=scalar T-1 A ; h=scalar L" },
    { "system s {\nunits: m, kg, s;\nq = map { in w: [0, 100] rpm; in t: [0, 1]; out T: [[0, 1 ; 2, 0]] N-m; }\nengine: " TEST_ENGINE "\n}", "q=map L2 M T-2" },   // either order (D160)

    // a controller's outputs: a number in its basis's dimension, a bool and a gear (§4.7)
    { "system s {\nunits: m, kg;\nq = f.z;\nr = f.y;\nn = c.gear;\n"
      "f: fsm { inputs { on: bool; d: mm; e: in; } outputs { y: bool; z: mm; } update: 20 ms; initial: a;\n"
      "states { a { y: true; z: 1; when on and ( d >= 3 or 2 cm < d ) -> b; when d != e -> a; } b { y: false; z: -2 cm; when not on -> a; when true != on -> b; } } }\n"
      "c: shift_logic, speed: rad/s, up: [1, 2, 3] rpm, down: [0, 0, 0], update: 5 Hz;\nf.on <- f.y;\nf.d <- f.z;\nf.e <- 3 ft;\n}",
      "q=scalar L ; r=bool 1 ; n=gear 1" },
};

static void test_typeCases( void )
{
    ut_beginModule( "Types" );
    for ( uint32_t i = 0 ; i < sizeof( typeCases ) / sizeof( typeCases[0] ) ; i++ )
    {
        TypeCase *kase = &typeCases[i];

        char shown[256];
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
        bool      loaded  = tryLoadModel( units, count, &model, &error );
        bool      checked = loaded && tryCheckTypes( &model, &error );
        char      summary[1024];
        summary[0] = '\0';
        if ( checked ) test_typeSummary( &model, summary, sizeof( summary ) );

        bool pass = checked && strcmp( summary, kase->summary ) == 0;
        ut_reportTestResult( pass, "%s", shown );
        if ( !checked )
        {
            printf( "        error at %u:%u: %s\n", error.line, error.col, error.message );
        }
        else if ( !pass )
        {
            printf( "        expected %s\n", kase->summary );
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

struct TypeErrorCase
{
    const char *text;
    uint32_t    line;
    uint32_t    col;
    const char *fragment;
};

static TypeErrorCase typeErrorCases[] =
{
    // a joint's load (D241), a load's inputs (D242) and a TSDA's curve (D243)
    { "system s {\nunits: m;\naxes: FLU;\nj: spherical, at: (0, 0, 0);\nx = j.force.w;\n}",          5, 13, "only a point or a vector has members" },
    { "system s {\nunits: m;\naxes: FLU;\nj: spherical, at: (0, 0, 0);\nx = j.force + j.torque;\n}", 5, 13, "the units of '+' must agree" },
    { "system s {\nunits: m;\naxes: FLU;\nj: spherical, at: (0, 0, 0);\nj.force <- [0, 0, 1] N;\n}", 5, 1,  "'j.force' is a measurement of the joint's load; a driver acts on one of its DOFs" },
    { "system s {\nunits: m;\naxes: FLU;\nc: TSDA, damping: 1 N-s/m, p1: (0, 0, 0), p2: (0, 0, 1);\nx = c.force;\n}", 5, 7, "'c' is a TSDA, which has no addressable DOF 'force'" },
    { "system s {\nunits: m;\naxes: FLU;\nj: lock;\nx = j.torque;\n}",       5, 7,  "the lock 'j' has no 'at:', so its torque has no point to be about; write 'j: lock, at: P;' (§4.8, D244)" },
    { "system s {\nunits: m;\naxes: FLU;\nj: lock, at: [0, 0, 1];\n}",         4, 14, "'at' takes a point" },
    { "system s {\nunits: m;\naxes: FLU;\nw: load, at: (0, 0, 0);\nw.force <- 5 N;\n}",              5, 12, "'w.force' takes a vector of dimension L M T-2, as in 'F * [0, 0, 1]', and this is a scalar" },
    { "system s {\nunits: m;\naxes: FLU;\nw: load, at: (0, 0, 0);\nw.torque <- [0, 0, 1] N;\n}",     5, 13, "'w.torque' takes a vector of dimension L2 M T-2" },
    { "system s {\nunits: m;\naxes: FLU;\nw: load, at: (0, 0, 0);\nw.angle <- [0, 0, 1] N;\n}",      5, 3,  "the load 'w' has no port 'angle'" },
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in t: [0, 1] s; out f: [0, 1] N; }\nc: TSDA, force: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 17,
      "'force' takes a map over one 'in' axis, the length from p1 to p2, and 'q' has one that isn't a length (§4.4, D243)" },
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in l: [0, 1]; out f: [0, 1] N/m; }\nc: TSDA, force: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 17, "'force' takes dimension L M T-2" },

    // `units:` (D147)
    { "system s {\nunits: N;\n}",                                  2, 8,  "'N' is not a unit of length" },
    { "system s {\nunits: rpm;\n}",                                2, 8,  "'rpm' is not a unit of length" },
    { "system s {\nunits: x;\n}",                                  2, 8,  "'x' is not a unit of length" },
    { "system s {\nunits: m, mm;\n}",                              2, 11, "sets length more than once" },
    { "system s {\nunits: 3;\n}",                                  2, 8,  "is the name of a unit" },

    // a value with no unit (D147)
    { "system s {\np = (0, 0, 0);\n}",                             2, 5,  "no 'units:' default applies to dimension L" },
    { "system s {\nunits: kg;\np = (0, 0, 0);\n}",                 3, 5,  "no 'units:' default applies to dimension L" },
    { "system s {\nbodies { b { mass: 10; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\n}",                 2, 20, "no 'units:' default applies to dimension M" },
    { "system s {\nunits: m, kg;\nbodies { b { inertia: diag(1, 2, 3); mass: 1; cg: (0, 0, 0); } }\n}", 3, 23, "must carry a unit" },
    { "gravity: [0, 0, -9.81];\nsystem s { }",                     1, 10, "must carry a unit" },
    { "system s {\nc = TSDA, rate: 10;\n}",                        2, 17, "must carry a unit" },

    // a bushing's stiffness and damping (§4.4, D64): a half with no unit is dimensionless (D217)
    { "system s {\nc = bushing, stiffness: [| 1 2 3 ; 4 5 6 N-m/rad |];\n}", 2, 28, "the linear half of 'stiffness' has no unit, so it is dimensionless; it takes one such as N/m (D217)" },
    { "system s {\nc = bushing, damping: [| 1 2 3 N-s/m ; 4 5 6 |];\n}",     2, 40, "the rotational half of 'damping' has no unit, so it is dimensionless; it takes one such as N-m-s/rad (D217)" },
    { "system s {\nc = bushing, stiffness: [| 1 2 3 N/m ; 4 5 6 N-m |];\n}", 2, 40, "the rotational half of 'stiffness' takes dimension L2 M T-2 A-1, as in N-m/rad, and this has dimension L2 M T-2" },
    { "system s {\nc = bushing, stiffness: [| 1 2 3 N-m/rad ; 4 5 6 N/m |];\n}", 2, 28, "the linear half of 'stiffness' takes dimension M T-2" },
    { "system s {\nc = bushing, stiffness: 3 N/m;\n}",                      2, 25, "'stiffness' takes a spatial vector, '[| x y z unit ; x y z unit |]', and this is a scalar" },
    { "system s {\nc = bushing, stiffness: [| 1 2 (3 m) N/m ; 4 5 6 N-m/rad |];\n}", 2, 33, "spatial vector" },

    // units belong to the system (D186)
    { "system s {\nunits: m;\nsystem t { }\n}",                    3, 8,  "the system 't' states no 'units:'; every system names its default units" },
    { "system s {\nx = 1 m;\n}\nsimulation {\nunits: m;\n}",       1, 8,  "the system 's' states no 'units:'" },
    { "system a {\nunits: in;\nsystem b {\nunits: kg;\np = (0, 0, 1);\n}\n}", 5, 5, "no 'units:' default applies to dimension L" },

    // `update:` takes a frequency or a period (D77)
    { "system s {\nunits: m;\n}\nsimulation {\noutputs { update: 10 m; }\n}", 5, 19, "'update' takes a frequency or a period, as in '50 Hz' or '20 ms', and this has dimension L" },
    { "system s {\nunits: m;\n}\nsimulation {\noutputs { update: 10; }\n}",   5, 19, "and this has dimension 1" },
    { "system s {\nunits: m;\n}\nsimulation {\nhorizon: 2 m;\n}",              5, 10, "'horizon' takes dimension T, and this has dimension L" },

    // unit runs, reported where they go wrong
    { "system s {\nx = 5 furlong;\n}",                             2, 7,  "unknown unit 'furlong'" },
    { "system s {\nx = 5 m-x;\n}",                                 2, 9,  "unknown unit 'x'" },
    { "system s {\nx = 5 lb;\n}",                                  2, 7,  "needs an expected dimension" },
    { "system s {\nbodies { b { cg: (0, 0, 0) lb; mass: 1 kg; inertia: diag(1, 1, 1) kg-m2; } }\n}",         2, 28, "fits neither mass nor force" },

    // a point is a length
    { "system s {\np = (0, 0, 0) kg;\n}",                          2, 15, "a point is a length" },

    // the closure table (§3.4)
    { "system s {\na = (0, 0, 0) m;\nb = (0, 0, 1) m;\nc = a + b;\n}", 4, 7, "no operation '+' between point and point (§3.4; use avg or mid, D40)" },
    { "system s {\na = (0, 0, 0) m;\nc = 2 * a;\n}",               3, 7,  "no operation '*' between scalar and point (§3.4; use avg or mid, D40)" },
    { "system s {\na = (0, 0, 0) m;\nb = (0, 0, 1) m;\nc = a \\. b;\n}", 4, 7, "no operation '\\.' between point and point" },
    { "system s {\na = (0, 0, 0) m;\nb = (0, 0, 1) m;\nc = a \\x b;\n}", 4, 7, "no operation '\\x' between point and point" },
    { "system s {\na = (0, 0, 0) m;\nc = -a;\n}",                  3, 5,  "no operation '-' on a point" },
    { "system s {\na = (0, 0, 0) m;\nc = +a;\n}",                  3, 5,  "no operation '+' on a point" },   // as '-' (D191)
    { "system s {\nx = ^2;\n}",                                    2, 5,  "no operation '^' on a scalar" },
    { "system s {\nv = [1, 2] + [3, 4];\n}",                       2, 12, "no operation '+' between list[2] and list[2]" },

    // units that must agree
    { "system s {\nx = 1 m + 1 s;\n}",                             2, 9,  "must agree, and these are L and T" },
    { "system s {\nx = 1 m mod 1 s;\n}",                           2, 9,  "must agree, and these are L and T" },
    { "system s {\nx = 1 m + 1;\n}",                               2, 11, "no 'units:' default applies to dimension L" },
    { "system s {\nx = 1 N + 1;\n}",                               2, 11, "must carry a unit" },

    // a value's meaning is fixed where it's defined
    { "system s {\nx = 5;\nbodies { b { mass: x; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\n}",          3, 20, "'mass' takes dimension M, and this has dimension 1" },

    // properties against the catalog (§4)
    { "system s {\nbodies { b { mass: 10 N; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\n}",               2, 20, "'mass' takes dimension M, and this has dimension L M T-2" },
    { "system s {\nbodies { b { cg: [0, 0, 0] m; mass: 1 kg; inertia: diag(1, 1, 1) kg-m2; } }\n}",          2, 18, "'cg' takes a point, and this is a list[3]" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: (0, 1, 0);\n}", 3, 35, "'axis' takes a vector, and this is a point" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1];\n}", 3, 35, "'axis' takes a vector, and this is a list[2]" },
    { "system s {\nbodies { b { inertia: [[1 0; 0 1]] kg-m2; mass: 1 kg; cg: (0, 0, 0) m; } }\n}", 2, 23, "'inertia' takes a matrix, and this is a grid[2x2]" },

    // functions (§4.1)
    { "system s {\nx = sin(2 * pi);\n}",                           2, 9,  "'sin' takes dimension A here, and this has dimension 1" },
    { "system s {\nx = sin(1);\n}",                                2, 9,  "no 'units:' default applies to dimension A" },
    { "system s {\nx = sin(2 * pi * 0.25 Hz * time);\n}",          2, 9,  "'sin' takes dimension A here, and this has dimension 1" },   // D178
    { "system s {\nx = sqrt(1 m);\n}",                             2, 10, "'sqrt' takes dimension 1 here, and this has dimension L" },
    { "system s {\nx = asin(1 m);\n}",                             2, 10, "'asin' takes dimension 1 here" },
    { "system s {\nx = sin([1, 2, 3] rad);\n}",                    2, 9,  "'sin' takes a scalar here, and this is a list[3]" },
    { "system s {\nx = mid(1);\n}",                                2, 5,  "'mid' takes 2 arguments, and this has 1" },
    { "system s {\nx = sin(1 rad, 2 rad);\n}",                     2, 5,  "'sin' takes 1 argument, and this has 2" },
    { "system s {\nx = min(1);\n}",                                2, 5,  "'min' takes at least 2 arguments, and this has 1" },
    { "system s {\nx = diag(1, 2);\n}",                            2, 5,  "'diag' takes 3 arguments, and this has 2" },
    { "system s {\nx = mid(1, 2);\n}",                             2, 9,  "'mid' takes a point here, and this is a scalar" },
    { "system s {\nx = min(1 m, 1 s);\n}",                         2, 14, "'min' takes dimension L here, and this has dimension T" },
    { "system s {\nx = atan2(1 m, 1 s);\n}",                       2, 16, "'atan2' takes dimension L here, and this has dimension T" },
    { "system s {\nx = abs(1 m) s;\n}",                            2, 14, "a unit can follow only a dimensionless value" },

    // cycles
    { "system s {\na = a;\n}",                                     2, 5,  "'a' is defined in terms of itself" },
    { "system s {\na = b;\nb = a;\n}",                             3, 5,  "'a' is defined in terms of itself" },
    { "system s {\na = b + 1;\nb = c * 2;\nc = -a;\n}",            4, 6,  "'a' is defined in terms of itself" },

    // static values out of domain (D204, D205)
    { "system s {\nunits: m;\nx = asin(2);\n}",                     3, 10, "'asin' takes a value in [-1, 1], and this is 2 (§4.1, D205)" },
    { "system s {\nunits: m;\nk = 3;\nx = acos(-k / 2);\n}",        4, 10, "'acos' takes a value in [-1, 1], and this is -1.5" },
    { "system s {\nunits: m;\nx = asin(1 m);\n}",                   3, 10, "'asin' takes dimension 1 here, and this has dimension L" },
    { "system s {\nunits: m;\nx = atan2(0, 0 mm);\n}",              3, 5,  "'atan2' of (0, 0) has no angle (§4.1, D205)" },
    { "system s {\nunits: m;\nz = 0 m;\nx = atan2(z, z - z);\n}",    4, 5,  "'atan2' of (0, 0) has no angle" },
    { "system s {\nunits: m;\nx = atan2(1 m, 1 s);\n}",             3, 16, "'atan2' takes dimension L here, and this has dimension T" },
    { "system s {\nunits: m;\nN = ^diag(1, 0, 3);\n}",              3, 5,  "this matrix is singular, so '^' has no inverse to take (§3.4, D204)" },
    { "system s {\nunits: m;\nM = [[1 2 3; 2 4 6; 1 1 1]] kg;\nN = ^M;\n}", 4, 5, "this matrix is singular" },

    // orientations and frames (§2.9, D193)
    { "system s {\nunits: m;\nf = <[ <1>, <1> ]>;\n}",               3, 8,  "a frame's first entry is a point, and this is a orientation" },
    { "system s {\nunits: m;\nf = <[ (0, 0, 0), (1, 0, 0) ]>;\n}",   3, 19, "a frame's second entry is a orientation, and this is a point" },
    { "system s {\nunits: m;\no = <| (1, 2, 3), (4, 5, 6), (7, 8, 0), \"OXX\" |>;\n}", 3, 41, "a point triad's tag is 'O' and two different axes" },
    { "system s {\nunits: m;\no = <| (1, 2, 3), (4, 5, 6), (7, 8, 0), \"XYZ\" |>;\n}", 3, 41, "a point triad's tag" },
    { "system s {\nunits: m;\no = <| Z: 6, Y: 3, X: 6 |> m;\n}",      3, 28, "a unit after '|>' is an angle's, and this has dimension L" },
    { "system s {\nunits: m;\no = <| Z: 6 deg, Y: 3, X: 6 |> deg;\n}", 3, 11, "an Euler angle under the unit after '|>' has dimension 1, and this has dimension A" },
    { "system s {\nunits: m;\no = <| Z: 6, Y: 3, X: 6 |>;\n}",        3, 11, "no 'units:' default applies to dimension A" },
    { "system s {\nunits: m;\no = <| 90 m, [1, 2, 4] |>;\n}",         3, 8,  "an axis-angle's first entry has dimension A, and this has dimension L" },
    { "system s {\nunits: m;\no = <| [[1 0; 0 1]] |>;\n}",            3, 8,  "an orientation's matrix is a matrix, and this is a grid[2x2]" },
    { "system s {\nunits: m;\no = <| [1, 0, 0], [0, 1, 0], \"ZX\" |>;\n}", 3, 5, "not implemented yet: a vector diad" },
    { "system s {\nunits: m;\no = <| (1, 2, 3) |>;\n}",               3, 5,  "an orientation is a matrix, a quaternion" },

    // an orientation that is not a rotation (D211, D213)
    { "system s {\nunits: m;\nq = <2>;\n}",                           3, 5,  "this quaternion has length 2, and an orientation's quaternion has length 1 to within 1e-3 (§2.9, D213)" },
    { "system s {\nunits: m;\nq = <0.7; 0 0 0.7>;\n}",                3, 5,  "this quaternion has length 0.98" },
    { "system s {\nunits: m;\nq = <0; 0, 0, 0>;\n}",                  3, 5,  "this quaternion has length 0," },
    { "system s {\nunits: m;\nf = <[ (0, 0, 0), <2> ]>;\n}",          3, 19, "this quaternion has length 2" },
    { "system s {\nunits: m;\no = <| <1; 0, 0, 1> |>;\n}",            3, 8,  "this quaternion has length 1.41421" },
    { "system s {\nunits: m;\no = <| [[1 0 0; 0 1 0; 0 0 -1]] |>;\n}", 3, 8, "this matrix is a reflection, not a rotation: its determinant is negative (§2.9, D213)" },
    { "system s {\nunits: m;\no = <| [[1 0 0; 0 2 0; 0 0 1]] |>;\n}", 3, 8,  "this matrix is not a rotation: MᵀM is off the identity by 3, and an orientation's matrix is orthonormal to within 1e-3" },
    { "system s {\nunits: m;\no = <| [[1 0 0; 0 0 0; 0 0 1]] |>;\n}", 3, 8,  "this matrix is not a rotation: MᵀM is off the identity by 1," },
    { "system s {\nunits: m;\no = <| [[0.8660 -0.5000 0; 0.5000 0.8000 0; 0 0 1]] |>;\n}", 3, 8, "this matrix is not a rotation: MᵀM is off the identity by 0.1" },
    { "system s {\nunits: m;\no = <| 90 deg, [0, 0, 0] |>;\n}",       3, 16, "an axis-angle's axis must not be zero (§2.9, D213)" },
    { "system s {\nunits: m;\na = (1, 2, 3);\no = <| 90 deg, a - a |>;\n}", 4, 16, "an axis-angle's axis must not be zero" },
    { "system s {\nunits: m;\no = <| (0, 0, 0), (1, 0, 0), (2, 0, 0), \"OXY\" |>;\n}", 3, 8, "a point triad's three points must not lie on one line or coincide (§2.9, D213)" },
    { "system s {\nunits: m;\no = <| (0, 0, 0), (0, 0, 0), (0, 1, 0), \"OXY\" |>;\n}", 3, 8, "a point triad's three points must not lie" },
    { "system s {\nunits: m;\nc = (0, 0, 0);\no = <| c, c + [1, 0, 0], c - [3, 0, 0], \"OXY\" |>;\n}", 4, 8, "a point triad's three points must not lie" },

    // ports and components (§4.8, D94)
    { "system s {\nunits: m;\nbodies { b { mass: 1 kg; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; } }\nx = b.nosuch.pos;\n}", 4, 7, "the body 'b' has no placed point or frame 'nosuch'" },
    { "system s {\nunits: m;\nbodies { b { mass: 1 kg; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; } }\nx = b.cg.att;\n}",    4, 10, "a placed point has the ports .pos, .vel and .acc" },
    { "system s {\nunits: m;\nbodies { b { mass: 1 kg; cg: (0, 0, 0); inertia: diag(1, 1, 1) kg-m2; } }\nx = b.cg.pos.w;\n}",  4, 14, "this is a point; only a point or a vector has members" },
    { "system s {\nunits: m;\np = 1;\nx = p.x;\n}",                    4, 7,  "this is a scalar; only a point or a vector has members, .x, .y and .z" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nx = j.disp.pos;\n}", 4, 7, "'j' is a revolute, which has no addressable DOF 'disp'" },
    { "system s {\nunits: m;\nj: spherical, at: (0, 0, 0);\nx = j.angle.pos;\n}", 4, 7, "'j' is a spherical, which has no addressable DOF 'angle'" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nx = j.angle.torque;\n}", 4, 13, ".force and .torque are driver levels" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nx = j.angle;\n}", 4, 5, "a DOF is read through .pos, .vel or .acc" },

    // drivers (§3.7)
    { "system s {\na = 1;\nj.angle.pos <- a;\nj: revolute, at: a, axis: a;\n}", 3, 16, "'j.angle.pos' takes dimension A, and this has dimension 1 (§3.7)" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nj.angle.force <- 1 N;\n}", 4, 9, "a rotational DOF is driven at .pos, .vel, .acc or .torque" },
    { "system s {\nunits: m;\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\nk.disp.torque <- 1 N-m;\n}", 4, 8, "a translational DOF is driven at .pos, .vel, .acc or .force" },
    { "system s {\nunits: m;\nk: prismatic, at: (0, 0, 0), axis: [1, 0, 0];\nk.disp.vel <- [1, 0, 0] m/s;\n}", 4, 15, "a driver's source is a scalar or a map of time, and this is a list[3]" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nj.angle.vel <- 2;\n}", 4, 16, "this value must carry a unit" },
    { "system s {\nunits: m;\nx = 1;\nx <- 2;\n}",                     4, 1,  "not implemented yet: a driver of anything but a joint DOF" },

    // a universal's three points (D209)
    { "system s {\nunits: m;\nj: universal, (0, 0, 0), (1, 0, 0), (2, 0, 0);\n}", 3, 15, "a universal's points c, a and b must not lie on one line; a joint whose shafts are straight at assembly uses 'frame:' (§4.3, D209)" },
    { "system s {\nunits: m;\nc = (1, 1, 1);\nj: universal, c, c, (0, 1, 0);\n}", 4, 15, "must not lie on one line" },
    { "system s {\nunits: m;\nj: universal, (0, 0, 0), (1, 0, 0), 3;\n}", 3, 37, "a universal's positional items are points, and this is a scalar" },
    { "system s {\nunits: m;\nj: universal, frame: (0, 0, 0);\n}",    3, 22, "'frame' takes a frame, and this is a point" },
    { "system s {\nunits: m;\nj: distance, (0, 0, 0), 3;\n}", 3, 25, "a distance's positional items are points, and this is a scalar" },

    // maps (§4.6, D160)
    { "system s {\nunits: m;\nq = map { in x: [0, 2, 1]; out y: [1, 2, 3]; }\n}", 3, 17,
      "an 'in' axis is strictly increasing, and entry 3 of this one is not above entry 2 (§4.6)" },
    { "system s {\nunits: m;\nq = map { in x: [0, 1, 1] s; out y: [1, 2, 3]; }\n}", 3, 17, "entry 3 of this one is not above entry 2" },
    { "system s {\nunits: m;\nt = [1, 0];\nq = map { in x: t; out y: [1, 2]; }\n}", 4, 17, "entry 2 of this one is not above entry 1" },
    { "system s {\nunits: m;\nq = map { in x: 3; out y: [1, 2, 3]; }\n}", 3, 17, "an 'in' axis takes a 1-D list, and this is a scalar (§4.6)" },
    { "system s {\nunits: m;\nq = map { in x: [0, 1]; out y: [1, 2, 3]; }\n}", 3, 32,
      "this map's one axis has 2 entries, so its 'out' is a list[2], and this is a list[3] (§4.6)" },
    { "system s {\nunits: m;\nq = map { in x: [0, 1]; out y: [[1, 2; 3, 4]]; }\n}", 3, 32, "so its 'out' is a list[2], and this is a grid[2x2]" },
    { "system s {\nunits: m;\nq = map { in x: [0, 1]; in z: [0, 1, 2]; out y: [[1, 2; 3, 4; 5, 6]]; }\n}", 3, 49,
      "this map's axes have 2 and 3 entries, so its 'out' is a grid[2x3], rows along the first axis, and this is a grid[3x2] (§4.6, D160)" },
    { "system s {\nunits: m;\nq = map { in x: [0, 1]; in z: [0, 1]; out y: [1, 2]; }\n}", 3, 46, "so its 'out' is a grid[2x2]" },
    { "system s {\nunits: m;\nq = map { in x: [0, 1]; in z: [0, 1]; in w: [0, 1]; out y: [1, 2]; }\n}", 3, 39, "not implemented yet: a map over 3 or more axes" },
    // a map bound bare with `<-` is a map of time (§3.8, D95)
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nq = map { in x: [0, 1] s; out a: [0, 1] deg; }\nj.angle.pos <- q;\n}", 5, 16,
      "a map bound bare with '<-' is fed only the global time, so its one 'in' axis is 'time'; nothing feeds 'x' of 'q' (§3.8, D95)" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nq = map { in time: [0, 1] s; in x: [0, 1]; out a: [[0, 1; 2, 3]] deg; }\nj.angle.pos <- q;\n}", 5, 16,
      "nothing feeds 'x' of 'q'" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nq = map { in throttle: [0, 1]; in rpm: [0, 1]; out a: [[0, 1; 2, 3]] deg; }\nj.angle.pos <- q;\n}", 5, 16,
      "nothing feeds 'throttle', 'rpm' of 'q'" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nq = map { in time: [0, 1]; out a: [0, 1] deg; }\nj.angle.pos <- q;\n}", 5, 16,
      "a map bound bare with '<-' feeds its 'time' axis the global time, so the axis is in time units, and the one of 'q' has dimension 1 (§3.8, D95)" },
    { "system s {\nunits: m;\nj: revolute, at: (0, 0, 0), axis: [0, 1, 0];\nq = map { in time: [0, 1] s; out a: [0, 1] m; }\nj.angle.pos <- q;\n}", 5, 16,
      "'j.angle.pos' takes dimension A, and this has dimension L (§3.7)" },

    // bracket entries
    { "system s {\nx = (0, [1, 2, 3], 0);\n}",                     2, 9,  "the entries of a point are scalars" },
    { "system s {\nx = [ [1, 2, 3], 4];\n}",                       2, 7,  "the entries of a list are scalars" },

    // the driveline (§4.5)
    { "system s {\nunits: m, kg, s;\nq = map { in t: [0, 1]; out T: [0, 1] N-m; }\ne: " TEST_ENGINE "\n}", 4, 21, "an engine's torque map has two 'in' axes, one dimensionless" },
    { "system s {\nunits: m, kg, s;\nq = map { in t: [0, 1]; in w: [0, 1] Hz; out T: [[0, 1 ; 0, 1]] N-m; }\ne: " TEST_ENGINE "\n}", 4, 21,
      "and 'q' has 2, with 1 dimensionless and 0 an angular speed (§4.5, D160)" },
    { "system s {\nunits: m, kg, s;\nq = map { in t: [0, 1]; in w: [0, 1] rpm; out T: [[0, 1 ; 0, 1]] N; }\ne: " TEST_ENGINE "\n}", 4, 21, "'torque' takes dimension L2 M T-2" },
    { "system s {\nunits: m, kg, s;\nq = 3 N-m;\ne: " TEST_ENGINE "\n}",       4, 21, "'torque' takes a map, and this is a scalar" },
    { "system s {\nunits: m, kg, s;\ng: transmission { ratios: { 1: 2 m; } axis: [1, 0, 0]; " TEST_CASE " }\n}", 3, 32, "'ratio' takes dimension 1, and this has dimension L" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\nx = g.crank.speed;\n}", 4, 7,  "the transmission 'g' has no port 'crank' (§4.5)" },
    { "system s {\nunits: m, kg, s;\nd: differential { ratio: 4; bias: 3 N; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }\n}", 3, 35,
      "'bias' takes dimension L2 M T-2, and this has dimension L M T-2" },
    { "system s {\nunits: m, kg, s;\nd: differential { ratio: 4 m; axis: [1, 0, 0]; output_axis: [0, 1, 0]; " TEST_CASE " }\n}", 3, 26,
      "'ratio' takes dimension 1, and this has dimension L" },
    { "system s {\nunits: m, kg, s;\nd: differential { ratio: 4; axis: [1, 0, 0]; output_axis: 1; " TEST_CASE " }\n}", 3, 59, "'output_axis' takes a vector" },
    { "system s {\nunits: m, kg, s;\nd: " TEST_DIFF "\nx = d.output.speed;\n}", 4, 7, "the differential 'd' has no port 'output' (§4.5)" },
    { "system s {\nunits: m, kg, s;\nk = map { in s: [0]; out f: [10] rpm; }\nr = map { in s: [0]; out g: [1]; }\nc: " TEST_TC( "" ) "\n}", 5, 33,
      "'capacity' takes dimension L-1 M(-1/2) A, and this has dimension T-1 A" },
    { "system s {\nunits: m, kg, s;\nk = map { in s: [0] rpm; out f: [10] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0]; out g: [1]; }\nc: " TEST_TC( "" ) "\n}", 5, 33,
      "'capacity' takes a map over one dimensionless 'in' axis, the speed ratio, and 'k' has one with a dimension (§4.5, D58)" },
    { "system s {\nunits: m, kg, s;\nk = map { in s: [0]; out f: [10] rad/s-N^0.5-m^0.5; }\nr = map { in s: [0, 1]; in t: [0, 1]; out g: [[1, 1 ; 1, 1]]; }\nc: " TEST_TC( "" ) "\n}", 5, 50,
      "'torque_ratio' takes a map over one dimensionless 'in' axis, the speed ratio, and 'r' has more than one" },
    { "system s {\nunits: m, kg, s;\n" TEST_TC_MAPS "\nc: " TEST_TC( "" ) "\nx = c.output.speed;\n}", 5, 7, "the torque_converter 'c' has no port 'output' (§4.5)" },
    // friction devices (D74, D229, D230)
    { "system s {\nunits: m, kg, s;\nb: brake, capacity: 3 N;\n}", 3, 21, "'capacity' takes dimension L2 M T-2, and this has dimension L M T-2" },
    { "system s {\nunits: m, kg, s;\n" TEST_TC_MAPS "\nc: " TEST_TC( "lockup: { capacity: 3 rpm; } " ) "\n}", 4, 73, "'capacity' takes dimension L2 M T-2, and this has dimension T-1 A" },
    { "system s {\nunits: m, kg, s;\nb: brake, capacity: 3 N-m;\nb.cmd <- 1 N-m;\n}", 4, 10, "'b.cmd' takes a scalar of dimension 1, and this is a scalar of dimension L2 M T-2 (§3.7, §4.5)" },
    { "system s {\nunits: m, kg, s;\nc: clutch, capacity: 3 N-m;\nx = c.a.speed;\n}", 4, 5, "'c.a' has no speed to read: a port's speed is relative to its component's case, and a clutch has none; read the port of what this one joins (§4.8, D229)" },
    { "system s {\nunits: m, kg, s;\nb: brake, capacity: 3 N-m;\nx = b.cmd;\n}", 4, 5, "not implemented yet: reading 'b.cmd', a signal input" },
    { "system s {\nunits: m, kg, s;\nc: clutch, capacity: 3 N-m;\nc.a <- 1;\n}", 4, 1, "'c.a' is a rotational port, and '<-' binds only a signal input (§3.7)" },
    { "system s {\nunits: m, kg, s;\n" TEST_TC_MAPS "\nc: " TEST_TC( "" ) "\nc.lockup <- 1;\n}", 5, 3, "the torque_converter 'c' has the port 'lockup' only with a 'lockup:' block, and it has none (§4.5, D74)" },
    { "system s {\nunits: m, kg, s;\n" TEST_TC_MAPS "\nc: " TEST_TC( "" ) "\nc.lockup <- true;\n}", 5, 3, "the torque_converter 'c' has the port 'lockup' only with a 'lockup:' block" },

    { "system s {\nunits: m, kg, s;\nx = 1 m / 0, default: 1 s;\n}", 3, 23, "'default:' stands in for a value of dimension L, and this has dimension T (§3.8, D73)" },
    { "system s {\nunits: m, kg, s;\nx = 1 / 0, default: [0, 0, 1];\n}", 3, 21, "'default:' takes a scalar, as its value is, and this is a list[3] (§3.8, D73)" },
    { "system s {\nunits: m, kg, s;\nx = [0, 0, 1], default: [0, 0, 1];\n}", 3, 25, "not implemented yet: 'default:' for a list[3]; only a scalar takes one" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\nx = g.input;\n}",  4, 5,  "the rotational port 'g.input' is read through .speed" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\nx = g.input.pos;\n}", 4, 13, "the rotational port 'g.input' is read through .speed" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\nx = g.case;\n}",   4, 5,  "a body is never read directly; read a port of its placed geometry, as in g.case.cg.pos" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\nx = g.gear;\n}",   4, 5,  "not implemented yet: reading 'g.gear', a signal input" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\ng.gear <- 5;\n}",  4, 11, "'5' is not a gear of 'g', whose 'ratios' has no such label (§3.8, D59)" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\na = 1;\ng.gear <- a;\n}", 5, 11, "not implemented yet: a gear that is neither one of the labels of 'g', written out, nor a shift_logic's" },
    { "system s {\nunits: m, kg, s;\ng: " TEST_GEARBOX "\ng.input <- 1;\n}", 4, 1,  "'g.input' is a rotational port, and '<-' binds only a signal input (§3.7)" },
    { "system s {\nunits: m, kg, s;\n" TEST_TORQUE_MAP "\ne: " TEST_ENGINE "\ne.throttle <- 1 m;\n}", 5, 15, "'e.throttle' takes a scalar of dimension 1, and this is a scalar of dimension L" },
    { "system s {\nu: open;\nu <- 1;\n}",                      3, 1,  "'u' is marked 'open' and also bound in the same scope (§3.8, D80)" },

    // not implemented yet
    { "system s {\nunits: m;\ny = 1 m;\nx = (y, 0, 0);\n}",        4, 6,  "not implemented yet: an entry with a dimension" },
    { "system s {\nbodies { b { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nx = b;\n}",                   3, 5,  "a body is never read directly; read a port of its placed geometry, as in b.cg.pos (§4.8, D94)" },
    { "system s {\nx = world;\n}",                                 2, 5,  "not implemented yet: 'world' used as a value" },
    { "system s {\nbodies { b { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nx = b.cg;\n}",                3, 5,  "a placed point is read through its ports, as in .pos (§4.8)" },
    { "system s {\na = 1;\nsignals { a; }\n}",                     3, 11, "not implemented yet: the type of a bare reference" },

    // controllers: bases, guards, states and thresholds (§3.9, §4.7)
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when x -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 130, "a guard is true or false, and this is a number; compare it, as in 'speed > 1200' (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when 1 > 2 -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 130, "a comparison in a guard reads at least one input, and this has two constants (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when 1 -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 130, "a guard is true or false, and this is a number; compare it, as in 'speed > 1200' (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when x + 1 -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 130, "a guard is a comparison, as 'speed > 1200', or a 'bool' input (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when x + 1 > 2 -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 130, "not implemented yet: arithmetic in a guard; each side of a comparison is an input or a number, so compute it in 'signals' and bind it to an input (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when x > w -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 134, "the input 'x' has dimension 1, and this has dimension T-1 A (§4.7, D79)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when w > 3 m -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 134, "the input 'w' has dimension T-1 A, and this has dimension L (§4.7, D79)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when on > true -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 133, "'bool's are compared only with '==' and '!=' (§3.4)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when on == 1 -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 133, "this compares a 'bool' with a number (§3.4, §4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when x == true -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 132, "this compares a 'bool' with a number (§3.4, §4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when not x -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 134, "a guard is true or false, and this is a number; compare it, as in 'speed > 1200' (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1; when x > 1 and w -> b; } b { y: false; z: 2 cm; } } }\n}", 3, 140, "a guard is true or false, and this is a number; compare it, as in 'speed > 1200' (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y: mph; } update: 10 Hz; initial: a; states { a { y: 1; } } }\n}", 3, 23, "unknown unit 'mph' (D146)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y: rpm; } update: 10 Hz; initial: a; states { a { y: 1 m; } } }\n}", 3, 73, "the output 'y' has dimension T-1 A, and this has dimension L (§4.7, D79)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y; } update: 10 Hz; initial: a; states { a { y: [1, 2]; } } }\n}", 3, 68, "the output 'y' takes a number, and this is a list[2] (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y: s; } update: 10 Hz; initial: a; states { a { y: time; } } }\n}", 3, 71, "a state gives 'y' a constant, and this isn't known before the run (§4.7, D78)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y; } update: 10; initial: a; states { a { y: 1; } } }\n}", 3, 33, "'update' takes a frequency or a period, as in '50 Hz' or '20 ms', and this has dimension 1 (D77)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y; } update: continuous; initial: a; states { a { y: 1; } } }\n}", 3, 33, "this controller is sampled, so its 'update:' takes a frequency or a period, as in '50 Hz' or '20 ms', and not 'continuous' (§4.7, D77)" },
    { "system s {\nunits: m, kg;\nf: fsm { outputs { y; } update: 10 Hz; initial: a; states { a { y: f.y; } } }\n}", 3, 68, "'f' is defined in terms of itself" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nf.x <- 1 m;\n}", 4, 8, "'f.x' takes a scalar of dimension 1, and this is a scalar of dimension L (§3.7, §4.5)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nf.w <- 1;\n}", 4, 8, "this value must carry a unit: a value of dimension T-1 A takes no default (D147)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nf.on <- f.z;\n}", 4, 9, "'f.on' takes a 'bool', and this is a scalar (§4.7, D234)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nf.x <- f.y;\n}", 4, 8, "'f.x' takes a scalar of dimension 1, and this is a bool of dimension 1 (§3.7, §4.5)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nf.z <- 1 m;\n}", 4, 1, "'f.z' is an output, and '<-' binds only a signal input (§3.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nq = f.x;\n}", 4, 5, "not implemented yet: reading 'f.x', a signal input" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nq = f.y + 1;\n}", 4, 9, "there is no operation '+' between bool and scalar (§3.4)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nq = f.z.x;\n}", 4, 5, "'f.z' is a signal, which has no members (§4.7)" },
    { "system s {\nunits: m, kg;\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\nq = f.k;\n}", 4, 7, "the fsm 'f' has no port 'k' (§4.5)" },
    { "system s {\nunits: m, kg;\nc: shift_logic { speed: rpm; up: [1, 2]; down: [1]; update: 10 Hz; }\n}", 3, 48, "'up:' has 2 and 'down:' has 1; each takes one threshold between each pair of gears, so G-1 for G gears (§4.7, D68)" },
    { "system s {\nunits: m, kg;\nc: shift_logic { speed: rpm; up: []; down: []; update: 10 Hz; }\n}", 3, 44, "'up:' has 0 and 'down:' has 0; each takes one threshold between each pair of gears, so G-1 for G gears (§4.7, D68)" },
    { "system s {\nunits: m, kg;\nc: shift_logic { speed: rpm; up: [10, 20]; down: [20, 15]; update: 10 Hz; }\n}", 3, 50, "in gear 2, the downshift is at 20 and the upshift at 20, so both could be due at one speed; the downshift must be the slower (§4.7, D233)" },
    { "system s {\nunits: m, kg;\nc: shift_logic { speed: rpm; up: [10, 20] m; down: [5, 15]; update: 10 Hz; }\n}", 3, 34, "'up:' takes speeds in the 'speed:' basis, which has dimension T-1 A, and this has dimension L (§4.7, D79)" },
    { "system s {\nunits: m, kg;\nc: shift_logic { speed: rpm; up: 10; down: 5; update: 10 Hz; }\n}", 3, 34, "'up' takes a list, and this is a scalar (§4)" },
    { "system s {\nunits: m, kg;\nlim = map { in throttle: [0, 1]; out w: [1, 2] rpm; }\nc: shift_logic { speed: rpm; up: lim; down: [5]; update: 10 Hz; }\n}", 4, 34, "not implemented yet: thresholds that vary, as with the throttle; 'up:' takes a list of speeds (§4.7, D81)" },
    { "system s {\nunits: m, kg;\nq: open;\nc: shift_logic { speed: rpm; up: [q]; down: [5]; update: 10 Hz; }\n}", 4, 34, "'up:' takes constants, known before the run (§4.7)" },
    { "system s {\nunits: m, kg;\nc: shift_logic { speed: rpm; up: [10]; down: [5]; update: continuous; }\n}", 3, 59, "this controller is sampled, so its 'update:' takes a frequency or a period, as in '50 Hz' or '20 ms', and not 'continuous' (§4.7, D77)" },
    { "system s {\nunits: m, kg;\ng: transmission { ratios: { 1: 4; 2: 2; R: -3; } capacity: 10 N-m; axis: [1, 0, 0]; case: { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nc: shift_logic { speed: rpm; up: [10, 20]; down: [5, 15]; update: 10 Hz; }\ng.gear <- c.gear;\n}", 5, 11, "this picks among gears 1 to 3, and the 'ratios' of 'g' has no gear 3 (§4.7, D81)" },
    { "system s {\nunits: m, kg;\ng: transmission { ratios: { 1: 4; 2: 2; R: -3; } axis: [1, 0, 0]; case: { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nc: shift_logic { speed: rpm; up: [10]; down: [5]; update: 10 Hz; }\ng.gear <- c.gear;\n}", 5, 11, "'g' changes gear during the run, so it needs a 'capacity:', the most torque it passes at its input: a new gear slips at that until the speeds fit it (§4.5, D232)" },
    { "system s {\nunits: m, kg;\ng: transmission { ratios: { 1: 4; 2: 2; R: -3; } axis: [1, 0, 0]; case: { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nc: shift_logic { speed: rpm; up: [10]; down: [5]; update: 10 Hz; }\ng.gear <- c.speed;\n}", 5, 11, "not implemented yet: reading 'c.speed', a signal input" },
    { "system s {\nunits: m, kg;\ng: transmission { ratios: { 1: 4; 2: 2; R: -3; } axis: [1, 0, 0]; case: { mass: 1 kg; cg: (0, 0, 0) m; inertia: diag(1, 1, 1) kg-m2; } }\nf: fsm { inputs { x; w: rpm; on: bool; } outputs { y: bool; z: mm; } update: 10 Hz; initial: a; states { a { y: true; z: 1;  } b { y: false; z: 2 cm; } } }\ng.gear <- f.y;\n}", 5, 11, "not implemented yet: a gear that is neither one of the labels of 'g', written out, nor a shift_logic's" },

    // a pid's bases, gains and limits (§4.7, D79, D235, D236), and an open signal that the experiment binds (D80)
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1 m; ki: 2; kd: 0; update: 10 Hz; }\n}", 4, 14, "'kp' takes dimension 1, and this has dimension L (§3.5)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nq: open;\nc: pid { kp: q; ki: 2; kd: 0; update: 10 Hz; }\n}", 5, 14, "'kp:' takes a constant, known before the run (§4.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0.1; update: continuous; }\n}", 4, 28, "a 'continuous' pid has no samples to take a slope from, so its 'kd:' is 0; sample it, as with 'update: 100 Hz;', or drop the derivative (§4.7, D236)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; limits: 3; update: 10 Hz; }\n}", 4, 39, "'limits:' takes a range, as in '0 .. 1' (§4.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; limits: 2 .. 1; update: 10 Hz; }\n}", 4, 39, "'limits:' runs from the lower limit to the higher, and this runs from 2 to 1 (§4.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; limits: 1 .. 1; update: 10 Hz; }\n}", 4, 39, "'limits:' runs from the lower limit to the higher, and this runs from 1 to 1 (§4.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; limits: 0 .. 1 m; output: N; update: 10 Hz; }\n}", 4, 44, "'limits:' is in the 'output:' basis, which has dimension L M T-2, and this has dimension L (§4.7, D79)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nq: open;\nc: pid { kp: 1; ki: 2; kd: 0; limits: 0 .. q; update: 10 Hz; }\n}", 5, 44, "'limits:' takes constants, known before the run (§4.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 3; }\n}", 4, 39, "'update' takes a frequency or a period, as in '50 Hz' or '20 ms', and this has dimension 1 (D77)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; input: rpm; update: 10 Hz; }\nc.input <- 1 m;\nc.setpoint <- 1 rpm;\n}", 5, 12, "'c.input' takes a scalar of dimension T-1 A, and this is a scalar of dimension L (§3.7, §4.5)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; input: rpm; update: 10 Hz; }\nc.input <- 1 rpm;\nc.setpoint <- 1;\n}", 6, 15, "this value must carry a unit: a value of dimension T-1 A takes no default (D147)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 10 Hz; }\nx = c.output + 1 m;\n}", 5, 14, "the units of '+' must agree, and these are 1 and L (§3.4)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 10 Hz; }\nc.output <- 1;\n}", 5, 1, "'c.output' is an output, and '<-' binds only a signal input (§3.7)" },
    { "system s {\nunits: m, kg, s;\naxes: FLU;\nc: pid { kp: 1; ki: 2; kd: 0; update: 10 Hz; }\nx = c.input;\n}", 5, 5, "not implemented yet: reading 'c.input', a signal input" },
    { "system s {\nu: open;\n}\nsimulation {\nu <- 1 m;\n}", 5, 6, "the open signal 'u' takes a dimensionless scalar, and this is a scalar of dimension L (§3.8, D80, D217)" },
    { "system s {\nu: open;\n}\nsimulation {\nu <- [1, 2, 3];\n}", 5, 6, "the open signal 'u' takes a dimensionless scalar, and this is a list[3] of dimension 1 (§3.8, D80, D217)" },

    // tires and the ground (§4.9, §4.10)
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", "pressure: 240 N; unloaded_radius: 450 mm; section_width: 300 mm; " TEST_TIRE_BELT TEST_TIRE_WALL TEST_TIRE_TREAD, "" ), 4, 44,
      "'pressure' takes dimension L-1 M T-2, and this has dimension L M T-2" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE_SIZE TEST_TIRE_BELT TEST_TIRE_WALL "tread: { shear_stiffness: [6, 5] N/m2; } ", "" ), 4, 288,
      "'shear_stiffness' takes dimension L-2 M T-2, and this has dimension L-1 M T-2" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE, "t.Fz <- 1 N;" ), 6, 1,
      "'t.Fz' is a measurement, and '<-' binds only a signal input (§3.7)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE, "x = t.Fz.pos;" ), 6, 10,
      "'t.Fz' is a scalar, which has no members (§4.8)" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE, "x = t.grip;" ), 6, 7,
      "the tire_ombd 't' has no port 'grip'" },
    { TEST_BASIC_RIG( "", "x = t.slide_fraction;" ), 6, 7,
      "'t' is a basic tire, which has no contact patch, so it has no 'slide_fraction'; only a 'tire_ombd' reports that (§4.8, D263)" },
    { TEST_BASIC_RIG( "", "x = t.grip;" ), 6, 7, "the tire 't' has no port 'grip'" },
    { TEST_BASIC_RIG( "lateral: { trail: [1, 2] kg; } ", "" ), 4, 47, "'trail' takes dimension L, and this has dimension M (§3.5)" },
    { TEST_BASIC_RIG( "lateral: { peak: 1; } ", "" ), 4, 46, "'peak' takes a list, and this is a scalar" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE, "x = t.contact;" ), 6, 5,
      "not implemented yet: reading the frame 't.contact'" },
    { TEST_TIRE_RIG( "", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE, "x = t.Fz + 1 m;" ), 6, 10,
      "the units of '+' must agree, and these are L M T-2 and L (§3.4)" },
    { TEST_TIRE_RIG( "q = map { in x: [-150, 150] mm; out drop: [0, 1] mm; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "profile: q; ", "" ), 5, 312,
      "'profile' takes a map with 'in y:', the distance to the side of the tire's middle, and 'out drop:', how much less the radius is there, both lengths; 'q' isn't one (§4.9, D111)" },
    // a run-flat insert (D247): a force over how far the tire is squashed
    { TEST_TIRE_RIG( "q = map { in squash: [0, 100] mm; out force: [0, 5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "'insert' takes a map with 'in deflection:', how far the tire is squashed, a length, and 'out force:', how hard its insert pushes back; 'q' isn't one (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100] N; out force: [0, 5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "'insert' takes a map with 'in deflection:', how far the tire is squashed, a length, and 'out force:', how hard its insert pushes back; 'q' isn't one (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100] mm; out push: [0, 5] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "'insert' takes a map with 'in deflection:', how far the tire is squashed, a length, and 'out force:', how hard its insert pushes back; 'q' isn't one (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100] mm; in y: [0, 1] mm; out force: [[0, 5 ; 0, 5]] N; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "'insert' takes a map with 'in deflection:', how far the tire is squashed, a length, and 'out force:', how hard its insert pushes back; 'q' isn't one (§4.9, D247)" },
    { TEST_TIRE_RIG( "q = map { in deflection: [0, 100] mm; out force: [0, 5] mm; }\n", TEST_GROUND, "(0, 0, 0.45)", TEST_TIRE "insert: q; ", "" ), 5, 311,
      "'insert' takes dimension L M T-2, and this has dimension L (§3.5)" },
    // uneven ground (D246): its axes are named, and all of it is lengths
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; out z: [0, 1] m; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 3, 85,
      "a map for a surface's 'z' has 'in x:' and 'in y:', places on the ground, and an 'out' that is its height there, all three lengths; 'q' isn't one (§4.10, D246)" },
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; in w: [0, 1] m; out z: [[0, 1 ; 2, 3]] m; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 3, 85,
      "a map for a surface's 'z' has 'in x:' and 'in y:', places on the ground, and an 'out' that is its height there, all three lengths; 'q' isn't one (§4.10, D246)" },
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; in y: [0, 1] s; out z: [[0, 1 ; 2, 3]] m; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 3, 85,
      "a map for a surface's 'z' has 'in x:' and 'in y:', places on the ground, and an 'out' that is its height there, all three lengths; 'q' isn't one (§4.10, D246)" },
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; in y: [0, 1] m; out z: [[0, 1 ; 2, 3]] N; }\n", "surface: { z: q; mu: 1; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 3, 85,
      "a map for a surface's 'z' has 'in x:' and 'in y:', places on the ground, and an 'out' that is its height there, all three lengths; 'q' isn't one (§4.10, D246)" },
    { TEST_TIRE_RIG( "q = map { in x: [0, 1] m; in y: [0, 1] m; out mu: [[0, 1 ; 1, 1]]; }\n", "surface: { z: 0; mu: q; }", "(0, 0, 0.45)", TEST_TIRE, "" ), 3, 92,
      "not implemented yet: a surface whose 'mu' varies from place to place; it takes one value (§4.10, D91)" },

    // a damper's curve (D245): its axes are told apart by their units
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in t: [0, 1] s; out f: [0, 1] N; }\nc: TSDA, damping: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 19,
      "a map for 'damping' has an 'in' axis that is a speed, how fast p1 and p2 move apart, and may have a second that is the length between them; 'q' has 1, with 0 a speed and 0 a length (§4.4, D245)" },
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in l: [0, 1] m; out f: [0, 1] N; }\nc: TSDA, damping: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 19,
      "a map for 'damping' has an 'in' axis that is a speed, how fast p1 and p2 move apart, and may have a second that is the length between them; 'q' has 1, with 0 a speed and 1 a length (§4.4, D245)" },
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in v: [0, 1] m/s; in w: [0, 1] m/s; out f: [[0, 1 ; 2, 3]] N; }\nc: TSDA, damping: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 19,
      "a map for 'damping' has an 'in' axis that is a speed, how fast p1 and p2 move apart, and may have a second that is the length between them; 'q' has 2, with 2 a speed and 0 a length (§4.4, D245)" },
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in v: [0, 1] m/s; in w: [0, 1] rad; out f: [[0, 1 ; 2, 3]] N; }\nc: TSDA, damping: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 19,
      "a map for 'damping' has an 'in' axis that is a speed, how fast p1 and p2 move apart, and may have a second that is the length between them; 'q' has 2, with 1 a speed and 0 a length (§4.4, D245)" },
    { "system s {\nunits: m;\naxes: FLU;\nq = map { in v: [0, 1] m/s; out f: [0, 1] N-s/m; }\nc: TSDA, damping: q, p1: (0, 0, 0), p2: (0, 0, 1);\n}", 5, 19,
      "a map for 'damping' has a force as its 'out', and that of 'q' has dimension M T-1 (§4.4, D245)" },
};

static void test_typeErrorCases( void )
{
    ut_beginModule( "Type errors" );
    for ( uint32_t i = 0 ; i < sizeof( typeErrorCases ) / sizeof( typeErrorCases[0] ) ; i++ )
    {
        TypeErrorCase *kase = &typeErrorCases[i];

        char shown[256];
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
        bool      loaded  = tryLoadModel( units, count, &model, &error );
        bool      checked = loaded && tryCheckTypes( &model, &error );
        bool      pass    = loaded && !checked
                         && error.unit == 0
                         && error.line == kase->line
                         && error.col  == kase->col
                         && strstr( error.message, kase->fragment ) != NULL;

        ut_reportTestResult( pass, "%s  at %u:%u", shown, kase->line, kase->col );
        if ( checked )    printf( "        checked without error\n" );
        else if ( !pass ) printf( "        %s %u:%u: %s\n", loaded ? "got" : "failed to load at", error.line, error.col, error.message );

        if ( loaded ) Model_free( &model );
        test_freeUnits( units, count );
    }
    ut_endModule();
}

//////////////////////////////////////////////////////////////////////////////
// Golden dump
//////////////////////////////////////////////////////////////////////////////

// Check `examplesDir/name.ombd` and compare its dump with `goldenDir/name.types`.
static void test_goldenTypes( const char *examplesDir, const char *goldenDir, const char *name )
{
    char modelPath[1024];
    char goldenPath[1024];
    snprintf( modelPath,  sizeof( modelPath ),  "%s/%s.ombd",  examplesDir, name );
    snprintf( goldenPath, sizeof( goldenPath ), "%s/%s.types", goldenDir,   test_fileName( name ) );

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
            bool      loaded = tryLoadModel( &unit, 1, &model, &error );
            if ( loaded && tryCheckTypes( &model, &error ) )
            {
                uint32_t size = Model_formatTypes( &model, NULL, 0 );
                dump = (char *)malloc( (size_t)size + 1 );
                Model_formatTypes( &model, dump, size + 1 );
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
    ut_reportTestResult( pass, "%s.ombd matches %s.types", name, name );

    free( dump );
    if ( haveModel )  Source_free( &source );
    if ( haveGolden ) Source_free( &golden );
}

//////////////////////////////////////////////////////////////////////////////
// All type tests
//////////////////////////////////////////////////////////////////////////////

void types_ut( const char *examplesDir, const char *goldenDir )
{
    test_binaryClosure();
    test_typeCases();
    test_typeErrorCases();

    ut_beginModule( "Golden types" );
    test_goldenTypes( examplesDir, goldenDir, "Pendulum" );
    test_goldenTypes( examplesDir, goldenDir, "SliderCrank" );
    test_goldenTypes( examplesDir, goldenDir, "SpringMass" );
    test_goldenTypes( examplesDir, goldenDir, "SpinUp" );
    test_goldenTypes( examplesDir, goldenDir, "EngineMount" );
    test_goldenTypes( examplesDir, goldenDir, "OpenDiff" );
    test_goldenTypes( examplesDir, goldenDir, "TorqueConverter" );
    test_goldenTypes( examplesDir, goldenDir, "ClutchBrake" );
    test_goldenTypes( examplesDir, goldenDir, "AutoShift" );
    test_goldenTypes( examplesDir, goldenDir, "SpeedHold" );
    test_goldenTypes( examplesDir, goldenDir, "wheeled/tire_slope" );
    test_goldenTypes( examplesDir, goldenDir, "wheeled/hmmwv" );
    test_goldenTypes( examplesDir, goldenDir, "wheeled/rear_suspension" );
    test_goldenTypes( examplesDir, goldenDir, "wheeled/bump_rig" );
    test_goldenTypes( examplesDir, goldenDir, "wheeled/m1037_course" );
    ut_endModule();
}
