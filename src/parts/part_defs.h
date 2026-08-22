/* part_defs.h -- the parts catalogue.
 *
 * Every part type in Enginr is one row in the table in part_table.c. A row
 * says what the part is called, what knobs it exposes, where it can connect
 * to other parts, and what shapes to draw. There is no per-part code.
 *
 * Sizes are authored in millimetres and angles in degrees, because that is
 * how engine parts are actually specified. The renderer scales to scene
 * units (MM_TO_WORLD) at draw time.
 *
 * Anything that depends on a parameter -- the throw radius of a crank
 * follows its stroke, the length of a rod follows its centre distance -- is
 * written as a small linear expression over that parameter (see Expr), so
 * the geometry and the mount points track the sliders live.
 */
#ifndef ENGINR_PART_DEFS_H
#define ENGINR_PART_DEFS_H

#include "enginr.h"
#include "raylib.h"

#define PART_MAX_PARAMS 12
#define PART_MAX_MOUNTS 12
#define PART_MAX_PRIMS  14

/* ---------------------------------------------------------------- values */

/* A dimension that follows the sliders.
 *
 *     value = k + ca*p[a] + cb*p[b] + cm*p[m1]*p[m2]
 *
 * That is enough for everything the catalogue needs: plain constants
 * ("18 mm"), a scaled parameter ("half the stroke"), a sum of two
 * ("bore plus twice the wall thickness") and one product ("bore spacing
 * times cylinder count"). Unused terms carry an index of -1.
 */
typedef struct Expr {
    float k;
    int   a;  float ca;
    int   b;  float cb;
    int   m1, m2; float cm;
} Expr;

#define EC(v)                  { (float)(v), -1, 0.0f, -1, 0.0f, -1, -1, 0.0f }
#define EP(i, cc)              { 0.0f, (i), (float)(cc), -1, 0.0f, -1, -1, 0.0f }
#define EKP(v, i, cc)          { (float)(v), (i), (float)(cc), -1, 0.0f, -1, -1, 0.0f }
#define E2(v, i, ci, j, cj)    { (float)(v), (i), (float)(ci), (j), (float)(cj), -1, -1, 0.0f }
#define EPP(i, j, cc)          { 0.0f, -1, 0.0f, -1, 0.0f, (i), (j), (float)(cc) }
#define EKPP(v, i, j, cc)      { (float)(v), -1, 0.0f, -1, 0.0f, (i), (j), (float)(cc) }
#define E2P(v, i, ci, j, k2, cc) { (float)(v), (i), (float)(ci), -1, 0.0f, (j), (k2), (float)(cc) }

/* ------------------------------------------------------------ parameters */

typedef enum ParamType {
    PARAM_FLOAT = 0,
    PARAM_INT,
    PARAM_BOOL,
    PARAM_ENUM
} ParamType;

typedef struct ParamDef {
    const char *name;        /* label in the inspector           */
    const char *key;         /* stable key used in project files */
    ParamType   type;
    float       min, max, def;
    const char *unit;        /* "mm", "deg", "cc", ""            */
    const char *tip;
    const char *const *labels;  /* PARAM_ENUM only */
    int         label_count;
} ParamDef;

#define P_F(nm, key, mn, mx, dv, un, tip) { nm, key, PARAM_FLOAT, (float)(mn), (float)(mx), (float)(dv), un, tip, NULL, 0 }
#define P_I(nm, key, mn, mx, dv, tip)     { nm, key, PARAM_INT,   (float)(mn), (float)(mx), (float)(dv), "", tip, NULL, 0 }
#define P_B(nm, key, dv, tip)             { nm, key, PARAM_BOOL,  0.0f, 1.0f, (float)(dv), "", tip, NULL, 0 }
#define P_E(nm, key, arr, dv, tip)        { nm, key, PARAM_ENUM,  0.0f, (float)((int)(sizeof(arr)/sizeof((arr)[0])) - 1), (float)(dv), "", tip, arr, (int)(sizeof(arr)/sizeof((arr)[0])) }
#define P_END                             { NULL, NULL, PARAM_FLOAT, 0, 0, 0, NULL, NULL, NULL, 0 }

/* ---------------------------------------------------------- mount points */

/* Two mounts fit together when their types match and one is a socket while
 * the other is a plug. A rod big end (plug) drops onto a crank pin
 * (socket); it will never snap onto a coolant hose. */
typedef enum MountType {
    MOUNT_NONE = 0,
    MOUNT_CRANK_PIN,       /* rod big end <-> crankshaft throw          */
    MOUNT_CRANK_MAIN,      /* crank main journal <-> block main bearing  */
    MOUNT_WRIST_PIN,       /* rod small end <-> piston pin boss          */
    MOUNT_SHAFT,           /* splined / keyed shaft coupling             */
    MOUNT_BOLT_FACE,       /* generic bolted joint: brackets, covers     */
    MOUNT_DECK,            /* block deck <-> gasket <-> head              */
    MOUNT_PAN_RAIL,        /* crankcase bottom <-> oil pan                */
    MOUNT_BELL_FACE,       /* block rear <-> bellhousing                  */
    MOUNT_CLUTCH_FACE,     /* flywheel <-> clutch                         */
    MOUNT_FLUID_PORT,      /* oil / coolant / fuel line                  */
    MOUNT_INTAKE_PORT,
    MOUNT_EXHAUST_PORT,
    MOUNT_BORE,            /* piston or liner inside a cylinder bore     */
    MOUNT_VALVE_SEAT,
    MOUNT_VALVE_STEM,      /* spring / retainer / rocker onto a stem     */
    MOUNT_SPARK_HOLE,
    MOUNT_CAM_JOURNAL,
    MOUNT_CAM_LOBE,        /* lobe <-> lifter / tappet                   */
    MOUNT_PUSHROD_END,
    MOUNT_ELECTRICAL,
    MOUNT_BELT,            /* pulley / sprocket to belt or chain         */
    MOUNT_TYPE_COUNT
} MountType;

/* Declared after Repeat so a mount can be arrayed the same way a shape is. */
struct Repeat;

/* ------------------------------------------------------------- geometry */

typedef enum PrimKind {
    PRIM_END = 0,
    PRIM_BOX,        /* size = full extents x,y,z                     */
    PRIM_CYL,        /* size = radius, height, -   (axis +Y)          */
    PRIM_TUBE,       /* size = outer radius, height, inner radius     */
    PRIM_SPHERE,     /* size = radius, -, -                           */
    PRIM_CONE,       /* size = base radius, height, - (apex towards +Y) */
    PRIM_HELIX       /* size = coil radius, height, wire radius; aux = turns */
} PrimKind;

/* How a primitive or mount is repeated. Crank throws, cam lobes and the
 * bores of a multi-cylinder block all use this instead of bespoke code. */
typedef enum PhaseMode {
    PHASE_NONE = 0,    /* copies are only translated                    */
    PHASE_EVEN,        /* copy i is rotated by i * 360/N about `axis`    */
    PHASE_PRESET       /* copy i takes its angle from a firing preset    */
} PhaseMode;

typedef struct Repeat {
    int      count_param;    /* parameter holding N; -1 means a single copy */
    Expr     offset[3];      /* translation applied per copy index           */
    PhaseMode phase;
    int      phase_param;    /* parameter selecting the preset (PHASE_PRESET) */
    Vector3  axis;           /* rotation axis for the phase angle             */
    bool     centred;        /* centre the run of copies on the local origin  */
} Repeat;

#define R_ONCE { -1, { EC(0), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, false }

typedef struct MountDef {
    const char *name;        /* "%d" in the name is replaced by the copy index */
    MountType   type;
    bool        socket;      /* true = female / receiving side */
    Expr        pos[3];      /* local position, mm             */
    Vector3     dir;         /* local outward axis             */
    Repeat      repeat;
} MountDef;

#define M_END { NULL, MOUNT_NONE, false, { EC(0), EC(0), EC(0) }, { 0, 0, 0 }, R_ONCE }

typedef struct PrimDef {
    PrimKind kind;
    Expr     pos[3];
    Expr     size[3];
    Expr     aux;            /* shape-specific extra (helix turns) */
    Vector3  rot;            /* fixed local rotation, degrees, XYZ order */
    unsigned color;          /* 0xRRGGBB, 0 = use the part's colour      */
    Repeat   repeat;
} PrimDef;

/* ------------------------------------------------------------- materials */

typedef enum PartMaterial {
    MAT_STEEL = 0,
    MAT_FORGED_STEEL,
    MAT_CAST_IRON,
    MAT_ALUMINIUM,
    MAT_COPPER,
    MAT_RUBBER,
    MAT_PLASTIC,
    MAT_CERAMIC,
    MAT_BEARING_ALLOY,
    MAT_COUNT
} PartMaterial;

typedef struct MaterialInfo {
    const char *name;
    float density;          /* kg/m^3                                   */
    float yield_mpa;        /* tensile yield, for the stress overlay     */
    float max_temp_c;       /* where the part starts losing strength     */
    float conductivity;     /* W/(m K), for the heat model               */
    float specific_heat;    /* J/(kg K)                                  */
    unsigned color;         /* default tint                             */
} MaterialInfo;

const MaterialInfo *material_info(PartMaterial m);

/* ------------------------------------------------------------ categories */

typedef enum PartCategory {
    CAT_ROTATING = 0,
    CAT_BLOCK,
    CAT_VALVETRAIN,
    CAT_INDUCTION,
    CAT_FUEL,
    CAT_IGNITION,
    CAT_COOLING,
    CAT_OUTPUT,
    CAT_COUNT
} PartCategory;

const char *part_category_name(PartCategory c);
const char *part_category_icon(PartCategory c);

/* ------------------------------------------------------------- part rows */

typedef struct PartDef {
    const char  *id;         /* stable key written into project files */
    const char  *name;
    PartCategory category;
    const char  *desc;
    PartMaterial material;
    unsigned     color;      /* 0 = take the material's colour */

    ParamDef params[PART_MAX_PARAMS];
    MountDef mounts[PART_MAX_MOUNTS];
    PrimDef  prims[PART_MAX_PRIMS];

    /* Filled in by part_defs_init() from the terminators above. */
    int param_count;
    int mount_count;
    int prim_count;
} PartDef;

/* Counts the sentinel-terminated arrays once at startup. */
void            part_defs_init(void);
int             part_def_count(void);
const PartDef  *part_def_at(int index);
const PartDef  *part_def_find(const char *id);
int             part_def_index(const char *id);

/* ------------------------------------------------- crankshaft phasing ---
 * A firing preset turns "throw number i" into a crank angle. This is the
 * difference between a 180-degree inline twin (throws opposed, uneven
 * firing, buzzy) and a 360-degree one (throws together, even firing). */
typedef enum PhasePreset {
    PHASE_PRESET_180_TWIN = 0,
    PHASE_PRESET_360_TWIN,
    PHASE_PRESET_INLINE3,
    PHASE_PRESET_INLINE4,
    PHASE_PRESET_INLINE5,
    PHASE_PRESET_INLINE6,
    PHASE_PRESET_FLATPLANE_V8,
    PHASE_PRESET_CROSSPLANE_V8,
    PHASE_PRESET_EVEN,          /* 720/N spacing, whatever N is */
    PHASE_PRESET_COUNT
} PhasePreset;

extern const char *const PHASE_PRESET_LABELS[PHASE_PRESET_COUNT];

/* Crank angle in degrees at which throw `index` of `count` sits. */
float phase_preset_angle(int preset, int index, int count);

#endif
