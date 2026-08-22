/* part_inst.h -- a placed part.
 *
 * An instance is a row from the catalogue plus a position, an orientation
 * and its own copy of the parameter values. Everything else -- the shapes to
 * draw, where the mount points ended up, how much it weighs -- is derived
 * from those on demand, so moving a slider immediately changes the part. */
#ifndef ENGINR_PART_INST_H
#define ENGINR_PART_INST_H

#include "parts/part_defs.h"
#include "raylib.h"

#define PART_NAME_LEN        64
#define MAX_RESOLVED_PRIMS  192
#define MAX_RESOLVED_MOUNTS 112

/* A live connection to another part.
 *
 * Snapping is not a one-off nudge: the joint is remembered, so when the
 * crankshaft's stroke changes, the rod hanging off that journal moves with
 * it. Mount points are addressed by which row of the catalogue they came
 * from and which copy, because the number of copies follows a parameter. */
typedef struct PartLink {
    unsigned parent_uid;        /* 0 when the part is free */
    int      parent_mount_def, parent_mount_copy;
    int      my_mount_def, my_mount_copy;
} PartLink;

typedef struct PartInstance {
    int      def;                       /* index into the catalogue        */
    unsigned uid;                       /* unique inside one project       */
    char     name[PART_NAME_LEN];
    Vector3  pos;                       /* scene position, world units     */
    Vector3  rot;                       /* euler XYZ, degrees              */
    float    params[PART_MAX_PARAMS];
    PartLink link;
} PartInstance;

/* Sets defaults from the catalogue row. */
void  part_inst_init(PartInstance *p, int def_index);

const PartDef *part_inst_def(const PartInstance *p);

/* Parameter access, clamped to the declared range. */
float part_inst_param(const PartInstance *p, int index);
void  part_inst_set_param(PartInstance *p, int index, float value);
float part_inst_param_by_key(const PartInstance *p, const char *key, float fallback);
int   part_inst_param_index(const PartInstance *p, const char *key);

/* Evaluates a catalogue expression against this instance. Result is mm. */
float expr_eval(const Expr *e, const PartInstance *p);

/* Part local millimetres -> world. */
Matrix part_inst_transform(const PartInstance *p);

typedef struct ResolvedPrim {
    PrimKind kind;
    Vector3  size;       /* mm, already evaluated */
    float    aux;
    Matrix   xform;      /* part-local mm space -> world */
    unsigned color;
} ResolvedPrim;

typedef struct ResolvedMount {
    char      name[56];
    MountType type;
    bool      socket;
    Vector3   pos;       /* world units */
    Vector3   dir;       /* world direction, normalised */
    int       def_index; /* which MountDef it came from */
    int       copy;      /* repeat index */
} ResolvedMount;

int part_inst_prims(const PartInstance *p, ResolvedPrim *out, int max);
int part_inst_mounts(const PartInstance *p, ResolvedMount *out, int max);

/* Looks up one mount by catalogue row and copy index. If that copy has gone
 * away (the parameter driving the count was turned down) the nearest
 * surviving copy is used, so a joint never silently detaches. */
bool part_inst_find_mount(const PartInstance *p, int def_index, int copy, ResolvedMount *out);

BoundingBox part_inst_bounds(const PartInstance *p);   /* world units */
float       part_inst_mass(const PartInstance *p);     /* kg           */

/* Two mounts fit when the type matches and exactly one side is a socket. */
bool mount_types_compatible(MountType a, bool a_socket, MountType b, bool b_socket);
const char *mount_type_name(MountType t);

#endif

/* Distance along `ray` where it first hits this part, or -1 for a miss.
 * Tested against each primitive's own box, so long thin parts do not grab
 * clicks from the empty space around them. */
float part_inst_raycast(const PartInstance *p, Ray ray);
