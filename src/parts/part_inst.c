#include "parts/part_inst.h"

#include "raymath.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

void part_inst_init(PartInstance *p, int def_index)
{
    memset(p, 0, sizeof(*p));
    p->def = def_index;
    const PartDef *d = part_def_at(def_index);
    if (!d) return;
    snprintf(p->name, sizeof(p->name), "%s", d->name);
    for (int i = 0; i < d->param_count; i++) p->params[i] = d->params[i].def;
}

const PartDef *part_inst_def(const PartInstance *p)
{
    return part_def_at(p->def);
}

float part_inst_param(const PartInstance *p, int index)
{
    const PartDef *d = part_inst_def(p);
    if (!d || index < 0 || index >= d->param_count) return 0.0f;
    return p->params[index];
}

void part_inst_set_param(PartInstance *p, int index, float value)
{
    const PartDef *d = part_inst_def(p);
    if (!d || index < 0 || index >= d->param_count) return;
    const ParamDef *pd = &d->params[index];
    if (pd->type == PARAM_INT || pd->type == PARAM_ENUM) value = roundf(value);
    if (pd->type == PARAM_BOOL) value = (value >= 0.5f) ? 1.0f : 0.0f;
    p->params[index] = clampf(value, pd->min, pd->max);
}

int part_inst_param_index(const PartInstance *p, const char *key)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return -1;
    for (int i = 0; i < d->param_count; i++)
        if (strcmp(d->params[i].key, key) == 0) return i;
    return -1;
}

float part_inst_param_by_key(const PartInstance *p, const char *key, float fallback)
{
    int i = part_inst_param_index(p, key);
    return (i >= 0) ? p->params[i] : fallback;
}

/* value = k + ca*p[a] + cb*p[b] + cm*p[m1]*p[m2] */
float expr_eval(const Expr *e, const PartInstance *p)
{
    const PartDef *d = part_inst_def(p);
    int n = d ? d->param_count : 0;
    float v = e->k;
    if (e->a >= 0 && e->a < n) v += e->ca * p->params[e->a];
    if (e->b >= 0 && e->b < n) v += e->cb * p->params[e->b];
    if (e->cm != 0.0f) {
        float m = e->cm;
        if (e->m1 >= 0 && e->m1 < n) m *= p->params[e->m1];
        if (e->m2 >= 0 && e->m2 < n) m *= p->params[e->m2];
        v += m;
    }
    return v;
}

static Vector3 expr_eval3(const Expr e[3], const PartInstance *p)
{
    return (Vector3){ expr_eval(&e[0], p), expr_eval(&e[1], p), expr_eval(&e[2], p) };
}

Matrix part_inst_transform(const PartInstance *p)
{
    /* millimetres -> scene units, then the part's own placement */
    Matrix s = MatrixScale(MM_TO_WORLD, MM_TO_WORLD, MM_TO_WORLD);
    Matrix r = MatrixRotateXYZ((Vector3){ p->rot.x * DEG2RADF, p->rot.y * DEG2RADF, p->rot.z * DEG2RADF });
    Matrix t = MatrixTranslate(p->pos.x, p->pos.y, p->pos.z);
    return MatrixMultiply(s, MatrixMultiply(r, t));
}

/* How many copies a Repeat produces, and where copy `i` sits. */
static int repeat_count(const Repeat *rp, const PartInstance *p)
{
    if (rp->count_param < 0) return 1;
    int n = (int)(part_inst_param(p, rp->count_param) + 0.5f);
    return (n < 1) ? 1 : n;
}

static Matrix repeat_matrix(const Repeat *rp, const PartInstance *p, int i, int n)
{
    Matrix m = MatrixIdentity();

    if (rp->phase != PHASE_NONE) {
        float angle = 0.0f;
        if (rp->phase == PHASE_EVEN) {
            angle = 360.0f * (float)i / (float)n;
        } else {
            int preset = (rp->phase_param >= 0)
                       ? (int)(part_inst_param(p, rp->phase_param) + 0.5f)
                       : PHASE_PRESET_EVEN;
            angle = phase_preset_angle(preset, i, n);
        }
        Vector3 axis = rp->axis;
        if (Vector3Length(axis) < 1e-6f) axis = (Vector3){ 1, 0, 0 };
        m = MatrixRotate(Vector3Normalize(axis), angle * DEG2RADF);
    }

    if (rp->count_param >= 0) {
        Vector3 step = expr_eval3(rp->offset, p);
        float k = rp->centred ? ((float)i - (float)(n - 1) * 0.5f) : (float)i;
        m = MatrixMultiply(m, MatrixTranslate(step.x * k, step.y * k, step.z * k));
    }
    return m;
}

int part_inst_prims(const PartInstance *p, ResolvedPrim *out, int max)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return 0;
    Matrix base = part_inst_transform(p);

    int count = 0;
    for (int i = 0; i < d->prim_count && count < max; i++) {
        const PrimDef *pd = &d->prims[i];
        Vector3 pos  = expr_eval3(pd->pos, p);
        Vector3 size = expr_eval3(pd->size, p);
        int n = repeat_count(&pd->repeat, p);

        /* Shape-local: scale, orient, then move to where the row says. */
        Matrix shape = MatrixMultiply(
            MatrixRotateXYZ((Vector3){ pd->rot.x * DEG2RADF, pd->rot.y * DEG2RADF, pd->rot.z * DEG2RADF }),
            MatrixTranslate(pos.x, pos.y, pos.z));

        for (int c = 0; c < n && count < max; c++) {
            Matrix rep = repeat_matrix(&pd->repeat, p, c, n);
            out[count].kind  = pd->kind;
            out[count].size  = size;
            out[count].aux   = expr_eval(&pd->aux, p);
            out[count].color = pd->color ? pd->color : d->color;
            out[count].xform = MatrixMultiply(MatrixMultiply(shape, rep), base);
            count++;
        }
    }
    return count;
}

int part_inst_mounts(const PartInstance *p, ResolvedMount *out, int max)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return 0;
    Matrix base = part_inst_transform(p);

    int count = 0;
    for (int i = 0; i < d->mount_count && count < max; i++) {
        const MountDef *md = &d->mounts[i];
        Vector3 lp = expr_eval3(md->pos, p);
        int n = repeat_count(&md->repeat, p);

        for (int c = 0; c < n && count < max; c++) {
            Matrix rep = repeat_matrix(&md->repeat, p, c, n);
            Matrix m   = MatrixMultiply(rep, base);

            ResolvedMount *rm = &out[count++];
            if (strstr(md->name, "%d")) snprintf(rm->name, sizeof(rm->name), md->name, c + 1);
            else                        snprintf(rm->name, sizeof(rm->name), "%s", md->name);
            rm->type      = md->type;
            rm->socket    = md->socket;
            rm->def_index = i;
            rm->copy      = c;
            rm->pos       = Vector3Transform(lp, m);
            /* Direction: transform without the translation. */
            Vector3 tip   = Vector3Transform(Vector3Add(lp, md->dir), m);
            rm->dir       = Vector3Normalize(Vector3Subtract(tip, rm->pos));
        }
    }
    return count;
}

bool part_inst_find_mount(const PartInstance *p, int def_index, int copy, ResolvedMount *out)
{
    ResolvedMount ms[MAX_RESOLVED_MOUNTS];
    int n = part_inst_mounts(p, ms, MAX_RESOLVED_MOUNTS);

    int best = -1, best_copy = -1;
    for (int i = 0; i < n; i++) {
        if (ms[i].def_index != def_index) continue;
        if (ms[i].copy == copy) { *out = ms[i]; return true; }
        if (ms[i].copy > best_copy) { best_copy = ms[i].copy; best = i; }
    }
    if (best >= 0) { *out = ms[best]; return true; }
    return false;
}

/* Local bounding box of one primitive, before its own transform. */
static Vector3 prim_half_extent(const ResolvedPrim *rp)
{
    switch (rp->kind) {
        case PRIM_BOX:    return (Vector3){ rp->size.x * 0.5f, rp->size.y * 0.5f, rp->size.z * 0.5f };
        case PRIM_CYL:
        case PRIM_CONE:   return (Vector3){ rp->size.x, rp->size.y * 0.5f, rp->size.x };
        case PRIM_TUBE:   return (Vector3){ rp->size.x, rp->size.y * 0.5f, rp->size.x };
        case PRIM_SPHERE: return (Vector3){ rp->size.x, rp->size.x, rp->size.x };
        case PRIM_HELIX:  return (Vector3){ rp->size.x + rp->size.z, rp->size.y * 0.5f, rp->size.x + rp->size.z };
        default:          return (Vector3){ 0, 0, 0 };
    }
}

BoundingBox part_inst_bounds(const PartInstance *p)
{
    ResolvedPrim prims[MAX_RESOLVED_PRIMS];
    int n = part_inst_prims(p, prims, MAX_RESOLVED_PRIMS);

    BoundingBox bb = { { 1e30f, 1e30f, 1e30f }, { -1e30f, -1e30f, -1e30f } };
    for (int i = 0; i < n; i++) {
        Vector3 h = prim_half_extent(&prims[i]);
        for (int c = 0; c < 8; c++) {
            Vector3 corner = { (c & 1) ? h.x : -h.x, (c & 2) ? h.y : -h.y, (c & 4) ? h.z : -h.z };
            Vector3 w = Vector3Transform(corner, prims[i].xform);
            if (w.x < bb.min.x) bb.min.x = w.x;
            if (w.y < bb.min.y) bb.min.y = w.y;
            if (w.z < bb.min.z) bb.min.z = w.z;
            if (w.x > bb.max.x) bb.max.x = w.x;
            if (w.y > bb.max.y) bb.max.y = w.y;
            if (w.z > bb.max.z) bb.max.z = w.z;
        }
    }
    if (n == 0) {
        bb.min = (Vector3){ p->pos.x - 1, p->pos.y - 1, p->pos.z - 1 };
        bb.max = (Vector3){ p->pos.x + 1, p->pos.y + 1, p->pos.z + 1 };
    }
    return bb;
}

float part_inst_mass(const PartInstance *p)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return 0.0f;

    ResolvedPrim prims[MAX_RESOLVED_PRIMS];
    int n = part_inst_prims(p, prims, MAX_RESOLVED_PRIMS);

    double vol_mm3 = 0.0;
    for (int i = 0; i < n; i++) {
        const Vector3 s = prims[i].size;
        double v = 0.0;
        switch (prims[i].kind) {
            case PRIM_BOX:    v = (double)s.x * s.y * s.z; break;
            case PRIM_CYL:    v = ENGINR_PI * s.x * s.x * s.y; break;
            case PRIM_TUBE:   v = ENGINR_PI * ((double)s.x * s.x - (double)s.z * s.z) * s.y; break;
            case PRIM_SPHERE: v = 4.0 / 3.0 * ENGINR_PI * s.x * s.x * s.x; break;
            case PRIM_CONE:   v = ENGINR_PI * s.x * s.x * s.y / 3.0; break;
            case PRIM_HELIX:  v = 2.0 * ENGINR_PI * s.x * prims[i].aux * ENGINR_PI * s.z * s.z; break;
            default: break;
        }
        if (v > 0.0) vol_mm3 += v;
    }
    /* mm^3 -> m^3 is 1e-9. */
    return (float)(vol_mm3 * 1e-9 * material_info(d->material)->density);
}

bool mount_types_compatible(MountType a, bool a_socket, MountType b, bool b_socket)
{
    if (a == MOUNT_NONE || b == MOUNT_NONE) return false;
    if (a != b) return false;
    return a_socket != b_socket;
}

static const char *MOUNT_NAMES[MOUNT_TYPE_COUNT] = {
    "none", "crank pin", "main journal", "wrist pin", "shaft", "bolt face",
    "deck face", "pan rail", "bellhousing face", "clutch face",
    "fluid port", "intake port", "exhaust port", "cylinder bore", "valve seat",
    "valve stem", "spark hole", "cam journal", "cam lobe", "pushrod end",
    "electrical", "belt"
};

const char *mount_type_name(MountType t)
{
    return (t >= 0 && t < MOUNT_TYPE_COUNT) ? MOUNT_NAMES[t] : "?";
}

float part_inst_raycast(const PartInstance *p, Ray ray)
{
    ResolvedPrim prims[MAX_RESOLVED_PRIMS];
    int n = part_inst_prims(p, prims, MAX_RESOLVED_PRIMS);

    float best = -1.0f;
    for (int i = 0; i < n; i++) {
        Vector3 h = prim_half_extent(&prims[i]);
        if (h.x <= 0.0f || h.y <= 0.0f || h.z <= 0.0f) continue;

        /* Move the ray into the primitive's own space so we can use a plain
         * axis-aligned test even though the shape is rotated. */
        Matrix inv = MatrixInvert(prims[i].xform);
        Ray local;
        local.position  = Vector3Transform(ray.position, inv);
        Vector3 tip     = Vector3Transform(Vector3Add(ray.position, ray.direction), inv);
        Vector3 d       = Vector3Subtract(tip, local.position);
        float   dlen    = Vector3Length(d);
        if (dlen < 1e-9f) continue;
        local.direction = Vector3Scale(d, 1.0f / dlen);

        BoundingBox bb = { { -h.x, -h.y, -h.z }, { h.x, h.y, h.z } };
        RayCollision rc = GetRayCollisionBox(local, bb);
        if (!rc.hit) continue;

        /* rc.distance is in the scaled local space; convert back. */
        float dist = rc.distance / dlen;
        if (dist < 0.0f) continue;
        if (best < 0.0f || dist < best) best = dist;
    }
    return best;
}
