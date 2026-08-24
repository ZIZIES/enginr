#include "export/case_gen.h"
#include "parts/part_inst.h"
#include "raymath.h"

#include <string.h>

bool case_gen_compute(const Scene *s, const EngineModel *em, float clearance_mm, CaseSpec *out)
{
    if (!em->has_crank) return false;

    Vector3 mn = {  1e30f,  1e30f,  1e30f };
    Vector3 mx = { -1e30f, -1e30f, -1e30f };
    bool any = false;

    Scene work = *s;

    /* One full four-stroke cycle, ten degrees at a time -- fine enough to
     * catch every piston at its true top and bottom dead centre. */
    for (int deg = 0; deg <= 720; deg += 10) {
        engine_apply_pose(&work, em, (double)deg);

        int idxs[2 + ENGINE_MAX_CYL * 2];
        int n = 0;
        if (em->block_index >= 0) idxs[n++] = em->block_index;
        if (em->head_index  >= 0) idxs[n++] = em->head_index;
        for (int c = 0; c < em->throw_count; c++) {
            if (em->cyl[c].rod_index    >= 0) idxs[n++] = em->cyl[c].rod_index;
            if (em->cyl[c].piston_index >= 0) idxs[n++] = em->cyl[c].piston_index;
        }

        for (int k = 0; k < n; k++) {
            BoundingBox bb = part_inst_bounds(&work.parts[idxs[k]]);
            mn = (Vector3){ fminf(mn.x, bb.min.x), fminf(mn.y, bb.min.y), fminf(mn.z, bb.min.z) };
            mx = (Vector3){ fmaxf(mx.x, bb.max.x), fmaxf(mx.y, bb.max.y), fmaxf(mx.z, bb.max.z) };
            any = true;
        }
    }
    if (!any) return false;

    float clr_world = clearance_mm * MM_TO_WORLD;
    mn = Vector3SubtractValue(mn, clr_world);
    mx = Vector3AddValue(mx, clr_world);

    out->length_mm = (mx.x - mn.x) * WORLD_TO_MM;
    out->height_mm = (mx.y - mn.y) * WORLD_TO_MM;
    out->width_mm  = (mx.z - mn.z) * WORLD_TO_MM;
    out->wall_mm   = 6.0f;
    out->foot_count = 4;
    out->foot_spacing_mm = out->length_mm * 0.7f;
    out->center_world = (Vector3){ (mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f, (mn.z + mx.z) * 0.5f };
    return true;
}

int case_gen_apply(Scene *s, const CaseSpec *spec)
{
    int di = part_def_index("engine_case");
    if (di < 0) return -1;

    int idx = -1;
    for (int i = 0; i < s->count; i++) {
        const PartDef *d = part_inst_def(&s->parts[i]);
        if (d && strcmp(d->id, "engine_case") == 0) { idx = i; break; }
    }
    if (idx < 0) {
        idx = scene_add(s, di, spec->center_world);
        if (idx < 0) return -1;
    } else {
        s->parts[idx].pos = spec->center_world;
    }

    PartInstance *p = &s->parts[idx];
    p->rot = (Vector3){ 0, 0, 0 };
    p->link.parent_uid = 0;   /* the case wraps the assembly; it does not hang off one mount */

    int pi;
    if ((pi = part_inst_param_index(p, "length")) >= 0) part_inst_set_param(p, pi, spec->length_mm);
    if ((pi = part_inst_param_index(p, "width"))  >= 0) part_inst_set_param(p, pi, spec->width_mm);
    if ((pi = part_inst_param_index(p, "height")) >= 0) part_inst_set_param(p, pi, spec->height_mm);
    if ((pi = part_inst_param_index(p, "wall"))   >= 0) part_inst_set_param(p, pi, spec->wall_mm);
    if ((pi = part_inst_param_index(p, "feet"))   >= 0) part_inst_set_param(p, pi, (float)spec->foot_count);
    if ((pi = part_inst_param_index(p, "foot_spacing")) >= 0) part_inst_set_param(p, pi, spec->foot_spacing_mm);

    s->dirty = true;
    return idx;
}
