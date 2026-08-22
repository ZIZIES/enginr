#include "sim/engine.h"

#include "raymath.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* Index of the mount row of `def` with the given type, or -1. */
static int def_mount_of_type(const PartDef *d, MountType t)
{
    for (int i = 0; i < d->mount_count; i++)
        if (d->mounts[i].type == t) return i;
    return -1;
}

static int find_first_of(const Scene *s, const char *id)
{
    int di = part_def_index(id);
    if (di < 0) return -1;
    for (int i = 0; i < s->count; i++)
        if (s->parts[i].def == di) return i;
    return -1;
}

void engine_build(const Scene *s, EngineModel *m)
{
    memset(m, 0, sizeof(*m));
    m->crank_index = m->block_index = m->head_index = -1;

    m->crank_index = find_first_of(s, "crankshaft");
    m->block_index = find_first_of(s, "cylinder_block");
    m->head_index  = find_first_of(s, "cylinder_head");

    if (m->crank_index < 0) {
        snprintf(m->note, sizeof(m->note), "No crankshaft in the workspace.");
        return;
    }
    m->has_crank = true;

    const PartInstance *crank = &s->parts[m->crank_index];
    const PartDef *crank_def = part_inst_def(crank);

    m->stroke_mm = part_inst_param_by_key(crank, "stroke", 70.0f);
    int throws   = (int)(part_inst_param_by_key(crank, "throws", 1.0f) + 0.5f);
    int preset   = (int)(part_inst_param_by_key(crank, "phasing", 0.0f) + 0.5f);
    if (throws < 1) throws = 1;
    if (throws > ENGINE_MAX_CYL) throws = ENGINE_MAX_CYL;
    m->throw_count = throws;

    for (int i = 0; i < throws; i++) {
        m->cyl[i].throw_index  = i;
        m->cyl[i].rod_index    = -1;
        m->cyl[i].piston_index = -1;
        m->cyl[i].kin.phase_deg = phase_preset_angle(preset, i, throws);
        m->cyl[i].kin.stroke_mm = m->stroke_mm;
    }

    /* Which mount row of the crankshaft carries the rod journals? */
    int pin_row = def_mount_of_type(crank_def, MOUNT_CRANK_PIN);

    /* Rods jointed to those journals. */
    int rod_def = part_def_index("conrod");
    for (int i = 0; i < s->count; i++) {
        const PartInstance *p = &s->parts[i];
        if (p->def != rod_def) continue;
        if (p->link.parent_uid != crank->uid) continue;
        if (p->link.parent_mount_def != pin_row) continue;
        int t = p->link.parent_mount_copy;
        if (t < 0 || t >= throws) continue;
        if (m->cyl[t].rod_index >= 0) continue;    /* one rod per journal */
        m->cyl[t].rod_index = i;
        m->cyl[t].kin.rod_mm = part_inst_param_by_key(p, "length", 130.0f);
    }

    /* Pistons jointed to the far end of each rod. */
    int piston_def = part_def_index("piston");
    for (int i = 0; i < s->count; i++) {
        const PartInstance *p = &s->parts[i];
        if (p->def != piston_def) continue;
        if (p->link.parent_uid == 0) continue;
        for (int c = 0; c < throws; c++) {
            int ri = m->cyl[c].rod_index;
            if (ri < 0 || m->cyl[c].piston_index >= 0) continue;
            if (p->link.parent_uid == s->parts[ri].uid) {
                m->cyl[c].piston_index = i;
                break;
            }
        }
    }

    /* Bore comes from a piston if there is one, otherwise the block. */
    double bore = 0.0;
    for (int c = 0; c < throws; c++) {
        if (m->cyl[c].piston_index < 0) continue;
        bore = part_inst_param_by_key(&s->parts[m->cyl[c].piston_index], "bore", 86.0f);
        break;
    }
    if (bore <= 0.0 && m->block_index >= 0)
        bore = part_inst_param_by_key(&s->parts[m->block_index], "bore", 86.0f);
    if (bore <= 0.0) bore = 86.0;
    m->bore_mm = bore;

    double rod_sum = 0.0;
    int complete = 0;
    for (int c = 0; c < throws; c++) {
        m->cyl[c].kin.bore_mm = bore;
        if (m->cyl[c].kin.rod_mm <= 0.0) m->cyl[c].kin.rod_mm = 130.0;
        if (m->cyl[c].rod_index >= 0) { rod_sum += m->cyl[c].kin.rod_mm; complete++; }
    }
    m->cyl_count = complete;
    m->rod_mm = complete ? rod_sum / complete : 130.0;

    int with_piston = 0;
    for (int c = 0; c < throws; c++) if (m->cyl[c].piston_index >= 0) with_piston++;

    m->displacement_cc = kin_swept_volume_cc(m->bore_mm, m->stroke_mm) * (double)(with_piston ? with_piston : complete);
    m->rod_ratio = kin_rod_ratio(m->rod_mm, m->stroke_mm);

    if (complete == 0) {
        snprintf(m->note, sizeof(m->note),
                 "Crankshaft has no connecting rod attached. Drag a rod onto a rod journal.");
    } else if (with_piston == 0) {
        snprintf(m->note, sizeof(m->note),
                 "Rods are attached but carry no pistons. Drag a piston onto a rod's small end.");
        m->runnable = true;
    } else {
        snprintf(m->note, sizeof(m->note), "%d cylinder%s ready.", with_piston, with_piston == 1 ? "" : "s");
        m->runnable = true;
    }
}

void engine_apply_pose(Scene *s, const EngineModel *m, double crank_deg)
{
    if (!m->has_crank || m->crank_index < 0 || m->crank_index >= s->count) return;

    s->parts[m->crank_index].rot.x = (float)crank_deg;

    for (int c = 0; c < m->throw_count; c++) {
        int ri = m->cyl[c].rod_index;
        if (ri < 0 || ri >= s->count) continue;

        SliderState st;
        kin_solve(&m->cyl[c].kin, crank_deg, 0.0, &st);
        /* The rod leans by exactly enough to keep its small end on the
         * cylinder axis while its big end rides the journal. */
        s->parts[ri].rot.x = (float)st.tilt_deg;
    }

    /* Joints carry the motion out to the pistons. */
    scene_resolve_links(s);
}

void engine_firing_angles(const EngineModel *m, double *out_deg, int *out_count)
{
    int n = 0;
    for (int c = 0; c < m->throw_count && n < ENGINE_MAX_CYL; c++) {
        if (m->cyl[c].rod_index < 0) continue;
        /* A four-stroke fires each cylinder once every two revolutions.
         * Alternate cylinders take the second revolution so the power
         * strokes spread over the full 720 degrees. */
        double a = m->cyl[c].kin.phase_deg + ((c % 2) ? 360.0 : 0.0);
        out_deg[n++] = fmod(a, 720.0);
    }
    *out_count = n;
}
