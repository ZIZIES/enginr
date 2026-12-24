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

/* Works out when each cylinder fires, in crank degrees over the 720 degree
 * cycle.
 *
 * A throw set `phase` degrees round the crank points straight up once the
 * crank has turned the *remaining* 360 - phase degrees, so that is where its
 * piston reaches top dead centre. It gets there twice per cycle and fires on
 * one of the two. Which one is the camshaft's choice, and real cams are
 * ground to spread the power strokes out as evenly as the crank allows, so
 * try every combination and keep the most even. */
static void assign_firing(EngineModel *m)
{
    int    idx[ENGINE_MAX_CYL];
    double tdc[ENGINE_MAX_CYL];
    int    n = 0;

    for (int c = 0; c < m->throw_count; c++) {
        m->cyl[c].firing_deg = -1.0;
        if (m->cyl[c].rod_index < 0) continue;
        double t = fmod(360.0 - m->cyl[c].kin.phase_deg, 360.0);
        if (t < 0.0) t += 360.0;
        idx[n] = c;
        tdc[n] = t;
        n++;
    }
    if (n == 0) return;

    /* The first cylinder stays on the first turn: moving everything by a
     * whole turn changes nothing. The catalogue tops out at 8 throws, which
     * is 128 combinations. */
    int      free_bits = (n - 1 < 10) ? n - 1 : 10;
    unsigned best_mask = 0;
    double   best_cost = 1e30;

    for (unsigned mask = 0; mask < (1u << free_bits); mask++) {
        double at[ENGINE_MAX_CYL];
        for (int i = 0; i < n; i++) {
            double v = tdc[i] + ((i > 0 && ((mask >> (i - 1)) & 1u)) ? 360.0 : 0.0);
            int j = i - 1;
            while (j >= 0 && at[j] > v) { at[j + 1] = at[j]; j--; }
            at[j + 1] = v;
        }
        /* The gaps always add up to 720, so the sum of their squares is
         * smallest when they are all the same. */
        double cost = 0.0;
        for (int i = 0; i < n; i++) {
            double gap = (i + 1 < n) ? at[i + 1] - at[i] : at[0] + 720.0 - at[n - 1];
            cost += gap * gap;
        }
        if (cost < best_cost - 1e-6) { best_cost = cost; best_mask = mask; }
    }

    for (int i = 0; i < n; i++)
        m->cyl[idx[i]].firing_deg =
            tdc[i] + ((i > 0 && ((best_mask >> (i - 1)) & 1u)) ? 360.0 : 0.0);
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

    /* Axial position and reciprocating mass, for the balance analysis --
     * read from whichever of piston/rod actually exists, so a cylinder
     * missing its piston still contributes a (smaller, rod-only) figure
     * rather than dropping out of the sum entirely. */
    for (int c = 0; c < throws; c++) {
        int ri = m->cyl[c].rod_index, pi = m->cyl[c].piston_index;
        double mass = 0.0;
        if (pi >= 0) { m->cyl[c].axial_pos_cm = s->parts[pi].pos.x; mass += part_inst_mass(&s->parts[pi]); }
        else if (ri >= 0) m->cyl[c].axial_pos_cm = s->parts[ri].pos.x;
        if (ri >= 0) mass += part_inst_mass(&s->parts[ri]) / 3.0;
        m->cyl[c].recip_mass_kg = mass;
    }

    /* Bore comes from a piston if there is one, otherwise the block. */
    double bore = 0.0;
    int first_piston = -1, first_rod = -1;
    for (int c = 0; c < throws; c++) {
        if (m->cyl[c].piston_index < 0) continue;
        first_piston = m->cyl[c].piston_index;
        first_rod = m->cyl[c].rod_index;
        bore = part_inst_param_by_key(&s->parts[first_piston], "bore", 86.0f);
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
    for (int c = 0; c < throws; c++) {
        m->cyl[c].fires = m->cyl[c].piston_index >= 0;
        if (m->cyl[c].fires) with_piston++;
    }
    m->piston_count = with_piston;

    m->displacement_cc = kin_swept_volume_cc(m->bore_mm, m->stroke_mm) * (double)(with_piston ? with_piston : complete);
    m->rod_ratio = kin_rod_ratio(m->rod_mm, m->stroke_mm);

    assign_firing(m);

    /* Compression ratio, from the parts actually bolted on -- not a number
     * the user types in. Everything above the piston crown at top dead
     * centre counts: the head's combustion chamber, the gasket's thickness,
     * and whatever gap is left between the piston crown and the deck face,
     * minus any dome the piston crown adds (or plus any dish it removes). */
    m->has_head = (m->head_index >= 0);
    double area_cm2 = ENGINR_PI * (bore * 0.05) * (bore * 0.05);

    m->chamber_cc = (m->head_index >= 0)
                  ? part_inst_param_by_key(&s->parts[m->head_index], "chamber", 42.0f)
                  : 42.0;

    m->gasket_cc = 0.0;
    for (int i = 0; i < s->count; i++) {
        if (s->parts[i].def == part_def_index("head_gasket")) {
            double thick_mm = part_inst_param_by_key(&s->parts[i], "thick", 1.2f);
            m->gasket_cc = area_cm2 * (thick_mm * 0.1);
            break;
        }
    }

    double deck_mm = (m->block_index >= 0)
                    ? part_inst_param_by_key(&s->parts[m->block_index], "deck", 220.0f)
                    : (m->stroke_mm * 0.5 + m->rod_mm + 32.0);
    double comp_h_mm = (first_piston >= 0)
                     ? part_inst_param_by_key(&s->parts[first_piston], "comp_h", 32.0f)
                     : 32.0;
    double rod_for_deck = (first_rod >= 0)
                         ? part_inst_param_by_key(&s->parts[first_rod], "length", m->rod_mm)
                         : m->rod_mm;

    m->deck_clearance_mm = deck_mm - (m->stroke_mm * 0.5 + rod_for_deck + comp_h_mm);
    m->deck_cc = area_cm2 * (m->deck_clearance_mm * 0.1);

    m->crown_cc = (first_piston >= 0)
                ? part_inst_param_by_key(&s->parts[first_piston], "crown_cc", 0.0f)
                : 0.0;

    m->clearance_cc = m->chamber_cc + m->gasket_cc + m->deck_cc - m->crown_cc;
    if (m->clearance_cc < 0.3) m->clearance_cc = 0.3;   /* a real engine cannot seal a negative volume */

    double swept_one_cc = kin_swept_volume_cc(m->bore_mm, m->stroke_mm);
    m->compression_ratio = (swept_one_cc + m->clearance_cc) / m->clearance_cc;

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

int engine_firing_order(const EngineModel *m, int *out_cyl, double *out_deg, int max)
{
    int idx[ENGINE_MAX_CYL];
    int n = 0;
    for (int c = 0; c < m->throw_count && n < ENGINE_MAX_CYL; c++) {
        if (m->cyl[c].rod_index < 0) continue;
        idx[n++] = c;
    }

    /* Simple insertion sort by firing angle: n is at most a couple of
     * dozen cylinders, so there is no reason to reach for qsort. */
    for (int i = 1; i < n; i++) {
        int key = idx[i];
        double kd = m->cyl[key].firing_deg;
        int j = i - 1;
        while (j >= 0 && m->cyl[idx[j]].firing_deg > kd) { idx[j + 1] = idx[j]; j--; }
        idx[j + 1] = key;
    }

    int written = (n < max) ? n : max;
    for (int i = 0; i < written; i++) {
        out_cyl[i] = idx[i];
        out_deg[i] = m->cyl[idx[i]].firing_deg;
    }
    return written;
}
