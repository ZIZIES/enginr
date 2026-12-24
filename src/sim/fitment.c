#include "sim/fitment.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------- walking joints */

/* A joint is stored on whichever part was dropped second, so "is this bolted
 * to that" has to look both ways. */
static bool joined(const Scene *s, int a, int b)
{
    return s->parts[a].link.parent_uid == s->parts[b].uid ||
           s->parts[b].link.parent_uid == s->parts[a].uid;
}

/* The next part with this id joined to `at`, starting the search at `from`. */
static int neighbour(const Scene *s, int at, const char *id, int from)
{
    int def = part_def_index(id);
    for (int i = from; i < s->count; i++)
        if (i != at && s->parts[i].def == def && joined(s, at, i)) return i;
    return -1;
}

/* Which copy of `on`'s mounts of this type `part` is joined to, or -1. */
static int copy_joined(const Scene *s, int part, int on, MountType type)
{
    const PartLink *l = &s->parts[part].link;
    const PartDef  *d = part_inst_def(&s->parts[on]);
    int row = -1, copy = -1;
    if (l->parent_uid == s->parts[on].uid) {
        row = l->parent_mount_def; copy = l->parent_mount_copy;
    } else if (s->parts[on].link.parent_uid == s->parts[part].uid) {
        row = s->parts[on].link.my_mount_def; copy = s->parts[on].link.my_mount_copy;
    }
    if (row < 0 || row >= d->mount_count || d->mounts[row].type != type) return -1;
    return copy;
}

static double num(const Scene *s, int i, const char *key)
{
    return (double)part_inst_param_by_key(&s->parts[i], key, 0.0f);
}

static int find_id(const Scene *s, const char *id)
{
    int def = part_def_index(id);
    for (int i = 0; i < s->count; i++)
        if (s->parts[i].def == def) return i;
    return -1;
}

/* The part of this kind sitting on cylinder `c`'s mount of the head. */
static int on_head(const Scene *s, int head, const char *id, MountType type, int c)
{
    for (int i = neighbour(s, head, id, 0); i >= 0; i = neighbour(s, head, id, i + 1))
        if (copy_joined(s, i, head, type) == c) return i;
    return -1;
}

/* ------------------------------------------------------------ valve gear */

/* Fastest the engine can turn before this valve leaves its cam lobe. At the
 * nose of the lobe the spring alone has to throw the whole valve back shut. */
static double valve_float_rpm(const Scene *s, int valve, int spring, double lift_mm, double duration_deg)
{
    double preload = num(s, spring, "free") * 0.13;
    double force   = num(s, spring, "rate") * (preload + lift_mm);
    double mass    = part_inst_mass(&s->parts[valve]) + part_inst_mass(&s->parts[spring]) / 3.0 + 0.030;
    double dur     = duration_deg * ENGINR_PI / 180.0;
    /* Acceleration over the nose of the lobe breathing.c draws. */
    double k       = lift_mm * 1e-3 * 1.5 * ENGINR_PI * ENGINR_PI / (dur * dur);
    if (k <= 0.0 || mass <= 0.0) return 0.0;
    return sqrt(force / (mass * k)) * 60.0 / (2.0 * ENGINR_PI);
}

/* How far the valve can open before the spring's coils touch. */
static double spring_travel_mm(const Scene *s, int spring)
{
    double t = num(s, spring, "free") * 0.87 - num(s, spring, "coils") * num(s, spring, "wire");
    return t > 0.0 ? t : 0.0;
}

static double rocker_ratio(const Scene *s, int valve, int spring)
{
    int r = neighbour(s, valve, "rocker_arm", 0);
    if (r < 0 && spring >= 0) r = neighbour(s, spring, "rocker_arm", 0);
    return r >= 0 ? num(s, r, "ratio") : 1.0;
}

/* ----------------------------------------------------------------- pipes */

/* Adds a pipe's or muffler's loss to the running total. Losses are kept as
 * dynamic heads of the flow through one reference area, so parts of
 * different bores can simply be added up. */
static void add_loss(Airway *a, double k, double area_mm2)
{
    if (area_mm2 <= 0.0) return;
    if (a->back_area_mm2 <= 0.0) a->back_area_mm2 = area_mm2;
    double r = a->back_area_mm2 / area_mm2;
    a->back_k += k * r * r;
}

static double circle_mm2(double d) { return 0.25 * ENGINR_PI * d * d; }

static void read_intake(const Scene *s, int head, int cyl, int breathing, Airway *a, FuelSupply *fuel)
{
    int at = -1;
    bool shared = false;
    for (int i = neighbour(s, head, "intake_manifold", 0); i >= 0 && at < 0; i = neighbour(s, head, "intake_manifold", i + 1))
        if (cyl < (int)(num(s, i, "runners") + 0.5)) { at = i; shared = true; }

    if (at >= 0) {
        a->has_plenum    = 1.0;
        a->plenum_l      = num(s, at, "plenum");
        a->runner_len_mm = num(s, at, "run_len");
        a->runner_dia_mm = num(s, at, "run_dia");
    } else {
        /* Nothing but the passage through the head. */
        a->runner_len_mm = 0.0;
        a->runner_dia_mm = a->in_dia_mm * sqrt(a->in_count) * 0.95;
    }
    a->in_share = shared ? (double)breathing : 1.0;

    /* Follow whatever is stacked on the end, in any order. */
    static const char *const kinds[] = { "throttle_body", "carburettor", "air_filter" };
    bool seen[3] = { false, false, false };
    for (int hop = 0; hop < 3; hop++) {
        int next = -1, kind = -1;
        for (int k = 0; k < 3 && next < 0; k++) {
            if (seen[k]) continue;
            next = (at >= 0) ? neighbour(s, at, kinds[k], 0)
                             : on_head(s, head, kinds[k], MOUNT_INTAKE_PORT, cyl);
            kind = k;
        }
        if (next < 0) break;
        seen[kind] = true;
        at = next;
        if (kind == 0) {
            a->throttle_dia_mm   = num(s, at, "bore");
            a->throttle_open_deg = num(s, at, "opening");
        } else if (kind == 1) {
            a->venturi_mm    = num(s, at, "venturi");
            if (a->throttle_dia_mm <= 0.0) {        /* it has a butterfly of its own */
                a->throttle_dia_mm   = a->venturi_mm * 1.2;
                a->throttle_open_deg = 90.0;
            }
            fuel->venturi_mm = a->venturi_mm;
            fuel->jet_mm     = num(s, at, "jet");
        } else {
            /* Paper, foam, gauze: air speed through the element at which the
             * part counts as flowing all it can. */
            static const double face_ms[] = { 3.0, 3.6, 4.5 };
            int media = clampi((int)(num(s, at, "media") + 0.5), 0, 2);
            a->filter_full_flow_m3s = ENGINR_PI * num(s, at, "dia") * num(s, at, "length") * 1e-6 * face_ms[media];
            a->filter_loss          = num(s, at, "restr");
        }
    }
}

static void read_exhaust(const Scene *s, int head, int cyl, int breathing, Airway *a)
{
    int at = -1;
    for (int i = neighbour(s, head, "exhaust_header", 0); i >= 0 && at < 0; i = neighbour(s, head, "exhaust_header", i + 1))
        if (cyl < (int)(num(s, i, "cyl") + 0.5)) at = i;

    bool shared = at >= 0;
    if (shared) {
        a->primary_len_mm = num(s, at, "prim_len");
        a->primary_dia_mm = num(s, at, "prim_dia");
        add_loss(a, 0.5, circle_mm2(num(s, at, "coll_dia")));
    } else {
        a->primary_len_mm = 0.0;
        a->primary_dia_mm = a->ex_dia_mm * sqrt(a->ex_count) * 0.95;
    }
    a->ex_share = shared ? (double)breathing : 1.0;

    int prev = head;
    for (int hop = 0; hop < 12; hop++) {
        int next = -1;
        bool muffler = false;
        if (at < 0) {
            next = on_head(s, head, "exhaust_pipe", MOUNT_EXHAUST_PORT, cyl);
            if (next < 0) { next = on_head(s, head, "muffler", MOUNT_EXHAUST_PORT, cyl); muffler = next >= 0; }
        } else {
            for (int i = neighbour(s, at, "exhaust_pipe", 0); i >= 0 && next < 0; i = neighbour(s, at, "exhaust_pipe", i + 1))
                if (i != prev) next = i;
            for (int i = neighbour(s, at, "muffler", 0); i >= 0 && next < 0; i = neighbour(s, at, "muffler", i + 1))
                if (i != prev) { next = i; muffler = true; }
        }
        if (next < 0) break;
        prev = at;
        at = next;
        double dia = num(s, at, "dia");
        if (muffler) {
            /* The core is a good deal narrower than the case round it. */
            add_loss(a, 1.0 + 25.0 * num(s, at, "backp"), circle_mm2(dia * 0.40));
        } else {
            add_loss(a, 0.3 + 0.030 * num(s, at, "length") / dia, circle_mm2(dia));
        }
    }
}

/* ------------------------------------------------------------------ read */

void fitment_read(const Scene *s, EngineModel *m, int ignition, Fitment *out)
{
    memset(out, 0, sizeof(*out));
    out->sample_cyl = -1;
    EngineSpec *spec = &out->spec;

    spec->cyc.bore_mm      = m->bore_mm;
    spec->cyc.stroke_mm    = m->stroke_mm;
    spec->cyc.rod_mm       = m->rod_mm;
    spec->cyc.clearance_cc = m->clearance_cc;
    if (!m->has_crank) return;

    /* The block the crank runs in, and the head bolted down onto it. */
    int block = -1, head = -1;
    if (m->crank_index >= 0) block = neighbour(s, m->crank_index, "cylinder_block", 0);
    if (block >= 0) {
        head = neighbour(s, block, "cylinder_head", 0);
        for (int g = neighbour(s, block, "head_gasket", 0); g >= 0; g = neighbour(s, block, "head_gasket", g + 1)) {
            int h = neighbour(s, g, "cylinder_head", 0);
            if (h >= 0) { head = h; out->has_gasket = true; break; }
        }
    }

    int cam  = (head >= 0) ? neighbour(s, head, "camshaft", 0) : -1;
    int pump = find_id(s, "fuel_pump"), tank = find_id(s, "fuel_tank");
    int dist = find_id(s, "distributor"), any_coil = find_id(s, "ignition_coil");

    double valves = (head >= 0) ? num(s, head, "valves") : 2.0;
    double n_in = ceil(valves * 0.5), n_ex = floor(valves * 0.5);

    int in_valve[ENGINE_MAX_CYL], ex_valve[ENGINE_MAX_CYL];
    int in_spring[ENGINE_MAX_CYL], ex_spring[ENGINE_MAX_CYL];
    int plug[ENGINE_MAX_CYL], coil[ENGINE_MAX_CYL], inj[ENGINE_MAX_CYL];

    /* Injectors serve the cylinder their rail position lines up with. One
     * not on a rail serves whichever cylinder is still without. */
    for (int c = 0; c < ENGINE_MAX_CYL; c++) inj[c] = -1;
    int inj_def = part_def_index("injector");
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < s->count; i++) {
            if (s->parts[i].def != inj_def) continue;
            int rail = neighbour(s, i, "fuel_rail", 0);
            if (pass == 0 && rail >= 0) {
                int c = copy_joined(s, i, rail, MOUNT_FLUID_PORT);
                if (c >= 0 && c < m->throw_count && inj[c] < 0) inj[c] = i;
            } else if (pass == 1 && rail < 0 && s->parts[i].link.parent_uid != 0) {
                for (int c = 0; c < m->throw_count; c++)
                    if (inj[c] < 0) { inj[c] = i; break; }
            }
        }
    }

    for (int c = 0; c < m->throw_count; c++) {
        in_valve[c] = ex_valve[c] = in_spring[c] = ex_spring[c] = plug[c] = coil[c] = -1;
        m->cyl[c].fires = false;
        if (m->cyl[c].piston_index < 0) continue;
        const PartInstance *piston = &s->parts[m->cyl[c].piston_index];
        unsigned miss = 0;

        /* ---- a hole of the right size in the right place */
        if (block < 0) {
            miss |= 1u << NEED_BLOCK;
        } else {
            int row = -1;
            const PartDef *bd = part_inst_def(&s->parts[block]);
            for (int i = 0; i < bd->mount_count; i++) if (bd->mounts[i].type == MOUNT_BORE) row = i;
            ResolvedMount bm;
            bool there = c < (int)(num(s, block, "cyl") + 0.5) &&
                         part_inst_find_mount(&s->parts[block], row, c, &bm) &&
                         fabsf(bm.pos.x - piston->pos.x) < 3.0f * MM_TO_WORLD;
            if (!there) miss |= 1u << NEED_BORE;
            double gap = num(s, block, "bore") - (double)part_inst_param_by_key(piston, "bore", 86.0f);
            if (gap < -0.02 || gap > 0.5) miss |= 1u << NEED_BORE_FIT;
        }

        /* ---- a lid, with valves that shut */
        bool lid = head >= 0 && c < (int)(num(s, head, "cyl") + 0.5) &&
                   (m->throw_count < 2 || fabs(num(s, head, "spacing") - num(s, block, "spacing")) < 3.0);
        if (!lid) {
            miss |= 1u << NEED_HEAD;
        } else {
            in_valve[c] = on_head(s, head, "intake_valve", MOUNT_VALVE_SEAT, c);
            ex_valve[c] = on_head(s, head, "exhaust_valve", MOUNT_VALVE_SEAT, c);
            if (in_valve[c] < 0) miss |= 1u << NEED_INTAKE_VALVE;
            if (ex_valve[c] < 0) miss |= 1u << NEED_EXHAUST_VALVE;
            if (in_valve[c] >= 0) in_spring[c] = neighbour(s, in_valve[c], "valve_spring", 0);
            if (ex_valve[c] >= 0) ex_spring[c] = neighbour(s, ex_valve[c], "valve_spring", 0);
            if ((in_valve[c] >= 0 && in_spring[c] < 0) || (ex_valve[c] >= 0 && ex_spring[c] < 0))
                miss |= 1u << NEED_SPRINGS;
            if (in_valve[c] >= 0 && ex_valve[c] >= 0) {
                /* Circles inside a circle: past about half the area there is
                 * no way to lay them out without them touching. */
                double di = num(s, in_valve[c], "head"), de = num(s, ex_valve[c], "head");
                double fill = (n_in * di * di + n_ex * de * de) / (m->bore_mm * m->bore_mm);
                if (fill > 0.50 || di + de > 0.97 * m->bore_mm) miss |= 1u << NEED_VALVE_ROOM;
            }
        }

        /* ---- something to open them, fuel, and a light */
        if (cam < 0 || num(s, cam, "lobes") < 2.0 * (c + 1) - 0.5) miss |= 1u << NEED_CAM;

        if (lid && ignition == IGN_SPARK) {
            plug[c] = on_head(s, head, "spark_plug", MOUNT_SPARK_HOLE, c);
            if (plug[c] < 0) {
                miss |= 1u << NEED_PLUG;
            } else {
                coil[c] = neighbour(s, plug[c], "ignition_coil", 0);
                if (coil[c] < 0 && dist >= 0 && c < (int)(num(s, dist, "cyl") + 0.5)) coil[c] = any_coil;
                if (coil[c] < 0) miss |= 1u << NEED_COIL;
            }
        }

        Airway probe;
        FuelSupply fs;
        memset(&probe, 0, sizeof(probe));
        memset(&fs, 0, sizeof(fs));
        if (lid) read_intake(s, head, c, 1, &probe, &fs);
        bool has_carb = fs.jet_mm > 0.0;
        if (inj[c] < 0 && !(has_carb && ignition == IGN_SPARK)) miss |= 1u << NEED_FUEL_METER;
        if (inj[c] >= 0 && pump < 0) miss |= 1u << NEED_FUEL_PUMP;
        if (tank < 0) miss |= 1u << NEED_FUEL_TANK;

        out->missing[c] = miss;
        out->sealed[c]  = (miss & ((1u << NEED_SEALING_COUNT) - 1u)) == 0;
        if (miss == 0) { out->firing++; m->cyl[c].fires = true; }
        else if (out->sealed[c]) out->motored++;
        else out->open++;
    }

    /* Measure the airway on a cylinder that fires, or failing that one that
     * at least has valves which move. */
    int pick = -1;
    unsigned no_air = ((1u << NEED_SEALING_COUNT) - 1u) | (1u << NEED_CAM);
    for (int c = 0; c < m->throw_count; c++) {
        if (m->cyl[c].piston_index < 0) continue;
        if (out->missing[c] == 0) { pick = c; break; }
        if (pick < 0 && (out->missing[c] & no_air) == 0) pick = c;
    }

    spec->firing  = out->firing;
    spec->motored = out->motored;
    spec->open    = out->open;
    spec->leak    = out->has_gasket ? 0.0 : 0.10;
    if (pick < 0) return;
    out->sample_cyl = pick;
    spec->air_known = true;

    Airway *a = &spec->air;
    int iv = in_valve[pick], ev = ex_valve[pick], is = in_spring[pick], es = ex_spring[pick];
    a->in_count = n_in;                 a->ex_count = n_ex;
    a->in_dia_mm = num(s, iv, "head");  a->ex_dia_mm = num(s, ev, "head");
    a->in_stem_mm = num(s, iv, "stem"); a->ex_stem_mm = num(s, ev, "stem");
    a->in_seat_deg = num(s, iv, "seat");a->ex_seat_deg = num(s, ev, "seat");
    a->duration_deg = num(s, cam, "duration");

    double lift = num(s, cam, "lift");
    a->in_lift_mm = lift * rocker_ratio(s, iv, is);
    a->ex_lift_mm = lift * rocker_ratio(s, ev, es);
    double in_max = spring_travel_mm(s, is), ex_max = spring_travel_mm(s, es);
    if (a->in_lift_mm > in_max) { a->in_lift_mm = in_max; out->lift_limited = true; }
    if (a->ex_lift_mm > ex_max) { a->ex_lift_mm = ex_max; out->lift_limited = true; }

    double fi = valve_float_rpm(s, iv, is, a->in_lift_mm, a->duration_deg);
    double fe = valve_float_rpm(s, ev, es, a->ex_lift_mm, a->duration_deg);
    spec->float_rpm = fi < fe ? fi : fe;

    int breathing = out->firing + out->motored;
    read_intake(s, head, pick, breathing, a, &spec->fuel);
    read_exhaust(s, head, pick, breathing, a);

    if (inj[pick] >= 0) spec->fuel.injector_cc_min = num(s, inj[pick], "flow");
    if (inj[pick] >= 0 && pump >= 0) {
        spec->fuel.pump_bar = num(s, pump, "press");
        spec->fuel.pump_l_h = num(s, pump, "flow");
    }
    if (coil[pick] >= 0) {
        spec->coil_kv     = num(s, coil[pick], "kv");
        spec->plug_gap_mm = num(s, plug[pick], "gap");
    }
}

/* ----------------------------------------------------------------- words */

Need fitment_first_missing(const Fitment *f, const EngineModel *m)
{
    for (int n = 0; n < NEED_COUNT; n++)
        for (int c = 0; c < m->throw_count; c++)
            if (m->cyl[c].piston_index >= 0 && (f->missing[c] & (1u << n))) return (Need)n;
    return NEED_COUNT;
}

void fitment_describe(const Fitment *f, const EngineModel *m, Need need, char *buf, int size)
{
    static const char *const SAYS[NEED_COUNT] = {
        [NEED_BLOCK]         = "the crankshaft is not in a cylinder block, so the pistons have no bores to seal in.",
        [NEED_BORE]          = "no bore in the block lines up with the piston. Match the cylinder count and spacing.",
        [NEED_BORE_FIT]      = "the piston does not fit the block's bore. Give both the same bore.",
        [NEED_HEAD]          = "no cylinder head bolted down over it, so there is nothing to compress against.",
        [NEED_INTAKE_VALVE]  = "no intake valve in the head: that port is just a hole.",
        [NEED_EXHAUST_VALVE] = "no exhaust valve in the head: that port is just a hole.",
        [NEED_VALVE_ROOM]    = "the valves are too big to fit in the bore side by side. Use smaller heads.",
        [NEED_SPRINGS]       = "a valve has no spring, so nothing shuts it.",
        [NEED_CAM]           = "no cam lobes to open the valves. It needs a camshaft in the head with two lobes per cylinder.",
        [NEED_FUEL_METER]    = "nothing feeds it fuel. Fit an injector to the fuel rail, or a carburettor to the intake.",
        [NEED_FUEL_PUMP]     = "the fuel injector has no fuel pump behind it.",
        [NEED_FUEL_TANK]     = "there is no fuel tank to draw from.",
        [NEED_PLUG]          = "no spark plug in the head to light the charge.",
        [NEED_COIL]          = "the spark plug has no ignition coil, so it cannot fire.",
    };
    if (need < 0 || need >= NEED_COUNT) { if (size > 0) buf[0] = '\0'; return; }

    int cyls[ENGINE_MAX_CYL], n = 0, with_piston = 0;
    for (int c = 0; c < m->throw_count; c++) {
        if (m->cyl[c].piston_index < 0) continue;
        with_piston++;
        if (f->missing[c] & (1u << need)) cyls[n++] = c + 1;
    }
    char who[64];
    if (n == with_piston) {
        snprintf(who, sizeof(who), n == 1 ? "The cylinder" : "Every cylinder");
    } else {
        int at = snprintf(who, sizeof(who), n == 1 ? "Cylinder" : "Cylinders");
        for (int i = 0; i < n && at < (int)sizeof(who) - 6; i++)
            at += snprintf(who + at, sizeof(who) - (size_t)at, "%s%d", i ? ", " : " ", cyls[i]);
    }
    snprintf(buf, (size_t)size, "%s: %s", who, SAYS[need]);
}
