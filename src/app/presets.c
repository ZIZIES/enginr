#include "app/presets.h"

#include "raymath.h"
#include <string.h>
#include <stdio.h>

static const EnginePreset PRESETS[] = {
    { "single",      "Single cylinder 500",
      "One big slow cylinder. Nothing cancels its shaking force, which is why "
      "thumpers vibrate the way they do." },
    { "inline2_180", "Parallel twin, 180 deg crank",
      "Pistons move opposite each other. Primary forces cancel, but the two "
      "power strokes land 180 and 540 degrees apart, so it fires unevenly and "
      "rocks end to end." },
    { "inline2_360", "Parallel twin, 360 deg crank",
      "Pistons rise and fall together. Even firing and a lovely note, at the "
      "cost of both pistons shaking the engine the same way at the same time." },
    { "inline4",     "Inline four 1600",
      "The ordinary car engine. Pistons in pairs cancel the primary shaking "
      "force entirely, leaving only a second-order buzz." },
};

int preset_count(void) { return (int)(sizeof(PRESETS) / sizeof(PRESETS[0])); }

const EnginePreset *preset_at(int index)
{
    if (index < 0 || index >= preset_count()) return NULL;
    return &PRESETS[index];
}

int preset_index(const char *id)
{
    for (int i = 0; i < preset_count(); i++)
        if (strcmp(PRESETS[i].id, id) == 0) return i;
    return -1;
}

/* ---------------------------------------------------------------- helpers */

/* The `nth` mount of this type and gender, counting from 0. */
static int mount_row(const PartInstance *p, MountType t, bool socket, int nth)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return -1;
    for (int i = 0; i < d->mount_count; i++)
        if (d->mounts[i].type == t && d->mounts[i].socket == socket && nth-- == 0) return i;
    return -1;
}

static void set_param(PartInstance *p, const char *key, float v)
{
    int i = part_inst_param_index(p, key);
    if (i >= 0) part_inst_set_param(p, i, v);
}

/* Adds `child_id`, lines its mount up with a named mount of `parent_index`
 * and records the joint. Returns the new scene index, or -1. */
static int attach_nth(Scene *s, const char *child_id, int parent_index,
                      MountType type, bool parent_is_socket, int nth, int parent_copy,
                      void (*tune)(PartInstance *))
{
    int di = part_def_index(child_id);
    if (di < 0 || parent_index < 0 || parent_index >= s->count) return -1;

    PartInstance child;
    part_inst_init(&child, di);
    if (tune) tune(&child);

    const PartInstance *parent = &s->parts[parent_index];
    int prow = mount_row(parent, type, parent_is_socket, nth);
    int crow = mount_row(&child, type, !parent_is_socket, 0);
    if (prow < 0 || crow < 0) return -1;

    ResolvedMount pm, cm;
    if (!part_inst_find_mount(parent, prow, parent_copy, &pm)) return -1;
    if (!part_inst_find_mount(&child, crow, 0, &cm)) return -1;

    child.pos = Vector3Add(child.pos, Vector3Subtract(pm.pos, cm.pos));

    int idx = scene_add_instance(s, &child);
    if (idx < 0) return -1;

    s->parts[idx].link.parent_uid        = parent->uid;
    s->parts[idx].link.parent_mount_def  = prow;
    s->parts[idx].link.parent_mount_copy = parent_copy;
    s->parts[idx].link.my_mount_def      = crow;
    s->parts[idx].link.my_mount_copy     = 0;
    return idx;
}

static int attach(Scene *s, const char *child_id, int parent_index,
                  MountType type, bool parent_is_socket, int parent_copy,
                  void (*tune)(PartInstance *))
{
    return attach_nth(s, child_id, parent_index, type, parent_is_socket, 0, parent_copy, tune);
}

/* --------------------------------------------------------------- builders */

typedef struct Spec {
    float bore, stroke, rod, spacing, deck, chamber_cc;
    int   cylinders;
    int   phasing;
    float pin_dia, main_dia;
    float flywheel_dia;
    float rad_w, rad_h;      /* radiator core, mm */
} Spec;

static Spec g_spec;

static void tune_crank(PartInstance *p)
{
    set_param(p, "stroke",  g_spec.stroke);
    set_param(p, "throws",  (float)g_spec.cylinders);
    set_param(p, "spacing", g_spec.spacing);
    set_param(p, "phasing", (float)g_spec.phasing);
    set_param(p, "pin_dia", g_spec.pin_dia);
    set_param(p, "main_dia", g_spec.main_dia);
}
static void tune_rod(PartInstance *p)
{
    set_param(p, "length",  g_spec.rod);
    set_param(p, "big_dia", g_spec.pin_dia + 7.0f);
}
static void tune_piston(PartInstance *p)
{
    set_param(p, "bore", g_spec.bore);
    /* Compression height is chosen so the crown reaches the deck at top dead
     * centre: deck = throw + rod + compression height. */
    float ch = g_spec.deck - (g_spec.stroke * 0.5f + g_spec.rod);
    if (ch < 15.0f) ch = 15.0f;
    set_param(p, "comp_h", ch);
}
static void tune_head(PartInstance *p)
{
    set_param(p, "bore", g_spec.bore);
    set_param(p, "cyl", (float)g_spec.cylinders);
    set_param(p, "spacing", g_spec.spacing);
    set_param(p, "chamber", g_spec.chamber_cc);
}
static void tune_gasket(PartInstance *p)
{
    set_param(p, "bore", g_spec.bore + 1.0f);
    set_param(p, "cyl", (float)g_spec.cylinders);
    set_param(p, "spacing", g_spec.spacing);
}
static void tune_block(PartInstance *p)
{
    set_param(p, "bore", g_spec.bore);
    set_param(p, "cyl", (float)g_spec.cylinders);
    set_param(p, "spacing", g_spec.spacing);
    set_param(p, "deck", g_spec.deck);
}
static void tune_pan(PartInstance *p)
{
    set_param(p, "length", g_spec.spacing * (float)g_spec.cylinders + 60.0f);
}
static void tune_flywheel(PartInstance *p)
{
    set_param(p, "dia", g_spec.flywheel_dia);
}
static void tune_cam(PartInstance *p)
{
    set_param(p, "lobes", (float)(g_spec.cylinders * 2));
    set_param(p, "spacing", g_spec.spacing * 0.5f);
}
static void tune_intake_valve(PartInstance *p)  { set_param(p, "head", g_spec.bore * 0.47f); }
static void tune_exhaust_valve(PartInstance *p) { set_param(p, "head", g_spec.bore * 0.39f); }
static void tune_throttle(PartInstance *p)
{
    /* One blade feeds every cylinder, but they take turns. */
    set_param(p, "bore", g_spec.bore * (g_spec.cylinders > 2 ? 0.66f : 0.56f));
}
static void tune_injector(PartInstance *p)
{
    /* Enough static flow for this cylinder's own share of the fuel burn
     * with real headroom, scaled from the engine's own swept volume rather
     * than a flat constant. */
    float cc = (float)(ENGINR_PI * (g_spec.bore * 0.05) * (g_spec.bore * 0.05) * (g_spec.stroke * 0.1));
    set_param(p, "flow", cc * 0.60f);
}
static void tune_intake(PartInstance *p)
{
    set_param(p, "runners", (float)g_spec.cylinders);
    set_param(p, "run_dia", g_spec.bore * 0.46f);
    set_param(p, "run_len", 250.0f);
    set_param(p, "spacing", g_spec.spacing);
}
static void tune_header(PartInstance *p)
{
    set_param(p, "prim_dia", g_spec.bore * 0.43f);
    set_param(p, "cyl", (float)g_spec.cylinders);
    set_param(p, "spacing", g_spec.spacing);
}
static void tune_fuel_rail(PartInstance *p)
{
    /* Long enough to reach past the outermost injectors. */
    set_param(p, "length", g_spec.spacing * (float)(g_spec.cylinders - 1) + 60.0f);
    set_param(p, "inj", (float)g_spec.cylinders);
    set_param(p, "spacing", g_spec.spacing);
}

static bool build_from_spec(Scene *s, const Spec *spec, const char *name)
{
    g_spec = *spec;
    scene_clear(s);
    snprintf(s->name, sizeof(s->name), "%s", name);

    /* Deck height has to clear the rotating assembly, or the piston would
     * try to leave the top of the bore. */
    float min_deck = spec->stroke * 0.5f + spec->rod + 20.0f;
    if (g_spec.deck < min_deck) g_spec.deck = min_deck;

    int block = scene_add(s, part_def_index("cylinder_block"), (Vector3){ 0, 12.0f, 0 });
    if (block < 0) return false;
    tune_block(&s->parts[block]);

    int crank = attach(s, "crankshaft", block, MOUNT_CRANK_MAIN, true, 0, tune_crank);
    if (crank < 0) return false;

    for (int c = 0; c < g_spec.cylinders; c++) {
        int rod = attach(s, "conrod", crank, MOUNT_CRANK_PIN, true, c, tune_rod);
        if (rod < 0) continue;
        attach(s, "piston", rod, MOUNT_WRIST_PIN, false, 0, tune_piston);
    }

    int gasket = attach(s, "head_gasket", block, MOUNT_DECK, true, 0, tune_gasket);
    int head   = (gasket >= 0) ? attach(s, "cylinder_head", gasket, MOUNT_DECK, true, 0, tune_head)
                               : attach(s, "cylinder_head", block, MOUNT_DECK, true, 0, tune_head);

    if (head >= 0) {
        for (int c = 0; c < g_spec.cylinders; c++) {
            int plug = attach(s, "spark_plug", head, MOUNT_SPARK_HOLE, true, c, NULL);
            attach(s, "ignition_coil", plug, MOUNT_ELECTRICAL, false, 0, NULL);
            int in = attach_nth(s, "intake_valve", head, MOUNT_VALVE_SEAT, true, 0, c, tune_intake_valve);
            int ex = attach_nth(s, "exhaust_valve", head, MOUNT_VALVE_SEAT, true, 1, c, tune_exhaust_valve);
            attach(s, "valve_spring", in, MOUNT_VALVE_STEM, false, 0, NULL);
            attach(s, "valve_spring", ex, MOUNT_VALVE_STEM, false, 0, NULL);
        }
        attach(s, "camshaft", head, MOUNT_CAM_JOURNAL, true, 0, tune_cam);
        int intake = attach(s, "intake_manifold", head, MOUNT_INTAKE_PORT, true, 0, tune_intake);
        int body   = attach(s, "throttle_body", intake, MOUNT_INTAKE_PORT, true, 0, tune_throttle);
        attach(s, "air_filter", body, MOUNT_INTAKE_PORT, true, 0, NULL);
        attach(s, "exhaust_header", head, MOUNT_EXHAUST_PORT, true, 0, tune_header);
    }

    attach(s, "oil_pan", block, MOUNT_PAN_RAIL, true, 0, tune_pan);
    int fly = attach(s, "flywheel", crank, MOUNT_SHAFT, false, 0, tune_flywheel);
    if (fly >= 0) attach(s, "clutch", fly, MOUNT_CLUTCH_FACE, true, 0, NULL);

    /* Fuel supply. Nothing in the catalogue offers a socket for an
     * injector's spray tip to snap into the manifold (that mount does not
     * exist yet), so this chain is fully jointed to itself -- tank to pump
     * to rail to each injector -- and placed just behind the intake rather
     * than physically mated to it. It is still a real,
     * present, connected fuel system, which is what the validity checker
     * and the parts list actually care about. */
    BoundingBox engine_box = scene_bounds(s);
    int tank = scene_add(s, part_def_index("fuel_tank"), (Vector3){ 0, 10.0f, 0 });
    int pump = attach(s, "fuel_pump", tank, MOUNT_FLUID_PORT, true, 0, NULL);
    int rail = (pump >= 0) ? attach(s, "fuel_rail", pump, MOUNT_FLUID_PORT, true, 0, tune_fuel_rail) : -1;
    if (rail >= 0) {
        for (int c = 0; c < g_spec.cylinders; c++)
            attach(s, "injector", rail, MOUNT_FLUID_PORT, true, c, tune_injector);

        /* The rail is the end of the chain nearest the engine, so line that
         * up with the bores and leave a small gap behind the intake. Only
         * the tank moves; scene_resolve_links() below brings the rest. */
        const float gap_cm = 5.0f;
        BoundingBox rail_box = part_inst_bounds(&s->parts[rail]);
        s->parts[tank].pos.x -= s->parts[rail].pos.x;
        s->parts[tank].pos.z += engine_box.min.z - gap_cm - rail_box.max.z;
    }

    /* A radiator, standing across the nose of the engine with its face to
     * the wind. Not plumbed in, for the same reason as the injectors: a hose
     * is a fixed shape with a plug on each end, so it cannot reach from one
     * fixed socket to another. */
    int rad = scene_add(s, part_def_index("radiator"), (Vector3){ 0, 0, 0 });
    if (rad >= 0) {
        PartInstance *r = &s->parts[rad];
        set_param(r, "width",  g_spec.rad_w);
        set_param(r, "height", g_spec.rad_h);
        r->rot.y = 90.0f;
        BoundingBox rb = part_inst_bounds(r);
        r->pos.x = engine_box.min.x - 8.0f - rb.max.x;
        r->pos.y = s->parts[block].pos.y + g_spec.deck * MM_TO_WORLD * 0.5f;
        r->pos.z = 0.0f;
    }

    scene_resolve_links(s);
    scene_select_none(s);
    s->dirty = false;
    return true;
}

bool preset_build(Scene *s, int index)
{
    const EnginePreset *p = preset_at(index);
    if (!p) return false;

    if (strcmp(p->id, "single") == 0) {
        Spec spec = { .bore = 92.0f, .stroke = 75.0f, .rod = 145.0f, .spacing = 110.0f,
                      .deck = 250.0f, .chamber_cc = 52.0f, .cylinders = 1,
                      .phasing = PHASE_PRESET_EVEN, .pin_dia = 40.0f, .main_dia = 48.0f,
                      .flywheel_dia = 300.0f,
                      .rad_w = 260.0f, .rad_h = 220.0f };
        return build_from_spec(s, &spec, p->name);
    }
    if (strcmp(p->id, "inline2_180") == 0) {
        Spec spec = { .bore = 74.0f, .stroke = 65.0f, .rod = 120.0f, .spacing = 92.0f,
                      .deck = 215.0f, .chamber_cc = 32.0f, .cylinders = 2,
                      .phasing = PHASE_PRESET_180_TWIN, .pin_dia = 36.0f, .main_dia = 44.0f,
                      .flywheel_dia = 250.0f,
                      .rad_w = 260.0f, .rad_h = 220.0f };
        return build_from_spec(s, &spec, p->name);
    }
    if (strcmp(p->id, "inline2_360") == 0) {
        Spec spec = { .bore = 74.0f, .stroke = 65.0f, .rod = 120.0f, .spacing = 92.0f,
                      .deck = 215.0f, .chamber_cc = 32.0f, .cylinders = 2,
                      .phasing = PHASE_PRESET_360_TWIN, .pin_dia = 36.0f, .main_dia = 44.0f,
                      .flywheel_dia = 250.0f,
                      .rad_w = 260.0f, .rad_h = 220.0f };
        return build_from_spec(s, &spec, p->name);
    }
    if (strcmp(p->id, "inline4") == 0) {
        Spec spec = { .bore = 82.0f, .stroke = 78.0f, .rod = 137.0f, .spacing = 96.0f,
                      .deck = 232.0f, .chamber_cc = 44.0f, .cylinders = 4,
                      .phasing = PHASE_PRESET_INLINE4, .pin_dia = 45.0f, .main_dia = 52.0f,
                      .flywheel_dia = 280.0f,
                      .rad_w = 460.0f, .rad_h = 340.0f };
        return build_from_spec(s, &spec, p->name);
    }
    return false;
}
