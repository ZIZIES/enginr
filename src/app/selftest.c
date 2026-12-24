#include "app/selftest.h"

#include "parts/part_inst.h"
#include "scene/scene.h"
#include "app/undo.h"
#include "sim/engine.h"
#include "sim/cycle.h"
#include "sim/perf.h"
#include "sim/fuel.h"
#include "sim/atmosphere.h"
#include "sim/thermal.h"
#include "sim/balance.h"
#include "sim/validity.h"
#include "sim/dyno.h"
#include "sim/loads.h"
#include "audio/exhaust.h"
#include "app/app.h"
#include "app/presets.h"
#include "app/project.h"
#include "export/case_gen.h"
#include "export/scad_gen.h"
#include "export/csv_export.h"

#include "raymath.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

static int g_fail = 0;
static int g_pass = 0;

static void check(bool ok, const char *fmt, ...)
{
    va_list ap;
    char msg[256];
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    if (ok) { g_pass++; printf("  ok    %s\n", msg); }
    else    { g_fail++; printf("  FAIL  %s\n", msg); }
}

static void check_near(float got, float want, float tol, const char *what)
{
    check(fabsf(got - want) <= tol, "%s = %.4f (expected %.4f +/- %.3f)", what, got, want, tol);
}

/* ------------------------------------------------------------ catalogue */

static void test_catalogue(void)
{
    printf("catalogue\n");
    int n = part_def_count();
    check(n >= 50, "%d parts in the table", n);

    int bad_params = 0, bad_prims = 0, bad_ids = 0, bad_range = 0;
    for (int i = 0; i < n; i++) {
        const PartDef *d = part_def_at(i);
        if (d->param_count <= 0) { bad_params++; printf("        %s has no parameters\n", d->id); }
        if (d->prim_count  <= 0) { bad_prims++;  printf("        %s has no geometry\n", d->id); }
        for (int j = 0; j < i; j++)
            if (strcmp(part_def_at(j)->id, d->id) == 0) { bad_ids++; printf("        duplicate id %s\n", d->id); }
        for (int p = 0; p < d->param_count; p++) {
            const ParamDef *pd = &d->params[p];
            if (pd->def < pd->min - 1e-4f || pd->def > pd->max + 1e-4f) {
                bad_range++;
                printf("        %s.%s default %.3f outside [%.3f, %.3f]\n",
                       d->id, pd->key, pd->def, pd->min, pd->max);
            }
        }
    }
    check(bad_params == 0, "every part exposes parameters");
    check(bad_prims  == 0, "every part has geometry");
    check(bad_ids    == 0, "part ids are unique");
    check(bad_range  == 0, "parameter defaults sit inside their ranges");

    /* Every part must produce a finite, non-empty box and a sane mass. */
    int bad_box = 0, bad_mass = 0;
    for (int i = 0; i < n; i++) {
        PartInstance p;
        part_inst_init(&p, i);
        BoundingBox bb = part_inst_bounds(&p);
        float dx = bb.max.x - bb.min.x, dy = bb.max.y - bb.min.y, dz = bb.max.z - bb.min.z;
        if (!(dx > 0.0f && dy > 0.0f && dz > 0.0f) || !isfinite(dx + dy + dz)) {
            bad_box++;
            printf("        %s box %.3f x %.3f x %.3f\n", part_def_at(i)->id, dx, dy, dz);
        }
        float m = part_inst_mass(&p);
        if (!(m > 0.0f) || m > 500.0f) {
            bad_mass++;
            printf("        %s mass %.3f kg\n", part_def_at(i)->id, m);
        }
    }
    check(bad_box  == 0, "every part has a real bounding box");
    check(bad_mass == 0, "every part has a plausible mass");
}

/* ----------------------------------------------------------- expressions */

static void test_crank_geometry(void)
{
    printf("crankshaft geometry\n");
    PartInstance crank;
    part_inst_init(&crank, part_def_index("crankshaft"));

    int i_stroke = part_inst_param_index(&crank, "stroke");
    int i_throws = part_inst_param_index(&crank, "throws");
    int i_phase  = part_inst_param_index(&crank, "phasing");
    check(i_stroke >= 0 && i_throws >= 0 && i_phase >= 0, "crank parameters are addressable");

    part_inst_set_param(&crank, i_stroke, 70.0f);
    part_inst_set_param(&crank, i_throws, 2.0f);
    part_inst_set_param(&crank, i_phase, (float)PHASE_PRESET_180_TWIN);

    ResolvedMount ms[MAX_RESOLVED_MOUNTS];
    int n = part_inst_mounts(&crank, ms, MAX_RESOLVED_MOUNTS);

    int pins = 0;
    float pin_y[8] = { 0 };
    for (int i = 0; i < n; i++)
        if (ms[i].type == MOUNT_CRANK_PIN && pins < 8) pin_y[pins++] = ms[i].pos.y;

    check(pins == 2, "two throws produce two rod journals (got %d)", pins);

    /* Throw radius is half the stroke: 35 mm = 3.5 scene units. */
    if (pins == 2) {
        check_near(pin_y[0], 3.5f, 0.02f, "throw 1 height");
        check_near(pin_y[1], -3.5f, 0.02f, "throw 2 height at 180 deg");
    }

    /* 360 degree crank: both throws together. */
    part_inst_set_param(&crank, i_phase, (float)PHASE_PRESET_360_TWIN);
    n = part_inst_mounts(&crank, ms, MAX_RESOLVED_MOUNTS);
    pins = 0;
    for (int i = 0; i < n; i++)
        if (ms[i].type == MOUNT_CRANK_PIN && pins < 8) pin_y[pins++] = ms[i].pos.y;
    if (pins == 2) {
        check_near(pin_y[0], 3.5f, 0.02f, "360 crank throw 1 height");
        check_near(pin_y[1], 3.5f, 0.02f, "360 crank throw 2 height");
    }

    /* Stroke drives the throw radius. */
    part_inst_set_param(&crank, i_stroke, 100.0f);
    n = part_inst_mounts(&crank, ms, MAX_RESOLVED_MOUNTS);
    for (int i = 0; i < n; i++)
        if (ms[i].type == MOUNT_CRANK_PIN) { check_near(ms[i].pos.y, 5.0f, 0.02f, "100 mm stroke gives a 50 mm throw"); break; }

    /* Four throws, four journals. */
    part_inst_set_param(&crank, i_throws, 4.0f);
    part_inst_set_param(&crank, i_phase, (float)PHASE_PRESET_INLINE4);
    n = part_inst_mounts(&crank, ms, MAX_RESOLVED_MOUNTS);
    pins = 0;
    for (int i = 0; i < n; i++) if (ms[i].type == MOUNT_CRANK_PIN) pins++;
    check(pins == 4, "four throws produce four rod journals (got %d)", pins);
}

/* --------------------------------------------------------------- snapping */

static void test_snapping(void)
{
    printf("mount snapping\n");
    Scene s;
    scene_init(&s);

    int ci = scene_add(&s, part_def_index("crankshaft"), (Vector3){ 0, 10, 0 });
    check(ci >= 0, "crankshaft placed");

    /* Where is the first rod journal? */
    ResolvedMount cm[MAX_RESOLVED_MOUNTS];
    int cn = part_inst_mounts(&s.parts[ci], cm, MAX_RESOLVED_MOUNTS);
    Vector3 pin = { 0, 0, 0 };
    bool found_pin = false;
    for (int i = 0; i < cn; i++)
        if (cm[i].type == MOUNT_CRANK_PIN) { pin = cm[i].pos; found_pin = true; break; }
    check(found_pin, "crankshaft exposes a rod journal");

    /* A rod dropped nearby should be pulled onto it. */
    PartInstance rod;
    part_inst_init(&rod, part_def_index("conrod"));
    rod.pos = (Vector3){ pin.x + 1.2f, pin.y + 0.9f, pin.z - 0.6f };

    SnapResult sr = scene_find_snap(&s, &rod, -1, 2.5f);
    check(sr.found, "rod within range snaps to the crank pin");
    check(sr.type == MOUNT_CRANK_PIN, "snapped on a crank pin, not something else");

    if (sr.found) {
        rod.pos = Vector3Add(rod.pos, sr.offset);
        ResolvedMount rm[MAX_RESOLVED_MOUNTS];
        int rn = part_inst_mounts(&rod, rm, MAX_RESOLVED_MOUNTS);
        float d = 1e9f;
        for (int i = 0; i < rn; i++)
            if (rm[i].type == MOUNT_CRANK_PIN) { d = Vector3Distance(rm[i].pos, pin); break; }
        check(d < 0.001f, "big end lands exactly on the pin (%.5f apart)", d);
    }

    /* Far away, nothing should happen. */
    PartInstance far_rod = rod;
    far_rod.pos = (Vector3){ 60, 60, 60 };
    SnapResult none = scene_find_snap(&s, &far_rod, -1, 2.5f);
    check(!none.found, "a rod parked far away does not snap");

    /* Incompatible types must never snap: a radiator has fluid ports only. */
    PartInstance rad;
    part_inst_init(&rad, part_def_index("radiator"));
    rad.pos = pin;
    SnapResult bad = scene_find_snap(&s, &rad, -1, 2.5f);
    check(!bad.found, "a radiator does not snap onto a crank pin");
}

/* ---------------------------------------------------------------- joints */

static void test_links(void)
{
    printf("live joints\n");
    Scene s;
    scene_init(&s);

    int ci = scene_add(&s, part_def_index("crankshaft"), (Vector3){ 0, 10, 0 });
    int i_stroke = part_inst_param_index(&s.parts[ci], "stroke");
    part_inst_set_param(&s.parts[ci], i_stroke, 70.0f);

    /* Attach a rod to the first rod journal, the way a drop would. */
    PartInstance rod;
    part_inst_init(&rod, part_def_index("conrod"));
    rod.pos = (Vector3){ 0, 10, 0 };
    SnapResult sr = scene_find_snap(&s, &rod, -1, 1.0e6f);
    check(sr.found, "rod finds the crank journal");
    rod.pos = Vector3Add(rod.pos, sr.offset);
    int ri = scene_add_instance(&s, &rod);
    scene_link(&s, ri, &sr);
    scene_resolve_links(&s);

    float y_before = s.parts[ri].pos.y;

    /* Now stretch the stroke. The journal rises by half the extra stroke:
     * 70 -> 110 mm moves the throw radius from 35 to 55 mm, so the rod
     * should climb 20 mm, which is 2 scene units. */
    part_inst_set_param(&s.parts[ci], i_stroke, 110.0f);
    scene_resolve_links(&s);
    float y_after = s.parts[ri].pos.y;

    check_near(y_after - y_before, 2.0f, 0.02f, "rod follows the stroke change");

    /* And the joint really is still closed. */
    ResolvedMount pm, cm;
    part_inst_find_mount(&s.parts[ci], s.parts[ri].link.parent_mount_def,
                         s.parts[ri].link.parent_mount_copy, &pm);
    part_inst_find_mount(&s.parts[ri], s.parts[ri].link.my_mount_def,
                         s.parts[ri].link.my_mount_copy, &cm);
    check(Vector3Distance(pm.pos, cm.pos) < 0.001f, "big end is still on the journal");

    /* Turning the crank down to one throw must not orphan the rod. */
    int i_throws = part_inst_param_index(&s.parts[ci], "throws");
    part_inst_set_param(&s.parts[ci], i_throws, 1.0f);
    scene_resolve_links(&s);
    part_inst_find_mount(&s.parts[ci], s.parts[ri].link.parent_mount_def,
                         s.parts[ri].link.parent_mount_copy, &pm);
    part_inst_find_mount(&s.parts[ri], s.parts[ri].link.my_mount_def,
                         s.parts[ri].link.my_mount_copy, &cm);
    check(Vector3Distance(pm.pos, cm.pos) < 0.001f, "rod moves to the surviving journal");

    /* Detaching frees it. */
    scene_unlink(&s, ri);
    float y_free = s.parts[ri].pos.y;
    part_inst_set_param(&s.parts[ci], i_stroke, 60.0f);
    scene_resolve_links(&s);
    check_near(s.parts[ri].pos.y, y_free, 0.001f, "a detached rod stays put");
}

/* ------------------------------------------------------------------ undo */

static void test_undo(void)
{
    printf("undo\n");
    Scene s;
    UndoStack u;
    scene_init(&s);
    undo_init(&u);
    undo_reset(&u, &s);

    scene_add(&s, part_def_index("piston"), (Vector3){ 0, 0, 0 });   undo_commit(&u, &s, "add 1");
    scene_add(&s, part_def_index("conrod"), (Vector3){ 5, 0, 0 });   undo_commit(&u, &s, "add 2");
    scene_add(&s, part_def_index("flywheel"), (Vector3){ 10, 0, 0 });undo_commit(&u, &s, "add 3");
    check(s.count == 3, "three parts placed");

    undo_undo(&u, &s);  check(s.count == 2, "one undo leaves two parts");
    undo_undo(&u, &s);  check(s.count == 1, "two undos leave one part");
    undo_redo(&u, &s);  check(s.count == 2, "redo brings it back");

    /* A fresh edit after undoing must discard the redo branch. */
    scene_add(&s, part_def_index("camshaft"), (Vector3){ -5, 0, 0 });
    undo_commit(&u, &s, "add 4");
    check(!undo_can_redo(&u), "editing after an undo clears the redo history");
    check(s.count == 3, "scene has three parts again");

    undo_free(&u);
}

/* ---------------------------------------------------------- kinematics */

static void test_kinematics(void)
{
    printf("crank-slider kinematics\n");

    /* 86 x 70 bore and stroke on a 130 mm rod, spinning at 3000 rpm.
     * Everything below was worked out by hand from the geometry. */
    SliderCrank c = { .stroke_mm = 70.0, .rod_mm = 130.0, .bore_mm = 86.0, .phase_deg = 0.0 };
    SliderState st;

    kin_solve(&c, 0.0, 3000.0, &st);
    check_near((float)st.pos_mm, 0.0f, 0.001f, "TDC: piston is at the top");
    check_near((float)st.height_mm, 165.0f, 0.001f, "TDC: pin sits at throw + rod = 165 mm");
    check_near((float)st.vel_ms, 0.0f, 0.001f, "TDC: piston is momentarily stopped");
    /* a = w^2 * (r + r^2/l) = 98696 * (0.035 + 0.001225/0.130) */
    check_near((float)st.accel_g, 447.08f, 0.5f, "TDC: acceleration in g");

    kin_solve(&c, 180.0, 3000.0, &st);
    check_near((float)st.pos_mm, 70.0f, 0.001f, "BDC: piston has travelled one full stroke");
    check_near((float)st.height_mm, 95.0f, 0.001f, "BDC: pin sits at rod - throw = 95 mm");
    check_near((float)st.vel_ms, 0.0f, 0.001f, "BDC: piston is momentarily stopped");
    /* a = w^2 * (-r + r^2/l) */
    check_near((float)st.accel_g, -257.36f, 0.5f, "BDC: acceleration is lower and reversed");

    /* The classic asymmetry: TDC pulls harder than BDC pushes. */
    SliderState top, bot;
    kin_solve(&c, 0.0, 3000.0, &top);
    kin_solve(&c, 180.0, 3000.0, &bot);
    check(fabs(top.accel_g) > fabs(bot.accel_g),
          "TDC acceleration exceeds BDC (%.0f g vs %.0f g)", top.accel_g, fabs(bot.accel_g));

    check_near((float)kin_peak_accel_g(&c, 3000.0), 447.08f, 0.5f, "peak acceleration over the revolution");
    check_near((float)kin_mean_piston_speed(70.0, 3000.0), 7.0f, 0.001f, "mean piston speed at 3000 rpm");
    check_near((float)kin_swept_volume_cc(86.0, 70.0), 406.65f, 0.05f, "swept volume of one cylinder");
    check_near((float)kin_rod_ratio(130.0, 70.0), 1.857f, 0.002f, "rod to stroke ratio");

    /* Acceleration scales with the square of speed. */
    SliderState a3, a6;
    kin_solve(&c, 0.0, 3000.0, &a3);
    kin_solve(&c, 0.0, 6000.0, &a6);
    check_near((float)(a6.accel_g / a3.accel_g), 4.0f, 0.01f, "doubling rpm quadruples acceleration");

    /* Motion is symmetric about TDC. */
    SliderState p60, m60;
    kin_solve(&c, 60.0, 3000.0, &p60);
    kin_solve(&c, -60.0, 3000.0, &m60);
    check_near((float)p60.pos_mm, (float)m60.pos_mm, 0.001f, "position is symmetric either side of TDC");

    /* Half stroke does not happen at 90 degrees: the rod angle delays it. */
    SliderState at90;
    kin_solve(&c, 90.0, 3000.0, &at90);
    check(at90.pos_mm > 35.0, "at 90 deg the piston is already past half stroke (%.2f mm)", at90.pos_mm);

    /* A shorter rod makes everything more violent. */
    SliderCrank shortrod = c;
    shortrod.rod_mm = 105.0;
    check(kin_peak_accel_g(&shortrod, 3000.0) > kin_peak_accel_g(&c, 3000.0),
          "a shorter rod raises peak piston acceleration");

    /* Phasing offsets the whole motion. */
    SliderCrank second = c;
    second.phase_deg = 180.0;
    SliderState s1, s2;
    kin_solve(&c, 0.0, 3000.0, &s1);
    kin_solve(&second, 0.0, 3000.0, &s2);
    check_near((float)(s2.pos_mm - s1.pos_mm), 70.0f, 0.001f,
               "a 180 degree twin has one piston up while the other is down");

    second.phase_deg = 0.0;
    kin_solve(&second, 0.0, 3000.0, &s2);
    check_near((float)(s2.pos_mm - s1.pos_mm), 0.0f, 0.001f,
               "a 360 degree twin has both pistons together");
}

/* ------------------------------------------------------ animated assembly */

static void test_engine_pose(void)
{
    printf("assembly animation\n");
    Scene s;
    scene_init(&s);

    int ci = scene_add(&s, part_def_index("crankshaft"), (Vector3){ 0, 20, 0 });
    part_inst_set_param(&s.parts[ci], part_inst_param_index(&s.parts[ci], "stroke"), 70.0f);
    part_inst_set_param(&s.parts[ci], part_inst_param_index(&s.parts[ci], "throws"), 2.0f);
    part_inst_set_param(&s.parts[ci], part_inst_param_index(&s.parts[ci], "phasing"),
                        (float)PHASE_PRESET_180_TWIN);

    /* Two rods on the two journals, a piston on each rod. */
    for (int t = 0; t < 2; t++) {
        PartInstance rod;
        part_inst_init(&rod, part_def_index("conrod"));
        rod.pos = s.parts[ci].pos;
        SnapResult sr = scene_find_snap(&s, &rod, -1, 1.0e6f);
        /* Steer the rod onto journal t. */
        sr.target_copy = t;
        ResolvedMount pm;
        part_inst_find_mount(&s.parts[ci], sr.target_def, t, &pm);
        ResolvedMount rm;
        part_inst_find_mount(&rod, sr.my_def, sr.my_copy, &rm);
        rod.pos = Vector3Add(rod.pos, Vector3Subtract(pm.pos, rm.pos));
        int ri = scene_add_instance(&s, &rod);
        scene_link(&s, ri, &sr);

        PartInstance pist;
        part_inst_init(&pist, part_def_index("piston"));
        pist.pos = s.parts[ri].pos;
        SnapResult ps = scene_find_snap(&s, &pist, -1, 1.0e6f);
        check(ps.found && ps.target_part == ri, "piston %d attaches to its rod", t + 1);
        pist.pos = Vector3Add(pist.pos, ps.offset);
        int pi = scene_add_instance(&s, &pist);
        scene_link(&s, pi, &ps);
    }
    scene_resolve_links(&s);

    EngineModel em;
    engine_build(&s, &em);
    check(em.has_crank && em.runnable, "engine model recognises the assembly");
    check(em.throw_count == 2, "two throws found");
    check(em.cyl_count == 2, "two rods found (got %d)", em.cyl_count);
    check(em.cyl[0].piston_index >= 0 && em.cyl[1].piston_index >= 0, "both pistons found");
    check_near((float)em.displacement_cc, 813.3f, 1.0f, "displacement of an 86 x 70 twin");

    /* Pose at top dead centre for cylinder 1, then half a turn later. */
    engine_apply_pose(&s, &em, 0.0);
    float top1 = s.parts[em.cyl[0].piston_index].pos.y;
    float bot2 = s.parts[em.cyl[1].piston_index].pos.y;

    /* 180 deg crank: the two pistons must be 70 mm = 7 scene units apart. */
    check_near(top1 - bot2, 7.0f, 0.02f, "180 deg crank holds the pistons one stroke apart");

    engine_apply_pose(&s, &em, 180.0);
    float after1 = s.parts[em.cyl[0].piston_index].pos.y;
    check_near(top1 - after1, 7.0f, 0.02f, "half a turn drops piston 1 by the full stroke");

    engine_apply_pose(&s, &em, 360.0);
    float back1 = s.parts[em.cyl[0].piston_index].pos.y;
    check_near(back1, top1, 0.02f, "a full turn brings piston 1 back to the top");

    /* The rod really does lean over on the way down. */
    engine_apply_pose(&s, &em, 90.0);
    check(fabsf(s.parts[em.cyl[0].rod_index].rot.x) > 10.0f,
          "rod leans at 90 deg (%.1f deg)", s.parts[em.cyl[0].rod_index].rot.x);
    engine_apply_pose(&s, &em, 0.0);
    check_near(s.parts[em.cyl[0].rod_index].rot.x, 0.0f, 0.01f, "rod is upright at TDC");

    /* A 360 degree crank moves them together instead. */
    part_inst_set_param(&s.parts[ci], part_inst_param_index(&s.parts[ci], "phasing"),
                        (float)PHASE_PRESET_360_TWIN);
    engine_build(&s, &em);
    engine_apply_pose(&s, &em, 0.0);
    check_near(s.parts[em.cyl[0].piston_index].pos.y,
               s.parts[em.cyl[1].piston_index].pos.y, 0.02f,
               "360 deg crank moves both pistons together");
}

/* --------------------------------------------------------------- picking */

static void test_picking(void)
{
    printf("picking\n");
    Scene s;
    scene_init(&s);
    int fw = scene_add(&s, part_def_index("flywheel"), (Vector3){ 0, 12, 0 });

    /* Aim through the middle of the disc: the flywheel is only ~3 cm thick
     * and sits just in front of its origin, so x = 0 grazes its face. */
    Ray hit = { { 1.6f, 12.0f, 60.0f }, { 0.0f, 0.0f, -1.0f } };
    check(scene_pick(&s, hit) == fw, "a ray through the flywheel picks it");

    int pist = scene_add(&s, part_def_index("piston"), (Vector3){ 40.0f, 12.0f, 0.0f });
    Ray at_piston = { { 40.0f, 12.0f, 60.0f }, { 0.0f, 0.0f, -1.0f } };
    check(scene_pick(&s, at_piston) == pist, "picking finds the nearer of two parts");

    Ray miss = { { 0.0f, 200.0f, 60.0f }, { 0.0f, 0.0f, -1.0f } };
    check(scene_pick(&s, miss) == -1, "a ray well above everything picks nothing");
}

/* ---------------------------------------------------------------- fuel */

static void test_fuel_table(void)
{
    printf("fuel table\n");
    int n = fuel_count();
    check(n >= 6, "at least six fuels in the table (got %d)", n);

    const FuelInfo *gas   = fuel_at(fuel_index("gasoline"));
    const FuelInfo *jeta  = fuel_at(fuel_index("jeta"));
    const FuelInfo *dies  = fuel_at(fuel_index("diesel"));
    const FuelInfo *meth  = fuel_at(fuel_index("methanol"));
    check(gas && jeta && dies && meth, "the named fuels are all in the table");
    if (!gas || !jeta || !dies || !meth) return;

    check(gas->rvp_kpa > jeta->rvp_kpa * 20.0,
          "gasoline is far more volatile than Jet-A (%.1f vs %.1f kPa)", gas->rvp_kpa, jeta->rvp_kpa);
    check(dies->cetane > gas->octane_ron == false || dies->cetane > 40.0,
          "diesel has a real cetane number (%.0f)", dies->cetane);
    check(dies->cetane > gas->cetane, "diesel ignites on compression far more easily than gasoline");
    check(gas->octane_ron > dies->octane_ron, "gasoline resists knock far better than diesel");
    check(meth->lhv_mj_kg < gas->lhv_mj_kg, "methanol carries less energy per kg than gasoline");
    check(meth->stoich_afr < gas->stoich_afr, "methanol needs much less air per kg of fuel");
    check(meth->heat_of_vap_kj_kg > gas->heat_of_vap_kj_kg * 2.0,
          "methanol cools the incoming charge far more than gasoline");

    for (int i = 0; i < n; i++) {
        const FuelInfo *f = fuel_at(i);
        check(f->lhv_mj_kg > 0.0 && f->stoich_afr > 0.0 && f->density_kg_m3 > 0.0,
              "%s has sane physical properties", f->name);
    }

    double ign_hi = fuel_spark_ignitability(gas, 293.15);
    double ign_lo = fuel_spark_ignitability(jeta, 293.15);
    check(ign_hi > 0.5, "gasoline lights easily from a spark at room temperature (%.2f)", ign_hi);
    check(ign_lo < 0.15, "Jet-A barely lights from a spark at room temperature (%.2f)", ign_lo);

    double ign_hot = fuel_spark_ignitability(jeta, 373.15);
    check(ign_hot > ign_lo, "warming Jet-A improves its spark ignitability (%.2f vs %.2f)", ign_hot, ign_lo);
}

/* ----------------------------------------------------------- atmosphere */

static void test_atmosphere(void)
{
    printf("atmosphere\n");
    AtmosphereState st;
    atmosphere_defaults(&st);
    st.relative_humidity_pct = 0.0;

    AtmosphereResult r;
    atmosphere_compute(&st, &r);
    check_near((float)r.pressure_kpa, 101.325f, 0.05f, "sea level, dry air, 0 m: pressure matches input");
    check_near((float)r.oxygen_fraction, 0.20946f, 0.0005f, "dry air oxygen fraction is the standard 20.9%%");
    check(r.density_kg_m3 > 1.0 && r.density_kg_m3 < 1.5, "sea level air density is plausible (%.3f kg/m3)", r.density_kg_m3);

    AtmosphereState high = st;
    high.altitude_m = 3000.0;
    AtmosphereResult rh;
    atmosphere_compute(&high, &rh);
    check(rh.pressure_kpa < r.pressure_kpa * 0.8, "3000 m of altitude drops pressure sharply (%.1f vs %.1f kPa)",
          rh.pressure_kpa, r.pressure_kpa);
    check(rh.density_kg_m3 < r.density_kg_m3, "thinner air at altitude is less dense");

    AtmosphereState humid = st;
    humid.relative_humidity_pct = 90.0;
    AtmosphereResult rw;
    atmosphere_compute(&humid, &rw);
    check(rw.oxygen_fraction < r.oxygen_fraction,
          "humid air carries a lower oxygen fraction (%.4f vs %.4f)", rw.oxygen_fraction, r.oxygen_fraction);

    AtmosphereState hot = st;
    hot.temperature_c = 40.0;
    AtmosphereResult rhot;
    atmosphere_compute(&hot, &rhot);
    check(rhot.density_kg_m3 < r.density_kg_m3, "hot air is less dense than cool air at the same pressure");
}

/* ---------------------------------------------------- combustion cycle */

/* A representative naturally aspirated SI setup: 82x78 (1648cc/4), a 9.2:1
 * compression ratio, gasoline, stoichiometric, moderate load. Mirrors the
 * inline four preset closely enough to double as a build sanity check. */
static void base_cycle_inputs(CycleInputs *ci)
{
    memset(ci, 0, sizeof(*ci));
    ci->bore_mm      = 82.0;
    ci->stroke_mm    = 78.0;
    ci->rod_mm       = 137.0;
    ci->clearance_cc = 50.3;      /* -> about 9.2:1 on this bore/stroke */
    ci->fuel         = fuel_index("gasoline");
    ci->ignition     = IGN_SPARK;
    ci->lambda       = 1.0;
    ci->ve           = 0.85;
    ci->rpm          = 3000.0;
    ci->spark_advance_deg = 22.0;
    ci->p_intake_kpa = 101.325;
    ci->t_intake_k   = 293.15;
    ci->p_exhaust_kpa= 101.325;
    ci->t_wall_k     = 393.15;
    ci->oxygen_fraction = 0.20946;
}

static void test_compression_ratio_geometry(void)
{
    printf("compression ratio from geometry\n");

    Scene s;
    scene_init(&s);
    int block = scene_add(&s, part_def_index("cylinder_block"), (Vector3){ 0, 12, 0 });
    part_inst_set_param(&s.parts[block], part_inst_param_index(&s.parts[block], "cyl"), 1.0f);
    part_inst_set_param(&s.parts[block], part_inst_param_index(&s.parts[block], "deck"), 220.0f);

    ResolvedMount bm[MAX_RESOLVED_MOUNTS];
    part_inst_mounts(&s.parts[block], bm, MAX_RESOLVED_MOUNTS);

    int crank = scene_add(&s, part_def_index("crankshaft"), s.parts[block].pos);
    part_inst_set_param(&s.parts[crank], part_inst_param_index(&s.parts[crank], "throws"), 1.0f);
    part_inst_set_param(&s.parts[crank], part_inst_param_index(&s.parts[crank], "stroke"), 70.0f);
    {
        SnapResult sr = scene_find_snap(&s, &s.parts[crank], crank, 1.0e6f);
        check(sr.found, "crank finds the block's main bearing");
        if (sr.found) { s.parts[crank].pos = Vector3Add(s.parts[crank].pos, sr.offset); scene_link(&s, crank, &sr); }
    }
    scene_resolve_links(&s);

    int rod = -1, pist = -1;
    {
        PartInstance r; part_inst_init(&r, part_def_index("conrod"));
        r.pos = s.parts[crank].pos;
        SnapResult sr = scene_find_snap(&s, &r, -1, 1.0e6f);
        check(sr.found, "rod finds the crank journal");
        if (sr.found) r.pos = Vector3Add(r.pos, sr.offset);
        rod = scene_add_instance(&s, &r);
        if (sr.found) scene_link(&s, rod, &sr);
    }
    {
        PartInstance p; part_inst_init(&p, part_def_index("piston"));
        p.pos = s.parts[rod].pos;
        SnapResult sr = scene_find_snap(&s, &p, -1, 1.0e6f);
        check(sr.found, "piston finds the rod's small end");
        if (sr.found) p.pos = Vector3Add(p.pos, sr.offset);
        pist = scene_add_instance(&s, &p);
        if (sr.found) scene_link(&s, pist, &sr);
    }
    scene_resolve_links(&s);

    int gasket = scene_add(&s, part_def_index("head_gasket"), s.parts[block].pos);
    part_inst_set_param(&s.parts[gasket], part_inst_param_index(&s.parts[gasket], "cyl"), 1.0f);
    {
        SnapResult sr = scene_find_snap(&s, &s.parts[gasket], gasket, 1.0e6f);
        check(sr.found, "gasket finds the block deck");
        if (sr.found) { s.parts[gasket].pos = Vector3Add(s.parts[gasket].pos, sr.offset); scene_link(&s, gasket, &sr); }
    }
    scene_resolve_links(&s);

    int head = scene_add(&s, part_def_index("cylinder_head"), s.parts[block].pos);
    part_inst_set_param(&s.parts[head], part_inst_param_index(&s.parts[head], "cyl"), 1.0f);
    part_inst_set_param(&s.parts[head], part_inst_param_index(&s.parts[head], "chamber"), 40.0f);
    {
        SnapResult sr = scene_find_snap(&s, &s.parts[head], head, 1.0e6f);
        check(sr.found, "head finds the gasket");
        if (sr.found) { s.parts[head].pos = Vector3Add(s.parts[head].pos, sr.offset); scene_link(&s, head, &sr); }
    }
    scene_resolve_links(&s);

    /* Deck height is set with 20 mm to spare above the piston at TDC (the
     * same convention the presets use, just with headroom left over instead
     * of used up entirely), so a modest stroke increase eats into that
     * headroom rather than driving the piston into the head -- a real
     * interference condition the model correctly refuses to pretend still
     * has a sane compression ratio, but not what this test is checking. */
    double rod_mm = 130.0, comp_h_mm = 32.0, stroke0 = 70.0;
    part_inst_set_param(&s.parts[rod], part_inst_param_index(&s.parts[rod], "length"), (float)rod_mm);
    part_inst_set_param(&s.parts[pist], part_inst_param_index(&s.parts[pist], "comp_h"), (float)comp_h_mm);
    double deck_mm = stroke0 * 0.5 + rod_mm + comp_h_mm + 20.0;
    part_inst_set_param(&s.parts[block], part_inst_param_index(&s.parts[block], "deck"), (float)deck_mm);

    EngineModel em;
    engine_build(&s, &em);
    check(em.runnable, "the built assembly is a complete, runnable engine");
    check(em.has_head, "the engine model sees the cylinder head");
    check_near((float)em.deck_clearance_mm, 20.0f, 0.1f, "deck clearance matches the 20 mm of headroom left");

    double cr0 = em.compression_ratio;
    /* This test deliberately leaves generous deck headroom so the stroke can
     * be scaled up without the piston hitting the head, which pulls the
     * ratio well below a realistic build's -- test_cycle_otto_plausible()
     * below checks realistic magnitudes with the zero-deck-clearance
     * convention the presets actually use. Here the only thing that matters
     * is a sane, finite starting point to change from. */
    check(cr0 > 2.0 && cr0 < 20.0, "baseline compression ratio is a sane finite number (%.2f:1)", cr0);

    /* Scale the stroke up by 14 mm (well inside the 20 mm of headroom).
     * Deck, rod and comp_h stay put, so the extra throw radius eats
     * directly into the deck clearance and the swept volume grows -- both
     * push compression ratio up. */
    double stroke1 = 84.0;
    part_inst_set_param(&s.parts[crank], part_inst_param_index(&s.parts[crank], "stroke"), (float)stroke1);
    engine_build(&s, &em);
    double cr1 = em.compression_ratio;

    check(em.deck_clearance_mm > 5.0, "the piston still clears the head after the stroke change (%.1f mm)",
          em.deck_clearance_mm);
    check(fabs(cr1 - cr0) > 0.3, "compression ratio changes when the stroke is scaled (%.2f:1 -> %.2f:1)", cr0, cr1);
    check(cr1 > cr0, "a longer stroke raises compression ratio here, as the geometry dictates");

    /* And it is not just reading the block's own (unrelated) parameters --
     * shrinking the chamber volume should raise it further still. */
    part_inst_set_param(&s.parts[head], part_inst_param_index(&s.parts[head], "chamber"), 25.0f);
    engine_build(&s, &em);
    double cr2 = em.compression_ratio;
    check(cr2 > cr1, "shrinking the combustion chamber raises compression ratio further (%.2f:1 -> %.2f:1)", cr1, cr2);
}

static void test_cycle_otto_plausible(void)
{
    printf("Otto cycle plausibility\n");
    CycleInputs ci;
    base_cycle_inputs(&ci);

    CycleResult cy;
    cycle_run(&ci, &cy);

    check(cy.ignited, "gasoline lights from a spark at normal conditions");
    check_near((float)cy.compression_ratio, 9.2f, 0.15f, "compression ratio matches the clearance volume chosen");
    check(cy.peak_p_kpa > 2500.0 && cy.peak_p_kpa < 12000.0,
          "peak cylinder pressure is in a plausible range (%.0f kPa)", cy.peak_p_kpa);
    check(cy.peak_p_deg > 0.0 && cy.peak_p_deg < 40.0,
          "peak pressure lands shortly after top dead centre (%.0f deg)", cy.peak_p_deg);
    check(cy.peak_t_k > 1800.0 && cy.peak_t_k < 3500.0,
          "peak gas temperature is a plausible flame temperature (%.0f K)", cy.peak_t_k);
    check(cy.imep_net_kpa > 300.0, "net IMEP is positive and substantial (%.0f kPa)", cy.imep_net_kpa);
    check(cy.work_j > 0.0, "the closed cycle does net positive work on the piston");

    PerfResult pf;
    perf_compute(&cy, &ci, 4, 1.0, &pf);
    check(pf.brake_power_kw > 5.0 && pf.brake_power_kw < 120.0,
          "brake power for a 1.6 litre four at 3000 rpm is plausible (%.1f kW)", pf.brake_power_kw);
    check(pf.bsfc_g_kwh > 150.0 && pf.bsfc_g_kwh < 500.0,
          "BSFC is in a plausible range for a spark ignition engine (%.0f g/kWh)", pf.bsfc_g_kwh);
    check(pf.thermal_efficiency > 0.15 && pf.thermal_efficiency < 0.50,
          "thermal efficiency is plausible for a spark ignition engine (%.1f%%)", pf.thermal_efficiency * 100.0);
    check(pf.fmep_kpa > 0.0 && pf.fmep_kpa < pf.imep_net_kpa,
          "friction takes a real bite out of indicated work without swallowing all of it");
}

static void test_cycle_diesel_plausible(void)
{
    printf("Diesel cycle plausibility\n");
    CycleInputs ci;
    base_cycle_inputs(&ci);
    ci.ignition     = IGN_COMPRESSION;
    ci.fuel         = fuel_index("diesel");
    ci.clearance_cc = 24.0;         /* -> roughly 18:1, a real diesel ratio */
    ci.lambda       = 1.4;          /* diesels run lean overall              */
    ci.spark_advance_deg = 12.0;    /* injection timing, BTDC                */

    CycleResult cy;
    cycle_run(&ci, &cy);

    check(cy.ignited, "diesel autoignites under proper compression");
    check(cy.ignition_delay_deg > 0.0 && cy.ignition_delay_deg < 60.0,
          "ignition delay is a real, bounded number of crank degrees (%.1f deg)", cy.ignition_delay_deg);
    check(cy.compression_ratio > 15.0, "the diesel setup actually has diesel-appropriate compression (%.1f:1)",
          cy.compression_ratio);

    PerfResult pf;
    perf_compute(&cy, &ci, 4, 1.0, &pf);
    check(pf.brake_power_kw > 0.0, "the diesel setup produces positive brake power (%.1f kW)", pf.brake_power_kw);
}

/* Encodes the M4 verify line directly: switching from gasoline to Jet-A on
 * an unmodified spark-ignition setup must get meaningfully worse, and say
 * why in plain language rather than silently producing a smaller number. */
static void test_fuel_switch_verify(void)
{
    printf("fuel switch: gasoline -> Jet-A on a spark-ignition setup\n");

    CycleInputs ci;
    base_cycle_inputs(&ci);
    ci.fuel = fuel_index("gasoline");
    CycleResult petrol;
    cycle_run(&ci, &petrol);
    PerfResult petrol_perf;
    perf_compute(&petrol, &ci, 4, 1.0, &petrol_perf);

    ci.fuel = fuel_index("jeta");
    CycleResult kero;
    cycle_run(&ci, &kero);
    PerfResult kero_perf;
    perf_compute(&kero, &ci, 4, 1.0, &kero_perf);

    check(petrol.ignited, "gasoline ignites on the unmodified spark setup");
    check(!kero.ignited, "Jet-A does not ignite on the same spark setup");
    check(kero_perf.brake_power_kw < petrol_perf.brake_power_kw - 5.0,
          "switching to Jet-A is meaningfully worse: %.1f kW vs %.1f kW on gasoline",
          kero_perf.brake_power_kw, petrol_perf.brake_power_kw);
    check(kero.note[0] != '\0', "the result comes with an explanation, not just a smaller number");
    check(strstr(kero.note, "vapour") != NULL || strstr(kero.note, "spark") != NULL,
          "the explanation actually talks about why (vapour pressure / spark): \"%s\"", kero.note);

    /* The honest fix the note itself suggests: switch to compression
     * ignition and Jet-A works about as well as diesel, because it is a
     * kerosene: low volatility, but perfectly happy to autoignite. */
    ci.ignition = IGN_COMPRESSION;
    ci.clearance_cc = 24.0;
    ci.spark_advance_deg = 12.0;
    CycleResult kero_ci;
    cycle_run(&ci, &kero_ci);
    check(kero_ci.ignited, "Jet-A ignites readily once the setup is compression ignition instead");
}

/* -------------------------------------------------------------- thermal */

static void test_thermal_step(void)
{
    printf("thermal model\n");

    /* An idling engine handing the block a steady kilowatt of waste heat,
     * in otherwise still, mild air with no radiator fitted. */
    ThermalInputs in = { 0 };
    in.ambient_temp_c       = 20.0;
    in.heat_in_watts        = 1000.0;
    in.thermal_mass_j_per_c = 15000.0;   /* roughly a 30 kg engine at 500 J/kgK */
    in.radiator_area_m2     = 0.0;
    in.dt_s                 = 1.0;

    double T = 20.0;
    ThermalResult r;
    for (int i = 0; i < 300; i++) thermal_step(&T, &in, &r);
    check(T > 20.0, "steady heat input warms the block above ambient (%.1f C)", T);
    check(T < 400.0, "it settles rather than running away (%.1f C)", T);

    /* Warmed-up baseline to compare weather effects against. */
    double baseline = T;

    /* Test the cooling mechanism directly rather than a transient
     * trajectory: whether wind's higher equilibrium temperature is above or
     * below wherever the block currently happens to sit depends on how far
     * through warming it already is, so "does the temperature drop in the
     * next few seconds" is not a reliable question. Whether wind moves more
     * heat out of the metal at a given temperature difference is. */
    {
        double t_still = baseline, t_wind = baseline;
        ThermalInputs probe = in; probe.dt_s = 0.001;      /* near-zero step: read the rates, do not move T */
        ThermalResult r_still, r_wind;
        thermal_step(&t_still, &probe, &r_still);
        probe.weather.wind_speed_ms = 15.0;
        thermal_step(&t_wind, &probe, &r_wind);
        check(r_wind.heat_out_watts > r_still.heat_out_watts,
              "wind increases the rate heat leaves the block (%.0f W vs %.0f W still air)",
              r_wind.heat_out_watts, r_still.heat_out_watts);
    }

    /* Rain should cool it a great deal harder than wind does, and this one
     * really can be read off a short trajectory: rain's equilibrium is so
     * far below anywhere the block plausibly sits that it is decreasing no
     * matter which side of it we start on. */
    double Train = baseline;
    ThermalInputs rain_in = in;
    rain_in.weather.rain_intensity = 1.0;
    for (int i = 0; i < 60; i++) thermal_step(&Train, &rain_in, &r);
    check(Train < baseline, "rain cools a warm block in under a minute (%.1f C vs %.1f C baseline)", Train, baseline);

    /* Sun should warm even a stone-cold, switched-off engine. */
    double Tsun = 15.0;
    ThermalInputs sun_in = { 0 };
    sun_in.ambient_temp_c       = 15.0;
    sun_in.thermal_mass_j_per_c = 15000.0;
    sun_in.dt_s                 = 1.0;
    sun_in.weather.sun_intensity = 1.0;
    for (int i = 0; i < 600; i++) thermal_step(&Tsun, &sun_in, &r);
    check(Tsun > 15.0, "direct sun warms the block even with the engine off (%.1f C)", Tsun);

    /* A radiator gives it more area to shed heat through, so the same heat
     * load should settle at a lower steady temperature. */
    double Tnorad = 20.0, Trad = 20.0;
    ThermalInputs rad_in = in;
    rad_in.radiator_area_m2 = 0.5;
    for (int i = 0; i < 300; i++) { thermal_step(&Tnorad, &in, &r); thermal_step(&Trad, &rad_in, &r); }
    check(Trad < Tnorad, "fitting a radiator settles at a lower temperature (%.1f C vs %.1f C)", Trad, Tnorad);
}

static void test_friction_multiplier(void)
{
    printf("oil viscosity / friction multiplier\n");
    check_near((float)thermal_friction_multiplier(90.0), 1.0f, 0.01f, "fully warmed oil is the 1.0x reference");
    check_near((float)thermal_friction_multiplier(120.0), 1.0f, 0.01f, "hotter than reference does not go below 1.0x");

    double at_freezing = thermal_friction_multiplier(0.0);
    double at_20 = thermal_friction_multiplier(20.0);
    check(at_freezing > at_20, "colder oil is thicker (%.2fx at 0C vs %.2fx at 20C)", at_freezing, at_20);
    check(at_freezing < 2.0, "still mild right at freezing (%.2fx)", at_freezing);

    double at_neg20 = thermal_friction_multiplier(-20.0);
    check(at_neg20 > at_freezing * 1.5, "friction climbs steeply below freezing (%.2fx at -20C)", at_neg20);

    check(!thermal_hard_start(0.0), "freezing alone is not yet a hard start");
    check(!thermal_hard_start(-10.0), "-10 C is cold but still not flagged as a hard start");
    check(thermal_hard_start(-25.0), "well below freezing is flagged as a hard start");

    /* The multiplier has to actually reach perf_compute and matter. */
    CycleInputs ci;
    base_cycle_inputs(&ci);
    CycleResult cy;
    cycle_run(&ci, &cy);

    PerfResult warm, cold;
    perf_compute(&cy, &ci, 4, thermal_friction_multiplier(90.0), &warm);
    perf_compute(&cy, &ci, 4, thermal_friction_multiplier(-20.0), &cold);
    check(cold.fmep_kpa > warm.fmep_kpa, "cold oil raises FMEP (%.0f kPa vs %.0f kPa warm)", cold.fmep_kpa, warm.fmep_kpa);
    check(cold.brake_power_kw < warm.brake_power_kw,
          "cold oil costs real brake power (%.1f kW vs %.1f kW warm)", cold.brake_power_kw, warm.brake_power_kw);
}

/* ------------------------------------------------------- water ingestion */

static void test_water_ingestion_detection(void)
{
    printf("water ingestion geometry\n");

    Scene s;
    scene_init(&s);

    /* A bare air filter's local +Z ("Outlet") is horizontal by default; a
     * -90 deg roll about X carries it to world +Y, pointing the whole
     * intake straight at the sky. Its outlet is the open, unconnected end
     * of the tract, so this should register as exposed. */
    int af = scene_add(&s, part_def_index("air_filter"), (Vector3){ 0, 20, 0 });
    s.parts[af].rot = (Vector3){ -90.0f, 0.0f, 0.0f };
    check(scene_intake_exposed_to_rain(&s), "a skyward, unconnected air filter inlet is exposed to rain");

    /* Left at its default orientation the same mount points horizontally
     * and should not be flagged. */
    scene_clear(&s);
    af = scene_add(&s, part_def_index("air_filter"), (Vector3){ 0, 20, 0 });
    check(!scene_intake_exposed_to_rain(&s), "the same inlet at its default, horizontal orientation is not exposed");

    /* A throttle body rolled the same way points its (still open) Inlet
     * socket at the sky -- exposed on its own. */
    scene_clear(&s);
    int tb = scene_add(&s, part_def_index("throttle_body"), (Vector3){ 0, 20, 0 });
    s.parts[tb].rot = (Vector3){ 90.0f, 0.0f, 0.0f };
    check(scene_intake_exposed_to_rain(&s), "a bare throttle body with its inlet rolled skyward is exposed");

    /* Snap an air filter onto that inlet: the joint seals the one opening
     * that faced up, and the throttle body's other end (now the only
     * unconnected intake mount left) faces straight down instead. The
     * whole assembly should no longer read as exposed -- connectivity, not
     * just "does an intake-typed mount exist somewhere", is what matters. */
    PartInstance filt;
    part_inst_init(&filt, part_def_index("air_filter"));
    filt.pos = s.parts[tb].pos;
    SnapResult sr = scene_find_snap(&s, &filt, -1, 1.0e6f);
    check(sr.found && sr.type == MOUNT_INTAKE_PORT, "the air filter finds the throttle body's inlet");
    filt.pos = Vector3Add(filt.pos, sr.offset);
    int fi = scene_add_instance(&s, &filt);
    scene_link(&s, fi, &sr);
    scene_resolve_links(&s);

    check(!scene_mount_is_free(&s, tb, sr.target_def, sr.target_copy),
          "the throttle body's inlet mount is no longer free once something is snapped onto it");
    check(!scene_mount_is_free(&s, fi, sr.my_def, sr.my_copy),
          "the air filter's own outlet mount is no longer free once it is attached");
    check(!scene_intake_exposed_to_rain(&s),
          "sealing the exposed opening with a mated part removes the exposure, even though an intake mount still exists");
}

/* ----------------------------------------------------- M5 verify criteria */

static void test_ambient_temp_raises_power(void)
{
    printf("verify: dropping ambient temperature raises power\n");

    CycleInputs ci;
    base_cycle_inputs(&ci);
    ci.t_intake_k = 293.15;      /* 20 C */
    CycleResult hot_cycle;
    cycle_run(&ci, &hot_cycle);
    PerfResult hot;
    perf_compute(&hot_cycle, &ci, 4, 1.0, &hot);

    ci.t_intake_k = 263.15;      /* 20 C dropped by 30 C -> -10 C */
    CycleResult cold_cycle;
    cycle_run(&ci, &cold_cycle);
    PerfResult cold;
    perf_compute(&cold_cycle, &ci, 4, 1.0, &cold);

    check(cold.brake_power_kw > hot.brake_power_kw,
          "30 C cooler intake air raises brake power (%.2f kW -> %.2f kW)",
          hot.brake_power_kw, cold.brake_power_kw);
    check((cold.brake_power_kw - hot.brake_power_kw) / hot.brake_power_kw > 0.03,
          "the rise is measurable, not rounding noise (+%.1f%%)",
          100.0 * (cold.brake_power_kw - hot.brake_power_kw) / hot.brake_power_kw);

    /* And through the full atmosphere model, not just a raw Kelvin poke. */
    AtmosphereState atmo;
    atmosphere_defaults(&atmo);
    atmo.temperature_c = 20.0;
    AtmosphereResult a20;
    atmosphere_compute(&atmo, &a20);

    atmo.temperature_c = -10.0;
    AtmosphereResult am10;
    atmosphere_compute(&atmo, &am10);

    check(am10.density_kg_m3 > a20.density_kg_m3,
          "the atmosphere model itself gives colder air a higher density (%.3f vs %.3f kg/m3)",
          am10.density_kg_m3, a20.density_kg_m3);
}

static void test_rain_changes_block_temperature_curve(void)
{
    printf("verify: rain changes the block temperature curve\n");

    ThermalInputs base = { 0 };
    base.ambient_temp_c       = 25.0;
    base.heat_in_watts        = 3000.0;
    base.thermal_mass_j_per_c = 20000.0;
    base.dt_s                 = 1.0;

    double t_dry = 25.0, t_rain = 25.0;
    ThermalInputs rain = base;
    rain.weather.rain_intensity = 1.0;

    float dry_curve[300], rain_curve[300];
    ThermalResult r;
    for (int i = 0; i < 300; i++) {
        thermal_step(&t_dry, &base, &r);
        thermal_step(&t_rain, &rain, &r);
        dry_curve[i] = (float)t_dry;
        rain_curve[i] = (float)t_rain;
    }

    check(fabs(dry_curve[299] - rain_curve[299]) > 10.0f,
          "after five minutes the dry and rained-on curves have clearly diverged (%.1f C vs %.1f C)",
          dry_curve[299], rain_curve[299]);
    check(rain_curve[299] < dry_curve[299], "rain leaves the block measurably cooler");

    /* It is a genuine curve change, not just a different endpoint: the
     * rate of change itself should differ partway through too. */
    float dry_slope = dry_curve[60] - dry_curve[30];
    float rain_slope = rain_curve[60] - rain_curve[30];
    check(fabs(dry_slope - rain_slope) > 0.5f,
          "the warming rate itself changes under rain, not just the final value (%.2f vs %.2f C over 30s)",
          dry_slope, rain_slope);
}

/* ---------------------------------------------------------------- balance */

static void test_balance_inline4(void)
{
    printf("balance: inline four\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("inline4")), "inline four preset builds");

    EngineModel em;
    engine_build(&s, &em);
    check(em.piston_count == 4, "all four pistons present (got %d)", em.piston_count);

    BalanceResult bal;
    balance_compute(&em, 3000.0, &bal);

    /* A symmetric 1-3-4-2-style inline four has each pair of cylinders
     * exactly cancelling the other pair's primary force -- textbook
     * "inline four is smooth" -- though the secondary harmonic famously
     * does not cancel and is why a four still buzzes a little at the
     * second order. */
    check(bal.primary_force_n < 50.0, "primary force very nearly cancels (%.1f N)", bal.primary_force_n);
    check(bal.secondary_force_n > 200.0,
          "the secondary harmonic does not cancel on a four -- this is the classic residual buzz (%.1f N)",
          bal.secondary_force_n);
}

static void test_balance_twins(void)
{
    printf("balance: 180 vs 360 degree twin\n");

    Scene s180, s360;
    scene_init(&s180);
    scene_init(&s360);
    check(preset_build(&s180, preset_index("inline2_180")), "180 twin preset builds");
    check(preset_build(&s360, preset_index("inline2_360")), "360 twin preset builds");

    EngineModel em180, em360;
    engine_build(&s180, &em180);
    engine_build(&s360, &em360);

    BalanceResult b180, b360;
    balance_compute(&em180, 3000.0, &b180);
    balance_compute(&em360, 3000.0, &b360);

    /* 180: pistons move opposite each other, so the force one throws
     * cancels what the other throws -- but because they act at two
     * different points along the crank, that same cancellation leaves a
     * rocking couple behind instead. This is the textbook reason 180
     * degree parallel twins are smooth in a dyno's load cell but still
     * shake a rider's handlebars end to end. */
    check(b180.primary_force_n < 50.0, "180 twin: primary force cancels (%.1f N)", b180.primary_force_n);
    check(b180.primary_couple_nm > 20.0,
          "180 twin: left with a real rocking couple instead (%.1f Nm)", b180.primary_couple_nm);

    /* 360: both pistons rise and fall together, so the force adds instead
     * of cancelling -- famously the buzzier engine to hold -- but because
     * both throws push the same way at the same instant, there is no
     * rocking couple. */
    check(b360.primary_force_n > b180.primary_force_n * 5.0,
          "360 twin: primary force adds instead of cancelling (%.1f N vs %.1f N for the 180)",
          b360.primary_force_n, b180.primary_force_n);
    check(b360.primary_couple_nm < 5.0,
          "360 twin: no rocking couple, since both throws push the same way at once (%.1f Nm)",
          b360.primary_couple_nm);

    check(b360.roughness_index > b180.roughness_index,
          "the 360 twin's single roughness figure reads higher than the 180's (%.0f vs %.0f)",
          b360.roughness_index, b180.roughness_index);
}

/* --------------------------------------------------------------- validity */

static void test_validity_complete_engine(void)
{
    printf("validity: a complete, correct engine\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("inline4")), "inline four preset builds");

    EngineModel em;
    engine_build(&s, &em);

    ValidityReport r;
    validity_check(&s, &em, 3000.0, IGN_SPARK, &r);

    bool any_error = false;
    for (int i = 0; i < r.count; i++) if (r.issues[i].severity == VALID_ERROR) any_error = true;
    check(!any_error, "a complete stock inline four raises no errors");
    check(r.worst != VALID_ERROR, "overall status is not red");
    if (any_error) for (int i = 0; i < r.count; i++) printf("        %s\n", r.issues[i].message);
}

static void test_validity_catches_real_problems(void)
{
    printf("validity: catches real problems\n");

    /* No crankshaft at all. */
    {
        Scene s; scene_init(&s);
        scene_add(&s, part_def_index("cylinder_block"), (Vector3){ 0, 12, 0 });
        EngineModel em; engine_build(&s, &em);
        ValidityReport r; validity_check(&s, &em, 3000.0, IGN_SPARK, &r);
        check(r.worst == VALID_ERROR, "a block with no crankshaft is flagged red");
    }

    /* Crank and rod, but no piston: incomplete, should be an error via the
     * engine model's own "runnable" flag. */
    {
        Scene s; scene_init(&s);
        int crank = scene_add(&s, part_def_index("crankshaft"), (Vector3){ 0, 12, 0 });
        (void)crank;
        EngineModel em; engine_build(&s, &em);
        ValidityReport r; validity_check(&s, &em, 3000.0, IGN_SPARK, &r);
        check(r.worst == VALID_ERROR, "a bare crankshaft with nothing attached is flagged red");
    }

    /* A complete engine but with the fuel system removed: build one, then
     * strip every fuel-category part back out. */
    {
        Scene s; scene_init(&s);
        check(preset_build(&s, preset_index("single")), "single preset builds");
        for (int i = s.count - 1; i >= 0; i--) {
            const PartDef *d = part_inst_def(&s.parts[i]);
            if (d->category == CAT_FUEL) scene_remove(&s, i);
        }
        EngineModel em; engine_build(&s, &em);
        ValidityReport r; validity_check(&s, &em, 3000.0, IGN_SPARK, &r);
        bool found = false;
        for (int i = 0; i < r.count; i++)
            if (r.issues[i].severity == VALID_ERROR && strstr(r.issues[i].message, "fuel")) found = true;
        check(found, "removing the whole fuel system is caught as a red, fuel-specific error");
    }

    /* A complete engine but with every spark plug removed. */
    {
        Scene s; scene_init(&s);
        check(preset_build(&s, preset_index("single")), "single preset builds (spark test)");
        int plug_def = part_def_index("spark_plug");
        for (int i = s.count - 1; i >= 0; i--)
            if (s.parts[i].def == plug_def) scene_remove(&s, i);
        EngineModel em; engine_build(&s, &em);
        ValidityReport r; validity_check(&s, &em, 3000.0, IGN_SPARK, &r);
        bool found = false;
        for (int i = 0; i < r.count; i++)
            if (r.issues[i].severity == VALID_ERROR && strstr(r.issues[i].message, "spark")) found = true;
        check(found, "removing the spark plug on a spark-ignition build is caught");

        /* The same missing-plug build under compression ignition should not
         * complain about ignition at all -- a diesel needs no spark. */
        ValidityReport rd; validity_check(&s, &em, 3000.0, IGN_COMPRESSION, &rd);
        bool complains_about_spark = false;
        for (int i = 0; i < rd.count; i++)
            if (strstr(rd.issues[i].message, "spark")) complains_about_spark = true;
        check(!complains_about_spark, "compression ignition does not care that there is no spark plug");
    }

    /* A deck too short for the rotating assembly to clear: the piston
     * crown ends up above the deck face at top dead centre, the same
     * interference test_compression_ratio_geometry() steers clear of on
     * purpose -- here it is the point. */
    {
        Scene s; scene_init(&s);
        check(preset_build(&s, preset_index("single")), "single preset builds (collision test)");
        int block_def = part_def_index("cylinder_block");
        for (int i = 0; i < s.count; i++)
            if (s.parts[i].def == block_def)
                part_inst_set_param(&s.parts[i], part_inst_param_index(&s.parts[i], "deck"), 150.0f);
        EngineModel em; engine_build(&s, &em);
        check(em.deck_clearance_mm < 0.0,
              "sanity: this geometry really does interfere (%.1f mm clearance)", em.deck_clearance_mm);
        ValidityReport r; validity_check(&s, &em, 3000.0, IGN_SPARK, &r);
        bool found = false;
        for (int i = 0; i < r.count; i++)
            if (r.issues[i].severity == VALID_ERROR && strstr(r.issues[i].message, "hit the head")) found = true;
        check(found, "a piston that reaches the head is reported as a red, specific error");
    }

    /* An ridiculously short rod. */
    {
        Scene s; scene_init(&s);
        check(preset_build(&s, preset_index("single")), "single preset builds (rod ratio test)");
        int rod_def = part_def_index("conrod");
        for (int i = 0; i < s.count; i++) {
            if (s.parts[i].def != rod_def) continue;
            part_inst_set_param(&s.parts[i], part_inst_param_index(&s.parts[i], "length"), 65.0f);
        }
        EngineModel em; engine_build(&s, &em);
        check(em.rod_ratio < 1.2, "sanity: rod/stroke really is short now (%.2f)", em.rod_ratio);
        ValidityReport r; validity_check(&s, &em, 3000.0, IGN_SPARK, &r);
        bool found = false;
        for (int i = 0; i < r.count; i++)
            if (r.issues[i].severity == VALID_ERROR && strstr(r.issues[i].message, "Rod/stroke")) found = true;
        check(found, "a dangerously short rod/stroke ratio is reported as red");
    }

    /* Absurd rpm on an otherwise ordinary engine. */
    {
        Scene s; scene_init(&s);
        check(preset_build(&s, preset_index("single")), "single preset builds (overrev test)");
        EngineModel em; engine_build(&s, &em);
        ValidityReport r; validity_check(&s, &em, 20000.0, IGN_SPARK, &r);
        bool found = false;
        for (int i = 0; i < r.count; i++)
            if (r.issues[i].severity == VALID_ERROR && strstr(r.issues[i].message, "acceleration")) found = true;
        check(found, "20,000 rpm on a road-going bottom end is reported as a red acceleration error");
    }
}

/* ------------------------------------------------------------------ dyno */

static void test_dyno_sweep_shape(void)
{
    printf("dyno sweep\n");

    CycleInputs ci;
    base_cycle_inputs(&ci);

    DynoResult d;
    EngineSpec spec;
    memset(&spec, 0, sizeof(spec));
    spec.cyc = ci;
    spec.firing = 4;
    dyno_sweep(&spec, 1.0, 1500.0, 7000.0, &d);

    check(d.count == DYNO_MAX_POINTS, "sweep produced a full set of points (%d)", d.count);

    int positive_torque = 0, positive_power = 0;
    for (int i = 0; i < d.count; i++) {
        if (d.points[i].torque_nm > 0.0) positive_torque++;
        if (d.points[i].power_kw > 0.0) positive_power++;
    }
    check(positive_torque > d.count * 9 / 10, "torque is positive across almost the whole sweep (%d/%d)",
          positive_torque, d.count);
    check(positive_power > d.count * 9 / 10, "power is positive across almost the whole sweep (%d/%d)",
          positive_power, d.count);

    /* Power = torque * angular speed, so at a flat or falling torque curve
     * power still keeps climbing with rpm for a while -- its peak should
     * never land at a lower rpm than torque's peak on a naturally
     * aspirated engine like this one. */
    check(d.points[d.peak_power_idx].rpm >= d.points[d.peak_torque_idx].rpm - 1.0,
          "power peaks at the same rpm as torque or higher (torque peak %.0f rpm, power peak %.0f rpm)",
          d.points[d.peak_torque_idx].rpm, d.points[d.peak_power_idx].rpm);

    /* And it should be a real curve, not a flat line -- torque somewhere
     * in the middle of the range should differ from both ends. */
    double t_low = d.points[0].torque_nm;
    double t_mid = d.points[d.count / 2].torque_nm;
    double t_high = d.points[d.count - 1].torque_nm;
    check(fabs(t_mid - t_low) > 1.0 || fabs(t_mid - t_high) > 1.0,
          "torque actually varies across the sweep (%.1f -> %.1f -> %.1f Nm)", t_low, t_mid, t_high);

    check(d.points[d.peak_torque_idx].torque_nm >= t_low && d.points[d.peak_torque_idx].torque_nm >= t_high,
          "the recorded torque peak really is the highest value in the sweep");
    check(d.points[d.peak_power_idx].power_kw >= d.points[0].power_kw &&
          d.points[d.peak_power_idx].power_kw >= d.points[d.count - 1].power_kw,
          "the recorded power peak really is the highest value in the sweep");
}

/* ----------------------------------------------------------------- loads */

static void test_rod_loads(void)
{
    printf("rod loads\n");

    double bore = 86.0, cross = loads_rod_cross_section_mm2(22.0, 13.0);
    double yield_mpa = material_info(MAT_FORGED_STEEL)->yield_mpa;
    check(yield_mpa > 300.0, "forged steel rod yield is a real, substantial number (%.0f MPa)", yield_mpa);

    /* Just after ignition, near TDC: high cylinder pressure, small rod
     * tilt, the classic worst-case instant for a rod. */
    RodLoadResult hot;
    loads_rod_instant(/*p_cyl_kpa*/ 6000.0, /*p_crankcase*/ 100.0, bore,
                      /*piston_mass*/ 0.6, /*piston_accel*/ 4000.0,
                      /*tilt*/ 2.0, cross, yield_mpa, &hot);

    /* Mid-exhaust stroke: near-atmospheric cylinder pressure, modest
     * inertia, a much gentler moment for the same rod. */
    RodLoadResult mild;
    loads_rod_instant(/*p_cyl_kpa*/ 105.0, /*p_crankcase*/ 100.0, bore,
                      /*piston_mass*/ 0.6, /*piston_accel*/ 500.0,
                      /*tilt*/ 10.0, cross, yield_mpa, &mild);

    check(hot.stress_mpa > mild.stress_mpa * 3.0,
          "the instant just after ignition is far more heavily loaded than mid-exhaust-stroke (%.0f vs %.0f MPa)",
          hot.stress_mpa, mild.stress_mpa);
    check(hot.stress_fraction < 1.0, "a normal 60 bar firing pulse does not already exceed the rod's yield (%.2f)",
          hot.stress_fraction);
    check(hot.force_n < 0.0, "combustion drives the rod into compression, the sign convention this reports as negative");

    /* A genuinely destructive detonation spike should clear yield outright.
     * 200 bar alone (the "hot" case above, scaled up) is not enough for a
     * properly sized forged rod -- real rods do carry a safety margin at
     * merely "very high" pressure -- so this pushes into territory no
     * engine survives for long, at the same modest piston acceleration as
     * the "hot" case above (piling on an enormous acceleration figure at
     * the same time very nearly cancels the pressure term instead of
     * compounding it, since the rod's job is to supply whatever is left
     * after inertia has taken its share of the gas force -- accurately
     * modelling why a strong over-rev with a healthy mixture is not
     * actually the worst case; a strong over-rev *with detonation* is,
     * and that shows up here as pressure alone). */
    RodLoadResult violent;
    loads_rod_instant(40000.0, 100.0, bore, 0.6, 4000.0, 2.0, cross, yield_mpa, &violent);
    check(violent.stress_fraction > 1.0,
          "a genuinely destructive detonation spike exceeds the rod's yield (%.2f)",
          violent.stress_fraction);

    /* Cross-section obviously has to matter: a skinnier rod beam is
     * weaker at the same load. */
    double thin_cross = loads_rod_cross_section_mm2(10.0, 6.0);
    RodLoadResult thin;
    loads_rod_instant(6000.0, 100.0, bore, 0.6, 4000.0, 2.0, thin_cross, yield_mpa, &thin);
    check(thin.stress_fraction > hot.stress_fraction, "a thinner rod beam sees more stress under the same load");
}

/* ---------------------------------------------------------------- failure */

/* Builds just enough AppState to drive the combustion/loads pipeline
 * headlessly, the same minimal set --report uses in main.c: no renderer,
 * no window, since none of that is touched by app_update_combustion() or
 * app_update_loads(). */
static void setup_headless_app(AppState *app, const char *preset_id)
{
    memset(app, 0, sizeof(*app));
    scene_init(&app->scene);
    check(preset_build(&app->scene, preset_index(preset_id)), "%s preset builds for the failure test", preset_id);

    app->fuel_index            = fuel_index("gasoline");
    app->ignition_mode          = IGN_SPARK;
    app->lambda                 = 1.0f;
    app->spark_advance_deg      = 16.0f;
    atmosphere_defaults(&app->atmo);
    app->block_temp_c = app->atmo.temperature_c;
    app->sim_state = SIM_RUNNING;

    engine_build(&app->scene, &app->engine);
}

static void test_failure_does_not_trigger_normally(void)
{
    printf("failure: does not trigger at a sane rpm\n");
    AppState app;
    setup_headless_app(&app, "single");

    app.rpm = 3000.0f;
    for (int deg = 0; deg < 720; deg += 5) {
        app.crank_angle = (double)(deg % 720);
        app_update_combustion(&app);
        app_update_loads(&app);
    }
    check(!app.failed, "a normal engine at 3000 rpm never trips the failure check across a full cycle");
}

static void test_failure_triggers_on_overrev(void)
{
    printf("failure: over-rev breaks a rod\n");
    AppState app;
    setup_headless_app(&app, "single");

    int rod_index = app.engine.cyl[0].rod_index;
    check(rod_index >= 0, "sanity: the single has a rod attached");
    unsigned rod_uid = app.scene.parts[rod_index].uid;
    check(app.scene.parts[rod_index].link.parent_uid != 0, "sanity: the rod starts out jointed to the crank");

    app.rpm = 30000.0f;   /* well past where the self test earlier found this rod's rod exceeds yield */
    bool triggered = false;
    for (int deg = 0; deg < 720 && !triggered; deg += 2) {
        app.crank_angle = (double)(deg % 720);
        app_update_combustion(&app);
        app_update_loads(&app);
        if (app.failed) triggered = true;
    }

    check(triggered, "a genuine over-rev trips the failure check within one cycle");
    check(app.sim_state == SIM_PAUSED, "the failure pauses the simulation automatically");
    check(rod_index >= 0 && app.scene.parts[rod_index].uid == rod_uid,
          "the failed rod is still the same scene part, not removed");
    check(app.scene.parts[rod_index].link.parent_uid == 0,
          "the failed rod's joint to the crank is actually severed");
    check(app.fail_rod_uid == rod_uid, "the app records which part failed");

    /* And it should actually move under its own free flight from here. */
    Vector3 before = app.scene.parts[rod_index].pos;
    for (int i = 0; i < 30; i++) app_advance_failure(&app, 1.0f / 60.0f);
    Vector3 after = app.scene.parts[rod_index].pos;
    check(Vector3Distance(before, after) > 0.5f, "the broken rod actually flies somewhere over half a second");

    /* Repair via app_clear_failure() (what a simulation reset calls). */
    app_clear_failure(&app);
    check(!app.failed, "app_clear_failure() clears the failed flag");
    check(app.scene.parts[rod_index].link.parent_uid != 0, "the rod is rejointed to the crank");
    scene_resolve_links(&app.scene);
    ResolvedMount pm, cm;
    bool pm_ok = part_inst_find_mount(&app.scene.parts[app.engine.crank_index],
                                      app.scene.parts[rod_index].link.parent_mount_def,
                                      app.scene.parts[rod_index].link.parent_mount_copy, &pm);
    bool cm_ok = part_inst_find_mount(&app.scene.parts[rod_index],
                                      app.scene.parts[rod_index].link.my_mount_def,
                                      app.scene.parts[rod_index].link.my_mount_copy, &cm);
    check(pm_ok && cm_ok && Vector3Distance(pm.pos, cm.pos) < 0.01f,
          "after repair the rod's big end sits exactly back on the crank pin");
}

/* -------------------------------------------------------------- exhaust */

typedef struct FireEvent { double deg; int cyl; } FireEvent;

/* Renders two full 720 degree cycles of sound, one sample at a time, and
 * records every pulse in crank-degree order. No audio device is involved. */
static int record_fire_events(const char *preset_id, double rpm, FireEvent *out, int max)
{
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index(preset_id)), "%s preset builds for the exhaust test", preset_id);

    EngineModel em;
    engine_build(&s, &em);

    static ExhaustSynth ex;
    memset(&ex, 0, sizeof(ex));

    unsigned prev_count[ENGINE_MAX_CYL];
    memset(prev_count, 0, sizeof(prev_count));

    int n = 0;
    double deg_per_sample = rpm * 6.0 / 44100.0;
    for (double deg = deg_per_sample; deg <= 1440.0 && n < max; deg += deg_per_sample) {
        short sample;
        exhaust_render(&ex, &em, 0.0, rpm, true, &sample, 1);
        for (int c = 0; c < em.throw_count && n < max; c++) {
            if (ex.fire_count[c] != prev_count[c]) {
                out[n].deg = deg;
                out[n].cyl = c;
                n++;
                prev_count[c] = ex.fire_count[c];
            }
        }
    }
    return n;
}

/* Every power stroke has to be heard, however fast the engine turns and
 * however few times a second the screen is drawn. */
static void test_exhaust_never_drops_a_pulse(void)
{
    printf("exhaust: no pulses lost at high rpm\n");
    Scene s;
    scene_init(&s);
    preset_build(&s, preset_index("inline4"));
    EngineModel em;
    engine_build(&s, &em);

    static ExhaustSynth ex;
    static short buf[2048];
    const double speeds[] = { 900.0, 6000.0, 12000.0, 30000.0 };
    for (int k = 0; k < 4; k++) {
        memset(&ex, 0, sizeof(ex));
        ex.master_volume = 0.7f;
        double seconds = 0.0;
        int loudest = 0;
        while (seconds < 5.0) {
            /* The crank on screen, as a 60 Hz display would leave it. */
            double shown = fmod(floor(seconds * 60.0) / 60.0 * speeds[k] * 6.0, 720.0);
            exhaust_render(&ex, &em, shown, speeds[k], true, buf, 2048);
            for (int i = 0; i < 2048; i++) if (abs(buf[i]) > loudest) loudest = abs(buf[i]);
            seconds += 2048.0 / 44100.0;
        }
        unsigned fired = 0;
        for (int c = 0; c < 4; c++) fired += ex.fire_count[c];
        double want = seconds * speeds[k] / 120.0 * 4.0;
        check(fabs(fired - want) <= want * 0.03 + 2.0, "%.0f rpm: heard %u of %.0f power strokes",
              speeds[k], fired, want);
        check(loudest > 1000, "%.0f rpm: and it makes a sound", speeds[k]);
    }

    unsigned before = ex.fire_count[0];
    for (int i = 0; i < 40; i++) exhaust_render(&ex, &em, 0.0, 30000.0, false, buf, 2048);
    int tail = 0;
    for (int i = 0; i < 2048; i++) if (abs(buf[i]) > tail) tail = abs(buf[i]);
    check(ex.fire_count[0] == before && tail < 10, "a stopped engine goes quiet");
}

static void test_exhaust_fires_each_cylinder_once_per_cycle(void)
{
    printf("exhaust: fires each cylinder once per 720 degrees\n");
    FireEvent events[16];
    int n = record_fire_events("inline4", 3000.0, events, 16);

    int count[ENGINE_MAX_CYL] = { 0 };
    for (int i = 0; i < n; i++) count[events[i].cyl]++;

    check(n == 8, "inline4 fires 8 times total across two full cycles (4 cyl x 2)");
    for (int c = 0; c < 4; c++)
        check(count[c] == 2, "cylinder %d fires exactly twice across two full cycles", c);
}

static void test_exhaust_180_vs_360_twin_rhythm_differs(void)
{
    printf("exhaust: 180 and 360 degree twins fire on different rhythms\n");

    FireEvent ev180[8], ev360[8];
    int n180 = record_fire_events("inline2_180", 3000.0, ev180, 8);
    int n360 = record_fire_events("inline2_360", 3000.0, ev360, 8);

    check(n180 == 4, "the 180-twin fires 4 times across two full cycles (2 cyl x 2)");
    check(n360 == 4, "the 360-twin fires 4 times across two full cycles (2 cyl x 2)");
    if (n180 != 4 || n360 != 4) return;

    double gap180[3], gap360[3];
    for (int i = 0; i < 3; i++) {
        gap180[i] = ev180[i + 1].deg - ev180[i].deg;
        gap360[i] = ev360[i + 1].deg - ev360[i].deg;
    }

    bool gaps180_even = fabs(gap180[0] - gap180[1]) < 2.0 && fabs(gap180[1] - gap180[2]) < 2.0;
    bool gaps360_even = fabs(gap360[0] - gap360[1]) < 2.0 && fabs(gap360[1] - gap360[2]) < 2.0;

    check(!gaps180_even, "180-twin firing intervals are uneven (%.0f, %.0f, %.0f deg apart) -- the 'uneven' twin note",
          gap180[0], gap180[1], gap180[2]);
    check(gaps360_even, "360-twin firing intervals are even (%.0f, %.0f, %.0f deg apart) -- the smooth twin note",
          gap360[0], gap360[1], gap360[2]);
}

/* -------------------------------------------------------------- case gen */

static int find_part(const Scene *s, const char *id)
{
    for (int i = 0; i < s->count; i++)
        if (strcmp(part_inst_def(&s->parts[i])->id, id) == 0) return i;
    return -1;
}

/* ------------------------------------------------- parts that matter */

/* Too big for the stack, and only one is ever needed at a time. */
static AppState      g_parts_app;
static EngineSolution g_parts_sol;

/* A warm preset with the simulation solved once. */
static AppState *warm_preset(const char *id)
{
    AppState *app = &g_parts_app;
    memset(app, 0, sizeof(*app));
    scene_init(&app->scene);
    preset_build(&app->scene, preset_index(id));
    app->fuel_index        = fuel_index("gasoline");
    app->ignition_mode     = IGN_SPARK;
    app->lambda            = 1.0f;
    app->spark_advance_deg = 10.0f;
    app->rpm               = 3000.0f;
    app->block_temp_c      = 90.0;
    atmosphere_defaults(&app->atmo);
    engine_build(&app->scene, &app->engine);
    app_update_combustion(app);
    return app;
}

static void resolve(AppState *app)
{
    engine_build(&app->scene, &app->engine);
    app_update_combustion(app);
}

static double torque_at(const EngineSpec *spec, double rpm)
{
    engine_solve(spec, rpm, 1.0, NULL, &g_parts_sol);
    return g_parts_sol.perf.brake_torque_nm;
}

static void set_all(Scene *s, const char *id, const char *key, float v)
{
    for (int i = 0; i < s->count; i++) {
        const PartDef *d = part_inst_def(&s->parts[i]);
        if (strcmp(d->id, id) != 0) continue;
        for (int k = 0; k < d->param_count; k++)
            if (strcmp(d->params[k].key, key) == 0) s->parts[i].params[k] = v;
    }
}

static void test_every_part_is_needed(void)
{
    printf("fitment: take any one part away and the engine dies\n");
    static const struct { const char *part, *word; } need[] = {
        { "cylinder_block", "block" },   { "cylinder_head", "head" },
        { "intake_valve", "intake valve" }, { "exhaust_valve", "exhaust valve" },
        { "valve_spring", "spring" },    { "camshaft", "cam" },
        { "spark_plug", "spark plug" },  { "ignition_coil", "coil" },
        { "injector", "fuel" },          { "fuel_pump", "pump" },
        { "fuel_tank", "tank" },
    };
    for (int n = 0; n < (int)(sizeof(need) / sizeof(need[0])); n++) {
        AppState *app = warm_preset("single");
        double before = app->perf.brake_torque_nm;
        for (int i = find_part(&app->scene, need[n].part); i >= 0; i = find_part(&app->scene, need[n].part))
            scene_remove(&app->scene, i);
        resolve(app);
        check(before > 30.0 && app->perf.brake_torque_nm < 0.0 && app->perf.fuel_flow_kg_h == 0.0,
              "without %s: %.1f Nm becomes %.1f and it burns nothing",
              need[n].part, before, app->perf.brake_torque_nm);
        check(strstr(app->cycle.note, need[n].word) != NULL, "and it says why: %s", app->cycle.note);
    }
}

static void test_one_dead_cylinder(void)
{
    printf("fitment: one missing plug kills one cylinder\n");
    AppState *app = warm_preset("inline4");
    check(app->fitment.firing == 4, "all four fire to begin with (%d)", app->fitment.firing);
    double all = app->perf.brake_torque_nm;
    scene_remove(&app->scene, find_part(&app->scene, "spark_plug"));
    resolve(app);
    double three = app->perf.brake_torque_nm;
    check(app->fitment.firing == 3 && app->fitment.motored == 1, "three fire and one is dragged round");
    check(three > 0.60 * all && three < 0.76 * all, "it costs a bit over a quarter: %.0f to %.0f Nm", all, three);

    int dead = -1;
    for (int c = 0; c < 4; c++) if (!app->engine.cyl[c].fires) dead = c;
    check(dead >= 0 && app_cylinder_cycle(app, dead)->peak_p_kpa < 0.6 * app->cycle.peak_p_kpa,
          "the dead one only sees compression pressure");
}

static void test_diesel_needs_no_spark(void)
{
    printf("fitment: compression ignition needs no plug or coil\n");
    AppState *app = warm_preset("single");
    scene_remove(&app->scene, find_part(&app->scene, "ignition_coil"));
    scene_remove(&app->scene, find_part(&app->scene, "spark_plug"));
    app->ignition_mode = IGN_COMPRESSION;
    resolve(app);
    check(app->fitment.firing == 1, "it still counts as complete");
    app->ignition_mode = IGN_SPARK;
    resolve(app);
    check(app->fitment.firing == 0, "but not once it is asked to run on a spark");
}

static void test_power_curve_shape(void)
{
    printf("breathing: the torque curve looks like a real engine's\n");
    for (int p = 0; p < preset_count(); p++) {
        AppState *app = warm_preset(preset_at(p)->id);
        const EngineSpec *spec = &app->fitment.spec;
        double best_t = 0.0, best_p = 0.0, rpm_t = 0.0, rpm_p = 0.0, ve_max = 0.0, bmep_max = 0.0;
        for (double rpm = 1000.0; rpm <= 9000.0; rpm += 500.0) {
            double t = torque_at(spec, rpm);
            if (t > best_t) { best_t = t; rpm_t = rpm; }
            if (g_parts_sol.perf.brake_power_kw > best_p) { best_p = g_parts_sol.perf.brake_power_kw; rpm_p = rpm; }
            if (g_parts_sol.ve > ve_max) ve_max = g_parts_sol.ve;
            if (g_parts_sol.perf.bmep_kpa > bmep_max) bmep_max = g_parts_sol.perf.bmep_kpa;
        }
        const char *id = preset_at(p)->id;
        check(rpm_t >= 2000.0 && rpm_t <= 5000.0, "%s: torque peaks mid-range (%.0f Nm at %.0f)", id, best_t, rpm_t);
        check(rpm_p > rpm_t && rpm_p <= 7500.0, "%s: power peaks later (%.0f kW at %.0f)", id, best_p, rpm_p);
        check(torque_at(spec, 8500.0) < 0.6 * best_t, "%s: and it is out of breath by 8500", id);
        check(ve_max > 0.85 && ve_max < 1.05, "%s: best volumetric efficiency %.2f", id, ve_max);
        torque_at(spec, 4000.0);
        const BreathTrace *b = &g_parts_sol.breath;
        double burnt = b->m_burnt_kg / (b->m_burnt_kg + b->m_fresh_kg);
        check(b->t_k[b->evo_deg] > 1200.0 && burnt < 0.10, "%s: the exhaust leaves hot (%.0f K) and nearly all of it leaves (%.0f%% stays)",
              id, b->t_k[b->evo_deg], burnt * 100.0);
        check(bmep_max > 900.0 && bmep_max < 1300.0, "%s: best BMEP %.0f kPa", id, bmep_max);
    }
}

static void test_airway_parts_shape_the_curve(void)
{
    printf("breathing: valves, cam, runners, throttle, filter, muffler\n");
    AppState *app = warm_preset("inline4");
    Scene *s = &app->scene;
    double low = torque_at(&app->fitment.spec, 1500.0), high = torque_at(&app->fitment.spec, 6500.0);

    set_all(s, "intake_valve", "head", 30.0f);
    resolve(app);
    check(torque_at(&app->fitment.spec, 6500.0) < 0.85 * high, "small intake valves choke the top end");

    app = warm_preset("inline4");
    set_all(s, "camshaft", "duration", 290.0f);
    resolve(app);
    double cam_low = torque_at(&app->fitment.spec, 1500.0), cam_high = torque_at(&app->fitment.spec, 6500.0);
    check(cam_high > 1.25 * high, "a long cam helps at 6500 rpm (%.0f to %.0f Nm)", high, cam_high);
    check(cam_low < 0.97 * low, "and hurts at 1500 (%.0f to %.0f Nm)", low, cam_low);

    app = warm_preset("inline4");
    set_all(s, "intake_manifold", "run_len", 450.0f);
    resolve(app);
    double long_low = torque_at(&app->fitment.spec, 2500.0), long_high = torque_at(&app->fitment.spec, 6500.0);
    set_all(s, "intake_manifold", "run_len", 100.0f);
    resolve(app);
    double short_low = torque_at(&app->fitment.spec, 2500.0), short_high = torque_at(&app->fitment.spec, 6500.0);
    check(long_low > 1.02 * short_low && short_high > 1.04 * long_high,
          "long runners win at 2500 (%.0f v %.0f), short ones at 6500 (%.0f v %.0f)",
          long_low, short_low, short_high, long_high);

    app = warm_preset("inline4");
    double open_t = torque_at(&app->fitment.spec, 3000.0), open_pump = g_parts_sol.fire.pmep_kpa;
    set_all(s, "throttle_body", "opening", 15.0f);
    resolve(app);
    double shut_t = torque_at(&app->fitment.spec, 3000.0);
    check(shut_t < 0.5 * open_t, "a nearly shut throttle cuts torque (%.0f to %.0f Nm)", open_t, shut_t);
    check(g_parts_sol.breath.manifold_kpa < 60.0 && g_parts_sol.fire.pmep_kpa < open_pump - 20.0,
          "by pulling a vacuum it has to pump against (%.0f kPa)", g_parts_sol.breath.manifold_kpa);

    app = warm_preset("inline4");
    double clean = torque_at(&app->fitment.spec, 5500.0);
    set_all(s, "air_filter", "dia", 60.0f);
    set_all(s, "air_filter", "length", 50.0f);
    set_all(s, "air_filter", "restr", 0.5f);
    resolve(app);
    check(torque_at(&app->fitment.spec, 5500.0) < 0.97 * clean, "a tiny clogged filter costs power");

    app = warm_preset("inline4");
    EngineSpec quiet = app->fitment.spec;
    quiet.air.back_k += 1.0 + 25.0;
    quiet.air.back_area_mm2 = 0.25 * ENGINR_PI * 45.0 * 45.0;
    check(torque_at(&quiet, 5500.0) < clean, "so does a restrictive muffler");
}

static void test_supply_limits(void)
{
    printf("supply: fuel, springs, spark and gasket\n");
    AppState *app = warm_preset("inline4");
    Scene *s = &app->scene;
    torque_at(&app->fitment.spec, 5000.0);
    check(!g_parts_sol.fuel_limited && !g_parts_sol.weak_spark && g_parts_sol.float_loss == 0.0,
          "the stock engine keeps up at 5000 rpm");

    set_all(s, "injector", "flow", 70.0f);
    resolve(app);
    torque_at(&app->fitment.spec, 5000.0);
    check(g_parts_sol.fuel_limited && g_parts_sol.lambda > 1.2, "small injectors run it lean (lambda %.2f)", g_parts_sol.lambda);

    app = warm_preset("inline4");
    double stock = app->fitment.spec.float_rpm;
    set_all(s, "valve_spring", "rate", 12.0f);
    resolve(app);
    check(app->fitment.spec.float_rpm < 0.65 * stock, "soft springs float at %.0f rpm, not %.0f",
          app->fitment.spec.float_rpm, stock);

    app = warm_preset("inline4");
    set_all(s, "ignition_coil", "kv", 10.0f);
    set_all(s, "spark_plug", "gap", 1.5f);
    resolve(app);
    check(app->solution.weak_spark && app->perf.brake_torque_nm < 0.0,
          "a weak coil cannot jump a wide gap (%.0f kV needed)", app->solution.kv_needed);

    app = warm_preset("inline4");
    double sealed = app->perf.brake_torque_nm;
    app->fitment.spec.leak = 0.10;
    check(torque_at(&app->fitment.spec, 3000.0) < 0.95 * sealed, "a leaking head joint costs torque");
}

static void test_solve_cache(void)
{
    printf("solve: remembering an answer never changes it\n");
    AppState *app = warm_preset("inline4");
    static SolveCache cache;
    static EngineSolution a, b;
    memset(&cache, 0, sizeof(cache));
    int wrong = 0;
    for (int i = 0; i < 6; i++) {
        double rpm = 2000.0 + 1500.0 * (i % 3);
        engine_solve(&app->fitment.spec, rpm, 1.0, &cache, &a);
        engine_solve(&app->fitment.spec, rpm, 1.0, &cache, &a);
        engine_solve(&app->fitment.spec, rpm, 1.0, NULL, &b);
        if (fabs(a.perf.brake_torque_nm - b.perf.brake_torque_nm) > 1e-9) wrong++;
    }
    check(wrong == 0, "cached and fresh agree at every speed (%d differ)", wrong);
}

/* ------------------------------------------------------ running by itself */

/* A cold preset with nothing holding its speed. */
static AppState *free_preset(const char *id)
{
    AppState *app = warm_preset(id);
    app->block_temp_c = app->atmo.temperature_c;
    app->speed_mode   = SPEED_FREE;
    app->rpm          = 0.0f;
    app->idle_rpm     = 850.0f;
    app->limiter_on   = true;
    app->limiter_rpm  = 6500.0f;
    app_tick(app, 0.0);
    return app;
}

static double g_lo, g_hi;       /* speed range over the last run_for() */

static void run_for(AppState *app, double seconds)
{
    g_lo = 1e9; g_hi = 0.0;
    for (double t = 0.0; t < seconds && app->sim_state == SIM_RUNNING; t += 1.0 / 30.0) {
        app_tick(app, 1.0 / 30.0);
        g_lo = fmin(g_lo, app->rpm);
        g_hi = fmax(g_hi, app->rpm);
    }
}

static AppState *idling(const char *id)
{
    AppState *app = free_preset(id);
    app_engine_start(app);
    run_for(app, 4.0);
    return app;
}

/* One cylinder with nothing in it but outside air, so only the moving metal
 * is left. */
static void bare_crank(DriveInputs *in, CycleResult *air)
{
    memset(air, 0, sizeof(*air));
    for (int i = 0; i < CYCLE_SAMPLES; i++) air->p[i] = 101.325;
    memset(in, 0, sizeof(*in));
    in->count         = 1;
    in->bore_mm       = 86.0;
    in->stroke_mm     = 86.0;
    in->p_ambient_kpa = 101.325;
    in->inertia_kgm2  = 0.01;
    in->cyl[0].kin      = (SliderCrank){ 86.0, 143.0, 86.0, 0.0 };
    in->cyl[0].recip_kg = 0.8;
    in->cyl[0].lit = in->cyl[0].dead = air;
}

static void test_crank_mechanics(void)
{
    printf("drive: a crank with no gas and no friction keeps its energy\n");
    static CycleResult air;
    DriveInputs in;
    DriveState  d;
    bare_crank(&in, &air);
    memset(&d, 0, sizeof(d));
    d.omega = 400.0;

    double e0 = 0.0, worst = 0.0, slow = 1e9, fast = 0.0;
    for (int i = 0; i < 2000; i++) {
        SliderState st;
        kin_solve(&in.cyl[0].kin, d.angle_deg, 60.0 / (2.0 * ENGINR_PI), &st);
        double e = 0.5 * (in.inertia_kgm2 + in.cyl[0].recip_kg * st.vel_ms * st.vel_ms) * d.omega * d.omega;
        if (i == 0) e0 = e;
        worst = fmax(worst, fabs(e / e0 - 1.0));
        slow = fmin(slow, d.omega);
        fast = fmax(fast, d.omega);
        drive_advance(&d, &in, 0.0005);
    }
    check(worst < 0.01, "it drifts by %.2f%% over a second", worst * 100.0);
    check(fast > 1.02 * slow, "while the piston makes it speed up and slow down (%.0f to %.0f rad/s)", slow, fast);

    memset(&d, 0, sizeof(d));
    d.omega    = 5.0;
    in.load_nm = 500.0;
    drive_advance(&d, &in, 0.1);
    double at = d.angle_deg;
    double moved = drive_advance(&d, &in, 0.5);
    check(d.omega == 0.0 && moved == 0.0 && d.angle_deg == at, "a load stops it dead and never turns it backwards");
}

static void test_starts_and_idles(void)
{
    printf("drive: every preset starts, idles and switches off\n");
    for (int p = 0; p < preset_count(); p++) {
        const char *id = preset_at(p)->id;
        AppState *app = free_preset(id);
        run_for(app, 0.5);
        check(app->rpm == 0.0f, "%s: sits still until started", id);
        app_engine_start(app);
        run_for(app, 2.0);
        check(app->run == ENGINE_ALIVE, "%s: catches within two seconds (%.0f rpm)", id, app->rpm);
        run_for(app, 5.0);
        run_for(app, 2.0);
        check(g_lo > 750.0 && g_hi < 950.0, "%s: idles near 850 (%.0f to %.0f)", id, g_lo, g_hi);
        app_engine_stop(app);
        run_for(app, 6.0);
        check(app->rpm == 0.0f, "%s: stops when switched off (%.0f rpm)", id, app->rpm);
    }
}

static void test_will_not_start_broken(void)
{
    printf("drive: an incomplete engine cranks but never starts\n");
    AppState *app = free_preset("single");
    scene_remove(&app->scene, find_part(&app->scene, "spark_plug"));
    app_engine_start(app);
    run_for(app, 2.0);
    check(app->run == ENGINE_CRANKING && app->rpm > 60.0f && app->rpm < 400.0f, "the starter turns it (%.0f rpm)", app->rpm);
    run_for(app, 6.0);
    check(app->run == ENGINE_OFF && app->drive.fired == 0, "it gives up without firing once");
    check(strstr(app->status_msg, "spark plug") != NULL, "and says why: %s", app->status_msg);

    app = free_preset("single");
    scene_remove(&app->scene, find_part(&app->scene, "flywheel"));
    app_tick(app, 0.0);
    app_engine_start(app);
    check(app->run == ENGINE_OFF, "with no flywheel the starter has nothing to turn");
}

static void test_throttle_load_and_stall(void)
{
    printf("drive: throttle revs it, load slows it, too much stalls it\n");
    AppState *app = idling("inline4");
    app->throttle = 1.0f;
    run_for(app, 3.0);
    run_for(app, 1.0);
    check(g_lo > 6300.0 && g_hi < 6700.0, "flat out it sits on the limiter (%.0f to %.0f)", g_lo, g_hi);

    app->load_nm = 100.0f;
    run_for(app, 6.0);
    double steady = app->rpm;
    engine_solve(&app->fitment.spec, steady, app->friction_multiplier, NULL, &g_parts_sol);
    check(steady > 4500.0 && steady < 6400.0 && fabs(g_parts_sol.perf.brake_torque_nm - 100.0) < 8.0,
          "loaded, it settles where torque meets load (%.0f rpm, %.0f Nm)", steady, g_parts_sol.perf.brake_torque_nm);

    app->throttle = 0.0f;
    run_for(app, 6.0);
    check(app->run == ENGINE_OFF && app->rpm < 60.0f, "lift off with the load still on and it stalls");
    check(strstr(app->status_msg, "Stalled") != NULL, "and says so: %s", app->status_msg);

    app->load_nm = 0.0f;
    app_engine_start(app);
    run_for(app, 4.0);
    check(app->run == ENGINE_ALIVE, "take the load off and it starts again");
}

static double seconds_to(AppState *app, double rpm)
{
    app->throttle = 1.0f;
    double t = 0.0;
    while (app->rpm < rpm && t < 10.0) { app_tick(app, 1.0 / 60.0); t += 1.0 / 60.0; }
    return t;
}

static void test_flywheel_weight(void)
{
    printf("drive: a heavy flywheel revs slowly\n");
    double normal = seconds_to(idling("inline4"), 5000.0);
    AppState *app = idling("inline4");
    set_all(&app->scene, "flywheel", "thick", 90.0f);
    double heavy = seconds_to(app, 5000.0);
    check(heavy > 1.6 * normal, "to 5000 rpm in %.2f s, or %.2f s with a thick one", normal, heavy);
}

static void test_over_rev_blows_it(void)
{
    printf("drive: with no limiter it revs until it breaks\n");
    AppState *app = idling("inline4");
    app->throttle = 1.0f;
    run_for(app, 15.0);
    check(app_blocked_reason(app) == NULL, "the limiter protects it");
    app->limiter_on = false;
    run_for(app, 15.0);
    check(app->valve_dropped && app->sim_state != SIM_RUNNING, "without it a valve goes at %.0f rpm", app->rpm);
    app_engine_start(app);
    check(app->run != ENGINE_CRANKING, "it will not start again like that");
    app_sim_reset(app);
    app->throttle = 0.0f;
    app_engine_start(app);
    run_for(app, 3.0);
    check(app->run == ENGINE_ALIVE, "a reset repairs it");
}

static void test_clutch_slips(void)
{
    printf("drive: a clutch only passes what it can hold\n");
    AppState *app = idling("inline4");
    app->throttle = 1.0f;
    app->load_nm  = 240.0f;
    set_all(&app->scene, "clutch", "clamp", 1000.0f);
    run_for(app, 4.0);
    check(app->run == ENGINE_ALIVE && app->rpm > 3000.0f, "a weak one slips and the engine keeps going");
    set_all(&app->scene, "clutch", "clamp", 8000.0f);
    run_for(app, 4.0);
    check(app->run == ENGINE_OFF, "a strong one drags it to a stop");
}

static void test_diesel_runs_lean(void)
{
    printf("drive: a diesel is throttled by its fuel\n");
    AppState *app = free_preset("single");
    app->ignition_mode     = IGN_COMPRESSION;
    app->fuel_index        = fuel_index("diesel");
    app->lambda            = 1.4f;
    app->spark_advance_deg = 12.0f;
    app->limiter_rpm       = 4500.0f;
    set_all(&app->scene, "cylinder_head", "chamber", 23.0f);
    app_tick(app, 0.0);
    check(app->engine.compression_ratio > 16.0, "squeezed to %.1f:1", app->engine.compression_ratio);
    app_engine_start(app);
    run_for(app, 10.0);
    check(app->run == ENGINE_ALIVE && app->rpm > 600.0f && app->rpm < 1300.0f, "it starts with no spark and idles (%.0f rpm)", app->rpm);
    check(app->solution.lambda > 2.5 && app->solution.ve > 0.7, "on a full breath of air and little fuel (lambda %.1f)", app->solution.lambda);
}

static void test_frame_rate_does_not_matter(void)
{
    printf("drive: the same engine at 30 and 240 frames a second\n");
    double at[2];
    for (int k = 0; k < 2; k++) {
        double dt = k ? 1.0 / 240.0 : 1.0 / 30.0;
        AppState *app = idling("inline4");
        app->throttle = 0.3f;
        app->load_nm  = 60.0f;
        for (double t = 0.0; t < 8.0; t += dt) app_tick(app, dt);
        at[k] = app->rpm;
    }
    check(fabs(at[0] - at[1]) < 0.03 * at[1], "both settle at the same speed (%.0f and %.0f rpm)", at[0], at[1]);
}

static void test_letting_go_of_a_held_engine(void)
{
    printf("drive: switching between held and free\n");
    AppState *app = warm_preset("inline4");
    app->idle_rpm    = 850.0f;
    app->limiter_rpm = 6500.0f;
    app->limiter_on  = true;
    app->sim_state   = SIM_RUNNING;
    app_tick(app, 1.0 / 60.0);
    app_set_speed_mode(app, SPEED_FREE);
    app_tick(app, 1.0 / 60.0);
    check(app->run == ENGINE_ALIVE && app->rpm > 2700.0f, "let go at 3000 it carries on from there (%.0f)", app->rpm);
    run_for(app, 12.0);
    check(app->run == ENGINE_ALIVE && app->rpm < 1000.0f, "and coasts down to an idle (%.0f)", app->rpm);
}

/* -------------------------------------------------- against real engines */

/* A cylinder can only fire with its piston at the top of the bore, whatever
 * the crank looks like. */
static void test_firing_happens_at_tdc(void)
{
    printf("firing order: every cylinder fires at top dead centre\n");
    struct { int phasing, throws; double gap; const char *name; } cranks[] = {
        { PHASE_PRESET_180_TWIN,      2,   0.0, "180 twin" },
        { PHASE_PRESET_360_TWIN,      2, 360.0, "360 twin" },
        { PHASE_PRESET_INLINE3,       3, 240.0, "inline 3" },
        { PHASE_PRESET_INLINE4,       4, 180.0, "inline 4" },
        { PHASE_PRESET_INLINE5,       5, 144.0, "inline 5" },
        { PHASE_PRESET_INLINE6,       6, 120.0, "inline 6" },
        { PHASE_PRESET_FLATPLANE_V8,  4, 180.0, "flat plane" },
        { PHASE_PRESET_CROSSPLANE_V8, 4,   0.0, "cross plane" },
        { PHASE_PRESET_EVEN,          1, 720.0, "even 1" },
        { PHASE_PRESET_EVEN,          2, 360.0, "even 2" },
        { PHASE_PRESET_EVEN,          3, 240.0, "even 3" },
        { PHASE_PRESET_EVEN,          5, 144.0, "even 5" },
        { PHASE_PRESET_EVEN,          7, 720.0 / 7.0, "even 7" },
        { PHASE_PRESET_EVEN,          8,  90.0, "even 8" },
        { PHASE_PRESET_INLINE4,       3, 240.0, "inline 4 table on 3 throws" },
    };

    for (int k = 0; k < (int)(sizeof(cranks) / sizeof(cranks[0])); k++) {
        Scene s;
        scene_init(&s);
        int ci = scene_add(&s, part_def_index("crankshaft"), (Vector3){ 0, 20, 0 });
        part_inst_set_param(&s.parts[ci], part_inst_param_index(&s.parts[ci], "throws"), (float)cranks[k].throws);
        part_inst_set_param(&s.parts[ci], part_inst_param_index(&s.parts[ci], "phasing"), (float)cranks[k].phasing);
        for (int t = 0; t < cranks[k].throws; t++) {
            PartInstance rod;
            part_inst_init(&rod, part_def_index("conrod"));
            rod.pos = s.parts[ci].pos;
            SnapResult sr = scene_find_snap(&s, &rod, -1, 1.0e6f);
            sr.target_copy = t;
            scene_link(&s, scene_add_instance(&s, &rod), &sr);
        }
        scene_resolve_links(&s);

        EngineModel em;
        engine_build(&s, &em);
        check(em.cyl_count == cranks[k].throws, "%s: every throw got its rod (%d)", cranks[k].name, em.cyl_count);

        double worst = 0.0;
        for (int c = 0; c < em.throw_count; c++) {
            SliderState st;
            kin_solve(&em.cyl[c].kin, em.cyl[c].firing_deg, 0.0, &st);
            if (st.pos_mm > worst) worst = st.pos_mm;
        }
        check(worst < 0.01, "%s: pistons are at the top when they fire (worst %.2f mm down)",
              cranks[k].name, worst);

        if (cranks[k].gap <= 0.0) continue;      /* these really are uneven */
        int order[ENGINE_MAX_CYL];
        double at[ENGINE_MAX_CYL], off = 0.0;
        int n = engine_firing_order(&em, order, at, ENGINE_MAX_CYL);
        for (int i = 0; i < n; i++) {
            double gap = (i + 1 < n) ? at[i + 1] - at[i] : at[0] + 720.0 - at[n - 1];
            if (fabs(gap - cranks[k].gap) > off) off = fabs(gap - cranks[k].gap);
        }
        check(off < 0.01, "%s: fires evenly, every %.1f degrees", cranks[k].name, cranks[k].gap);
    }
}

/* Volumetric efficiency is a statement about how much air got in, and
 * everything downstream has to notice. */
static void test_filling_sets_pressure(void)
{
    printf("cylinder filling\n");
    CycleInputs ci;
    base_cycle_inputs(&ci);
    CycleResult part, full;
    ci.ve = 0.4; cycle_run(&ci, &part);
    ci.ve = 0.8; cycle_run(&ci, &full);

    /* 82 x 78 mm at 101.325 kPa and 20 C holds 0.4960 g of air. */
    double air_mg = full.fuel_mass_mg * fuel_at(ci.fuel)->stoich_afr;
    check_near((float)air_mg, 0.8f * 496.0f, 4.0f, "80% filling traps 80% of the swept volume's air (mg)");
    check_near((float)(full.fuel_mass_mg / part.fuel_mass_mg), 2.0f, 0.01f, "twice the air takes twice the fuel");
    check(full.p[719] > part.p[719] * 1.6, "a fuller cylinder compresses to more pressure (%.1f vs %.1f bar)",
          full.p[719] / 100.0, part.p[719] / 100.0);
    check(part.pmep_kpa < full.pmep_kpa - 20.0, "a throttled engine works harder to breathe (%.0f vs %.0f kPa)",
          part.pmep_kpa, full.pmep_kpa);

    /* What a healthy naturally aspirated petrol engine really manages. */
    base_cycle_inputs(&ci);
    CycleResult cy;
    PerfResult pf;
    cycle_run(&ci, &cy);
    perf_compute(&cy, &ci, 4, 1.0, &pf);
    check(pf.bmep_kpa > 800.0 && pf.bmep_kpa < 1250.0, "BMEP is 8 to 12.5 bar (%.1f)", pf.bmep_kpa / 100.0);
    check(pf.bsfc_g_kwh > 220.0 && pf.bsfc_g_kwh < 300.0, "BSFC is 220 to 300 g/kWh (%.0f)", pf.bsfc_g_kwh);
    double wall = cy.wall_heat_j / (cy.fuel_mass_mg * 1e-6 * fuel_at(ci.fuel)->lhv_mj_kg * 1e6);
    check(wall > 0.10 && wall < 0.35, "10 to 35%% of the fuel's heat goes into the walls (%.0f%%)", wall * 100.0);
}

static void test_evaporation_cools_the_charge(void)
{
    printf("charge cooling\n");
    CycleInputs ci;
    base_cycle_inputs(&ci);
    CycleResult gas, meth, inj;
    cycle_run(&ci, &gas);
    ci.fuel = fuel_index("methanol");
    cycle_run(&ci, &meth);
    check(meth.t[600] < gas.t[600] - 40.0, "methanol's charge stays cooler through compression (%.0f vs %.0f K)",
          meth.t[600], gas.t[600]);

    /* A diesel's fuel is not in there during compression. */
    base_cycle_inputs(&ci);
    ci.ignition = IGN_COMPRESSION;
    cycle_run(&ci, &inj);
    check(inj.t[600] > gas.t[600] + 5.0, "injected fuel cannot cool compression it was not there for");
}

static void test_knock_verdict_agrees_with_octane(void)
{
    printf("knock verdict\n");
    int wrong = 0, knocked = 0, clean = 0;
    for (double cc = 25.0; cc <= 80.0; cc += 5.0) {
        for (double rpm = 1000.0; rpm <= 7000.0; rpm += 1500.0) {
            CycleInputs ci;
            base_cycle_inputs(&ci);
            ci.clearance_cc = cc;
            ci.rpm = rpm;
            CycleResult cy;
            cycle_run(&ci, &cy);
            bool knock = cy.knock_integral >= 1.0;
            if (knock) knocked++; else clean++;
            if (knock != (cy.octane_required >= fuel_at(ci.fuel)->octane_ron - 1e-6)) wrong++;
        }
    }
    check(knocked > 0 && clean > 0, "the sweep covers both (%d knocking, %d clean)", knocked, clean);
    check(wrong == 0, "it knocks exactly when it needs more octane than the fuel has (%d disagree)", wrong);
}

/* The crank effort in the CSV and the IMEP come from the same pressure trace
 * by two separate routes, so their averages have to meet. */
static void test_csv_torque_matches_indicated(void)
{
    printf("CSV torque\n");
    const char *ids[] = { "single", "inline4" };
    for (int k = 0; k < 2; k++) {
        static AppState app;
        setup_headless_app(&app, ids[k]);
        app.rpm = 3000.0f;
        app_update_combustion(&app);

        const char *path = "/tmp/enginr_selftest_new.csv";
        check(csv_export_cycle(&app, path), "%s: the CSV is written", ids[k]);
        FILE *f = fopen(path, "rb");
        static char line[8192];
        double sum = 0.0;
        int rows = 0;
        if (f && fgets(line, sizeof(line), f)) {
            while (rows < 720 && fgets(line, sizeof(line), f)) {
                int col = 0;
                for (char *t = line; t; t = strchr(t, ',') ? strchr(t, ',') + 1 : NULL, col++)
                    if (col >= 4 && (col - 4) % 6 == 4) sum += atof(t);
                rows++;
            }
        }
        if (f) fclose(f);
        remove(path);
        check(rows == 720, "%s: one row per degree", ids[k]);
        /* Gas pressure also pushes on the crankcase side, but that cancels
         * over a cycle, as does the piston's inertia. */
        check_near((float)(sum / 720.0), (float)app.perf.indicated_torque_nm,
                   (float)(app.perf.indicated_torque_nm * 0.02), ids[k]);
    }
}

static void test_overheating_seizes(void)
{
    printf("overheating\n");
    static AppState app;
    for (int i = 0; i < preset_count(); i++) {
        setup_headless_app(&app, preset_at(i)->id);
        app.rpm = 6000.0f;
        double hottest = 0.0;
        for (int t = 0; t < 4 * 1800; t++) {
            if (t % 8 == 0) app_update_combustion(&app);
            app_update_thermal(&app, 0.25f);
            if (app.block_temp_c > hottest) hottest = app.block_temp_c;
        }
        check(!app.seized && hottest > 80.0 && hottest < 110.0,
              "%s holds a normal temperature at 6000 rpm for half an hour (%.0f C)", preset_at(i)->id, hottest);
    }

    /* The same engine with its radiator taken off. */
    setup_headless_app(&app, "inline4");
    scene_remove(&app.scene, find_part(&app.scene, "radiator"));
    engine_build(&app.scene, &app.engine);
    app.rpm = 6000.0f;
    int t = 0;
    for (; t < 4 * 3600 && !app.seized; t++) {
        if (t % 8 == 0) app_update_combustion(&app);
        app_update_thermal(&app, 0.25f);
    }
    check(app.seized && t > 4 * 30, "without a radiator it seizes, but not instantly (%.0f s)", t * 0.25);
    check(app.sim_state == SIM_PAUSED, "seizing stops the engine");
    app_sim_run(&app);
    check(app.sim_state != SIM_RUNNING, "a seized engine will not run");
    app_sim_reset(&app);
    app_sim_run(&app);
    check(app.sim_state == SIM_RUNNING, "it runs again after a reset");
}

static void break_a_rod(AppState *app, const char *preset)
{
    setup_headless_app(app, preset);
    undo_init(&app->undo);
    undo_reset(&app->undo, &app->scene);
    app_mark_saved(app);
    app->rpm = 30000.0f;
    app->crank_angle = 100.0;
    app->swept_deg = 720.0;
    app_update_combustion(app);
    app_update_loads(app);
    engine_build(&app->scene, &app->engine);
}

static int loose_rods(const Scene *s)
{
    int n = 0;
    for (int i = 0; i < s->count; i++)
        if (s->parts[i].def == part_def_index("conrod") && s->parts[i].link.parent_uid == 0) n++;
    return n;
}

static void test_failure_is_contained(void)
{
    printf("failure: nothing else gets broken\n");
    static AppState app;

    break_a_rod(&app, "inline4");
    check(app.failed, "one 720 degree frame is enough to catch an over-rev");
    check(loose_rods(&app.scene) == 1, "exactly one rod lets go");
    check(!app_has_unsaved_work(&app), "a rod breaking does not count as an edit");
    app_sim_run(&app);
    check(app.sim_state != SIM_RUNNING, "it will not run with a broken rod");
    app_sim_step(&app);
    check(!app.step_request, "or step");

    /* Deleting a part shuffles every index after it. */
    unsigned rod = app.fail_rod_uid;
    scene_select_only(&app.scene, find_part(&app.scene, "cylinder_block"));
    app_delete_selection(&app);
    check(loose_rods(&app.undo.states[app.undo.cursor]) == 0, "undo history records the engine in one piece");
    PartLink pistons_before[4], pistons_after[4];
    int n = 0;
    for (int i = 0; i < app.scene.count && n < 4; i++)
        if (app.scene.parts[i].def == part_def_index("piston")) pistons_before[n++] = app.scene.parts[i].link;
    app_sim_reset(&app);
    n = 0;
    for (int i = 0; i < app.scene.count && n < 4; i++)
        if (app.scene.parts[i].def == part_def_index("piston")) pistons_after[n++] = app.scene.parts[i].link;
    int ri = scene_index_of_uid(&app.scene, rod);
    check(ri >= 0 && app.scene.parts[ri].link.parent_uid != 0, "the right rod is repaired after a delete");
    check(n == 4 && memcmp(pistons_before, pistons_after, sizeof(pistons_before)) == 0,
          "and no piston is given its joint by mistake");
    undo_free(&app.undo);

    break_a_rod(&app, "inline4");
    scene_select_only(&app.scene, find_part(&app.scene, "radiator"));
    app_delete_selection(&app);
    app_undo(&app);
    check(!app.failed && loose_rods(&app.scene) == 0, "undoing while broken leaves a whole engine");
    undo_free(&app.undo);

    break_a_rod(&app, "inline4");
    scene_remove(&app.scene, scene_index_of_uid(&app.scene, app.fail_rod_uid));
    int count = app.scene.count;
    app_advance_failure(&app, 1.0f / 60.0f);
    app_sim_reset(&app);
    check(!app.failed && app.scene.count == count && loose_rods(&app.scene) == 0,
          "resetting after deleting the broken rod is harmless");
    undo_free(&app.undo);
}

static void test_duplicate_keeps_its_own_joints(void)
{
    printf("duplicating joined parts\n");
    static Scene s;
    scene_init(&s);
    preset_build(&s, preset_index("single"));
    int rod = find_part(&s, "conrod"), pist = find_part(&s, "piston");

    scene_select_only(&s, pist);
    int n = s.count;
    scene_duplicate_selected(&s);
    scene_resolve_links(&s);
    check(s.count == n + 1 && s.parts[n].link.parent_uid == 0, "a copied piston comes out loose");
    check(Vector3Distance(s.parts[n].pos, s.parts[pist].pos) > 3.0f, "and beside the original, not inside it");

    scene_select_only(&s, rod);
    scene_select_toggle(&s, pist);
    n = s.count;
    scene_duplicate_selected(&s);
    scene_resolve_links(&s);
    int new_rod = -1, new_pist = -1;
    for (int i = n; i < s.count; i++) {
        if (s.parts[i].def == s.parts[rod].def)  new_rod  = i;
        if (s.parts[i].def == s.parts[pist].def) new_pist = i;
    }
    check(new_rod >= 0 && new_pist >= 0 && s.parts[new_pist].link.parent_uid == s.parts[new_rod].uid,
          "a rod and piston copied together stay joined to each other");
    check(new_rod >= 0 && s.parts[new_rod].link.parent_uid == 0, "but not to the crank the originals are on");
}

static void test_unsaved_work(void)
{
    printf("unsaved work\n");
    static AppState app;
    const char *path = "/tmp/enginr_selftest_new.json";
    remove(path);
    setup_headless_app(&app, "single");
    undo_init(&app.undo);
    undo_reset(&app.undo, &app.scene);
    app_mark_saved(&app);

    check(!app_has_unsaved_work(&app), "an untouched preset has nothing to lose");
    app_request_discard(&app, DISCARD_QUIT, 0);
    check(app.should_quit, "so quitting just quits");
    app.should_quit = false;

    app_place_part(&app, part_def_index("piston"), (Vector3){ 50, 0, 0 });
    app_request_discard(&app, DISCARD_QUIT, 0);
    check(!app.should_quit && app.show_discard_modal, "after an edit it asks first");
    app_discard_cancel(&app);
    check(!app.should_quit && app_has_unsaved_work(&app), "cancelling changes nothing");

    app_request_discard(&app, DISCARD_QUIT, 0);
    app_discard_save(&app);
    check(app.file_dialog.open && !app.should_quit, "saving something new asks where first");
    app.file_dialog.open = false;
    app_handle_file_dialog_result(&app, path);
    check(app.should_quit && !app_has_unsaved_work(&app), "then quits once it is safely written");
    app.should_quit = false;

    app.lambda = 0.9f;
    check(app_has_unsaved_work(&app), "changing the mixture of a saved project counts");
    app_save_project(&app);
    check(!app_has_unsaved_work(&app), "until it is saved");

    /* Undo must not forget, or change, which file is open. */
    app_undo(&app);
    check(strcmp(app.scene.path, path) == 0, "undo keeps the file it is saving to");
    check(app_has_unsaved_work(&app), "undoing past a save is a change");

    /* A save that cannot be written must not be followed by the quit. */
    snprintf(app.scene.path, sizeof(app.scene.path), "no_such_folder_here/x.json");
    app_request_discard(&app, DISCARD_QUIT, 0);
    app_discard_save(&app);
    check(!app.should_quit && app_has_unsaved_work(&app) && app.show_error_modal,
          "a failed save stops the quit and says so");

    int count = app.scene.count;
    check(project_load(&app, path) && app.scene.count == count + 1, "the saved file still opens");
    app_new_project(&app);
    check(app.scene.count == 0 && app.scene.path[0] == '\0' && !app_has_unsaved_work(&app),
          "a new project starts clean and unnamed");
    remove(path);
    undo_free(&app.undo);
}


/* The joints can all be intact and the engine still be nonsense to look at,
 * so check where the parts actually ended up. */
static void test_preset_layout(void)
{
    printf("presets: parts sit where they belong\n");
    for (int k = 0; k < preset_count(); k++) {
        const char *id = preset_at(k)->id;
        Scene s;
        scene_init(&s);
        check(preset_build(&s, k), "%s builds for the layout test", id);

        EngineModel em;
        engine_build(&s, &em);
        int block = find_part(&s, "cylinder_block");
        int intake = find_part(&s, "intake_manifold"), header = find_part(&s, "exhaust_header");
        int tank = find_part(&s, "fuel_tank"), rail = find_part(&s, "fuel_rail");
        check(block >= 0 && intake >= 0 && header >= 0 && tank >= 0 && rail >= 0,
              "%s has a block, intake, header, tank and rail", id);
        if (block < 0 || intake < 0 || header < 0 || tank < 0 || rail < 0) continue;

        float worst = 0.0f;
        for (int c = 0; c < em.throw_count; c++) {
            ResolvedMount bore;
            if (em.cyl[c].piston_index < 0 || !part_inst_find_mount(&s.parts[block], 1, c, &bore)) {
                worst = 1.0e6f;
                continue;
            }
            worst = fmaxf(worst, fabsf(s.parts[em.cyl[c].piston_index].pos.x - bore.pos.x));
        }
        check(worst < 0.01f, "%s: every piston is under its own bore (worst %.2f cm off)", id, worst);

        check((int)part_inst_param_by_key(&s.parts[intake], "runners", 0) == em.throw_count &&
              (int)part_inst_param_by_key(&s.parts[header], "cyl", 0) == em.throw_count,
              "%s: intake and header have one pipe per cylinder", id);
        check(fabsf(s.parts[intake].pos.x - s.parts[block].pos.x) < 0.01f &&
              fabsf(s.parts[header].pos.x - s.parts[block].pos.x) < 0.01f,
              "%s: intake and header are centred on the block", id);

        float tank_dist = Vector3Distance(s.parts[tank].pos, s.parts[block].pos);
        check(tank_dist < 100.0f, "%s: fuel tank is within a metre of the block (%.0f cm)", id, tank_dist);
        BoundingBox rb = part_inst_bounds(&s.parts[rail]), ib = part_inst_bounds(&s.parts[intake]);
        check(rb.max.z < ib.min.z, "%s: fuel rail clears the intake", id);
    }
}

static void test_case_gen_on_preset(void)
{
    printf("case gen: sizes a shell around a preset engine\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("inline4")), "inline4 preset builds for the case gen test");

    EngineModel em;
    engine_build(&s, &em);
    check(em.piston_count == 4, "sanity: all four pistons are fitted");

    CaseSpec spec;
    check(case_gen_compute(&s, &em, 15.0f, &spec), "case_gen_compute succeeds on a complete engine");
    check(spec.length_mm > em.stroke_mm, "the case is longer than a single stroke (spans the whole crank)");
    check(spec.height_mm > em.stroke_mm + em.rod_mm, "the case is tall enough to clear the full piston travel");
    check(spec.wall_mm > 0.0f, "wall thickness is a real, positive number");

    int before = s.count;
    int idx = case_gen_apply(&s, &spec);
    check(idx >= 0 && idx == before, "case_gen_apply adds exactly one new part");
    const PartDef *cd = part_inst_def(&s.parts[idx]);
    check(cd && strcmp(cd->id, "engine_case") == 0, "the new part is really an engine_case");
    check(fabsf(part_inst_param_by_key(&s.parts[idx], "length", -1.0f) - spec.length_mm) < 0.01f,
          "the case's length param matches what was computed");

    /* Regenerating should refit the same part, not pile up a second one. */
    CaseSpec spec2;
    case_gen_compute(&s, &em, 25.0f, &spec2);
    int idx2 = case_gen_apply(&s, &spec2);
    check(idx2 == idx && s.count == before + 1, "regenerating resizes the existing case instead of duplicating it");
    check(part_inst_param_by_key(&s.parts[idx2], "length", -1.0f) > spec.length_mm,
          "a bigger clearance produces a bigger case on regeneration");
}

/* Builds an inline-2 by hand, one drag-and-drop at a time, using the exact
 * same scene_find_snap()/scene_link() pair the GUI calls when a part is
 * dropped near a mount -- not the preset system's attach() helper, which
 * names the target mount copy directly and so never exercises the
 * heuristic at all. Each part is positioned where its own mount already
 * lines up with the specific target copy first (exactly what dragging it
 * there by hand puts on screen), then the real nearest-mount search is
 * asked to confirm and connect it -- this is the thing the case generator
 * actually depends on, so it is the thing this test has to prove works
 * for more than one cylinder. */
static int hand_snap(Scene *s, int child_def_idx, int parent_index, int parent_mount_row, int parent_copy)
{
    PartInstance ghost;
    part_inst_init(&ghost, child_def_idx);

    ResolvedMount pm;
    if (!part_inst_find_mount(&s->parts[parent_index], parent_mount_row, parent_copy, &pm)) return -1;

    ResolvedMount mine[MAX_RESOLVED_MOUNTS];
    int n = part_inst_mounts(&ghost, mine, MAX_RESOLVED_MOUNTS);
    int best = -1;
    for (int i = 0; i < n; i++)
        if (mount_types_compatible(mine[i].type, mine[i].socket, pm.type, pm.socket)) { best = i; break; }
    if (best < 0) return -1;

    ghost.pos = Vector3Add(ghost.pos, Vector3Subtract(pm.pos, mine[best].pos));

    SnapResult sr = scene_find_snap(s, &ghost, -1, SNAP_RADIUS);
    if (!sr.found) return -1;
    ghost.pos = Vector3Add(ghost.pos, sr.offset);

    int idx = scene_add_instance(s, &ghost);
    if (idx < 0) return -1;
    scene_link(s, idx, &sr);
    return idx;
}

static void test_case_gen_on_hand_built_engine(void)
{
    printf("case gen: works on a two-cylinder engine connected by hand, not a preset\n");
    Scene s;
    scene_init(&s);

    int block = scene_add(&s, part_def_index("cylinder_block"), (Vector3){ 0, 12.0f, 0 });
    check(block >= 0, "block placed");
    part_inst_set_param(&s.parts[block], part_inst_param_index(&s.parts[block], "cyl"), 2.0f);

    int crank = hand_snap(&s, part_def_index("crankshaft"), block, 0, 0);
    check(crank >= 0, "crank hand-snapped onto the block's main bearing");
    part_inst_set_param(&s.parts[crank], part_inst_param_index(&s.parts[crank], "throws"), 2.0f);

    int rod0 = hand_snap(&s, part_def_index("conrod"), crank, 2, 0);
    int rod1 = hand_snap(&s, part_def_index("conrod"), crank, 2, 1);
    check(rod0 >= 0 && rod1 >= 0, "both rods hand-snapped onto their own crank pin");
    check(rod0 != rod1, "sanity: the two rods are different parts");

    int pist0 = hand_snap(&s, part_def_index("piston"), rod0, 1, 0);
    int pist1 = hand_snap(&s, part_def_index("piston"), rod1, 1, 0);
    check(pist0 >= 0 && pist1 >= 0, "both pistons hand-snapped onto their own rod's small end");

    scene_resolve_links(&s);

    EngineModel em;
    engine_build(&s, &em);
    check(em.throw_count == 2, "engine_build sees two throws");
    check(em.cyl_count == 2, "engine_build found a rod on both throws");
    check(em.piston_count == 2, "engine_build found a piston on both rods");
    check(em.cyl[0].rod_index != em.cyl[1].rod_index && em.cyl[0].rod_index >= 0 && em.cyl[1].rod_index >= 0,
          "the two throws each got their own rod, not the same one twice");
    check(em.cyl[0].piston_index != em.cyl[1].piston_index && em.cyl[0].piston_index >= 0 && em.cyl[1].piston_index >= 0,
          "the two throws each got their own piston, not the same one twice");

    CaseSpec spec;
    check(case_gen_compute(&s, &em, 15.0f, &spec), "case_gen_compute succeeds on the hand-built engine");
    int idx = case_gen_apply(&s, &spec);
    check(idx >= 0, "case_gen_apply adds a case to the hand-built engine");
}

/* ----------------------------------------------------- dragging a joint */

/* The bug these cover: dragging a jointed part used to unlink it and then
 * immediately re-run the snap search, which found the mount it had just
 * left sitting zero millimetres away and re-grabbed it, every frame. A
 * piston bolted to a rod could not be moved at all. */
static void test_dragging_a_jointed_part_can_pull_it_off(void)
{
    printf("drag: a jointed part can actually be pulled off its mount\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("single")), "single preset builds for the drag test");

    EngineModel em;
    engine_build(&s, &em);
    int piston = em.cyl[0].piston_index;
    check(piston >= 0, "sanity: the single has a piston fitted");
    check(s.parts[piston].link.parent_uid != 0, "sanity: that piston starts jointed to its rod");

    AppState app;
    memset(&app, 0, sizeof(app));
    app.scene = s;
    scene_select_only(&app.scene, piston);

    Vector3 start = app.scene.parts[piston].pos;

    /* Slide it up a couple of millimetres at a time, the way the gizmo
     * feeds position in frame by frame, past the breakaway distance. */
    app_drag_joint_update(&app, DRAG_BEGIN);
    for (int i = 0; i < 60; i++) {
        app.scene.parts[piston].pos.y += 0.2f;
        app_drag_joint_update(&app, DRAG_MOVE);
    }
    check(app.drag_broke_free, "dragging past the breakaway distance frees the joint");
    app_drag_joint_update(&app, DRAG_END);

    check(app.scene.parts[piston].link.parent_uid == 0, "the piston is left detached, not re-grabbed");
    check(Vector3Distance(app.scene.parts[piston].pos, start) > DETACH_BREAKAWAY,
          "and it actually ended up where it was dragged to");

    scene_resolve_links(&app.scene);
    check(Vector3Distance(app.scene.parts[piston].pos, start) > DETACH_BREAKAWAY,
          "resolving joints afterwards does not yank it back either");
}

static void test_a_small_nudge_leaves_the_joint_alone(void)
{
    printf("drag: a nudge shorter than the breakaway springs back\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("single")), "single preset builds for the nudge test");

    EngineModel em;
    engine_build(&s, &em);
    int piston = em.cyl[0].piston_index;

    AppState app;
    memset(&app, 0, sizeof(app));
    app.scene = s;
    scene_select_only(&app.scene, piston);

    Vector3 start = app.scene.parts[piston].pos;
    unsigned parent = app.scene.parts[piston].link.parent_uid;

    app_drag_joint_update(&app, DRAG_BEGIN);
    for (int i = 0; i < 3; i++) {
        app.scene.parts[piston].pos.y += 0.2f;    /* 6 mm total, well under */
        app_drag_joint_update(&app, DRAG_MOVE);
    }
    check(!app.drag_broke_free, "a short nudge does not break the joint free");
    app_drag_joint_update(&app, DRAG_END);

    check(app.scene.parts[piston].link.parent_uid == parent, "the piston is still on the same rod");
    scene_resolve_links(&app.scene);
    check(Vector3Distance(app.scene.parts[piston].pos, start) < 0.01f,
          "and it sprang back to exactly where it started");
}

/* Shift-clicking a piston and its rod and dragging the pair: the joint
 * between them is inside the selection and must hold, while the rod's
 * joint to the crank crosses out of it and has to let go. */
static void test_dragging_a_multi_selection_moves_it_as_one(void)
{
    printf("drag: a shift-selected piston and rod move together, off the crank\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("single")), "single preset builds for the multi-select test");

    EngineModel em;
    engine_build(&s, &em);
    int rod = em.cyl[0].rod_index, piston = em.cyl[0].piston_index;
    check(rod >= 0 && piston >= 0, "sanity: the single has both a rod and a piston");

    AppState app;
    memset(&app, 0, sizeof(app));
    app.scene = s;
    scene_select_only(&app.scene, rod);
    scene_select_toggle(&app.scene, piston);      /* what shift-click does */
    check(scene_selection_count(&app.scene) == 2, "sanity: both parts are selected");

    Vector3 rod_start = app.scene.parts[rod].pos;
    float gap_before = Vector3Distance(app.scene.parts[rod].pos, app.scene.parts[piston].pos);

    app_drag_joint_update(&app, DRAG_BEGIN);
    for (int i = 0; i < 60; i++) {
        /* The gizmo moves every selected part by the same delta. */
        app.scene.parts[rod].pos.z    += 0.2f;
        app.scene.parts[piston].pos.z += 0.2f;
        app_drag_joint_update(&app, DRAG_MOVE);
    }
    app_drag_joint_update(&app, DRAG_END);
    scene_resolve_links(&app.scene);

    check(Vector3Distance(app.scene.parts[rod].pos, rod_start) > DETACH_BREAKAWAY,
          "the pair came off the crank instead of being hauled back onto it");
    check(fabsf(Vector3Distance(app.scene.parts[rod].pos, app.scene.parts[piston].pos) - gap_before) < 0.01f,
          "the piston stayed exactly where it was on the rod -- they moved as one piece");
    check(app.scene.parts[piston].link.parent_uid != 0,
          "the joint inside the selection is still connected");
    check(app.scene.parts[rod].link.parent_uid == 0,
          "the joint that crossed out of the selection let go");
}

/* Pulling a piston straight up runs it past the block's bore mount. It
 * should catch there, then let go again as the drag carries on, however
 * slowly the mouse moves. */
static void test_slow_drag_passes_through_a_mount(void)
{
    printf("drag: a slow drag catches a mount on the way past, then leaves it\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("single")), "single preset builds for the slow drag test");
    EngineModel em;
    engine_build(&s, &em);
    int piston = em.cyl[0].piston_index;
    check(piston >= 0, "sanity: the single has a piston fitted");
    if (piston < 0) return;

    AppState app;
    memset(&app, 0, sizeof(app));
    app.scene = s;
    scene_select_only(&app.scene, piston);

    Vector3 start = app.scene.parts[piston].pos;
    bool caught = false;
    app_drag_joint_update(&app, DRAG_BEGIN);
    for (int i = 0; i < 300; i++) {
        app.scene.parts[piston].pos.y += 0.05f;
        app_drag_joint_update(&app, DRAG_MOVE);
        scene_resolve_links(&app.scene);      /* the real frame loop does this too */
        if (app.scene.parts[piston].link.parent_uid == app.scene.parts[em.block_index].uid) caught = true;
    }
    app_drag_joint_update(&app, DRAG_END);

    check(caught, "the piston caught the block's bore on the way up");
    check(app.scene.parts[piston].link.parent_uid == 0, "and let go of it again");
    Vector3 want = { start.x, start.y + 15.0f, start.z };
    check(Vector3Distance(app.scene.parts[piston].pos, want) < 0.05f,
          "and it ended up exactly where the pointer took it");
}

static void test_dragging_a_loose_part_still_snaps(void)
{
    printf("drag: a loose part still snaps onto things as before\n");
    Scene s;
    scene_init(&s);
    int block = scene_add(&s, part_def_index("cylinder_block"), (Vector3){ 0, 12.0f, 0 });
    check(block >= 0, "block placed for the loose-part drag test");

    ResolvedMount pm;
    check(part_inst_find_mount(&s.parts[block], 0, 0, &pm), "found the block's main bearing");

    int crank = scene_add(&s, part_def_index("crankshaft"), (Vector3){ 0, 60.0f, 0 });
    check(crank >= 0, "crank placed loose");
    check(s.parts[crank].link.parent_uid == 0, "sanity: it starts with no joint");

    AppState app;
    memset(&app, 0, sizeof(app));
    app.scene = s;
    scene_select_only(&app.scene, crank);

    /* Slide it until its own main journal is right on the block's socket. */
    ResolvedMount cm;
    check(part_inst_find_mount(&app.scene.parts[crank], 0, 0, &cm), "found the crank's main journal");
    app_drag_joint_update(&app, DRAG_BEGIN);
    app.scene.parts[crank].pos = Vector3Add(app.scene.parts[crank].pos, Vector3Subtract(pm.pos, cm.pos));
    app_drag_joint_update(&app, DRAG_MOVE);
    app_drag_joint_update(&app, DRAG_END);

    check(app.scene.parts[crank].link.parent_uid == app.scene.parts[block].uid,
          "the loose crank snapped onto the block, exactly as it did before");
}

/* ---------------------------------------------------------------- export */

/* Only scad_generate() itself: pure file-writing, no subprocess. Actually
 * invoking OpenSCAD (stl_export()) is exercised separately by hand, not on
 * every selftest run -- spawning a real renderer is seconds of work, which
 * has no place in a suite meant to stay fast enough to run constantly. */
static void test_scad_generate_writes_valid_source(void)
{
    printf("export: scad_generate writes plausible OpenSCAD source\n");
    Scene s;
    scene_init(&s);
    check(preset_build(&s, preset_index("single")), "single preset builds for the scad test");

    const char *path = "/tmp/enginr_selftest.scad";
    check(scad_generate(&s, path), "scad_generate writes the file");

    FILE *f = fopen(path, "rb");
    check(f != NULL, "the file actually exists");
    if (f) {
        char buf[8192];
        size_t n = fread(buf, 1, sizeof(buf) - 1, f);
        buf[n] = '\0';
        fclose(f);

        check(strstr(buf, "union()") != NULL, "wraps the scene in a top-level union()");
        check(strstr(buf, "multmatrix(") != NULL, "places parts with multmatrix()");
        check(strstr(buf, "cube(") != NULL || strstr(buf, "cylinder(") != NULL,
              "emits at least one real OpenSCAD primitive");

        /* Every multmatrix[...] should have exactly 4 rows of 4 numbers --
         * a quick, cheap sanity check that the matrix emission did not
         * truncate or duplicate a row for some primitive kind. */
        int matrices = 0, bad = 0;
        const char *p = buf;
        while ((p = strstr(p, "multmatrix([[")) != NULL) {
            int rows = 0;
            for (const char *q = p; *q && *q != ')'; q++) if (*q == '[') rows++;
            if (rows != 5) bad++;   /* the outer [ plus one per row */
            matrices++;
            p += 13;
        }
        check(matrices > 0, "at least one transform was actually written");
        check(bad == 0, "every multmatrix has exactly four rows");
    }
    remove(path);
}

static void test_csv_export_writes_plausible_rows(void)
{
    printf("export: csv_export_cycle writes one row per crank degree\n");
    AppState app;
    setup_headless_app(&app, "single");
    app.rpm = 3000.0f;
    app_update_combustion(&app);
    check(app.combustion_ready, "sanity: combustion solved for the single preset");

    const char *path = "/tmp/enginr_selftest.csv";
    check(csv_export_cycle(&app, path), "csv_export_cycle writes the file");

    FILE *f = fopen(path, "rb");
    check(f != NULL, "the file actually exists");
    if (f) {
        char line[1024];
        int rows = 0;
        bool saw_header = false, saw_torque_column = false;
        double torque_min = 1e30, torque_max = -1e30;
        while (fgets(line, sizeof(line), f)) {
            if (!saw_header) {
                saw_header = true;
                saw_torque_column = strstr(line, "cyl1_torque_nm") != NULL;
                continue;
            }
            rows++;
            /* crank_deg,cyl_pressure_kpa,cyl_temp_k,burn_fraction,
             * cyl1_piston_mm,cyl1_piston_ms,cyl1_piston_accel_g,
             * cyl1_rod_force_n,cyl1_torque_nm,... */
            double vals[9];
            int n = sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
                          &vals[0], &vals[1], &vals[2], &vals[3], &vals[4],
                          &vals[5], &vals[6], &vals[7], &vals[8]);
            if (n == 9) {
                if (vals[8] < torque_min) torque_min = vals[8];
                if (vals[8] > torque_max) torque_max = vals[8];
            }
        }
        fclose(f);
        check(saw_torque_column, "the header names a torque column per cylinder");
        check(rows == 721, "one data row per crank degree, 0 through 720 inclusive");
        check(torque_max > 0.0 && torque_min < 0.0,
              "torque swings both positive and negative over a full cycle, as a real crank effort does");
    }
    remove(path);
}

/* ---------------------------------------------------------------- project */

static void test_project_save_load_roundtrip(void)
{
    printf("project: save/load round-trips a scene exactly\n");
    AppState app;
    memset(&app, 0, sizeof(app));
    scene_init(&app.scene);
    check(preset_build(&app.scene, preset_index("inline2_180")), "inline2_180 builds for the project test");
    engine_build(&app.scene, &app.engine);

    app.fuel_index = fuel_index("diesel");
    app.ignition_mode = IGN_COMPRESSION;
    app.lambda = 1.15f;
    app.spark_advance_deg = 22.0f;
    app.rpm = 4200.0f;
    app.speed_mode  = SPEED_HELD;
    app.idle_rpm    = 1100.0f;
    app.limiter_on  = false;
    app.limiter_rpm = 7200.0f;
    atmosphere_defaults(&app.atmo);
    app.atmo.temperature_c = -5.0;
    app.atmo.altitude_m = 1200.0;
    app.weather.rain_intensity = 0.4f;
    app.weather.wind_speed_ms = 6.0f;

    const char *path = "/tmp/enginr_selftest_project.json";
    check(project_save(&app, path), "project_save writes the file");

    AppState loaded;
    memset(&loaded, 0, sizeof(loaded));
    scene_init(&loaded.scene);
    check(project_load(&loaded, path), "project_load reads it back");

    check(loaded.scene.count == app.scene.count, "the same number of parts came back");
    bool all_match = true;
    for (int i = 0; i < app.scene.count; i++) {
        const PartInstance *a = &app.scene.parts[i], *b = &loaded.scene.parts[i];
        if (a->def != b->def) { all_match = false; break; }
        if (Vector3Distance(a->pos, b->pos) > 0.01f) { all_match = false; break; }
        const PartDef *d = part_inst_def(a);
        for (int k = 0; k < d->param_count; k++)
            if (fabsf(part_inst_param(a, k) - part_inst_param(b, k)) > 0.01f) { all_match = false; break; }
    }
    check(all_match, "every part's def, position and params came back unchanged");

    /* Joints: rather than compare raw uids (which project_load deliberately
     * remaps), check that the same *parts* end up jointed to each other. */
    bool links_match = true;
    for (int i = 0; i < app.scene.count; i++) {
        bool a_has_parent = app.scene.parts[i].link.parent_uid != 0;
        bool b_has_parent = loaded.scene.parts[i].link.parent_uid != 0;
        if (a_has_parent != b_has_parent) { links_match = false; break; }
    }
    check(links_match, "which parts are jointed at all survives the round trip");

    check(loaded.fuel_index == app.fuel_index, "fuel choice round-trips");
    check(loaded.ignition_mode == app.ignition_mode, "ignition mode round-trips");
    check(fabsf(loaded.rpm - app.rpm) < 0.01f, "rpm round-trips");
    check(loaded.speed_mode == SPEED_HELD && loaded.idle_rpm == 1100.0f && !loaded.limiter_on && loaded.limiter_rpm == 7200.0f,
          "so do the idle speed, rev limiter and whether the speed is held");
    check(fabsf((float)loaded.atmo.temperature_c - (float)app.atmo.temperature_c) < 0.01f, "ambient temperature round-trips");
    check(fabsf((float)loaded.atmo.altitude_m - (float)app.atmo.altitude_m) < 0.01f, "altitude round-trips");
    check(fabsf(loaded.weather.rain_intensity - app.weather.rain_intensity) < 0.01f, "rain intensity round-trips");

    remove(path);
}

static void test_project_load_rejects_garbage(void)
{
    printf("project: load refuses a file that is not one of ours\n");
    const char *path = "/tmp/enginr_selftest_garbage.json";
    FILE *f = fopen(path, "wb");
    check(f != NULL, "sanity: could write the garbage file");
    if (f) { fputs("{\"hello\": \"not a project\"}", f); fclose(f); }

    AppState app;
    memset(&app, 0, sizeof(app));
    scene_init(&app.scene);
    check(!project_load(&app, path), "a file missing the project magic is rejected");

    remove(path);
}

/* ------------------------------------------------------------------ main */

int selftest_run(void)
{
    g_fail = g_pass = 0;
    part_defs_init();

    printf("Enginr self test\n----------------\n");
    test_catalogue();
    test_crank_geometry();
    test_snapping();
    test_links();
    test_undo();
    test_picking();
    test_kinematics();
    test_engine_pose();
    test_fuel_table();
    test_atmosphere();
    test_compression_ratio_geometry();
    test_cycle_otto_plausible();
    test_cycle_diesel_plausible();
    test_fuel_switch_verify();
    test_thermal_step();
    test_friction_multiplier();
    test_water_ingestion_detection();
    test_ambient_temp_raises_power();
    test_rain_changes_block_temperature_curve();
    test_balance_inline4();
    test_balance_twins();
    test_validity_complete_engine();
    test_validity_catches_real_problems();
    test_dyno_sweep_shape();
    test_rod_loads();
    test_failure_does_not_trigger_normally();
    test_failure_triggers_on_overrev();
    test_every_part_is_needed();
    test_one_dead_cylinder();
    test_diesel_needs_no_spark();
    test_power_curve_shape();
    test_airway_parts_shape_the_curve();
    test_supply_limits();
    test_solve_cache();
    test_crank_mechanics();
    test_starts_and_idles();
    test_will_not_start_broken();
    test_throttle_load_and_stall();
    test_flywheel_weight();
    test_over_rev_blows_it();
    test_clutch_slips();
    test_diesel_runs_lean();
    test_frame_rate_does_not_matter();
    test_letting_go_of_a_held_engine();
    test_firing_happens_at_tdc();
    test_filling_sets_pressure();
    test_evaporation_cools_the_charge();
    test_knock_verdict_agrees_with_octane();
    test_csv_torque_matches_indicated();
    test_overheating_seizes();
    test_failure_is_contained();
    test_duplicate_keeps_its_own_joints();
    test_unsaved_work();
    test_exhaust_never_drops_a_pulse();
    test_exhaust_fires_each_cylinder_once_per_cycle();
    test_exhaust_180_vs_360_twin_rhythm_differs();
    test_preset_layout();
    test_case_gen_on_preset();
    test_case_gen_on_hand_built_engine();
    test_dragging_a_jointed_part_can_pull_it_off();
    test_a_small_nudge_leaves_the_joint_alone();
    test_dragging_a_multi_selection_moves_it_as_one();
    test_slow_drag_passes_through_a_mount();
    test_dragging_a_loose_part_still_snaps();
    test_scad_generate_writes_valid_source();
    test_csv_export_writes_plausible_rows();
    test_project_save_load_roundtrip();
    test_project_load_rejects_garbage();

    printf("----------------\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
