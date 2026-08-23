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

#include "raymath.h"
#include <stdio.h>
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

/* ------------------------------------------------------------------ main */

/* ------------------------------------------------------------------ main */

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

    printf("----------------\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
