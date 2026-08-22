#include "app/selftest.h"

#include "parts/part_inst.h"
#include "scene/scene.h"
#include "app/undo.h"
#include "sim/engine.h"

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

    printf("----------------\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
