#include "app/selftest.h"

#include "parts/part_inst.h"
#include "scene/scene.h"
#include "app/undo.h"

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

    printf("----------------\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
