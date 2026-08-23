#include "app/app.h"
#include "ui/ui.h"
#include "app/presets.h"
#include "rlImGui.h"
#include "raymath.h"
#include "sim/fuel.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

void app_init(AppState *app)
{
    part_defs_init();

    scene_init(&app->scene);
    undo_init(&app->undo);
    undo_reset(&app->undo, &app->scene);
    gizmo_init(&app->gizmo);
    viewcam_init(&app->cam);
    renderer_init(&app->renderer);

    app->view_mode          = (app->settings.view_mode == 1) ? VIEW_2D : VIEW_3D;
    app->renderer.show_grid = app->settings.show_grid;
    app->renderer.show_axes = app->settings.show_axes;

    app->sim_state    = SIM_STOPPED;
    app->step_request = false;
    app->sim_time     = 0.0;
    app->crank_angle  = 0.0;
    app->rpm          = 1000.0f;
    app->step_degrees = 10.0f;
    engine_build(&app->scene, &app->engine);

    app->fuel_index              = fuel_index("gasoline");
    if (app->fuel_index < 0) app->fuel_index = 0;
    app->ignition_mode           = IGN_SPARK;
    app->lambda                  = 1.0f;
    app->volumetric_efficiency   = 0.85f;
    app->spark_advance_deg       = 16.0f;
    atmosphere_defaults(&app->atmo);
    app->combustion_ready        = false;
    app_update_combustion(app);

    app->viewport         = (Rectangle){ 0.0f, 0.0f, 16.0f, 16.0f };
    app->viewport_hovered = false;
    app->drag_def         = -1;
    app->ghost_active     = false;
    app->snap_valid       = false;
    app->show_about       = false;
    app->should_quit      = false;
    app->status_msg[0]    = '\0';
    app->status_msg_time  = 0.0;

    viewcam_frame(&app->cam, scene_bounds(&app->scene));
}

void app_shutdown(AppState *app)
{
    app->settings.view_mode = (app->view_mode == VIEW_2D) ? 1 : 0;
    app->settings.show_grid = app->renderer.show_grid;
    app->settings.show_axes = app->renderer.show_axes;
    if (!IsWindowFullscreen()) {
        app->settings.window_w = GetScreenWidth();
        app->settings.window_h = GetScreenHeight();
    }
    app->settings.layout_valid = true;
    settings_save(&app->settings);

    renderer_shutdown(&app->renderer);
    undo_free(&app->undo);
}

/* ------------------------------------------------------------- transport */

void app_sim_run(AppState *app)   { app->sim_state = SIM_RUNNING; app_status(app, "Running"); }
void app_sim_pause(AppState *app) { if (app->sim_state == SIM_RUNNING) { app->sim_state = SIM_PAUSED; app_status(app, "Paused"); } }
void app_sim_step(AppState *app)  { app->step_request = true; if (app->sim_state == SIM_RUNNING) app->sim_state = SIM_PAUSED; }

void app_sim_reset(AppState *app)
{
    app->sim_state   = SIM_STOPPED;
    app->sim_time    = 0.0;
    app->crank_angle = 0.0;
    app->step_request = false;
    app_status(app, "Simulation reset");
}

/* --------------------------------------------------------------- editing */

void app_commit(AppState *app, const char *label)
{
    undo_commit(&app->undo, &app->scene, label);
    app->scene.dirty = true;
}

void app_new_project(AppState *app)
{
    scene_clear(&app->scene);
    undo_reset(&app->undo, &app->scene);
    app_sim_reset(app);
    app_status(app, "New project");
}

void app_load_preset(AppState *app, int index)
{
    const EnginePreset *p = preset_at(index);
    if (!p || !preset_build(&app->scene, index)) { app_status(app, "Could not build that preset"); return; }
    undo_reset(&app->undo, &app->scene);
    app_sim_reset(app);
    engine_build(&app->scene, &app->engine);
    app_frame_selection(app);
    app_status(app, "Loaded %s", p->name);
}

void app_place_part(AppState *app, int def_index, Vector3 pos)
{
    int idx = scene_add(&app->scene, def_index, pos);
    if (idx < 0) { app_status(app, "Scene is full (%d parts)", SCENE_MAX_PARTS); return; }
    scene_select_only(&app->scene, idx);
    app_commit(app, "Place part");
    app_status(app, "Placed %s", app->scene.parts[idx].name);
}

void app_delete_selection(AppState *app)
{
    int n = scene_selection_count(&app->scene);
    if (n == 0) return;
    scene_remove_selected(&app->scene);
    app_commit(app, "Delete");
    app_status(app, "Deleted %d part%s", n, n == 1 ? "" : "s");
}

void app_duplicate_selection(AppState *app)
{
    int n = scene_selection_count(&app->scene);
    if (n == 0) return;
    scene_duplicate_selected(&app->scene);
    app_commit(app, "Duplicate");
    app_status(app, "Duplicated %d part%s", n, n == 1 ? "" : "s");
}

void app_undo(AppState *app)
{
    if (undo_undo(&app->undo, &app->scene)) app_status(app, "Undo");
    else                                    app_status(app, "Nothing to undo");
}

void app_redo(AppState *app)
{
    if (undo_redo(&app->undo, &app->scene)) app_status(app, "Redo");
    else                                    app_status(app, "Nothing to redo");
}

void app_set_view_mode(AppState *app, ViewMode mode)
{
    if (app->view_mode == mode) return;
    viewcam_sync_zoom(&app->cam, app->view_mode, mode);
    app->view_mode = mode;
}

void app_frame_selection(AppState *app)
{
    if (scene_selection_count(&app->scene) > 0)
        viewcam_frame(&app->cam, scene_selection_bounds(&app->scene));
    else
        viewcam_frame(&app->cam, scene_bounds(&app->scene));
}

void app_update_combustion(AppState *app)
{
    const EngineModel *em = &app->engine;

    if (!em->has_crank || em->piston_count == 0) {
        app->combustion_ready = false;
        return;
    }

    atmosphere_compute(&app->atmo, &app->atmo_now);

    CycleInputs *ci = &app->cycle_in;
    memset(ci, 0, sizeof(*ci));
    ci->bore_mm       = em->bore_mm;
    ci->stroke_mm     = em->stroke_mm;
    ci->rod_mm        = em->rod_mm;
    ci->clearance_cc  = em->clearance_cc;

    ci->fuel      = app->fuel_index;
    ci->ignition  = app->ignition_mode;
    ci->lambda    = (double)app->lambda;
    ci->ve        = (double)app->volumetric_efficiency;

    /* The cycle model divides by rpm in several places (burn duration,
     * ignition delay); a stationary engine still has to resolve to some
     * cycle, so treat anything below cranking speed as cranking speed. */
    ci->rpm = (app->rpm > 200.0f) ? (double)app->rpm : 200.0;
    ci->spark_advance_deg = (double)app->spark_advance_deg;

    ci->p_intake_kpa    = app->atmo_now.pressure_kpa;
    ci->t_intake_k      = app->atmo_now.temperature_k;
    ci->p_exhaust_kpa   = app->atmo_now.pressure_kpa;
    ci->oxygen_fraction = app->atmo_now.oxygen_fraction;

    /* Chamber wall temperature is set mostly by the cooling system, not by
     * the outside air; a fixed running-temperature baseline stands in until
     * the M5 cooling model computes it from what the engine is actually
     * doing. */
    ci->t_wall_k = 393.15;

    cycle_run(ci, &app->cycle);
    perf_compute(&app->cycle, ci, em->piston_count, &app->perf);
    app->combustion_ready = true;
}

/* Where the flash should sit for a given piston: a little above the wrist
 * pin origin, roughly at the crown -- close enough to the combustion
 * chamber that the burst reads as coming from the right cylinder without
 * needing to hunt down the actual chamber geometry. */
static Vector3 flash_position_for_piston(const PartInstance *piston)
{
    BoundingBox bb = part_inst_bounds(piston);
    return (Vector3){ (bb.min.x + bb.max.x) * 0.5f, bb.max.y, (bb.min.z + bb.max.z) * 0.5f };
}

void app_update_flashes(AppState *app)
{
    app->flash_count = 0;
    if (!app->combustion_ready) return;

    const EngineModel *em = &app->engine;
    const CycleResult *cy = &app->cycle;

    float heat = clampf(((float)cy->peak_p_kpa / 100.0f - 25.0f) / 70.0f, 0.0f, 1.0f);
    Color flash_col = {
        (unsigned char)lerpf(255.0f, 255.0f, heat),
        (unsigned char)lerpf(130.0f, 250.0f, heat),
        (unsigned char)lerpf( 40.0f, 225.0f, heat),
        255
    };

    for (int c = 0; c < em->throw_count && app->flash_count < ENGINE_MAX_CYL; c++) {
        int pi = em->cyl[c].piston_index;
        if (pi < 0 || pi >= app->scene.count) continue;

        double theta_c = app->crank_angle - em->cyl[c].firing_deg;
        while (theta_c < 0.0)    theta_c += 720.0;
        while (theta_c >= 720.0) theta_c -= 720.0;

        int idx = (int)(theta_c + 0.5);
        if (idx < 0) idx = 0; if (idx > 720) idx = 720;
        double xb = cy->xb[idx];

        float strength = (float)(4.0 * xb * (1.0 - xb));
        if (strength < 0.02f) continue;

        CombustionFlash *fl = &app->flashes[app->flash_count++];
        fl->pos      = flash_position_for_piston(&app->scene.parts[pi]);
        fl->strength = strength;
        fl->color    = flash_col;
    }
}

void app_status(AppState *app, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(app->status_msg, sizeof(app->status_msg), fmt, ap);
    va_end(ap);
    app->status_msg_time = GetTime();
}

Ray app_viewport_ray(const AppState *app, Vector2 mouse)
{
    Camera3D cam = viewcam_camera(&app->cam, app->view_mode);
    Vector2 local = { mouse.x - app->viewport.x, mouse.y - app->viewport.y };
    return GetScreenToWorldRayEx(local, cam, (int)app->viewport.width, (int)app->viewport.height);
}

/* Where the mouse ray meets the floor, which is where a dropped part lands. */
static bool ground_point(const AppState *app, Vector2 mouse, Vector3 *out)
{
    Ray r = app_viewport_ray(app, mouse);
    if (fabsf(r.direction.y) < 1e-5f) return false;
    float t = -r.position.y / r.direction.y;
    if (t < 0.0f) return false;
    *out = Vector3Add(r.position, Vector3Scale(r.direction, t));
    return true;
}

/* ------------------------------------------------------------- shortcuts */

static void handle_shortcuts(AppState *app)
{
    if (ui_wants_keyboard()) return;

#if defined(__APPLE__)
    bool mod = IsKeyDown(KEY_LEFT_SUPER) || IsKeyDown(KEY_RIGHT_SUPER);
#else
    bool mod = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
#endif
    bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);

    if (IsKeyPressed(KEY_SPACE)) {
        if (app->sim_state == SIM_RUNNING) app_sim_pause(app);
        else                               app_sim_run(app);
    }
    if (IsKeyPressed(KEY_PERIOD))   app_sim_step(app);
    if (mod && IsKeyPressed(KEY_R)) app_sim_reset(app);
    if (mod && IsKeyPressed(KEY_Q)) app->should_quit = true;
    if (mod && IsKeyPressed(KEY_N)) app_new_project(app);

    if (mod && IsKeyPressed(KEY_Z)) { if (shift) app_redo(app); else app_undo(app); }
    if (mod && IsKeyPressed(KEY_D)) app_duplicate_selection(app);
    if (mod && IsKeyPressed(KEY_A)) scene_select_all(&app->scene);

    if (IsKeyPressed(KEY_DELETE) || IsKeyPressed(KEY_BACKSPACE)) app_delete_selection(app);
    if (IsKeyPressed(KEY_ESCAPE)) scene_select_none(&app->scene);

    if (IsKeyPressed(KEY_W)) app->gizmo.mode = GIZMO_TRANSLATE;
    if (IsKeyPressed(KEY_E)) app->gizmo.mode = GIZMO_ROTATE;

    if (IsKeyPressed(KEY_TAB))  app_set_view_mode(app, app->view_mode == VIEW_3D ? VIEW_2D : VIEW_3D);
    if (IsKeyPressed(KEY_G))    app->renderer.show_grid = !app->renderer.show_grid;
    if (IsKeyPressed(KEY_M))    app->renderer.show_mounts = !app->renderer.show_mounts;
    if (IsKeyPressed(KEY_F))    app_frame_selection(app);
    if (IsKeyPressed(KEY_HOME)) viewcam_reset(&app->cam);
    if (IsKeyPressed(KEY_F1))   app->settings.panel_help = !app->settings.panel_help;
}

/* ------------------------------------------------------- viewport input */

static void update_library_drag(AppState *app)
{
    app->ghost_active = false;
    app->snap_valid   = false;
    if (app->drag_def < 0) return;

    Vector2 mouse = GetMousePosition();
    Vector3 ground;
    bool over = app->viewport_hovered ||
                (mouse.x >= app->viewport.x && mouse.x < app->viewport.x + app->viewport.width &&
                 mouse.y >= app->viewport.y && mouse.y < app->viewport.y + app->viewport.height);

    if (over && ground_point(app, mouse, &ground)) {
        part_inst_init(&app->ghost, app->drag_def);
        /* Sit the part on the floor rather than half buried in it. */
        BoundingBox bb = part_inst_bounds(&app->ghost);
        app->ghost.pos = (Vector3){ ground.x, ground.y - bb.min.y, ground.z };

        app->snap = scene_find_snap(&app->scene, &app->ghost, -1, SNAP_RADIUS);
        if (app->snap.found) {
            app->ghost.pos = Vector3Add(app->ghost.pos, app->snap.offset);
            app->snap_valid = true;
        }
        app->ghost_active = true;
    }

    /* Released: drop it, or throw it away if the pointer left the viewport. */
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        if (app->ghost_active) {
            int idx = scene_add_instance(&app->scene, &app->ghost);
            if (idx >= 0) {
                if (app->snap_valid) scene_link(&app->scene, idx, &app->snap);
                scene_select_only(&app->scene, idx);
                app_commit(app, "Place part");
                if (app->snap_valid)
                    app_status(app, "Snapped %s to %s", app->scene.parts[idx].name,
                               mount_type_name(app->snap.type));
                else
                    app_status(app, "Placed %s", app->scene.parts[idx].name);
            } else {
                app_status(app, "Scene is full (%d parts)", SCENE_MAX_PARTS);
            }
        }
        app->drag_def = -1;
        app->ghost_active = false;
        app->snap_valid = false;
    }
}

static void update_viewport_interaction(AppState *app)
{
    Camera3D cam = viewcam_camera(&app->cam, app->view_mode);
    Vector2 mouse = GetMousePosition();

    bool committed = false;
    bool gizmo_owns = gizmo_update(&app->gizmo, &app->scene, cam, app->viewport, mouse,
                                   app->viewport_hovered, &committed);

    /* While a single part is being slid around, let it grab a mount point. */
    app->snap_valid = false;
    if (app->gizmo.dragging && app->gizmo.mode == GIZMO_TRANSLATE &&
        scene_selection_count(&app->scene) == 1 && app->scene.active >= 0) {
        int a = app->scene.active;
        /* Ignore the part's own parent while dragging, otherwise it can
         * never be pulled off what it is already attached to. */
        scene_unlink(&app->scene, a);
        SnapResult sr = scene_find_snap(&app->scene, &app->scene.parts[a], a, SNAP_RADIUS);
        if (sr.found) {
            app->scene.parts[a].pos = Vector3Add(app->scene.parts[a].pos, sr.offset);
            scene_link(&app->scene, a, &sr);
            app->snap = sr;
            app->snap_valid = true;
        }
    }

    if (committed) app_commit(app, app->gizmo.mode == GIZMO_ROTATE ? "Rotate" : "Move");

    if (gizmo_owns) return;

    /* Plain left click selects. */
    if (app->viewport_hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
        !IsKeyDown(KEY_LEFT_ALT) && !IsKeyDown(KEY_RIGHT_ALT)) {
        Ray ray = app_viewport_ray(app, mouse);
        int hit = scene_pick(&app->scene, ray);
        bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        if (hit >= 0) {
            if (shift) scene_select_toggle(&app->scene, hit);
            else       scene_select_only(&app->scene, hit);
        } else if (!shift) {
            scene_select_none(&app->scene);
        }
    }
}

/* ----------------------------------------------------------------- frame */

void app_frame(AppState *app)
{
    /* 1. Build the UI first: it decides where the viewport actually is. */
    rlImGuiBegin();
    ui_draw(app);

    /* 2. Input the UI did not swallow. */
    handle_shortcuts(app);

    if (app->drag_def >= 0) {
        update_library_drag(app);
    } else {
        update_viewport_interaction(app);
    }

    /* Joints hold the assembly together as parameters change. */
    scene_resolve_links(&app->scene);

    bool camera_free = !app->gizmo.dragging && app->drag_def < 0;
    viewcam_update(&app->cam, app->view_mode, app->viewport_hovered && camera_free, app->viewport);

    /* 3. Advance the crankshaft. At n rpm it turns 6n degrees per second. */
    double deg_per_sec = (double)app->rpm * 6.0;
    if (app->sim_state == SIM_RUNNING) {
        double dt = (double)GetFrameTime();
        if (dt > 0.1) dt = 0.1;        /* never jump after a stall */
        app->sim_time    += dt;
        app->crank_angle += deg_per_sec * dt;
    } else if (app->step_request) {
        app->crank_angle += app->step_degrees;
        if (deg_per_sec > 1e-6) app->sim_time += app->step_degrees / deg_per_sec;
        app->step_request = false;
    }
    app->crank_angle = fmod(app->crank_angle, 720.0);
    if (app->crank_angle < 0.0) app->crank_angle += 720.0;

    /* 3b. Work out what the user has built, then pose it. */
    engine_build(&app->scene, &app->engine);
    engine_apply_pose(&app->scene, &app->engine, app->crank_angle);
    app_update_combustion(app);
    app_update_flashes(app);

    /* 4. Render the scene offscreen at real device resolution so it stays
     *    sharp on a HiDPI display. */
    Vector2 dpi = GetWindowScaleDPI();
    if (dpi.x <= 0.0f) dpi.x = 1.0f;
    if (dpi.y <= 0.0f) dpi.y = 1.0f;
    renderer_resize(&app->renderer,
                    (int)(app->viewport.width  * dpi.x + 0.5f),
                    (int)(app->viewport.height * dpi.y + 0.5f));

    RenderInput in = { 0 };
    in.scene      = &app->scene;
    in.cam        = &app->cam;
    in.mode       = app->view_mode;
    in.gizmo      = &app->gizmo;
    in.ghost      = app->ghost_active ? &app->ghost : NULL;
    in.snap       = app->snap;
    in.snap_valid = app->snap_valid;
    in.flashes    = app->flashes;
    in.flash_count= app->flash_count;
    renderer_draw(&app->renderer, &in);

    /* 5. Composite: scene underneath, ImGui on top. */
    BeginDrawing();
        ClearBackground((Color){ 30, 30, 30, 255 });
        Texture2D tex = app->renderer.target.texture;
        DrawTexturePro(tex,
                       (Rectangle){ 0.0f, 0.0f, (float)tex.width, -(float)tex.height },
                       app->viewport, (Vector2){ 0.0f, 0.0f }, 0.0f, WHITE);
        rlImGuiEnd();
    EndDrawing();
}
