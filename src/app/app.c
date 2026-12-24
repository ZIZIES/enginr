#include "app/app.h"
#include "ui/ui.h"
#include "app/presets.h"
#include "app/project.h"
#include "app/paths.h"
#include "export/case_gen.h"
#include "export/scad_gen.h"
#include "export/stl_export.h"
#include "export/csv_export.h"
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
    exhaust_init(&app->exhaust);

    app->view_mode          = (app->settings.view_mode == 1) ? VIEW_2D : VIEW_3D;
    app->renderer.show_grid = app->settings.show_grid;
    app->renderer.show_axes = app->settings.show_axes;

    app->sim_state    = SIM_STOPPED;
    app->step_request = false;
    app->sim_time     = 0.0;
    app->crank_angle  = 0.0;
    app->rpm          = 0.0f;
    app->speed_mode   = SPEED_FREE;
    app->run          = ENGINE_OFF;
    app->ignition_on  = false;
    app->throttle     = 0.0f;
    app->load_nm      = 0.0f;
    app->idle_rpm     = 850.0f;
    app->limiter_on   = true;
    app->limiter_rpm  = 6500.0f;
    memset(&app->drive, 0, sizeof(app->drive));
    memset(&app->idle, 0, sizeof(app->idle));
    app->step_degrees = 10.0f;
    engine_build(&app->scene, &app->engine);

    app->fuel_index              = fuel_index("gasoline");
    if (app->fuel_index < 0) app->fuel_index = 0;
    app->ignition_mode           = IGN_SPARK;
    app->lambda                  = 1.0f;
    app->spark_advance_deg       = 10.0f;
    atmosphere_defaults(&app->atmo);
    app->weather.sun_intensity  = 0.0f;
    app->weather.rain_intensity = 0.0f;
    app->weather.snow_intensity = 0.0f;
    app->weather.wind_speed_ms  = 0.0f;
    app->block_temp_c           = app->atmo.temperature_c;
    app->friction_multiplier    = thermal_friction_multiplier(app->block_temp_c);
    app->water_ingested         = 0.0;
    app->hydrolocked            = false;
    app->seized                 = false;
    app->thermal_history_count  = 0;
    app->thermal_history_pos    = 0;
    app->thermal_history_accum  = 0.0;
    app->combustion_ready        = false;
    app_update_combustion(app);

    memset(&app->balance, 0, sizeof(app->balance));
    memset(&app->validity, 0, sizeof(app->validity));
    memset(app->rod_stress_fraction, 0, sizeof(app->rod_stress_fraction));
    memset(&app->dyno, 0, sizeof(app->dyno));
    app->dyno_ready     = false;
    app->dyno_rpm_min   = 1000.0f;
    app->dyno_rpm_max   = 8000.0f;
    app->overlay_mode      = OVERLAY_NONE;
    app->cutaway_enabled   = false;
    app->cutaway_position  = 0.5f;
    app->explode_factor    = 0.0f;
    app->failed            = false;
    app->fail_cylinder     = -1;
    app->fail_rod_uid      = 0;

    app->viewport         = (Rectangle){ 0.0f, 0.0f, 16.0f, 16.0f };
    app->viewport_hovered = false;
    app->drag_def         = -1;
    app->drag_link_active = false;
    app->drag_broke_free  = false;
    memset(app->drag_link_saved, 0, sizeof(app->drag_link_saved));
    app->ghost_active     = false;
    app->snap_valid       = false;
    app->show_about       = false;
    app->should_quit      = false;
    app->discard_action     = DISCARD_NONE;
    app->show_discard_modal = false;
    app->swept_deg          = 0.0;
    app_mark_saved(app);
    app->status_msg[0]    = '\0';
    app->status_msg_time  = 0.0;

    memset(&app->file_dialog, 0, sizeof(app->file_dialog));
    app->file_dialog_action  = FILE_ACTION_NONE;
    app->show_case_gen_modal = false;
    app->case_gen_clearance_mm = 15.0f;
    app->show_error_modal    = false;
    app->error_title[0]      = '\0';
    app->error_message[0]    = '\0';
    app->openscad_available  = stl_export_available();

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

    exhaust_shutdown(&app->exhaust);
    renderer_shutdown(&app->renderer);
    undo_free(&app->undo);
}

/* ------------------------------------------------------------- transport */

const char *app_blocked_reason(const AppState *app)
{
    if (app->failed)      return "A connecting rod is broken: reset the simulation to repair it";
    if (app->hydrolocked) return "Hydrolocked: reset the simulation to drain the cylinders";
    if (app->seized)      return "Seized from overheating: reset the simulation to repair it";
    if (app->valve_dropped) return "A piston hit a valve: reset the simulation to repair it";
    return NULL;
}

void app_sim_run(AppState *app)
{
    const char *why = app_blocked_reason(app);
    if (why) { app_status(app, "%s", why); return; }
    app->sim_state = SIM_RUNNING;
    app_status(app, "Running");
    if (app->speed_mode == SPEED_FREE && app->run == ENGINE_OFF && app->drive.rpm_avg < 30.0)
        app_engine_start(app);
}

/* ------------------------------------------------------------- the key */

void app_engine_at_rest(AppState *app)
{
    app->run         = ENGINE_OFF;
    app->ignition_on = false;
    app->crank_time  = 0.0;
    app->pedal       = 0.0;
    memset(&app->drive, 0, sizeof(app->drive));
    memset(&app->idle, 0, sizeof(app->idle));
    app->drive.angle_deg = app->crank_angle;
    if (app->speed_mode == SPEED_FREE) app->rpm = 0.0f;
}

void app_engine_start(AppState *app)
{
    const char *why = app_blocked_reason(app);
    if (why) { app_status(app, "%s", why); return; }
    if (app->speed_mode != SPEED_FREE || app->run != ENGINE_OFF) return;
    if (!app->engine.has_crank) { app_status(app, "There is no crankshaft to turn"); return; }
    if (drive_find_on_crank(&app->scene, &app->engine, "flywheel") < 0) {
        app_status(app, "The starter turns the flywheel's ring gear, and there is no flywheel on the crank");
        return;
    }
    app->sim_state   = SIM_RUNNING;
    app->ignition_on = true;
    app->run         = ENGINE_CRANKING;
    app->crank_time  = 0.0;
    /* Extra air to get going on, the way an idle valve opens for a start. */
    app->idle.integral = 0.6;
    app_status(app, "Cranking");
}

void app_engine_stop(AppState *app)
{
    app->ignition_on = false;
    app->run         = ENGINE_OFF;
    app_status(app, "Ignition off");
}

void app_set_speed_mode(AppState *app, SpeedMode mode)
{
    if (mode == app->speed_mode) return;
    app->speed_mode = mode;
    if (mode == SPEED_HELD) {
        if (app->rpm < 500.0f) app->rpm = 3000.0f;
        app->run         = ENGINE_OFF;
        app->ignition_on = false;
        return;
    }
    /* Let go of a running engine and it carries on from the speed it had. */
    float rpm = app->rpm;
    bool  was = app->sim_state == SIM_RUNNING;
    app_engine_at_rest(app);
    if (was && rpm > 300.0f && app->fitment.firing > 0) {
        app->ignition_on     = true;
        app->run             = ENGINE_ALIVE;
        app->idle.integral   = 0.4;
        app->drive.omega     = rpm * 2.0 * ENGINR_PI / 60.0;
        app->drive.rpm_avg   = rpm;
        app->rpm             = rpm;
        for (int c = 0; c < ENGINE_MAX_CYL; c++) app->drive.lit[c] = app->engine.cyl[c].fires;
    }
}

/* Works the pedal, idle valve, clutch and starter, then lets the crank go. */
static double advance_free(AppState *app, double dt)
{
    const EngineModel *em = &app->engine;
    DriveState *d = &app->drive;

    double want = app->rev_held ? 1.0 : (double)app->throttle;
    app->pedal += clampd(want - app->pedal, -8.0 * dt, 8.0 * dt);
    idle_control_step(&app->idle, d->rpm_avg, app->idle_rpm,
                      app->pedal < 0.02 && app->run == ENGINE_ALIVE, dt);
    if (app->run == ENGINE_CRANKING) app->idle.output = app->idle.integral;   /* parked until it catches */

    app->inertia_kgm2 = drive_inertia(&app->scene, em);
    int clutch = drive_find_on_crank(&app->scene, em, "clutch");
    app->clutch_nm = clutch >= 0 ? drive_clutch_capacity_nm(&app->scene.parts[clutch]) : 0.0;

    DriveInputs in;
    memset(&in, 0, sizeof(in));
    in.bore_mm       = em->bore_mm;
    in.stroke_mm     = em->stroke_mm;
    in.p_ambient_kpa = app->atmo_now.pressure_kpa;
    in.inertia_kgm2  = app->inertia_kgm2;
    in.friction_mult = app->friction_multiplier;
    in.ignition_on   = app->ignition_on;
    in.ignition_deg  = app->spark_advance_deg;
    in.limiter_rpm   = app->limiter_on ? (double)app->limiter_rpm : 0.0;
    /* Nobody lets the clutch in until it is running. */
    in.load_nm = app->run == ENGINE_ALIVE ? (double)app->load_nm : 0.0;
    if (clutch >= 0 && in.load_nm > app->clutch_nm) in.load_nm = app->clutch_nm;
    /* A starter sized for the engine it is bolted to. */
    if (app->run == ENGINE_CRANKING) in.starter_nm = 50.0 + 60.0 * em->displacement_cc / 1000.0;

    const EngineSolution *sol = &app->solution;
    for (int c = 0; app->combustion_ready && c < em->throw_count; c++) {
        if (em->cyl[c].piston_index < 0) continue;
        DriveCylinder *cy = &in.cyl[in.count];
        cy->kin        = em->cyl[c].kin;
        cy->firing_deg = em->cyl[c].firing_deg;
        cy->recip_kg   = em->cyl[c].recip_mass_kg;
        cy->can_fire   = app->fitment.missing[c] == 0 && app->live.firing > 0 && !sol->weak_spark;
        cy->dead       = app->fitment.sealed[c] ? &sol->dead : &sol->open;
        cy->lit        = cy->can_fire ? &sol->fire : cy->dead;
        in.count++;
    }

    /* drive.c counts cylinders that have pistons; everyone else counts throws. */
    bool lit[ENGINE_MAX_CYL];
    memcpy(lit, d->lit, sizeof(lit));
    for (int c = 0, k = 0; c < em->throw_count; c++) if (em->cyl[c].piston_index >= 0) d->lit[k++] = lit[c];
    d->angle_deg = app->crank_angle;
    double turned = drive_advance(d, &in, dt);
    memcpy(lit, d->lit, sizeof(lit));
    memset(d->lit, 0, sizeof(d->lit));
    for (int c = 0, k = 0; c < em->throw_count; c++) if (em->cyl[c].piston_index >= 0) d->lit[c] = lit[k++];

    app->crank_angle = d->angle_deg;
    app->rpm = d->rpm_avg > 0.0 ? (float)d->rpm_avg : 0.0f;

    if (app->run == ENGINE_CRANKING) {
        app->crank_time += dt;
        if (d->rpm_avg > 450.0 && d->since_fired_s < 0.5) {
            app->run = ENGINE_ALIVE;
            app_status(app, "Running");
        } else if (app->crank_time > 5.0) {
            app_engine_stop(app);
            app_status(app, "Will not start: %s", app->cycle.note);
        }
    } else if (app->run == ENGINE_ALIVE && d->rpm_avg < 60.0) {
        app_engine_stop(app);
        app_status(app, app->load_nm > 1.0f ? "Stalled: too much load for the torque it was making"
                                            : "Stalled");
    }
    return turned;
}

void app_sim_pause(AppState *app) { if (app->sim_state == SIM_RUNNING) { app->sim_state = SIM_PAUSED; app_status(app, "Paused"); } }

void app_sim_step(AppState *app)
{
    const char *why = app_blocked_reason(app);
    if (why) { app_status(app, "%s", why); return; }
    app->step_request = true;
    if (app->sim_state == SIM_RUNNING) app->sim_state = SIM_PAUSED;
}

void app_sim_reset(AppState *app)
{
    app->sim_state   = SIM_STOPPED;
    app->sim_time    = 0.0;
    app->crank_angle = 0.0;
    app->step_request = false;
    /* A reset is a cold restart: the block cools back to ambient and any
     * hydrolock is cleared, the same way you would not expect a stalled,
     * flooded engine to still be flooded after walking away and starting
     * fresh. */
    app->block_temp_c   = app->atmo.temperature_c;
    app->water_ingested = 0.0;
    app->hydrolocked    = false;
    app->seized         = false;
    app->valve_dropped  = false;
    app->valve_damage   = 0.0;
    app_engine_at_rest(app);
    app->thermal_history_count = 0;
    app->thermal_history_pos   = 0;
    app->thermal_history_accum = 0.0;
    app_clear_failure(app);
    app_status(app, "Simulation reset");
}

/* --------------------------------------------------------------- editing */

/* Index of the broken rod if its old joint can still be put back: the rod and
 * whatever it was on both still exist, the user has not already joined it to
 * something else, and nothing else has taken its place. Otherwise -1. */
static int mendable_rod(const AppState *app)
{
    if (!app->failed) return -1;
    int ri = scene_index_of_uid(&app->scene, app->fail_rod_uid);
    if (ri < 0 || app->scene.parts[ri].link.parent_uid != 0) return -1;
    int parent = scene_index_of_uid(&app->scene, app->fail_saved_link.parent_uid);
    if (parent < 0 || !scene_mount_is_free(&app->scene, parent, app->fail_saved_link.parent_mount_def,
                                           app->fail_saved_link.parent_mount_copy)) return -1;
    return ri;
}

/* A broken rod is something the simulation did, not something the user
 * built, so undo history and saved files have to record the engine in one
 * piece. These put the joint back for just long enough to take the copy. */
static int mend_begin(AppState *app, PartInstance *broken)
{
    int ri = mendable_rod(app);
    if (ri < 0) return -1;
    *broken = app->scene.parts[ri];
    app->scene.parts[ri].link = app->fail_saved_link;
    app->scene.parts[ri].rot  = app->fail_saved_rot;
    return ri;
}

static void mend_end(AppState *app, int ri, const PartInstance *broken)
{
    if (ri >= 0) app->scene.parts[ri] = *broken;
}

void app_commit(AppState *app, const char *label)
{
    PartInstance broken;
    int ri = mend_begin(app, &broken);
    undo_commit(&app->undo, &app->scene, label);
    mend_end(app, ri, &broken);
    app->scene.dirty = true;
}

/* The settings a project file stores beside the parts, apart from rpm, which
 * is a throttle position rather than work worth protecting. */
static void operating_point(const AppState *app, double out[OPERATING_POINT_LEN])
{
    int n = 0;
    out[n++] = app->fuel_index;
    out[n++] = (double)app->ignition_mode;
    out[n++] = app->lambda;
    out[n++] = app->spark_advance_deg;
    out[n++] = app->atmo.temperature_c;
    out[n++] = app->atmo.sea_level_pressure_kpa;
    out[n++] = app->atmo.altitude_m;
    out[n++] = app->atmo.relative_humidity_pct;
    out[n++] = app->weather.sun_intensity;
    out[n++] = app->weather.rain_intensity;
    out[n++] = app->weather.snow_intensity;
    out[n++] = app->weather.wind_speed_ms;
    out[n++] = app->idle_rpm;
    out[n++] = app->limiter_on ? app->limiter_rpm : 0.0;
}

void app_mark_saved(AppState *app)
{
    app->scene.dirty = false;
    operating_point(app, app->saved_point);
}

bool app_has_unsaved_work(const AppState *app)
{
    bool has_file = app->scene.path[0] != '\0';
    if (app->scene.dirty && (app->scene.count > 0 || has_file)) return true;
    if (!has_file) return false;      /* sliders alone are not a project yet */

    double now[OPERATING_POINT_LEN];
    operating_point(app, now);
    return memcmp(now, app->saved_point, sizeof(now)) != 0;
}

static void discard_perform(AppState *app)
{
    DiscardAction action = app->discard_action;
    app->discard_action = DISCARD_NONE;
    switch (action) {
    case DISCARD_NEW:    app_new_project(app); break;
    case DISCARD_PRESET: app_load_preset(app, app->discard_preset); break;
    case DISCARD_OPEN:   app_open_project_dialog(app); break;
    case DISCARD_QUIT:   app->should_quit = true; break;
    case DISCARD_NONE:
    default:             break;
    }
}

void app_request_discard(AppState *app, DiscardAction action, int preset_index)
{
    app->discard_action = action;
    app->discard_preset = preset_index;
    if (!app_has_unsaved_work(app)) { discard_perform(app); return; }
    /* Closing the window can land while a file dialog is up. */
    app->file_dialog.open   = false;
    app->file_dialog_action = FILE_ACTION_NONE;
    app->show_discard_modal = true;
}

void app_discard_proceed(AppState *app) { discard_perform(app); }
void app_discard_cancel(AppState *app)  { app->discard_action = DISCARD_NONE; }
void app_discard_save(AppState *app)    { app_save_project(app); }

void app_new_project(AppState *app)
{
    app_clear_failure(app);
    scene_clear(&app->scene);
    undo_reset(&app->undo, &app->scene);
    app_mark_saved(app);
    app_sim_reset(app);
    app_status(app, "New project");
}

void app_load_preset(AppState *app, int index)
{
    const EnginePreset *p = preset_at(index);
    app_clear_failure(app);
    if (!p || !preset_build(&app->scene, index)) { app_status(app, "Could not build that preset"); return; }
    undo_reset(&app->undo, &app->scene);
    app_mark_saved(app);
    app_sim_reset(app);
    engine_build(&app->scene, &app->engine);
    app_frame_selection(app);
    app_status(app, "Loaded %s", p->name);
}

/* ------------------------------------------------ projects and export ---
 * app.h's doc comment on these covers the split: opening the dialog is
 * cheap enough to call from anywhere (a menu item, a keyboard shortcut),
 * while actually reading or writing a file only happens once the user has
 * confirmed a real path, in app_handle_file_dialog_result() below. */

void app_open_project_dialog(AppState *app)
{
    file_dialog_open(&app->file_dialog, FILE_DIALOG_OPEN, "Open Project",
                     paths_projects_dir(), NULL, ".json");
    app->file_dialog_action = FILE_ACTION_OPEN_PROJECT;
}

/* Directory part of a saved path, for reopening the Save dialog where the
 * project already lives rather than always back at the default folder. */
static void dir_of(const char *path, char *out, size_t out_size)
{
    snprintf(out, out_size, "%s", path);
    char *slash = strrchr(out, '/');
#if defined(_WIN32)
    char *bslash = strrchr(out, '\\');
    if (bslash > slash) slash = bslash;
#endif
    if (slash) *slash = '\0';
    else       snprintf(out, out_size, "%s", paths_projects_dir());
}

void app_save_project_as_dialog(AppState *app)
{
    char dir[1024];
    if (app->scene.path[0]) dir_of(app->scene.path, dir, sizeof(dir));
    else                    snprintf(dir, sizeof(dir), "%s", paths_projects_dir());

    file_dialog_open(&app->file_dialog, FILE_DIALOG_SAVE, "Save Project As",
                     dir, app->scene.name, ".json");
    app->file_dialog_action = FILE_ACTION_SAVE_PROJECT;
}

static void save_to(AppState *app, const char *path)
{
    PartInstance broken;
    int ri = mend_begin(app, &broken);
    bool ok = project_save(app, path);
    mend_end(app, ri, &broken);

    if (!ok) {
        /* Whatever was waiting on this save must not go ahead without it. */
        app->discard_action = DISCARD_NONE;
        app_show_error(app, "Save Failed", "Could not write %s. Nothing was saved. Check that the "
                       "folder exists, that you can write to it and that the disk is not full.", path);
        return;
    }
    if (path != app->scene.path)
        snprintf(app->scene.path, sizeof(app->scene.path), "%s", path);
    app_mark_saved(app);
    app_status(app, "Saved %s", app->scene.path);
    discard_perform(app);
}

void app_save_project(AppState *app)
{
    if (!app->scene.path[0]) { app_save_project_as_dialog(app); return; }
    save_to(app, app->scene.path);
}

void app_export_scad_dialog(AppState *app)
{
    file_dialog_open(&app->file_dialog, FILE_DIALOG_SAVE, "Export OpenSCAD",
                     paths_projects_dir(), app->scene.name, ".scad");
    app->file_dialog_action = FILE_ACTION_EXPORT_SCAD;
}

void app_export_stl_dialog(AppState *app)
{
    file_dialog_open(&app->file_dialog, FILE_DIALOG_SAVE, "Export STL",
                     paths_projects_dir(), app->scene.name, ".stl");
    app->file_dialog_action = FILE_ACTION_EXPORT_STL;
}

void app_export_csv_dialog(AppState *app)
{
    file_dialog_open(&app->file_dialog, FILE_DIALOG_SAVE, "Export CSV",
                     paths_projects_dir(), app->scene.name, ".csv");
    app->file_dialog_action = FILE_ACTION_EXPORT_CSV;
}

void app_handle_file_dialog_result(AppState *app, const char *path)
{
    PendingFileAction action = app->file_dialog_action;
    app->file_dialog_action = FILE_ACTION_NONE;

    switch (action) {
    case FILE_ACTION_OPEN_PROJECT:
        if (project_load(app, path)) {
            undo_reset(&app->undo, &app->scene);
            app_sim_reset(app);
            engine_build(&app->scene, &app->engine);
            app_frame_selection(app);
            app_status(app, "Opened %s", app->scene.name);
        } else {
            app_show_error(app, "Could Not Open", "%s is not a project this version of enginr can read. "
                           "The project you had open has not been touched.", path);
        }
        break;

    case FILE_ACTION_SAVE_PROJECT:
        save_to(app, path);
        break;

    case FILE_ACTION_EXPORT_SCAD:
        if (scad_generate(&app->scene, path)) app_status(app, "Wrote %s", path);
        else                                  app_status(app, "Could not write %s", path);
        break;

    case FILE_ACTION_EXPORT_STL: {
        char scad_path[1024];
        snprintf(scad_path, sizeof(scad_path), "%s", path);
        size_t l = strlen(scad_path);
        if (l > 4 && strcmp(scad_path + l - 4, ".stl") == 0) scad_path[l - 4] = '\0';
        /* Not plain .scad: that could be one the user exported and edited. */
        strncat(scad_path, "_stl.scad", sizeof(scad_path) - strlen(scad_path) - 1);

        char err[512];
        ExportResult er = stl_export(&app->scene, scad_path, path, err, sizeof(err));
        if (er == EXPORT_OK) app_status(app, "Wrote %s", path);
        else                 app_show_error(app, "STL Export Failed", "%s", err);
        break;
    }

    case FILE_ACTION_EXPORT_CSV:
        if (csv_export_cycle(app, path)) app_status(app, "Wrote %s", path);
        else app_status(app, "Could not export CSV -- is there a complete cylinder to solve?");
        break;

    case FILE_ACTION_NONE:
    default:
        break;
    }
}

void app_generate_case(AppState *app, float clearance_mm)
{
    CaseSpec spec;
    if (!case_gen_compute(&app->scene, &app->engine, clearance_mm, &spec)) {
        app_status(app, "Nothing to wrap a case around -- build a crank and at least one cylinder first");
        return;
    }
    case_gen_apply(&app->scene, &spec);
    app_commit(app, "Generate engine case");
    app_status(app, "Generated a %.0f x %.0f x %.0f mm case", spec.length_mm, spec.width_mm, spec.height_mm);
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

/* A snapshot is the whole scene, including where it was saved at the time.
 * Which file is open is not an edit, so it survives going back and forth. */
static void step_history(AppState *app, bool (*step)(UndoStack *, Scene *))
{
    char path[sizeof(app->scene.path)];
    memcpy(path, app->scene.path, sizeof(path));

    app_clear_failure(app);
    step(&app->undo, &app->scene);

    memcpy(app->scene.path, path, sizeof(path));
    app->scene.dirty = true;
}

void app_undo(AppState *app)
{
    if (!undo_can_undo(&app->undo)) { app_status(app, "Nothing to undo"); return; }
    step_history(app, undo_undo);
    app_status(app, "Undo");
}

void app_redo(AppState *app)
{
    if (!undo_can_redo(&app->undo)) { app_status(app, "Nothing to redo"); return; }
    step_history(app, undo_redo);
    app_status(app, "Redo");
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

/* Turns the pedal, the idle valve and the key into the engine to solve. */
static void set_live_controls(AppState *app)
{
    EngineSpec *live = &app->live;

    /* The answer hardly changes over 2% of speed or 1% of throttle, and
     * rounding to that lets the solver reuse recent work. */
    double rpm = clampd(app->rpm, 300.0, 30000.0);
    rpm = exp(floor(log(rpm) / 0.02 + 0.5) * 0.02);
    live->cyc.rpm = rpm;

    double idle = app->idle.output, pedal = clampd(app->pedal, 0.0, 1.0);
    if (live->cyc.ignition == IGN_SPARK) {
        /* The part's own opening is as far as the pedal can push it. */
        double shut = 8.0 * idle, full = live->air.throttle_open_deg;
        double deg = shut + pedal * (full - shut);
        live->air.throttle_open_deg = floor(clampd(deg, 0.0, full) * 4.0 + 0.5) / 4.0;
    } else {
        /* A diesel breathes freely and meters its fuel instead. */
        double fuel = 0.35 * idle;
        fuel = floor((fuel + pedal * (1.0 - fuel)) * 100.0 + 0.5) / 100.0;
        live->cyc.lambda /= clampd(fuel, 0.02, 1.0);
    }

    if (!app->ignition_on) { live->motored += live->firing; live->firing = 0; }
    /* Strokes that miss their spark need to know what no spark looks like. */
    live->want_dead = live->firing > 0 &&
                      (app->rpm < 700.0f || (app->limiter_on && app->rpm > 0.93f * app->limiter_rpm));
}

void app_update_combustion(AppState *app)
{
    const EngineModel *em = &app->engine;

    if (!em->has_crank || em->piston_count == 0) {
        app->combustion_ready = false;
        return;
    }

    atmosphere_compute(&app->atmo, &app->atmo_now);

    fitment_read(&app->scene, &app->engine, (int)app->ignition_mode, &app->fitment);

    CycleInputs *ci = &app->fitment.spec.cyc;
    ci->fuel      = app->fuel_index;
    ci->ignition  = app->ignition_mode;
    ci->lambda    = (double)app->lambda;
    ci->ve        = 0.85;           /* only used when there is no airway to measure */
    ci->spark_advance_deg = (double)app->spark_advance_deg;

    ci->p_intake_kpa    = app->atmo_now.pressure_kpa;
    ci->t_intake_k      = app->atmo_now.temperature_k;
    ci->p_exhaust_kpa   = app->atmo_now.pressure_kpa;
    ci->oxygen_fraction = app->atmo_now.oxygen_fraction;

    /* Chamber wall temperature really is the block's own temperature: a
     * hot, sun-baked, poorly-cooled engine loses less heat from the charge
     * to its walls each cycle, which is exactly the mechanism behind heat
     * making an engine more knock-prone. Uses last frame's block
     * temperature -- block temperature moves over seconds, combustion
     * recalculates every frame, so the one-frame lag is invisible. */
    ci->t_wall_k = app->block_temp_c + 273.15;

    /* The cycle model divides by rpm in several places (burn duration,
     * ignition delay); a stationary engine still has to resolve to some
     * cycle, so treat anything below cranking speed as cranking speed. */
    ci->rpm = (app->rpm > 200.0f) ? (double)app->rpm : 200.0;

    app->friction_multiplier = thermal_friction_multiplier(app->block_temp_c);
    app->live = app->fitment.spec;
    if (app->speed_mode == SPEED_FREE) set_live_controls(app);
    engine_solve(&app->live, app->live.cyc.rpm, app->friction_multiplier, &app->solve_cache, &app->solution);

    app->cycle    = *solution_main_cycle(&app->live, &app->solution);
    app->perf     = app->solution.perf;
    app->cycle_in = *ci;
    app->cycle_in.ve     = app->solution.ve;
    app->cycle_in.lambda = app->solution.lambda;

    if (app->fitment.firing > 0 && app->live.firing == 0) {
        snprintf(app->cycle.note, sizeof(app->cycle.note), "The ignition is off.");
    } else if (app->fitment.firing == 0) {
        Need need = fitment_first_missing(&app->fitment, &app->engine);
        fitment_describe(&app->fitment, &app->engine, need, app->cycle.note, sizeof(app->cycle.note));
    }
    app->combustion_ready = true;
}

const CycleResult *app_cylinder_cycle(const AppState *app, int c)
{
    const EngineSolution *sol = &app->solution;
    if (c < 0 || c >= ENGINE_MAX_CYL || !app->fitment.sealed[c]) return &sol->open;
    bool lit = app->live.firing > 0 && app->fitment.missing[c] == 0 && !sol->weak_spark;
    /* Without a dead trace to show, near enough is the lit one. */
    if (app->speed_mode == SPEED_FREE && !app->drive.lit[c] && sol->dead.trapped_mass_g > 0.0) lit = false;
    return lit ? &sol->fire : &sol->dead;
}

void app_update_thermal(AppState *app, float dt_s)
{
    if (dt_s > 0.25f) dt_s = 0.25f;      /* never let a stall fake a jump */

    /* Heat the cycle model actually computed handing to the walls, plus
     * friction heat that never became useful work -- both real numbers
     * from this frame's combustion solve, not a separate guess. */
    double heat_in_watts = 0.0;
    if (app->sim_state == SIM_RUNNING && app->combustion_ready) {
        double wall_watts = app->perf.wall_heat_kw * 1000.0;
        double friction_watts = (app->perf.indicated_power_kw - app->perf.brake_power_kw) * 1000.0;
        if (friction_watts < 0.0) friction_watts = 0.0;
        heat_in_watts = wall_watts + friction_watts;
        /* The cycle is never solved below cranking speed, but a crank that is
         * barely turning makes barely any heat. */
        heat_in_watts *= clampd(app->rpm / app->live.cyc.rpm, 0.0, 1.0);
    }

    /* A real radiator, if one is fitted, sets how much surface area is
     * actually rejecting heat -- the same "size it and see" relationship
     * the part's own description promises. More rows work the same
     * frontal area harder. */
    double radiator_area_m2 = 0.0;
    int rad_def = part_def_index("radiator");
    for (int i = 0; i < app->scene.count; i++) {
        if (app->scene.parts[i].def != rad_def) continue;
        double w_mm = part_inst_param_by_key(&app->scene.parts[i], "width", 420.0f);
        double h_mm = part_inst_param_by_key(&app->scene.parts[i], "height", 340.0f);
        double rows = part_inst_param_by_key(&app->scene.parts[i], "rows", 2.0f);
        double area = (w_mm * 0.001) * (h_mm * 0.001);
        radiator_area_m2 += area * (1.0 + 0.15 * (rows - 1.0));
    }

    /* The engine's own metal is what is actually heating and cooling;
     * ~500 J/(kg K) is a reasonable blend of the aluminium and iron/steel
     * most of these parts are made from. */
    double total_mass_kg = 0.0;
    for (int i = 0; i < app->scene.count; i++) total_mass_kg += part_inst_mass(&app->scene.parts[i]);
    double thermal_mass = (total_mass_kg > 0.5 ? total_mass_kg : 8.0) * 500.0;

    ThermalInputs ti = { 0 };
    ti.ambient_temp_c        = app->atmo.temperature_c;
    ti.weather               = app->weather;
    ti.heat_in_watts         = heat_in_watts;
    ti.thermal_mass_j_per_c  = thermal_mass;
    ti.radiator_area_m2      = radiator_area_m2;
    ti.dt_s                  = (double)dt_s;

    thermal_step(&app->block_temp_c, &ti, &app->thermal_now);

    if (app->block_temp_c >= THERMAL_SEIZE_C && app->sim_state == SIM_RUNNING && !app->seized) {
        app->seized = true;
        app_sim_pause(app);
        app_status(app, "Seized: the block reached %.0f C and the pistons stuck in their bores",
                   app->block_temp_c);
    }

    /* Sample a handful of times a second into the rolling history buffer. */
    app->thermal_history_accum += (double)dt_s;
    if (app->thermal_history_accum >= 0.25) {
        app->thermal_history_accum = 0.0;
        app->thermal_history[app->thermal_history_pos] = (float)app->block_temp_c;
        app->thermal_history_pos = (app->thermal_history_pos + 1) % THERMAL_HISTORY_LEN;
        if (app->thermal_history_count < THERMAL_HISTORY_LEN) app->thermal_history_count++;
    }

    /* Water ingestion: an exposed, unconnected intake opening facing up
     * into real rain slowly floods the cylinder. Give the user a handful
     * of seconds of hard rain to notice and react before it actually
     * hydrolocks, rather than an instant, surprise failure. */
    bool exposed = (app->weather.rain_intensity > 0.15f) &&
                   scene_intake_exposed_to_rain(&app->scene);
    if (app->sim_state == SIM_RUNNING && exposed && !app->hydrolocked) {
        app->water_ingested += (double)app->weather.rain_intensity * (double)dt_s * 0.15;
        if (app->water_ingested >= 1.0) {
            app->water_ingested = 1.0;
            app->hydrolocked = true;
            app_sim_pause(app);
            app_status(app, "Hydrolocked: rain got into an exposed intake and stalled the engine");
        }
    } else if (!exposed) {
        app->water_ingested -= (double)dt_s * 0.05;
        if (app->water_ingested < 0.0) app->water_ingested = 0.0;
    }
}

/* --------------------------------------------------------------- analysis */

void app_update_analysis(AppState *app)
{
    balance_compute(&app->engine, (double)app->rpm, &app->balance);
    validity_check(&app->scene, &app->engine, (double)app->rpm, (int)app->ignition_mode, &app->validity);
}

/* ------------------------------------------------------------------ loads */

/* A simplified estimate of the rod/piston assembly's velocity at the
 * instant of failure: the crank pin's own tangential speed (omega * throw
 * radius), directed tangent to its circular path about the crank axis at
 * the current angle. This is not a rigid-body dynamics solve -- there is
 * no such solver in this renderer -- just enough real motion (the actual
 * speed the pin was moving at) to throw the broken assembly outward and
 * let gravity arc it back down convincingly. */
static Vector3 estimate_pin_velocity(const CylinderModel *cy, double crank_angle, double rpm)
{
    double omega = rpm * 2.0 * ENGINR_PI / 60.0;              /* rad/s   */
    double r_cm  = cy->kin.stroke_mm * 0.5 * MM_TO_WORLD;     /* throw radius, world units */
    double theta = (crank_angle + cy->kin.phase_deg) * (ENGINR_PI / 180.0);

    double speed = omega * r_cm;
    /* Tangent to the crank pin's circle in the Y-Z plane (the plane the
     * crank rotates in, since the crank's own axis is world X). */
    Vector3 v = { 0.0f, (float)(-speed * sin(theta)), (float)(speed * cos(theta)) };
    /* A bit of outward, upward bias so the failure reads as something
     * bursting free rather than merely sliding along the same circle. */
    v.y += (float)(speed * 0.6);
    return v;
}

static void trigger_failure(AppState *app, int cylinder)
{
    const CylinderModel *cy = &app->engine.cyl[cylinder];
    if (cy->rod_index < 0) return;

    app->failed          = true;
    app->fail_cylinder    = cylinder;
    app->fail_rod_uid     = app->scene.parts[cy->rod_index].uid;
    app->fail_sim_time    = app->sim_time;

    /* Sever the rod from the crank -- the piston stays linked to the rod,
     * so it rides along for the same reason it always followed the rod's
     * position, just now the rod itself is free rather than jointed. The
     * joint is snapshotted first so a reset can restore it exactly rather
     * than guessing which journal a since-flown-away rod used to sit on. */
    bool was_dirty = app->scene.dirty;
    app->fail_saved_link = app->scene.parts[cy->rod_index].link;
    app->fail_saved_rot  = app->scene.parts[cy->rod_index].rot;
    scene_unlink(&app->scene, cy->rod_index);
    app->scene.dirty = was_dirty;       /* breaking is not an edit */

    Vector3 v = estimate_pin_velocity(cy, app->crank_angle, (double)app->rpm);
    app->fail_rod_vel    = v;
    app->fail_rod_angvel    = (Vector3){ 420.0f, 260.0f, 180.0f };

    app_sim_pause(app);
    app_status(app, "Rod let go on cylinder %d: stress exceeded the material's yield", cylinder + 1);
}

/* Simple ballistic flight for whatever just broke free: straight-line
 * velocity plus gravity, and a fixed tumble -- exactly the same spirit as
 * the failure velocity estimate above, not a physics engine. */
static void advance_failed_part(Scene *s, int index, Vector3 *vel, Vector3 ang_vel, float dt)
{
    if (index < 0 || index >= s->count) return;
    vel->y -= 9.81f * MM_TO_WORLD * 1000.0f * dt;   /* g, converted to world units/s^2 */
    s->parts[index].pos.x += vel->x * dt;
    s->parts[index].pos.y += vel->y * dt;
    s->parts[index].pos.z += vel->z * dt;
    s->parts[index].rot.x += ang_vel.x * dt;
    s->parts[index].rot.y += ang_vel.y * dt;
    s->parts[index].rot.z += ang_vel.z * dt;
}

void app_advance_failure(AppState *app, float dt_s)
{
    if (!app->failed) return;
    if (dt_s > 0.05f) dt_s = 0.05f;
    advance_failed_part(&app->scene, scene_index_of_uid(&app->scene, app->fail_rod_uid),
                        &app->fail_rod_vel, app->fail_rod_angvel, dt_s);
    scene_resolve_links(&app->scene);   /* pulls the still-linked piston along with the rod's new position */
}

/* --------------------------------------------------------------- overlays */

/* A physically motivated, if simplified, per-part temperature estimate for
 * the heat map: everything is thermally coupled to either the block/
 * coolant loop, the incoming air, or the outgoing exhaust gas, and this
 * just picks the right one (and how close to it) for each part id rather
 * than painting the whole engine one flat colour. */
static float estimate_part_temp_c(const AppState *app, const PartInstance *p)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return (float)app->block_temp_c;

    double block   = app->block_temp_c;
    double intake  = app->atmo.temperature_c;
    /* A little past exhaust valve opening, well into the hot blow-down gas
     * rather than the cooler tail of the exhaust stroke. */
    double exhaust = app->combustion_ready ? (app->cycle.t[150] - 273.15) : (block + 250.0);
    if (exhaust < block) exhaust = block + 250.0;   /* combustion not solved yet: a sane placeholder */

    if (strcmp(d->id, "exhaust_header") == 0) return (float)(intake + (exhaust - intake) * 0.92);
    if (strcmp(d->id, "exhaust_pipe") == 0)   return (float)(intake + (exhaust - intake) * 0.55);
    if (strcmp(d->id, "muffler") == 0)        return (float)(intake + (exhaust - intake) * 0.30);
    if (strcmp(d->id, "exhaust_valve") == 0)  return (float)(intake + (exhaust - intake) * 0.60);
    if (strcmp(d->id, "spark_plug") == 0)     return (float)(block + 70.0);
    if (strcmp(d->id, "piston") == 0)         return (float)(block + 35.0);
    if (strcmp(d->id, "cylinder_head") == 0 || strcmp(d->id, "cylinder_liner") == 0 ||
        strcmp(d->id, "head_gasket") == 0)    return (float)(block + 12.0);

    if (strstr(d->id, "intake") || strcmp(d->id, "throttle_body") == 0 ||
        strcmp(d->id, "air_filter") == 0 || strcmp(d->id, "carburettor") == 0)
        return (float)intake;

    if (d->category == CAT_FUEL) return (float)intake;

    /* Everything else -- block, rotating assembly, cooling system, the rest
     * of the valvetrain, output components -- is thermally coupled to the
     * block/coolant loop, which is exactly what the thermal model tracks. */
    return (float)block;
}

void app_update_overlay_colors(AppState *app)
{
    for (int i = 0; i < app->scene.count; i++)
        app->part_temp_c[i] = estimate_part_temp_c(app, &app->scene.parts[i]);
}

/* Everything about one cylinder's rod that does not change with crank angle. */
typedef struct RodSpec {
    double cross_mm2, yield_mpa, moving_kg;
} RodSpec;

static double rod_stress_at(const AppState *app, int c, const RodSpec *rod, double crank_angle)
{
    const CylinderModel *cy = &app->engine.cyl[c];
    double theta = fmod(crank_angle - cy->firing_deg, 720.0);
    if (theta < 0.0) theta += 720.0;

    SliderState st;
    kin_solve(&cy->kin, crank_angle, (double)app->rpm, &st);

    RodLoadResult rl;
    loads_rod_instant(app_cylinder_cycle(app, c)->p[clampi((int)(theta + 0.5), 0, 720)], app->atmo_now.pressure_kpa,
                      app->engine.bore_mm, rod->moving_kg, st.accel_ms2, st.tilt_deg,
                      rod->cross_mm2, rod->yield_mpa, &rl);
    return rl.stress_fraction;
}

void app_update_loads(AppState *app)
{
    memset(app->rod_stress_fraction, 0, sizeof(app->rod_stress_fraction));
    memset(app->part_stress, 0, sizeof(app->part_stress));
    if (!app->combustion_ready) return;

    const EngineModel *em = &app->engine;
    double crank_worst = 0.0;

    /* At 6000 rpm the crank turns 600 degrees between two frames. A rod does
     * not get to skip the angles nobody drew, so check all of them, but
     * never more than the one full cycle there is. */
    const double step = 2.0;
    double swept = clampd(app->swept_deg, 0.0, 720.0);
    double   break_after = 1e30;
    int      break_cyl   = -1;

    for (int c = 0; c < em->throw_count; c++) {
        const CylinderModel *cy = &em->cyl[c];
        int ri = cy->rod_index, pi = cy->piston_index;
        if (ri < 0 || pi < 0 || ri >= app->scene.count || pi >= app->scene.count) continue;
        if (app->failed && c == app->fail_cylinder) continue;   /* already gone */

        const PartInstance *rod = &app->scene.parts[ri];
        RodSpec spec = {
            .cross_mm2 = loads_rod_cross_section_mm2(part_inst_param_by_key(rod, "beam_w", 22.0f),
                                                     part_inst_param_by_key(rod, "beam_t", 13.0f)),
            .yield_mpa = material_info(part_inst_def(rod)->material)->yield_mpa,
            .moving_kg = cy->recip_mass_kg,
        };

        double now = rod_stress_at(app, c, &spec, app->crank_angle);
        app->rod_stress_fraction[c] = now;
        app->part_stress[ri] = (float)now;
        app->part_stress[pi] = (float)now;
        if (now > crank_worst) crank_worst = now;

        if (app->failed || app->sim_state != SIM_RUNNING) continue;
        for (double a = 0.0; a <= swept && a < break_after; a += step) {
            if (rod_stress_at(app, c, &spec, app->crank_angle - swept + a) > 1.0) {
                break_after = a;
                break_cyl   = c;
            }
        }
        if (now > 1.0 && swept < break_after) { break_after = swept; break_cyl = c; }
    }

    if (break_cyl >= 0) {
        /* Stop the crank where it was when the rod went. */
        app->crank_angle = fmod(app->crank_angle - swept + break_after + 720.0, 720.0);
        trigger_failure(app, break_cyl);
    }

    /* A valve that no longer follows its cam is still hanging open when the
     * piston comes back up. A moment of that is survivable. */
    if (app->sim_state == SIM_RUNNING && app->speed_mode == SPEED_FREE && !app->failed) {
        double secs = app->rpm > 1.0f ? swept / (6.0 * app->rpm) : 0.0;
        app->valve_damage += app->solution.float_loss * 2.5 * secs;
        if (app->valve_damage >= 1.0) {
            app->valve_dropped = true;
            app_sim_pause(app);
            app_status(app, "Blown up: the valves floated at %.0f rpm and a piston hit one", app->rpm);
        }
    }

    /* The crankshaft is one rigid part serving every throw, so colour it by
     * whichever cylinder is loading it hardest right now. */
    if (em->crank_index >= 0 && em->crank_index < SCENE_MAX_PARTS)
        app->part_stress[em->crank_index] = (float)crank_worst;
}

void app_run_dyno_sweep(AppState *app, float rpm_min, float rpm_max)
{
    app->dyno_rpm_min = rpm_min;
    app->dyno_rpm_max = rpm_max;
    dyno_sweep(&app->fitment.spec, app->friction_multiplier, (double)rpm_min, (double)rpm_max, &app->dyno);
    app->dyno_ready = true;
    app_status(app, "Dyno sweep complete: %.0f Nm peak, %.1f kW peak",
              app->dyno.points[app->dyno.peak_torque_idx].torque_nm,
              app->dyno.points[app->dyno.peak_power_idx].power_kw);
}

void app_clear_failure(AppState *app)
{
    if (!app->failed) return;

    /* Repair: put the joint back exactly as it was and pull the rod (and
     * the piston still riding on it) back onto the crank. */
    int ri = mendable_rod(app);
    if (ri >= 0) {
        app->scene.parts[ri].link = app->fail_saved_link;
        app->scene.parts[ri].rot  = app->fail_saved_rot;
        scene_resolve_links(&app->scene);
    }

    app->failed = false;
    app->fail_cylinder = -1;
    app->fail_rod_uid = 0;
    app->fail_rod_vel = (Vector3){ 0, 0, 0 };
    memset(app->rod_stress_fraction, 0, sizeof(app->rod_stress_fraction));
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
        if (pi < 0 || pi >= app->scene.count || !em->cyl[c].fires) continue;
        if (app->speed_mode == SPEED_FREE && !app->drive.lit[c]) continue;

        double theta_c = app->crank_angle - em->cyl[c].firing_deg;
        while (theta_c < 0.0)    theta_c += 720.0;
        while (theta_c >= 720.0) theta_c -= 720.0;

        double xb = cy->xb[clampi((int)(theta_c + 0.5), 0, 720)];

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

void app_show_error(AppState *app, const char *title, const char *fmt, ...)
{
    snprintf(app->error_title, sizeof(app->error_title), "%s", title);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(app->error_message, sizeof(app->error_message), fmt, ap);
    va_end(ap);
    app->show_error_modal = true;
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
    if (!mod && IsKeyPressed(KEY_I)) { if (app->run == ENGINE_OFF) app_engine_start(app); else app_engine_stop(app); }
    if (mod && IsKeyPressed(KEY_Q)) app_request_discard(app, DISCARD_QUIT, 0);
    if (mod && IsKeyPressed(KEY_N)) app_request_discard(app, DISCARD_NEW, 0);
    if (mod && IsKeyPressed(KEY_O)) app_request_discard(app, DISCARD_OPEN, 0);
    if (mod && IsKeyPressed(KEY_S)) { if (shift) app_save_project_as_dialog(app); else app_save_project(app); }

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

/* ------------------------------------------------------- joint dragging */

/* True when this snap is the very joint `part_index` is being pulled off
 * -- the one that has to be ignored, or the part can never leave. */
static bool snap_is_the_old_joint(const AppState *app, int part_index, const SnapResult *sr)
{
    const PartLink *saved = &app->drag_link_saved[part_index];
    if (saved->parent_uid == 0) return false;
    if (sr->target_part < 0 || sr->target_part >= app->scene.count) return false;
    return app->scene.parts[sr->target_part].uid == saved->parent_uid &&
           sr->target_def  == saved->parent_mount_def &&
           sr->target_copy == saved->parent_mount_copy;
}

/* Is the part this joint hangs off also being dragged? If so the joint is
 * internal to the selection: both ends move together, so it holds. */
static bool parent_is_in_selection(const Scene *s, int child_index)
{
    unsigned parent = s->parts[child_index].link.parent_uid;
    if (parent == 0) return false;
    int pi = scene_index_of_uid(s, parent);
    return pi >= 0 && s->selected[pi];
}

void app_drag_joint_update(AppState *app, DragPhase phase)
{
    Scene *s = &app->scene;

    if (phase == DRAG_END) {
        /* Released short of the breakaway and still holding nothing: the
         * joints win and everything goes back exactly where it was, rather
         * than an assembly quietly coming apart on a stray nudge. */
        if (!app->drag_broke_free) {
            bool restored = false;
            for (int i = 0; i < s->count; i++) {
                if (app->drag_link_saved[i].parent_uid == 0) continue;
                if (s->parts[i].link.parent_uid != 0) continue;   /* it found a new home */
                s->parts[i].link = app->drag_link_saved[i];
                restored = true;
            }
            if (restored) scene_resolve_links(s);
        }
        app->drag_link_active = false;
        app->drag_broke_free  = false;
        app->drag_snapped     = false;
        memset(app->drag_link_saved, 0, sizeof(app->drag_link_saved));
        return;
    }

    if (phase == DRAG_BEGIN) {
        memset(app->drag_link_saved, 0, sizeof(app->drag_link_saved));
        app->drag_link_active    = true;
        app->drag_snapped        = false;
        app->drag_link_start_pos = scene_selection_centre(s);

        int held = 0;
        for (int i = 0; i < s->count; i++) {
            if (!s->selected[i]) continue;
            if (s->parts[i].link.parent_uid == 0) continue;
            if (parent_is_in_selection(s, i)) continue;
            app->drag_link_saved[i] = s->parts[i].link;
            held++;
        }
        /* Nothing bolted to anything outside the selection means there is
         * nothing to break out of: snap freely from the first frame, the
         * way a loose part always has. */
        app->drag_broke_free = (held == 0);
    }

    /* The handles add each frame's mouse movement to wherever the part is
     * now. Take back last frame's snap first, so that movement adds up from
     * where the pointer is holding the part. Starting from the mount every
     * frame, a slow drag would never build up enough to leave it. */
    if (app->drag_snapped && s->active >= 0) {
        s->parts[s->active].pos = Vector3Subtract(s->parts[s->active].pos, app->drag_snap_offset);
        scene_unlink(s, s->active);
        app->drag_snapped = false;
    }

    if (!app->drag_broke_free &&
        Vector3Distance(scene_selection_centre(s), app->drag_link_start_pos) > DETACH_BREAKAWAY)
        app->drag_broke_free = true;

    /* Every frame, hold open the joints that cross out of the selection,
     * so the per-frame scene_resolve_links() cannot haul the selection
     * back onto them mid-drag. */
    for (int i = 0; i < s->count; i++)
        if (app->drag_link_saved[i].parent_uid != 0) scene_unlink(s, i);

    /* Snapping onto something new is a single-part move: with a group
     * there is no one part whose mount should decide where the whole
     * selection lands. */
    if (scene_selection_count(s) != 1 || s->active < 0) return;

    int a = s->active;
    PartInstance *p = &s->parts[a];
    SnapResult sr = scene_find_snap(s, p, a, SNAP_RADIUS);
    if (sr.found && (app->drag_broke_free || !snap_is_the_old_joint(app, a, &sr))) {
        p->pos = Vector3Add(p->pos, sr.offset);
        scene_link(s, a, &sr);
        app->drag_snapped     = true;
        app->drag_snap_offset = sr.offset;
        app->snap = sr;
        app->snap_valid = true;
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
    bool sliding = app->gizmo.dragging && app->gizmo.mode == GIZMO_TRANSLATE &&
                   scene_selection_count(&app->scene) > 0;
    if (sliding)                     app_drag_joint_update(app, app->drag_link_active ? DRAG_MOVE : DRAG_BEGIN);
    else if (app->drag_link_active)  app_drag_joint_update(app, DRAG_END);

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

void app_tick(AppState *app, double dt)
{
    if (dt > 0.1) dt = 0.1;            /* never jump after a stall */

    app->swept_deg = 0.0;
    if (app->sim_state == SIM_RUNNING) {
        app->sim_time += dt;
        if (app->speed_mode == SPEED_FREE) {
            app->swept_deg = advance_free(app, dt);
        } else {
            app->swept_deg    = (double)app->rpm * 6.0 * dt;    /* n rpm is 6n degrees a second */
            app->crank_angle += app->swept_deg;
        }
    } else if (app->step_request) {
        app->crank_angle += app->step_degrees;
        if (app->rpm > 1e-6f) app->sim_time += app->step_degrees / ((double)app->rpm * 6.0);
        app->step_request = false;
    }
    app->crank_angle = fmod(app->crank_angle, 720.0);
    if (app->crank_angle < 0.0) app->crank_angle += 720.0;

    /* Work out what the user has built, then pose it. */
    engine_build(&app->scene, &app->engine);
    engine_apply_pose(&app->scene, &app->engine, app->crank_angle);
    app_update_combustion(app);
    app_update_thermal(app, (float)dt);
    app_update_analysis(app);
    app_update_loads(app);
    app_update_overlay_colors(app);
    app_update_flashes(app);
}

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

    app->rev_held = IsKeyDown(KEY_R) && !ui_wants_keyboard() &&
                    !(IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL) ||
                      IsKeyDown(KEY_LEFT_SUPER) || IsKeyDown(KEY_RIGHT_SUPER));

    /* 3. Move the simulation on. */
    app_tick(app, (double)GetFrameTime());

    /* The pipe only hears cylinders that lit, and hears them less when they
     * had little in them. */
    bool heard = app->sim_state == SIM_RUNNING && app->combustion_ready && app->solution.fire.ignited;
    app->exhaust.quiet = 0.0f;
    if (app->speed_mode == SPEED_FREE) {
        heard = heard && app->drive.since_fired_s < 0.4;
        app->exhaust.quiet = (float)clampd(1.0 - app->solution.ve, 0.0, 0.75);
    }
    exhaust_update(&app->exhaust, &app->engine, app->crank_angle, (double)app->rpm,
                   heard);

    /* A rod that has already let go keeps tumbling in free flight instead
     * of being posed by the crank -- engine_apply_pose() above still tries
     * to move it via its old joint, but that joint was cleared the instant
     * it failed, so scene_resolve_links() (called earlier this frame) no
     * longer touches it and this is the only thing still moving it. */
    app_advance_failure(app, GetFrameTime());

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
    in.weather        = app->weather;
    in.ambient_temp_c = (float)app->atmo.temperature_c;
    in.block_temp_c   = (float)app->block_temp_c;
    in.dt_s           = GetFrameTime();
    in.overlay_mode      = app->overlay_mode;
    in.part_temp_c       = app->part_temp_c;
    in.part_stress       = app->part_stress;
    in.cutaway_enabled   = app->cutaway_enabled;
    in.cutaway_position  = app->cutaway_position;
    in.explode_factor    = app->explode_factor;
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
