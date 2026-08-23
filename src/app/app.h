/* app.h -- the one struct every subsystem is handed.
 *
 * Rendering and UI read it; the simulation core deliberately does not -- it
 * only ever sees Scene and its own state, so it can run without a window. */
#ifndef ENGINR_APP_H
#define ENGINR_APP_H

#include "enginr.h"
#include "raylib.h"
#include "app/settings.h"
#include "app/undo.h"
#include "scene/scene.h"
#include "scene/viewcam.h"
#include "scene/gizmo.h"
#include "render/render.h"
#include "sim/engine.h"
#include "sim/cycle.h"
#include "sim/perf.h"
#include "sim/atmosphere.h"
#include "sim/thermal.h"

/* How close two mount points have to be, in scene units, before they lock
 * together. Roughly 2.5 cm, which is a comfortable grab at working zoom. */
#define SNAP_RADIUS 2.5f

/* A rolling minute of block temperature, sampled a few times a second. */
#define THERMAL_HISTORY_LEN 240

typedef enum SimState {
    SIM_STOPPED = 0,
    SIM_RUNNING,
    SIM_PAUSED
} SimState;

typedef struct AppState {
    AppSettings settings;

    Scene     scene;
    UndoStack undo;
    Gizmo     gizmo;
    ViewCam   cam;
    ViewMode  view_mode;
    Renderer  renderer;

    /* Simulation transport ------------------------------------------- */
    SimState sim_state;
    bool     step_request;
    double   sim_time;
    double   crank_angle;      /* degrees, 0 .. 720 over a four-stroke cycle */
    float    rpm;
    float    step_degrees;     /* how far one Step advances the crank */
    EngineModel engine;

    /* Combustion + operating point --------------------------------------
     * The thermodynamic cycle is solved for one representative cylinder
     * (the first with both a rod and a piston) and its indicated work is
     * multiplied out by the firing cylinder count -- exactly what a real
     * single-zone engine model does, since every cylinder runs the same
     * cycle. `combustion_ready` is false while there is nothing to solve
     * (no crank, or no complete cylinder), so the UI can say why instead
     * of showing stale numbers. */
    int    fuel_index;
    IgnitionMode ignition_mode;
    float  lambda;                  /* 1 = chemically correct mixture      */
    float  volumetric_efficiency;   /* 0..1.2, how well the cylinder fills */
    float  spark_advance_deg;       /* before firing TDC (or injection, for CI) */
    AtmosphereState  atmo;          /* full weather model arrives in M5; the
                                      * combustion cycle already needs real
                                      * intake conditions, so it consumes
                                      * this from day one instead of a fudge
                                      * factor. */
    AtmosphereResult atmo_now;

    CycleInputs  cycle_in;
    CycleResult  cycle;
    PerfResult   perf;
    bool         combustion_ready;

    /* Recomputed alongside the cycle each frame: a glowing burst per firing
     * cylinder, positioned at its piston and sized by how far into its own
     * burn it currently is. */
    CombustionFlash flashes[ENGINE_MAX_CYL];
    int             flash_count;

    /* Environment ---------------------------------------------------------
     * Weather feeds the thermal model, which feeds combustion (chamber wall
     * temperature) and friction (oil viscosity) right back -- this is the
     * loop that makes "drop the temperature 30 degrees" or "turn on rain"
     * actually change what the engine does, not just redraw a sky box. */
    WeatherState  weather;
    double        block_temp_c;      /* persists across frames, real time  */
    ThermalResult thermal_now;
    double        friction_multiplier;

    /* Water ingestion: grows while an exposed, unconnected intake opening
     * faces up into falling rain, and latches a stall once it tops out --
     * a real, if simple, failure state rather than only a warning. */
    double water_ingested;           /* 0 (dry) .. 1 (hydrolocked)          */
    bool   hydrolocked;

    /* So the Environment panel can show the curve actually bending when the
     * weather changes rather than just a single instantaneous number. */
    float  thermal_history[THERMAL_HISTORY_LEN];
    int    thermal_history_count;
    int    thermal_history_pos;
    double thermal_history_accum;

    /* Viewport (central dock node) in window pixels ------------------- */
    Rectangle viewport;
    bool      viewport_hovered;

    /* Dragging a part out of the library ------------------------------ */
    int          drag_def;      /* catalogue index, -1 when idle */
    PartInstance ghost;
    bool         ghost_active;
    SnapResult   snap;
    bool         snap_valid;

    /* UI ------------------------------------------------------------- */
    bool rebuild_layout;
    bool show_about;
    bool should_quit;
    char status_msg[256];
    double status_msg_time;
} AppState;

void app_init(AppState *app);
void app_shutdown(AppState *app);
void app_frame(AppState *app);

/* Transport actions, shared by the toolbar, the menu and the shortcuts. */
void app_sim_run(AppState *app);
void app_sim_pause(AppState *app);
void app_sim_step(AppState *app);
void app_sim_reset(AppState *app);

/* Editing, all of which register with undo. */
void app_new_project(AppState *app);
void app_load_preset(AppState *app, int preset_index);
void app_place_part(AppState *app, int def_index, Vector3 pos);
void app_delete_selection(AppState *app);
void app_duplicate_selection(AppState *app);
void app_undo(AppState *app);
void app_redo(AppState *app);
void app_commit(AppState *app, const char *label);

/* Solves the thermodynamic cycle for the current assembly, fuel and
 * operating point. Cheap enough to call once a frame. */
void app_update_combustion(AppState *app);

/* Positions and sizes this frame's combustion flashes from the cycle
 * result and where the pistons actually are right now. Call after
 * app_update_combustion() and engine_apply_pose(). */
void app_update_flashes(AppState *app);

/* Advances the block temperature by one real-time step from the heat the
 * cycle and friction models just computed, folds in the weather, and
 * checks for water ingestion. Call once a frame, after app_update_combustion
 * so this frame's heat input is available, and before the next frame reuses
 * block_temp_c as the cycle's wall temperature. */
void app_update_thermal(AppState *app, float dt_s);

void app_set_view_mode(AppState *app, ViewMode mode);
void app_frame_selection(AppState *app);
void app_status(AppState *app, const char *fmt, ...);

/* Mouse ray through the viewport, in world space. */
Ray  app_viewport_ray(const AppState *app, Vector2 mouse);

#endif
