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

/* How close two mount points have to be, in scene units, before they lock
 * together. Roughly 2.5 cm, which is a comfortable grab at working zoom. */
#define SNAP_RADIUS 2.5f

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

void app_set_view_mode(AppState *app, ViewMode mode);
void app_frame_selection(AppState *app);
void app_status(AppState *app, const char *fmt, ...);

/* Mouse ray through the viewport, in world space. */
Ray  app_viewport_ray(const AppState *app, Vector2 mouse);

#endif
