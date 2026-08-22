/* app.h -- the one struct every subsystem is handed.
 *
 * Rendering and UI read it; the simulation core deliberately does not -- it
 * only ever sees Scene and its own state, so it can run without a window. */
#ifndef ENGINR_APP_H
#define ENGINR_APP_H

#include "enginr.h"
#include "raylib.h"
#include "app/settings.h"
#include "scene/scene.h"
#include "scene/viewcam.h"
#include "render/render.h"

typedef enum SimState {
    SIM_STOPPED = 0,
    SIM_RUNNING,
    SIM_PAUSED
} SimState;

typedef struct AppState {
    AppSettings settings;

    Scene    scene;
    ViewCam  cam;
    ViewMode view_mode;
    Renderer renderer;

    /* Simulation transport ------------------------------------------- */
    SimState sim_state;
    bool     step_request;      /* consumed by the sim, one frame long */
    double   sim_time;          /* seconds of simulated time            */
    float    rpm;

    /* Viewport (central dock node) in window pixels ------------------- */
    Rectangle viewport;
    bool      viewport_hovered;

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

void app_set_view_mode(AppState *app, ViewMode mode);
void app_status(AppState *app, const char *fmt, ...);

#endif
