#include "app/app.h"
#include "ui/ui.h"
#include "rlImGui.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

void app_init(AppState *app)
{
    scene_init(&app->scene);
    viewcam_init(&app->cam);
    renderer_init(&app->renderer);

    app->view_mode        = (app->settings.view_mode == 1) ? VIEW_2D : VIEW_3D;
    app->renderer.show_grid = app->settings.show_grid;
    app->renderer.show_axes = app->settings.show_axes;

    app->sim_state    = SIM_STOPPED;
    app->step_request = false;
    app->sim_time     = 0.0;
    app->rpm          = 1000.0f;

    app->viewport         = (Rectangle){ 0.0f, 0.0f, 16.0f, 16.0f };
    app->viewport_hovered = false;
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
}

/* ------------------------------------------------------------- transport */

void app_sim_run(AppState *app)   { app->sim_state = SIM_RUNNING; app_status(app, "Running"); }
void app_sim_pause(AppState *app) { if (app->sim_state == SIM_RUNNING) { app->sim_state = SIM_PAUSED; app_status(app, "Paused"); } }
void app_sim_step(AppState *app)  { app->step_request = true; if (app->sim_state == SIM_RUNNING) app->sim_state = SIM_PAUSED; }

void app_sim_reset(AppState *app)
{
    app->sim_state = SIM_STOPPED;
    app->sim_time  = 0.0;
    app->step_request = false;
    app_status(app, "Simulation reset");
}

void app_set_view_mode(AppState *app, ViewMode mode)
{
    if (app->view_mode == mode) return;
    viewcam_sync_zoom(&app->cam, app->view_mode, mode);
    app->view_mode = mode;
}

void app_status(AppState *app, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(app->status_msg, sizeof(app->status_msg), fmt, ap);
    va_end(ap);
    app->status_msg_time = GetTime();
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

    if (IsKeyPressed(KEY_SPACE)) {
        if (app->sim_state == SIM_RUNNING) app_sim_pause(app);
        else                               app_sim_run(app);
    }
    if (IsKeyPressed(KEY_PERIOD))                 app_sim_step(app);
    if (mod && IsKeyPressed(KEY_R))               app_sim_reset(app);
    if (mod && IsKeyPressed(KEY_Q))               app->should_quit = true;
    if (mod && IsKeyPressed(KEY_N)) { scene_clear(&app->scene); app_sim_reset(app); app_status(app, "New project"); }

    if (IsKeyPressed(KEY_TAB))  app_set_view_mode(app, app->view_mode == VIEW_3D ? VIEW_2D : VIEW_3D);
    if (IsKeyPressed(KEY_G))    app->renderer.show_grid = !app->renderer.show_grid;
    if (IsKeyPressed(KEY_F))    viewcam_frame(&app->cam, scene_bounds(&app->scene));
    if (IsKeyPressed(KEY_HOME)) viewcam_reset(&app->cam);
    if (IsKeyPressed(KEY_F1))   app->settings.panel_help = !app->settings.panel_help;
}

/* ----------------------------------------------------------------- frame */

void app_frame(AppState *app)
{
    /* 1. Build the UI first: it decides where the viewport actually is. */
    rlImGuiBegin();
    ui_draw(app);

    /* 2. Input that the UI did not swallow. */
    handle_shortcuts(app);
    viewcam_update(&app->cam, app->view_mode, app->viewport_hovered, app->viewport);

    /* 3. Advance simulated time. */
    if (app->sim_state == SIM_RUNNING) {
        app->sim_time += (double)GetFrameTime();
    } else if (app->step_request) {
        app->sim_time += 1.0 / 60.0;
        app->step_request = false;
    }

    /* 4. Render the scene offscreen at real device resolution so it stays
     *    sharp on a HiDPI display. */
    Vector2 dpi = GetWindowScaleDPI();
    if (dpi.x <= 0.0f) dpi.x = 1.0f;
    if (dpi.y <= 0.0f) dpi.y = 1.0f;
    renderer_resize(&app->renderer,
                    (int)(app->viewport.width  * dpi.x + 0.5f),
                    (int)(app->viewport.height * dpi.y + 0.5f));
    renderer_draw(&app->renderer, &app->scene, &app->cam, app->view_mode);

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
