/* Enginr -- design, simulate and stress-test internal combustion engines. */
#include "app/app.h"
#include "app/settings.h"
#include "ui/ui.h"
#include "parts/part_defs.h"
#include "app/selftest.h"
#include "ui/imgui_c.h"

#include "raylib.h"
#include "raymath.h"

#include <string.h>
#include <stdlib.h>

int main(int argc, char **argv)
{
    /* Offscreen capture, used for automated visual checks. */
    const char *shot_path = NULL;
    const char *place_list = NULL;
    int shot_frames = 20;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--shot") == 0 && i + 1 < argc)             shot_path   = argv[++i];
        else if (strcmp(argv[i], "--shot-frames") == 0 && i + 1 < argc) shot_frames = atoi(argv[++i]);
        else if (strcmp(argv[i], "--place") == 0 && i + 1 < argc)       place_list  = argv[++i];
    }

    part_defs_init();

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--selftest") == 0) return selftest_run();
    }

    AppSettings settings;
    settings_load(&settings);

    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_WINDOW_HIGHDPI);
    SetTraceLogLevel(LOG_WARNING);
    InitWindow(settings.window_w, settings.window_h, ENGINR_NAME);
    SetWindowMinSize(900, 600);

    /* A saved size from a bigger display (or a default that simply does not
     * fit) leaves the GL drawable smaller than the size raylib thinks it
     * has, which shears the whole UI. Clamp to the monitor before drawing. */
    {
        int mon = GetCurrentMonitor();
        int mw  = GetMonitorWidth(mon);
        int mh  = GetMonitorHeight(mon);
        if (mw > 400 && mh > 300) {
            int maxw = mw - 40;
            int maxh = mh - 100;
            int w = GetScreenWidth(), h = GetScreenHeight();
            int nw = (w > maxw) ? maxw : w;
            int nh = (h > maxh) ? maxh : h;
            if (nw != w || nh != h) {
                SetWindowSize(nw, nh);
                SetWindowPosition((mw - nw) / 2, (mh - nh) / 2 + 20);
            }
        }
        TraceLog(LOG_INFO, "monitor %d: %dx%d, window %dx%d", mon, mw, mh, GetScreenWidth(), GetScreenHeight());
    }
    SetExitKey(KEY_NULL);              /* Esc is a scene shortcut, not quit */
    SetTargetFPS(60);

    rlImGuiBeginInitImGui();
    ui_load_fonts();          /* Font Awesome merges into whatever is last */
    rlImGuiEndInitImGui();

    static AppState app;
    app.settings = settings;
    app.rebuild_layout = false;
    app_init(&app);
    ui_init(&app);

    /* --place drops a comma separated list of part ids into the workspace,
     * connecting each one to whatever compatible mount point is already
     * there. Handy for opening the app straight onto an assembly. */
    if (place_list) {
        char buf[512];
        snprintf(buf, sizeof(buf), "%s", place_list);
        for (char *tok = strtok(buf, ","); tok; tok = strtok(NULL, ",")) {
            int di = part_def_index(tok);
            if (di < 0) { TraceLog(LOG_WARNING, "unknown part id: %s", tok); continue; }
            PartInstance p;
            part_inst_init(&p, di);
            p.uid = 0;
            SnapResult sr = scene_find_snap(&app.scene, &p, -1, 1.0e6f);
            if (sr.found) p.pos = Vector3Add(p.pos, sr.offset);
            int idx = scene_add_instance(&app.scene, &p);
            if (idx >= 0) {
                if (sr.found) scene_link(&app.scene, idx, &sr);
                scene_select_only(&app.scene, idx);
            }
        }
        undo_reset(&app.undo, &app.scene);
        app_frame_selection(&app);
    }

    int frame = 0;
    while (!WindowShouldClose() && !app.should_quit) {
        app_frame(&app);
        if (shot_path && ++frame >= shot_frames) {
            /* raylib's TakeScreenshot() drops the directory part, so grab
             * the framebuffer and export it ourselves. */
            Image shot = LoadImageFromScreen();
            ExportImage(shot, shot_path);
            UnloadImage(shot);
            break;
        }
    }

    app_shutdown(&app);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
