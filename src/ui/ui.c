#include "ui/ui.h"
#include "ui/imgui_c.h"
#include "ui/theme.h"
#include "app/app.h"
#include "app/paths.h"

#include <stdio.h>
#include <string.h>

/* A fixed id keeps the dock layout stable across runs. */
#define DOCKSPACE_ID  0x454E4752u   /* 'ENGR' */

#if defined(__APPLE__)
#  define MOD "Cmd"
#else
#  define MOD "Ctrl"
#endif

#define WIN_PART_LIBRARY  ICON_FA_CUBES "  Part Library"
#define WIN_INSPECTOR     ICON_FA_SLIDERS "  Inspector"
#define WIN_SIM_OUTPUT    ICON_FA_GAUGE_HIGH "  Simulation Output"
#define WIN_HELP          ICON_FA_CIRCLE_QUESTION "  Help"

static char g_ini_path[1200];
static char g_lib_filter[128];

/* ------------------------------------------------------------------ fonts */

void ui_load_fonts(void)
{
    static const char *candidates[] = {
#if defined(__APPLE__)
        "/System/Library/Fonts/Supplemental/Tahoma.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
        "/System/Library/Fonts/Supplemental/Verdana.ttf",
#elif defined(_WIN32)
        "C:\\Windows\\Fonts\\segoeui.ttf",
        "C:\\Windows\\Fonts\\tahoma.ttf",
#else
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
#endif
    };

    ImGuiIO *io = igGetIO_Nil();

    /* rlImGuiBeginInitImGui() already queued a 13 px ProggyClean as font 0.
     * Drop it so ours becomes the default and Font Awesome merges into it. */
    ImFontAtlas_Clear(io->Fonts);

    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        FILE *f = fopen(candidates[i], "rb");
        if (!f) continue;
        fclose(f);
        if (ImFontAtlas_AddFontFromFileTTF(io->Fonts, candidates[i], 15.0f, NULL, NULL)) return;
    }
    /* Nothing usable on this machine: ImGui's built-in font still works. */
    ImFontAtlas_AddFontDefault(io->Fonts, NULL);
}

/* ------------------------------------------------------------------ setup */

void ui_init(AppState *app)
{
    ImGuiIO *io = igGetIO_Nil();
    io->ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io->ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io->ConfigWindowsMoveFromTitleBarOnly = true;
    io->ConfigDockingWithShift = false;

    snprintf(g_ini_path, sizeof(g_ini_path), "%s", paths_config_file("layout.ini"));
    io->IniFilename = g_ini_path;

    /* No saved layout means this is a first run: build the default one. */
    FILE *probe = fopen(g_ini_path, "rb");
    if (probe) { fclose(probe); igLoadIniSettingsFromDisk(g_ini_path); }
    else       { app->rebuild_layout = true; }

    ui_theme_apply();
}

/* ----------------------------------------------------------------- layout */

static void build_default_layout(ImGuiID root, const ImGuiViewport *vp)
{
    igDockBuilderRemoveNode(root);
    igDockBuilderAddNode(root, ImGuiDockNodeFlags_DockSpace | ImGuiDockNodeFlags_PassthruCentralNode);
    igDockBuilderSetNodePos(root, vp->WorkPos);
    igDockBuilderSetNodeSize(root, vp->WorkSize);

    ImGuiID centre = root;
    ImGuiID left   = igDockBuilderSplitNode(centre, ImGuiDir_Left,  0.19f, NULL, &centre);
    ImGuiID right  = igDockBuilderSplitNode(centre, ImGuiDir_Right, 0.24f, NULL, &centre);
    ImGuiID bottom = igDockBuilderSplitNode(centre, ImGuiDir_Down,  0.30f, NULL, &centre);

    igDockBuilderDockWindow(WIN_PART_LIBRARY, left);
    igDockBuilderDockWindow(WIN_INSPECTOR,    right);
    igDockBuilderDockWindow(WIN_SIM_OUTPUT,   bottom);
    igDockBuilderFinish(root);
}

/* ---------------------------------------------------------------- menu bar */

static void draw_menu_bar(AppState *app)
{
    if (!igBeginMainMenuBar()) return;

    if (igBeginMenu("File", true)) {
        if (igMenuItem_Bool("New Project", MOD "+N", false, true)) {
            scene_clear(&app->scene);
            app_sim_reset(app);
            app_status(app, "New project");
        }
        igMenuItem_Bool("Open Project...", MOD "+O", false, false);
        igSeparator();
        igMenuItem_Bool("Save", MOD "+S", false, false);
        igMenuItem_Bool("Save As...", MOD "+Shift+S", false, false);
        igSeparator();
        igMenuItem_Bool("Export STL...", NULL, false, false);
        igMenuItem_Bool("Export CSV...", NULL, false, false);
        igSeparator();
        if (igMenuItem_Bool("Exit", MOD "+Q", false, true)) app->should_quit = true;
        igEndMenu();
    }

    if (igBeginMenu("Edit", true)) {
        igMenuItem_Bool("Undo", MOD "+Z", false, false);
        igMenuItem_Bool("Redo", MOD "+Shift+Z", false, false);
        igSeparator();
        igMenuItem_Bool("Duplicate", MOD "+D", false, false);
        igMenuItem_Bool("Delete", "Del", false, false);
        igSeparator();
        igMenuItem_Bool("Select All", MOD "+A", false, false);
        igMenuItem_Bool("Deselect All", "Esc", false, false);
        igEndMenu();
    }

    if (igBeginMenu("View", true)) {
        igMenuItem_BoolPtr(WIN_PART_LIBRARY, NULL, &app->settings.panel_part_library, true);
        igMenuItem_BoolPtr(WIN_INSPECTOR,    NULL, &app->settings.panel_inspector,    true);
        igMenuItem_BoolPtr(WIN_SIM_OUTPUT,   NULL, &app->settings.panel_sim_output,   true);
        igMenuItem_BoolPtr(WIN_HELP,         "F1", &app->settings.panel_help,         true);
        igSeparator();
        if (igMenuItem_Bool("3D View", "Tab", app->view_mode == VIEW_3D, true)) app_set_view_mode(app, VIEW_3D);
        if (igMenuItem_Bool("2D View (Top)", "Tab", app->view_mode == VIEW_2D, true)) app_set_view_mode(app, VIEW_2D);
        igSeparator();
        igMenuItem_BoolPtr("Show Grid", "G", &app->renderer.show_grid, true);
        igMenuItem_BoolPtr("Show Axes", NULL, &app->renderer.show_axes, true);
        igSeparator();
        if (igMenuItem_Bool("Frame All", "F", false, true)) viewcam_frame(&app->cam, scene_bounds(&app->scene));
        if (igMenuItem_Bool("Reset Camera", "Home", false, true)) viewcam_reset(&app->cam);
        igSeparator();
        if (igMenuItem_Bool("Reset Panel Layout", NULL, false, true)) app->rebuild_layout = true;
        igEndMenu();
    }

    if (igBeginMenu("Simulate", true)) {
        if (igMenuItem_Bool(ICON_FA_PLAY "  Run", "Space", app->sim_state == SIM_RUNNING, app->sim_state != SIM_RUNNING))
            app_sim_run(app);
        if (igMenuItem_Bool(ICON_FA_PAUSE "  Pause", "Space", app->sim_state == SIM_PAUSED, app->sim_state == SIM_RUNNING))
            app_sim_pause(app);
        if (igMenuItem_Bool(ICON_FA_FORWARD_STEP "  Step", ".", false, app->sim_state != SIM_RUNNING))
            app_sim_step(app);
        if (igMenuItem_Bool(ICON_FA_ARROW_ROTATE_LEFT "  Reset", MOD "+R", false, true))
            app_sim_reset(app);
        igSeparator();
        igMenuItem_Bool("Dyno Sweep...", NULL, false, false);
        igEndMenu();
    }

    if (igBeginMenu("Help", true)) {
        igMenuItem_BoolPtr("Help Panel", "F1", &app->settings.panel_help, true);
        igSeparator();
        if (igMenuItem_Bool("About " ENGINR_NAME, NULL, false, true)) app->show_about = true;
        igEndMenu();
    }

    igEndMainMenuBar();
}

/* ----------------------------------------------------------------- toolbar */

/* Flat toolbar button: no fill until you hover it, accent fill while the
 * thing it controls is switched on. */
static bool tool_button(const char *icon, const char *tip, bool enabled, bool active)
{
    bool clicked;
    igBeginDisabled(!enabled);
    igPushStyleColor_Vec4(ImGuiCol_Button, active ? ivrgb(THEME_ACCENT) : ivrgba(0xFFFFFF, 0.0f));
    igPushStyleColor_Vec4(ImGuiCol_ButtonHovered, active ? ivrgb(THEME_ACCENT_HOT) : ivrgba(0xFFFFFF, 0.10f));
    igPushStyleColor_Vec4(ImGuiCol_ButtonActive, ivrgb(THEME_ACCENT_HOT));
    clicked = igButton(icon, iv2(30.0f, 0.0f));
    igPopStyleColor(3);
    igEndDisabled();
    if (igIsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) igSetTooltip0(tip);
    return clicked;
}

static void draw_toolbar(AppState *app)
{
    ImGuiViewport *vp = igGetMainViewport();
    float h = igGetFrameHeight() + igGetStyle()->WindowPadding.y * 2.0f;

    ImGuiWindowFlags flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings;
    igPushStyleColor_Vec4(ImGuiCol_WindowBg, ivrgb(THEME_BG_TITLE));
    igPushStyleVar_Vec2(ImGuiStyleVar_WindowPadding, iv2(8.0f, 4.0f));

    if (igBeginViewportSideBar("##toolbar", vp, ImGuiDir_Up, h, flags)) {
        if (tool_button(ICON_FA_PLAY, "Run simulation (Space)",
                        app->sim_state != SIM_RUNNING, app->sim_state == SIM_RUNNING))
            app_sim_run(app);
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_PAUSE, "Pause simulation (Space)",
                        app->sim_state == SIM_RUNNING, app->sim_state == SIM_PAUSED))
            app_sim_pause(app);
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_FORWARD_STEP, "Advance one step (.)",
                        app->sim_state != SIM_RUNNING, false))
            app_sim_step(app);
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_ARROW_ROTATE_LEFT, "Reset simulation (" MOD "+R)", true, false))
            app_sim_reset(app);

        igSameLine(0.0f, 12.0f);
        igTextDisabled0("|");
        igSameLine(0.0f, 12.0f);

        if (tool_button(ICON_FA_BORDER_ALL, "Toggle grid (G)", true, app->renderer.show_grid))
            app->renderer.show_grid = !app->renderer.show_grid;
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_EXPAND, "Frame all (F)", true, false))
            viewcam_frame(&app->cam, scene_bounds(&app->scene));

        igSameLine(0.0f, 12.0f);
        igTextDisabled0("|");
        igSameLine(0.0f, 12.0f);
        igTextDisabled0(app->scene.name);
    }
    igEnd();
    igPopStyleVar(1);
    igPopStyleColor(1);
}

/* -------------------------------------------------------------- status bar */

static void draw_status_bar(AppState *app)
{
    ImGuiViewport *vp = igGetMainViewport();
    float h = igGetFrameHeight();

    igPushStyleColor_Vec4(ImGuiCol_WindowBg, ivrgb(THEME_BG_STATUS));
    igPushStyleColor_Vec4(ImGuiCol_Text, ivrgb(0xFFFFFF));
    igPushStyleVar_Vec2(ImGuiStyleVar_WindowPadding, iv2(10.0f, 2.0f));

    ImGuiWindowFlags flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings |
                             ImGuiWindowFlags_NoScrollWithMouse;
    if (igBeginViewportSideBar("##statusbar", vp, ImGuiDir_Down, h, flags)) {
        const char *state = (app->sim_state == SIM_RUNNING) ? ICON_FA_PLAY "  Running"
                          : (app->sim_state == SIM_PAUSED)  ? ICON_FA_PAUSE "  Paused"
                                                            : ICON_FA_STOP "  Stopped";
        igText("%s", state);
        igSameLine(0.0f, 18.0f);
        igText("%d parts", scene_part_count(&app->scene));
        igSameLine(0.0f, 18.0f);
        igText("%s", app->view_mode == VIEW_3D ? "3D orbit" : "2D top");

        if (app->status_msg[0] && (GetTime() - app->status_msg_time) < 5.0) {
            igSameLine(0.0f, 18.0f);
            igText("%s", app->status_msg);
        }

        /* Right-aligned FPS. */
        char fps[32];
        snprintf(fps, sizeof(fps), "%d FPS", GetFPS());
        ImVec2 sz = igCalcTextSize(fps, NULL, false, -1.0f);
        igSameLine(igGetWindowSize().x - sz.x - 12.0f, 0.0f);
        igText("%s", fps);
    }
    igEnd();
    igPopStyleVar(1);
    igPopStyleColor(2);
}

/* ------------------------------------------------------------------ panels */

static void panel_part_library(AppState *app)
{
    if (!app->settings.panel_part_library) return;
    if (igBegin(WIN_PART_LIBRARY, &app->settings.panel_part_library, 0)) {
        igSetNextItemWidth(-1.0f);
        igInputTextWithHint("##filter", ICON_FA_MAGNIFYING_GLASS "  Filter parts", g_lib_filter,
                            sizeof(g_lib_filter), 0, NULL, NULL);
        igSeparator();
        igTextDisabled0("0 parts");
    }
    igEnd();
}

static void panel_inspector(AppState *app)
{
    if (!app->settings.panel_inspector) return;
    if (igBegin(WIN_INSPECTOR, &app->settings.panel_inspector, 0)) {
        igSeparatorText("Selection");
        igTextDisabled0("Nothing selected.");

        igSeparatorText("Viewport");
        bool is3d = (app->view_mode == VIEW_3D);
        if (igRadioButton_Bool("3D", is3d)) app_set_view_mode(app, VIEW_3D);
        igSameLine(0.0f, 10.0f);
        if (igRadioButton_Bool("2D top", !is3d)) app_set_view_mode(app, VIEW_2D);

        igCheckbox("Grid", &app->renderer.show_grid);
        igSameLine(0.0f, 10.0f);
        igCheckbox("Axes", &app->renderer.show_axes);

        igText("Pivot   %.1f, %.1f, %.1f", app->cam.target.x, app->cam.target.y, app->cam.target.z);
        if (is3d) {
            igText("Distance %.1f cm", app->cam.distance);
            igText("Yaw %.0f deg  Pitch %.0f deg", app->cam.yaw * RAD2DEGF, app->cam.pitch * RAD2DEGF);
        } else {
            igText("View height %.1f cm", app->cam.ortho_height);
        }
    }
    igEnd();
}

static void panel_sim_output(AppState *app)
{
    if (!app->settings.panel_sim_output) return;
    if (igBegin(WIN_SIM_OUTPUT, &app->settings.panel_sim_output, 0)) {
        if (igBeginTabBar("##simtabs", ImGuiTabBarFlags_None)) {
            if (igBeginTabItem("Readout", NULL, 0)) {
                igText("State        %s", app->sim_state == SIM_RUNNING ? "running"
                                        : app->sim_state == SIM_PAUSED  ? "paused" : "stopped");
                igText("Sim time     %.3f s", app->sim_time);
                igText("Frame time   %.2f ms", GetFrameTime() * 1000.0f);
                igText("Parts        %d", scene_part_count(&app->scene));
                igEndTabItem();
            }
            if (igBeginTabItem(ICON_FA_CHART_LINE "  Graphs", NULL, 0)) {
                igTextDisabled0("Nothing to plot: the workspace has no cylinders.");
                igEndTabItem();
            }
            if (igBeginTabItem(ICON_FA_TRIANGLE_EXCLAMATION "  Warnings", NULL, 0)) {
                igTextColored(ivrgb(THEME_GREEN), "%s", "No warnings.");
                igEndTabItem();
            }
            igEndTabBar();
        }
    }
    igEnd();
}

static void panel_help(AppState *app)
{
    if (!app->settings.panel_help) return;
    igSetNextWindowSize(iv2(460.0f, 420.0f), ImGuiCond_FirstUseEver);
    if (igBegin(WIN_HELP, &app->settings.panel_help, 0)) {
        igSeparatorText("Camera");
        igBulletText("%s", "Middle-drag or right-drag: orbit (3D) / pan (2D)");
        igBulletText("%s", "Shift + drag: pan");
        igBulletText("%s", "Mouse wheel: zoom");
        igBulletText("%s", "F: frame everything   Home: reset the camera");
        igBulletText("%s", "Tab: switch between the 3D and 2D views");

        igSeparatorText("Simulation");
        igBulletText("%s", "Space: run / pause");
        igBulletText("%s", ".: advance a single step");
        igBulletText("%s", MOD "+R: reset back to the start of the cycle");

        igSeparatorText("Panels");
        igTextWrapped0("Drag a panel by its tab to re-dock it anywhere, including on top of "
                       "another panel to make a tab group. Collapse one by clicking its tab. "
                       "View > Reset Panel Layout puts everything back.");
    }
    igEnd();
}

static void draw_about(AppState *app)
{
    if (app->show_about) {
        igOpenPopup_Str("About " ENGINR_NAME, 0);
        app->show_about = false;
    }
    ImGuiViewport *vp = igGetMainViewport();
    igSetNextWindowPos(iv2(vp->Pos.x + vp->Size.x * 0.5f, vp->Pos.y + vp->Size.y * 0.5f),
                       ImGuiCond_Appearing, iv2(0.5f, 0.5f));
    if (igBeginPopupModal("About " ENGINR_NAME, NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
        igText("%s %s", ENGINR_NAME, ENGINR_VERSION);
        igTextDisabled0("Design, simulate and stress-test internal combustion engines.");
        igSeparator();
        igText("raylib %s", RAYLIB_VERSION);
        igText("Dear ImGui %s", igGetVersion());
        igSeparator();
        if (igButton("Close", iv2(120.0f, 0.0f))) igCloseCurrentPopup();
        igEndPopup();
    }
}

/* ------------------------------------------------------- viewport overlays */

static void viewport_overlay(AppState *app, Rectangle vp)
{
    const ImGuiWindowFlags f = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoDocking |
                               ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings |
                               ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav |
                               ImGuiWindowFlags_NoMove;

    /* Top-right: the 2D / 3D toggle. */
    igSetNextWindowPos(iv2(vp.x + vp.width - 10.0f, vp.y + 10.0f), ImGuiCond_Always, iv2(1.0f, 0.0f));
    igSetNextWindowBgAlpha(0.60f);
    igPushStyleVar_Vec2(ImGuiStyleVar_WindowPadding, iv2(6.0f, 6.0f));
    if (igBegin("##vp_viewmode", NULL, f)) {
        bool is3d = (app->view_mode == VIEW_3D);
        if (tool_button(ICON_FA_CUBE, "3D orbit view (Tab)", true, is3d)) app_set_view_mode(app, VIEW_3D);
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_BORDER_ALL, "2D top-down view (Tab)", true, !is3d)) app_set_view_mode(app, VIEW_2D);
    }
    igEnd();
    igPopStyleVar(1);

    /* Bottom-left: a non-interactive hint strip. */
    igSetNextWindowPos(iv2(vp.x + 10.0f, vp.y + vp.height - 10.0f), ImGuiCond_Always, iv2(0.0f, 1.0f));
    igSetNextWindowBgAlpha(0.35f);
    igPushStyleVar_Vec2(ImGuiStyleVar_WindowPadding, iv2(8.0f, 4.0f));
    if (igBegin("##vp_hint", NULL, f | ImGuiWindowFlags_NoInputs)) {
        if (app->view_mode == VIEW_3D)
            igTextDisabled0("drag middle/right: orbit  -  shift+drag: pan  -  wheel: zoom");
        else
            igTextDisabled0("drag middle/right: pan  -  wheel: zoom  -  orthographic top view");
    }
    igEnd();
    igPopStyleVar(1);
}

/* -------------------------------------------------------------------- draw */

void ui_draw(AppState *app)
{
    ImGuiViewport *vp = igGetMainViewport();


    draw_menu_bar(app);
    draw_toolbar(app);
    draw_status_bar(app);

    if (app->rebuild_layout) {
        build_default_layout(DOCKSPACE_ID, vp);
        app->rebuild_layout = false;
    }

    igDockSpaceOverViewport(DOCKSPACE_ID, vp,
                            ImGuiDockNodeFlags_PassthruCentralNode, NULL);

    panel_part_library(app);
    panel_inspector(app);
    panel_sim_output(app);
    panel_help(app);
    draw_about(app);

    /* The central node is the 3D viewport: it hosts no ImGui window, the
     * scene is blitted underneath it. */
    ImGuiDockNode *central = igDockBuilderGetCentralNode(DOCKSPACE_ID);
    if (central) {
        app->viewport = (Rectangle){ central->Pos.x, central->Pos.y,
                                     central->Size.x, central->Size.y };
    } else {
        app->viewport = (Rectangle){ vp->WorkPos.x, vp->WorkPos.y,
                                     vp->WorkSize.x, vp->WorkSize.y };
    }
    if (app->viewport.width  < 16.0f) app->viewport.width  = 16.0f;
    if (app->viewport.height < 16.0f) app->viewport.height = 16.0f;

    viewport_overlay(app, app->viewport);

    ImGuiIO *io = igGetIO_Nil();
    ImVec2 m = igGetMousePos();
    bool inside = (m.x >= app->viewport.x && m.x < app->viewport.x + app->viewport.width &&
                   m.y >= app->viewport.y && m.y < app->viewport.y + app->viewport.height);
    app->viewport_hovered = inside && !io->WantCaptureMouse;
}

bool ui_wants_keyboard(void)
{
    return igGetIO_Nil()->WantCaptureKeyboard;
}
