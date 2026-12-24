#include "ui/ui.h"
#include "ui/imgui_c.h"
#include "ui/theme.h"
#include "ui/file_dialog.h"
#include "app/app.h"
#include "app/paths.h"
#include "parts/part_inst.h"
#include "sim/engine.h"
#include "app/presets.h"

#include <ctype.h>
#include <math.h>

#include <stdio.h>
#include <string.h>

/* A fixed id keeps the dock layout stable across runs. */
#define DOCKSPACE_ID  0x454E4752u   /* 'ENGR' */

#if defined(__APPLE__)
#  define MOD "Cmd"
#else
#  define MOD "Ctrl"
#endif

#define GRAPH_SAMPLES 361

#define WIN_PART_LIBRARY  ICON_FA_CUBES "  Part Library"
#define WIN_INSPECTOR     ICON_FA_SLIDERS "  Inspector"
#define WIN_SIM_OUTPUT    ICON_FA_GAUGE_HIGH "  Simulation Output"
#define WIN_HELP          ICON_FA_CIRCLE_QUESTION "  Help"
#define WIN_ENVIRONMENT   ICON_FA_CLOUD_SUN_RAIN "  Environment"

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
    igDockBuilderDockWindow(WIN_ENVIRONMENT,  right);
    igDockBuilderDockWindow(WIN_SIM_OUTPUT,   bottom);
    igDockBuilderFinish(root);
}

/* ---------------------------------------------------------------- menu bar */

static void draw_menu_bar(AppState *app)
{
    if (!igBeginMainMenuBar()) return;

    if (igBeginMenu("File", true)) {
        if (igMenuItem_Bool("New Project", MOD "+N", false, true)) app_request_discard(app, DISCARD_NEW, 0);
        if (igBeginMenu("New from Preset", true)) {
            for (int i = 0; i < preset_count(); i++) {
                const EnginePreset *pr = preset_at(i);
                if (igMenuItem_Bool(pr->name, NULL, false, true)) app_request_discard(app, DISCARD_PRESET, i);
                if (igIsItemHovered(0)) {
                    if (igBeginTooltip()) {
                        igPushTextWrapPos(340.0f);
                        igTextWrapped0(pr->desc);
                        igPopTextWrapPos();
                        igEndTooltip();
                    }
                }
            }
            igEndMenu();
        }
        if (igMenuItem_Bool("Open Project...", MOD "+O", false, true)) app_request_discard(app, DISCARD_OPEN, 0);
        igSeparator();
        if (igMenuItem_Bool("Save", MOD "+S", false, true)) app_save_project(app);
        if (igMenuItem_Bool("Save As...", MOD "+Shift+S", false, true)) app_save_project_as_dialog(app);
        igSeparator();
        if (igMenuItem_Bool("Generate Engine Case...", NULL, false, app->engine.has_crank))
            app->show_case_gen_modal = true;
        if (igIsItemHovered(0))
            igSetTooltip0("Sweeps the piston and rod motion through a full cycle and sizes a "
                         "case to enclose it, with clearance and mounting feet.");
        if (igMenuItem_Bool("Export OpenSCAD (.scad)...", NULL, false, app->scene.count > 0))
            app_export_scad_dialog(app);
        if (igMenuItem_Bool("Export STL...", NULL, false, app->scene.count > 0 && app->openscad_available))
            app_export_stl_dialog(app);
        if (igIsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            igSetTooltip0(app->openscad_available
                ? "Renders through OpenSCAD."
                : "OpenSCAD was not found on this machine. Install it (\"brew install "
                  "--cask openscad\" on macOS) to render STLs, or use Export OpenSCAD "
                  "(.scad) and render it yourself.");
        }
        if (igMenuItem_Bool("Export CSV...", NULL, false, app->combustion_ready))
            app_export_csv_dialog(app);
        if (igIsItemHovered(0)) igSetTooltip0("Pressure, torque and piston motion vs crank angle, one row per degree.");
        igSeparator();
        if (igMenuItem_Bool("Exit", MOD "+Q", false, true)) app_request_discard(app, DISCARD_QUIT, 0);
        igEndMenu();
    }

    if (igBeginMenu("Edit", true)) {
        char undo_label[96], redo_label[96];
        snprintf(undo_label, sizeof(undo_label), "Undo %s", undo_undo_label(&app->undo));
        snprintf(redo_label, sizeof(redo_label), "Redo %s", undo_redo_label(&app->undo));
        if (igMenuItem_Bool(undo_label, MOD "+Z", false, undo_can_undo(&app->undo))) app_undo(app);
        if (igMenuItem_Bool(redo_label, MOD "+Shift+Z", false, undo_can_redo(&app->undo))) app_redo(app);
        igSeparator();
        bool has_sel = scene_selection_count(&app->scene) > 0;
        if (igMenuItem_Bool("Duplicate", MOD "+D", false, has_sel)) app_duplicate_selection(app);
        if (igMenuItem_Bool("Delete", "Del", false, has_sel)) app_delete_selection(app);
        igSeparator();
        if (igMenuItem_Bool("Select All", MOD "+A", false, app->scene.count > 0)) scene_select_all(&app->scene);
        if (igMenuItem_Bool("Deselect All", "Esc", false, has_sel)) scene_select_none(&app->scene);
        igSeparator();
        if (igMenuItem_Bool("Move tool", "W", app->gizmo.mode == GIZMO_TRANSLATE, true)) app->gizmo.mode = GIZMO_TRANSLATE;
        if (igMenuItem_Bool("Rotate tool", "E", app->gizmo.mode == GIZMO_ROTATE, true)) app->gizmo.mode = GIZMO_ROTATE;
        igEndMenu();
    }

    if (igBeginMenu("View", true)) {
        igMenuItem_BoolPtr(WIN_PART_LIBRARY, NULL, &app->settings.panel_part_library, true);
        igMenuItem_BoolPtr(WIN_INSPECTOR,    NULL, &app->settings.panel_inspector,    true);
        igMenuItem_BoolPtr(WIN_SIM_OUTPUT,   NULL, &app->settings.panel_sim_output,   true);
        igMenuItem_BoolPtr(WIN_ENVIRONMENT,  NULL, &app->settings.panel_environment,  true);
        igMenuItem_BoolPtr(WIN_HELP,         "F1", &app->settings.panel_help,         true);
        igSeparator();
        if (igMenuItem_Bool("3D View", "Tab", app->view_mode == VIEW_3D, true)) app_set_view_mode(app, VIEW_3D);
        if (igMenuItem_Bool("2D View (Top)", "Tab", app->view_mode == VIEW_2D, true)) app_set_view_mode(app, VIEW_2D);
        igSeparator();
        igMenuItem_BoolPtr("Show Grid", "G", &app->renderer.show_grid, true);
        igMenuItem_BoolPtr("Show Axes", NULL, &app->renderer.show_axes, true);
        igMenuItem_BoolPtr("Show Mount Points", "M", &app->renderer.show_mounts, true);
        igSeparator();
        if (igMenuItem_Bool("Frame All / Selection", "F", false, true)) app_frame_selection(app);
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
        if (igMenuItem_Bool(ICON_FA_GAUGE_HIGH "  Dyno Sweep", NULL, false, app->engine.piston_count > 0)) {
            app_run_dyno_sweep(app, app->dyno_rpm_min, app->dyno_rpm_max);
            app->dyno_focus_once = true;
            app->settings.panel_sim_output = true;
        }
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

        if (tool_button(ICON_FA_ROTATE_LEFT, "Undo (" MOD "+Z)", undo_can_undo(&app->undo), false)) app_undo(app);
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_ROTATE_RIGHT, "Redo (" MOD "+Shift+Z)", undo_can_redo(&app->undo), false)) app_redo(app);

        igSameLine(0.0f, 12.0f);
        igTextDisabled0("|");
        igSameLine(0.0f, 12.0f);

        if (tool_button(ICON_FA_BORDER_ALL, "Toggle grid (G)", true, app->renderer.show_grid))
            app->renderer.show_grid = !app->renderer.show_grid;
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_EXPAND, "Frame all / selection (F)", true, false))
            app_frame_selection(app);

        igSameLine(0.0f, 12.0f);
        igTextDisabled0("|");
        igSameLine(0.0f, 12.0f);

        if (tool_button(ICON_FA_ARROWS_UP_DOWN_LEFT_RIGHT, "Move tool (W)", true, app->gizmo.mode == GIZMO_TRANSLATE))
            app->gizmo.mode = GIZMO_TRANSLATE;
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_ROTATE, "Rotate tool (E)", true, app->gizmo.mode == GIZMO_ROTATE))
            app->gizmo.mode = GIZMO_ROTATE;
        igSameLine(0.0f, 4.0f);
        if (tool_button(ICON_FA_CIRCLE_NODES, "Show mount points (M)", true, app->renderer.show_mounts))
            app->renderer.show_mounts = !app->renderer.show_mounts;

        igSameLine(0.0f, 12.0f);
        igTextDisabled0("|");
        igSameLine(0.0f, 12.0f);

        bool held = app->speed_mode == SPEED_HELD;
        if (tool_button(held ? ICON_FA_LOCK : ICON_FA_LOCK_OPEN,
                        held ? "The speed is held for you, at full throttle. Click to let the engine run free."
                             : "Running free. Click to hold it at a set speed instead, like a test bench.",
                        true, held))
            app_set_speed_mode(app, held ? SPEED_FREE : SPEED_HELD);
        igSameLine(0.0f, 8.0f);
        if (app->speed_mode == SPEED_HELD) {
            igTextDisabled0("RPM");
            igSameLine(0.0f, 6.0f);
            igSetNextItemWidth(190.0f);
            igSliderFloat("##rpm", &app->rpm, 0.0f, 30000.0f, "%.0f", ImGuiSliderFlags_AlwaysClamp);
            if (igIsItemHovered(0)) igSetTooltip0("Speed to hold the crankshaft at.");
        } else {
            bool on = app->run != ENGINE_OFF;
            if (tool_button(ICON_FA_POWER_OFF, on ? "Switch the engine off (I)" : "Start the engine (I)", true, on)) {
                if (on) app_engine_stop(app); else app_engine_start(app);
            }
            igSameLine(0.0f, 8.0f);
            igTextDisabled0("Throttle");
            igSameLine(0.0f, 6.0f);
            igSetNextItemWidth(110.0f);
            float pct = app->throttle * 100.0f;
            if (igSliderFloat("##throttle", &pct, 0.0f, 100.0f, "%.0f%%", ImGuiSliderFlags_AlwaysClamp))
                app->throttle = pct * 0.01f;
            if (igIsItemHovered(0)) igSetTooltip0("How far the pedal is down. Hold R to floor it.");
            igSameLine(0.0f, 10.0f);
            igTextDisabled0("Load");
            igSameLine(0.0f, 6.0f);
            igSetNextItemWidth(110.0f);
            float most = (float)fmax(app->engine.displacement_cc * 0.15, 20.0);
            igSliderFloat("##load", &app->load_nm, 0.0f, most, "%.0f Nm", ImGuiSliderFlags_AlwaysClamp);
            if (igIsItemHovered(0)) igSetTooltip0("Torque the engine has to work against. Ask for more than it makes and it stalls.");
            igSameLine(0.0f, 12.0f);
            bool redline = app->limiter_on && app->rpm > app->limiter_rpm - 150.0f;
            igTextColored(redline ? ivrgb(THEME_RED) : ivrgb(THEME_TEXT), "%5.0f rpm", app->rpm);
        }

        igSameLine(0.0f, 12.0f);
        igTextDisabled("%.0f deg", app->crank_angle);

        igSameLine(0.0f, 12.0f);
        igTextDisabled0("|");
        igSameLine(0.0f, 12.0f);

        const char *vol_icon = app->exhaust.muted ? ICON_FA_VOLUME_XMARK
                              : (app->exhaust.master_volume < 0.4f ? ICON_FA_VOLUME_LOW : ICON_FA_VOLUME_HIGH);
        if (tool_button(vol_icon, "Mute exhaust note", true, app->exhaust.muted))
            app->exhaust.muted = !app->exhaust.muted;
        igSameLine(0.0f, 6.0f);
        igSetNextItemWidth(80.0f);
        igSliderFloat("##exhaust_vol", &app->exhaust.master_volume, 0.0f, 1.0f, "", 0);
        if (igIsItemHovered(0)) igSetTooltip0("Exhaust note volume.");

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

/* Case-insensitive substring test, for the library filter box. */
static bool contains_ci(const char *hay, const char *needle)
{
    if (!needle || !*needle) return true;
    for (const char *h = hay; *h; h++) {
        const char *a = h, *b = needle;
        while (*a && *b && tolower((unsigned char)*a) == tolower((unsigned char)*b)) { a++; b++; }
        if (!*b) return true;
    }
    return false;
}

static void panel_part_library(AppState *app)
{
    if (!app->settings.panel_part_library) return;
    if (igBegin(WIN_PART_LIBRARY, &app->settings.panel_part_library, 0)) {

        igSetNextItemWidth(-1.0f);
        igInputTextWithHint("##filter", ICON_FA_MAGNIFYING_GLASS "  Filter parts", g_lib_filter,
                            sizeof(g_lib_filter), 0, NULL, NULL);

        int total = part_def_count();
        int shown = 0;
        for (int i = 0; i < total; i++) {
            const PartDef *d = part_def_at(i);
            if (contains_ci(d->name, g_lib_filter) ||
                contains_ci(part_category_name(d->category), g_lib_filter)) shown++;
        }
        igTextDisabled("%d of %d parts", shown, total);
        igSeparator();

        if (igBeginChild_Str("##partlist", IV2_ZERO, 0, 0)) {
            bool filtering = (g_lib_filter[0] != '\0');

            for (int cat = 0; cat < CAT_COUNT; cat++) {
                /* Count what survives the filter before drawing the header,
                 * so empty categories disappear while searching. */
                int in_cat = 0;
                for (int i = 0; i < total; i++) {
                    const PartDef *d = part_def_at(i);
                    if ((int)d->category != cat) continue;
                    if (contains_ci(d->name, g_lib_filter) ||
                        contains_ci(part_category_name(d->category), g_lib_filter)) in_cat++;
                }
                if (in_cat == 0) continue;

                ImGuiTreeNodeFlags tflags = ImGuiTreeNodeFlags_SpanAvailWidth;
                if (filtering || cat == CAT_ROTATING) tflags |= ImGuiTreeNodeFlags_DefaultOpen;
                if (!igCollapsingHeader_TreeNodeFlags(part_category_name((PartCategory)cat), tflags)) continue;

                for (int i = 0; i < total; i++) {
                    const PartDef *d = part_def_at(i);
                    if ((int)d->category != cat) continue;
                    if (!contains_ci(d->name, g_lib_filter) &&
                        !contains_ci(part_category_name(d->category), g_lib_filter)) continue;

                    igPushID_Int(i);
                    igSelectable_Bool(d->name, app->drag_def == i, 0, iv2(0.0f, 0.0f));

                    /* Press and drag to carry the part into the viewport. */
                    if (igIsItemActive() && igIsMouseDragging(ImGuiMouseButton_Left, 4.0f))
                        app->drag_def = i;

                    if (igIsItemHovered(0)) {
                        if (igBeginTooltip()) {
                            igPushTextWrapPos(340.0f);
                            igTextUnformatted(d->name, NULL);
                            igSeparator();
                            igTextWrapped0(d->desc);
                            igSpacing();
                            igTextDisabled("%s  -  %s  -  %d parameters",
                                           part_category_name(d->category),
                                           material_info(d->material)->name, d->param_count);
                            igTextDisabled0("drag into the viewport to place");
                            igPopTextWrapPos();
                            igEndTooltip();
                        }
                    }
                    if (igIsMouseDoubleClicked_Nil(ImGuiMouseButton_Left) && igIsItemHovered(0))
                        app_place_part(app, i, (Vector3){ 0.0f, 0.0f, 0.0f });

                    igPopID();
                }
            }
        }
        igEndChild();
    }
    igEnd();
}

/* One parameter row. Returns true while the value is being edited, and sets
 * *done when the user lets go, which is when undo should record. */
static bool param_widget(PartInstance *p, int index, bool *done)
{
    const PartDef *d = part_inst_def(p);
    const ParamDef *pd = &d->params[index];
    bool changed = false;

    igPushID_Int(index);
    igSetNextItemWidth(-1.0f);

    switch (pd->type) {
        case PARAM_BOOL: {
            bool v = p->params[index] >= 0.5f;
            if (igCheckbox(pd->name, &v)) { part_inst_set_param(p, index, v ? 1.0f : 0.0f); changed = true; }
            break;
        }
        case PARAM_ENUM: {
            int v = (int)(p->params[index] + 0.5f);
            if (igCombo_Str_arr("##v", &v, pd->labels, pd->label_count, -1)) {
                part_inst_set_param(p, index, (float)v);
                changed = true;
            }
            break;
        }
        case PARAM_INT: {
            int v = (int)(p->params[index] + 0.5f);
            if (igSliderInt("##v", &v, (int)pd->min, (int)pd->max, "%d", ImGuiSliderFlags_AlwaysClamp)) {
                part_inst_set_param(p, index, (float)v);
                changed = true;
            }
            break;
        }
        default: {
            char fmt[32];
            snprintf(fmt, sizeof(fmt), (pd->max - pd->min) < 6.0f ? "%%.2f %s" : "%%.1f %s", pd->unit);
            float v = p->params[index];
            if (igSliderFloat("##v", &v, pd->min, pd->max, fmt, ImGuiSliderFlags_AlwaysClamp)) {
                part_inst_set_param(p, index, v);
                changed = true;
            }
            break;
        }
    }

    if (done && igIsItemDeactivatedAfterEdit()) *done = true;
    if (igIsItemHovered(ImGuiHoveredFlags_DelayNormal) && pd->tip && *pd->tip) igSetTooltip0(pd->tip);
    igPopID();
    return changed;
}

static void inspector_single(AppState *app, PartInstance *p)
{
    const PartDef *d = part_inst_def(p);
    if (!d) return;

    igSeparatorText(d->name);
    igTextDisabled("%s  -  %s", part_category_name(d->category), material_info(d->material)->name);
    igPushTextWrapPos(0.0f);
    igTextDisabled0(d->desc);
    igPopTextWrapPos();
    igSpacing();

    igText("Mass  %.3f kg", part_inst_mass(p));

    igSeparatorText("Placement");
    bool done = false;
    float pos[3] = { p->pos.x, p->pos.y, p->pos.z };
    igSetNextItemWidth(-1.0f);
    if (igDragFloat3("##pos", pos, 0.05f, -500.0f, 500.0f, "%.2f cm", 0)) {
        Vector3 delta = { pos[0] - p->pos.x, pos[1] - p->pos.y, pos[2] - p->pos.z };
        /* Move everything that is selected, so a multi-selection stays together. */
        for (int i = 0; i < app->scene.count; i++) {
            if (!app->scene.selected[i]) continue;
            app->scene.parts[i].pos.x += delta.x;
            app->scene.parts[i].pos.y += delta.y;
            app->scene.parts[i].pos.z += delta.z;
        }
    }
    if (igIsItemDeactivatedAfterEdit()) done = true;
    igTextDisabled0("position  x  y  z");

    float rot[3] = { p->rot.x, p->rot.y, p->rot.z };
    igSetNextItemWidth(-1.0f);
    if (igDragFloat3("##rot", rot, 0.5f, -360.0f, 360.0f, "%.1f deg", 0)) {
        p->rot = (Vector3){ rot[0], rot[1], rot[2] };
        app->scene.dirty = true;
    }
    if (igIsItemDeactivatedAfterEdit()) done = true;
    igTextDisabled0("rotation  x  y  z");

    if (d->param_count > 0) {
        igSeparatorText("Parameters");
        for (int i = 0; i < d->param_count; i++) {
            igText("%s", d->params[i].name);
            param_widget(p, i, &done);
        }
    }

    igSeparatorText("Connection");
    char link_buf[160];
    const char *link = scene_link_text(&app->scene, app->scene.active, link_buf, (int)sizeof(link_buf));
    if (link) {
        igTextColored(ivrgb(THEME_GREEN), "%s", ICON_FA_LINK "  attached to");
        igTextWrapped0(link);
        igTextDisabled0("It follows that mount point when the other part is resized.");
        if (igButton("Detach", iv2(-1.0f, 0.0f))) {
            scene_unlink(&app->scene, app->scene.active);
            app_commit(app, "Detach");
        }
    } else {
        igTextDisabled0("Free. Drag it near a matching mount point to attach it.");
    }

    igSeparatorText("Mount points");
    ResolvedMount ms[MAX_RESOLVED_MOUNTS];
    int n = part_inst_mounts(p, ms, MAX_RESOLVED_MOUNTS);
    if (n == 0) {
        igTextDisabled0("This part has no connection points.");
    } else if (igBeginTable("##mounts", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp, IV2_ZERO, 0.0f)) {
        for (int i = 0; i < n; i++) {
            igTableNextRow(0, 0.0f);
            igTableSetColumnIndex(0);
            igText("%s", ms[i].name);
            igTableSetColumnIndex(1);
            igTextDisabled("%s %s", mount_type_name(ms[i].type), ms[i].socket ? "(socket)" : "(plug)");
        }
        igEndTable();
    }

    if (done) app_commit(app, "Edit part");
}

static void panel_inspector(AppState *app)
{
    if (!app->settings.panel_inspector) return;
    if (igBegin(WIN_INSPECTOR, &app->settings.panel_inspector, 0)) {
        int sel = scene_selection_count(&app->scene);
        PartInstance *p = scene_active_part(&app->scene);

        if (sel == 0 || !p) {
            igTextDisabled0("Nothing selected.");
            igSpacing();
            igTextWrapped0("Drag a part out of the library on the left, then click it here "
                           "to change its dimensions.");
        } else {
            if (sel > 1) {
                igTextColored(ivrgb(THEME_YELLOW), "%d parts selected", sel);
                igTextDisabled0("Editing the one clicked last; moving affects all of them.");
                igSpacing();
            }
            inspector_single(app, p);
        }

        igSeparatorText("Viewport");
        bool is3d = (app->view_mode == VIEW_3D);
        if (igRadioButton_Bool("3D", is3d)) app_set_view_mode(app, VIEW_3D);
        igSameLine(0.0f, 10.0f);
        if (igRadioButton_Bool("2D top", !is3d)) app_set_view_mode(app, VIEW_2D);
        igCheckbox("Grid", &app->renderer.show_grid);
        igSameLine(0.0f, 10.0f);
        igCheckbox("Axes", &app->renderer.show_axes);
        igSameLine(0.0f, 10.0f);
        igCheckbox("Mounts", &app->renderer.show_mounts);

        igSeparatorText("Overlay");
        if (igRadioButton_Bool("None", app->overlay_mode == OVERLAY_NONE)) app->overlay_mode = OVERLAY_NONE;
        igSameLine(0.0f, 10.0f);
        if (igRadioButton_Bool("Heat", app->overlay_mode == OVERLAY_HEAT)) app->overlay_mode = OVERLAY_HEAT;
        igSameLine(0.0f, 10.0f);
        if (igRadioButton_Bool("Stress", app->overlay_mode == OVERLAY_STRESS)) app->overlay_mode = OVERLAY_STRESS;
        if (app->overlay_mode == OVERLAY_HEAT)
            igTextDisabled0("Blue = cool, red = hot -- every part's own estimated temperature.");
        else if (app->overlay_mode == OVERLAY_STRESS)
            igTextDisabled0("Green to red as a rod's load approaches its material yield. Grey = not modelled.");

        igSeparatorText("Cutaway / Explode");
        igCheckbox("Cutaway", &app->cutaway_enabled);
        igSameLine(0.0f, 10.0f);
        igBeginDisabled(!app->cutaway_enabled);
        {
            float zero = 0.0f, one = 1.0f;
            igSetNextItemWidth(-1.0f);
            igSliderScalar("##cutaway_pos", ImGuiDataType_Float, &app->cutaway_position, &zero, &one, "%.2f", 0);
        }
        igEndDisabled();

        float zero = 0.0f, one = 1.0f;
        igSetNextItemWidth(-1.0f);
        igSliderScalar("##explode", ImGuiDataType_Float, &app->explode_factor, &zero, &one, "%.2f", 0);
        igTextDisabled0("Explode -- pulls every part outward from the assembly's centre.");
    }
    igEnd();
}

/* --------------------------------------------------------- environment */

static void panel_environment(AppState *app)
{
    if (!app->settings.panel_environment) return;
    if (igBegin(WIN_ENVIRONMENT, &app->settings.panel_environment, 0)) {

        igSeparatorText("Ambient");
        double temp_min = -30.0, temp_max = 50.0;
        double sp_min = 85.0, sp_max = 108.0;
        double hum_min = 0.0, hum_max = 100.0;
        double alt_min = 0.0, alt_max = 5000.0;
        igSetNextItemWidth(-1.0f);
        igSliderScalar("##temp", ImGuiDataType_Double, &app->atmo.temperature_c,
                       &temp_min, &temp_max, "%.0f C", 0);
        igTextDisabled0("Temperature -- feeds air density and volumetric efficiency directly.");

        igSetNextItemWidth(-1.0f);
        igSliderScalar("##seapress", ImGuiDataType_Double, &app->atmo.sea_level_pressure_kpa,
                       &sp_min, &sp_max, "%.1f kPa", 0);
        igTextDisabled0("Sea level pressure -- the weather report number, corrected for altitude below.");

        igSetNextItemWidth(-1.0f);
        igSliderScalar("##humidity", ImGuiDataType_Double, &app->atmo.relative_humidity_pct,
                       &hum_min, &hum_max, "%.0f %%", 0);
        igTextDisabled0("Humidity -- water vapour displaces oxygen the fuel needs to burn.");

        igSetNextItemWidth(-1.0f);
        igSliderScalar("##altitude", ImGuiDataType_Double, &app->atmo.altitude_m,
                       &alt_min, &alt_max, "%.0f m", 0);
        igTextDisabled0("Altitude -- thinner air at height costs real power, independent of weather.");

        igSpacing();
        igText("Local air: %.1f kPa   %.3f kg/m3   %.2f%% O2",
               app->atmo_now.pressure_kpa, app->atmo_now.density_kg_m3,
               app->atmo_now.oxygen_fraction * 100.0);

        igSeparatorText("Weather");

        /* Stored as a 0..1 fraction everywhere the physics uses it, but a
         * slider labelled "sun %.0f%%" would print that raw 0..1 value
         * (0.6 renders as "1%"), so scale to 0..100 just for display. */
        float sun_pct = app->weather.sun_intensity * 100.0f;
        igSetNextItemWidth(-1.0f);
        if (igSliderFloat(ICON_FA_SUN "##sun", &sun_pct, 0.0f, 100.0f, "sun %.0f%%",
                          ImGuiSliderFlags_AlwaysClamp))
            app->weather.sun_intensity = sun_pct / 100.0f;
        if (igIsItemHovered(0)) igSetTooltip0("Direct sun load on dark engine metal, and a nudge towards knock.");

        float rain_pct = app->weather.rain_intensity * 100.0f;
        igSetNextItemWidth(-1.0f);
        if (igSliderFloat(ICON_FA_CLOUD_RAIN "##rain", &rain_pct, 0.0f, 100.0f, "rain %.0f%%",
                          ImGuiSliderFlags_AlwaysClamp))
            app->weather.rain_intensity = rain_pct / 100.0f;
        if (igIsItemHovered(0))
            igSetTooltip0("Cools the block hard. An exposed, unconnected intake facing up will flood in it.");

        float snow_pct = app->weather.snow_intensity * 100.0f;
        igSetNextItemWidth(-1.0f);
        if (igSliderFloat(ICON_FA_SNOWFLAKE "##snow", &snow_pct, 0.0f, 100.0f, "snow %.0f%%",
                          ImGuiSliderFlags_AlwaysClamp))
            app->weather.snow_intensity = snow_pct / 100.0f;
        if (igIsItemHovered(0)) igSetTooltip0("A milder cooling effect than rain -- the real bite is the cold air.");

        igSetNextItemWidth(-1.0f);
        igSliderFloat(ICON_FA_WIND "##wind", &app->weather.wind_speed_ms, 0.0f, 25.0f, "wind %.0f m/s",
                     ImGuiSliderFlags_AlwaysClamp);
        if (igIsItemHovered(0)) igSetTooltip0("Forced convection over the engine bay.");

        igSeparatorText("Engine temperature");

        ImVec4 tcol = app->block_temp_c < 0.0     ? ivrgb(0x6FB7FF)
                   : app->block_temp_c < 70.0     ? ivrgb(THEME_YELLOW)
                   : app->block_temp_c < 115.0    ? ivrgb(THEME_GREEN)
                   : app->block_temp_c < 140.0    ? ivrgb(THEME_YELLOW)
                                                   : ivrgb(THEME_RED);
        igTextColored(tcol, "Block   %.0f C", app->block_temp_c);
        igText("Heat out   %.0f W  (h = %.0f W/m2K)",
               app->thermal_now.heat_out_watts, app->thermal_now.convection_coeff);
        igText("Oil friction multiplier   %.2fx", app->friction_multiplier);

        if (thermal_hard_start(app->block_temp_c))
            igTextColored(ivrgb(THEME_RED), "%s",
                          "Cold enough that starting will be a real fight: the oil is thick and cranking will be slow.");
        else if (app->block_temp_c > 115.0)
            igTextColored(ivrgb(THEME_YELLOW), "%s", "Running hot: heat rejection is falling behind combustion.");

        if (app->hydrolocked)
            igTextColored(ivrgb(THEME_RED), "%s", "HYDROLOCKED -- reset the simulation to clear it.");
        else if (app->seized)
            igTextColored(ivrgb(THEME_RED), "%s", "SEIZED -- reset the simulation to repair it.");
        else if (app->water_ingested > 0.05)
            igTextColored(ivrgb(THEME_YELLOW), "Water ingestion risk: %.0f%%", app->water_ingested * 100.0);

        if (app->thermal_history_count > 1) {
            float ordered[THERMAL_HISTORY_LEN];
            int n = app->thermal_history_count;
            int start = (app->thermal_history_pos - n + THERMAL_HISTORY_LEN) % THERMAL_HISTORY_LEN;
            float lo = 1e30f, hi = -1e30f;
            for (int i = 0; i < n; i++) {
                ordered[i] = app->thermal_history[(start + i) % THERMAL_HISTORY_LEN];
                if (ordered[i] < lo) lo = ordered[i];
                if (ordered[i] > hi) hi = ordered[i];
            }
            if (hi - lo < 5.0f) { float mid = (hi + lo) * 0.5f; lo = mid - 2.5f; hi = mid + 2.5f; }
            igPlotLines_FloatPtr("##temphist", ordered, n, 0, "block temp, last minute (C)",
                                 lo, hi, iv2(-1.0f, 90.0f), sizeof(float));
        }
    }
    igEnd();
}

/* -------------------------------------------------------------- P-V plot */

/* -------------------------------------------------------------- P-V plot */

/* Linear-axis indicator diagram: the loop's shape is drawn once per frame
 * from the cycle's own pressure/volume samples, with a marker riding round
 * it at the current crank angle so the "as it runs" motion is visible even
 * though the loop itself only changes when a parameter does. The enclosed
 * area is the indicated work -- nothing about that is drawn specially, the
 * shape alone is the whole story. */
static void draw_pv_diagram(const CycleResult *cy, double crank_angle, float height)
{
    float avail_w = igGetContentRegionAvail().x;
    float w = (avail_w > 160.0f) ? avail_w : 160.0f;

    ImDrawList *dl = igGetWindowDrawList();
    ImVec2 origin = igGetCursorScreenPos();
    igInvisibleButton("##pv", iv2(w, height), 0);

    ImVec2 pmin = origin, pmax = iv2(origin.x + w, origin.y + height);
    ImDrawList_AddRectFilled(dl, pmin, pmax, igGetColorU32_Col(ImGuiCol_FrameBg, 1.0f), 2.0f, 0);
    ImDrawList_AddRect(dl, pmin, pmax, igGetColorU32_Col(ImGuiCol_Border, 1.0f), 2.0f, 1.0f, 0);

    double vmin = 1e30, vmax = -1e30, prmin = 1e30, prmax = -1e30;
    for (int i = 0; i <= 720; i++) {
        if (cy->v[i] < vmin) vmin = cy->v[i];
        if (cy->v[i] > vmax) vmax = cy->v[i];
        if (cy->p[i] < prmin) prmin = cy->p[i];
        if (cy->p[i] > prmax) prmax = cy->p[i];
    }
    if (vmax - vmin < 1.0) vmax = vmin + 1.0;
    if (prmax - prmin < 1.0) prmax = prmin + 1.0;
    /* A little headroom so the loop never touches the frame. */
    double vpad = (vmax - vmin) * 0.06, ppad = (prmax - prmin) * 0.08;
    vmin -= vpad; vmax += vpad; prmin -= ppad; prmax += ppad;

    const float pad = 6.0f;
    #define PV_X(vv) (origin.x + pad + (float)(((vv) - vmin) / (vmax - vmin)) * (w - 2.0f * pad))
    #define PV_Y(pp) (origin.y + height - pad - (float)(((pp) - prmin) / (prmax - prmin)) * (height - 2.0f * pad))

    ImU32 loop_col = igGetColorU32_Col(ImGuiCol_PlotLines, 1.0f);
    for (int i = 0; i < 720; i++) {
        ImVec2 a = iv2(PV_X(cy->v[i]),     PV_Y(cy->p[i]));
        ImVec2 b = iv2(PV_X(cy->v[i + 1]), PV_Y(cy->p[i + 1]));
        ImDrawList_AddLine(dl, a, b, loop_col, 1.5f, 0);
    }

    /* Current state point, interpolated between the two nearest samples. */
    double ca = fmod(crank_angle, 720.0);
    if (ca < 0.0) ca += 720.0;
    int i0 = (int)ca; int i1 = (i0 + 1 > 720) ? 720 : i0 + 1;
    double frac = ca - (double)i0;
    double vnow = cy->v[i0] + (cy->v[i1] - cy->v[i0]) * frac;
    double pnow = cy->p[i0] + (cy->p[i1] - cy->p[i0]) * frac;
    ImDrawList_AddCircleFilled(dl, iv2(PV_X(vnow), PV_Y(pnow)), 4.0f,
                              igGetColorU32_Col(ImGuiCol_HeaderActive, 1.0f) | 0xFF000000u, 12);
    ImDrawList_AddCircleFilled(dl, iv2(PV_X(vnow), PV_Y(pnow)), 2.2f, 0xFFFFFFFFu, 12);

    #undef PV_X
    #undef PV_Y

    char lbl[64];
    snprintf(lbl, sizeof(lbl), "%.0f bar", prmax / 100.0);
    ImDrawList_AddText_Vec2(dl, iv2(origin.x + 6.0f, origin.y + 4.0f),
                            igGetColorU32_Col(ImGuiCol_TextDisabled, 1.0f), lbl, NULL);
    snprintf(lbl, sizeof(lbl), "%.0f cc", vmax);
    ImDrawList_AddText_Vec2(dl, iv2(origin.x + w - 60.0f, origin.y + height - 18.0f),
                            igGetColorU32_Col(ImGuiCol_TextDisabled, 1.0f), lbl, NULL);
}

static void panel_sim_output(AppState *app)
{
    if (!app->settings.panel_sim_output) return;
    if (igBegin(WIN_SIM_OUTPUT, &app->settings.panel_sim_output, 0)) {
        if (igBeginTabBar("##simtabs", ImGuiTabBarFlags_None)) {
            if (igBeginTabItem("Readout", NULL, 0)) {
                const EngineModel *em = &app->engine;

                igBeginGroup();
                igSeparatorText("Engine");
                if (!em->has_crank) {
                    igTextDisabled0(em->note);
                } else {
                    igText("Throws          %d", em->throw_count);
                    igText("Cylinders       %d", em->cyl_count);
                    igText("Bore x stroke   %.1f x %.1f mm", em->bore_mm, em->stroke_mm);
                    igText("Displacement    %.0f cc", em->displacement_cc);
                    igText("Rod length      %.1f mm", em->rod_mm);
                    igText("Rod / stroke    %.2f", em->rod_ratio);
                    igText("Mean piston sp. %.2f m/s", kin_mean_piston_speed(em->stroke_mm, app->rpm));
                    if (em->cyl_count > 0) {
                        double pk = kin_peak_accel_g(&em->cyl[0].kin, app->rpm);
                        igText("Peak piston acc %.0f g", pk);
                    }
                    igTextDisabled0(em->note);
                }
                igEndGroup();

                igSameLine(0.0f, 26.0f);

                igBeginGroup();
                igSeparatorText("Transport");
                igText("State        %s", app->sim_state == SIM_RUNNING ? "running"
                                        : app->sim_state == SIM_PAUSED  ? "paused" : "stopped");
                igText("Crank angle  %.1f deg", app->crank_angle);
                igText("Sim time     %.3f s", app->sim_time);
                if (app->speed_mode == SPEED_HELD) {
                    igSetNextItemWidth(150.0f);
                    igSliderFloat("rpm", &app->rpm, 0.0f, 30000.0f, "%.0f", ImGuiSliderFlags_AlwaysClamp);
                } else {
                    igText("Engine       %s", app->run == ENGINE_CRANKING ? "cranking"
                                            : app->run == ENGINE_ALIVE ? "running" : "off");
                    igText("Speed        %.0f rpm", app->rpm);
                    igText("Inertia      %.3f kg m2", drive_inertia(&app->scene, &app->engine));
                    igSetNextItemWidth(120.0f);
                    igSliderFloat("idle rpm", &app->idle_rpm, 400.0f, 2000.0f, "%.0f", ImGuiSliderFlags_AlwaysClamp);
                    igCheckbox("##limiter_on", &app->limiter_on);
                    if (igIsItemHovered(0)) igSetTooltip0("Cuts the spark past this speed. Without it nothing protects the engine.");
                    igSameLine(0.0f, 6.0f);
                    igBeginDisabled(!app->limiter_on);
                    igSetNextItemWidth(92.0f);
                    igSliderFloat("rev limit", &app->limiter_rpm, 2000.0f, 15000.0f, "%.0f", ImGuiSliderFlags_AlwaysClamp);
                    igEndDisabled();
                }
                igSetNextItemWidth(120.0f);
                igSliderFloat("step", &app->step_degrees, 0.5f, 90.0f, "%.1f deg", ImGuiSliderFlags_AlwaysClamp);
                double mass = 0.0;
                for (int i = 0; i < app->scene.count; i++) mass += part_inst_mass(&app->scene.parts[i]);
                igText("Parts        %d   (%.1f kg)", scene_part_count(&app->scene), mass);
                igEndGroup();

                igSameLine(0.0f, 26.0f);

                igBeginGroup();
                igSeparatorText("Vibration");
                const BalanceResult *bal = &app->balance;
                igText("Primary force    %6.0f N", bal->primary_force_n);
                igText("Secondary force  %6.0f N", bal->secondary_force_n);
                igText("Primary couple   %6.0f Nm", bal->primary_couple_nm);
                igText("Secondary couple %6.0f Nm", bal->secondary_couple_nm);
                ImVec4 rc = bal->roughness_index < 60.0  ? ivrgb(THEME_GREEN)
                          : bal->roughness_index < 160.0 ? ivrgb(THEME_YELLOW)
                                                          : ivrgb(THEME_RED);
                igTextColored(rc, "Roughness index  %6.0f", bal->roughness_index);
                if (igIsItemHovered(0))
                    igSetTooltip0("A rough ranking, not a physical unit: how hard the reciprocating "
                                 "assembly shakes at this rpm and crank phasing.");
                igEndGroup();

                igSeparatorText("Validity");
                {
                    ImVec4 vc = app->validity.worst == VALID_OK ? ivrgb(THEME_GREEN)
                              : app->validity.worst == VALID_WARN ? ivrgb(THEME_YELLOW)
                                                                  : ivrgb(THEME_RED);
                    const char *label = app->validity.worst == VALID_OK ? "OK"
                                      : app->validity.worst == VALID_WARN ? "Caution" : "Problem";
                    igTextColored(vc, "%s  %s", ICON_FA_CIRCLE, label);
                    igSameLine(0.0f, 10.0f);
                    igTextDisabled0("full checklist is on the Warnings tab");
                }

                if (em->cyl_count > 0) {
                    igSeparatorText("Cylinders");
                    ImGuiTableFlags tf = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                                         ImGuiTableFlags_SizingStretchProp;
                    if (igBeginTable("##cyl", 7, tf, IV2_ZERO, 0.0f)) {
                        igTableSetupColumn("Cyl", 0, 0.0f, 0);
                        igTableSetupColumn("Crank angle", 0, 0.0f, 0);
                        igTableSetupColumn("Below TDC", 0, 0.0f, 0);
                        igTableSetupColumn("Pin height", 0, 0.0f, 0);
                        igTableSetupColumn("Speed", 0, 0.0f, 0);
                        igTableSetupColumn("Acceleration", 0, 0.0f, 0);
                        igTableSetupColumn("Peak", 0, 0.0f, 0);
                        igTableHeadersRow();

                        for (int c = 0; c < em->throw_count; c++) {
                            if (em->cyl[c].rod_index < 0) continue;
                            SliderState st;
                            kin_solve(&em->cyl[c].kin, app->crank_angle, app->rpm, &st);
                            double peak = kin_peak_accel_g(&em->cyl[c].kin, app->rpm);

                            igTableNextRow(0, 0.0f);
                            igTableSetColumnIndex(0); igText("%d", c + 1);
                            igTableSetColumnIndex(1); igText("%.1f deg", st.angle_deg);
                            igTableSetColumnIndex(2); igText("%.2f mm", st.pos_mm);
                            igTableSetColumnIndex(3); igText("%.2f mm", st.height_mm);
                            igTableSetColumnIndex(4); igText("%.2f m/s", st.vel_ms);
                            igTableSetColumnIndex(5);
                            igTextColored(fabs(st.accel_g) > 8000.0 ? ivrgb(THEME_RED)
                                        : fabs(st.accel_g) > 4000.0 ? ivrgb(THEME_YELLOW)
                                                                    : ivrgb(THEME_TEXT),
                                          "%.0f g", st.accel_g);
                            igTableSetColumnIndex(6); igText("%.0f g", peak);
                        }
                        igEndTable();
                    }
                }
                igEndTabItem();
            }
            if (igBeginTabItem(ICON_FA_CHART_LINE "  Graphs", NULL, 0)) {
                const EngineModel *em = &app->engine;
                if (em->cyl_count == 0) {
                    igTextDisabled0("Nothing to plot yet: attach a rod to the crankshaft.");
                } else {
                    /* One full four-stroke cycle, sampled every two degrees. */
                    static float pos[GRAPH_SAMPLES], vel[GRAPH_SAMPLES], acc[GRAPH_SAMPLES];
                    float pmin = 1e30f, pmax = -1e30f, vmax = 0.0f, amax = 0.0f;

                    int shown = 0;
                    for (int c = 0; c < em->throw_count && shown < 4; c++) {
                        if (em->cyl[c].rod_index < 0) continue;
                        shown++;

                        for (int i = 0; i < GRAPH_SAMPLES; i++) {
                            double a = 720.0 * (double)i / (double)(GRAPH_SAMPLES - 1);
                            SliderState st;
                            kin_solve(&em->cyl[c].kin, a, app->rpm, &st);
                            pos[i] = (float)st.pos_mm;
                            vel[i] = (float)st.vel_ms;
                            acc[i] = (float)st.accel_g;
                            if (pos[i] < pmin) pmin = pos[i];
                            if (pos[i] > pmax) pmax = pos[i];
                            if (fabsf(vel[i]) > vmax) vmax = fabsf(vel[i]);
                            if (fabsf(acc[i]) > amax) amax = fabsf(acc[i]);
                        }
                        if (vmax < 1e-4f) vmax = 1.0f;
                        if (amax < 1e-4f) amax = 1.0f;

                        char title[64];
                        float w = igGetContentRegionAvail().x / 3.0f - 8.0f;
                        if (w < 120.0f) w = 120.0f;

                        snprintf(title, sizeof(title), "Cylinder %d", c + 1);
                        igSeparatorText(title);

                        igPlotLines_FloatPtr("##pos", pos, GRAPH_SAMPLES, 0,
                                             "position below TDC (mm)", pmin, pmax,
                                             iv2(w, 110.0f), sizeof(float));
                        igSameLine(0.0f, 8.0f);
                        igPlotLines_FloatPtr("##vel", vel, GRAPH_SAMPLES, 0,
                                             "piston speed (m/s)", -vmax, vmax,
                                             iv2(w, 110.0f), sizeof(float));
                        igSameLine(0.0f, 8.0f);
                        igPlotLines_FloatPtr("##acc", acc, GRAPH_SAMPLES, 0,
                                             "acceleration (g)", -amax, amax,
                                             iv2(w, 110.0f), sizeof(float));
                        igTextDisabled0("horizontal axis: 0 to 720 degrees of crankshaft rotation");
                    }
                }
                igEndTabItem();
            }
            if (igBeginTabItem(ICON_FA_FIRE "  Combustion", NULL, 0)) {
                const EngineModel *em = &app->engine;

                if (em->piston_count == 0) {
                    igTextDisabled0("Nothing to combust yet: attach a rod and piston to the crankshaft.");
                    igEndTabItem();
                } else {

                igBeginGroup();
                igSeparatorText("Setup");

                igSetNextItemWidth(220.0f);
                if (igBeginCombo("Fuel", fuel_at(app->fuel_index)->name, 0)) {
                    for (int i = 0; i < fuel_count(); i++) {
                        bool sel = (i == app->fuel_index);
                        if (igSelectable_Bool(fuel_at(i)->name, sel, 0, IV2_ZERO)) app->fuel_index = i;
                        if (sel) igSetItemDefaultFocus();
                    }
                    igEndCombo();
                }
                if (igIsItemHovered(ImGuiHoveredFlags_DelayNormal))
                    igSetTooltip0(fuel_at(app->fuel_index)->note);

                bool spark = (app->ignition_mode == IGN_SPARK);
                if (igRadioButton_Bool("Spark ignition", spark)) app->ignition_mode = IGN_SPARK;
                igSameLine(0.0f, 10.0f);
                if (igRadioButton_Bool("Compression ignition", !spark)) app->ignition_mode = IGN_COMPRESSION;

                igSetNextItemWidth(200.0f);
                bool jetted = app->fitment.spec.fuel.jet_mm > 0.0 && app->fitment.spec.fuel.injector_cc_min <= 0.0;
                igBeginDisabled(jetted);
                igSliderFloat("Lambda", &app->lambda, 0.6f, 1.6f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
                igEndDisabled();
                if (igIsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    igSetTooltip0(jetted ? "The carburettor's main jet and venturi set the mixture."
                                         : "Mixture: 1.0 is chemically correct, above 1 is lean.");
                igSetNextItemWidth(200.0f);
                igSliderFloat(spark ? "Spark advance" : "Injection timing",
                             &app->spark_advance_deg, 0.0f, 50.0f, "%.0f deg BTDC",
                             ImGuiSliderFlags_AlwaysClamp);
                igEndGroup();

                igSameLine(0.0f, 30.0f);

                igBeginGroup();
                igSeparatorText("Conditions");
                igText("Ambient      %.0f C, %.1f kPa, %.0f%% RH, %.0f m",
                       app->atmo.temperature_c, app->atmo.sea_level_pressure_kpa,
                       app->atmo.relative_humidity_pct, app->atmo.altitude_m);
                igText("Local air    %.1f kPa, %.3f kg/m3, %.2f%% O2",
                       app->atmo_now.pressure_kpa, app->atmo_now.density_kg_m3,
                       app->atmo_now.oxygen_fraction * 100.0);
                igText("Block temp   %.0f C", app->block_temp_c);
                igText("Oil friction %.2fx", app->friction_multiplier);
                igTextDisabled0("Set weather and altitude in the Environment panel.");
                igEndGroup();

                igSeparator();

                if (!app->combustion_ready) {
                    igTextDisabled0("Combustion not solved.");
                } else {
                    const CycleResult *cy = &app->cycle;
                    const PerfResult  *pf = &app->perf;

                    igBeginGroup();
                    igSeparatorText("Cycle");
                    igText("Compression      %.2f : 1", em->compression_ratio);
                    igText("Ignited          %s", cy->ignited ? "yes" : "no");
                    if (spark)
                        igText("Ignitability     %.2f", cy->ignitability);
                    else
                        igText("Ignition delay   %.1f deg", cy->ignition_delay_deg);
                    igText("Combustion eff.  %.0f %%", cy->comb_efficiency * 100.0);
                    igText("Peak pressure    %.1f bar @ %.0f deg", cy->peak_p_kpa / 100.0, cy->peak_p_deg);
                    igText("Peak temperature %.0f K", cy->peak_t_k);
                    if (spark) {
                        if (cy->knock_integral >= 1.0)
                            igTextColored(ivrgb(THEME_RED), "Knock integral   %.2f  (KNOCKING)", cy->knock_integral);
                        else
                            igText("Knock integral   %.2f", cy->knock_integral);
                        igText("Octane required  %.0f RON  (fuel is %.0f RON)",
                               cy->octane_required, fuel_at(app->fuel_index)->octane_ron);
                    }
                    igEndGroup();

                    igSameLine(0.0f, 30.0f);

                    igBeginGroup();
                    igSeparatorText("Breathing");
                    const Fitment *fit = &app->fitment;
                    const BreathTrace *br = &app->solution.breath;
                    int have = fit->firing + fit->motored + fit->open;
                    igTextColored(fit->firing == have ? ivrgb(THEME_GREEN) : ivrgb(THEME_RED),
                                  "Firing     %d of %d cylinders", fit->firing, have);
                    if (br->ivc_deg > 0) {
                        igText("Vol. eff.  %6.1f %%", app->solution.ve * 100.0);
                        igText("Manifold   %6.1f kPa", br->manifold_kpa);
                        igText("Backpress. %6.1f kPa", br->back_kpa - app->atmo_now.pressure_kpa);
                        igText("Intake valve peak Mach %.2f", br->peak_in_mach);
                        igText("Lambda     %6.2f", app->solution.lambda);
                    } else {
                        igTextDisabled0("no air is getting through");
                    }
                    igEndGroup();

                    igSameLine(0.0f, 30.0f);

                    igBeginGroup();
                    igSeparatorText("Performance");
                    igText("IMEP net   %6.1f kPa", pf->imep_net_kpa);
                    igText("FMEP       %6.1f kPa", pf->fmep_kpa);
                    igText("BMEP       %6.1f kPa", pf->bmep_kpa);
                    igText("Indicated  %6.1f Nm   %.2f kW", pf->indicated_torque_nm, pf->indicated_power_kw);
                    igText("Brake      %6.1f Nm   %.2f kW  (%.1f hp)",
                           pf->brake_torque_nm, pf->brake_power_kw, pf->brake_power_kw * 1.34102);
                    if (pf->brake_power_kw > 0.05)
                        igText("BSFC       %6.0f g/kWh   (%.1f%% thermal eff.)",
                               pf->bsfc_g_kwh, pf->thermal_efficiency * 100.0);
                    else
                        igTextDisabled0("BSFC       n/a -- no net positive power");
                    igEndGroup();

                    igSpacing();
                    ImVec4 note_col = !cy->ignited ? ivrgb(THEME_RED)
                                    : (spark && cy->knock_integral >= 1.0) ? ivrgb(THEME_YELLOW)
                                    : ivrgb(THEME_GREEN);
                    igPushTextWrapPos(igGetContentRegionAvail().x + igGetCursorPosX());
                    igTextColored(note_col, "%s", cy->note);
                    igPopTextWrapPos();

                    igSeparatorText("Pressure - Volume");
                    draw_pv_diagram(cy, app->crank_angle, 220.0f);
                    igTextDisabled0("the enclosed area is the indicated work done on the piston each cycle");
                }
                igEndTabItem();
                }
            }
            {
                ImGuiTabItemFlags dyno_flags = app->dyno_focus_once ? ImGuiTabItemFlags_SetSelected : 0;
                if (igBeginTabItem(ICON_FA_GAUGE_HIGH "  Dyno", NULL, dyno_flags)) {
                    app->dyno_focus_once = false;

                    igSetNextItemWidth(140.0f);
                    igSliderFloat("min rpm", &app->dyno_rpm_min, 200.0f, 15000.0f, "%.0f",
                                  ImGuiSliderFlags_AlwaysClamp);
                    igSameLine(0.0f, 10.0f);
                    igSetNextItemWidth(140.0f);
                    igSliderFloat("max rpm", &app->dyno_rpm_max, 1000.0f, 30000.0f, "%.0f",
                                  ImGuiSliderFlags_AlwaysClamp);
                    if (app->dyno_rpm_max < app->dyno_rpm_min + 500.0f)
                        app->dyno_rpm_max = app->dyno_rpm_min + 500.0f;

                    igSameLine(0.0f, 16.0f);
                    igBeginDisabled(app->engine.piston_count == 0);
                    if (igButton(ICON_FA_PLAY "  Run Sweep", iv2(140.0f, 0.0f)))
                        app_run_dyno_sweep(app, app->dyno_rpm_min, app->dyno_rpm_max);
                    igEndDisabled();
                    if (app->engine.piston_count == 0)
                        igTextDisabled0("Attach a rod and piston to the crankshaft before sweeping.");

                    if (!app->dyno_ready) {
                        igTextDisabled0("No sweep yet -- press Run Sweep.");
                    } else {
                        const DynoResult *d = &app->dyno;
                        igSeparatorText("Curves");

                        static float torque_buf[DYNO_MAX_POINTS], power_buf[DYNO_MAX_POINTS];
                        float tmin = 1e30f, tmax = -1e30f, pmin = 1e30f, pmax = -1e30f;
                        for (int i = 0; i < d->count; i++) {
                            torque_buf[i] = (float)d->points[i].torque_nm;
                            power_buf[i]  = (float)d->points[i].power_kw;
                            if (torque_buf[i] < tmin) tmin = torque_buf[i];
                            if (torque_buf[i] > tmax) tmax = torque_buf[i];
                            if (power_buf[i] < pmin) pmin = power_buf[i];
                            if (power_buf[i] > pmax) pmax = power_buf[i];
                        }
                        if (tmax - tmin < 1.0f) tmax = tmin + 1.0f;
                        if (pmax - pmin < 1.0f) pmax = pmin + 1.0f;
                        float pad_t = (tmax - tmin) * 0.1f, pad_p = (pmax - pmin) * 0.1f;

                        float w = igGetContentRegionAvail().x * 0.5f - 6.0f;
                        if (w < 160.0f) w = 160.0f;

                        char torque_overlay[64], power_overlay[64];
                        snprintf(torque_overlay, sizeof(torque_overlay), "torque (Nm), peak %.0f @ %.0f rpm",
                                d->points[d->peak_torque_idx].torque_nm, d->points[d->peak_torque_idx].rpm);
                        snprintf(power_overlay, sizeof(power_overlay), "power (kW), peak %.1f @ %.0f rpm",
                                d->points[d->peak_power_idx].power_kw, d->points[d->peak_power_idx].rpm);

                        igPlotLines_FloatPtr("##dyno_torque", torque_buf, d->count, 0, torque_overlay,
                                             tmin - pad_t, tmax + pad_t, iv2(w, 160.0f), sizeof(float));
                        igSameLine(0.0f, 12.0f);
                        igPlotLines_FloatPtr("##dyno_power", power_buf, d->count, 0, power_overlay,
                                             pmin - pad_p, pmax + pad_p, iv2(w, 160.0f), sizeof(float));
                        igTextDisabled("horizontal axis: %.0f to %.0f rpm", d->points[0].rpm, d->points[d->count - 1].rpm);

                        int knocking = 0;
                        for (int i = 0; i < d->count; i++) if (d->points[i].knocking) knocking++;
                        if (knocking > 0)
                            igTextColored(ivrgb(THEME_YELLOW), "%d of %d points across the sweep are knocking.",
                                         knocking, d->count);

                        igSeparatorText("At the sweep's peaks");
                        igText("Peak torque   %.1f Nm at %.0f rpm  (%.0f g/kWh BSFC)",
                               d->points[d->peak_torque_idx].torque_nm, d->points[d->peak_torque_idx].rpm,
                               d->points[d->peak_torque_idx].bsfc_g_kwh);
                        igText("Peak power    %.2f kW  /  %.1f hp  at %.0f rpm",
                               d->points[d->peak_power_idx].power_kw,
                               d->points[d->peak_power_idx].power_kw * 1.34102,
                               d->points[d->peak_power_idx].rpm);
                    }
                    igEndTabItem();
                }
            }
            if (igBeginTabItem(ICON_FA_TRIANGLE_EXCLAMATION "  Warnings", NULL, 0)) {
                int count = 0;

                if (app->failed) {
                    igTextColored(ivrgb(THEME_RED), "Cylinder %d let go: the rod's stress exceeded its "
                                  "material's yield. Reset the simulation to repair it.",
                                  app->fail_cylinder + 1);
                    count++;
                }

                if (app->valve_dropped) {
                    igTextColored(ivrgb(THEME_RED), "%s",
                                  "Blown up: it revved past where the springs can shut the valves, and a piston "
                                  "hit one. Reset the simulation to repair it, then turn the rev limiter on or "
                                  "fit stiffer springs.");
                    count++;
                }
                if (app->speed_mode == SPEED_FREE && app->engine.has_crank) {
                    if (drive_find_on_crank(&app->scene, &app->engine, "flywheel") < 0) {
                        igTextColored(ivrgb(THEME_YELLOW), "%s",
                                      "No flywheel on the crank: the starter has no ring gear to turn, and there "
                                      "is little momentum to carry the pistons over compression.");
                        count++;
                    }
                    if (app->clutch_nm > 0.0 && app->load_nm > app->clutch_nm) {
                        igTextColored(ivrgb(THEME_YELLOW), "The clutch slips: it can hold %.0f Nm and the load is "
                                      "%.0f. Fit a bigger one, more plates or a stronger clamp.",
                                      app->clutch_nm, app->load_nm);
                        count++;
                    }
                }

                if (app->hydrolocked) {
                    igTextColored(ivrgb(THEME_RED), "%s",
                                  "Hydrolocked: rain got into an exposed, unconnected intake opening and "
                                  "stalled the engine. Reset the simulation to clear it, and either seal that "
                                  "intake, aim it away from straight up, or turn the rain off.");
                    count++;
                } else if (scene_intake_exposed_to_rain(&app->scene) && app->weather.rain_intensity > 0.05f) {
                    igTextColored(ivrgb(THEME_YELLOW), "%s",
                                  "An unconnected intake opening faces upward while it is raining: water "
                                  "ingestion is accumulating.");
                    count++;
                }

                if (thermal_hard_start(app->block_temp_c)) {
                    igTextColored(ivrgb(THEME_YELLOW), "%s",
                                  "Block is cold enough that the oil is thick: expect a slow, hard start.");
                    count++;
                }

                if (app->seized) {
                    igTextColored(ivrgb(THEME_RED), "%s",
                                  "Seized: it got so hot that the oil film failed and the pistons stuck in "
                                  "their bores. Reset the simulation to repair it, then fit a bigger radiator "
                                  "or work it less hard.");
                    count++;
                } else if (app->block_temp_c > THERMAL_OVERHEAT_C) {
                    igTextColored(ivrgb(THEME_RED), "Overheating: block is at %.0f C and seizes at %.0f C.",
                                  app->block_temp_c, THERMAL_SEIZE_C);
                    count++;
                }

                if (app->combustion_ready && app->solution.weak_spark) {
                    igTextColored(ivrgb(THEME_RED), "%s", app->solution.dead.note);
                    count++;
                }
                if (app->combustion_ready && app->solution.fuel_limited) {
                    igTextColored(ivrgb(THEME_YELLOW), "Running lean (lambda %.2f): the pump and injectors "
                                  "cannot deliver enough fuel at this speed.", app->solution.lambda);
                    count++;
                }

                /* Everything else -- rod/stroke ratio, piston-to-head
                 * clearance, fuel and ignition presence, peak piston
                 * acceleration -- comes from the same validity checklist a
                 * builder would actually run, recomputed every frame. */
                for (int i = 0; i < app->validity.count; i++) {
                    const ValidityIssue *is = &app->validity.issues[i];
                    if (is->severity == VALID_OK) continue;
                    igTextColored(is->severity == VALID_ERROR ? ivrgb(THEME_RED) : ivrgb(THEME_YELLOW),
                                  "%s", is->message);
                    count++;
                }

                if (count == 0) igTextColored(ivrgb(THEME_GREEN), "%s", "No warnings.");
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

        igSeparatorText("Building");
        igBulletText("%s", "Drag a part from the Part Library onto the viewport to place it");
        igBulletText("%s", "Drag it near a compatible mount point and it snaps into place");
        igBulletText("%s", "Click to select; the Inspector's sliders edit the selected part live");
        igBulletText("%s", "Shift-click to add parts to the selection -- the handles move all of them");
        igBulletText("%s", "Dragging an attached part pulls it off once it is clear of its mount; "
                           "let go before that and it snaps back on");
        igBulletText("%s", "W: move tool   E: rotate tool");
        igBulletText("%s", MOD "+D: duplicate   Del: delete   " MOD "+A: select all");
        igBulletText("%s", MOD "+Z / " MOD "+Shift+Z: undo / redo");

        igSeparatorText("Simulation");
        igBulletText("%s", "Space: run / pause");
        igBulletText("%s", "I: start or switch off the engine   Hold R: floor the throttle");
        igBulletText("%s", "Throttle, load and flywheel decide the speed. Load it past what it can pull "
                           "and it stalls; rev it with the limiter off and the valves float until it blows");
        igBulletText("%s", "The padlock holds the crank at a set rpm instead, like a test bench");
        igBulletText("%s", ".: advance a single step");
        igBulletText("%s", MOD "+R: reset back to the start of the cycle");
        igBulletText("%s", "The Environment panel's weather sliders feed real physics: power, block "
                           "temperature, friction and hard-start behaviour all respond to them");

        igSeparatorText("Overlays and analysis");
        igBulletText("%s", "Inspector > Viewport: heat map / stress overlay, cutaway, exploded view");
        igBulletText("%s", "Simulation Output > Readout: vibration (balance) and validity (green/yellow/red)");
        igBulletText("%s", "Over-stressing a rod breaks it -- Reset repairs it");
        igBulletText("%s", "Simulate > Dyno Sweep plots torque and power across an rpm range");
        igBulletText("%s", "The speaker icon in the toolbar mutes the exhaust note");

        igSeparatorText("Projects and export");
        igBulletText("%s", MOD "+N / " MOD "+O: new / open project");
        igBulletText("%s", MOD "+S / " MOD "+Shift+S: save / save as");
        igBulletText("%s", "File > Generate Engine Case sizes a case around the built assembly");
        igBulletText("%s", "File > Export renders an OpenSCAD (.scad) file and, via a real OpenSCAD "
                           "install, an STL -- or dumps crank-angle data to CSV");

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

/* ------------------------------------------------- file dialog / case gen */

static void draw_error_modal(AppState *app)
{
    if (app->show_error_modal) {
        igOpenPopup_Str(app->error_title, 0);
        app->show_error_modal = false;
    }
    ImGuiViewport *vp = igGetMainViewport();
    igSetNextWindowPos(iv2(vp->Pos.x + vp->Size.x * 0.5f, vp->Pos.y + vp->Size.y * 0.5f),
                       ImGuiCond_Appearing, iv2(0.5f, 0.5f));
    igSetNextWindowSizeConstraints(iv2(280.0f, 0.0f), iv2(640.0f, 480.0f), NULL, NULL);
    if (igBeginPopupModal(app->error_title, NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
        igPushTextWrapPos(560.0f);
        igTextWrapped0(app->error_message);
        igPopTextWrapPos();
        igSpacing();
        if (igButton("Close", iv2(120.0f, 0.0f))) igCloseCurrentPopup();
        igEndPopup();
    }
}

static void draw_file_dialog(AppState *app)
{
    if (!app->file_dialog.open) return;
    char path[1024];
    if (file_dialog_draw(&app->file_dialog, path, sizeof(path))) {
        app_handle_file_dialog_result(app, path);
    } else if (!app->file_dialog.open) {
        /* Backed out of the dialog, so whatever was waiting on it is off too. */
        app->file_dialog_action = FILE_ACTION_NONE;
        app_discard_cancel(app);
    }
}

static void draw_discard_modal(AppState *app)
{
    const char *title = "Unsaved Changes";
    if (app->show_discard_modal) {
        igOpenPopup_Str(title, 0);
        app->show_discard_modal = false;
    }
    ImGuiViewport *vp = igGetMainViewport();
    igSetNextWindowPos(iv2(vp->Pos.x + vp->Size.x * 0.5f, vp->Pos.y + vp->Size.y * 0.5f),
                       ImGuiCond_Appearing, iv2(0.5f, 0.5f));
    if (igBeginPopupModal(title, NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
        igText("Save your changes to \"%s\" first?", app->scene.name);
        igTextDisabled0("They will be lost otherwise.");
        igSpacing();
        if (igButton("Save", iv2(120.0f, 0.0f))) {
            igCloseCurrentPopup();
            app_discard_save(app);
        }
        igSameLine(0.0f, 8.0f);
        if (igButton("Don't Save", iv2(120.0f, 0.0f))) {
            igCloseCurrentPopup();
            app_discard_proceed(app);
        }
        igSameLine(0.0f, 8.0f);
        if (igButton("Cancel", iv2(120.0f, 0.0f))) {
            igCloseCurrentPopup();
            app_discard_cancel(app);
        }
        igEndPopup();
    }
}

static void draw_case_gen_modal(AppState *app)
{
    if (app->show_case_gen_modal) {
        igOpenPopup_Str("Generate Engine Case", 0);
        app->show_case_gen_modal = false;
    }
    ImGuiViewport *vp = igGetMainViewport();
    igSetNextWindowPos(iv2(vp->Pos.x + vp->Size.x * 0.5f, vp->Pos.y + vp->Size.y * 0.5f),
                       ImGuiCond_Appearing, iv2(0.5f, 0.5f));
    if (igBeginPopupModal("Generate Engine Case", NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
        igTextWrapped0("Sweeps the piston and rod motion through a full 720 degree cycle, unions it "
                       "with the block and head, and wraps a shelled case around the result with "
                       "this much clearance to spare on every side.");
        igSpacing();
        float lo = 2.0f, hi = 60.0f;
        igSetNextItemWidth(220.0f);
        igSliderScalar("Clearance (mm)", ImGuiDataType_Float, &app->case_gen_clearance_mm, &lo, &hi, "%.0f", 0);
        igSpacing();
        if (igButton("Generate", iv2(120.0f, 0.0f))) {
            app_generate_case(app, app->case_gen_clearance_mm);
            igCloseCurrentPopup();
        }
        igSameLine(0.0f, 8.0f);
        if (igButton("Cancel", iv2(120.0f, 0.0f))) igCloseCurrentPopup();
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
    panel_environment(app);
    panel_sim_output(app);
    panel_help(app);
    draw_about(app);
    draw_discard_modal(app);
    draw_error_modal(app);
    draw_file_dialog(app);
    draw_case_gen_modal(app);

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
