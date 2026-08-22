#include "ui/ui.h"
#include "ui/imgui_c.h"
#include "ui/theme.h"
#include "app/app.h"
#include "app/paths.h"
#include "parts/part_inst.h"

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
        if (igMenuItem_Bool("New Project", MOD "+N", false, true)) app_new_project(app);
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
                igText("Selected     %d", scene_selection_count(&app->scene));
                double mass = 0.0;
                for (int i = 0; i < app->scene.count; i++) mass += part_inst_mass(&app->scene.parts[i]);
                igText("Total mass   %.2f kg", mass);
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
