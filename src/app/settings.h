/* settings.h -- app-owned persistent state (window size, panel visibility).
 *
 * The user never edits this file by hand; every value behind it is reachable
 * from the GUI. Panel *positions* live in ImGui's own ini next to it. */
#ifndef ENGINR_SETTINGS_H
#define ENGINR_SETTINGS_H

#include <stdbool.h>

typedef struct AppSettings {
    int  window_w, window_h;
    bool maximized;
    int  view_mode;              /* 0 = 3D, 1 = 2D */

    bool panel_part_library;
    bool panel_inspector;
    bool panel_sim_output;
    bool panel_environment;
    bool panel_help;

    bool show_grid;
    bool show_axes;

    bool layout_valid;           /* false -> rebuild the default dock layout */
} AppSettings;

void settings_defaults(AppSettings *s);
bool settings_load(AppSettings *s);      /* false if no file yet */
bool settings_save(const AppSettings *s);

#endif
