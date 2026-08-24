/* project.h -- save/load a project as JSON, via GUI file dialogs only.
 *
 * The file is the same JSON cJSON already prints for settings.json, just
 * describing a Scene and the operating point around it (fuel, ignition,
 * rpm, weather) instead of window geometry. The user is never expected to
 * open it by hand -- part parameters are written generically by their
 * catalogue `key` (see part_defs.h), not by field offset, so a project
 * saved today still loads once new params are added to a part later.
 */
#ifndef ENGINR_PROJECT_H
#define ENGINR_PROJECT_H

#include <stdbool.h>

struct AppState;

/* Writes the current scene and operating point to `path`. */
bool project_save(const struct AppState *app, const char *path);

/* Replaces the scene and operating point with what `path` describes.
 * Leaves `app` untouched and returns false on any malformed input, rather
 * than loading it partway. Does not touch the undo stack, sim transport
 * state or window/panel settings -- the caller resets those the same way
 * app_new_project() and app_load_preset() already do. */
bool project_load(struct AppState *app, const char *path);

#endif
