/* ui.h -- all Dear ImGui panels for Enginr. */
#ifndef ENGINR_UI_H
#define ENGINR_UI_H

#include <stdbool.h>

struct AppState;

/* Adds the UI font. Call between rlImGuiBeginInitImGui() and
 * rlImGuiEndInitImGui() so Font Awesome merges into it. */
void ui_load_fonts(void);

/* Called once after the ImGui context exists. */
void ui_init(struct AppState *app);

/* Submits the whole ImGui frame. Must run between rlImGuiBegin/rlImGuiEnd.
 * Side effect: fills app->viewport with the central dock node rectangle. */
void ui_draw(struct AppState *app);

#endif

/* True while a text field / ImGui widget owns the keyboard. */
bool ui_wants_keyboard(void);
