#include "app/settings.h"
#include "app/paths.h"

#include "cJSON.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SETTINGS_FILE "settings.json"

void settings_defaults(AppSettings *s)
{
    memset(s, 0, sizeof(*s));
    s->window_w = 1600;
    s->window_h = 950;
    s->maximized = false;
    s->view_mode = 0;
    s->panel_part_library = true;
    s->panel_inspector    = true;
    s->panel_sim_output   = true;
    s->panel_environment  = true;
    s->panel_help         = false;
    s->show_grid = true;
    s->show_axes = true;
    s->layout_valid = false;
}

static bool json_bool(const cJSON *root, const char *key, bool fallback)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(root, key);
    return cJSON_IsBool(it) ? cJSON_IsTrue(it) : fallback;
}

static int json_int(const cJSON *root, const char *key, int fallback)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(root, key);
    return cJSON_IsNumber(it) ? (int)it->valuedouble : fallback;
}

bool settings_load(AppSettings *s)
{
    settings_defaults(s);

    FILE *f = fopen(paths_config_file(SETTINGS_FILE), "rb");
    if (!f) return false;

    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len <= 0 || len > (1 << 20)) { fclose(f); return false; }

    char *buf = (char *)malloc((size_t)len + 1);
    if (!buf) { fclose(f); return false; }
    size_t got = fread(buf, 1, (size_t)len, f);
    fclose(f);
    buf[got] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) return false;

    s->window_w  = json_int(root, "window_w", s->window_w);
    s->window_h  = json_int(root, "window_h", s->window_h);
    s->maximized = json_bool(root, "maximized", s->maximized);
    s->view_mode = json_int(root, "view_mode", s->view_mode);

    s->panel_part_library = json_bool(root, "panel_part_library", true);
    s->panel_inspector    = json_bool(root, "panel_inspector", true);
    s->panel_sim_output   = json_bool(root, "panel_sim_output", true);
    s->panel_environment  = json_bool(root, "panel_environment", true);
    s->panel_help         = json_bool(root, "panel_help", false);

    s->show_grid = json_bool(root, "show_grid", true);
    s->show_axes = json_bool(root, "show_axes", true);
    s->layout_valid = json_bool(root, "layout_valid", false);

    cJSON_Delete(root);

    if (s->window_w < 640)  s->window_w = 640;
    if (s->window_h < 480)  s->window_h = 480;
    if (s->view_mode < 0 || s->view_mode > 1) s->view_mode = 0;
    return true;
}

bool settings_save(const AppSettings *s)
{
    cJSON *root = cJSON_CreateObject();
    if (!root) return false;

    cJSON_AddNumberToObject(root, "window_w", s->window_w);
    cJSON_AddNumberToObject(root, "window_h", s->window_h);
    cJSON_AddBoolToObject(root, "maximized", s->maximized);
    cJSON_AddNumberToObject(root, "view_mode", s->view_mode);
    cJSON_AddBoolToObject(root, "panel_part_library", s->panel_part_library);
    cJSON_AddBoolToObject(root, "panel_inspector", s->panel_inspector);
    cJSON_AddBoolToObject(root, "panel_sim_output", s->panel_sim_output);
    cJSON_AddBoolToObject(root, "panel_environment", s->panel_environment);
    cJSON_AddBoolToObject(root, "panel_help", s->panel_help);
    cJSON_AddBoolToObject(root, "show_grid", s->show_grid);
    cJSON_AddBoolToObject(root, "show_axes", s->show_axes);
    cJSON_AddBoolToObject(root, "layout_valid", s->layout_valid);

    char *txt = cJSON_Print(root);
    cJSON_Delete(root);
    if (!txt) return false;

    FILE *f = fopen(paths_config_file(SETTINGS_FILE), "wb");
    if (!f) { free(txt); return false; }
    fputs(txt, f);
    fclose(f);
    free(txt);
    return true;
}
