#include "app/project.h"
#include "app/app.h"
#include "sim/fuel.h"

#include "cJSON.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PROJECT_MAGIC "enginr_project"
#define PROJECT_VERSION 1

/* ------------------------------------------------------------------ save */

static cJSON *json_vec3(Vector3 v)
{
    cJSON *a = cJSON_CreateArray();
    cJSON_AddItemToArray(a, cJSON_CreateNumber(v.x));
    cJSON_AddItemToArray(a, cJSON_CreateNumber(v.y));
    cJSON_AddItemToArray(a, cJSON_CreateNumber(v.z));
    return a;
}

static cJSON *json_part(const PartInstance *p)
{
    const PartDef *d = part_inst_def(p);
    cJSON *jp = cJSON_CreateObject();
    cJSON_AddStringToObject(jp, "def", d ? d->id : "");
    cJSON_AddNumberToObject(jp, "uid", p->uid);
    cJSON_AddStringToObject(jp, "name", p->name);
    cJSON_AddItemToObject(jp, "pos", json_vec3(p->pos));
    cJSON_AddItemToObject(jp, "rot", json_vec3(p->rot));

    cJSON *params = cJSON_CreateObject();
    if (d) {
        for (int i = 0; i < d->param_count; i++)
            cJSON_AddNumberToObject(params, d->params[i].key, part_inst_param(p, i));
    }
    cJSON_AddItemToObject(jp, "params", params);

    cJSON *link = cJSON_CreateObject();
    cJSON_AddNumberToObject(link, "parent_uid",        p->link.parent_uid);
    cJSON_AddNumberToObject(link, "parent_mount_def",  p->link.parent_mount_def);
    cJSON_AddNumberToObject(link, "parent_mount_copy", p->link.parent_mount_copy);
    cJSON_AddNumberToObject(link, "my_mount_def",      p->link.my_mount_def);
    cJSON_AddNumberToObject(link, "my_mount_copy",     p->link.my_mount_copy);
    cJSON_AddItemToObject(jp, "link", link);

    return jp;
}

bool project_save(const AppState *app, const char *path)
{
    const Scene *s = &app->scene;

    cJSON *root = cJSON_CreateObject();
    if (!root) return false;

    cJSON_AddStringToObject(root, "magic", PROJECT_MAGIC);
    cJSON_AddNumberToObject(root, "version", PROJECT_VERSION);
    cJSON_AddStringToObject(root, "name", s->name);

    /* Operating point: what the combustion/environment model was set to,
     * so re-opening the project drops the user right back where they were
     * rather than at app_init()'s defaults. */
    const FuelInfo *fuel = fuel_at(app->fuel_index);
    cJSON_AddStringToObject(root, "fuel", fuel ? fuel->id : "gasoline");
    cJSON_AddStringToObject(root, "ignition", app->ignition_mode == IGN_SPARK ? "spark" : "compression");
    cJSON_AddNumberToObject(root, "lambda", app->lambda);
    cJSON_AddNumberToObject(root, "spark_advance_deg", app->spark_advance_deg);
    cJSON_AddNumberToObject(root, "rpm", app->rpm);
    cJSON_AddBoolToObject(root, "hold_rpm", app->speed_mode == SPEED_HELD);
    cJSON_AddNumberToObject(root, "idle_rpm", app->idle_rpm);
    cJSON_AddBoolToObject(root, "limiter_on", app->limiter_on);
    cJSON_AddNumberToObject(root, "limiter_rpm", app->limiter_rpm);

    cJSON *atmo = cJSON_CreateObject();
    cJSON_AddNumberToObject(atmo, "temperature_c", app->atmo.temperature_c);
    cJSON_AddNumberToObject(atmo, "sea_level_pressure_kpa", app->atmo.sea_level_pressure_kpa);
    cJSON_AddNumberToObject(atmo, "altitude_m", app->atmo.altitude_m);
    cJSON_AddNumberToObject(atmo, "relative_humidity_pct", app->atmo.relative_humidity_pct);
    cJSON_AddItemToObject(root, "atmosphere", atmo);

    cJSON *weather = cJSON_CreateObject();
    cJSON_AddNumberToObject(weather, "sun", app->weather.sun_intensity);
    cJSON_AddNumberToObject(weather, "rain", app->weather.rain_intensity);
    cJSON_AddNumberToObject(weather, "snow", app->weather.snow_intensity);
    cJSON_AddNumberToObject(weather, "wind", app->weather.wind_speed_ms);
    cJSON_AddItemToObject(root, "weather", weather);

    cJSON *parts = cJSON_CreateArray();
    for (int i = 0; i < s->count; i++)
        cJSON_AddItemToArray(parts, json_part(&s->parts[i]));
    cJSON_AddItemToObject(root, "parts", parts);

    char *txt = cJSON_Print(root);
    cJSON_Delete(root);
    if (!txt) return false;

    /* Write beside the real file and swap it in only once every byte is down,
     * so a full disk or a crash cannot eat the last good save. */
    char tmp[1100];
    int len = snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    if (len < 0 || len >= (int)sizeof(tmp)) { free(txt); return false; }

    FILE *f = fopen(tmp, "wb");
    if (!f) { free(txt); return false; }
    bool ok = fputs(txt, f) >= 0;
    if (fclose(f) != 0) ok = false;
    free(txt);
#if defined(_WIN32)
    if (ok) remove(path);              /* rename() will not replace a file there */
#endif
    if (ok && rename(tmp, path) != 0) ok = false;
    if (!ok) remove(tmp);
    return ok;
}

/* ------------------------------------------------------------------ load */

static double jnum(const cJSON *obj, const char *key, double fallback)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    return cJSON_IsNumber(it) ? it->valuedouble : fallback;
}

static const char *jstr(const cJSON *obj, const char *key, const char *fallback)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    return cJSON_IsString(it) ? it->valuestring : fallback;
}

static Vector3 jvec3(const cJSON *obj, const char *key, Vector3 fallback)
{
    const cJSON *a = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsArray(a) || cJSON_GetArraySize(a) != 3) return fallback;
    return (Vector3){
        (float)cJSON_GetArrayItem(a, 0)->valuedouble,
        (float)cJSON_GetArrayItem(a, 1)->valuedouble,
        (float)cJSON_GetArrayItem(a, 2)->valuedouble
    };
}

/* Builds one instance from its JSON object. Returns false (leaving `out`
 * untouched) if `def` names a part that no longer exists in the catalogue,
 * so a corrupt or foreign file cannot half-populate the scene. */
static bool parse_part(const cJSON *jp, PartInstance *out, unsigned *old_uid)
{
    const char *def_id = jstr(jp, "def", NULL);
    int di = def_id ? part_def_index(def_id) : -1;
    if (di < 0) return false;

    part_inst_init(out, di);
    *old_uid = (unsigned)jnum(jp, "uid", 0);
    snprintf(out->name, sizeof(out->name), "%s", jstr(jp, "name", part_inst_def(out)->name));
    out->pos = jvec3(jp, "pos", out->pos);
    out->rot = jvec3(jp, "rot", out->rot);

    const cJSON *params = cJSON_GetObjectItemCaseSensitive(jp, "params");
    if (cJSON_IsObject(params)) {
        const PartDef *d = part_inst_def(out);
        for (int i = 0; i < d->param_count; i++) {
            const cJSON *v = cJSON_GetObjectItemCaseSensitive(params, d->params[i].key);
            if (cJSON_IsNumber(v)) part_inst_set_param(out, i, (float)v->valuedouble);
        }
    }

    const cJSON *link = cJSON_GetObjectItemCaseSensitive(jp, "link");
    if (cJSON_IsObject(link)) {
        /* parent_uid is remapped by the caller once every part has been
         * added and its *new* uid is known; store the raw file value here
         * for now (0 means "no parent", same as a fresh part.link). */
        out->link.parent_uid        = (unsigned)jnum(link, "parent_uid", 0);
        out->link.parent_mount_def  = (int)jnum(link, "parent_mount_def", -1);
        out->link.parent_mount_copy = (int)jnum(link, "parent_mount_copy", 0);
        out->link.my_mount_def      = (int)jnum(link, "my_mount_def", -1);
        out->link.my_mount_copy     = (int)jnum(link, "my_mount_copy", 0);
    }
    return true;
}

bool project_load(AppState *app, const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;

    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len <= 0 || len > (16 << 20)) { fclose(f); return false; }

    char *buf = (char *)malloc((size_t)len + 1);
    if (!buf) { fclose(f); return false; }
    size_t got = fread(buf, 1, (size_t)len, f);
    fclose(f);
    buf[got] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) return false;

    const char *magic = jstr(root, "magic", NULL);
    if (!magic || strcmp(magic, PROJECT_MAGIC) != 0) { cJSON_Delete(root); return false; }

    /* A file from a newer version may mean things this one would misread. */
    if (jnum(root, "version", 1) > PROJECT_VERSION) { cJSON_Delete(root); return false; }

    const cJSON *jparts = cJSON_GetObjectItemCaseSensitive(root, "parts");
    if (!cJSON_IsArray(jparts)) { cJSON_Delete(root); return false; }
    int n = cJSON_GetArraySize(jparts);
    if (n > SCENE_MAX_PARTS) { cJSON_Delete(root); return false; }

    /* Parse into a scratch scene first so a malformed file cannot leave
     * `app` half-loaded. */
    Scene work;
    scene_init(&work);
    snprintf(work.name, sizeof(work.name), "%s", jstr(root, "name", "Untitled"));

    unsigned old_uid[SCENE_MAX_PARTS];
    for (int i = 0; i < n; i++) {
        PartInstance p;
        if (!parse_part(cJSON_GetArrayItem(jparts, i), &p, &old_uid[i])) {
            cJSON_Delete(root);
            return false;
        }
        int idx = scene_add_instance(&work, &p);
        if (idx < 0) { cJSON_Delete(root); return false; }
    }

    /* Second pass: remap each part's link.parent_uid from the uid it had
     * *in the file* to the uid scene_add_instance actually assigned it,
     * now that every part has one. A parent_uid of 0 (no parent) or one
     * that matches nothing in the file is left as 0 -- an orphaned joint
     * is a free part, not a crash. */
    for (int i = 0; i < n; i++) {
        unsigned want = work.parts[i].link.parent_uid;
        if (want == 0) continue;
        unsigned resolved = 0;
        for (int j = 0; j < n; j++) {
            if (old_uid[j] == want) { resolved = work.parts[j].uid; break; }
        }
        work.parts[i].link.parent_uid = resolved;
    }
    scene_resolve_links(&work);

    /* Everything parsed: now it is safe to commit into the real app. */
    app_clear_failure(app);     /* the broken rod belongs to the old scene */
    app->scene = work;
    snprintf(app->scene.path, sizeof(app->scene.path), "%s", path);

    int fi = fuel_index(jstr(root, "fuel", "gasoline"));
    app->fuel_index = (fi >= 0) ? fi : 0;
    app->ignition_mode = (strcmp(jstr(root, "ignition", "spark"), "compression") == 0)
                        ? IGN_COMPRESSION : IGN_SPARK;
    app->lambda                = (float)jnum(root, "lambda", 1.0);
    app->spark_advance_deg     = (float)jnum(root, "spark_advance_deg", 10.0);
    app->rpm                   = (float)jnum(root, "rpm", 3000.0);
    app->idle_rpm              = (float)jnum(root, "idle_rpm", 850.0);
    app->limiter_rpm           = (float)jnum(root, "limiter_rpm", 6500.0);
    app->limiter_on            = !cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(root, "limiter_on"));
    app->speed_mode            = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(root, "hold_rpm")) ? SPEED_HELD : SPEED_FREE;

    const cJSON *atmo = cJSON_GetObjectItemCaseSensitive(root, "atmosphere");
    if (cJSON_IsObject(atmo)) {
        app->atmo.temperature_c          = jnum(atmo, "temperature_c", app->atmo.temperature_c);
        app->atmo.sea_level_pressure_kpa = jnum(atmo, "sea_level_pressure_kpa", app->atmo.sea_level_pressure_kpa);
        app->atmo.altitude_m             = jnum(atmo, "altitude_m", app->atmo.altitude_m);
        app->atmo.relative_humidity_pct  = jnum(atmo, "relative_humidity_pct", app->atmo.relative_humidity_pct);
    }
    const cJSON *weather = cJSON_GetObjectItemCaseSensitive(root, "weather");
    if (cJSON_IsObject(weather)) {
        app->weather.sun_intensity  = (float)jnum(weather, "sun",  app->weather.sun_intensity);
        app->weather.rain_intensity = (float)jnum(weather, "rain", app->weather.rain_intensity);
        app->weather.snow_intensity = (float)jnum(weather, "snow", app->weather.snow_intensity);
        app->weather.wind_speed_ms  = (float)jnum(weather, "wind", app->weather.wind_speed_ms);
    }

    app_engine_at_rest(app);    /* a different engine is not already running */

    cJSON_Delete(root);
    app_mark_saved(app);
    return true;
}
