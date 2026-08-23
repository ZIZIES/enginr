/* Enginr -- design, simulate and stress-test internal combustion engines. */
#include "app/app.h"
#include "app/settings.h"
#include "app/selftest.h"
#include "app/presets.h"
#include "ui/ui.h"
#include "ui/imgui_c.h"
#include "sim/engine.h"
#include "sim/cycle.h"
#include "sim/perf.h"
#include "sim/fuel.h"

#include "raylib.h"
#include "raymath.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

typedef struct CliOptions {
    const char *preset;
    const char *place;        /* comma separated part ids */
    const char *shot;
    int         shot_frames;
    double      angle;        /* < 0 means "leave at zero" */
    float       rpm;
    bool        run;
    bool        report;
    bool        selftest;
    bool        help;

    /* Combustion, all optional -- unset means "use the app default". */
    const char *fuel;
    const char *ignition;      /* "spark" or "compression" */
    float       lambda;
    float       ve;
    float       advance;
    float       ambient_c;
    float       ambient_kpa;
    float       humidity;
    float       altitude_m;
} CliOptions;

static void print_help(void)
{
    printf(
"Enginr " ENGINR_VERSION "\n"
"\n"
"  enginr                          open the workspace\n"
"  enginr --preset <id>            start from a preset engine\n"
"  enginr --place a,b,c            drop parts in, connecting each to the last\n"
"  enginr --rpm <n>                crankshaft speed\n"
"  enginr --angle <deg>            hold the crank at a fixed angle\n"
"  enginr --run                    start the simulation immediately\n"
"  enginr --report                 print the assembly and its numbers, no window\n"
"  enginr --shot <file.png>        render a few frames to a PNG and exit\n"
"  enginr --shot-frames <n>        how many frames to render first (default 20)\n"
"  enginr --selftest               run the headless checks\n"
"  enginr --fuel <id>              fuel for the combustion model (default gasoline)\n"
"  enginr --ignition spark|compression\n"
"  enginr --lambda <n>             mixture, 1.0 = chemically correct\n"
"  enginr --ve <n>                 volumetric efficiency, 0..1.2\n"
"  enginr --advance <deg>          spark advance / injection timing\n"
"  enginr --ambient-c <n>          ambient air temperature, C\n"
"  enginr --ambient-kpa <n>        sea-level barometric pressure, kPa\n"
"  enginr --humidity <pct>         relative humidity, 0..100\n"
"  enginr --altitude <m>           engine altitude, metres\n"
"\n"
"fuels:\n");
    for (int i = 0; i < fuel_count(); i++)
        printf("  %-14s %s\n", fuel_at(i)->id, fuel_at(i)->name);
    printf(
"\n"
"presets:\n");
    for (int i = 0; i < preset_count(); i++)
        printf("  %-14s %s\n", preset_at(i)->id, preset_at(i)->name);
    printf("\n");
}

static CliOptions parse_args(int argc, char **argv)
{
    CliOptions o = { 0 };
    o.shot_frames = 20;
    o.angle = -1.0;
    o.rpm = -1.0f;
    o.lambda = -1.0f;
    o.ve = -1.0f;
    o.advance = -1e9f;
    o.ambient_c = -1e9f;
    o.ambient_kpa = -1.0f;
    o.humidity = -1.0f;
    o.altitude_m = -1e9f;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if      (strcmp(a, "--preset") == 0 && i + 1 < argc)      o.preset = argv[++i];
        else if (strcmp(a, "--place") == 0 && i + 1 < argc)       o.place = argv[++i];
        else if (strcmp(a, "--shot") == 0 && i + 1 < argc)        o.shot = argv[++i];
        else if (strcmp(a, "--shot-frames") == 0 && i + 1 < argc) o.shot_frames = atoi(argv[++i]);
        else if (strcmp(a, "--angle") == 0 && i + 1 < argc)       o.angle = atof(argv[++i]);
        else if (strcmp(a, "--rpm") == 0 && i + 1 < argc)         o.rpm = (float)atof(argv[++i]);
        else if (strcmp(a, "--run") == 0)                         o.run = true;
        else if (strcmp(a, "--report") == 0)                      o.report = true;
        else if (strcmp(a, "--selftest") == 0)                    o.selftest = true;
        else if (strcmp(a, "--fuel") == 0 && i + 1 < argc)        o.fuel = argv[++i];
        else if (strcmp(a, "--ignition") == 0 && i + 1 < argc)    o.ignition = argv[++i];
        else if (strcmp(a, "--lambda") == 0 && i + 1 < argc)      o.lambda = (float)atof(argv[++i]);
        else if (strcmp(a, "--ve") == 0 && i + 1 < argc)          o.ve = (float)atof(argv[++i]);
        else if (strcmp(a, "--advance") == 0 && i + 1 < argc)     o.advance = (float)atof(argv[++i]);
        else if (strcmp(a, "--ambient-c") == 0 && i + 1 < argc)   o.ambient_c = (float)atof(argv[++i]);
        else if (strcmp(a, "--ambient-kpa") == 0 && i + 1 < argc) o.ambient_kpa = (float)atof(argv[++i]);
        else if (strcmp(a, "--humidity") == 0 && i + 1 < argc)    o.humidity = (float)atof(argv[++i]);
        else if (strcmp(a, "--altitude") == 0 && i + 1 < argc)    o.altitude_m = (float)atof(argv[++i]);
        else if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) o.help = true;
        else TraceLog(LOG_WARNING, "unrecognised option: %s", a);
    }
    return o;
}

/* Fills `s` from the command line. Needs no window. */
static void build_scene_from_cli(Scene *s, const CliOptions *o)
{
    if (o->preset) {
        int pi = preset_index(o->preset);
        if (pi < 0) TraceLog(LOG_WARNING, "unknown preset: %s", o->preset);
        else        preset_build(s, pi);
    }

    if (o->place) {
        /* Drop each part in and connect it to whatever compatible mount is
         * already there. Good enough to open onto a rough assembly. */
        char buf[512];
        snprintf(buf, sizeof(buf), "%s", o->place);
        for (char *tok = strtok(buf, ","); tok; tok = strtok(NULL, ",")) {
            int di = part_def_index(tok);
            if (di < 0) { TraceLog(LOG_WARNING, "unknown part id: %s", tok); continue; }
            PartInstance p;
            part_inst_init(&p, di);
            SnapResult sr = scene_find_snap(s, &p, -1, 1.0e6f);
            if (sr.found) p.pos = Vector3Add(p.pos, sr.offset);
            int idx = scene_add_instance(s, &p);
            if (idx >= 0 && sr.found) scene_link(s, idx, &sr);
        }
        scene_resolve_links(s);
    }
}

/* Applies any combustion-related CLI overrides onto app state that already
 * has its defaults set (by app_init). Shared by --report and the normal
 * interactive run so both paths mean the same thing by the same flag. */
static void apply_combustion_options(AppState *app, const CliOptions *o)
{
    if (o->fuel) {
        int fi = fuel_index(o->fuel);
        if (fi < 0) TraceLog(LOG_WARNING, "unknown fuel: %s", o->fuel);
        else        app->fuel_index = fi;
    }
    if (o->ignition) {
        if (strcmp(o->ignition, "spark") == 0)             app->ignition_mode = IGN_SPARK;
        else if (strcmp(o->ignition, "compression") == 0)  app->ignition_mode = IGN_COMPRESSION;
        else TraceLog(LOG_WARNING, "unknown ignition mode: %s (want spark or compression)", o->ignition);
    }
    if (o->lambda > 0.0f)      app->lambda = o->lambda;
    if (o->ve > 0.0f)          app->volumetric_efficiency = o->ve;
    if (o->advance > -1e8f)    app->spark_advance_deg = o->advance;
    if (o->ambient_c > -1e8f)  app->atmo.temperature_c = o->ambient_c;
    if (o->ambient_kpa > 0.0f) app->atmo.sea_level_pressure_kpa = o->ambient_kpa;
    if (o->humidity >= 0.0f)   app->atmo.relative_humidity_pct = o->humidity;
    if (o->altitude_m > -1e8f) app->atmo.altitude_m = o->altitude_m;
}

/* --------------------------------------------------------------- report */

static void report(AppState *app, const CliOptions *o)
{
    const Scene *s = &app->scene;
    printf("Scene: %s  (%d parts)\n", s->name, s->count);
    printf("%-4s %-22s %-12s %-9s %s\n", "#", "part", "position", "rot x", "attached to");
    for (int i = 0; i < s->count; i++) {
        const PartInstance *p = &s->parts[i];
        char link[160] = "-";
        char tmp[160];
        const char *lt = scene_link_text(s, i, tmp, (int)sizeof(tmp));
        if (lt) snprintf(link, sizeof(link), "%s", lt);
        printf("%-4d %-22s %6.2f %6.2f %6.2f  %6.1f  %s\n",
               i, p->name, p->pos.x, p->pos.y, p->pos.z, p->rot.x, link);
    }

    Scene work = app->scene;
    EngineModel em = app->engine;

    printf("\nEngine\n");
    printf("  crank part      %d\n", em.crank_index);
    printf("  throws          %d\n", em.throw_count);
    printf("  rods attached   %d\n", em.cyl_count);
    printf("  pistons fitted  %d\n", em.piston_count);
    printf("  bore x stroke   %.1f x %.1f mm\n", em.bore_mm, em.stroke_mm);
    printf("  rod length      %.1f mm\n", em.rod_mm);
    printf("  displacement    %.0f cc\n", em.displacement_cc);
    printf("  rod / stroke    %.2f\n", em.rod_ratio);
    printf("  compression     %.2f : 1  (clearance %.2f cc = chamber %.1f + gasket %.2f + deck %.2f - crown %.1f)\n",
           em.compression_ratio, em.clearance_cc, em.chamber_cc, em.gasket_cc, em.deck_cc, em.crown_cc);
    printf("  deck clearance  %.2f mm\n", em.deck_clearance_mm);
    printf("  note            %s\n", em.note);

    for (int c = 0; c < em.throw_count; c++)
        printf("  cyl %d: rod=%d piston=%d phase=%.0f deg firing=%.0f deg\n",
               c + 1, em.cyl[c].rod_index, em.cyl[c].piston_index,
               em.cyl[c].kin.phase_deg, em.cyl[c].firing_deg);

    if (em.cyl_count == 0) return;

    double rpm = (o->rpm >= 0.0f) ? o->rpm : 3000.0;
    printf("\nMotion at %.0f rpm\n", rpm);
    printf("%-8s", "crank");
    for (int c = 0; c < em.throw_count; c++)
        if (em.cyl[c].rod_index >= 0) printf("  cyl%d pos   piston y ", c + 1);
    printf("\n");

    for (int deg = 0; deg <= 360; deg += 45) {
        engine_apply_pose(&work, &em, (double)deg);
        printf("%-8d", deg);
        for (int c = 0; c < em.throw_count; c++) {
            if (em.cyl[c].rod_index < 0) continue;
            SliderState st;
            kin_solve(&em.cyl[c].kin, (double)deg, rpm, &st);
            float py = (em.cyl[c].piston_index >= 0) ? work.parts[em.cyl[c].piston_index].pos.y : 0.0f;
            printf("  %8.2f mm %8.2f ", st.pos_mm, py);
        }
        printf("\n");
    }

    if (!app->combustion_ready) {
        printf("\nCombustion: not solved (no complete cylinder to model).\n");
        return;
    }

    const FuelInfo *f = fuel_at(app->fuel_index);
    const CycleResult *cy = &app->cycle;
    const PerfResult *pf = &app->perf;

    printf("\nAtmosphere\n");
    printf("  input           %.1f C, %.2f kPa sea level, altitude %.0f m, %.0f%% RH\n",
           app->atmo.temperature_c, app->atmo.sea_level_pressure_kpa,
           app->atmo.altitude_m, app->atmo.relative_humidity_pct);
    printf("  local pressure  %.2f kPa\n", app->atmo_now.pressure_kpa);
    printf("  air density     %.3f kg/m3\n", app->atmo_now.density_kg_m3);
    printf("  oxygen fraction %.4f  (dry air is 0.2095)\n", app->atmo_now.oxygen_fraction);

    printf("\nCombustion  (%s, %s, lambda %.2f, VE %.2f, rpm %.0f)\n",
           f->name, app->ignition_mode == IGN_SPARK ? "spark ignition" : "compression ignition",
           app->lambda, app->volumetric_efficiency, app->cycle_in.rpm);
    printf("  ignited         %s\n", cy->ignited ? "yes" : "no");
    if (app->ignition_mode == IGN_SPARK)
        printf("  ignitability    %.2f  (0 = will not light, 1 = lights easily)\n", cy->ignitability);
    else
        printf("  ignition delay  %.1f crank deg\n", cy->ignition_delay_deg);
    printf("  combustion eff. %.2f\n", cy->comb_efficiency);
    printf("  peak pressure   %.1f bar at %.0f deg ATDC\n", cy->peak_p_kpa / 100.0, cy->peak_p_deg);
    printf("  peak temperature %.0f K\n", cy->peak_t_k);
    printf("  knock integral  %.2f%s\n", cy->knock_integral, cy->knock_integral >= 1.0 ? "  (KNOCKING)" : "");
    printf("  octane required %.0f RON  (fuel is %.0f RON)\n", cy->octane_required, f->octane_ron);
    printf("  note            %s\n", cy->note);

    printf("\nPerformance\n");
    printf("  IMEP net        %.1f kPa\n", pf->imep_net_kpa);
    printf("  FMEP            %.1f kPa\n", pf->fmep_kpa);
    printf("  BMEP            %.1f kPa\n", pf->bmep_kpa);
    printf("  indicated       %.1f Nm   %.2f kW\n", pf->indicated_torque_nm, pf->indicated_power_kw);
    printf("  brake           %.1f Nm   %.2f kW  (%.1f hp)\n",
           pf->brake_torque_nm, pf->brake_power_kw, pf->brake_power_kw * 1.34102);
    printf("  BSFC            %.0f g/kWh\n", pf->bsfc_g_kwh);
    printf("  thermal eff.    %.1f%%\n", pf->thermal_efficiency * 100.0);
}

/* ------------------------------------------------------------------ main */

int main(int argc, char **argv)
{
    part_defs_init();
    CliOptions opt = parse_args(argc, argv);

    if (opt.help)     { print_help(); return 0; }
    if (opt.selftest) return selftest_run();

    if (opt.report) {
        /* No window, no GL context: build just enough AppState to run the
         * model layer (scene, engine, combustion) headlessly. app_init()
         * is not called here because it also sets up rendering, which
         * needs a live OpenGL context that --report deliberately avoids. */
        static AppState app;
        memset(&app, 0, sizeof(app));
        scene_init(&app.scene);
        build_scene_from_cli(&app.scene, &opt);

        app.fuel_index            = fuel_index("gasoline");
        if (app.fuel_index < 0) app.fuel_index = 0;
        app.ignition_mode          = IGN_SPARK;
        app.lambda                 = 1.0f;
        app.volumetric_efficiency  = 0.85f;
        app.spark_advance_deg      = 16.0f;
        app.rpm                    = (opt.rpm >= 0.0f) ? opt.rpm : 3000.0f;
        atmosphere_defaults(&app.atmo);
        apply_combustion_options(&app, &opt);

        engine_build(&app.scene, &app.engine);
        app_update_combustion(&app);

        report(&app, &opt);
        return 0;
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
            int maxw = mw - 40, maxh = mh - 100;
            int w = GetScreenWidth(), h = GetScreenHeight();
            int nw = (w > maxw) ? maxw : w;
            int nh = (h > maxh) ? maxh : h;
            if (nw != w || nh != h) {
                SetWindowSize(nw, nh);
                SetWindowPosition((mw - nw) / 2, (mh - nh) / 2 + 20);
            }
        }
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

    if (opt.preset || opt.place) {
        build_scene_from_cli(&app.scene, &opt);
        undo_reset(&app.undo, &app.scene);
        engine_build(&app.scene, &app.engine);
        app_frame_selection(&app);
    }
    apply_combustion_options(&app, &opt);
    if (opt.rpm >= 0.0f) app.rpm = opt.rpm;
    if (opt.run)         app_sim_run(&app);
    if (opt.angle >= 0.0) {
        app.crank_angle = opt.angle;
        /* Hold the camera still so successive captures can be compared. */
        viewcam_frame(&app.cam, (BoundingBox){ { -18.0f, -6.0f, -18.0f }, { 18.0f, 34.0f, 18.0f } });
        scene_select_none(&app.scene);
    }

    int frame = 0;
    while (!WindowShouldClose() && !app.should_quit) {
        app_frame(&app);
        if (opt.shot && ++frame >= opt.shot_frames) {
            /* raylib's TakeScreenshot() drops the directory part, so grab
             * the framebuffer and export it ourselves. */
            Image img = LoadImageFromScreen();
            ExportImage(img, opt.shot);
            UnloadImage(img);
            break;
        }
    }

    app_shutdown(&app);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
