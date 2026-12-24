/* Enginr -- design, simulate and stress-test internal combustion engines. */
#include "app/app.h"
#include "app/settings.h"
#include "app/selftest.h"
#include "app/presets.h"
#include "ui/ui.h"
#include "ui/imgui_c.h"
#include "sim/engine.h"
#include "sim/loads.h"
#include "sim/balance.h"
#include "sim/validity.h"
#include "sim/dyno.h"
#include "sim/cycle.h"
#include "sim/perf.h"
#include "sim/fuel.h"
#include "app/project.h"
#include "export/case_gen.h"
#include "export/scad_gen.h"
#include "export/stl_export.h"
#include "export/csv_export.h"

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
    float       throttle, load_nm;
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
    float       advance;
    float       ambient_c;
    float       ambient_kpa;
    float       humidity;
    float       altitude_m;
    float       rain;
    float       snow;
    float       sun;
    float       wind;
    float       run_seconds;   /* advance the thermal/water model this many seconds before reporting */

    /* Projects and headless export -- see M7's "run a saved project from
     * the command line, dump results to CSV, no window". */
    const char *project;          /* load a saved .json project          */
    const char *export_csv;       /* dump crank-angle data here, no window */
    const char *export_stl;       /* render an STL via OpenSCAD, no window */
    const char *export_scad;      /* just the .scad source, no window      */
    bool        generate_case;    /* size an engine_case onto the scene first */
    float       case_clearance_mm;
} CliOptions;

static void print_help(void)
{
    printf(
"Enginr " ENGINR_VERSION "\n"
"\n"
"  enginr                          open the workspace\n"
"  enginr --preset <id>            start from a preset engine\n"
"  enginr --place a,b,c            drop parts in, connecting each to the last\n"
"  enginr --rpm <n>                hold the crankshaft at this speed, at full throttle\n"
"  enginr --throttle <0..1>        throttle to start with, when the speed is not held\n"
"  enginr --load <Nm>              load on the crank, likewise\n"
"  enginr --angle <deg>            hold the crank at a fixed angle\n"
"  enginr --run                    start the engine immediately\n"
"  enginr --report                 print the assembly and its numbers, no window\n"
"  enginr --shot <file.png>        render a few frames to a PNG and exit\n"
"  enginr --shot-frames <n>        how many frames to render first (default 20)\n"
"  enginr --selftest               run the headless checks\n"
"  enginr --fuel <id>              fuel for the combustion model (default gasoline)\n"
"  enginr --ignition spark|compression\n"
"  enginr --lambda <n>             mixture, 1.0 = chemically correct\n"
"  enginr --advance <deg>          spark advance / injection timing\n"
"  enginr --ambient-c <n>          ambient air temperature, C\n"
"  enginr --ambient-kpa <n>        sea-level barometric pressure, kPa\n"
"  enginr --humidity <pct>         relative humidity, 0..100\n"
"  enginr --altitude <m>           engine altitude, metres\n"
"  enginr --rain <0..1>            rain intensity\n"
"  enginr --snow <0..1>            snow intensity\n"
"  enginr --sun <0..1>             direct sun intensity\n"
"  enginr --wind <m/s>              wind speed over the engine bay\n"
"  enginr --run-seconds <n>         (--report only) step the thermal model this\n"
"                                   many seconds before printing, at --rpm if given\n"
"  enginr --project <file.json>    open (or, combined with an export flag below,\n"
"                                   headlessly load) a saved project\n"
"  enginr --export-csv <file.csv>  headless: pressure/torque/acceleration vs crank\n"
"                                   angle, no window\n"
"  enginr --export-scad <file.scad> headless: just the OpenSCAD source, no window\n"
"  enginr --export-stl <file.stl>  headless: render an STL via OpenSCAD, no window\n"
"  enginr --generate-case          fit an engine_case onto the scene before exporting\n"
"  enginr --case-clearance <mm>    clearance for --generate-case (default 15)\n"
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
    o.throttle = -1.0f;
    o.load_nm = -1.0f;
    o.lambda = -1.0f;
    o.advance = -1e9f;
    o.ambient_c = -1e9f;
    o.ambient_kpa = -1.0f;
    o.humidity = -1.0f;
    o.altitude_m = -1e9f;
    o.rain = -1.0f;
    o.snow = -1.0f;
    o.sun  = -1.0f;
    o.wind = -1.0f;
    o.run_seconds = 0.0f;
    o.case_clearance_mm = 15.0f;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if      (strcmp(a, "--preset") == 0 && i + 1 < argc)      o.preset = argv[++i];
        else if (strcmp(a, "--place") == 0 && i + 1 < argc)       o.place = argv[++i];
        else if (strcmp(a, "--shot") == 0 && i + 1 < argc)        o.shot = argv[++i];
        else if (strcmp(a, "--shot-frames") == 0 && i + 1 < argc) o.shot_frames = atoi(argv[++i]);
        else if (strcmp(a, "--angle") == 0 && i + 1 < argc)       o.angle = atof(argv[++i]);
        else if (strcmp(a, "--rpm") == 0 && i + 1 < argc)         o.rpm = (float)atof(argv[++i]);
        else if (strcmp(a, "--run") == 0)                         o.run = true;
        else if (strcmp(a, "--throttle") == 0 && i + 1 < argc)    o.throttle = (float)atof(argv[++i]);
        else if (strcmp(a, "--load") == 0 && i + 1 < argc)        o.load_nm = (float)atof(argv[++i]);
        else if (strcmp(a, "--report") == 0)                      o.report = true;
        else if (strcmp(a, "--selftest") == 0)                    o.selftest = true;
        else if (strcmp(a, "--fuel") == 0 && i + 1 < argc)        o.fuel = argv[++i];
        else if (strcmp(a, "--ignition") == 0 && i + 1 < argc)    o.ignition = argv[++i];
        else if (strcmp(a, "--lambda") == 0 && i + 1 < argc)      o.lambda = (float)atof(argv[++i]);
        else if (strcmp(a, "--advance") == 0 && i + 1 < argc)     o.advance = (float)atof(argv[++i]);
        else if (strcmp(a, "--ambient-c") == 0 && i + 1 < argc)   o.ambient_c = (float)atof(argv[++i]);
        else if (strcmp(a, "--ambient-kpa") == 0 && i + 1 < argc) o.ambient_kpa = (float)atof(argv[++i]);
        else if (strcmp(a, "--humidity") == 0 && i + 1 < argc)    o.humidity = (float)atof(argv[++i]);
        else if (strcmp(a, "--altitude") == 0 && i + 1 < argc)    o.altitude_m = (float)atof(argv[++i]);
        else if (strcmp(a, "--rain") == 0 && i + 1 < argc)        o.rain = (float)atof(argv[++i]);
        else if (strcmp(a, "--snow") == 0 && i + 1 < argc)        o.snow = (float)atof(argv[++i]);
        else if (strcmp(a, "--sun") == 0 && i + 1 < argc)         o.sun = (float)atof(argv[++i]);
        else if (strcmp(a, "--wind") == 0 && i + 1 < argc)        o.wind = (float)atof(argv[++i]);
        else if (strcmp(a, "--run-seconds") == 0 && i + 1 < argc) o.run_seconds = (float)atof(argv[++i]);
        else if (strcmp(a, "--project") == 0 && i + 1 < argc)     o.project = argv[++i];
        else if (strcmp(a, "--export-csv") == 0 && i + 1 < argc)  o.export_csv = argv[++i];
        else if (strcmp(a, "--export-stl") == 0 && i + 1 < argc)  o.export_stl = argv[++i];
        else if (strcmp(a, "--export-scad") == 0 && i + 1 < argc) o.export_scad = argv[++i];
        else if (strcmp(a, "--generate-case") == 0)               o.generate_case = true;
        else if (strcmp(a, "--case-clearance") == 0 && i + 1 < argc) o.case_clearance_mm = (float)atof(argv[++i]);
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
    if (o->advance > -1e8f)    app->spark_advance_deg = o->advance;
    if (o->ambient_c > -1e8f)  app->atmo.temperature_c = o->ambient_c;
    if (o->ambient_kpa > 0.0f) app->atmo.sea_level_pressure_kpa = o->ambient_kpa;
    if (o->humidity >= 0.0f)   app->atmo.relative_humidity_pct = o->humidity;
    if (o->altitude_m > -1e8f) app->atmo.altitude_m = o->altitude_m;
    if (o->rain >= 0.0f) app->weather.rain_intensity = o->rain;
    if (o->snow >= 0.0f) app->weather.snow_intensity = o->snow;
    if (o->sun  >= 0.0f) app->weather.sun_intensity  = o->sun;
    if (o->wind >= 0.0f) app->weather.wind_speed_ms  = o->wind;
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

    printf("\nWeather\n");
    printf("  sun %.0f%%  rain %.0f%%  snow %.0f%%  wind %.1f m/s\n",
           app->weather.sun_intensity * 100.0f, app->weather.rain_intensity * 100.0f,
           app->weather.snow_intensity * 100.0f, app->weather.wind_speed_ms);

    printf("\nThermal\n");
    printf("  block temperature  %.1f C%s\n", app->block_temp_c, app->seized ? "  (SEIZED)" : "");
    printf("  heat rejected      %.0f W  (h = %.0f W/m2K)\n",
           app->thermal_now.heat_out_watts, app->thermal_now.convection_coeff);
    printf("  oil friction mult. %.2fx%s\n", app->friction_multiplier,
           thermal_hard_start(app->block_temp_c) ? "  (HARD START)" : "");
    printf("  water ingested     %.0f%%%s\n", app->water_ingested * 100.0,
           app->hydrolocked ? "  (HYDROLOCKED)" : "");
    if (scene_intake_exposed_to_rain(&app->scene))
        printf("  note               an unconnected intake opening faces upward, exposed to rain\n");

    printf("\nCombustion  (%s, %s, lambda %.2f, rpm %.0f)\n",
           f->name, app->ignition_mode == IGN_SPARK ? "spark ignition" : "compression ignition",
           app->solution.lambda, app->cycle_in.rpm);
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

    const BreathTrace *br = &app->solution.breath;
    const Fitment *fit = &app->fitment;
    printf("\nBreathing\n");
    printf("  cylinders       %d firing, %d dead, %d open\n", fit->firing, fit->motored, fit->open);
    if (br->ivc_deg > 0) {
        printf("  vol. efficiency %.1f%%\n", app->solution.ve * 100.0);
        printf("  manifold        %.1f kPa\n", br->manifold_kpa);
        printf("  back pressure   %.1f kPa over outside\n", br->back_kpa - app->atmo_now.pressure_kpa);
        printf("  intake valve    opens %d, shuts %d deg, peak Mach %.2f\n",
               br->ivc_deg - (int)fit->spec.air.duration_deg, br->ivc_deg, br->peak_in_mach);
        printf("  exhaust valve   opens %d deg\n", br->evo_deg);
        printf("  valve float     %.0f rpm\n", fit->spec.float_rpm);
        if (fit->firing > 0) printf("  spark needs     %.0f kV of %.0f\n", app->solution.kv_needed, fit->spec.coil_kv);
    }

    printf("\nPerformance\n");
    printf("  IMEP net        %.1f kPa\n", pf->imep_net_kpa);
    printf("  FMEP            %.1f kPa\n", pf->fmep_kpa);
    printf("  BMEP            %.1f kPa\n", pf->bmep_kpa);
    printf("  indicated       %.1f Nm   %.2f kW\n", pf->indicated_torque_nm, pf->indicated_power_kw);
    printf("  brake           %.1f Nm   %.2f kW  (%.1f hp)\n",
           pf->brake_torque_nm, pf->brake_power_kw, pf->brake_power_kw * 1.34102);
    printf("  BSFC            %.0f g/kWh\n", pf->bsfc_g_kwh);
    printf("  thermal eff.    %.1f%%\n", pf->thermal_efficiency * 100.0);

    printf("\nRod load (cylinder 1, at top dead centre just after firing)\n");
    if (em.cyl[0].rod_index >= 0 && em.cyl[0].piston_index >= 0) {
        const PartInstance *rod  = &app->scene.parts[em.cyl[0].rod_index];
        const PartDef *rod_def = part_inst_def(rod);
        double beam_w = part_inst_param_by_key(rod, "beam_w", 22.0f);
        double beam_t = part_inst_param_by_key(rod, "beam_t", 13.0f);
        double cross  = loads_rod_cross_section_mm2(beam_w, beam_t);
        double yield_mpa = material_info(rod_def->material)->yield_mpa;

        RodLoadResult rl, worst;
        memset(&worst, 0, sizeof(worst));
        for (int deg = 0; deg < 720; deg += 2) {
            SliderState st;
            kin_solve(&em.cyl[0].kin, (double)(deg % 360), app->cycle_in.rpm, &st);
            loads_rod_instant(app_cylinder_cycle(app, 0)->p[deg], app->atmo_now.pressure_kpa, em.bore_mm,
                              em.cyl[0].recip_mass_kg, st.accel_ms2, st.tilt_deg, cross, yield_mpa, &rl);
            if (rl.stress_fraction > worst.stress_fraction) worst = rl;
        }
        printf("  rod material    %s (yield %.0f MPa)\n", material_info(rod_def->material)->name, yield_mpa);
        printf("  rod cross-sect  %.0f mm2\n", cross);
        printf("  peak stress     %.0f MPa  (%.0f%% of yield)%s\n",
               worst.stress_mpa, worst.stress_fraction * 100.0,
               worst.stress_fraction > 1.0 ? "  -- WOULD FAIL" : "");
    } else {
        printf("  (no complete rod/piston on cylinder 1)\n");
    }

    BalanceResult bal;
    balance_compute(&em, app->cycle_in.rpm, &bal);
    printf("\nBalance at %.0f rpm\n", app->cycle_in.rpm);
    printf("  primary force    %.0f N\n", bal.primary_force_n);
    printf("  secondary force  %.0f N\n", bal.secondary_force_n);
    printf("  primary couple   %.0f Nm\n", bal.primary_couple_nm);
    printf("  secondary couple %.0f Nm\n", bal.secondary_couple_nm);
    printf("  roughness index  %.0f\n", bal.roughness_index);

    ValidityReport vr;
    validity_check(&app->scene, &em, app->cycle_in.rpm, app->ignition_mode, &vr);
    printf("\nValidity: %s\n", vr.worst == VALID_OK ? "green" : vr.worst == VALID_WARN ? "yellow" : "red");
    for (int i = 0; i < vr.count; i++)
        printf("  [%s] %s\n", vr.issues[i].severity == VALID_ERROR ? "red" :
               vr.issues[i].severity == VALID_WARN ? "yellow" : "green", vr.issues[i].message);
}

/* ------------------------------------------------------------------ main */

int main(int argc, char **argv)
{
    part_defs_init();
    CliOptions opt = parse_args(argc, argv);

    if (opt.help)     { print_help(); return 0; }
    if (opt.selftest) return selftest_run();

    if (opt.report || opt.export_csv || opt.export_stl || opt.export_scad) {
        /* No window, no GL context: build just enough AppState to run the
         * model layer (scene, engine, combustion) headlessly. app_init()
         * is not called here because it also sets up rendering, which
         * needs a live OpenGL context that this path deliberately avoids. */
        static AppState app;
        memset(&app, 0, sizeof(app));
        scene_init(&app.scene);

        if (opt.project) {
            if (!project_load(&app, opt.project)) {
                fprintf(stderr, "Could not open project: %s\n", opt.project);
                return 1;
            }
        } else {
            build_scene_from_cli(&app.scene, &opt);
            app.fuel_index            = fuel_index("gasoline");
            if (app.fuel_index < 0) app.fuel_index = 0;
            app.ignition_mode          = IGN_SPARK;
            app.lambda                 = 1.0f;
            app.spark_advance_deg      = 10.0f;
            app.rpm                    = 3000.0f;
            atmosphere_defaults(&app.atmo);
        }
        if (opt.rpm >= 0.0f) app.rpm = opt.rpm;
        apply_combustion_options(&app, &opt);
        app.block_temp_c = app.atmo.temperature_c;

        engine_build(&app.scene, &app.engine);

        if (opt.generate_case) {
            CaseSpec spec;
            if (case_gen_compute(&app.scene, &app.engine, opt.case_clearance_mm, &spec)) {
                case_gen_apply(&app.scene, &spec);
                engine_build(&app.scene, &app.engine);
                TraceLog(LOG_INFO, "generated an engine case: %.0f x %.0f x %.0f mm",
                        spec.length_mm, spec.width_mm, spec.height_mm);
            } else {
                TraceLog(LOG_WARNING, "could not generate a case -- no crank in the scene");
            }
        }

        app_update_combustion(&app);

        if (opt.run_seconds > 0.0f) {
            /* Step the coupled combustion/thermal loop the same way a real
             * frame would, just without a window: rebuild the pose is not
             * needed since crank angle does not affect the thermal balance,
             * but recomputing combustion each step keeps wall heat and
             * friction current as the block warms. */
            app.sim_state = SIM_RUNNING;
            const float dt = 0.1f;
            for (float t = 0.0f; t < opt.run_seconds; t += dt) {
                app_update_combustion(&app);
                app_update_thermal(&app, dt);
            }
            app_update_combustion(&app);
        }

        if (opt.export_scad) {
            if (scad_generate(&app.scene, opt.export_scad)) printf("Wrote %s\n", opt.export_scad);
            else fprintf(stderr, "Could not write %s\n", opt.export_scad);
        }
        if (opt.export_stl) {
            char scad_tmp[1024];
            snprintf(scad_tmp, sizeof(scad_tmp), "%s", opt.export_stl);
            size_t sl = strlen(scad_tmp);
            if (sl > 4 && strcmp(scad_tmp + sl - 4, ".stl") == 0) scad_tmp[sl - 4] = '\0';
            strncat(scad_tmp, ".scad", sizeof(scad_tmp) - strlen(scad_tmp) - 1);

            char err[512];
            ExportResult er = stl_export(&app.scene, scad_tmp, opt.export_stl, err, sizeof(err));
            if (er == EXPORT_OK) printf("Wrote %s\n", opt.export_stl);
            else                 fprintf(stderr, "STL export failed: %s\n", err);
        }
        if (opt.export_csv) {
            if (csv_export_cycle(&app, opt.export_csv)) printf("Wrote %s\n", opt.export_csv);
            else fprintf(stderr, "Could not write %s (is there a complete cylinder to solve?)\n", opt.export_csv);
        }

        if (opt.report) report(&app, &opt);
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

    if (opt.project) {
        if (project_load(&app, opt.project)) {
            undo_reset(&app.undo, &app.scene);
            engine_build(&app.scene, &app.engine);
            app_frame_selection(&app);
        } else {
            TraceLog(LOG_WARNING, "could not open project: %s", opt.project);
        }
    } else if (opt.preset || opt.place) {
        build_scene_from_cli(&app.scene, &opt);
        undo_reset(&app.undo, &app.scene);
        engine_build(&app.scene, &app.engine);
        app_frame_selection(&app);
    }
    apply_combustion_options(&app, &opt);
    if (opt.rpm >= 0.0f)      { app.speed_mode = SPEED_HELD; app.rpm = opt.rpm; }
    if (opt.throttle >= 0.0f) app.throttle = clampf(opt.throttle, 0.0f, 1.0f);
    if (opt.load_nm >= 0.0f)  app.load_nm = opt.load_nm;
    if (opt.run)              app_sim_run(&app);
    if (opt.angle >= 0.0) {
        app.crank_angle = opt.angle;
        /* Hold the camera still so successive captures can be compared. */
        viewcam_frame(&app.cam, (BoundingBox){ { -18.0f, -6.0f, -18.0f }, { 18.0f, 34.0f, 18.0f } });
        scene_select_none(&app.scene);
    }

    int frame = 0;
    while (!app.should_quit) {
        if (WindowShouldClose()) app_request_discard(&app, DISCARD_QUIT, 0);
        if (app.should_quit) break;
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
