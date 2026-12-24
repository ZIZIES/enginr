#include "sim/solve.h"

#include <math.h>
#include <string.h>
#include <stdio.h>

/* A cylinder that cannot hold pressure: the piston just moves air about. */
static void solve_open(const CycleInputs *in, CycleResult *out)
{
    CycleInputs ci;
    memcpy(&ci, in, sizeof(ci));
    ci.motored = true;
    ci.breath  = NULL;
    cycle_run(&ci, out);
    for (int i = 0; i < CYCLE_SAMPLES; i++) {
        out->p[i]  = in->p_exhaust_kpa;
        out->t[i]  = in->t_intake_k;
        out->xb[i] = 0.0;
    }
    out->peak_p_kpa = in->p_exhaust_kpa;
    out->peak_t_k   = in->t_intake_k;
    out->peak_p_deg = 0.0;
    out->imep_gross_kpa = out->pmep_kpa = out->imep_net_kpa = out->work_j = 0.0;
    out->wall_heat_j = 0.0;
    out->trapped_mass_g = 0.0;
    snprintf(out->note, sizeof(out->note), "The cylinder is open: nothing to compress.");
}

/* Fuel one cylinder can be given in one cycle, kg. */
static double fuel_capacity_kg(const EngineSpec *spec, double rpm, int cylinders)
{
    const FuelInfo *f = fuel_at(spec->cyc.fuel);
    double cycle_s = 120.0 / rpm;
    double cap = 1e9;
    if (spec->fuel.injector_cc_min > 0.0) {
        /* Flow goes with the square root of pressure, and an injector needs
         * a moment each cycle to open and shut. */
        double cc_s = spec->fuel.injector_cc_min / 60.0 * sqrt(fmax(spec->fuel.pump_bar, 0.0) / 3.0);
        cap = cc_s * 1e-6 * f->density_kg_m3 * fmax(cycle_s * 0.95 - 0.0008, 0.0);
    }
    if (spec->fuel.pump_l_h > 0.0) {
        double each = spec->fuel.pump_l_h / 3600.0 * 1e-3 * f->density_kg_m3 * cycle_s / (cylinders > 0 ? cylinders : 1);
        if (each < cap) cap = each;
    }
    return cap;
}

/* A carburettor has no idea what mixture you wanted. Air speeding through the
 * venturi sucks fuel out of the jet, so the ratio is fixed by the two holes
 * and by what is in the bowl. 30 mm over a 1.4 mm jet is right for petrol. */
static double carb_lambda(const FuelSupply *fs, const FuelInfo *f)
{
    double k   = 14.7 * sqrt(745.0) * (1.4 * 1.4) / (30.0 * 30.0);
    double afr = k * (fs->venturi_mm * fs->venturi_mm) / (fs->jet_mm * fs->jet_mm * sqrt(f->density_kg_m3));
    return clampd(afr / f->stoich_afr, 0.2, 5.0);
}

static void solve_sealed(const EngineSpec *spec, const CycleInputs *base, bool lit,
                         BreathCache *cache, BreathTrace *trace, double keep, CycleResult *out)
{
    CycleInputs ci;
    memcpy(&ci, base, sizeof(ci));
    ci.motored = !lit;
    memset(trace, 0, sizeof(*trace));
    if (spec->air_known) {
        breathing_solve(&ci, &spec->air, cache, trace);
        /* Gas that gets past a bouncing valve or a missing gasket is gone
         * before it can be compressed. */
        trace->m_fresh_kg *= keep;
        trace->m_burnt_kg *= keep;
        trace->ve         *= keep;
        ci.breath = trace;
    } else {
        ci.ve *= keep;
    }
    cycle_run(&ci, out);
}

void engine_solve(const EngineSpec *spec, double rpm, double friction_mult,
                  SolveCache *cache, EngineSolution *out)
{
    memset(out, 0, sizeof(*out));

    CycleInputs ci;
    memcpy(&ci, &spec->cyc, sizeof(ci));
    ci.rpm    = rpm;
    ci.breath = NULL;

    if (spec->fuel.jet_mm > 0.0 && spec->fuel.injector_cc_min <= 0.0)
        ci.lambda = carb_lambda(&spec->fuel, fuel_at(ci.fuel));
    out->lambda = ci.lambda;

    /* Past this speed the springs cannot pull the valves shut as fast as the
     * lobe falls away, and they bounce off their seats. */
    if (spec->float_rpm > 0.0 && rpm > spec->float_rpm)
        out->float_loss = clampd((rpm / spec->float_rpm - 1.0) * 2.5, 0.0, 0.95);
    double keep = (1.0 - clampd(spec->leak, 0.0, 0.95)) * (1.0 - out->float_loss);

    bool lit = spec->firing > 0;
    if (lit) {
        solve_sealed(spec, &ci, true, cache ? &cache->fire : NULL, &out->breath, keep, &out->fire);

        double cap = fuel_capacity_kg(spec, rpm, spec->firing);
        double want = out->fire.fuel_mass_mg * 1e-6;
        if (want > cap && cap > 0.0) {
            out->fuel_limited = true;
            out->lambda = ci.lambda * want / cap;
            ci.lambda = out->lambda;
            /* Same air, less fuel, so there is no need to breathe again. */
            CycleInputs lean;
            memcpy(&lean, &ci, sizeof(lean));
            lean.breath = spec->air_known ? &out->breath : NULL;
            if (!spec->air_known) lean.ve *= keep;
            cycle_run(&lean, &out->fire);
        }

        /* Voltage to jump the gap goes with its width and with how densely
         * packed the gas in it is (Paschen). */
        if (spec->coil_kv > 0.0 && ci.ignition == IGN_SPARK) {
            int at = clampi((int)(720.0 - ci.spark_advance_deg), 0, 720);
            double rel = out->fire.trapped_mass_g * 1e-3 / (out->fire.v[at] * 1e-6) / 1.2;
            out->kv_needed  = 1.5 + 2.6 * spec->plug_gap_mm * rel;
            out->weak_spark = out->kv_needed > spec->coil_kv;
        }
    }

    int firing = spec->firing, motored = spec->motored;
    if (out->weak_spark) { motored += firing; firing = 0; }

    BreathTrace dead_breath;
    if (motored > 0 || spec->want_dead) {
        solve_sealed(spec, &ci, false, cache ? &cache->dead : NULL, &dead_breath, keep, &out->dead);
        if (!lit) out->breath = dead_breath;
        if (out->weak_spark)
            snprintf(out->dead.note, sizeof(out->dead.note),
                     "No spark: jumping a %.1f mm gap at this pressure takes %.0f kV and the coil makes %.0f. "
                     "Close the gap up or fit a stronger coil.",
                     spec->plug_gap_mm, out->kv_needed, spec->coil_kv);
    }
    if (spec->open > 0) solve_open(&ci, &out->open);
    out->ve = spec->air_known ? out->breath.ve : ci.ve * keep;

    if (firing > 0 && out->fire.ignited && out->fuel_limited)
        snprintf(out->fire.note, sizeof(out->fire.note),
                 "Running out of fuel: the pump and injectors cannot deliver enough at %.0f rpm, so the "
                 "mixture has gone lean (lambda %.2f).", rpm, out->lambda);

    const PerfGroup groups[3] = {
        { &out->fire, firing }, { &out->dead, motored }, { &out->open, spec->open }
    };
    ci.ve = out->ve;
    perf_compute_groups(groups, 3, &ci, friction_mult, &out->perf);
}

const CycleResult *solution_main_cycle(const EngineSpec *spec, const EngineSolution *sol)
{
    if (spec->firing > 0 && !sol->weak_spark) return &sol->fire;
    if (spec->firing + spec->motored > 0)     return &sol->dead;
    return &sol->open;
}
