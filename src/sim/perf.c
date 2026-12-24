#include "sim/perf.h"

#include <math.h>
#include <string.h>

double perf_fmep_kpa(double peak_pressure_kpa, double mean_piston_speed)
{
    /* A constant part (valve gear, oil pump, seals), a part that grows with
     * how hard the bearings are being squeezed, and a part that grows with
     * how fast the rings are sliding. Around 1.5 bar for a road engine at
     * moderate speed, which is what real motoring tests show. */
    double sp = mean_piston_speed;
    return 60.0
         + 0.012 * peak_pressure_kpa
         + 4.5 * sp
         + 0.09 * sp * sp;
}

void perf_compute_groups(const PerfGroup *groups, int group_count, const CycleInputs *in,
                         double friction_mult, PerfResult *out)
{
    memset(out, 0, sizeof(*out));
    if (friction_mult < 1.0) friction_mult = 1.0;

    const double sp = 2.0 * in->stroke_mm * 0.001 * in->rpm / 60.0;
    const double omega = in->rpm * 2.0 * ENGINR_PI / 60.0;

    /* Every cylinder is the same size, so means across the engine are plain
     * averages. Ones that do not fire still have to be dragged round. */
    int cylinders = 0;
    double fuel_mg = 0.0, displacement_cc = 0.0;
    for (int g = 0; g < group_count; g++) {
        const CycleResult *c = groups[g].cycle;
        int n = groups[g].count;
        if (n <= 0) continue;
        cylinders         += n;
        fuel_mg           += n * c->fuel_mass_mg;
        displacement_cc   += n * c->displacement_cc;
        out->imep_net_kpa += n * c->imep_net_kpa;
        out->fmep_kpa     += n * perf_fmep_kpa(c->peak_p_kpa, sp) * friction_mult;
        out->wall_heat_kw += n * c->wall_heat_j * in->rpm / 120.0 / 1000.0;
    }
    if (cylinders == 0) return;
    out->imep_net_kpa /= cylinders;
    out->fmep_kpa     /= cylinders;
    out->bmep_kpa      = out->imep_net_kpa - out->fmep_kpa;

    /* A four-stroke turns twice per power stroke, so the work per cycle is
     * spread over 4*pi radians. */
    const double vd_m3 = displacement_cc * 1e-6;
    const double per_rev = 4.0 * ENGINR_PI;
    out->indicated_torque_nm = out->imep_net_kpa * 1000.0 * vd_m3 / per_rev;
    out->friction_torque_nm  = out->fmep_kpa * 1000.0 * vd_m3 / per_rev;
    out->brake_torque_nm     = out->bmep_kpa * 1000.0 * vd_m3 / per_rev;

    out->indicated_power_kw = out->indicated_torque_nm * omega / 1000.0;
    out->brake_power_kw     = out->brake_torque_nm * omega / 1000.0;

    /* A four-stroke cylinder fires once every two crankshaft revolutions. */
    double cycles_per_hour = (in->rpm / 2.0) * 60.0;
    out->fuel_flow_kg_h = fuel_mg * 1e-6 * cycles_per_hour;
    out->air_flow_kg_h  = out->fuel_flow_kg_h * fuel_at(in->fuel)->stoich_afr *
                          (in->lambda > 0.05 ? in->lambda : 0.05);

    if (out->brake_power_kw > 0.001)
        out->bsfc_g_kwh = out->fuel_flow_kg_h * 1000.0 / out->brake_power_kw;

    double heat_in_kw = out->fuel_flow_kg_h / 3600.0 * fuel_at(in->fuel)->lhv_mj_kg * 1000.0;
    if (heat_in_kw > 0.001)
        out->thermal_efficiency = out->brake_power_kw / heat_in_kw;
}

void perf_compute(const CycleResult *c, const CycleInputs *in,
                  int cylinders, double friction_mult, PerfResult *out)
{
    PerfGroup all = { c, cylinders < 1 ? 1 : cylinders };
    perf_compute_groups(&all, 1, in, friction_mult, out);
}
