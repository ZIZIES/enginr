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

void perf_compute(const CycleResult *c, const CycleInputs *in,
                  int cylinders, double friction_mult, PerfResult *out)
{
    memset(out, 0, sizeof(*out));
    if (cylinders < 1) cylinders = 1;
    if (friction_mult < 1.0) friction_mult = 1.0;

    const double sp = 2.0 * in->stroke_mm * 0.001 * in->rpm / 60.0;
    const double vd_m3 = c->displacement_cc * 1e-6 * (double)cylinders;
    const double omega = in->rpm * 2.0 * ENGINR_PI / 60.0;

    out->imep_net_kpa = c->imep_net_kpa;
    out->fmep_kpa     = perf_fmep_kpa(c->peak_p_kpa, sp) * friction_mult;
    out->bmep_kpa     = out->imep_net_kpa - out->fmep_kpa;

    /* A four-stroke turns twice per power stroke, so the work per cycle is
     * spread over 4*pi radians. */
    const double per_rev = 4.0 * ENGINR_PI;
    out->indicated_torque_nm = out->imep_net_kpa * 1000.0 * vd_m3 / per_rev;
    out->friction_torque_nm  = out->fmep_kpa * 1000.0 * vd_m3 / per_rev;
    out->brake_torque_nm     = out->bmep_kpa * 1000.0 * vd_m3 / per_rev;

    out->indicated_power_kw = out->indicated_torque_nm * omega / 1000.0;
    out->brake_power_kw     = out->brake_torque_nm * omega / 1000.0;

    /* A four-stroke cylinder fires once every two crankshaft revolutions,
     * so rpm/2 gives cycles per minute per cylinder; scale up by however
     * many cylinders are actually firing and convert to per hour. */
    double cycles_per_hour = (in->rpm / 2.0) * 60.0 * (double)cylinders;
    out->fuel_flow_kg_h = (c->fuel_mass_mg * 1e-6) * cycles_per_hour;
    out->air_flow_kg_h  = out->fuel_flow_kg_h * fuel_at(in->fuel)->stoich_afr *
                          (in->lambda > 0.05 ? in->lambda : 0.05);

    if (out->brake_power_kw > 0.001)
        out->bsfc_g_kwh = out->fuel_flow_kg_h * 1000.0 / out->brake_power_kw;

    double heat_in_kw = out->fuel_flow_kg_h / 3600.0 * fuel_at(in->fuel)->lhv_mj_kg * 1000.0;
    if (heat_in_kw > 0.001)
        out->thermal_efficiency = out->brake_power_kw / heat_in_kw;
}
