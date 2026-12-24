/* perf.h -- from one cylinder's pressure trace to what the engine delivers.
 *
 * Indicated work is the area inside the pressure/volume loop: what the gas
 * does on the piston. Some of it never reaches the flywheel, because the
 * engine has to drag its own pistons, rings and bearings around. That loss
 * is expressed as a friction mean effective pressure and subtracted, which
 * is why a big engine idling makes no useful torque at all.
 */
#ifndef ENGINR_PERF_H
#define ENGINR_PERF_H

#include "sim/cycle.h"

typedef struct PerfResult {
    double imep_net_kpa;
    double fmep_kpa;
    double bmep_kpa;

    double indicated_torque_nm, indicated_power_kw;
    double friction_torque_nm;
    double brake_torque_nm, brake_power_kw;

    double air_flow_kg_h, fuel_flow_kg_h;
    double bsfc_g_kwh;            /* fuel burnt per unit of work out */
    double thermal_efficiency;    /* work out over heat in           */
    double wall_heat_kw;          /* into the cylinder walls         */
} PerfResult;

/* `cylinders` is how many complete cylinders are firing. `friction_mult`
 * scales FMEP -- 1.0 at normal operating temperature, higher when the oil
 * is still cold and thick (see thermal_friction_multiplier()). */
void perf_compute(const CycleResult *c, const CycleInputs *in,
                  int cylinders, double friction_mult, PerfResult *out);

/* The same for an engine whose cylinders are not all doing the same thing:
 * some firing, some only being pumped up and down. */
typedef struct PerfGroup {
    const CycleResult *cycle;
    int                count;
} PerfGroup;

void perf_compute_groups(const PerfGroup *groups, int group_count, const CycleInputs *in,
                         double friction_mult, PerfResult *out);

/* Chen and Flynn style friction estimate, in kPa. */
double perf_fmep_kpa(double peak_pressure_kpa, double mean_piston_speed);

#endif
