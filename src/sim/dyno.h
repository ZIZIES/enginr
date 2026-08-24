/* dyno.h -- sweeps rpm and records the torque and power curves.
 *
 * Nothing physically new here: a dyno pull is just the same cycle_run() /
 * perf_compute() pipeline that already runs every single frame, called
 * once per rpm step across a range instead of once at whatever rpm the
 * crank happens to be turning at right now.
 */
#ifndef ENGINR_DYNO_H
#define ENGINR_DYNO_H

#include "sim/cycle.h"
#include "sim/perf.h"

#define DYNO_MAX_POINTS 60

typedef struct DynoPoint {
    double rpm;
    double torque_nm;
    double power_kw;
    double bsfc_g_kwh;
    bool   knocking;       /* spark ignition only */
} DynoPoint;

typedef struct DynoResult {
    DynoPoint points[DYNO_MAX_POINTS];
    int count;
    int peak_torque_idx;
    int peak_power_idx;
} DynoResult;

/* `base` supplies everything a cycle needs except rpm -- fuel, ignition,
 * lambda, VE, timing, atmosphere, geometry -- exactly the CycleInputs the
 * live simulation already builds each frame. Its own .rpm is ignored and
 * overwritten at each sweep step. `friction_mult` is held constant across
 * the sweep, the same way a real dyno pull assumes the engine is already
 * at operating temperature throughout. */
void dyno_sweep(const CycleInputs *base, int cylinders, double friction_mult,
                double rpm_min, double rpm_max, DynoResult *out);

#endif
