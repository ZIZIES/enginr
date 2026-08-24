#include "sim/dyno.h"

#include <string.h>

void dyno_sweep(const CycleInputs *base, int cylinders, double friction_mult,
                double rpm_min, double rpm_max, DynoResult *out)
{
    memset(out, 0, sizeof(*out));
    if (rpm_min < 200.0) rpm_min = 200.0;
    if (rpm_max < rpm_min + 100.0) rpm_max = rpm_min + 100.0;

    int steps = DYNO_MAX_POINTS;
    double best_torque = -1e30, best_power = -1e30;

    for (int i = 0; i < steps; i++) {
        double rpm = rpm_min + (rpm_max - rpm_min) * (double)i / (double)(steps - 1);

        CycleInputs ci = *base;
        ci.rpm = rpm;

        CycleResult cy;
        cycle_run(&ci, &cy);

        PerfResult pf;
        perf_compute(&cy, &ci, cylinders, friction_mult, &pf);

        DynoPoint *pt = &out->points[out->count];
        pt->rpm         = rpm;
        pt->torque_nm   = pf.brake_torque_nm;
        pt->power_kw    = pf.brake_power_kw;
        pt->bsfc_g_kwh  = pf.bsfc_g_kwh;
        pt->knocking    = (ci.ignition == IGN_SPARK) && (cy.knock_integral >= 1.0);

        if (pt->torque_nm > best_torque) { best_torque = pt->torque_nm; out->peak_torque_idx = out->count; }
        if (pt->power_kw  > best_power)  { best_power  = pt->power_kw;  out->peak_power_idx  = out->count; }

        out->count++;
    }
}
