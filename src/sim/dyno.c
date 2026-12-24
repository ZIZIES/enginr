#include "sim/dyno.h"

#include <string.h>

void dyno_sweep(const EngineSpec *spec, double friction_mult,
                double rpm_min, double rpm_max, DynoResult *out)
{
    memset(out, 0, sizeof(*out));
    if (rpm_min < 200.0) rpm_min = 200.0;
    if (rpm_max < rpm_min + 100.0) rpm_max = rpm_min + 100.0;

    int steps = DYNO_MAX_POINTS;
    double best_torque = -1e30, best_power = -1e30;

    for (int i = 0; i < steps; i++) {
        double rpm = rpm_min + (rpm_max - rpm_min) * (double)i / (double)(steps - 1);

        static EngineSolution sol;          /* too big to want on the stack */
        engine_solve(spec, rpm, friction_mult, NULL, &sol);

        DynoPoint *pt = &out->points[out->count];
        pt->rpm         = rpm;
        pt->torque_nm   = sol.perf.brake_torque_nm;
        pt->power_kw    = sol.perf.brake_power_kw;
        pt->bsfc_g_kwh  = sol.perf.bsfc_g_kwh;
        pt->ve          = sol.ve;
        pt->knocking    = (spec->cyc.ignition == IGN_SPARK) && (sol.fire.knock_integral >= 1.0);

        if (pt->torque_nm > best_torque) { best_torque = pt->torque_nm; out->peak_torque_idx = out->count; }
        if (pt->power_kw  > best_power)  { best_power  = pt->power_kw;  out->peak_power_idx  = out->count; }

        out->count++;
    }
}
