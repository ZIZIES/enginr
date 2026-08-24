/* loads.h -- how hard the connecting rod is working, right now.
 *
 * A piston is pushed by cylinder pressure and dragged around by its own
 * inertia; the connecting rod is what carries the difference back to the
 * crank. Near top dead centre just after the spark, gas pressure and the
 * piston's own inertia both pull the same way and the rod sees its worst
 * tension or compression of the whole cycle -- this is the load that
 * actually snaps a rod on a badly over-revved or badly detonating engine,
 * which is exactly why the stress overlay and the failure check both read
 * straight off this number instead of a separate guess.
 *
 * No UI, no scene: everything here is plain numbers already available from
 * sim/kinematics.c, sim/cycle.c and the part catalogue.
 */
#ifndef ENGINR_LOADS_H
#define ENGINR_LOADS_H

#include "enginr.h"

typedef struct RodLoadResult {
    double force_n;          /* signed: positive tension, negative compression */
    double stress_mpa;
    double stress_fraction;  /* stress / material yield: 1.0 means right at yield */
} RodLoadResult;

/* `rod_tilt_deg` is the rod's lean off the cylinder axis at this instant
 * (sim/kinematics.c's SliderState.tilt_deg); the rod carries the piston's
 * net axial force divided by the cosine of that lean, since that is the
 * component actually running along the rod's own length. */
void loads_rod_instant(double p_cyl_kpa, double p_crankcase_kpa, double bore_mm,
                       double piston_mass_kg, double piston_accel_ms2,
                       double rod_tilt_deg, double rod_cross_section_mm2,
                       double rod_yield_mpa, RodLoadResult *out);

/* Rod beam cross-section from its catalogue width/thickness, mm^2 -- the
 * one geometric fact loads_rod_instant needs that is not already sitting
 * in a SliderState or CycleResult. */
double loads_rod_cross_section_mm2(double beam_width_mm, double beam_thickness_mm);

#endif
