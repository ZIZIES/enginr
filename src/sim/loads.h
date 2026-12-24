/* loads.h -- how hard the connecting rod is working, right now.
 *
 * A piston is pushed by cylinder pressure and dragged around by its own
 * inertia; the connecting rod is what carries the difference back to the
 * crank. At top dead centre on the power stroke the two work against each
 * other: gas pushes the piston down while its inertia tries to carry it on
 * up. At top dead centre on the exhaust stroke there is no gas pressure to
 * help, so the rod has to drag the piston to a stop on its own. That pull is
 * what snaps a rod on an over-revved engine, and it grows with the square
 * of rpm. The stress overlay and the failure check both read this number.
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
