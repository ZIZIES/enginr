#include "sim/loads.h"

#include <math.h>

double loads_rod_cross_section_mm2(double beam_width_mm, double beam_thickness_mm)
{
    if (beam_width_mm < 0.1) beam_width_mm = 0.1;
    if (beam_thickness_mm < 0.1) beam_thickness_mm = 0.1;
    return beam_width_mm * beam_thickness_mm;
}

void loads_rod_instant(double p_cyl_kpa, double p_crankcase_kpa, double bore_mm,
                       double piston_mass_kg, double piston_accel_ms2,
                       double rod_tilt_deg, double rod_cross_section_mm2,
                       double rod_yield_mpa, RodLoadResult *out)
{
    double bore_m = bore_mm * 0.001;
    double area_m2 = ENGINR_PI * 0.25 * bore_m * bore_m;

    /* Force pushing the piston down the bore, gas pressure over crankcase
     * pressure acting on the crown. */
    double f_gas = (p_cyl_kpa - p_crankcase_kpa) * 1000.0 * area_m2;

    /* The piston's own free-body equation: the rod supplies whatever force
     * is left once gas pressure has done its part of accelerating the
     * piston. Positive here means the rod is pushing the piston down
     * (compression, on the power stroke); negative means the rod is
     * pulling it back up (tension, mainly from inertia near the ends of
     * the stroke on the exhaust/intake strokes). */
    double f_axial = f_gas - piston_mass_kg * piston_accel_ms2;

    /* The rod is leaning at rod_tilt_deg off the cylinder axis, so only
     * part of that axial force actually runs along the rod's own length --
     * the rest is reacted sideways into the cylinder wall by the piston
     * skirt. Dividing by cos(tilt) recovers the force along the rod. */
    double cos_tilt = cos(rod_tilt_deg * DEG2RADF);
    if (fabs(cos_tilt) < 0.1) cos_tilt = (cos_tilt < 0.0) ? -0.1 : 0.1;
    double f_rod = f_axial / cos_tilt;

    double stress_pa = fabs(f_rod) / (rod_cross_section_mm2 * 1e-6);
    double stress_mpa = stress_pa / 1e6;

    if (rod_yield_mpa < 1.0) rod_yield_mpa = 1.0;

    out->force_n         = -f_rod;   /* report in the conventional tension-positive sign */
    out->stress_mpa       = stress_mpa;
    out->stress_fraction  = stress_mpa / rod_yield_mpa;
}
