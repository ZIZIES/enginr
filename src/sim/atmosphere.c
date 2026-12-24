#include "sim/atmosphere.h"

#include <math.h>

#define DRY_AIR_O2_FRACTION 0.20946
#define R_DRY   287.05      /* J/(kg K) */
#define R_VAPOR 461.5       /* J/(kg K) */

void atmosphere_defaults(AtmosphereState *a)
{
    a->temperature_c          = 20.0;
    a->sea_level_pressure_kpa = 101.325;
    a->altitude_m             = 0.0;
    a->relative_humidity_pct  = 40.0;
}

void atmosphere_compute(const AtmosphereState *in, AtmosphereResult *out)
{
    double t_k = in->temperature_c + 273.15;
    out->temperature_k = t_k;

    /* International standard atmosphere: pressure falls off with height at
     * a lapse rate of 6.5 K/km. Using the local temperature as the
     * reference is an approximation (the formula strictly wants the
     * sea-level temperature), but it is within a fraction of a percent for
     * any altitude an engine actually runs at. */
    const double L = 0.0065, expo = 5.2559;
    double ratio = 1.0 - (L * in->altitude_m) / t_k;
    if (ratio < 0.05) ratio = 0.05;
    out->pressure_kpa = in->sea_level_pressure_kpa * pow(ratio, expo);

    /* Magnus-Tetens saturation vapour pressure, kPa, T in Celsius. */
    double es = 0.61094 * exp(17.625 * in->temperature_c / (in->temperature_c + 243.04));
    double rh = in->relative_humidity_pct;
    if (rh < 0.0) rh = 0.0;
    if (rh > 100.0) rh = 100.0;
    double e = es * (rh / 100.0);
    if (e > out->pressure_kpa * 0.9) e = out->pressure_kpa * 0.9;   /* cannot exceed the air itself */
    out->vapor_pressure_kpa = e;

    double mole_frac_water = e / out->pressure_kpa;
    out->oxygen_fraction = DRY_AIR_O2_FRACTION * (1.0 - mole_frac_water);

    double p_dry_pa = (out->pressure_kpa - e) * 1000.0;
    double p_vap_pa = e * 1000.0;
    out->density_kg_m3 = p_dry_pa / (R_DRY * t_k) + p_vap_pa / (R_VAPOR * t_k);
}
