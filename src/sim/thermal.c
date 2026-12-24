#include "sim/thermal.h"

#include <math.h>

void thermal_step(double *block_temp_c, const ThermalInputs *in, ThermalResult *out)
{
    double T = *block_temp_c;

    /* Two heat paths, because they work very differently. The bare block
     * and head shed heat to whatever air happens to be moving past them --
     * a poor conductor at the best of times. A fitted radiator is a
     * different proposition entirely: a pump is forcing coolant through
     * its tubes and (on anything with an engine actually running) a fan is
     * forcing air through its fins, so its effective heat transfer per
     * square metre is more than an order of magnitude higher than bare
     * metal in still air -- that gap is the entire reason radiators exist.
     * Both paths still pick up the same weather effects: wind helps a
     * little (ram air), rain and snow help a lot (a moving film of liquid
     * water pulls heat out far faster than air ever can, which is exactly
     * why hosing down a hot block can crack it). */
    double wind = clampd(in->weather.wind_speed_ms, 0.0, 40.0);
    double weather_boost = 12.0 * pow(wind, 0.7)
                          + (double)in->weather.rain_intensity * 250.0
                          + (double)in->weather.snow_intensity * 60.0;

    double h_block = 10.0 + weather_boost;
    /* Per square metre of radiator *face*: the fins behind it hold many
     * times that area, which is why the number is so large. */
    double h_radiator = 4500.0 + weather_boost * 4.0;

    /* The thermostat keeps coolant out of the radiator until the engine is
     * warm, or a big radiator would never let it warm up at all. Even shut
     * it bleeds a little. */
    h_radiator *= clampd((T - 82.0) / (95.0 - 82.0), 0.03, 1.0);

    const double block_area = 0.35;      /* bare block and head, always present */
    double heat_out = h_block * block_area * (T - in->ambient_temp_c)
                     + h_radiator * in->radiator_area_m2 * (T - in->ambient_temp_c);

    double total_area = block_area + in->radiator_area_m2;

    /* Dark engine metal sitting in direct sun picks up real heat even with
     * the engine stone cold and off. */
    double sun_load = (double)in->weather.sun_intensity * 500.0 * total_area * 0.4;

    double mass = (in->thermal_mass_j_per_c > 1.0) ? in->thermal_mass_j_per_c : 1.0;
    double dT = ((in->heat_in_watts + sun_load) - heat_out) * in->dt_s / mass;

    T += dT;
    /* Metal cannot sit below the air around it, nor usefully above where
     * the fuel inside it is burning. */
    T = clampd(T, in->ambient_temp_c - 5.0, 1200.0);

    *block_temp_c = T;
    if (out) {
        out->block_temp_c    = T;
        out->heat_out_watts  = heat_out;
        /* An area-weighted average of the two paths, just for display --
         * the split calculation above is what actually drives the model. */
        out->convection_coeff = (h_block * block_area + h_radiator * in->radiator_area_m2) / total_area;
    }
}

double thermal_friction_multiplier(double block_temp_c)
{
    if (block_temp_c >= 90.0) return 1.0;
    if (block_temp_c >= 0.0) {
        /* Warmed up to freezing: friction creeps up gently as the oil
         * thickens -- about 50% worse right at the edge of freezing. */
        return 1.0 + 0.5 * (90.0 - block_temp_c) / 90.0;
    }
    /* Below freezing the oil thickens fast: every 25 degrees colder is
     * roughly another two-thirds on top of where it already was. */
    double m = 1.5 * exp(-block_temp_c / 25.0);
    return clampd(m, 1.5, 8.0);
}

bool thermal_hard_start(double block_temp_c)
{
    return block_temp_c < -15.0;
}
