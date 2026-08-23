/* atmosphere.h -- turns weather into numbers the combustion model can use.
 *
 * No UI, no scene. Given the conditions the environment panel lets the user
 * dial in, this works out three things the cylinder actually feels at the
 * intake: local barometric pressure, air density, and how much of that air
 * is actually oxygen once water vapour has diluted it.
 *
 * Two inputs combine to set pressure: `sea_level_pressure_kpa` is the
 * weather -- what a barometer reading is always corrected to, so a storm
 * system reads the same number whether you built the engine at the coast or
 * on a mountain -- and `altitude_m` is where the engine actually is. The
 * standard atmosphere formula combines them into the pressure the cylinder
 * really sees.
 */
#ifndef ENGINR_ATMOSPHERE_H
#define ENGINR_ATMOSPHERE_H

typedef struct AtmosphereState {
    double temperature_c;
    double sea_level_pressure_kpa;
    double altitude_m;
    double relative_humidity_pct;
} AtmosphereState;

typedef struct AtmosphereResult {
    double pressure_kpa;        /* actual local static pressure         */
    double temperature_k;
    double density_kg_m3;       /* humid air density                    */
    double oxygen_fraction;     /* by volume, diluted by water vapour   */
    double vapor_pressure_kpa;  /* partial pressure of water vapour     */
} AtmosphereResult;

void atmosphere_defaults(AtmosphereState *a);
void atmosphere_compute(const AtmosphereState *in, AtmosphereResult *out);

#endif
