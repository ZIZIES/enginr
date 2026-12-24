/* thermal.h -- what the engine does to the air, and what the air does back.
 *
 * Combustion hands real heat to the cylinder walls every cycle (already
 * computed by the Woschni term in sim/cycle.c) and friction hands more of
 * it to the oil. All of that has to go somewhere: into the metal, warming
 * it, until the metal is hot enough that it sheds heat to whatever is
 * moving past it -- still air, wind, rain, snow -- just as fast as
 * combustion is putting heat in. That balance point is the block
 * temperature, and it climbs or falls in real time; nothing here is a fixed
 * "engine temp" constant standing in for the real thing.
 *
 * No UI, no scene, no raylib.
 */
#ifndef ENGINR_THERMAL_H
#define ENGINR_THERMAL_H

#include "enginr.h"

/* Where heat stops being a number and starts being a problem. Above the
 * first the coolant is boiling. By the second the oil film is gone and the
 * pistons have grown tight in their bores: the engine seizes. */
#define THERMAL_OVERHEAT_C 130.0
#define THERMAL_SEIZE_C    220.0

typedef struct WeatherState {
    float sun_intensity;    /* 0..1: none to full midday sun on dark metal   */
    float rain_intensity;   /* 0..1: none to a downpour                      */
    float snow_intensity;   /* 0..1: none to heavy snow                      */
    float wind_speed_ms;    /* steady airflow over the engine bay            */
} WeatherState;

typedef struct ThermalInputs {
    double ambient_temp_c;
    WeatherState weather;

    double heat_in_watts;         /* combustion + friction heat right now    */
    double thermal_mass_j_per_c;  /* the engine metal's own heat capacity    */
    double radiator_area_m2;      /* 0 if the build has no radiator fitted   */
    double dt_s;
} ThermalInputs;

typedef struct ThermalResult {
    double block_temp_c;
    double heat_out_watts;
    double convection_coeff;      /* W/(m^2 K), for the readout              */
} ThermalResult;

/* Advances `*block_temp_c` by one timestep given the heat balance. The
 * caller owns the running temperature between calls; this function only
 * knows the physics of a single step. */
void thermal_step(double *block_temp_c, const ThermalInputs *in, ThermalResult *out);

/* Oil viscosity's effect on internal friction, as a multiplier on FMEP: 1.0
 * at normal operating temperature, climbing as the oil thickens in the
 * cold. Stays mild down to freezing -- real engines barely notice a cool
 * morning -- then gets steep below it, which is the range where engines
 * actually start struggling to crank over. */
double thermal_friction_multiplier(double block_temp_c);

/* True once it is cold enough that starting becomes a real fight rather
 * than a formality. */
bool thermal_hard_start(double block_temp_c);

#endif
