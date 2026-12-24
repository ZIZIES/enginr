/* cycle.h -- what happens inside one cylinder over 720 degrees.
 *
 * This is a single-zone model: the gas in the cylinder is treated as one
 * lump at one pressure and one temperature, which is the standard way to
 * get a realistic pressure trace without meshing the combustion chamber.
 *
 * Over the closed part of the cycle it integrates the first law of
 * thermodynamics one crank degree at a time:
 *
 *     dp/dtheta = -gamma * (p/V) * dV/dtheta          <- piston doing work
 *               + (gamma - 1)/V * (dQ_burn - dQ_wall) <- fuel burning, heat lost
 *
 * Burning follows a Wiebe function, the usual S-shaped curve for how fuel
 * mass is consumed once the flame gets going. Heat lost to the walls uses
 * Woschni's correlation. Knock is predicted with the Douaud and Eyzat
 * induction-time integral: if the unburnt end gas cooks for long enough
 * before the flame reaches it, it goes off by itself.
 *
 * No UI, no scene, no raylib.
 */
#ifndef ENGINR_CYCLE_H
#define ENGINR_CYCLE_H

#include "enginr.h"
#include "sim/fuel.h"

#define CYCLE_SAMPLES 721      /* one sample per crank degree, 0 .. 720 */

typedef enum IgnitionMode {
    IGN_SPARK = 0,             /* a plug lights it                       */
    IGN_COMPRESSION            /* the heat of compression lights it      */
} IgnitionMode;

struct BreathTrace;

typedef struct CycleInputs {
    /* geometry */
    double bore_mm, stroke_mm, rod_mm;
    double clearance_cc;        /* everything above the piston at TDC */

    /* charge and fuel */
    int          fuel;
    IgnitionMode ignition;
    double lambda;              /* 1 = chemically correct, above 1 = lean */
    double ve;                  /* volumetric efficiency, 0 .. 1.2        */

    /* operating point */
    double rpm;
    double spark_advance_deg;   /* degrees before firing top dead centre  */
    double p_intake_kpa;
    double t_intake_k;
    double p_exhaust_kpa;
    double t_wall_k;
    double oxygen_fraction;     /* 0.209 for dry air; humidity dilutes it */

    bool   motored;             /* turn it over without lighting anything */

    /* What the breathing model worked out. NULL falls back on `ve`, fixed
     * valve timing and a rough guess at the gas exchange. */
    const struct BreathTrace *breath;
} CycleInputs;

typedef struct CycleResult {
    double p[CYCLE_SAMPLES];    /* kPa, absolute                */
    double v[CYCLE_SAMPLES];    /* cc                           */
    double t[CYCLE_SAMPLES];    /* K                            */
    double xb[CYCLE_SAMPLES];   /* fraction of the fuel burnt   */

    double compression_ratio;
    double displacement_cc;
    double trapped_mass_g;
    double fuel_mass_mg;
    double residual_fraction;

    bool   ignited;
    double soc_deg;             /* crank angle combustion actually started */
    double burn_duration_deg;
    double comb_efficiency;     /* 0 .. 1 of the fuel that releases heat   */
    double ignition_delay_deg;  /* compression ignition only               */
    double ignitability;        /* spark ignition only, 0 .. 1             */

    double peak_p_kpa, peak_p_deg, peak_t_k;
    double knock_integral;      /* 1 or more means the end gas self-ignited */
    double knock_deg;
    double octane_required;

    double imep_gross_kpa;      /* the closed part of the loop  */
    double pmep_kpa;            /* the pumping loop, negative when throttled */
    double imep_net_kpa;
    double work_j;              /* net indicated work per cycle per cylinder */

    /* Heat handed to the cylinder wall over one closed cycle (Woschni),
     * Joules per cylinder. This is real heat that has to go somewhere --
     * the thermal model sums it across the firing cylinders to find out
     * how fast the block is actually being heated by combustion. */
    double wall_heat_j;

    char   note[256];           /* the plain-language verdict */
} CycleResult;

void cycle_run(const CycleInputs *in, CycleResult *out);

/* Clearance volume that produces a given compression ratio, and the reverse. */
double cycle_compression_ratio(double bore_mm, double stroke_mm, double clearance_cc);

#endif
