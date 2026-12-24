/* breathing.h -- how much air actually gets in, and how the rest gets out.
 *
 * Volumetric efficiency used to be a number you typed. Here it is worked out
 * by following the gas through one whole cycle in small time steps:
 *
 *     outside -> filter -> throttle -> plenum -> runner -> port -> valve -> cylinder
 *     cylinder -> valve -> port -> primary pipe -> collector -> pipe, muffler
 *
 * The cylinder, plenum and ports are volumes holding a mass of gas. Valves
 * and throttles are holes, passing whatever compressible flow the pressures
 * either side of them drive, up to the speed of sound. The gas in the pipes
 * has inertia. That last part is what makes runner length matter: once the
 * column is moving it keeps on filling the cylinder after bottom dead
 * centre, if the valve is still open and the timing is right.
 *
 * No waves are traced along the pipes, so each pipe has one tuned speed
 * rather than a whole series of them.
 *
 * No UI, no scene, no raylib.
 */
#ifndef ENGINR_BREATHING_H
#define ENGINR_BREATHING_H

#include "sim/cycle.h"

/* Everything the gas has to squeeze past. All doubles, and zeroed before it
 * is filled in, so that two of them can be compared byte for byte. */
typedef struct Airway {
    /* valves, per cylinder */
    double in_count, in_dia_mm, in_stem_mm, in_seat_deg;
    double ex_count, ex_dia_mm, ex_stem_mm, ex_seat_deg;
    double in_lift_mm, ex_lift_mm;      /* at the valve, rocker ratio included */
    double duration_deg;

    /* intake; `has_plenum` 0 means the ports open straight to what feeds them */
    double has_plenum, plenum_l;
    double runner_len_mm, runner_dia_mm;
    double throttle_dia_mm;             /* 0 = none fitted */
    double throttle_open_deg;
    double venturi_mm;                  /* 0 = no carburettor */
    double filter_full_flow_m3s;        /* 0 = no filter */
    double filter_loss;                 /* fraction of pressure lost at full flow */
    double in_share;                    /* cylinders fed by the same throttle */

    /* exhaust */
    double primary_len_mm, primary_dia_mm;
    double back_k;                      /* loss downstream, in dynamic heads of ... */
    double back_area_mm2;               /* ... the gas speed through this area      */
    double ex_share;
} Airway;

/* The gas exchange half of the cycle, ready for cycle_run() to use. */
typedef struct BreathTrace {
    int    evo_deg, ivc_deg;
    double m_fresh_kg, m_burnt_kg;      /* in the cylinder once the valve shuts */
    double t_ivc_k;
    double ve;                          /* fresh air trapped / swept volume of outside air */
    double manifold_kpa;                /* average */
    double back_kpa;                    /* average, at the collector */
    double peak_in_mach;                /* through the intake valve */
    double p_kpa[CYCLE_SAMPLES];        /* only the open part is filled in */
    double t_k[CYCLE_SAMPLES];
} BreathTrace;

/* Remembers recent answers. An engine that is idling or being revved keeps
 * coming back to speeds it has just been at. The caller owns it. */
#define BREATH_CACHE_SLOTS 24

typedef struct BreathSlot {
    bool        valid;
    CycleInputs cyc;
    Airway      air;
    BreathTrace trace;
} BreathSlot;

typedef struct BreathCache {
    BreathSlot slot[BREATH_CACHE_SLOTS];
    int        next;            /* the one to overwrite, oldest first */
} BreathCache;

/* Solves the gas exchange together with the closed cycle, since each one
 * starts from where the other ends. `cache` may be NULL. */
void breathing_solve(const CycleInputs *cyc, const Airway *air,
                     BreathCache *cache, BreathTrace *out);

#endif
