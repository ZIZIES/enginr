/* solve.h -- the whole engine at one speed.
 *
 * Takes what the parts add up to and an operating point, and runs breathing,
 * combustion, fuel supply and friction together. The live simulation and the
 * dyno both go through here, so they cannot disagree.
 *
 * No UI, no scene, no raylib.
 */
#ifndef ENGINR_SOLVE_H
#define ENGINR_SOLVE_H

#include "sim/breathing.h"
#include "sim/cycle.h"
#include "sim/perf.h"

typedef struct FuelSupply {
    double injector_cc_min;     /* per cylinder at 3 bar, 0 = none      */
    double pump_bar, pump_l_h;  /* shared by every cylinder, 0 = none   */
    double jet_mm, venturi_mm;  /* carburettor, 0 = none                */
} FuelSupply;

typedef struct EngineSpec {
    CycleInputs cyc;            /* geometry, fuel and conditions; .lambda is what was asked for */
    Airway      air;
    bool        air_known;      /* false: use cyc.ve instead of working it out */
    FuelSupply  fuel;
    double      coil_kv, plug_gap_mm;   /* coil_kv 0 = do not check the spark */
    double      leak;           /* fraction of the charge lost past the seals */
    double      float_rpm;      /* where the valves stop following the cam, 0 = never */

    int firing, motored, open;  /* cylinders: lit, sealed but dead, not even sealed */
    bool want_dead;             /* work out a dead cylinder even if there are none */
} EngineSpec;

typedef struct EngineSolution {
    CycleResult fire;           /* a cylinder that fires, if any do      */
    CycleResult dead;           /* one that is only pumped up and down   */
    CycleResult open;           /* one that is open to the outside       */
    PerfResult  perf;           /* the whole engine                      */
    BreathTrace breath;         /* zeroed when it was not worked out     */

    double ve;
    double lambda;              /* what the cylinder really got          */
    bool   fuel_limited;        /* pump or injectors cannot keep up      */
    bool   weak_spark;          /* the coil cannot jump the gap          */
    double kv_needed;
    double float_loss;          /* fraction of the charge lost to valve float */
} EngineSolution;

/* One for the cylinders that fire, one for those that do not. */
typedef struct SolveCache {
    BreathCache fire, dead;
} SolveCache;

/* `cache` may be NULL. */
void engine_solve(const EngineSpec *spec, double rpm, double friction_mult,
                  SolveCache *cache, EngineSolution *out);

/* The cycle worth showing: a firing cylinder if there is one. */
const CycleResult *solution_main_cycle(const EngineSpec *spec, const EngineSolution *sol);

#endif
