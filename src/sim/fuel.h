/* fuel.h -- what you can actually pour into the thing.
 *
 * Fuels are not interchangeable, and the differences here are the ones that
 * decide whether an engine runs at all:
 *
 *   Heating value  how much energy a kilogram carries.
 *   Stoich AFR     how much air that kilogram needs. Low-AFR fuels like
 *                  methanol need far more fuel for the same air, which is
 *                  why they make power despite a poor heating value.
 *   Volatility     whether enough of it is vapour at the plug to catch a
 *                  spark. This is the one that ruins kerosene in a petrol
 *                  engine: Jet-A barely evaporates at room temperature.
 *   Autoignition   the temperature at which it lights itself, which is what
 *                  a diesel relies on and what a petrol engine calls knock.
 *   Cetane         how briefly it hesitates before self-igniting.
 *   Octane         how stubbornly it refuses to self-ignite.
 *
 * A fuel that is good at one of the last two is bad at the other.
 */
#ifndef ENGINR_FUEL_H
#define ENGINR_FUEL_H

#include "enginr.h"

typedef struct FuelInfo {
    const char *id;
    const char *name;

    double lhv_mj_kg;         /* lower heating value, MJ/kg               */
    double stoich_afr;        /* kg air per kg fuel                       */
    double autoignition_c;    /* self-ignition temperature, degrees C     */
    double density_kg_m3;     /* liquid density at 15 C                   */

    double octane_ron;        /* resistance to knocking under a spark     */
    double cetane;            /* eagerness to self-ignite under pressure  */
    double rvp_kpa;           /* Reid vapour pressure: volatility at 38 C */
    double flame_speed_ms;    /* laminar flame speed, sets burn duration  */
    double heat_of_vap_kj_kg; /* charge cooling as it evaporates          */

    const char *note;
} FuelInfo;

int              fuel_count(void);
const FuelInfo  *fuel_at(int index);
int              fuel_index(const char *id);
const char *const *fuel_names(void);   /* for a combo box */

/* How readily a spark will light this fuel, 0 (never) to 1 (easily), at the
 * given charge temperature. Volatility dominates: a fuel that has not
 * evaporated cannot burn, however much energy it contains. */
double fuel_spark_ignitability(const FuelInfo *f, double charge_temp_k);

/* Ignition delay under compression, in milliseconds: how long the charge
 * sits at these conditions before it autoignites. `p_bar` and `temp_k` are
 * the conditions at the end of compression; `mean_piston_speed` gives the
 * chemistry slightly less real time per crank degree in a fast-turning
 * engine. Calibrated so a properly proportioned diesel (roughly 18:1
 * compression, mid-50s cetane) lands in the 0.5-1.5 ms real diesels show --
 * a handful of crank degrees at typical speed -- while an engine built with
 * too little compression to sustain compression ignition (this simulator
 * lets you try) shows a delay long enough to say so honestly. */
double fuel_ignition_delay_ms(const FuelInfo *f, double temp_k, double p_bar,
                              double mean_piston_speed);

/* Research octane number a spark engine needs at this compression ratio and
 * intake temperature. Above the fuel's own octane, it knocks. */
double fuel_octane_required(double compression_ratio, double intake_temp_k);

#endif
