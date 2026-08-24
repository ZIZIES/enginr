/* balance.h -- how much the reciprocating assembly shakes.
 *
 * A piston does not move at constant speed, so accelerating it back and
 * forth every revolution pushes back on whatever it is bolted to with a
 * force nothing cancels unless another cylinder happens to be pushing the
 * opposite way at the same instant. That reaction is what a rigidly
 * mounted engine hands to its mounts, and what a rider or driver actually
 * feels as buzz.
 *
 * The piston's exact acceleration (sim/kinematics.c) has, to the accuracy
 * that matters here, two harmonics: a "primary" term at crank frequency and
 * a "secondary" term at twice crank frequency, the second coming from the
 * rod swinging side to side as it turns rather than staying parallel to the
 * bore. Depending on crank phasing, each cylinder's harmonics can cancel
 * another's or pile on top of it -- this is the entire reason an inline
 * four is famous for being smooth and an inline two is famous for not
 * being, even though both are built from the same parts.
 *
 * No UI, no scene, no rendering: this reads only what engine_build() (see
 * sim/engine.h) has already worked out about the assembly.
 */
#ifndef ENGINR_BALANCE_H
#define ENGINR_BALANCE_H

#include "sim/engine.h"

typedef struct BalanceResult {
    /* Peak net force along the cylinder axis, one crank revolution's
     * worth, newtons. Zero means that harmonic fully cancels across the
     * cylinders present. */
    double primary_force_n;
    double secondary_force_n;

    /* Peak net rocking couple about the crank's own centre -- what you get
     * when equal and opposite forces act at different points along the
     * crank instead of at the same point, newton-metres. A classic 180
     * degree twin cancels its primary force to zero but is left with a
     * primary couple instead: the crank centre does not shake up and down,
     * but the whole engine rocks end to end. */
    double primary_couple_nm;
    double secondary_couple_nm;

    /* A single 0..100-ish number for the readout: primary force scaled
     * against a broadly "this would feel rough in your hands" reference,
     * so different engines can be compared at a glance. Not a physical
     * unit, just a ranking. */
    double roughness_index;
} BalanceResult;

void balance_compute(const EngineModel *m, double rpm, BalanceResult *out);

#endif
