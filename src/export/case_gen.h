/* case_gen.h -- the auto-generated engine case.
 *
 * A case is not hand-parameterised like every other part in the catalogue,
 * because its size is not a free choice: it has to actually contain the
 * rotating assembly. This sweeps the crank through a full four-stroke
 * cycle, unions the piston/rod envelope with the block and head footprint
 * at every angle, and grows the result by a clearance gap -- then hands
 * those numbers to the ordinary "engine_case" catalogue part (see
 * part_table.c) as its params, exactly the way a user would type them in
 * by hand, just computed instead of guessed.
 */
#ifndef ENGINR_CASE_GEN_H
#define ENGINR_CASE_GEN_H

#include "raylib.h"
#include "scene/scene.h"
#include "sim/engine.h"

typedef struct CaseSpec {
    float length_mm, width_mm, height_mm;   /* outer shell, clearance included */
    float wall_mm;
    int   foot_count;
    float foot_spacing_mm;
    Vector3 center_world;                   /* where the case part should sit */
} CaseSpec;

/* False when there is no crank to wrap (em->has_crank is false). */
bool case_gen_compute(const Scene *s, const EngineModel *em, float clearance_mm, CaseSpec *out);

/* Adds a new "engine_case" instance sized from `spec`, or resizes the one
 * already in the scene so re-generating refits instead of piling up
 * duplicates. Returns the scene index, or -1 if the catalogue has no
 * "engine_case" row or the scene is full. */
int case_gen_apply(Scene *s, const CaseSpec *spec);

#endif
