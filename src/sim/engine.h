/* engine.h -- reads an engine out of the workspace.
 *
 * The user assembles parts; this works out what they built. It follows the
 * joints recorded when parts snapped together: a crankshaft, the rods hanging
 * off its journals, and the pistons on the far end of those rods. Everything
 * the simulation needs comes from the parts' own parameters, so there is no
 * second set of numbers to keep in step.
 */
#ifndef ENGINR_ENGINE_H
#define ENGINR_ENGINE_H

#include "scene/scene.h"
#include "sim/kinematics.h"

#define ENGINE_MAX_CYL 16

typedef struct CylinderModel {
    int    throw_index;       /* which crank journal it hangs off */
    int    rod_index;         /* scene index, -1 when missing     */
    int    piston_index;
    SliderCrank kin;
} CylinderModel;

typedef struct EngineModel {
    bool   has_crank;
    bool   runnable;          /* at least one complete crank-rod-piston chain */

    int    crank_index;
    int    block_index;
    int    head_index;

    int    throw_count;
    CylinderModel cyl[ENGINE_MAX_CYL];
    int    cyl_count;         /* cylinders with a rod attached */

    double stroke_mm, bore_mm, rod_mm;
    double displacement_cc;
    double rod_ratio;

    char   note[192];         /* why it is not runnable, when it is not */
} EngineModel;

/* Cheap enough to call every frame. */
void engine_build(const Scene *s, EngineModel *m);

/* Poses the crank and rods for a given crankshaft angle. Rotation about the
 * crank axis belongs to the simulation, so it is set absolutely rather than
 * added to whatever the part happens to be at -- otherwise every frame would
 * pile another turn on top of the last. Positions follow automatically
 * because the parts are jointed. */
void engine_apply_pose(Scene *s, const EngineModel *m, double crank_deg);

/* Firing order as crank angles over the full 720 degree four-stroke cycle. */
void engine_firing_angles(const EngineModel *m, double *out_deg, int *out_count);

#endif
