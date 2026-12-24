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
    double firing_deg;        /* crank angle of its power stroke, 0 .. 720 */
    bool   fires;             /* has a piston; fitment_read() narrows it to cylinders that can run */
    SliderCrank kin;

    /* Where this cylinder actually sits along the crank, world units (cm)
     * -- read straight off the piston (or rod) once joints are resolved,
     * not re-derived from the crank's own spacing parameter, so it is
     * exactly where the parts really are. Used for the balance couple. */
    double axial_pos_cm;

    /* Piston mass plus the (conventional) third of the rod that moves with
     * it rather than spinning with the crank pin -- what the balance
     * analysis calls the reciprocating mass. */
    double recip_mass_kg;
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
    int    piston_count;      /* cylinders with a rod AND a piston -- the ones that actually fire */

    double stroke_mm, bore_mm, rod_mm;
    double displacement_cc;
    double rod_ratio;

    /* Compression ratio, worked out from what is actually bolted together
     * rather than typed in: chamber + gasket + deck clearance - piston dome. */
    bool   has_head;
    double chamber_cc;
    double gasket_cc;
    double deck_cc;
    double crown_cc;
    double clearance_cc;
    double deck_clearance_mm;   /* piston crown to deck at top dead centre */
    double compression_ratio;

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

/* Cylinders with a rod, in firing order. Returns how many were written. */
int engine_firing_order(const EngineModel *m, int *out_cyl, double *out_deg, int max);

#endif
