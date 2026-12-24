/* fitment.h -- what is actually bolted on, one cylinder at a time.
 *
 * engine.c reads the crank, rods and pistons. This reads everything that has
 * to be there before any of that can make power: a bore to run in, a head to
 * close it, valves to let gas past, springs to shut them, a cam to open them,
 * fuel, and a spark. Whatever is missing is reported per cylinder, and the
 * cylinder does not fire.
 *
 * The rule is that parts which bolt on have to be joined on. Lying near the
 * engine does not count. The fuel tank and pump only have to exist, because a
 * hose in the catalogue is a fixed shape and cannot be routed between them.
 */
#ifndef ENGINR_FITMENT_H
#define ENGINR_FITMENT_H

#include "scene/scene.h"
#include "sim/engine.h"
#include "sim/solve.h"

typedef enum Need {
    /* without these the cylinder cannot hold pressure */
    NEED_BLOCK = 0,
    NEED_BORE,
    NEED_BORE_FIT,
    NEED_HEAD,
    NEED_INTAKE_VALVE,
    NEED_EXHAUST_VALVE,
    NEED_VALVE_ROOM,
    NEED_SPRINGS,
    /* without these it holds pressure but cannot fire */
    NEED_CAM,
    NEED_FUEL_METER,
    NEED_FUEL_PUMP,
    NEED_FUEL_TANK,
    NEED_PLUG,
    NEED_COIL,
    NEED_COUNT
} Need;

#define NEED_SEALING_COUNT NEED_CAM

typedef struct Fitment {
    unsigned missing[ENGINE_MAX_CYL];   /* one bit per Need, 0 = ready to fire */
    bool     sealed[ENGINE_MAX_CYL];
    int      firing, motored, open;     /* only cylinders with a piston */
    int      sample_cyl;                /* the one the airway was measured on, or -1 */
    bool     has_gasket;
    bool     lift_limited;              /* the springs bind before full lift */

    /* Everything here is filled in except the operating point. */
    EngineSpec spec;
} Fitment;

/* `ignition` is an IgnitionMode: a diesel needs neither plug nor coil. Also
 * sets EngineModel.cyl[].fires. */
void fitment_read(const Scene *s, EngineModel *m, int ignition, Fitment *out);

/* Says in plain words what `need` is holding up, naming the cylinders. */
void fitment_describe(const Fitment *f, const EngineModel *m, Need need, char *buf, int size);

/* The first thing stopping any cylinder from firing, or NEED_COUNT. */
Need fitment_first_missing(const Fitment *f, const EngineModel *m);

#endif
