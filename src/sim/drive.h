/* drive.h -- what makes the crank actually turn.
 *
 * Everything else in sim/ answers "what would this engine do at n rpm". This
 * is where n comes from. The crank is one heavy lump with one angle and one
 * speed, and every fraction of a millisecond it is pushed by the pressure in
 * each cylinder at that instant, helped by the starter, and held back by
 * friction and whatever load is on the end of it.
 *
 * Nothing here says "idle" or "stall". An engine idles where the little air
 * it is given makes just enough torque to beat its own friction, and stalls
 * when it has not got enough momentum to get over the next compression.
 *
 * No UI, no raylib.
 */
#ifndef ENGINR_DRIVE_H
#define ENGINR_DRIVE_H

#include "scene/scene.h"
#include "sim/engine.h"
#include "sim/cycle.h"

/* Slowest the starter has to be turning things before a spark catches. */
#define DRIVE_FIRE_MIN_RPM    60.0

typedef struct DriveCylinder {
    SliderCrank        kin;
    double             firing_deg;
    double             recip_kg;
    bool               can_fire;
    const CycleResult *lit, *dead;  /* pressure when it fires, and when it does not; never NULL */
} DriveCylinder;

typedef struct DriveInputs {
    int           count;
    DriveCylinder cyl[ENGINE_MAX_CYL];

    double bore_mm, stroke_mm;
    double p_ambient_kpa;
    double inertia_kgm2;        /* everything that spins */
    double friction_mult;

    double load_nm;             /* resists turning, never drives it */
    double starter_nm;          /* torque at a standstill, 0 = not engaged */
    bool   ignition_on;         /* spark, or injection for a diesel */
    double ignition_deg;        /* before top dead centre */
    double limiter_rpm;         /* 0 = none */
} DriveInputs;

typedef struct DriveState {
    double angle_deg;                   /* 0 .. 720 */
    double omega;                       /* rad/s; can briefly go backwards */
    double rpm_avg;                     /* smoothed over roughly a revolution */
    bool   lit[ENGINE_MAX_CYL];         /* did this cylinder's current cycle light? */
    int    fired;                       /* power strokes since the engine was built */
    double since_fired_s;
    bool   limiting;                    /* the last spark due was cut */
} DriveState;

/* Starter motors run out of pull as they speed up. */
#define DRIVE_STARTER_FREE_RPM  380.0

/* Moves the crank on by `dt` seconds. Returns how far it turned, degrees. */
double drive_advance(DriveState *d, const DriveInputs *in, double dt);

/* Inertia of the crank and everything joined to it that spins, kg m^2. */
double drive_inertia(const Scene *s, const EngineModel *m);

/* A part of this kind that turns with the crank, or -1. */
int drive_find_on_crank(const Scene *s, const EngineModel *m, const char *id);

/* Torque a clutch can pass before it slips, Nm. */
double drive_clutch_capacity_nm(const PartInstance *clutch);

/* Holds an engine at its idle speed by letting a little air (or, in a
 * diesel, fuel) past a closed throttle. Everything is 0 .. 1. */
typedef struct IdleControl {
    double integral;
    double output;
} IdleControl;

void idle_control_step(IdleControl *ic, double rpm, double target_rpm, bool pedal_released, double dt);

#endif
