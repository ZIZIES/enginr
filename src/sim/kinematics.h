/* kinematics.h -- crank-slider motion.
 *
 * The piston is tied to the crank by the connecting rod, and that linkage is
 * not a simple sine wave. Two things fall out of the geometry:
 *
 *   - The piston spends longer near the bottom than near the top, because the
 *     rod is at its most angled halfway down.
 *   - Peak acceleration at top dead centre is higher than at bottom dead
 *     centre, by roughly the ratio of throw radius to rod length.
 *
 * That second point is why rod-to-stroke ratio matters: a short rod snaps the
 * piston around TDC and rips at the rod bolts.
 *
 * Nothing here knows about the UI, the scene or raylib.
 */
#ifndef ENGINR_KINEMATICS_H
#define ENGINR_KINEMATICS_H

#include "enginr.h"

typedef struct SliderCrank {
    double stroke_mm;    /* full piston travel                   */
    double rod_mm;       /* rod centre-to-centre                 */
    double bore_mm;      /* only used for volume                 */
    double phase_deg;    /* where this throw sits on the crank   */
} SliderCrank;

typedef struct SliderState {
    double angle_deg;    /* this cylinder's own crank angle, 0 = TDC   */
    double pos_mm;       /* distance below top dead centre             */
    double height_mm;    /* pin height above the crank centreline      */
    double tilt_deg;     /* rod angle away from the cylinder axis      */
    double vel_ms;       /* piston speed, positive downwards           */
    double accel_ms2;    /* piston acceleration                        */
    double accel_g;
} SliderState;

/* Solves one cylinder at a given crankshaft angle and speed. */
void kin_solve(const SliderCrank *c, double crank_deg, double rpm, SliderState *out);

/* Largest |acceleration| anywhere in the revolution, in g. */
double kin_peak_accel_g(const SliderCrank *c, double rpm);

/* Mean piston speed, the number engine builders actually quote: it is what
 * limits how fast a given stroke can safely turn. m/s. */
double kin_mean_piston_speed(double stroke_mm, double rpm);

/* Swept volume of one cylinder, cc. */
double kin_swept_volume_cc(double bore_mm, double stroke_mm);

/* Rod length divided by stroke, the ratio engine builders quote. Below about
 * 1.5 the rod swings hard and hammers the piston into the bore wall; above
 * about 1.9 the motion is gentle but the engine gets tall. */
double kin_rod_ratio(double rod_mm, double stroke_mm);

#endif
