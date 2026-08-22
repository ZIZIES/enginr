#include "sim/kinematics.h"

#include <math.h>

void kin_solve(const SliderCrank *c, double crank_deg, double rpm, SliderState *out)
{
    const double r = c->stroke_mm * 0.5;             /* crank throw radius */
    double l = c->rod_mm;
    if (l < r * 1.05) l = r * 1.05;                  /* a rod shorter than the throw cannot exist */

    double theta_deg = crank_deg + c->phase_deg;
    double th = theta_deg * (ENGINR_PI / 180.0);
    double s = sin(th), co = cos(th);

    /* S is the vertical part of the rod once it has swung sideways. */
    double S = sqrt(l * l - r * r * s * s);

    /* Distance below top dead centre. */
    double x = r * (1.0 - co) + (l - S);

    /* d/dtheta and d2/dtheta2 of that, so speed and acceleration are exact
     * rather than the usual small-angle approximation. */
    double dx  = r * s + (r * r * s * co) / S;
    double d2x = r * co + (r * r * (co * co - s * s)) / S
               + (r * r * r * r * s * s * co * co) / (S * S * S);

    double omega = rpm * 2.0 * ENGINR_PI / 60.0;     /* rad/s */

    out->angle_deg = fmod(theta_deg, 360.0);
    if (out->angle_deg < 0.0) out->angle_deg += 360.0;
    out->pos_mm    = x;
    out->height_mm = r * co + S;                     /* wrist pin above the crank axis */
    out->tilt_deg  = asin(clampd(-r * s / l, -1.0, 1.0)) * (180.0 / ENGINR_PI);
    out->vel_ms    = omega * dx * 0.001;
    out->accel_ms2 = omega * omega * d2x * 0.001;
    out->accel_g   = out->accel_ms2 / 9.80665;
}

double kin_peak_accel_g(const SliderCrank *c, double rpm)
{
    double peak = 0.0;
    SliderState st;
    for (int deg = 0; deg < 360; deg++) {
        kin_solve(c, (double)deg - c->phase_deg, rpm, &st);
        double a = fabs(st.accel_g);
        if (a > peak) peak = a;
    }
    return peak;
}

double kin_mean_piston_speed(double stroke_mm, double rpm)
{
    /* The piston covers two strokes per revolution. */
    return 2.0 * stroke_mm * 0.001 * rpm / 60.0;
}

double kin_swept_volume_cc(double bore_mm, double stroke_mm)
{
    double r_cm = bore_mm * 0.05;         /* mm diameter -> cm radius */
    double h_cm = stroke_mm * 0.1;
    return ENGINR_PI * r_cm * r_cm * h_cm;
}

double kin_rod_ratio(double rod_mm, double stroke_mm)
{
    if (stroke_mm < 1e-6) return 0.0;
    return rod_mm / stroke_mm;
}
