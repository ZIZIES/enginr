#include "sim/balance.h"

#include <math.h>
#include <string.h>

/* Peak amplitude of sum_i [ amp_i * cos(harmonic * theta_i) ] over one
 * revolution, found by adding each cylinder's contribution as a phasor
 * (a 2D vector at angle harmonic*theta_i) and taking the length of the
 * result -- exactly how AC circuit analysis adds sinusoids of the same
 * frequency but different phase, which is exactly what this is. */
static double phasor_sum(const EngineModel *m, double harmonic,
                         double (*amplitude)(const CylinderModel *))
{
    double sx = 0.0, sy = 0.0;
    for (int c = 0; c < m->throw_count; c++) {
        const CylinderModel *cy = &m->cyl[c];
        if (cy->rod_index < 0) continue;
        double amp = amplitude(cy);
        if (amp == 0.0) continue;
        double theta = cy->kin.phase_deg * (ENGINR_PI / 180.0) * harmonic;
        sx += amp * cos(theta);
        sy += amp * sin(theta);
    }
    return sqrt(sx * sx + sy * sy);
}

static double g_omega2;   /* scratch shared with the amplitude callbacks below */

static double primary_amp(const CylinderModel *cy)
{
    double r_m = cy->kin.stroke_mm * 0.0005;      /* mm stroke -> m throw radius */
    return cy->recip_mass_kg * g_omega2 * r_m;
}
static double secondary_amp(const CylinderModel *cy)
{
    double r_m = cy->kin.stroke_mm * 0.0005;
    double l_m = cy->kin.rod_mm * 0.001;
    if (l_m < 1e-6) return 0.0;
    return cy->recip_mass_kg * g_omega2 * r_m * (r_m / l_m);
}
static double primary_moment_amp(const CylinderModel *cy)
{
    return primary_amp(cy) * (cy->axial_pos_cm * 0.01);   /* cm -> m */
}
static double secondary_moment_amp(const CylinderModel *cy)
{
    return secondary_amp(cy) * (cy->axial_pos_cm * 0.01);
}

void balance_compute(const EngineModel *m, double rpm, BalanceResult *out)
{
    memset(out, 0, sizeof(*out));
    if (m->throw_count == 0 || rpm <= 0.0) return;

    double omega = rpm * 2.0 * ENGINR_PI / 60.0;
    g_omega2 = omega * omega;

    /* Moments want to be taken about the assembly's own centre, not an
     * arbitrary zero, or shifting every part the same distance sideways
     * would change a couple that should not care where the crank happens
     * to sit in space. */
    double x_sum = 0.0;
    int n = 0;
    for (int c = 0; c < m->throw_count; c++) {
        if (m->cyl[c].rod_index < 0) continue;
        x_sum += m->cyl[c].axial_pos_cm;
        n++;
    }
    double x_mean = (n > 0) ? x_sum / n : 0.0;

    /* Recentre a scratch copy so the moment callbacks above see positions
     * relative to that mean rather than the raw scene coordinate. */
    EngineModel centred = *m;
    for (int c = 0; c < centred.throw_count; c++)
        centred.cyl[c].axial_pos_cm -= x_mean;

    out->primary_force_n     = phasor_sum(m, 1.0, primary_amp);
    out->secondary_force_n   = phasor_sum(m, 2.0, secondary_amp);
    out->primary_couple_nm   = phasor_sum(&centred, 1.0, primary_moment_amp);
    out->secondary_couple_nm = phasor_sum(&centred, 2.0, secondary_moment_amp);

    /* A rough single-number feel: scale the primary force against the
     * weight of a single 90 mm piston doing the shaking on its own at a
     * fast idle, which lands "smooth" engines under 100 and genuinely
     * buzzy ones (an unbalanced single, a 360 twin) well over it. */
    double reference_n = 0.5 * g_omega2 * 0.045;
    if (reference_n < 1.0) reference_n = 1.0;
    out->roughness_index = 100.0 * (out->primary_force_n + 0.4 * out->secondary_force_n) / reference_n;
}
