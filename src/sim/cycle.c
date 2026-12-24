#include "sim/cycle.h"
#include "sim/breathing.h"

#include <math.h>
#include <string.h>
#include <stdio.h>

#define R_AIR      287.0        /* J/(kg K)  */
#define CP_AIR     1005.0       /* J/(kg K)  */

/* Valve timing to assume when there is no breathing model to ask, in degrees
 * after firing top dead centre. The cylinder is sealed from inlet valve
 * closing round to exhaust valve opening, and that closed window is the part
 * worth integrating. */
#define DEFAULT_EVO_DEG    140.0     /* exhaust opens, 40 deg before BDC   */
#define DEFAULT_IVC_DEG    570.0     /* inlet closes, 30 deg after BDC     */

static double piston_x_mm(double theta_deg, double r, double l)
{
    double th = theta_deg * ENGINR_PI / 180.0;
    double s = sin(th);
    double S = sqrt(l * l - r * r * s * s);
    return r * (1.0 - cos(th)) + (l - S);
}

/* d(position)/d(theta) in mm per radian. */
static double piston_dx_mm(double theta_deg, double r, double l)
{
    double th = theta_deg * ENGINR_PI / 180.0;
    double s = sin(th), c = cos(th);
    double S = sqrt(l * l - r * r * s * s);
    return r * s + (r * r * s * c) / S;
}

double cycle_compression_ratio(double bore_mm, double stroke_mm, double clearance_cc)
{
    double swept = ENGINR_PI * (bore_mm * 0.05) * (bore_mm * 0.05) * (stroke_mm * 0.1);
    if (clearance_cc < 0.05) clearance_cc = 0.05;
    return (swept + clearance_cc) / clearance_cc;
}

/* Ratio of specific heats, falling as the gas gets hot. */
static double gamma_of(double t_k)
{
    return clampd(1.40 - 0.00006 * (t_k - 300.0), 1.24, 1.40);
}

/* Wiebe: the S-curve of how much fuel has burnt so far. */
static double wiebe(double theta, double soc, double duration)
{
    if (duration < 1.0) duration = 1.0;
    double x = (theta - soc) / duration;
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return 1.0;
    return 1.0 - exp(-5.0 * x * x * x);
}

void cycle_run(const CycleInputs *in, CycleResult *out)
{
    memset(out, 0, sizeof(*out));

    const FuelInfo *f = fuel_at(in->fuel);
    const BreathTrace *br = in->breath;
    const double evo = br ? (double)br->evo_deg : DEFAULT_EVO_DEG;
    const double ivc = br ? (double)br->ivc_deg : DEFAULT_IVC_DEG;

    const double r_mm = in->stroke_mm * 0.5;
    double l_mm = in->rod_mm;
    if (l_mm < r_mm * 1.05) l_mm = r_mm * 1.05;

    const double area_cm2 = ENGINR_PI * (in->bore_mm * 0.05) * (in->bore_mm * 0.05);
    const double swept_cc = area_cm2 * in->stroke_mm * 0.1;
    double vc_cc = in->clearance_cc;
    if (vc_cc < 0.05) vc_cc = 0.05;

    out->displacement_cc   = swept_cc;
    out->compression_ratio = (swept_cc + vc_cc) / vc_cc;

    const double sp = 2.0 * in->stroke_mm * 0.001 * in->rpm / 60.0;   /* mean piston speed */
    const double bore_m = in->bore_mm * 0.001;
    const double area_m2 = ENGINR_PI * bore_m * bore_m * 0.25;
    const double clearance_h_m = (vc_cc * 1e-6) / area_m2;

    /* ---- volume and its slope, for every crank degree ------------------ */
    for (int i = 0; i < CYCLE_SAMPLES; i++) {
        double th = (double)i;
        out->v[i] = vc_cc + area_cm2 * piston_x_mm(fmod(th, 360.0), r_mm, l_mm) * 0.1;
    }

    /* ---- charge trapped at inlet valve closing ------------------------- */
    double p_int = in->p_intake_kpa * 1000.0;      /* Pa */
    double p_exh = in->p_exhaust_kpa * 1000.0;

    /* Volumetric efficiency is fresh air drawn in, as a fraction of what the
     * swept volume would hold at outside density. Everything about the
     * trapped charge follows from that mass -- a half-filled cylinder has
     * half the pressure in it, not just half the fuel. */
    double m_air = clampd(in->ve, 0.05, 1.4) * p_int * (swept_cc * 1e-6) / (R_AIR * in->t_intake_k);

    /* Burnt gas from last time still fills the clearance volume. It is hot,
     * so there is much less of it by mass than by volume. */
    const double t_res = 1000.0;                              /* K */
    double m_res   = p_exh * (vc_cc * 1e-6) / (R_AIR * t_res);
    if (br) { m_air = br->m_fresh_kg; m_res = br->m_burnt_kg; }
    double m_total = m_air + m_res;                           /* kg */
    double f_res   = m_res / m_total;
    out->residual_fraction = f_res;

    /* Fuel mass. Lambda above 1 means less fuel than the air could burn. */
    double afr = f->stoich_afr * (in->lambda > 0.05 ? in->lambda : 0.05);
    /* Thin air, from humidity or altitude, needs proportionally less fuel. */
    double o2_scale = clampd(in->oxygen_fraction / 0.209, 0.5, 1.2);
    double m_fuel = in->motored ? 0.0 : m_air * o2_scale / afr;

    out->trapped_mass_g = m_total * 1000.0;
    out->fuel_mass_mg   = m_fuel * 1e6;

    /* The fresh charge picks up heat from the ports and valves on its way
     * in, then mixes with the residual. */
    double t_fresh = in->t_intake_k + 0.25 * (in->t_wall_k - in->t_intake_k);
    double t_ivc = br ? br->t_ivc_k : t_fresh * (1.0 - f_res) + t_res * f_res;

    /* Evaporating the fuel cools the charge. This is most of why methanol
     * makes power: it takes three times the heat of petrol to vaporise. A
     * compression ignition engine injects at the end of compression, so its
     * fuel is not there yet to cool anything. */
    if (in->ignition == IGN_SPARK) {
        double dt_evap = (m_fuel * f->heat_of_vap_kj_kg * 1000.0) / (m_total * CP_AIR);
        t_ivc -= clampd(dt_evap, 0.0, 120.0);
    }
    if (t_ivc < 200.0) t_ivc = 200.0;

    /* Pressure is whatever that much gas at that temperature exerts, so it
     * agrees with the temperature the integration below starts from. */
    double p_ivc = m_total * R_AIR * t_ivc / (out->v[(int)ivc] * 1e-6);

    /* ---- can this fuel be lit this way? ------------------------------- */
    double q_total = m_fuel * f->lhv_mj_kg * 1e6;    /* J if it all burns */
    double eff = 0.0;
    double soc = 0.0;
    bool ignited = false;

    /* Temperature at the end of compression, needed by both ignition modes. */
    double n_poly = 1.34;
    double t_comp = t_ivc * pow(out->compression_ratio, n_poly - 1.0);
    double p_comp_bar = (p_ivc * pow(out->compression_ratio, n_poly)) / 1e5;

    if (in->motored) {
        snprintf(out->note, sizeof(out->note), "Turning over without firing.");
    } else if (in->ignition == IGN_SPARK) {
        double ign = fuel_spark_ignitability(f, in->t_intake_k);
        out->ignitability = ign;
        soc = 720.0 - clampd(in->spark_advance_deg, 0.0, 60.0);

        if (ign < 0.14) {
            ignited = false;
            snprintf(out->note, sizeof(out->note),
                     "%s will not light from a spark: at %.0f C its vapour pressure is only "
                     "%.1f kPa, so there is almost nothing in the cylinder for the plug to "
                     "ignite. It wants compression ignition.",
                     f->name, in->t_intake_k - 273.15, f->rvp_kpa);
        } else {
            ignited = true;
            /* Below about half, it lights unevenly and leaves fuel unburnt. */
            double quality = clampd((ign - 0.14) / 0.46, 0.0, 1.0);
            eff = 0.97 * (0.35 + 0.65 * quality);
            if (ign < 0.55)
                snprintf(out->note, sizeof(out->note),
                         "%s barely evaporates at this temperature, so the flame is patchy "
                         "and a lot of the fuel leaves unburnt.", f->name);
        }
    } else {
        /* Compression ignition: the charge has to get hotter than the fuel
         * will tolerate before it lights itself. */
        double need_k = f->autoignition_c + 273.15;
        out->ignition_delay_deg = 0.0;

        if (t_comp < need_k + 40.0) {
            ignited = false;
            snprintf(out->note, sizeof(out->note),
                     "Compression only reaches %.0f C, short of the %.0f C %s needs to light "
                     "itself. Raise the compression ratio or warm the intake.",
                     t_comp - 273.15, f->autoignition_c, f->name);
        } else {
            double inj_deg = 720.0 - clampd(in->spark_advance_deg, 0.0, 40.0);
            double delay_ms = fuel_ignition_delay_ms(f, t_comp, p_comp_bar, sp);
            double delay_deg = delay_ms * 6.0 * in->rpm / 1000.0;
            out->ignition_delay_deg = delay_deg;
            soc = inj_deg + delay_deg;
            ignited = true;

            if (delay_deg > 100.0) {
                /* The charge takes so long to light that the flame never
                 * gets a proper run before the exhaust valve opens: whatever
                 * heat it does release mostly leaves up the tailpipe rather
                 * than pushing the piston. A compression ratio this low
                 * simply cannot sustain compression ignition. */
                eff = 0.94 * clampd(1.0 - (delay_deg - 25.0) / 130.0, 0.03, 1.0);
                snprintf(out->note, sizeof(out->note),
                         "%s needs %.0f crank degrees to autoignite here -- this compression "
                         "ratio is too low to sustain compression ignition. A real diesel "
                         "needs roughly 16:1 or higher; raise the compression ratio.",
                         f->name, delay_deg);
            } else if (delay_deg > 25.0) {
                /* A long wait piles up fuel that then all goes off at once:
                 * this is diesel knock, and it is what low cetane sounds
                 * like in a compression ignition engine. */
                eff = 0.94 * clampd(1.0 - (delay_deg - 25.0) / 130.0, 0.25, 1.0);
                snprintf(out->note, sizeof(out->note),
                         "%s has a cetane number of only %.0f, so it hesitates %.0f crank "
                         "degrees before lighting. That much fuel going off at once is diesel "
                         "knock, and it hammers the bearings.",
                         f->name, f->cetane, delay_deg);
            } else {
                eff = 0.94;
            }
        }
    }

    /* Too rich and there is not enough oxygen; too lean and the flame
     * struggles to cross the chamber at all. */
    if (ignited) {
        double lam = in->lambda;
        if (lam < 1.0) eff *= clampd(lam, 0.35, 1.0);
        /* A diesel's flame burns round each droplet, where there is always a
         * good mixture, so it runs as lean as it likes. */
        else if (lam > 1.35 && in->ignition == IGN_SPARK) eff *= clampd(1.0 - (lam - 1.35) * 1.1, 0.0, 1.0);
        if (eff < 0.02) {
            ignited = false;
            snprintf(out->note, sizeof(out->note),
                     "Mixture is too far off (lambda %.2f) for a flame to cross the chamber.", lam);
        }
    }
    out->comb_efficiency = eff;
    out->ignited = ignited;
    out->soc_deg = soc;

    /* ---- how long the burn takes -------------------------------------- */
    double lam_local = (in->ignition == IGN_COMPRESSION && in->lambda > 1.2) ? 1.2 : in->lambda;
    double lam_factor = exp(-3.2 * (lam_local - 0.9) * (lam_local - 0.9));
    double s_turb = f->flame_speed_ms * (5.0 + 4.5 * sp) * lam_factor;
    if (s_turb < 0.3) s_turb = 0.3;
    double burn_ms = (bore_m * 0.5) / s_turb * 1000.0;
    double burn_deg = clampd(burn_ms * 6.0 * in->rpm / 1000.0, 8.0, 160.0);
    if (in->ignition == IGN_COMPRESSION) burn_deg = clampd(burn_deg * 1.25, 12.0, 170.0);
    out->burn_duration_deg = burn_deg;

    /* ---- integrate the closed part of the cycle ------------------------ */
    const double dtheta = 0.25;                       /* degrees per substep */
    const double dt_s = dtheta / (6.0 * (in->rpm > 1.0 ? in->rpm : 1.0));
    const int    span = (int)((720.0 - ivc + evo) / dtheta);

    double p = p_ivc;                                  /* Pa */
    double t = t_ivc;
    double last_deg = -1.0;

    /* The knock correlation wants the temperature of the *unburnt* end gas
     * ahead of the flame, not the single-zone bulk average -- once a good
     * fraction of the charge has burnt, the bulk average is dragged up
     * towards flame temperature (2000+ K) and would make every engine look
     * like it is about to detonate. Zones share the same pressure, so the
     * unburnt charge is tracked separately by isentropically compressing it
     * from the state at inlet valve closing using the whole cylinder's
     * pressure trace -- the standard simplification for a single-zone model
     * that still wants a knock estimate. */
    const double gamma_unburned = 1.32;
    double knock_i = 0.0;
    double knock_full = 0.0;                           /* never latched */
    bool   knocked_yet = false;
    out->octane_required = fuel_octane_required(out->compression_ratio, in->t_intake_k);

    for (int k = 0; k <= span; k++) {
        double theta = fmod(ivc + (double)k * dtheta, 720.0);

        double v_cc = vc_cc + area_cm2 * piston_x_mm(fmod(theta, 360.0), r_mm, l_mm) * 0.1;
        double v_m3 = v_cc * 1e-6;
        double dv_m3 = area_cm2 * piston_dx_mm(fmod(theta, 360.0), r_mm, l_mm) * 0.1 * 1e-6;

        double g = gamma_of(t);

        /* heat released this step */
        double xb0 = ignited ? wiebe(theta < ivc ? theta + 720.0 : theta, soc, burn_deg) : 0.0;
        double xb1 = ignited ? wiebe((theta < ivc ? theta + 720.0 : theta) + dtheta, soc, burn_deg) : 0.0;
        double dq_burn = q_total * eff * (xb1 - xb0);

        /* heat lost to the walls (Woschni) */
        /* The gas is stirred by the piston, and once the charge is alight by
         * the flame as well, in proportion to how far combustion has pushed
         * the pressure above what compression alone would have reached. */
        double p_motored = p_ivc * pow(out->v[(int)ivc] * 1e-6 / v_m3, 1.33);
        double w_gas = 2.28 * sp;
        if (p > p_motored)
            w_gas += 3.24e-3 * (swept_cc / out->v[(int)ivc]) * t_ivc *
                     (p - p_motored) / p_ivc;
        double h = 3.26 * pow(bore_m, -0.2) * pow(p / 1000.0, 0.8) *
                   pow(t, -0.55) * pow(w_gas, 0.8);
        double x_m = (v_m3 - vc_cc * 1e-6) / area_m2;
        double a_surf = 2.0 * area_m2 + ENGINR_PI * bore_m * (x_m + clearance_h_m);
        double dq_wall = h * a_surf * (t - in->t_wall_k) * dt_s;
        if (dq_wall > 0.0) out->wall_heat_j += dq_wall;

        double dp = -g * (p / v_m3) * dv_m3 * (ENGINR_PI / 180.0) * dtheta
                  + (g - 1.0) / v_m3 * (dq_burn - dq_wall);
        p += dp;
        if (p < 1000.0) p = 1000.0;

        t = p * v_m3 / (m_total * R_AIR);
        if (t < 200.0) t = 200.0;

        /* Douaud and Eyzat knock integral: how close the unburnt end gas is
         * to going off before the flame gets to it. Once it first reaches
         * 1.0 the end gas has already autoignited, so there is no unburnt
         * charge left for the correlation to describe, so the reported
         * integral latches there. knock_full carries on, because how far it
         * would have gone says how much more octane was needed. */
        if (in->ignition == IGN_SPARK && ignited && xb1 < 0.98 && xb1 > 0.0) {
            double p_atm = p / 101325.0;
            if (p_atm > 0.5) {
                double t_unburned = t_ivc * pow(p / p_ivc, (gamma_unburned - 1.0) / gamma_unburned);
                if (t_unburned < 250.0) t_unburned = 250.0;
                double tau_ms = 17.68 * pow(f->octane_ron / 100.0, 3.402) *
                                pow(p_atm, -1.7) * exp(3800.0 / t_unburned);
                knock_full += (dt_s * 1000.0) / tau_ms;
                if (!knocked_yet) {
                    knock_i = knock_full;
                    if (knock_i >= 1.0) { knocked_yet = true; out->knock_deg = theta; }
                }
            }
        }

        if (p / 1000.0 > out->peak_p_kpa) { out->peak_p_kpa = p / 1000.0; out->peak_p_deg = theta; }
        if (t > out->peak_t_k) out->peak_t_k = t;

        /* record on whole degrees */
        double deg = floor(theta);
        if (deg != last_deg) {
            int idx = (int)deg;
            if (idx >= 0 && idx < CYCLE_SAMPLES) {
                out->p[idx] = p / 1000.0;
                out->t[idx] = t;
                out->xb[idx] = xb1;
            }
            last_deg = deg;
        }
    }

    out->knock_integral = knock_i;   /* 1.0+ latched: onset already found and recorded */

    /* The delay above goes with octane^3.402, so the octane that would bring
     * the integral to exactly 1.0 can be read straight back out of it. Same
     * numbers as the knock verdict, so the two can never disagree. */
    if (knock_full > 0.0)
        out->octane_required = f->octane_ron * pow(knock_full, 1.0 / 3.402);

    /* ---- the open part: blowdown, exhaust, intake ---------------------- */
    double p_evo = out->p[(int)evo];
    for (int i = (int)evo; i <= 360; i++) {
        double decay = exp(-((double)i - evo) / 9.0);
        out->p[i] = in->p_exhaust_kpa + (p_evo - in->p_exhaust_kpa) * decay;
        out->t[i] = out->t[(int)evo] * pow(out->p[i] / (p_evo > 1.0 ? p_evo : 1.0), 0.28);
        out->xb[i] = 1.0;
    }
    /* Pressure the trapped charge has with the piston at the bottom. A badly
     * filled cylinder spends the whole intake stroke pulling against a
     * vacuum, which is where a throttled engine loses its efficiency. */
    double p_bdc = m_total * R_AIR * t_ivc / (out->v[540] * 1e-6) / 1000.0;
    for (int i = 361; i < (int)ivc; i++) {
        /* Drawing air through the inlet costs a little more pressure as the
         * engine spins faster. It has recovered by the time the piston stops
         * at the bottom. */
        double loss = 0.3 * (in->rpm / 6000.0) * (in->rpm / 6000.0);
        double open = (i < 540) ? sin((double)(i - 360) * ENGINR_PI / 180.0) : 0.0;
        double back = (i > 540) ? (double)(i - 540) / (ivc - 540.0) : 0.0;
        out->p[i] = p_bdc * (1.0 - clampd(loss, 0.0, 0.8) * open)
                  + (p_ivc / 1000.0 - p_bdc) * back;
        out->t[i] = t_ivc;
        out->xb[i] = 0.0;
    }
    /* With a breathing model behind it there is no need to guess at any of
     * that: use the pressures it actually found. The degree the exhaust opens
     * on belongs to the closed cycle, and is what the breathing starts from. */
    if (br) {
        for (int i = (int)evo + 1; i < (int)ivc; i++) {
            out->p[i] = br->p_kpa[i];
            out->t[i] = br->t_k[i];
        }
    }
    for (int i = 0; i < CYCLE_SAMPLES; i++) {
        if (out->p[i] <= 0.0) out->p[i] = in->p_intake_kpa;
        if (out->t[i] <= 0.0) out->t[i] = in->t_intake_k;
    }
    out->p[720] = out->p[0];
    out->t[720] = out->t[0];
    out->xb[720] = out->xb[0];

    /* ---- work: the area inside the loop -------------------------------- */
    double w_closed = 0.0, w_open = 0.0;
    for (int i = 0; i < 720; i++) {
        double dv = (out->v[i + 1] - out->v[i]) * 1e-6;         /* m^3 */
        double pm = (out->p[i] + out->p[i + 1]) * 0.5 * 1000.0; /* Pa  */
        double dw = pm * dv;
        bool closed = (i >= (int)ivc) || (i < (int)evo);
        if (closed) w_closed += dw; else w_open += dw;
    }
    double vd_m3 = swept_cc * 1e-6;
    out->imep_gross_kpa = w_closed / vd_m3 / 1000.0;
    out->pmep_kpa       = w_open / vd_m3 / 1000.0;
    out->imep_net_kpa   = out->imep_gross_kpa + out->pmep_kpa;
    out->work_j         = w_closed + w_open;

    if (out->note[0] == '\0') {
        if (!ignited) snprintf(out->note, sizeof(out->note), "No combustion.");
        else if (knock_i >= 1.0)
            snprintf(out->note, sizeof(out->note),
                     "Knocking: %s is %.0f RON but at %.1f:1 compression this needs about "
                     "%.0f. The end gas is going off on its own at %.0f degrees.",
                     f->name, f->octane_ron, out->compression_ratio,
                     out->octane_required, out->knock_deg);
        else
            snprintf(out->note, sizeof(out->note),
                     "Burning cleanly. Peak %.0f bar at %.0f degrees after top dead centre.",
                     out->peak_p_kpa / 100.0, out->peak_p_deg);
    }
}
