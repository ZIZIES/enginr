#include "sim/breathing.h"

#include <math.h>
#include <string.h>

#define R_GAS     287.0
#define GAMMA     1.38
#define CV        (R_GAS / (GAMMA - 1.0))
#define CP        (CV * GAMMA)

/* Where the lobes point: peak lift, in degrees after firing top dead centre.
 * That is 108 degrees after the gas exchange TDC for the intake and 112
 * before it for the exhaust, which is what most road cams are ground to. */
#define IN_CENTRE_DEG   468.0
#define EX_CENTRE_DEG   248.0

#define VALVE_CD        0.70    /* real flow over ideal, for a poppet valve    */
#define THROAT          0.87    /* the hole under a valve is this much smaller */
#define HEAD_PORT_MM    60.0    /* passage cast into the head itself           */
#define PIPE_FRICTION   0.030

/* Ideal compressible flow through a hole, kg/s, from p0,T0 into p1. */
static double orifice(double area_m2, double p0, double t0, double p1)
{
    double pr = p1 / p0;
    const double choke = 0.531;                       /* critical ratio at this gamma */
    if (pr < choke) pr = choke;                       /* sonic: suction cannot help   */
    double y;
    if (pr > 0.9995) {
        /* The slope is infinite at equal pressures, which makes the steps
         * chatter. Straighten the last sliver of the curve. */
        const double k = 2.0 * GAMMA / (GAMMA - 1.0);
        double e = pow(0.9995, 1.0 / GAMMA);
        y = sqrt(k * (e * e - e * 0.9995)) * (1.0 - pr) / 0.0005;
    } else {
        const double k = 2.0 * GAMMA / (GAMMA - 1.0);
        double e = pow(pr, 1.0 / GAMMA);
        y = sqrt(k * (e * e - e * pr));
    }
    return area_m2 * p0 / sqrt(R_GAS * t0) * y;
}

/* Hole left open by `count` valves lifted by `lift_mm`: the ring round the
 * edge of the head, until that outgrows the throat underneath it. */
static double valve_area_m2(double count, double dia, double stem, double seat_deg, double lift_mm)
{
    if (lift_mm <= 0.0) return 0.0;
    double ring   = ENGINR_PI * dia * lift_mm * cos(seat_deg * ENGINR_PI / 180.0);
    double throat = 0.25 * ENGINR_PI * (THROAT * THROAT * dia * dia - stem * stem);
    if (throat < 0.0) throat = 0.0;
    return count * VALVE_CD * (ring < throat ? ring : throat) * 1e-6;
}

/* Lift follows the 1.5th power of a sine: a plain sine squared spends less
 * time wide open than any real cam does. */
static double lobe(double deg, double centre, double duration, double peak_mm)
{
    double x = (deg - (centre - duration * 0.5)) / duration;
    if (x <= 0.0 || x >= 1.0) return 0.0;
    double s = sin(ENGINR_PI * x);
    return peak_mm * s * sqrt(s);
}

static double pipe_area_m2(double dia_mm)
{
    return 0.25 * ENGINR_PI * dia_mm * dia_mm * 1e-6;
}

/* A lump of gas: how much, how hot, how much of it is already burnt. */
typedef struct Gas {
    double m, t, burnt;
} Gas;

/* Adds `dm` of gas arriving at t_in, which brings its flow work with it. */
static void gas_add(Gas *g, double dm, double t_in, double burnt_in)
{
    double m = g->m + dm;
    g->t     = (g->m * CV * g->t + dm * CP * t_in) / (m * CV);
    g->burnt = (g->m * g->burnt + dm * burnt_in) / m;
    g->m     = m;
}

/* Takes `dm` out. What stays behind expands to fill the gap and cools. */
static void gas_take(Gas *g, double dm)
{
    double m = g->m - dm;
    g->t = (g->m * CV * g->t - dm * CP * g->t) / (m * CV);
    g->m = m;
}

static double gas_pressure(const Gas *g, double v_m3) { return g->m * R_GAS * g->t / v_m3; }

/* Moves gas between two volumes through a hole for one step, whichever way
 * the pressure says. Returns kg/s, positive from a to b. */
static double exchange(Gas *a, double va, Gas *b, double vb, double area, double dt,
                       double warm_to_k, double warm_frac)
{
    if (area <= 0.0) return 0.0;
    double pa = gas_pressure(a, va), pb = gas_pressure(b, vb);
    bool   forward = pa >= pb;
    Gas   *from = forward ? a : b, *to = forward ? b : a;
    double p0 = forward ? pa : pb, p1 = forward ? pb : pa;

    double flow = orifice(area, p0, from->t, p1);
    /* Never move more than would level the two out within this step. */
    double cap = (p0 - p1) / (R_GAS * GAMMA * (from->t / va + from->t / vb)) / dt;
    if (flow > cap) flow = cap;
    if (flow > 0.3 * from->m / dt) flow = 0.3 * from->m / dt;

    double t = from->t;
    if (forward) t += warm_frac * (warm_to_k - t);      /* picked up from the hot port */
    double burnt = from->burnt;
    gas_take(from, flow * dt);
    gas_add(to, flow * dt, t, burnt);
    return forward ? flow : -flow;
}

/* Open area of a butterfly, never quite zero: an idling engine still gets a
 * little air past it. */
static double throttle_area_m2(double dia_mm, double open_deg)
{
    double open = 1.0 - cos(clampd(open_deg, 0.0, 90.0) * ENGINR_PI / 180.0);
    return pipe_area_m2(dia_mm) * clampd(open, 0.001, 0.92) * 0.85;
}

typedef struct Exchange {
    Gas    cyl, port, plenum, ex_port;
    double in_flow, ex_flow;            /* kg/s, along the runner and the primary */
    double in_hist[720];                /* runner flow over the last cycle, by degree */
    double p_up, p_back;                /* after the filter, at the collector */
} Exchange;

/* The one hole that everything between the outside and the plenum adds up to. */
static double inlet_hole_m2(const Airway *air)
{
    /* The throttle and a carburettor's venturi are two holes in a row. */
    double hole = 0.0;
    if (air->throttle_dia_mm > 0.0)
        hole = throttle_area_m2(air->throttle_dia_mm, air->throttle_open_deg);
    if (air->venturi_mm > 0.0) {
        double v = pipe_area_m2(air->venturi_mm) * 0.85;
        hole = (hole > 0.0) ? 1.0 / sqrt(1.0 / (hole * hole) + 1.0 / (v * v)) : v;
    }
    if (air->has_plenum > 0.5 && hole <= 0.0)
        hole = pipe_area_m2(air->runner_dia_mm) * 3.0;      /* nothing fitted: an open flange */
    return hole;
}

/* One full 720 degrees starting from exhaust valve opening. */
static void run_cycle(Exchange *x, const CycleInputs *cyc, const Airway *air,
                      const double *v_cc, BreathTrace *out)
{
    const double p_amb = cyc->p_intake_kpa * 1000.0, t_amb = cyc->t_intake_k;
    const double rpm = cyc->rpm;
    const double sec_per_deg = 1.0 / (6.0 * rpm);
    const int    sub = clampi((int)ceil(sec_per_deg / 4.0e-5), 1, 24);
    const double dt = sec_per_deg / sub;

    const double run_a  = pipe_area_m2(air->runner_dia_mm);
    const double run_l  = (air->runner_len_mm + HEAD_PORT_MM) * 1e-3;
    const double prim_a = pipe_area_m2(air->primary_dia_mm);
    const double prim_l = (air->primary_len_mm + HEAD_PORT_MM) * 1e-3;
    const double v_port    = run_a * run_l * 0.5 + 1e-5;
    const double v_ex_port = prim_a * prim_l * 0.5 + 1e-5;
    const double v_plenum  = air->plenum_l * 1e-3 + run_a * run_l * 0.5;

    const double hole = inlet_hole_m2(air);
    const bool   plenum = air->has_plenum > 0.5;

    double run_loss = 1.4 + PIPE_FRICTION * run_l / (air->runner_dia_mm * 1e-3);
    if (!plenum && hole > 0.0) run_loss += (run_a / hole) * (run_a / hole);
    const double prim_loss = 1.2 + PIPE_FRICTION * prim_l / (air->primary_dia_mm * 1e-3);

    const double sp = 2.0 * cyc->stroke_mm * 1e-3 * rpm / 60.0;
    const double bore_m = cyc->bore_mm * 1e-3;
    const double head_a = 0.25 * ENGINR_PI * bore_m * bore_m;
    const double h_scale = 3.26 * pow(bore_m, -0.2) * pow(6.18 * sp, 0.8);
    const int    share = clampi((int)(air->in_share + 0.5), 1, 16);

    double hist[720];
    double in_sum = 0.0, ex_sum = 0.0, plenum_sum = 0.0;
    out->peak_in_mach = 0.0;

    for (int i = 0; i < 720; i++) {
        int deg = (out->evo_deg + i) % 720;
        bool open = (deg >= out->evo_deg && deg < out->ivc_deg);
        double v0 = v_cc[deg] * 1e-6, v1 = v_cc[deg + 1] * 1e-6;
        double flow_sum = 0.0;

        if (open) {
            out->p_kpa[deg] = gas_pressure(&x->cyl, v0) / 1000.0;
            out->t_k[deg]   = x->cyl.t;
        }

        double others = 0.0;                  /* the rest of the engine, breathing in turn */
        for (int k = 1; k < share; k++)
            others += x->in_hist[(deg - k * 720 / share + 720) % 720];

        for (int j = 0; j < sub; j++) {
            double f = (j + 0.5) / sub;
            double v = v0 + (v1 - v0) * f;
            double at = deg + f;

            if (open) {
                double dv = (v1 - v0) / sub;
                double p = gas_pressure(&x->cyl, v);
                double area = 2.0 * head_a + 4.0 * v / bore_m;
                double h = h_scale * pow(p / 1000.0, 0.8) * pow(x->cyl.t, -0.55);
                double q = h * area * (cyc->t_wall_k - x->cyl.t) * dt;
                x->cyl.t += (q - p * dv) / (x->cyl.m * CV);
                if (x->cyl.t < 150.0) x->cyl.t = 150.0;

                double a_in = valve_area_m2(air->in_count, air->in_dia_mm, air->in_stem_mm, air->in_seat_deg,
                                            lobe(at, IN_CENTRE_DEG, air->duration_deg, air->in_lift_mm));
                double a_ex = valve_area_m2(air->ex_count, air->ex_dia_mm, air->ex_stem_mm, air->ex_seat_deg,
                                            lobe(at, EX_CENTRE_DEG, air->duration_deg, air->ex_lift_mm));
                exchange(&x->cyl, v, &x->ex_port, v_ex_port, a_ex, dt, 0.0, 0.0);
                double w = exchange(&x->port, v_port, &x->cyl, v, a_in, dt, cyc->t_wall_k, 0.10);
                if (a_in > 0.0 && w > 0.0) {
                    double rho = x->port.m / v_port;
                    double mach = w / (rho * a_in) / sqrt(GAMMA * R_GAS * x->port.t);
                    if (mach > out->peak_in_mach) out->peak_in_mach = mach;
                }
            }

            /* Pipes: pressure difference pushes the column, friction holds it. */
            double p_port = gas_pressure(&x->port, v_port);
            double p_src  = plenum ? gas_pressure(&x->plenum, v_plenum) : x->p_up;
            double rho_in = x->port.m / v_port;
            double drag   = run_loss * fabs(x->in_flow) / (2.0 * rho_in * run_a * run_a);
            x->in_flow = (x->in_flow + dt * run_a / run_l * (p_src - p_port)) / (1.0 + dt * run_a / run_l * drag);
            x->in_flow = clampd(x->in_flow, -0.2 * x->port.m / dt, 0.2 * (p_src / (R_GAS * t_amb) * v_port) / dt);
            if (x->in_flow > 0.0) {
                gas_add(&x->port, x->in_flow * dt, plenum ? x->plenum.t : t_amb, plenum ? x->plenum.burnt : 0.0);
            } else {
                double back = -x->in_flow * dt;
                if (plenum) gas_add(&x->plenum, back, x->port.t, x->port.burnt);
                gas_take(&x->port, back);
            }
            if (plenum) {
                double out_flow = others + (x->in_flow > 0.0 ? x->in_flow : 0.0);
                double pp = gas_pressure(&x->plenum, v_plenum);
                if (out_flow > 0.0) gas_take(&x->plenum, fmin(out_flow * dt, 0.3 * x->plenum.m));
                else                gas_add(&x->plenum, -out_flow * dt, x->plenum.t, x->plenum.burnt);
                /* What is outside is as good as endless, so a throttle only has one side to fill. */
                double w = (pp < x->p_up) ? orifice(hole, x->p_up, t_amb, pp)
                                          : -orifice(hole, pp, x->plenum.t, x->p_up);
                double cap = fabs(x->p_up - pp) * v_plenum / (R_GAS * GAMMA * t_amb) / dt;
                w = clampd(w, -cap, cap);
                if (w > 0.0) gas_add(&x->plenum, w * dt, t_amb, 0.0);
                else         gas_take(&x->plenum, -w * dt);
                /* The walls keep a plenum close to the temperature of the air outside. */
                x->plenum.t += (t_amb - x->plenum.t) * fmin(dt * 20.0, 1.0);
                plenum_sum += pp;
            } else {
                plenum_sum += x->p_up;
            }

            double p_ex  = gas_pressure(&x->ex_port, v_ex_port);
            double rho_e = x->ex_port.m / v_ex_port;
            double drag_e = prim_loss * fabs(x->ex_flow) / (2.0 * rho_e * prim_a * prim_a);
            x->ex_flow = (x->ex_flow + dt * prim_a / prim_l * (p_ex - x->p_back)) / (1.0 + dt * prim_a / prim_l * drag_e);
            x->ex_flow = clampd(x->ex_flow, -0.2 * x->ex_port.m / dt, 0.2 * x->ex_port.m / dt);
            if (x->ex_flow > 0.0) gas_take(&x->ex_port, x->ex_flow * dt);
            else                  gas_add(&x->ex_port, -x->ex_flow * dt, x->ex_port.t, 1.0);

            flow_sum += x->in_flow;
            in_sum   += x->in_flow * dt;
            ex_sum   += x->ex_flow * dt;
        }
        hist[deg] = flow_sum / sub;

        if (deg + 1 == out->ivc_deg) {
            out->m_burnt_kg = x->cyl.m * x->cyl.burnt;
            out->m_fresh_kg = x->cyl.m - out->m_burnt_kg;
            out->t_ivc_k    = x->cyl.t;
        }
    }
    memcpy(x->in_hist, hist, sizeof(hist));
    out->manifold_kpa = plenum_sum / (720.0 * sub) / 1000.0;

    /* Filters and mufflers answer to the average flow, so settle them once a
     * cycle, moving halfway each time to stop them overshooting. */
    double period = 720.0 * sec_per_deg;
    double p_up = p_amb;
    if (air->filter_full_flow_m3s > 0.0) {
        double q = fmax(in_sum, 0.0) / period * share * R_GAS * t_amb / p_amb / air->filter_full_flow_m3s;
        p_up = p_amb * (1.0 - clampd(air->filter_loss, 0.0, 1.0) * fmin(q * q, 0.95));
    }
    x->p_up += 0.5 * (p_up - x->p_up);

    double p_back = cyc->p_exhaust_kpa * 1000.0;
    if (air->back_k > 0.0 && air->back_area_mm2 > 0.0) {
        double g = fmax(ex_sum, 0.0) / period * fmax(air->ex_share, 1.0) / (air->back_area_mm2 * 1e-6);
        double rho = p_back / (R_GAS * fmax(x->ex_port.t, 300.0));
        p_back += fmin(air->back_k * g * g / (2.0 * rho), 4.0 * p_back);
    }
    x->p_back += 0.5 * (p_back - x->p_back);
    out->back_kpa = x->p_back / 1000.0;
}

void breathing_solve(const CycleInputs *cyc_in, const Airway *air, BreathCache *cache, BreathTrace *out)
{
    /* The block warms by a hair every frame. That is worth following in the
     * combustion model, but not worth solving all of this again for. */
    CycleInputs cyc;
    memcpy(&cyc, cyc_in, sizeof(cyc));
    cyc.breath   = NULL;
    cyc.t_wall_k = floor(cyc.t_wall_k / 5.0 + 0.5) * 5.0;
    if (cyc.rpm < 50.0) cyc.rpm = 50.0;

    for (int i = 0; cache && i < BREATH_CACHE_SLOTS; i++) {
        const BreathSlot *sl = &cache->slot[i];
        if (sl->valid && memcmp(&sl->cyc, &cyc, sizeof(cyc)) == 0 && memcmp(&sl->air, air, sizeof(*air)) == 0) {
            memcpy(out, &sl->trace, sizeof(*out));
            return;
        }
    }

    memset(out, 0, sizeof(*out));
    out->evo_deg = (int)(EX_CENTRE_DEG - air->duration_deg * 0.5 + 0.5);
    out->ivc_deg = (int)(IN_CENTRE_DEG + air->duration_deg * 0.5 + 0.5);

    const double p_amb = cyc.p_intake_kpa * 1000.0, t_amb = cyc.t_intake_k;

    /* First guess at what gets trapped: a full cylinder of outside air. */
    CycleResult cy;
    cyc.ve = 0.85;
    cycle_run(&cyc, &cy);
    const double swept_m3 = cy.displacement_cc * 1e-6;
    /* Start the plenum at the vacuum where what gets past the throttle
     * balances what the engine swallows. Waiting for it to empty by itself
     * takes many cycles. */
    double p_start = p_amb;
    if (air->has_plenum > 0.5) {
        double hole    = inlet_hole_m2(air);
        double swallow = 0.85 * fmax(air->in_share, 1.0) * swept_m3 * cyc.rpm / 120.0 / (R_GAS * t_amb);
        double lo = 0.05 * p_amb, hi = p_amb;
        for (int i = 0; i < 24; i++) {
            p_start = 0.5 * (lo + hi);
            if (orifice(hole, p_amb, t_amb, p_start) > swallow * p_start) lo = p_start;
            else                                                          hi = p_start;
        }
    }
    out->m_fresh_kg = 0.85 * p_start * swept_m3 / (R_GAS * t_amb);
    out->m_burnt_kg = 0.05 * out->m_fresh_kg;
    out->t_ivc_k    = 340.0;

    Exchange x;
    memset(&x, 0, sizeof(x));
    double run_a = pipe_area_m2(air->runner_dia_mm), prim_a = pipe_area_m2(air->primary_dia_mm);
    double v_port    = run_a * (air->runner_len_mm + HEAD_PORT_MM) * 0.5e-3 + 1e-5;
    double v_ex_port = prim_a * (air->primary_len_mm + HEAD_PORT_MM) * 0.5e-3 + 1e-5;
    x.port    = (Gas){ p_start * v_port / (R_GAS * t_amb), t_amb, 0.0 };
    x.plenum  = (Gas){ p_start * (air->plenum_l * 1e-3 + v_port - 1e-5) / (R_GAS * t_amb), t_amb, 0.0 };
    x.ex_port = (Gas){ p_amb * v_ex_port / (R_GAS * 900.0), 900.0, 1.0 };
    x.p_up    = p_amb;
    x.p_back  = cyc.p_exhaust_kpa * 1000.0;

    double last = -1.0;
    for (int pass = 0; pass < 16; pass++) {
        cyc.breath = out;
        cycle_run(&cyc, &cy);

        x.cyl.m     = out->m_fresh_kg + out->m_burnt_kg;
        x.cyl.t     = cy.t[out->evo_deg];
        x.cyl.burnt = 1.0;
        run_cycle(&x, &cyc, air, cy.v, out);

        out->ve = out->m_fresh_kg * R_GAS * t_amb / (p_amb * swept_m3);
        if (pass >= 4 && fabs(out->ve - last) < 0.001) break;
        last = out->ve;
    }

    if (cache) {
        cyc.breath = NULL;
        cyc.ve = cyc_in->ve;
        BreathSlot *sl = &cache->slot[cache->next];
        cache->next = (cache->next + 1) % BREATH_CACHE_SLOTS;
        memcpy(&sl->cyc, &cyc, sizeof(cyc));
        memcpy(&sl->air, air, sizeof(*air));
        memcpy(&sl->trace, out, sizeof(*out));
        sl->valid = true;
    }
}
