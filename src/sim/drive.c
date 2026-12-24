#include "sim/drive.h"
#include "sim/perf.h"

#include <math.h>
#include <string.h>

#define RPM_PER_RADS   (60.0 / (2.0 * ENGINR_PI))

#define MAX_STEP_S     2.5e-4
#define MAX_STEP_DEG   2.0

/* Pressure in the cylinder with the crank here, kPa over what is under the
 * piston. */
static double gauge_kpa(const CycleResult *cy, double theta, double p_ambient)
{
    int    i = clampi((int)theta, 0, 719);
    double f = theta - i;
    return cy->p[i] + (cy->p[i + 1] - cy->p[i]) * f - p_ambient;
}

static double wrap720(double deg)
{
    deg = fmod(deg, 720.0);
    return deg < 0.0 ? deg + 720.0 : deg;
}

typedef struct Twist {
    double push;        /* Nm, can go either way           */
    double drag;        /* Nm, only ever against the motion */
    double inertia;     /* with the pistons where they are  */
} Twist;

/* Everything acting on the crank at one angle and speed. */
static Twist twist_at(const DriveState *d, const DriveInputs *in, double angle, double omega)
{
    const double area_m2  = 0.25 * ENGINR_PI * in->bore_mm * in->bore_mm * 1e-6;
    const double swept_m3 = area_m2 * in->stroke_mm * 1e-3;
    const double rpm = omega * RPM_PER_RADS;
    const double sp  = 2.0 * in->stroke_mm * 0.001 * fabs(rpm) / 60.0;

    /* Rings only seal while things keep moving. Stopped part way up a
     * compression stroke, the pressure leaks away instead of springing the
     * crank back and forth for ever. */
    const double seal = clampd(d->rpm_avg / 60.0, 0.0, 1.0);

    /* The pistons speed up and slow down twice a turn, and that comes out of
     * the crank's own energy: m x' x'' w^2 is exactly it. */
    Twist t = { 0.0, in->load_nm, in->inertia_kgm2 > 0.002 ? in->inertia_kgm2 : 0.002 };
    for (int c = 0; c < in->count; c++) {
        const DriveCylinder *cy = &in->cyl[c];
        const CycleResult   *tr = d->lit[c] ? cy->lit : cy->dead;

        SliderState st;
        kin_solve(&cy->kin, angle, RPM_PER_RADS, &st);      /* at 1 rad/s, so per radian */
        double theta = wrap720(angle - cy->firing_deg);

        t.push    += gauge_kpa(tr, theta, in->p_ambient_kpa) * 1000.0 * seal * area_m2 * st.vel_ms;
        t.push    -= cy->recip_kg * st.vel_ms * st.accel_ms2 * omega * omega;
        t.inertia += cy->recip_kg * st.vel_ms * st.vel_ms;
        t.drag    += perf_fmep_kpa(tr->peak_p_kpa * seal, sp) * in->friction_mult * 1000.0 *
                     swept_m3 / (4.0 * ENGINR_PI);
    }
    if (in->starter_nm > 0.0 && rpm < DRIVE_STARTER_FREE_RPM)
        t.push += in->starter_nm * clampd(1.0 - rpm / DRIVE_STARTER_FREE_RPM, 0.0, 1.0);
    return t;
}

/* Speed after `h` seconds of that. Drag can stop the crank but never throw it
 * into reverse. */
static double speed_after(const Twist *t, double omega, double h)
{
    omega += t->push / t->inertia * h;
    double brake = t->drag / t->inertia * h;
    if (fabs(omega) <= brake) return 0.0;
    return omega - (omega > 0.0 ? brake : -brake);
}

double drive_advance(DriveState *d, const DriveInputs *in, double dt)
{
    double turned = 0.0;

    while (dt > 1e-9) {
        double h = dt < MAX_STEP_S ? dt : MAX_STEP_S;
        double deg_s = fabs(d->omega) * 180.0 / ENGINR_PI;
        if (deg_s * h > MAX_STEP_DEG) h = MAX_STEP_DEG / deg_s;
        dt -= h;

        /* Look half a step ahead and use what is acting there. Using what is
         * acting now instead bleeds energy out of a light crank. */
        Twist  now  = twist_at(d, in, d->angle_deg, d->omega);
        double half = speed_after(&now, d->omega, 0.5 * h);
        Twist  mid  = twist_at(d, in, d->angle_deg + d->omega * 0.5 * h * 180.0 / ENGINR_PI, half);
        double next = speed_after(&mid, d->omega, h);
        double step = 0.5 * (d->omega + next) * 180.0 / ENGINR_PI * h;
        d->omega = next;
        d->since_fired_s += h;

        /* Each cylinder makes its mind up once a cycle, when its spark is due. */
        const double spark_at = 720.0 - clampd(in->ignition_deg, 0.0, 60.0);
        for (int c = 0; c < in->count && step > 0.0; c++) {
            const DriveCylinder *cy = &in->cyl[c];
            double theta = wrap720(d->angle_deg - cy->firing_deg);
            if (!(theta < spark_at && theta + step >= spark_at)) continue;
            bool over = in->limiter_rpm > 0.0 && d->omega * RPM_PER_RADS > in->limiter_rpm;
            d->limiting = over && in->ignition_on;
            d->lit[c] = in->ignition_on && cy->can_fire && cy->lit->ignited && !over &&
                        d->omega * RPM_PER_RADS > DRIVE_FIRE_MIN_RPM;
            if (d->lit[c]) { d->fired++; d->since_fired_s = 0.0; }
        }

        d->angle_deg = wrap720(d->angle_deg + step);
        turned += step;

        /* Smoothed over about one turn, but never slower than a third of a second. */
        double tau = 60.0 / (d->rpm_avg > 180.0 ? d->rpm_avg : 180.0);
        d->rpm_avg += (d->omega * RPM_PER_RADS - d->rpm_avg) * (1.0 - exp(-h / tau));
    }
    if (d->omega == 0.0 && fabs(d->rpm_avg) < 1.0) d->rpm_avg = 0.0;
    return turned;
}

/* --------------------------------------------------------- what is spinning */

static double num(const PartInstance *p, const char *key)
{
    return (double)part_inst_param_by_key(p, key, 0.0f);
}

/* These turn with the crank when joined to it, or to each other. */
static bool spins(const PartInstance *p)
{
    static const char *const ids[] = { "flywheel", "clutch", "crank_pulley", "harmonic_balancer",
                                       "counterweight", "output_shaft" };
    const char *id = part_inst_def(p)->id;
    for (int i = 0; i < (int)(sizeof(ids) / sizeof(ids[0])); i++)
        if (strcmp(id, ids[i]) == 0) return true;
    return false;
}

/* Marks the crank and everything that turns with it. */
static void mark_spinning(const Scene *s, const EngineModel *m, bool *on)
{
    memset(on, 0, sizeof(bool) * SCENE_MAX_PARTS);
    if (!m->has_crank || m->crank_index < 0 || m->crank_index >= s->count) return;
    on[m->crank_index] = true;
    for (bool more = true; more; ) {
        more = false;
        for (int i = 0; i < s->count; i++) {
            if (on[i] || !spins(&s->parts[i])) continue;
            for (int j = 0; j < s->count && !on[i]; j++) {
                if (!on[j]) continue;
                if (s->parts[i].link.parent_uid == s->parts[j].uid ||
                    s->parts[j].link.parent_uid == s->parts[i].uid) on[i] = more = true;
            }
        }
    }
}

int drive_find_on_crank(const Scene *s, const EngineModel *m, const char *id)
{
    bool on[SCENE_MAX_PARTS];
    mark_spinning(s, m, on);
    for (int i = 0; i < s->count; i++)
        if (on[i] && strcmp(part_inst_def(&s->parts[i])->id, id) == 0) return i;
    return -1;
}

double drive_inertia(const Scene *s, const EngineModel *m)
{
    bool on[SCENE_MAX_PARTS];
    mark_spinning(s, m, on);

    const double throw_m = m->stroke_mm * 0.5e-3;
    double total = 0.0;
    for (int i = 0; i < s->count; i++) {
        if (!on[i]) continue;
        const PartInstance *p = &s->parts[i];
        double mass = part_inst_mass(p);
        if (i == m->crank_index) {
            /* Journals on the axis, pins and webs out at the throw. */
            total += mass * 0.7 * throw_m * throw_m;
        } else if (strcmp(part_inst_def(p)->id, "counterweight") == 0) {
            double r = num(p, "radius") * 1e-3;
            total += mass * 0.5 * r * r;
        } else {
            double r = num(p, "dia") * 0.5e-3;
            /* A flywheel carries extra mass in its rim. */
            total += mass * (strcmp(part_inst_def(p)->id, "flywheel") == 0 ? 0.6 : 0.5) * r * r;
        }
    }
    /* The big end two thirds of each rod goes round with its pin. */
    for (int c = 0; c < m->throw_count; c++) {
        int ri = m->cyl[c].rod_index;
        if (ri >= 0 && ri < s->count) total += part_inst_mass(&s->parts[ri]) * (2.0 / 3.0) * throw_m * throw_m;
    }
    return total;
}

double drive_clutch_capacity_nm(const PartInstance *clutch)
{
    const double mu = 0.35, mean_radius = num(clutch, "dia") * 0.5e-3 * 0.7;
    return 2.0 * num(clutch, "plates") * mu * num(clutch, "clamp") * mean_radius;
}

/* -------------------------------------------------------------------- idle */

void idle_control_step(IdleControl *ic, double rpm, double target_rpm, bool pedal_released, double dt)
{
    double err = (target_rpm - rpm) / 1000.0;
    /* Only learn while actually idling. Winding down from high speed says
     * nothing about how much air it needs once it gets there. */
    if (pedal_released && rpm > 0.4 * target_rpm && err > -0.4)
        ic->integral = clampd(ic->integral + err * 1.2 * dt, 0.0, 1.0);
    ic->output = clampd(ic->integral + err * 1.5, 0.0, 1.0);
}
