#include "sim/validity.h"

#include "sim/kinematics.h"
#include "sim/fitment.h"

#include <stdio.h>
#include <string.h>
#include <stdarg.h>

static void add(ValidityReport *r, ValiditySeverity sev, const char *fmt, ...)
{
    if (r->count >= VALIDITY_MAX_ISSUES) return;
    ValidityIssue *is = &r->issues[r->count++];
    is->severity = sev;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(is->message, sizeof(is->message), fmt, ap);
    va_end(ap);
    if (sev > r->worst) r->worst = sev;
}

void validity_check(const Scene *s, const EngineModel *m, double rpm, int ignition_mode,
                    ValidityReport *out)
{
    memset(out, 0, sizeof(*out));

    if (!m->has_crank) {
        add(out, VALID_ERROR, "No crankshaft in the workspace: there is nothing to build an engine around.");
        return;
    }
    if (!m->runnable) {
        add(out, VALID_ERROR, "%s", m->note);
        return;
    }

    /* Rod / stroke ratio: how hard the piston gets thrown sideways into
     * the bore wall as the rod swings. Real engines live in roughly 1.5
     * to 2.2; shorter is a short-lived race motor at best, and much
     * shorter starts to look like it was never meant to run. */
    double ratio = kin_rod_ratio(m->rod_mm, m->stroke_mm);
    if (ratio < 1.2)
        add(out, VALID_ERROR,
            "Rod/stroke ratio is %.2f -- this short a rod throws the piston hard into the bore wall. "
            "Lengthen the rod or shorten the stroke.", ratio);
    else if (ratio < 1.5)
        add(out, VALID_WARN,
            "Rod/stroke ratio is %.2f -- aggressive. Expect more side load and rod wear than a road engine.",
            ratio);
    else if (ratio > 2.4)
        add(out, VALID_WARN,
            "Rod/stroke ratio is %.2f -- unusually tall for the stroke. Not unsafe, just an oddly proportioned engine.",
            ratio);

    /* Piston-to-head collision: deck clearance already comes from the real
     * geometry in sim/engine.c, so a negative number here means the piston
     * crown is asking to occupy the same space as the head. */
    if (m->has_head && m->deck_clearance_mm < -0.05)
        add(out, VALID_ERROR,
            "The piston crown reaches %.2f mm past the deck at top dead centre: it will hit the head. "
            "Raise the deck height, or shorten the stroke, the rod or the piston's compression height.",
            -m->deck_clearance_mm);

    /* Everything a cylinder needs before it can fire. This is the same list
     * the simulation goes by, so an engine passes here exactly when it runs. */
    EngineModel work = *m;
    Fitment fit;
    fitment_read(s, &work, ignition_mode, &fit);
    for (int n = 0; n < NEED_COUNT; n++) {
        bool any = false;
        for (int c = 0; c < m->throw_count; c++) if (fit.missing[c] & (1u << n)) any = true;
        if (!any) continue;
        char msg[200];
        fitment_describe(&fit, m, (Need)n, msg, sizeof(msg));
        add(out, VALID_ERROR, "%s", msg);
    }
    if (fit.sample_cyl >= 0) {
        if (!fit.has_gasket)
            add(out, VALID_WARN, "No head gasket between the block and the head: some of every charge leaks away.");
        if (fit.lift_limited)
            add(out, VALID_WARN, "The valve springs go solid before the cam reaches full lift. "
                "Use longer springs, fewer coils or thinner wire.");
        if (fit.spec.float_rpm > 0.0 && rpm > fit.spec.float_rpm)
            add(out, VALID_WARN, "Valve float: past %.0f rpm the springs are too weak to follow the cam. "
                "Fit stiffer springs or lighter valves.", fit.spec.float_rpm);
    }

    /* Piston acceleration at the current operating speed. Production
     * engines rarely see much past 3000-4000 g even at redline; well
     * beyond that and rod bolts start stretching on the way to failing. */
    if (m->cyl_count > 0 && rpm > 1.0) {
        double peak = kin_peak_accel_g(&m->cyl[0].kin, rpm);
        for (int c = 1; c < m->throw_count; c++) {
            if (m->cyl[c].rod_index < 0) continue;
            double g = kin_peak_accel_g(&m->cyl[c].kin, rpm);
            if (g > peak) peak = g;
        }
        if (peak > 9000.0)
            add(out, VALID_ERROR,
                "Peak piston acceleration is %.0f g at %.0f rpm: this is well past where rod bolts let go.",
                peak, rpm);
        else if (peak > 5500.0)
            add(out, VALID_WARN,
                "Peak piston acceleration is %.0f g at %.0f rpm: high enough that fatigue life is getting short.",
                peak, rpm);
    }

    if (out->count == 0) add(out, VALID_OK, "Looks like a real, runnable engine.");
}
