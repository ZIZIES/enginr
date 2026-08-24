/* exhaust.h -- exhaust note synthesis.
 *
 * Real exhaust note is the sum of a pressure pulse from every cylinder's
 * blowdown, one per cylinder per 720 degrees of crank rotation, at whatever
 * phase that cylinder actually fires. This does exactly that: it watches
 * the same crank angle and per-cylinder firing_deg the combustion-flash
 * visuals already use, drops a short decaying "pop" into the mix each time
 * a cylinder's exhaust valve would open, and lets raylib's audio stream
 * play the running sum. Firing order and spacing come straight from the
 * engine model, so a 180 and a 360 degree twin -- which fire at different
 * relative spacings -- come out sounding different with no special-casing
 * for either. */
#ifndef ENGINR_EXHAUST_H
#define ENGINR_EXHAUST_H

#include "raylib.h"
#include "sim/engine.h"
#include <stdbool.h>

typedef struct ExhaustSynth {
    AudioStream stream;
    bool        ready;
    unsigned    sample_rate;

    double prev_theta[ENGINE_MAX_CYL];
    bool   have_prev[ENGINE_MAX_CYL];

    float  pulse_age_s[ENGINE_MAX_CYL];
    bool   pulse_live[ENGINE_MAX_CYL];

    /* Telemetry of every arm event, independent of whether a real audio
     * device is open -- what lets this be selftested headlessly, and a
     * fair thing to show in a debug readout later besides. */
    unsigned fire_count[ENGINE_MAX_CYL];
    double   last_fire_deg[ENGINE_MAX_CYL];

    unsigned rng;
    float    lp_state;      /* one-pole lowpass, stands in for muffler damping */
    float    master_volume; /* 0..1, user-facing */
    bool     muted;
} ExhaustSynth;

/* Opens the audio device (harmless if something else already did) and
 * starts the stream playing silently until a cylinder actually fires. */
void exhaust_init(ExhaustSynth *ex);
void exhaust_shutdown(ExhaustSynth *ex);

/* Call once a frame -- even with no audio device open, since the
 * per-cylinder firing detection this drives is plain crank-angle math and
 * is exactly what selftest checks. `crank_angle_deg` is the same 0..720
 * absolute crank angle engine_apply_pose() was just given; `running` mutes
 * new pops (existing ones still ring out) instead of tearing the stream
 * down. */
void exhaust_update(ExhaustSynth *ex, const EngineModel *em,
                    double crank_angle_deg, double rpm, bool running);

#endif
