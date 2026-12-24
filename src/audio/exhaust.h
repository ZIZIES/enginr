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

    /* The synth turns its own crank, one audio sample at a time. The one on
     * screen only moves once a frame, which at 6000 rpm is most of a whole
     * cycle: far too coarse to time a pulse by. */
    double   crank_deg;           /* 0 .. 720 */
    double   rpm;                 /* speed at the end of the last chunk */
    bool     turning;

    /* Every pulse rings the same damped pipe note, kept as one rotating
     * vector, so any number of them can overlap without being dropped. */
    float    ring_re, ring_im;
    float    hiss_energy;
    float    gain;                /* eased, so muting does not click */

    unsigned fire_count[ENGINE_MAX_CYL];

    unsigned rng;
    float    lp_state;      /* one-pole lowpass, stands in for muffler damping */
    float    master_volume; /* 0..1, user-facing */
    bool     muted;
    float    quiet;         /* 0 = full cylinders, towards 1 = nearly shut throttle */
} ExhaustSynth;

/* Opens the audio device (harmless if something else already did) and
 * starts the stream playing silently until a cylinder actually fires. */
void exhaust_init(ExhaustSynth *ex);
void exhaust_shutdown(ExhaustSynth *ex);

/* Fills `buf` with the next `frames` mono samples. Touches no audio device,
 * so the self test can listen to it directly. `crank_angle_deg` is where the
 * crank on screen is now; `running` false stops new pulses and lets the ones
 * already in the pipe die away. */
void exhaust_render(ExhaustSynth *ex, const EngineModel *em, double crank_angle_deg,
                    double rpm, bool running, short *buf, int frames);

/* Call once a frame: tops up the audio stream if it wants more. */
void exhaust_update(ExhaustSynth *ex, const EngineModel *em,
                    double crank_angle_deg, double rpm, bool running);

#endif
