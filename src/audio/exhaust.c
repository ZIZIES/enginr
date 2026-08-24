#include "audio/exhaust.h"
#include "enginr.h"

#include <math.h>
#include <string.h>

#define EXHAUST_SAMPLE_RATE   44100
#define EXHAUST_CHUNK_FRAMES   1024
#define EXHAUST_OFFSET_DEG      140.0   /* exhaust valve opening, crank deg after firing */
#define EXHAUST_POP_DURATION_S    0.05f
#define EXHAUST_POP_DECAY        55.0f

static float exhaust_noise(unsigned *rng)
{
    *rng = *rng * 1664525u + 1013904223u;
    return ((float)(*rng >> 8) / (float)(1u << 24)) * 2.0f - 1.0f;
}

void exhaust_init(ExhaustSynth *ex)
{
    memset(ex, 0, sizeof(*ex));
    ex->sample_rate    = EXHAUST_SAMPLE_RATE;
    ex->rng            = 0x9E3779B9u;
    ex->master_volume   = 0.7f;
    ex->muted           = false;

    if (!IsAudioDeviceReady()) InitAudioDevice();
    ex->stream = LoadAudioStream(ex->sample_rate, 16, 1);
    ex->ready  = IsAudioDeviceReady();
    if (ex->ready) PlayAudioStream(ex->stream);
}

void exhaust_shutdown(ExhaustSynth *ex)
{
    if (ex->ready) {
        StopAudioStream(ex->stream);
        UnloadAudioStream(ex->stream);
    }
    ex->ready = false;
}

void exhaust_update(ExhaustSynth *ex, const EngineModel *em,
                    double crank_angle_deg, double rpm, bool running)
{
    if (running) {
        for (int c = 0; c < em->throw_count && c < ENGINE_MAX_CYL; c++) {
            if (em->cyl[c].piston_index < 0) continue;

            double theta = crank_angle_deg - em->cyl[c].firing_deg - EXHAUST_OFFSET_DEG;
            while (theta < 0.0)    theta += 720.0;
            while (theta >= 720.0) theta -= 720.0;

            /* theta only ever climbs between calls unless this cylinder has
             * just swept past its own trigger point, which is exactly the
             * moment its exhaust valve would crack open. */
            if (ex->have_prev[c] && theta < ex->prev_theta[c]) {
                ex->pulse_age_s[c] = 0.0f;
                ex->pulse_live[c]  = true;
                ex->fire_count[c]++;
                ex->last_fire_deg[c] = crank_angle_deg;
            }
            ex->prev_theta[c] = theta;
            ex->have_prev[c]  = true;
        }
    }

    if (!ex->ready || !IsAudioStreamProcessed(ex->stream)) return;

    static short buf[EXHAUST_CHUNK_FRAMES];

    float tone_hz = clampf(9000.0f / fmaxf((float)em->bore_mm, 40.0f), 70.0f, 220.0f);
    float gain = 0.0f;
    if (running && !ex->muted)
        gain = clampf(0.30f + (float)(rpm / 9000.0) * 0.55f, 0.30f, 0.85f) * ex->master_volume;

    for (int i = 0; i < EXHAUST_CHUNK_FRAMES; i++) {
        float s = 0.0f;
        for (int c = 0; c < ENGINE_MAX_CYL; c++) {
            if (!ex->pulse_live[c]) continue;
            float t = ex->pulse_age_s[c];
            if (t > EXHAUST_POP_DURATION_S) { ex->pulse_live[c] = false; continue; }

            float env   = expf(-t * EXHAUST_POP_DECAY);
            float tone  = sinf(2.0f * (float)ENGINR_PI * tone_hz * t);
            float noise = exhaust_noise(&ex->rng);
            s += (tone * 0.55f + noise * 0.45f) * env;

            ex->pulse_age_s[c] = t + 1.0f / (float)ex->sample_rate;
        }

        ex->lp_state += (s - ex->lp_state) * 0.35f;
        float out = tanhf(ex->lp_state * gain * 1.3f);
        buf[i] = (short)(out * 32000.0f);
    }

    UpdateAudioStream(ex->stream, buf, EXHAUST_CHUNK_FRAMES);
}
