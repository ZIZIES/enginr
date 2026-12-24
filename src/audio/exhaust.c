#include "audio/exhaust.h"
#include "enginr.h"

#include <math.h>
#include <string.h>

#define EXHAUST_SAMPLE_RATE   44100
#define EXHAUST_CHUNK_FRAMES   2048
#define EXHAUST_OFFSET_DEG      140.0   /* exhaust valve opening, crank deg after firing */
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
    /* The stream's buffer has to be exactly one chunk long: raylib pads a
     * short one with silence, which chops the note up. */
    SetAudioStreamBufferSizeDefault(EXHAUST_CHUNK_FRAMES);
    ex->stream = LoadAudioStream(ex->sample_rate, 16, 1);
    SetAudioStreamBufferSizeDefault(0);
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

void exhaust_render(ExhaustSynth *ex, const EngineModel *em, double crank_angle_deg,
                    double rpm, bool running, short *buf, int frames)
{
    const double dt = 1.0 / (double)EXHAUST_SAMPLE_RATE;

    if (running && !ex->turning) {
        ex->crank_deg = crank_angle_deg;
        ex->rpm       = rpm;
    }
    ex->turning = running;

    /* Lean gently towards the crank on screen, so that at speeds slow enough
     * to follow by eye each pop lands with its piston. */
    double trim = 1.0;
    if (running && rpm < 2000.0) {
        double err = fmod(crank_angle_deg - ex->crank_deg + 1080.0, 720.0) - 360.0;
        trim += clampd(err / 720.0, -0.03, 0.03);
    }

    /* Degrees left until each cylinder's exhaust valve opens. */
    double to_go[ENGINE_MAX_CYL];
    int    who[ENGINE_MAX_CYL];
    int    n = 0;
    for (int c = 0; running && c < em->throw_count && c < ENGINE_MAX_CYL; c++) {
        if (!em->cyl[c].fires) continue;
        double d = fmod(em->cyl[c].firing_deg + EXHAUST_OFFSET_DEG - ex->crank_deg, 720.0);
        if (d <= 0.0) d += 720.0;
        to_go[n] = d;
        who[n]   = c;
        n++;
    }

    float tone_hz = clampf(9000.0f / fmaxf((float)em->bore_mm, 40.0f), 70.0f, 220.0f);
    float decay   = expf(-EXHAUST_POP_DECAY * (float)dt);
    float turn    = 2.0f * (float)ENGINR_PI * tone_hz * (float)dt;
    float rot_re  = cosf(turn) * decay, rot_im = sinf(turn) * decay;

    float want = ex->muted ? 0.0f
               : clampf(0.30f + (float)(rpm / 9000.0) * 0.55f, 0.30f, 0.85f) * ex->master_volume * (1.0f - 0.6f * ex->quiet);

    double rpm0 = ex->rpm;
    for (int i = 0; i < frames; i++) {
        if (running) {
            /* Glide to the new speed across the chunk instead of stepping. */
            double now  = rpm0 + (rpm - rpm0) * (double)(i + 1) / (double)frames;
            double step = now * 6.0 * trim * dt;
            ex->crank_deg += step;
            for (int k = 0; k < n; k++) {
                to_go[k] -= step;
                if (to_go[k] > 0.0) continue;
                to_go[k] += 720.0;
                ex->ring_re     += 1.0f;
                ex->hiss_energy += 1.0f;
                ex->fire_count[who[k]]++;
            }
        }

        float s = ex->ring_im * 0.55f + exhaust_noise(&ex->rng) * sqrtf(ex->hiss_energy) * 0.45f;
        float re = ex->ring_re * rot_re - ex->ring_im * rot_im;
        ex->ring_im = ex->ring_re * rot_im + ex->ring_im * rot_re;
        ex->ring_re = re;
        ex->hiss_energy *= decay * decay;

        ex->gain     += (want - ex->gain) * 0.002f;
        ex->lp_state += (s - ex->lp_state) * 0.35f;
        buf[i] = (short)(tanhf(ex->lp_state * ex->gain * 1.3f) * 32000.0f);
    }

    ex->rpm = rpm;
    ex->crank_deg = fmod(ex->crank_deg, 720.0);
}

void exhaust_update(ExhaustSynth *ex, const EngineModel *em,
                    double crank_angle_deg, double rpm, bool running)
{
    if (!ex->ready) return;
    static short buf[EXHAUST_CHUNK_FRAMES];
    while (IsAudioStreamProcessed(ex->stream)) {
        exhaust_render(ex, em, crank_angle_deg, rpm, running, buf, EXHAUST_CHUNK_FRAMES);
        UpdateAudioStream(ex->stream, buf, EXHAUST_CHUNK_FRAMES);
    }
}
