/* enginr.h -- constants and tiny helpers shared by every subsystem. */
#ifndef ENGINR_H
#define ENGINR_H

#include <stdbool.h>
#include <stddef.h>
#include <math.h>

#define ENGINR_NAME     "Enginr"
#define ENGINR_VERSION  "0.1.0"

/* -------------------------------------------------------------------------
 * Units
 *
 * Part parameters are authored in the units an engine builder actually uses:
 * millimetres for lengths, degrees for angles, cc for volumes.  The 3D scene
 * works in centimetres so that a whole engine comfortably fits inside
 * raylib's default near/far clip planes.
 * ---------------------------------------------------------------------- */
#define MM_TO_WORLD   0.1f          /* 1 mm = 0.1 scene units (cm) */
#define WORLD_TO_MM   10.0f

#define ENGINR_PI     3.14159265358979323846
#define DEG2RADF      0.01745329251994329577f
#define RAD2DEGF      57.2957795130823208768f

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

#endif /* ENGINR_H */
