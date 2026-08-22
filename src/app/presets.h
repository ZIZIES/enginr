/* presets.h -- complete engines, assembled from the catalogue.
 *
 * A new user should never face an empty canvas, and the simulation needs a
 * correctly jointed assembly to have anything to chew on. These build one
 * the same way a person would, part by part, snapping each onto a named
 * mount point of the one before -- there is no special-case data format. */
#ifndef ENGINR_PRESETS_H
#define ENGINR_PRESETS_H

#include "scene/scene.h"

typedef struct EnginePreset {
    const char *id;
    const char *name;
    const char *desc;
} EnginePreset;

int                 preset_count(void);
const EnginePreset *preset_at(int index);
int                 preset_index(const char *id);

/* Replaces the contents of `s` with the chosen engine. */
bool preset_build(Scene *s, int index);

#endif
