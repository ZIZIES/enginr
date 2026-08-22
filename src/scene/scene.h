/* scene.h -- the workspace: everything the user has placed.
 *
 * The scene is plain data with no UI or rendering knowledge, so the
 * simulation can be driven from it headlessly. */
#ifndef ENGINR_SCENE_H
#define ENGINR_SCENE_H

#include "raylib.h"
#include "enginr.h"

typedef struct Scene {
    char name[128];
    bool dirty;          /* unsaved changes */
} Scene;

void        scene_init(Scene *s);
void        scene_clear(Scene *s);
int         scene_part_count(const Scene *s);

/* World-space bounds of everything placed. Falls back to a sensible box
 * around the origin while the scene is empty. */
BoundingBox scene_bounds(const Scene *s);

#endif
