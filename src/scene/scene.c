#include "scene/scene.h"

#include <string.h>
#include <stdio.h>

void scene_init(Scene *s)
{
    memset(s, 0, sizeof(*s));
    snprintf(s->name, sizeof(s->name), "Untitled");
    s->dirty = false;
}

void scene_clear(Scene *s)
{
    scene_init(s);
}

int scene_part_count(const Scene *s)
{
    (void)s;
    return 0;
}

BoundingBox scene_bounds(const Scene *s)
{
    if (scene_part_count(s) == 0) {
        /* Roughly the size of a single-cylinder engine, so "frame all" on an
         * empty workspace still puts the camera somewhere useful. */
        return (BoundingBox){ (Vector3){ -15.0f, 0.0f, -15.0f },
                              (Vector3){  15.0f, 25.0f, 15.0f } };
    }
    return (BoundingBox){ (Vector3){ 0 }, (Vector3){ 0 } };
}
