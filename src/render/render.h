/* render.h -- 3D drawing of the workspace into an offscreen target.
 *
 * The viewport is rendered to a texture sized to the dock space's central
 * node, then blitted underneath the ImGui layer. That keeps the 3D
 * projection correct for the visible area instead of the whole window. */
#ifndef ENGINR_RENDER_H
#define ENGINR_RENDER_H

#include "raylib.h"
#include "enginr.h"
#include "scene/viewcam.h"
#include "scene/scene.h"

typedef struct Renderer {
    RenderTexture2D target;
    int   tw, th;          /* current target size, 0 when unallocated */
    Model grid;            /* baked dot-grid floor */
    bool  grid_ready;

    bool  show_grid;
    bool  show_axes;
} Renderer;

void renderer_init(Renderer *r);
void renderer_shutdown(Renderer *r);

/* (Re)allocates the offscreen target when the viewport size changes. */
void renderer_resize(Renderer *r, int w, int h);

/* Draws the scene from `cam` into the offscreen target. */
void renderer_draw(Renderer *r, const Scene *scene, const ViewCam *vc, ViewMode mode);

#endif
