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
#include "scene/gizmo.h"

#define MESH_CACHE_SIZE 24

typedef struct MeshSlot {
    bool  used;
    int   kind;        /* PrimKind it serves      */
    float k1, k2;      /* shape keys              */
    Mesh  mesh;
} MeshSlot;

typedef struct Renderer {
    RenderTexture2D target;
    int   tw, th;

    Model grid;
    bool  grid_ready;

    Shader   lit;
    int      loc_view_pos;
    Material mat;

    Mesh     unit_cube, unit_cyl, unit_sphere, unit_cone;
    MeshSlot cache[MESH_CACHE_SIZE];

    bool show_grid;
    bool show_axes;
    bool show_mounts;
} Renderer;

/* Everything the viewport needs to know for one frame. */
typedef struct RenderInput {
    const Scene   *scene;
    const ViewCam *cam;
    ViewMode       mode;

    const Gizmo   *gizmo;        /* move / rotate handles, NULL to hide  */
    const PartInstance *ghost;   /* part being dragged, NULL when idle */
    SnapResult          snap;
    bool                snap_valid;
} RenderInput;

void renderer_init(Renderer *r);
void renderer_shutdown(Renderer *r);
void renderer_resize(Renderer *r, int w, int h);
void renderer_draw(Renderer *r, const RenderInput *in);

/* Shared by the renderer and the gizmo so highlights match. */
Color mount_type_color(MountType t);

#endif
