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
#include "sim/thermal.h"

/* What the viewport colours parts by, instead of their catalogue colour. */
typedef enum OverlayMode {
    OVERLAY_NONE = 0,
    OVERLAY_HEAT,
    OVERLAY_STRESS
} OverlayMode;

#define MESH_CACHE_SIZE 24

typedef struct MeshSlot {
    bool  used;
    int   kind;        /* PrimKind it serves      */
    float k1, k2;      /* shape keys              */
    Mesh  mesh;
} MeshSlot;

#define RAIN_MAX_DROPS   400
#define SNOW_MAX_FLAKES   250

typedef struct RainDrop  { Vector3 pos; float speed; } RainDrop;
typedef struct SnowFlake { Vector3 pos; float speed; float phase; } SnowFlake;

typedef struct Renderer {
    RenderTexture2D target;
    int   tw, th;

    Model grid;
    bool  grid_ready;

    Shader   lit;
    int      loc_view_pos;
    int      loc_cutaway_on;
    int      loc_cutaway_z;
    Material mat;

    Mesh     unit_cube, unit_cyl, unit_sphere, unit_cone;
    MeshSlot cache[MESH_CACHE_SIZE];

    bool show_grid;
    bool show_axes;
    bool show_mounts;

    /* Weather visuals: real per-particle state so rain and snow keep
     * falling smoothly frame to frame instead of being redrawn from
     * scratch each time -- the same reason the mesh cache above persists. */
    RainDrop  rain[RAIN_MAX_DROPS];
    SnowFlake snow[SNOW_MAX_FLAKES];
    bool      weather_seeded;
    float     snow_accum;        /* 0..1 build-up rendered as a ground layer */
    float     shimmer_time;
} Renderer;

#define RENDER_MAX_FLASHES 16

/* A combustion event to draw this frame: a glowing burst at a cylinder's
 * chamber. `strength` already encodes how far into its burn that cylinder
 * is (rising then falling as the flame front crosses the chamber), so the
 * renderer just has to draw a blob that size -- it does not need to know
 * anything about combustion timing itself. */
typedef struct CombustionFlash {
    Vector3 pos;
    float   strength;    /* 0..1, peaks mid-burn                */
    Color   color;       /* driven by peak cylinder pressure     */
} CombustionFlash;

/* Everything the viewport needs to know for one frame. */
typedef struct RenderInput {
    const Scene   *scene;
    const ViewCam *cam;
    ViewMode       mode;

    const Gizmo   *gizmo;        /* move / rotate handles, NULL to hide  */
    const PartInstance *ghost;   /* part being dragged, NULL when idle */
    SnapResult          snap;
    bool                snap_valid;

    const CombustionFlash *flashes;
    int                    flash_count;

    WeatherState weather;
    float        ambient_temp_c;   /* lets snow melt away once it warms up */
    float        block_temp_c;     /* drives the heat shimmer              */
    float        dt_s;             /* advances rain/snow/shimmer this frame */

    /* Analysis overlays. Both arrays are indexed the same way as
     * scene->parts[], and must be at least scene->count long. */
    OverlayMode  overlay_mode;
    const float *part_temp_c;      /* degrees C, one per scene part         */
    const float *part_stress;      /* fraction of yield, one per scene part */

    bool  cutaway_enabled;
    float cutaway_position;        /* 0 = whole engine, 1 = sliced to the centreline */

    float explode_factor;          /* 0 = assembled, 1 = fully blown apart  */
} RenderInput;

void renderer_init(Renderer *r);
void renderer_shutdown(Renderer *r);
void renderer_resize(Renderer *r, int w, int h);
void renderer_draw(Renderer *r, const RenderInput *in);

/* Shared by the renderer and the gizmo so highlights match. */
Color mount_type_color(MountType t);

#endif
