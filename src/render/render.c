#include "render/render.h"

#include "rlgl.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>

/* Dot-grid floor -------------------------------------------------------- */
#define GRID_HALF     75      /* dots reach +/- this many world units */
#define GRID_STEP     1.0f    /* 1 world unit = 1 cm                   */
#define DOT_RADIUS    0.085f
#define MAJOR_EVERY   10      /* a brighter line every 10 cm           */

static const Color BG_TOP    = {  30,  52,  86, 255 };
static const Color BG_BOTTOM = {  13,  22,  38, 255 };
static const Color AXIS_X    = { 220,  82,  86, 255 };
static const Color AXIS_Z    = {  86, 156, 240, 255 };

/* Builds one static mesh holding every grid dot as a small quad. Baking it
 * once beats issuing ten thousand draw calls a frame. */
static Model build_grid_model(void)
{
    const int side  = GRID_HALF * 2 + 1;
    const int dots  = side * side;
    const int verts = dots * 6;

    Mesh mesh = { 0 };
    mesh.vertexCount   = verts;
    mesh.triangleCount = dots * 2;
    mesh.vertices  = (float *)MemAlloc((unsigned int)verts * 3 * sizeof(float));
    mesh.normals   = (float *)MemAlloc((unsigned int)verts * 3 * sizeof(float));
    mesh.texcoords = (float *)MemAlloc((unsigned int)verts * 2 * sizeof(float));
    mesh.colors    = (unsigned char *)MemAlloc((unsigned int)verts * 4 * sizeof(unsigned char));

    const float edge = (float)GRID_HALF * GRID_STEP;
    int v = 0;

    for (int iz = -GRID_HALF; iz <= GRID_HALF; iz++) {
        for (int ix = -GRID_HALF; ix <= GRID_HALF; ix++) {
            float x = (float)ix * GRID_STEP;
            float z = (float)iz * GRID_STEP;

            /* Fade the grid out towards its edge so it reads as infinite
             * instead of stopping at a hard square. */
            float d = sqrtf(x * x + z * z) / edge;
            float fade = 1.0f - clampf(d, 0.0f, 1.0f);
            fade = fade * fade;

            bool major = (ix % MAJOR_EVERY == 0) && (iz % MAJOR_EVERY == 0);
            float s = major ? DOT_RADIUS * 2.1f : DOT_RADIUS;
            unsigned char a = (unsigned char)(clampf(fade * (major ? 255.0f : 205.0f), 0.0f, 255.0f));
            unsigned char lum = major ? 235 : 175;

            const float qx[6] = { -s, -s,  s, -s,  s,  s };
            const float qz[6] = { -s,  s,  s, -s,  s, -s };
            for (int k = 0; k < 6; k++) {
                mesh.vertices[v * 3 + 0] = x + qx[k];
                mesh.vertices[v * 3 + 1] = 0.0f;
                mesh.vertices[v * 3 + 2] = z + qz[k];
                mesh.normals[v * 3 + 0]  = 0.0f;
                mesh.normals[v * 3 + 1]  = 1.0f;
                mesh.normals[v * 3 + 2]  = 0.0f;
                mesh.texcoords[v * 2 + 0] = 0.0f;
                mesh.texcoords[v * 2 + 1] = 0.0f;
                mesh.colors[v * 4 + 0] = lum;
                mesh.colors[v * 4 + 1] = (unsigned char)(lum + 12 > 255 ? 255 : lum + 12);
                mesh.colors[v * 4 + 2] = 255;
                mesh.colors[v * 4 + 3] = a;
                v++;
            }
        }
    }

    UploadMesh(&mesh, false);
    return LoadModelFromMesh(mesh);
}

void renderer_init(Renderer *r)
{
    memset(r, 0, sizeof(*r));
    r->show_grid = true;
    r->show_axes = true;
    r->grid = build_grid_model();
    r->grid_ready = true;
}

void renderer_shutdown(Renderer *r)
{
    if (r->grid_ready) { UnloadModel(r->grid); r->grid_ready = false; }
    if (r->tw > 0)     { UnloadRenderTexture(r->target); r->tw = r->th = 0; }
}

void renderer_resize(Renderer *r, int w, int h)
{
    if (w < 16) w = 16;
    if (h < 16) h = 16;
    if (r->tw == w && r->th == h) return;
    if (r->tw > 0) UnloadRenderTexture(r->target);
    r->target = LoadRenderTexture(w, h);
    SetTextureFilter(r->target.texture, TEXTURE_FILTER_BILINEAR);
    r->tw = w;
    r->th = h;
}

/* Faint major lines under the dots give the eye something to follow. */
static void draw_major_lines(void)
{
    const float edge = (float)GRID_HALF * GRID_STEP;
    Color line = { 96, 130, 180, 70 };
    for (int i = -GRID_HALF; i <= GRID_HALF; i += MAJOR_EVERY) {
        float p = (float)i * GRID_STEP;
        if (i == 0) continue;                 /* axes are drawn separately */
        DrawLine3D((Vector3){ p, 0.0f, -edge }, (Vector3){ p, 0.0f, edge }, line);
        DrawLine3D((Vector3){ -edge, 0.0f, p }, (Vector3){ edge, 0.0f, p }, line);
    }
}

static void draw_axes(void)
{
    const float edge = (float)GRID_HALF * GRID_STEP;
    DrawLine3D((Vector3){ -edge, 0.0f, 0.0f }, (Vector3){ edge, 0.0f, 0.0f }, AXIS_X);
    DrawLine3D((Vector3){ 0.0f, 0.0f, -edge }, (Vector3){ 0.0f, 0.0f, edge }, AXIS_Z);
}

void renderer_draw(Renderer *r, const Scene *scene, const ViewCam *vc, ViewMode mode)
{
    (void)scene;
    if (r->tw <= 0) return;

    Camera3D cam = viewcam_camera(vc, mode);

    BeginTextureMode(r->target);
        ClearBackground(BG_BOTTOM);
        /* Subtle vertical gradient behind everything. */
        DrawRectangleGradientV(0, 0, r->tw, r->th, BG_TOP, BG_BOTTOM);

        BeginMode3D(cam);
            if (r->show_grid) {
                draw_major_lines();
                /* Grid quads are flat; show them from underneath too. */
                rlDisableBackfaceCulling();
                DrawModel(r->grid, (Vector3){ 0.0f, 0.0f, 0.0f }, 1.0f, WHITE);
                rlEnableBackfaceCulling();
            }
            if (r->show_axes) draw_axes();
        EndMode3D();
    EndTextureMode();
}
