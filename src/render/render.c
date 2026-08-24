#include "render/render.h"

#include "rlgl.h"
#include "raymath.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>

/* Dot-grid floor -------------------------------------------------------- */
#define GRID_HALF     75      /* dots reach +/- this many world units */
#define GRID_STEP     1.0f    /* 1 world unit = 1 cm                   */
#define DOT_RADIUS    0.085f
#define MAJOR_EVERY   10      /* a brighter line every 10 cm           */

#define TUBE_SLICES   36
#define HELIX_SIDES    7
#define HELIX_SEG_PER_TURN 20

static const Color BG_TOP    = {  30,  52,  86, 255 };
static const Color BG_BOTTOM = {  13,  22,  38, 255 };
static const Color AXIS_X    = { 220,  82,  86, 255 };
static const Color AXIS_Z    = {  86, 156, 240, 255 };
static const Color SELECT_COL= {  94, 178, 255, 255 };
static const Color SNAP_COL  = { 120, 240, 170, 255 };

/* ------------------------------------------------------------ lighting */

static const char *LIT_VS =
"#version 330\n"
"in vec3 vertexPosition;\n"
"in vec3 vertexNormal;\n"
"in vec4 vertexColor;\n"
"uniform mat4 mvp;\n"
"uniform mat4 matModel;\n"
"uniform mat4 matNormal;\n"
"out vec3 fragPos;\n"
"out vec3 fragNormal;\n"
"out vec4 fragColor;\n"
"void main() {\n"
"    fragPos = vec3(matModel * vec4(vertexPosition, 1.0));\n"
"    fragNormal = normalize(vec3(matNormal * vec4(vertexNormal, 0.0)));\n"
"    fragColor = vertexColor;\n"
"    gl_Position = mvp * vec4(vertexPosition, 1.0);\n"
"}\n";

/* Two directional lights and a cool rim so metal parts read as solid
 * shapes instead of flat silhouettes. */
static const char *LIT_FS =
"#version 330\n"
"in vec3 fragPos;\n"
"in vec3 fragNormal;\n"
"in vec4 fragColor;\n"
"uniform vec4 colDiffuse;\n"
"uniform vec3 viewPos;\n"
"uniform float cutawayOn;\n"
"uniform float cutawayZ;\n"
"out vec4 finalColor;\n"
"void main() {\n"
"    if (cutawayOn > 0.5 && fragPos.z > cutawayZ) discard;\n"
"    vec3 n = normalize(fragNormal);\n"
"    vec3 v = normalize(viewPos - fragPos);\n"
"    if (dot(n, v) < 0.0) n = -n;\n"
"    vec3 key  = normalize(vec3(-0.42,  0.86,  0.30));\n"
"    vec3 fill = normalize(vec3( 0.65,  0.22, -0.72));\n"
"    float d1 = max(dot(n, key), 0.0);\n"
"    float d2 = max(dot(n, fill), 0.0) * 0.34;\n"
"    vec3 h = normalize(key + v);\n"
"    float spec = pow(max(dot(n, h), 0.0), 42.0) * 0.32;\n"
"    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.20;\n"
"    vec3 base = colDiffuse.rgb * fragColor.rgb;\n"
"    vec3 c = base * (0.30 + d1 * 0.78 + d2) + vec3(spec) + vec3(0.36, 0.52, 0.85) * rim;\n"
"    finalColor = vec4(c, colDiffuse.a * fragColor.a);\n"
"}\n";

/* --------------------------------------------------------- unit meshes */

static void mesh_shift_y(Mesh *m, float dy)
{
    for (int i = 0; i < m->vertexCount; i++) m->vertices[i * 3 + 1] += dy;
}

/* Hollow cylinder: outer radius 1, height 1 centred on the origin, inner
 * radius `k`. Built by hand because raylib has no tube generator. */
static Mesh gen_tube(float k)
{
    if (k < 0.0f) k = 0.0f;
    if (k > 0.985f) k = 0.985f;

    const int   n  = TUBE_SLICES;
    const float hy = 0.5f;
    const int   quads = n * 4;                 /* outer, inner, top, bottom */
    const int   verts = quads * 6;

    Mesh m = { 0 };
    m.vertexCount   = verts;
    m.triangleCount = quads * 2;
    m.vertices = (float *)MemAlloc((unsigned)verts * 3 * sizeof(float));
    m.normals  = (float *)MemAlloc((unsigned)verts * 3 * sizeof(float));

    int v = 0;
    #define PUSH(px, py, pz, nx, ny, nz) do { \
        m.vertices[v*3+0]=(px); m.vertices[v*3+1]=(py); m.vertices[v*3+2]=(pz); \
        m.normals[v*3+0]=(nx);  m.normals[v*3+1]=(ny);  m.normals[v*3+2]=(nz); v++; } while (0)

    for (int i = 0; i < n; i++) {
        float a0 = 2.0f * (float)ENGINR_PI * (float)i / (float)n;
        float a1 = 2.0f * (float)ENGINR_PI * (float)(i + 1) / (float)n;
        float c0 = cosf(a0), s0 = sinf(a0), c1 = cosf(a1), s1 = sinf(a1);

        /* outer wall */
        PUSH(c0, -hy, s0, c0, 0, s0); PUSH(c0, hy, s0, c0, 0, s0); PUSH(c1, hy, s1, c1, 0, s1);
        PUSH(c0, -hy, s0, c0, 0, s0); PUSH(c1, hy, s1, c1, 0, s1); PUSH(c1, -hy, s1, c1, 0, s1);
        /* inner wall, normals point inwards */
        PUSH(c0*k, -hy, s0*k, -c0, 0, -s0); PUSH(c1*k, hy, s1*k, -c1, 0, -s1); PUSH(c0*k, hy, s0*k, -c0, 0, -s0);
        PUSH(c0*k, -hy, s0*k, -c0, 0, -s0); PUSH(c1*k, -hy, s1*k, -c1, 0, -s1); PUSH(c1*k, hy, s1*k, -c1, 0, -s1);
        /* top ring */
        PUSH(c0, hy, s0, 0, 1, 0); PUSH(c0*k, hy, s0*k, 0, 1, 0); PUSH(c1*k, hy, s1*k, 0, 1, 0);
        PUSH(c0, hy, s0, 0, 1, 0); PUSH(c1*k, hy, s1*k, 0, 1, 0); PUSH(c1, hy, s1, 0, 1, 0);
        /* bottom ring */
        PUSH(c0, -hy, s0, 0, -1, 0); PUSH(c1*k, -hy, s1*k, 0, -1, 0); PUSH(c0*k, -hy, s0*k, 0, -1, 0);
        PUSH(c0, -hy, s0, 0, -1, 0); PUSH(c1, -hy, s1, 0, -1, 0); PUSH(c1*k, -hy, s1*k, 0, -1, 0);
    }
    #undef PUSH

    UploadMesh(&m, false);
    return m;
}

/* Coil spring: a round wire of radius `w` swept `turns` times around a coil
 * of radius 1, rising from y = -0.5 to y = +0.5. */
static Mesh gen_helix(float w, int turns)
{
    if (turns < 1)  turns = 1;
    if (turns > 24) turns = 24;
    if (w < 0.01f)  w = 0.01f;
    if (w > 0.45f)  w = 0.45f;

    const int segs  = HELIX_SEG_PER_TURN * turns;
    const int sides = HELIX_SIDES;
    const int verts = segs * sides * 6;

    Mesh m = { 0 };
    m.vertexCount   = verts;
    m.triangleCount = segs * sides * 2;
    m.vertices = (float *)MemAlloc((unsigned)verts * 3 * sizeof(float));
    m.normals  = (float *)MemAlloc((unsigned)verts * 3 * sizeof(float));

    int v = 0;
    for (int i = 0; i < segs; i++) {
        for (int j = 0; j < sides; j++) {
            /* Two path samples and two cross-section angles make one quad. */
            float pts[4][3], nrm[4][3];
            const int si[4] = { i, i + 1, i + 1, i };
            const int sj[4] = { j, j, j + 1, j + 1 };
            for (int c = 0; c < 4; c++) {
                float t   = (float)si[c] / (float)segs;
                float ang = 2.0f * (float)ENGINR_PI * (float)turns * t;
                float ca = cosf(ang), sa = sinf(ang);
                float phi = 2.0f * (float)ENGINR_PI * (float)sj[c] / (float)sides;
                /* Local frame: outward radial, and up. */
                float nx = ca * cosf(phi), nz = sa * cosf(phi), ny = sinf(phi);
                nrm[c][0] = nx; nrm[c][1] = ny; nrm[c][2] = nz;
                pts[c][0] = ca + nx * w;
                pts[c][1] = -0.5f + t + ny * w;
                pts[c][2] = sa + nz * w;
            }
            const int order[6] = { 0, 1, 2, 0, 2, 3 };
            for (int k = 0; k < 6; k++) {
                int c = order[k];
                m.vertices[v*3+0] = pts[c][0]; m.vertices[v*3+1] = pts[c][1]; m.vertices[v*3+2] = pts[c][2];
                m.normals[v*3+0]  = nrm[c][0]; m.normals[v*3+1]  = nrm[c][1]; m.normals[v*3+2]  = nrm[c][2];
                v++;
            }
        }
    }
    UploadMesh(&m, false);
    return m;
}

/* Shapes whose form depends on a ratio get built once and kept. */
static Mesh *cache_get(Renderer *r, int kind, float k1, float k2)
{
    for (int i = 0; i < MESH_CACHE_SIZE; i++) {
        MeshSlot *s = &r->cache[i];
        if (s->used && s->kind == kind && fabsf(s->k1 - k1) < 0.001f && fabsf(s->k2 - k2) < 0.001f)
            return &s->mesh;
    }
    for (int i = 0; i < MESH_CACHE_SIZE; i++) {
        MeshSlot *s = &r->cache[i];
        if (s->used) continue;
        s->used = true; s->kind = kind; s->k1 = k1; s->k2 = k2;
        s->mesh = (kind == PRIM_TUBE) ? gen_tube(k1) : gen_helix(k1, (int)(k2 + 0.5f));
        return &s->mesh;
    }
    /* Cache full: reuse the first slot rather than leaking a new mesh every
     * frame. Quantised keys make this rare. */
    MeshSlot *s = &r->cache[0];
    UnloadMesh(s->mesh);
    s->kind = kind; s->k1 = k1; s->k2 = k2;
    s->mesh = (kind == PRIM_TUBE) ? gen_tube(k1) : gen_helix(k1, (int)(k2 + 0.5f));
    return &s->mesh;
}

/* ----------------------------------------------------------- grid floor */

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

/* ------------------------------------------------------------- weather */

#define WEATHER_SPAN     22.0f   /* half-width of the region drops fall through, world units */
#define WEATHER_TOP      30.0f
#define WEATHER_GROUND    0.0f

static float rand01(void) { return (float)GetRandomValue(0, 10000) / 10000.0f; }

static void seed_weather(Renderer *r)
{
    for (int i = 0; i < RAIN_MAX_DROPS; i++) {
        RainDrop *d = &r->rain[i];
        d->pos   = (Vector3){ (rand01() * 2.0f - 1.0f) * WEATHER_SPAN,
                              rand01() * WEATHER_TOP,
                              (rand01() * 2.0f - 1.0f) * WEATHER_SPAN };
        d->speed = 22.0f + rand01() * 10.0f;
    }
    for (int i = 0; i < SNOW_MAX_FLAKES; i++) {
        SnowFlake *f = &r->snow[i];
        f->pos   = (Vector3){ (rand01() * 2.0f - 1.0f) * WEATHER_SPAN,
                              rand01() * WEATHER_TOP,
                              (rand01() * 2.0f - 1.0f) * WEATHER_SPAN };
        f->speed = 2.0f + rand01() * 1.5f;
        f->phase = rand01() * 6.2832f;
    }
    r->weather_seeded = true;
}

static const Color RAIN_COLOR = { 170, 200, 230, 140 };
static const Color SNOW_COLOR = { 255, 255, 255, 235 };

static void update_draw_rain(Renderer *r, float intensity, float dt)
{
    if (intensity <= 0.01f) return;
    int active = (int)(intensity * (float)RAIN_MAX_DROPS);

    for (int i = 0; i < active; i++) {
        RainDrop *d = &r->rain[i];
        d->pos.y -= d->speed * dt;
        if (d->pos.y < WEATHER_GROUND) {
            d->pos.y = WEATHER_TOP;
            d->pos.x = (rand01() * 2.0f - 1.0f) * WEATHER_SPAN;
            d->pos.z = (rand01() * 2.0f - 1.0f) * WEATHER_SPAN;
        }
        Vector3 tail = { d->pos.x, d->pos.y + d->speed * 0.05f, d->pos.z };
        DrawLine3D(d->pos, tail, RAIN_COLOR);
    }
}

static void update_draw_snow(Renderer *r, float intensity, float dt)
{
    if (intensity <= 0.01f) return;
    int active = (int)(intensity * (float)SNOW_MAX_FLAKES);

    for (int i = 0; i < active; i++) {
        SnowFlake *f = &r->snow[i];
        f->phase += dt * 1.2f;
        f->pos.y -= f->speed * dt;
        f->pos.x += sinf(f->phase) * dt * 0.6f;
        if (f->pos.y < WEATHER_GROUND) {
            f->pos.y = WEATHER_TOP;
            f->pos.x = (rand01() * 2.0f - 1.0f) * WEATHER_SPAN;
            f->pos.z = (rand01() * 2.0f - 1.0f) * WEATHER_SPAN;
        }
        DrawSphere(f->pos, 0.32f, SNOW_COLOR);
    }
}

/* A flat, near-zero-height cylinder reads as a filled disc from above --
 * good enough for a snow layer without modelling actual drift geometry. */
static void draw_snow_accum(float amount)
{
    if (amount < 0.01f) return;
    float radius = 6.0f + 16.0f * sqrtf(amount);
    Color c = { 250, 250, 255, (unsigned char)(160.0f * amount) };
    DrawCylinder((Vector3){ 0.0f, 0.015f, 0.0f }, radius, radius, 0.03f, 28, c);
}

/* Heat shimmer: not a real screen-space refraction (this renderer has no
 * post-process pass to sample), but a stack of soft, slowly rippling,
 * barely-there blobs rising off the hottest part of the build. Intensity
 * and height both come straight from block temperature. */
static void draw_heat_shimmer(BoundingBox bounds, float block_temp_c, float time)
{
    float t = clampf((block_temp_c - 60.0f) / 90.0f, 0.0f, 1.0f);
    if (t < 0.02f) return;

    Vector3 c = { (bounds.min.x + bounds.max.x) * 0.5f, bounds.max.y, (bounds.min.z + bounds.max.z) * 0.5f };
    float spread = fmaxf(bounds.max.x - bounds.min.x, bounds.max.z - bounds.min.z) * 0.5f;
    if (spread < 2.0f) spread = 2.0f;

    const int layers = 5;
    for (int i = 0; i < layers; i++) {
        float phase = time * (1.3f + 0.2f * (float)i) + (float)i * 1.7f;
        float rise  = fmodf(time * 0.6f + (float)i * 0.37f, 1.0f);
        Vector3 p = {
            c.x + sinf(phase) * spread * 0.3f,
            c.y + rise * (2.0f + 3.0f * t),
            c.z + cosf(phase * 0.8f) * spread * 0.3f
        };
        float wobble = sinf(phase * 2.0f) * 0.15f;
        unsigned char a = (unsigned char)(28.0f * t * (1.0f - rise));
        Color glow = { 255, 235, 210, a };
        DrawSphere(p, (0.35f + wobble + 0.4f) * (0.6f + 0.4f * t), glow);
    }
}


/* --------------------------------------------------------------- setup */

void renderer_init(Renderer *r)
{
    memset(r, 0, sizeof(*r));
    r->show_grid   = true;
    r->show_axes   = true;
    r->show_mounts = true;

    r->grid = build_grid_model();
    r->grid_ready = true;

    r->lit = LoadShaderFromMemory(LIT_VS, LIT_FS);
    r->loc_view_pos   = GetShaderLocation(r->lit, "viewPos");
    r->loc_cutaway_on = GetShaderLocation(r->lit, "cutawayOn");
    r->loc_cutaway_z  = GetShaderLocation(r->lit, "cutawayZ");

    r->mat = LoadMaterialDefault();
    r->mat.shader = r->lit;

    seed_weather(r);

    r->unit_cube   = GenMeshCube(1.0f, 1.0f, 1.0f);
    r->unit_cyl    = GenMeshCylinder(1.0f, 1.0f, 28);
    r->unit_cone   = GenMeshCone(1.0f, 1.0f, 24);
    r->unit_sphere = GenMeshSphere(1.0f, 14, 20);
    /* raylib builds cylinders and cones sitting on the origin; centre them
     * so a primitive's position means its middle. */
    mesh_shift_y(&r->unit_cyl, -0.5f);
    mesh_shift_y(&r->unit_cone, -0.5f);
    UpdateMeshBuffer(r->unit_cyl, 0, r->unit_cyl.vertices, r->unit_cyl.vertexCount * 3 * (int)sizeof(float), 0);
    UpdateMeshBuffer(r->unit_cone, 0, r->unit_cone.vertices, r->unit_cone.vertexCount * 3 * (int)sizeof(float), 0);
}

void renderer_shutdown(Renderer *r)
{
    if (r->grid_ready) { UnloadModel(r->grid); r->grid_ready = false; }
    if (r->tw > 0)     { UnloadRenderTexture(r->target); r->tw = r->th = 0; }

    UnloadMesh(r->unit_cube);
    UnloadMesh(r->unit_cyl);
    UnloadMesh(r->unit_cone);
    UnloadMesh(r->unit_sphere);
    for (int i = 0; i < MESH_CACHE_SIZE; i++)
        if (r->cache[i].used) UnloadMesh(r->cache[i].mesh);

    /* The default material owns a shared texture; only the shader is ours. */
    UnloadShader(r->lit);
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

/* ---------------------------------------------------------- part shapes */

Color mount_type_color(MountType t)
{
    switch (t) {
        case MOUNT_CRANK_PIN:    return (Color){ 255, 170,  70, 255 };
        case MOUNT_CRANK_MAIN:   return (Color){ 255, 120,  90, 255 };
        case MOUNT_WRIST_PIN:    return (Color){ 255, 210,  90, 255 };
        case MOUNT_SHAFT:        return (Color){ 150, 200, 255, 255 };
        case MOUNT_BOLT_FACE:    return (Color){ 180, 190, 200, 255 };
        case MOUNT_DECK:         return (Color){ 240, 160, 200, 255 };
        case MOUNT_PAN_RAIL:     return (Color){ 150, 170, 210, 255 };
        case MOUNT_BELL_FACE:    return (Color){ 190, 170, 230, 255 };
        case MOUNT_CLUTCH_FACE:  return (Color){ 210, 190, 160, 255 };
        case MOUNT_FLUID_PORT:   return (Color){  90, 200, 255, 255 };
        case MOUNT_INTAKE_PORT:  return (Color){ 120, 230, 160, 255 };
        case MOUNT_EXHAUST_PORT: return (Color){ 255, 130, 110, 255 };
        case MOUNT_BORE:         return (Color){ 200, 160, 255, 255 };
        case MOUNT_VALVE_SEAT:   return (Color){ 255, 190, 140, 255 };
        case MOUNT_VALVE_STEM:   return (Color){ 230, 220, 140, 255 };
        case MOUNT_SPARK_HOLE:   return (Color){ 255, 240, 120, 255 };
        case MOUNT_CAM_JOURNAL:  return (Color){ 170, 180, 255, 255 };
        case MOUNT_CAM_LOBE:     return (Color){ 200, 200, 255, 255 };
        case MOUNT_PUSHROD_END:  return (Color){ 190, 220, 200, 255 };
        case MOUNT_ELECTRICAL:   return (Color){ 255, 220, 200, 255 };
        case MOUNT_BELT:         return (Color){ 160, 160, 170, 255 };
        default:                 return (Color){ 200, 200, 200, 255 };
    }
}

static Color hex_color(unsigned rgb, unsigned char a)
{
    return (Color){ (unsigned char)((rgb >> 16) & 0xFF),
                    (unsigned char)((rgb >> 8) & 0xFF),
                    (unsigned char)(rgb & 0xFF), a };
}

/* Quantise the shape keys so the mesh cache actually hits. */
static float quantise(float v, float step)
{
    return roundf(v / step) * step;
}

static void draw_prim(Renderer *r, const ResolvedPrim *rp, Color tint)
{
    Mesh *mesh = NULL;
    Vector3 scale = { 1, 1, 1 };
    float s = MM_TO_WORLD;   /* the part transform already applies this */
    (void)s;

    switch (rp->kind) {
        case PRIM_BOX:
            mesh = &r->unit_cube;
            scale = (Vector3){ rp->size.x, rp->size.y, rp->size.z };
            break;
        case PRIM_CYL:
            mesh = &r->unit_cyl;
            scale = (Vector3){ rp->size.x, rp->size.y, rp->size.x };
            break;
        case PRIM_CONE:
            mesh = &r->unit_cone;
            scale = (Vector3){ rp->size.x, rp->size.y, rp->size.x };
            break;
        case PRIM_SPHERE:
            mesh = &r->unit_sphere;
            scale = (Vector3){ rp->size.x, rp->size.x, rp->size.x };
            break;
        case PRIM_TUBE: {
            float outer = rp->size.x;
            if (outer < 1e-4f) return;
            float k = quantise(clampf(rp->size.z / outer, 0.0f, 0.985f), 0.02f);
            mesh = cache_get(r, PRIM_TUBE, k, 0.0f);
            scale = (Vector3){ outer, rp->size.y, outer };
            break;
        }
        case PRIM_HELIX: {
            float coil = rp->size.x;
            if (coil < 1e-4f) return;
            float w = quantise(clampf(rp->size.z / coil, 0.02f, 0.45f), 0.02f);
            float turns = clampf(rp->aux, 1.0f, 24.0f);
            mesh = cache_get(r, PRIM_HELIX, w, roundf(turns));
            scale = (Vector3){ coil, rp->size.y, coil };
            break;
        }
        default: return;
    }
    if (!mesh) return;

    Matrix m = MatrixMultiply(MatrixScale(scale.x, scale.y, scale.z), rp->xform);
    r->mat.maps[MATERIAL_MAP_DIFFUSE].color = tint;
    DrawMesh(*mesh, r->mat, m);
}

static void draw_part(Renderer *r, const PartInstance *p, unsigned char alpha, bool tint_override, Color override_col)
{
    ResolvedPrim prims[MAX_RESOLVED_PRIMS];
    int n = part_inst_prims(p, prims, MAX_RESOLVED_PRIMS);
    for (int i = 0; i < n; i++) {
        Color c = tint_override ? override_col : hex_color(prims[i].color, 255);
        c.a = alpha;
        draw_prim(r, &prims[i], c);
    }
}

/* Same as draw_part, but offset in world space first -- the only thing the
 * exploded view needs, since every part already carries its own absolute
 * position rather than a parent-relative one. */
static void draw_part_offset(Renderer *r, const PartInstance *p, unsigned char alpha,
                             bool tint_override, Color override_col, Vector3 offset)
{
    if (offset.x == 0.0f && offset.y == 0.0f && offset.z == 0.0f) {
        draw_part(r, p, alpha, tint_override, override_col);
        return;
    }
    PartInstance tmp = *p;
    tmp.pos = Vector3Add(tmp.pos, offset);
    draw_part(r, &tmp, alpha, tint_override, override_col);
}

/* A thermal-camera-style ramp: cool blue through green and yellow to a hot
 * red, the palette anyone glancing at a heat map already reads correctly. */
static Color heat_ramp_color(float temp_c)
{
    static const Color stops[5] = {
        {  40,  60, 190, 255 },
        {  40, 180, 220, 255 },
        {  70, 210,  90, 255 },
        { 250, 210,  40, 255 },
        { 235,  40,  30, 255 },
    };
    float t = clampf((temp_c - 20.0f) / 480.0f, 0.0f, 1.0f) * 4.0f;
    int i = (int)t; if (i > 3) i = 3;
    float f = t - (float)i;
    Color a = stops[i], b = stops[i + 1];
    return (Color){ (unsigned char)(a.r + (b.r - a.r) * f),
                    (unsigned char)(a.g + (b.g - a.g) * f),
                    (unsigned char)(a.b + (b.b - a.b) * f), 255 };
}

/* Green well under yield, through yellow, to red at or past it. */
static Color stress_ramp_color(float fraction)
{
    static const Color stops[3] = {
        {  70, 200,  90, 255 },
        { 250, 210,  40, 255 },
        { 235,  40,  30, 255 },
    };
    float t = clampf(fraction, 0.0f, 1.0f) * 2.0f;
    int i = (int)t; if (i > 1) i = 1;
    float f = t - (float)i;
    Color a = stops[i], b = stops[i + 1];
    return (Color){ (unsigned char)(a.r + (b.r - a.r) * f),
                    (unsigned char)(a.g + (b.g - a.g) * f),
                    (unsigned char)(a.b + (b.b - a.b) * f), 255 };
}

/* A handful of fixed directions, reused for every flash so the burst reads
 * as a consistent starburst rather than a random sparkle each frame. */
static const Vector3 FLASH_SPARK_DIRS[8] = {
    {  1.0f,  0.35f,  0.0f  }, { -1.0f,  0.35f,  0.0f  },
    {  0.0f,  0.35f,  1.0f  }, {  0.0f,  0.35f, -1.0f  },
    {  0.7f,  0.55f,  0.7f  }, { -0.7f,  0.55f,  0.7f  },
    {  0.7f,  0.55f, -0.7f  }, { -0.7f,  0.55f, -0.7f  },
};

/* Combustion flash: a soft glow (two nested translucent spheres standing in
 * for a bloom, since raylib has no post-process glow here) plus a few
 * sparks thrown outward, all sized and coloured by how hard this cylinder
 * is firing right now. */
static void draw_combustion_flash(Vector3 pos, float strength, Color color)
{
    if (strength < 0.02f) return;
    strength = clampf(strength, 0.0f, 1.0f);

    float core_r = 0.35f + 0.9f * strength;
    Color halo = color; halo.a = (unsigned char)(70.0f * strength);
    Color core = color; core.a = (unsigned char)(200.0f * strength);
    Color hot  = WHITE;  hot.a  = (unsigned char)(220.0f * strength);

    DrawSphere(pos, core_r * 1.8f, halo);
    DrawSphere(pos, core_r, core);
    DrawSphere(pos, core_r * 0.4f, hot);

    for (int i = 0; i < 8; i++) {
        Vector3 tip = Vector3Add(pos, Vector3Scale(FLASH_SPARK_DIRS[i], core_r * (1.6f + 1.4f * strength)));
        Color spark = color; spark.a = (unsigned char)(160.0f * strength);
        DrawLine3D(pos, tip, spark);
    }
}

static void draw_mount_markers(const PartInstance *p, float size, bool bright)
{
    ResolvedMount ms[MAX_RESOLVED_MOUNTS];
    int n = part_inst_mounts(p, ms, MAX_RESOLVED_MOUNTS);
    for (int i = 0; i < n; i++) {
        Color c = mount_type_color(ms[i].type);
        if (!bright) { c.a = 150; }
        DrawSphere(ms[i].pos, size, c);
        DrawLine3D(ms[i].pos, Vector3Add(ms[i].pos, Vector3Scale(ms[i].dir, size * 4.0f)), c);
    }
}

/* ----------------------------------------------------------- grid lines */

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

/* ---------------------------------------------------------------- frame */

void renderer_draw(Renderer *r, const RenderInput *in)
{
    if (r->tw <= 0) return;

    Camera3D cam = viewcam_camera(in->cam, in->mode);
    float vp[3] = { cam.position.x, cam.position.y, cam.position.z };

    BeginTextureMode(r->target);
        ClearBackground(BG_BOTTOM);
        DrawRectangleGradientV(0, 0, r->tw, r->th, BG_TOP, BG_BOTTOM);

        BeginMode3D(cam);
            if (r->show_grid) {
                draw_major_lines();
                rlDisableBackfaceCulling();
                DrawModel(r->grid, (Vector3){ 0.0f, 0.0f, 0.0f }, 1.0f, WHITE);
                rlEnableBackfaceCulling();
            }
            if (r->show_axes) draw_axes();

            /* Snow accumulation grows while it is snowing and melts back
             * once things warm up -- driven by the same ambient/block
             * temperatures the thermal model already tracks, not a timer
             * of its own. */
            {
                float melt = (in->ambient_temp_c > 0.5f || in->block_temp_c > 40.0f) ? 0.06f : 0.0f;
                r->snow_accum += in->weather.snow_intensity * in->dt_s * 0.02f - melt * in->dt_s;
                r->snow_accum = clampf(r->snow_accum, 0.0f, 1.0f);
            }
            draw_snow_accum(r->snow_accum);

            SetShaderValue(r->lit, r->loc_view_pos, vp, SHADER_UNIFORM_VEC3);

            const Scene *sc = in->scene;
            BoundingBox scene_bb = scene_bounds(sc);

            {
                float on = in->cutaway_enabled ? 1.0f : 0.0f;
                float z  = Lerp(scene_bb.max.z, 0.0f, clampf(in->cutaway_position, 0.0f, 1.0f));
                SetShaderValue(r->lit, r->loc_cutaway_on, &on, SHADER_UNIFORM_FLOAT);
                SetShaderValue(r->lit, r->loc_cutaway_z, &z, SHADER_UNIFORM_FLOAT);
            }

            Vector3 explode_center = {
                (scene_bb.min.x + scene_bb.max.x) * 0.5f,
                (scene_bb.min.y + scene_bb.max.y) * 0.5f,
                (scene_bb.min.z + scene_bb.max.z) * 0.5f
            };

            for (int i = 0; i < sc->count; i++) {
                Vector3 offset = { 0, 0, 0 };
                if (in->explode_factor > 0.001f) {
                    BoundingBox pb = part_inst_bounds(&sc->parts[i]);
                    Vector3 pc = { (pb.min.x + pb.max.x) * 0.5f,
                                   (pb.min.y + pb.max.y) * 0.5f,
                                   (pb.min.z + pb.max.z) * 0.5f };
                    offset = Vector3Scale(Vector3Subtract(pc, explode_center), in->explode_factor * 1.4f);
                }

                bool tint = false;
                Color col = WHITE;
                if (in->overlay_mode == OVERLAY_HEAT && in->part_temp_c) {
                    tint = true;
                    col = heat_ramp_color(in->part_temp_c[i]);
                } else if (in->overlay_mode == OVERLAY_STRESS && in->part_stress) {
                    tint = true;
                    col = (in->part_stress[i] > 0.001f) ? stress_ramp_color(in->part_stress[i])
                                                         : (Color){ 95, 95, 100, 255 };
                }
                draw_part_offset(r, &sc->parts[i], 255, tint, col, offset);
            }

            /* Selection: box plus the mount points you can snap to. */
            for (int i = 0; i < sc->count; i++) {
                if (!sc->selected[i]) continue;
                DrawBoundingBox(part_inst_bounds(&sc->parts[i]), SELECT_COL);
                if (r->show_mounts) draw_mount_markers(&sc->parts[i], 0.28f, true);
            }

            for (int i = 0; i < in->flash_count && i < RENDER_MAX_FLASHES; i++)
                draw_combustion_flash(in->flashes[i].pos, in->flashes[i].strength, in->flashes[i].color);

            /* Part being dragged in from the library. */
            if (in->ghost) {
                draw_part(r, in->ghost, 130, false, WHITE);
                if (r->show_mounts) draw_mount_markers(in->ghost, 0.30f, true);
            }
            if (in->snap_valid && in->snap.found) {
                DrawSphere(in->snap.point, 0.55f, SNAP_COL);
                DrawSphereWires(in->snap.point, 0.95f, 8, 10, SNAP_COL);
            }

            update_draw_rain(r, in->weather.rain_intensity, in->dt_s);
            update_draw_snow(r, in->weather.snow_intensity, in->dt_s);
            r->shimmer_time += in->dt_s;
            draw_heat_shimmer(scene_bb, in->block_temp_c, r->shimmer_time);

            if (in->gizmo) gizmo_draw(in->gizmo, sc, cam, in->mode);
        EndMode3D();
    EndTextureMode();
}
