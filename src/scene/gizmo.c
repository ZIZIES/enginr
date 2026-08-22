#include "scene/gizmo.h"

#include "raymath.h"
#include "rlgl.h"
#include <math.h>
#include <string.h>

static const Vector3 AXES[3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
static const Color   AXIS_COLORS[3] = {
    { 232,  86,  92, 255 },   /* X red   */
    { 128, 220, 120, 255 },   /* Y green */
    {  92, 156, 250, 255 }    /* Z blue  */
};
static const Color HILITE = { 255, 214, 100, 255 };

void gizmo_init(Gizmo *g)
{
    memset(g, 0, sizeof(*g));
    g->mode = GIZMO_TRANSLATE;
    g->hover_axis = -1;
    g->drag_axis = -1;
}

float gizmo_scale(const Camera3D *cam, Vector3 origin, ViewMode mode)
{
    if (mode == VIEW_2D) return cam->fovy * 0.10f;      /* fovy is the ortho height */
    float d = Vector3Distance(cam->position, origin);
    return d * 0.13f;
}

/* Closest approach between the mouse ray and an infinite axis line.
 * Returns the parameter along the axis, and the gap between the lines. */
static bool ray_axis_closest(Ray ray, Vector3 origin, Vector3 axis,
                             float *out_t, float *out_gap)
{
    Vector3 d = Vector3Normalize(ray.direction);
    Vector3 a = Vector3Normalize(axis);
    Vector3 w0 = Vector3Subtract(ray.position, origin);

    float b = Vector3DotProduct(d, a);
    float denom = 1.0f - b * b;
    if (fabsf(denom) < 1e-5f) return false;      /* looking straight down it */

    float dw = Vector3DotProduct(d, w0);
    float aw = Vector3DotProduct(a, w0);

    float s = (b * aw - dw) / denom;             /* along the ray  */
    float t = (aw - b * dw) / denom;             /* along the axis */
    if (s < 0.0f) return false;                  /* behind the camera */

    Vector3 p = Vector3Add(ray.position, Vector3Scale(d, s));
    Vector3 q = Vector3Add(origin, Vector3Scale(a, t));
    *out_t = t;
    *out_gap = Vector3Distance(p, q);
    return true;
}

/* Where the mouse ray crosses the plane through `origin` with normal `n`. */
static bool ray_plane(Ray ray, Vector3 origin, Vector3 n, Vector3 *out)
{
    Vector3 d = Vector3Normalize(ray.direction);
    float denom = Vector3DotProduct(d, n);
    if (fabsf(denom) < 1e-5f) return false;
    float t = Vector3DotProduct(Vector3Subtract(origin, ray.position), n) / denom;
    if (t < 0.0f) return false;
    *out = Vector3Add(ray.position, Vector3Scale(d, t));
    return true;
}

/* Angle of a point around `axis`, measured in the plane through origin. */
static float angle_about(Vector3 point, Vector3 origin, int axis)
{
    Vector3 v = Vector3Subtract(point, origin);
    switch (axis) {
        case 0:  return atan2f(v.z, v.y);
        case 1:  return atan2f(v.x, v.z);
        default: return atan2f(v.y, v.x);
    }
}

static void move_selection(Scene *s, Vector3 delta)
{
    for (int i = 0; i < s->count; i++)
        if (s->selected[i]) s->parts[i].pos = Vector3Add(s->parts[i].pos, delta);
    s->dirty = true;
}

static void rotate_selection(Scene *s, Vector3 pivot, int axis, float degrees)
{
    Matrix rot = MatrixRotate(AXES[axis], degrees * DEG2RADF);
    for (int i = 0; i < s->count; i++) {
        if (!s->selected[i]) continue;
        PartInstance *p = &s->parts[i];
        /* Swing the part around the pivot ... */
        Vector3 rel = Vector3Subtract(p->pos, pivot);
        p->pos = Vector3Add(pivot, Vector3Transform(rel, rot));
        /* ... and spin it about its own centre by the same amount. */
        if (axis == 0)      p->rot.x += degrees;
        else if (axis == 1) p->rot.y += degrees;
        else                p->rot.z += degrees;
    }
    s->dirty = true;
}

bool gizmo_update(Gizmo *g, Scene *s, Camera3D cam, Rectangle viewport,
                  Vector2 mouse, bool pointer_available, bool *committed)
{
    if (committed) *committed = false;
    g->hover_axis = -1;

    if (scene_selection_count(s) == 0) {
        g->dragging = false;
        g->drag_axis = -1;
        return false;
    }

    Vector3 origin = g->dragging ? g->origin : scene_selection_centre(s);
    Vector2 local = { mouse.x - viewport.x, mouse.y - viewport.y };
    Ray ray = GetScreenToWorldRayEx(local, cam, (int)viewport.width, (int)viewport.height);

    ViewMode mode = (cam.projection == CAMERA_ORTHOGRAPHIC) ? VIEW_2D : VIEW_3D;
    float gs = gizmo_scale(&cam, origin, mode);
    float pick_gap = gs * 0.14f;

    /* ---- release ---------------------------------------------------- */
    if (g->dragging && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        g->dragging = false;
        int was = g->drag_axis;
        g->drag_axis = -1;
        if (committed && g->changed_this_drag) *committed = true;
        g->changed_this_drag = false;
        return was >= 0;
    }

    /* ---- dragging --------------------------------------------------- */
    if (g->dragging && g->drag_axis >= 0) {
        if (g->mode == GIZMO_TRANSLATE) {
            float t, gap;
            if (ray_axis_closest(ray, g->origin, AXES[g->drag_axis], &t, &gap)) {
                float delta = t - g->last_t;
                if (fabsf(delta) > 1e-6f) {
                    move_selection(s, Vector3Scale(AXES[g->drag_axis], delta));
                    g->changed_this_drag = true;
                }
                g->last_t = t;
            }
        } else {
            Vector3 hit;
            if (ray_plane(ray, g->origin, AXES[g->drag_axis], &hit)) {
                float ang = angle_about(hit, g->origin, g->drag_axis);
                float delta = ang - g->last_t;
                /* keep the shortest way round */
                while (delta >  ENGINR_PI) delta -= 2.0f * (float)ENGINR_PI;
                while (delta < -ENGINR_PI) delta += 2.0f * (float)ENGINR_PI;
                if (fabsf(delta) > 1e-5f) {
                    rotate_selection(s, g->origin, g->drag_axis, delta * RAD2DEGF);
                    g->changed_this_drag = true;
                }
                g->last_t = ang;
            }
        }
        return true;
    }

    if (!pointer_available) return false;

    /* ---- hover ------------------------------------------------------ */
    float best_gap = pick_gap;
    int   best = -1;
    float best_t = 0.0f;

    for (int a = 0; a < 3; a++) {
        if (g->mode == GIZMO_TRANSLATE) {
            float t, gap;
            if (!ray_axis_closest(ray, origin, AXES[a], &t, &gap)) continue;
            if (t < 0.0f || t > gs) continue;              /* only on the arrow */
            if (gap < best_gap) { best_gap = gap; best = a; best_t = t; }
        } else {
            Vector3 hit;
            if (!ray_plane(ray, origin, AXES[a], &hit)) continue;
            float radius = Vector3Distance(hit, origin);
            float gap = fabsf(radius - gs);
            if (gap < best_gap) { best_gap = gap; best = a; best_t = angle_about(hit, origin, a); }
        }
    }

    g->hover_axis = best;
    if (best < 0) return false;

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        g->dragging = true;
        g->drag_axis = best;
        g->origin = origin;
        g->last_t = best_t;
        g->changed_this_drag = false;
    }
    return true;
}

/* --------------------------------------------------------------- drawing */

static void draw_ring(Vector3 c, int axis, float radius, Color col)
{
    const int steps = 64;
    Vector3 prev = { 0 };
    for (int i = 0; i <= steps; i++) {
        float a = 2.0f * (float)ENGINR_PI * (float)i / (float)steps;
        float u = cosf(a) * radius, v = sinf(a) * radius;
        Vector3 p;
        if (axis == 0)      p = (Vector3){ c.x, c.y + u, c.z + v };
        else if (axis == 1) p = (Vector3){ c.x + v, c.y, c.z + u };
        else                p = (Vector3){ c.x + u, c.y + v, c.z };
        if (i > 0) DrawLine3D(prev, p, col);
        prev = p;
    }
}

void gizmo_draw(const Gizmo *g, const Scene *s, Camera3D cam, ViewMode mode)
{
    if (scene_selection_count(s) == 0) return;

    Vector3 o = g->dragging ? g->origin : scene_selection_centre(s);
    float gs = gizmo_scale(&cam, o, mode);
    int active = g->dragging ? g->drag_axis : g->hover_axis;

    /* rlgl batches geometry, so the depth toggle only takes effect on what
     * is flushed after it. Flush first, draw, then flush again while the
     * test is still off, or the handles hide inside the part. */
    rlDrawRenderBatchActive();
    rlDisableDepthTest();
    if (g->mode == GIZMO_TRANSLATE) {
        for (int a = 0; a < 3; a++) {
            Color col = (a == active) ? HILITE : AXIS_COLORS[a];
            Vector3 tip = Vector3Add(o, Vector3Scale(AXES[a], gs));
            DrawLine3D(o, tip, col);
            DrawCylinderEx(tip, Vector3Add(o, Vector3Scale(AXES[a], gs * 1.22f)),
                           gs * 0.055f, 0.0f, 10, col);
        }
        DrawCube(o, gs * 0.09f, gs * 0.09f, gs * 0.09f, (Color){ 230, 230, 235, 255 });
    } else {
        for (int a = 0; a < 3; a++)
            draw_ring(o, a, gs, (a == active) ? HILITE : AXIS_COLORS[a]);
    }
    rlDrawRenderBatchActive();
    rlEnableDepthTest();
}
