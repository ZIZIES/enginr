#include "scene/viewcam.h"

#include <math.h>

#define PITCH_LIMIT  1.5533430f      /* 89 degrees, keeps `up` well defined */
#define MIN_DIST     2.0f
#define MAX_DIST     4000.0f
#define MIN_ORTHO    2.0f
#define MAX_ORTHO    4000.0f

void viewcam_init(ViewCam *vc)
{
    vc->fovy = 45.0f;
    viewcam_reset(vc);
}

void viewcam_reset(ViewCam *vc)
{
    vc->target       = (Vector3){ 0.0f, 6.0f, 0.0f };
    vc->distance     = 60.0f;
    vc->yaw          = -0.75f;
    vc->pitch        = 0.42f;
    vc->ortho_height = 50.0f;
    vc->dragging     = false;
    vc->drag_kind    = 0;
    if (vc->fovy <= 0.0f) vc->fovy = 45.0f;
}

/* Unit vector pointing from the target towards the eye. */
static Vector3 orbit_offset(const ViewCam *vc)
{
    float cp = cosf(vc->pitch), sp = sinf(vc->pitch);
    return (Vector3){ cosf(vc->yaw) * cp, sp, sinf(vc->yaw) * cp };
}

Camera3D viewcam_camera(const ViewCam *vc, ViewMode mode)
{
    Camera3D cam = { 0 };
    cam.target = vc->target;

    if (mode == VIEW_2D) {
        /* Straight down. `up` has to be horizontal or the view matrix is
         * degenerate, so we point it along -Z: north ends up at the top. */
        cam.position   = (Vector3){ vc->target.x, vc->target.y + 500.0f, vc->target.z };
        cam.up         = (Vector3){ 0.0f, 0.0f, -1.0f };
        cam.fovy       = vc->ortho_height;
        cam.projection = CAMERA_ORTHOGRAPHIC;
    } else {
        Vector3 o = orbit_offset(vc);
        cam.position   = (Vector3){ vc->target.x + o.x * vc->distance,
                                    vc->target.y + o.y * vc->distance,
                                    vc->target.z + o.z * vc->distance };
        cam.up         = (Vector3){ 0.0f, 1.0f, 0.0f };
        cam.fovy       = vc->fovy;
        cam.projection = CAMERA_PERSPECTIVE;
    }
    return cam;
}

void viewcam_sync_zoom(ViewCam *vc, ViewMode from, ViewMode to)
{
    if (from == to) return;
    /* Height of the perspective frustum at the pivot distance. Matching it
     * to the ortho height means the model does not jump size on toggle. */
    float half = tanf(vc->fovy * 0.5f * DEG2RADF);
    if (to == VIEW_2D) {
        vc->ortho_height = clampf(2.0f * vc->distance * half, MIN_ORTHO, MAX_ORTHO);
    } else {
        vc->distance = clampf(vc->ortho_height / (2.0f * half), MIN_DIST, MAX_DIST);
    }
}

/* Pans the pivot in the plane facing the camera. */
static void pan(ViewCam *vc, ViewMode mode, Vector2 delta, Rectangle vp)
{
    float vph = (vp.height > 1.0f) ? vp.height : 1.0f;

    if (mode == VIEW_2D) {
        /* One pixel is ortho_height/viewport_height world units. */
        float k = vc->ortho_height / vph;
        vc->target.x -= delta.x * k;
        vc->target.z -= delta.y * k;
        return;
    }

    /* World height covered by the viewport at the pivot distance. */
    float world_per_px = (2.0f * vc->distance * tanf(vc->fovy * 0.5f * DEG2RADF)) / vph;

    Vector3 fwd = orbit_offset(vc);                       /* target -> eye */
    /* right = normalize(cross(up, fwd)) with up = +Y */
    Vector3 right = { -fwd.z, 0.0f, fwd.x };
    float rl = sqrtf(right.x * right.x + right.z * right.z);
    if (rl < 1e-5f) { right = (Vector3){ 1.0f, 0.0f, 0.0f }; rl = 1.0f; }
    right.x /= rl; right.z /= rl;
    /* up = cross(fwd, right) */
    Vector3 up = { fwd.y * right.z - fwd.z * right.y,
                   fwd.z * right.x - fwd.x * right.z,
                   fwd.x * right.y - fwd.y * right.x };

    float dx = -delta.x * world_per_px;
    float dy =  delta.y * world_per_px;
    vc->target.x += right.x * dx + up.x * dy;
    vc->target.y += right.y * dx + up.y * dy;
    vc->target.z += right.z * dx + up.z * dy;
}

void viewcam_update(ViewCam *vc, ViewMode mode, bool hovered, Rectangle vp)
{
    Vector2 delta = GetMouseDelta();
    bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    bool alt   = IsKeyDown(KEY_LEFT_ALT)   || IsKeyDown(KEY_RIGHT_ALT);

    /* Start a gesture only when the pointer is actually over the viewport,
     * but let an in-flight drag continue anywhere. */
    if (!vc->dragging && hovered) {
        bool mid   = IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE);
        bool right = IsMouseButtonPressed(MOUSE_BUTTON_RIGHT);
        bool altlmb = alt && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        if (mid || right || altlmb) {
            vc->dragging  = true;
            /* 2D is locked overhead, so every drag is a pan there. */
            vc->drag_kind = (mode == VIEW_2D || shift) ? 2 : 1;
        }
    }

    if (vc->dragging) {
        bool held = IsMouseButtonDown(MOUSE_BUTTON_MIDDLE) ||
                    IsMouseButtonDown(MOUSE_BUTTON_RIGHT)  ||
                    (IsMouseButtonDown(MOUSE_BUTTON_LEFT));
        if (!held) {
            vc->dragging  = false;
            vc->drag_kind = 0;
        } else if (vc->drag_kind == 1) {
            vc->yaw   += delta.x * 0.008f;
            vc->pitch += delta.y * 0.008f;
            vc->pitch  = clampf(vc->pitch, -PITCH_LIMIT, PITCH_LIMIT);
        } else if (vc->drag_kind == 2) {
            pan(vc, mode, delta, vp);
        }
    }

    if (hovered) {
        float wheel = GetMouseWheelMove();
        if (wheel != 0.0f) {
            /* Multiplicative zoom: every notch is a fixed percentage, so it
             * feels the same whether you are 5 cm or 5 m away. */
            float factor = powf(0.88f, wheel);
            if (mode == VIEW_2D) vc->ortho_height = clampf(vc->ortho_height * factor, MIN_ORTHO, MAX_ORTHO);
            else                 vc->distance     = clampf(vc->distance * factor, MIN_DIST, MAX_DIST);
        }
    }
}

void viewcam_frame(ViewCam *vc, BoundingBox box)
{
    Vector3 c = { (box.min.x + box.max.x) * 0.5f,
                  (box.min.y + box.max.y) * 0.5f,
                  (box.min.z + box.max.z) * 0.5f };
    float ex = box.max.x - box.min.x;
    float ey = box.max.y - box.min.y;
    float ez = box.max.z - box.min.z;
    float radius = 0.5f * sqrtf(ex * ex + ey * ey + ez * ez);
    if (radius < 1.0f) radius = 1.0f;

    vc->target       = c;
    vc->distance     = clampf(radius / tanf(vc->fovy * 0.5f * DEG2RADF) * 1.25f, MIN_DIST, MAX_DIST);
    vc->ortho_height = clampf(radius * 2.6f, MIN_ORTHO, MAX_ORTHO);
}
