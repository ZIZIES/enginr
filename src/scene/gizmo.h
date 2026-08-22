/* gizmo.h -- the move / rotate handles on the selection.
 *
 * Drag an arrow to slide the selection along that axis, drag a ring to spin
 * it about that axis. Everything is done against the mouse ray, so it works
 * the same in the perspective and orthographic views. */
#ifndef ENGINR_GIZMO_H
#define ENGINR_GIZMO_H

#include "raylib.h"
#include "scene/scene.h"
#include "scene/viewcam.h"

typedef enum GizmoMode {
    GIZMO_TRANSLATE = 0,
    GIZMO_ROTATE
} GizmoMode;

typedef struct Gizmo {
    GizmoMode mode;
    int   hover_axis;    /* -1 none, 0 X, 1 Y, 2 Z */
    int   drag_axis;
    bool  dragging;
    float last_t;        /* axis parameter or angle at the previous frame */
    Vector3 origin;      /* where the handles sit while dragging          */
    bool  changed_this_drag;
} Gizmo;

void gizmo_init(Gizmo *g);

/* Feeds the mouse. Returns true when the gizmo owns the pointer, so the
 * caller should not treat the click as a selection. `committed` is set on
 * the frame a drag finishes, which is when undo should record. */
bool gizmo_update(Gizmo *g, Scene *s, Camera3D cam, Rectangle viewport,
                  Vector2 mouse, bool pointer_available, bool *committed);

void gizmo_draw(const Gizmo *g, const Scene *s, Camera3D cam, ViewMode mode);

/* Scale that keeps the handles the same size on screen at any zoom. */
float gizmo_scale(const Camera3D *cam, Vector3 origin, ViewMode mode);

#endif
