/* viewcam.h -- the viewport camera.
 *
 * One camera object serves both view modes so that toggling between them
 * keeps you looking at the same place:
 *   VIEW_3D : perspective orbit camera (Tinkercad style)
 *   VIEW_2D : orthographic, locked looking straight down -Y
 */
#ifndef ENGINR_VIEWCAM_H
#define ENGINR_VIEWCAM_H

#include "raylib.h"
#include "enginr.h"

typedef enum ViewMode {
    VIEW_3D = 0,
    VIEW_2D = 1
} ViewMode;

typedef struct ViewCam {
    Vector3 target;        /* orbit pivot, world units                     */
    float   distance;      /* eye distance for the perspective camera      */
    float   yaw;           /* radians, around +Y                           */
    float   pitch;         /* radians, clamped away from the poles         */
    float   fovy;          /* perspective vertical FOV, degrees            */
    float   ortho_height;  /* visible world height in 2D mode              */
    bool    dragging;      /* a camera drag gesture is in progress         */
    int     drag_kind;     /* 0 none, 1 orbit, 2 pan                       */
} ViewCam;

void     viewcam_init(ViewCam *vc);
void     viewcam_reset(ViewCam *vc);

/* Feeds mouse input. `hovered` should be false when ImGui owns the mouse.
 * `vp` is the viewport rectangle in window pixels (used for pan scaling). */
void     viewcam_update(ViewCam *vc, ViewMode mode, bool hovered, Rectangle vp);

/* Builds the raylib camera for the current mode. */
Camera3D viewcam_camera(const ViewCam *vc, ViewMode mode);

/* Keeps the apparent scale consistent when the user flips 2D <-> 3D. */
void     viewcam_sync_zoom(ViewCam *vc, ViewMode from, ViewMode to);

/* Frames a bounding box (used by View > Frame All). */
void     viewcam_frame(ViewCam *vc, BoundingBox box);

#endif
