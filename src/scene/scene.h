/* scene.h -- the workspace: every part the user has placed.
 *
 * Deliberately plain data with a fixed capacity: the simulation can be
 * handed one without a window in sight, and undo can snapshot it with a
 * single copy. */
#ifndef ENGINR_SCENE_H
#define ENGINR_SCENE_H

#include "raylib.h"
#include "enginr.h"
#include "parts/part_inst.h"

#define SCENE_MAX_PARTS 256

typedef struct Scene {
    char name[128];
    char path[512];                    /* where it was last saved, "" if never */

    PartInstance parts[SCENE_MAX_PARTS];
    bool         selected[SCENE_MAX_PARTS];
    int          count;
    int          active;               /* primary selection, -1 for none */
    unsigned     next_uid;
    bool         dirty;
} Scene;

void scene_init(Scene *s);
void scene_clear(Scene *s);

int  scene_part_count(const Scene *s);
int  scene_add(Scene *s, int def_index, Vector3 pos);   /* returns index or -1 */
int  scene_add_instance(Scene *s, const PartInstance *src);
void scene_remove(Scene *s, int index);
void scene_remove_selected(Scene *s);
void scene_duplicate_selected(Scene *s);
int  scene_index_of_uid(const Scene *s, unsigned uid);

/* Selection ---------------------------------------------------------- */
void scene_select_none(Scene *s);
void scene_select_all(Scene *s);
void scene_select_only(Scene *s, int index);
void scene_select_toggle(Scene *s, int index);
bool scene_is_selected(const Scene *s, int index);
int  scene_selection_count(const Scene *s);
PartInstance *scene_active_part(Scene *s);

/* Geometry ----------------------------------------------------------- */
BoundingBox scene_bounds(const Scene *s);
BoundingBox scene_selection_bounds(const Scene *s);
Vector3     scene_selection_centre(const Scene *s);

/* Picking ------------------------------------------------------------ */
int  scene_pick(const Scene *s, Ray ray);

/* Snapping ----------------------------------------------------------- */
typedef struct SnapResult {
    bool    found;
    int     target_part;       /* scene index of the part snapped to */
    int     my_def, my_copy;         /* which mount of the moving part */
    int     target_def, target_copy; /* which mount of the target part */
    Vector3 offset;            /* add this to the moving part's position */
    Vector3 point;             /* world position of the target mount     */
    MountType type;
    char    target_name[56];
    char    my_name[56];
} SnapResult;

/* Looks for the closest compatible mount pair between `moving` (which does
 * not have to be in the scene yet) and everything already placed. */
SnapResult scene_find_snap(const Scene *s, const PartInstance *moving,
                           int ignore_index, float radius);

/* Records / clears the joint a snap produced. */
void scene_link(Scene *s, int child_index, const SnapResult *snap);
void scene_unlink(Scene *s, int child_index);

/* Drags every connected part back onto its parent's mount point. Cheap when
 * nothing has moved, so it is safe to call every frame. */
void scene_resolve_links(Scene *s);

/* Human readable description of what `index` is attached to, or NULL. */
const char *scene_link_text(const Scene *s, int index, char *buf, int buf_size);

#endif
