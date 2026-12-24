#include "scene/scene.h"

#include "raymath.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

void scene_init(Scene *s)
{
    memset(s, 0, sizeof(*s));
    snprintf(s->name, sizeof(s->name), "Untitled");
    s->active   = -1;
    s->next_uid = 1;
}

void scene_clear(Scene *s)
{
    scene_init(s);
}

int scene_part_count(const Scene *s) { return s->count; }

/* Gives a fresh part a name that is unique enough to tell apart in a list:
 * "Piston", "Piston 2", "Piston 3". */
static void unique_name(Scene *s, PartInstance *p, const char *base)
{
    int n = 1;
    for (int i = 0; i < s->count; i++)
        if (s->parts[i].def == p->def) n++;
    if (n <= 1) snprintf(p->name, sizeof(p->name), "%s", base);
    else        snprintf(p->name, sizeof(p->name), "%s %d", base, n);
}

int scene_add(Scene *s, int def_index, Vector3 pos)
{
    if (s->count >= SCENE_MAX_PARTS) return -1;
    const PartDef *d = part_def_at(def_index);
    if (!d) return -1;

    PartInstance *p = &s->parts[s->count];
    part_inst_init(p, def_index);
    p->pos = pos;
    p->uid = s->next_uid++;
    unique_name(s, p, d->name);

    s->selected[s->count] = false;
    s->dirty = true;
    return s->count++;
}

int scene_add_instance(Scene *s, const PartInstance *src)
{
    if (s->count >= SCENE_MAX_PARTS) return -1;
    s->parts[s->count] = *src;
    s->parts[s->count].uid = s->next_uid++;
    s->selected[s->count] = false;
    s->dirty = true;
    return s->count++;
}

void scene_remove(Scene *s, int index)
{
    if (index < 0 || index >= s->count) return;
    for (int i = index; i < s->count - 1; i++) {
        s->parts[i]    = s->parts[i + 1];
        s->selected[i] = s->selected[i + 1];
    }
    s->count--;
    s->selected[s->count] = false;
    if (s->active == index)     s->active = -1;
    else if (s->active > index) s->active--;
    s->dirty = true;
}

void scene_remove_selected(Scene *s)
{
    for (int i = s->count - 1; i >= 0; i--)
        if (s->selected[i]) scene_remove(s, i);
    s->active = -1;
}

void scene_duplicate_selected(Scene *s)
{
    int original = s->count;
    int last = -1;
    unsigned new_uid[SCENE_MAX_PARTS] = { 0 };   /* by original index */
    for (int i = 0; i < original; i++) {
        if (!s->selected[i]) continue;
        PartInstance copy = s->parts[i];
        /* Offset the copy so it is visible rather than hidden inside the original. */
        copy.pos.x += 4.0f;
        copy.pos.z += 4.0f;
        int idx = scene_add_instance(s, &copy);
        if (idx >= 0) { last = idx; new_uid[i] = s->parts[idx].uid; }
    }

    /* Joints between two copied parts now join the two copies. A joint to
     * something that was not copied is dropped: that mount already has the
     * original on it, and keeping it would drag the copy back inside. */
    for (int i = original; i < s->count; i++) {
        if (s->parts[i].link.parent_uid == 0) continue;
        int parent = scene_index_of_uid(s, s->parts[i].link.parent_uid);
        if (parent >= 0 && parent < original && new_uid[parent] != 0)
            s->parts[i].link.parent_uid = new_uid[parent];
        else
            memset(&s->parts[i].link, 0, sizeof(PartLink));
    }
    if (last >= 0) {
        for (int i = 0; i < original; i++) s->selected[i] = false;
        for (int i = original; i < s->count; i++) s->selected[i] = true;
        s->active = last;
    }
}

int scene_index_of_uid(const Scene *s, unsigned uid)
{
    for (int i = 0; i < s->count; i++)
        if (s->parts[i].uid == uid) return i;
    return -1;
}

/* ------------------------------------------------------------ selection */

void scene_select_none(Scene *s)
{
    memset(s->selected, 0, sizeof(s->selected));
    s->active = -1;
}

void scene_select_all(Scene *s)
{
    for (int i = 0; i < s->count; i++) s->selected[i] = true;
    s->active = (s->count > 0) ? s->count - 1 : -1;
}

void scene_select_only(Scene *s, int index)
{
    scene_select_none(s);
    if (index >= 0 && index < s->count) {
        s->selected[index] = true;
        s->active = index;
    }
}

void scene_select_toggle(Scene *s, int index)
{
    if (index < 0 || index >= s->count) return;
    s->selected[index] = !s->selected[index];
    if (s->selected[index]) {
        s->active = index;
    } else if (s->active == index) {
        s->active = -1;
        for (int i = 0; i < s->count; i++) if (s->selected[i]) s->active = i;
    }
}

bool scene_is_selected(const Scene *s, int index)
{
    return (index >= 0 && index < s->count) && s->selected[index];
}

int scene_selection_count(const Scene *s)
{
    int n = 0;
    for (int i = 0; i < s->count; i++) if (s->selected[i]) n++;
    return n;
}

PartInstance *scene_active_part(Scene *s)
{
    if (s->active < 0 || s->active >= s->count) return NULL;
    return &s->parts[s->active];
}

/* ------------------------------------------------------------- geometry */

static BoundingBox merge(BoundingBox a, BoundingBox b)
{
    BoundingBox r;
    r.min.x = fminf(a.min.x, b.min.x); r.min.y = fminf(a.min.y, b.min.y); r.min.z = fminf(a.min.z, b.min.z);
    r.max.x = fmaxf(a.max.x, b.max.x); r.max.y = fmaxf(a.max.y, b.max.y); r.max.z = fmaxf(a.max.z, b.max.z);
    return r;
}

BoundingBox scene_bounds(const Scene *s)
{
    if (s->count == 0) {
        /* Roughly a single-cylinder engine, so framing an empty workspace
         * still puts the camera somewhere sensible. */
        return (BoundingBox){ { -15.0f, 0.0f, -15.0f }, { 15.0f, 25.0f, 15.0f } };
    }
    BoundingBox bb = part_inst_bounds(&s->parts[0]);
    for (int i = 1; i < s->count; i++) bb = merge(bb, part_inst_bounds(&s->parts[i]));
    return bb;
}

BoundingBox scene_selection_bounds(const Scene *s)
{
    BoundingBox bb = { { 1e30f, 1e30f, 1e30f }, { -1e30f, -1e30f, -1e30f } };
    bool any = false;
    for (int i = 0; i < s->count; i++) {
        if (!s->selected[i]) continue;
        bb = any ? merge(bb, part_inst_bounds(&s->parts[i])) : part_inst_bounds(&s->parts[i]);
        any = true;
    }
    if (!any) return scene_bounds(s);
    return bb;
}

Vector3 scene_selection_centre(const Scene *s)
{
    Vector3 sum = { 0, 0, 0 };
    int n = 0;
    for (int i = 0; i < s->count; i++) {
        if (!s->selected[i]) continue;
        sum = Vector3Add(sum, s->parts[i].pos);
        n++;
    }
    if (n == 0) return (Vector3){ 0, 0, 0 };
    return Vector3Scale(sum, 1.0f / (float)n);
}

/* -------------------------------------------------------------- picking */

int scene_pick(const Scene *s, Ray ray)
{
    int   best = -1;
    float best_d = 1e30f;
    for (int i = 0; i < s->count; i++) {
        float d = part_inst_raycast(&s->parts[i], ray);
        if (d >= 0.0f && d < best_d) { best_d = d; best = i; }
    }
    return best;
}

/* ------------------------------------------------------------- snapping */

/* True when something is already bolted to that exact mount point. Joints
 * are one to one: a crank journal takes a single rod, not a stack of them. */
static bool mount_taken(const Scene *s, int part_index, int mount_def, int mount_copy,
                        int ignore_index)
{
    unsigned uid = s->parts[part_index].uid;
    for (int i = 0; i < s->count; i++) {
        if (i == ignore_index || i == part_index) continue;
        const PartLink *l = &s->parts[i].link;
        if (l->parent_uid != uid) continue;
        if (l->parent_mount_def == mount_def && l->parent_mount_copy == mount_copy) return true;
    }
    return false;
}

SnapResult scene_find_snap(const Scene *s, const PartInstance *moving,
                           int ignore_index, float radius)
{
    SnapResult r;
    memset(&r, 0, sizeof(r));
    r.target_part = -1;

    ResolvedMount mine[MAX_RESOLVED_MOUNTS];
    int mine_n = part_inst_mounts(moving, mine, MAX_RESOLVED_MOUNTS);
    if (mine_n == 0) return r;

    float best = radius;

    for (int pi = 0; pi < s->count; pi++) {
        if (pi == ignore_index) continue;
        ResolvedMount theirs[MAX_RESOLVED_MOUNTS];
        int tn = part_inst_mounts(&s->parts[pi], theirs, MAX_RESOLVED_MOUNTS);

        for (int a = 0; a < mine_n; a++) {
            for (int b = 0; b < tn; b++) {
                if (!mount_types_compatible(mine[a].type, mine[a].socket,
                                            theirs[b].type, theirs[b].socket)) continue;
                if (mount_taken(s, pi, theirs[b].def_index, theirs[b].copy, ignore_index)) continue;
                float d = Vector3Distance(mine[a].pos, theirs[b].pos);
                if (d >= best) continue;
                best = d;
                r.found       = true;
                r.target_part = pi;
                r.my_def      = mine[a].def_index;
                r.my_copy     = mine[a].copy;
                r.target_def  = theirs[b].def_index;
                r.target_copy = theirs[b].copy;
                r.offset      = Vector3Subtract(theirs[b].pos, mine[a].pos);
                r.point       = theirs[b].pos;
                r.type        = theirs[b].type;
                snprintf(r.target_name, sizeof(r.target_name), "%s", theirs[b].name);
                snprintf(r.my_name, sizeof(r.my_name), "%s", mine[a].name);
            }
        }
    }
    return r;
}

/* ------------------------------------------------------------ joints */

void scene_link(Scene *s, int child_index, const SnapResult *snap)
{
    if (child_index < 0 || child_index >= s->count) return;
    if (!snap->found || snap->target_part < 0 || snap->target_part >= s->count) return;
    if (snap->target_part == child_index) return;

    PartInstance *c = &s->parts[child_index];
    c->link.parent_uid        = s->parts[snap->target_part].uid;
    c->link.parent_mount_def  = snap->target_def;
    c->link.parent_mount_copy = snap->target_copy;
    c->link.my_mount_def      = snap->my_def;
    c->link.my_mount_copy     = snap->my_copy;
    s->dirty = true;
}

void scene_unlink(Scene *s, int child_index)
{
    if (child_index < 0 || child_index >= s->count) return;
    memset(&s->parts[child_index].link, 0, sizeof(PartLink));
    s->dirty = true;
}

void scene_resolve_links(Scene *s)
{
    /* One pass moves every child onto its parent. Parents that are children
     * themselves need another pass, so repeat until nothing shifts. The
     * depth of a real assembly is small, so this settles in two or three. */
    for (int pass = 0; pass < 8; pass++) {
        bool moved = false;

        for (int i = 0; i < s->count; i++) {
            PartInstance *c = &s->parts[i];
            if (c->link.parent_uid == 0) continue;

            int pi = scene_index_of_uid(s, c->link.parent_uid);
            if (pi < 0 || pi == i) { memset(&c->link, 0, sizeof(PartLink)); continue; }

            ResolvedMount pm, cm;
            if (!part_inst_find_mount(&s->parts[pi], c->link.parent_mount_def,
                                      c->link.parent_mount_copy, &pm)) continue;
            if (!part_inst_find_mount(c, c->link.my_mount_def, c->link.my_mount_copy, &cm)) continue;

            Vector3 delta = Vector3Subtract(pm.pos, cm.pos);
            if (Vector3Length(delta) > 1e-5f) {
                c->pos = Vector3Add(c->pos, delta);
                moved = true;
            }
        }
        if (!moved) break;
    }
}

const char *scene_link_text(const Scene *s, int index, char *buf, int buf_size)
{
    if (index < 0 || index >= s->count) return NULL;
    const PartInstance *c = &s->parts[index];
    if (c->link.parent_uid == 0) return NULL;

    int pi = scene_index_of_uid(s, c->link.parent_uid);
    if (pi < 0) return NULL;

    ResolvedMount pm;
    if (!part_inst_find_mount(&s->parts[pi], c->link.parent_mount_def,
                              c->link.parent_mount_copy, &pm)) return NULL;

    snprintf(buf, (size_t)buf_size, "%s  -  %s", s->parts[pi].name, pm.name);
    return buf;
}

bool scene_mount_is_free(const Scene *s, int part_index, int mount_def, int mount_copy)
{
    if (part_index < 0 || part_index >= s->count) return false;
    unsigned uid = s->parts[part_index].uid;

    for (int i = 0; i < s->count; i++) {
        if (i == part_index) continue;
        const PartLink *l = &s->parts[i].link;
        if (l->parent_uid == uid && l->parent_mount_def == mount_def && l->parent_mount_copy == mount_copy)
            return false;
    }

    const PartLink *own = &s->parts[part_index].link;
    if (own->parent_uid != 0 && own->my_mount_def == mount_def && own->my_mount_copy == mount_copy)
        return false;

    return true;
}

bool scene_intake_exposed_to_rain(const Scene *s)
{
    for (int i = 0; i < s->count; i++) {
        ResolvedMount ms[MAX_RESOLVED_MOUNTS];
        int n = part_inst_mounts(&s->parts[i], ms, MAX_RESOLVED_MOUNTS);
        for (int j = 0; j < n; j++) {
            if (ms[j].type != MOUNT_INTAKE_PORT) continue;
            if (!scene_mount_is_free(s, i, ms[j].def_index, ms[j].copy)) continue;
            /* Facing more up than sideways is enough to catch falling rain. */
            if (ms[j].dir.y > 0.45f) return true;
        }
    }
    return false;
}
