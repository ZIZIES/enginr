#include "app/undo.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

void undo_init(UndoStack *u)
{
    memset(u, 0, sizeof(*u));
    u->cap = UNDO_DEPTH;
    u->states = (Scene *)calloc((size_t)u->cap, sizeof(Scene));
    u->count = 0;
    u->cursor = -1;
}

void undo_free(UndoStack *u)
{
    free(u->states);
    u->states = NULL;
    u->cap = u->count = 0;
    u->cursor = -1;
}

void undo_reset(UndoStack *u, const Scene *s)
{
    if (!u->states) return;
    u->count = 1;
    u->cursor = 0;
    u->states[0] = *s;
    snprintf(u->labels[0], sizeof(u->labels[0]), "Initial state");
}

void undo_commit(UndoStack *u, const Scene *s, const char *label)
{
    if (!u->states) return;
    if (u->cursor < 0) { undo_reset(u, s); return; }

    /* Anything that was redoable is now unreachable. */
    u->count = u->cursor + 1;

    if (u->count == u->cap) {
        /* Drop the oldest state to make room. */
        memmove(&u->states[0], &u->states[1], sizeof(Scene) * (size_t)(u->cap - 1));
        memmove(&u->labels[0], &u->labels[1], sizeof(u->labels[0]) * (size_t)(u->cap - 1));
        u->count--;
        u->cursor--;
    }

    u->states[u->count] = *s;
    snprintf(u->labels[u->count], sizeof(u->labels[0]), "%s", label ? label : "Edit");
    u->cursor = u->count;
    u->count++;
}

bool undo_can_undo(const UndoStack *u) { return u->cursor > 0; }
bool undo_can_redo(const UndoStack *u) { return u->cursor >= 0 && u->cursor < u->count - 1; }

const char *undo_undo_label(const UndoStack *u)
{
    return undo_can_undo(u) ? u->labels[u->cursor] : "";
}

const char *undo_redo_label(const UndoStack *u)
{
    return undo_can_redo(u) ? u->labels[u->cursor + 1] : "";
}

bool undo_undo(UndoStack *u, Scene *s)
{
    if (!undo_can_undo(u)) return false;
    u->cursor--;
    *s = u->states[u->cursor];
    return true;
}

bool undo_redo(UndoStack *u, Scene *s)
{
    if (!undo_can_redo(u)) return false;
    u->cursor++;
    *s = u->states[u->cursor];
    return true;
}
