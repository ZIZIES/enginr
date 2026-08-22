/* undo.h -- whole-scene snapshots.
 *
 * A scene is a fixed-size block of plain data, so the simplest correct undo
 * is to keep copies of it. At a few tens of kilobytes each that is cheap,
 * and it means no edit can ever forget to register itself properly. */
#ifndef ENGINR_UNDO_H
#define ENGINR_UNDO_H

#include "scene/scene.h"

#define UNDO_DEPTH 64

typedef struct UndoStack {
    Scene *states;
    char   labels[UNDO_DEPTH][40];
    int    cap;
    int    count;
    int    cursor;      /* index of the state currently on screen */
} UndoStack;

void undo_init(UndoStack *u);
void undo_free(UndoStack *u);

/* Throws the history away and starts again from `s`. */
void undo_reset(UndoStack *u, const Scene *s);

/* Records `s` as the new current state. Call it after a change lands. */
void undo_commit(UndoStack *u, const Scene *s, const char *label);

bool undo_can_undo(const UndoStack *u);
bool undo_can_redo(const UndoStack *u);
const char *undo_undo_label(const UndoStack *u);
const char *undo_redo_label(const UndoStack *u);

bool undo_undo(UndoStack *u, Scene *s);
bool undo_redo(UndoStack *u, Scene *s);

#endif
