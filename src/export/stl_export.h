/* stl_export.h -- shells out to OpenSCAD to turn a scene into an STL.
 *
 * "3D export is delegated to OpenSCAD" means literally that: this writes
 * the .scad source (scad_gen.h) and then runs the real `openscad` binary
 * as a subprocess to do the actual meshing, the same way a person would
 * from a terminal. No mesh code of our own.
 */
#ifndef ENGINR_STL_EXPORT_H
#define ENGINR_STL_EXPORT_H

#include <stdbool.h>
#include <stddef.h>
#include "scene/scene.h"

typedef enum ExportResult {
    EXPORT_OK = 0,
    EXPORT_WRITE_FAILED,     /* could not even write the .scad file        */
    EXPORT_NO_OPENSCAD,      /* the openscad binary is not on this machine */
    EXPORT_OPENSCAD_FAILED   /* openscad ran but did not produce a model   */
} ExportResult;

/* Generates `scad_path` from `s`, then invokes OpenSCAD to render it to
 * `stl_path`. On anything but EXPORT_OK, `err_msg` (at least 256 bytes)
 * holds a message fit to show directly in the GUI -- never fails silently. */
ExportResult stl_export(const Scene *s, const char *scad_path, const char *stl_path,
                        char *err_msg, size_t err_size);

/* True if an `openscad` binary can actually be found (PATH, then the usual
 * install locations). Lets the GUI grey out Export STL up front instead of
 * only finding out after the user picks a save location. */
bool stl_export_available(void);

#endif
