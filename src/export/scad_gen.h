/* scad_gen.h -- Scene -> OpenSCAD source.
 *
 * "Do not write a geometry kernel" means booleans, meshing and manifold
 * solids are OpenSCAD's job, not ours. This walks the exact same resolved
 * primitives the renderer already draws (part_inst_prims()) and turns each
 * one into a plain OpenSCAD primitive under a multmatrix() built from that
 * primitive's own world transform, all unioned together -- a generic
 * per-primitive-kind mapping, not a switch over which part it came from,
 * so a new catalogue row needs no exporter changes.
 */
#ifndef ENGINR_SCAD_GEN_H
#define ENGINR_SCAD_GEN_H

#include <stdbool.h>
#include "scene/scene.h"

/* Writes OpenSCAD source describing every part in `s`, in real millimetres
 * (undoing the viewport's internal MM_TO_WORLD scale), to `out_path`. */
bool scad_generate(const Scene *s, const char *out_path);

#endif
