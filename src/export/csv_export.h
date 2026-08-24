/* csv_export.h -- crank-angle data, for plotting outside the app.
 *
 * One row per crank degree over a full 720 degree cycle: the solved
 * cylinder pressure and temperature, then per cylinder the piston's
 * position/velocity/acceleration, the connecting rod's axial force and the
 * torque it delivers to the crank, and how close the rod is to its
 * material yield -- everything the sim already computes each frame,
 * just written out densely instead of read off a live readout.
 */
#ifndef ENGINR_CSV_EXPORT_H
#define ENGINR_CSV_EXPORT_H

#include <stdbool.h>

struct AppState;

/* False if there is nothing solved to export yet (no complete cylinder --
 * see AppState.combustion_ready) or the file could not be written. */
bool csv_export_cycle(const struct AppState *app, const char *path);

#endif
