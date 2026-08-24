/* validity.h -- a live check of whether this is a real, working engine.
 *
 * Everything here reads numbers the rest of the simulation has already
 * worked out honestly -- rod ratio, deck clearance, piston acceleration --
 * and turns them into the kind of sanity checks an actual engine builder
 * would run down a checklist before ever turning the key: does the piston
 * clear the head, is there anything to feed it fuel, is there anything to
 * light it, is it about to tear itself apart. No new physics lives here,
 * just judgment calls about numbers computed elsewhere.
 */
#ifndef ENGINR_VALIDITY_H
#define ENGINR_VALIDITY_H

#include "scene/scene.h"
#include "sim/engine.h"

typedef enum ValiditySeverity {
    VALID_OK = 0,
    VALID_WARN,
    VALID_ERROR
} ValiditySeverity;

typedef struct ValidityIssue {
    ValiditySeverity severity;
    char message[200];
} ValidityIssue;

#define VALIDITY_MAX_ISSUES 16

typedef struct ValidityReport {
    ValidityIssue issues[VALIDITY_MAX_ISSUES];
    int count;
    ValiditySeverity worst;   /* the single traffic-light colour to show */
} ValidityReport;

/* `rpm` and `ignition` (an IgnitionMode, passed as int to avoid a
 * dependency on sim/cycle.h here) decide which checks even apply: a diesel
 * needs no spark plug, and peak acceleration only means something at a
 * real operating speed. */
void validity_check(const Scene *s, const EngineModel *m, double rpm, int ignition_mode,
                    ValidityReport *out);

#endif
