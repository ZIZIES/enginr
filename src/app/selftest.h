/* selftest.h -- headless checks on the simulation core.
 *
 * Run with `enginr --selftest`. Nothing here touches the window, so it also
 * doubles as proof that the model layer really is UI independent. */
#ifndef ENGINR_SELFTEST_H
#define ENGINR_SELFTEST_H

/* Returns the number of failures. */
int selftest_run(void);

#endif
