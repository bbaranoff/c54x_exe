/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
#ifndef MULTI_H
#define MULTI_H
/* Runs the jobs of a plan (one c54x_exe invocation per line) on several CPU cores, one process per
 * job. */
int multi_executer(const char *plan, int coeurs, const char *sortie, int delai);
#endif
