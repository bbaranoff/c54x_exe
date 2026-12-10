/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
#ifndef VERBOSITE_H
#define VERBOSITE_H
#include <stdio.h>

#define VERBOSITE_MAX 6

void verbosite_installer(int niveau);   /* call before any DSP call */
void verbosite_retirer(void);
void verbosite_bilan(FILE *out);        /* count of suppressed lines, per level */

#endif
