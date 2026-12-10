/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
#ifndef PONT_H
#define PONT_H
#include <stdint.h>
#include <stdbool.h>
#include "calypso_c54x.h"

/* Allocates the C54xState with data[] page-aligned, then maps the shared segment OVER
 * data[0x0800..0x27FF] (protocol in calypso_dsp_pont.h). */
C54xState *pont_allouer_dsp(void);

/* Serves QEMU's ARM: one connection after another, runs one frame per TICK, answers DONE. */
extern double pont_dsp_mhz;   /* --dsp-mhz, budget of the [cycles] line */
int pont_serveur(C54xState *dsp, uint16_t *api_ram, const char *socket_path,
                 long insns, bool verbeux, const char *iq_mode, int amp);

#endif
