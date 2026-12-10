/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore).
 * Not affiliated with or endorsed by Osmocom.
 */
/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright (C) 2026 Bastien Baranoff */
/* Compares l1_rach_encode with libosmocoding on the 256 x 64 cases (RA x BSIC). */
#include <stdio.h>
#include <string.h>
#include <osmocom/coding/gsm0503_coding.h>
#include "l1-rom.h"

int main(void)
{
	int ra, bsic, bad = 0;

	for (ra = 0; ra < 256; ra++) {
		for (bsic = 0; bsic < 64; bsic++) {
			uint8_t mine[36], ref[36];

			l1_rach_encode(mine, ra, bsic);
			gsm0503_rach_ext_encode(ref, ra, bsic, false);
			if (memcmp(mine, ref, 36)) {
				if (!bad)
					printf("first mismatch: ra=0x%02x bsic=%d\n", ra, bsic);
				bad++;
			}
		}
	}
	printf("%d cases, %d mismatches\n", 256 * 64, bad);
	return bad != 0;
}
