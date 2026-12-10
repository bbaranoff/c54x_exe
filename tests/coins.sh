#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Copyright (C) 2026 Bastien Baranoff
# Corner cases of the C54x CPU, one per page of SPRU131G (tests/coins/coins_c54x.txt), replayed by
# tools/isa_test.c on the core, without ROM. Exit status: 0 if all pass, 1 if one fails, 2 on a build
# error. QOSMO: qosmo tree (default ../qosmo).
ICI=$(cd "$(dirname "$0")/.." && pwd)
make -s -C "$ICI" isa_test ${QOSMO:+QOSMO=$QOSMO} || exit 2
"$ICI/isa_test" "$ICI/tests/coins/coins_c54x.txt" -v 2>/dev/null
