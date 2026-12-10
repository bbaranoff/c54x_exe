#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Copyright (C) 2026 Bastien Baranoff
# Cycles per frame of the whole dsp_tester suite, counted by the core per SPRU172C
# (tests/cycles/c54x_cycles.bin), against the budget of a frame at 78 and 104 MHz (the Calypso DSP
# clock is not confirmed). Writes tests/vecteurs/cycles.csv and tests/vecteurs/cycles-bilan.txt.
# Same environment as tests/shadow.sh (ROM_DIR, OSMOBB, QOSMO, PKG_CONFIG_PATH).
ICI=$(cd "$(dirname "$0")/.." && pwd)
ROM_DIR=${ROM_DIR:-$HOME/.cache/dspcon/rom}
OUT=$ICI/tests/vecteurs
verifier_rom() { (cd "$ROM_DIR" && sha256sum --quiet -c "$ICI/rom/SHA256SUMS.3606") || { echo "cycles : ROM differente ($1)"; exit 100; }; }
verifier_rom debut
make -s -C "$ICI" dsp_tester ${OSMOBB:+OSMOBB=$OSMOBB} ${QOSMO:+QOSMO=$QOSMO} || exit 100
mkdir -p "$OUT"
"$ICI/dsp_tester" --rom-dir "$ROM_DIR" --cycles "$ICI/tests/cycles/c54x_cycles.bin" "$OUT/cycles.csv" --all > /dev/null
python3 "$ICI/tests/cycles/bilan.py" "$OUT/cycles.csv" 78 104 | tee "$OUT/cycles-bilan.txt"
verifier_rom fin
