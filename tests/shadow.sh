#!/bin/bash
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# tests/shadow.sh : the ROM shadow against libosmocoding, in one command.
# (rom/SHA256SUMS.3606) before and after, builds dsp_tester, runs every test, writes the vectors
# to tests/vecteurs/ and the output to tests/vecteurs/dsp_tester.out.
# (number of failed tests; 100: ROM differs from the reference or build failed).
# ROM_DIR=~/.cache/dspcon/rom OSMOBB=<osmocom-bb firmware tree> QOSMO=<qosmo tree>
set -u
ICI=$(cd "$(dirname "$0")/.." && pwd)
ROM_DIR=${ROM_DIR:-$HOME/.cache/dspcon/rom}
verifier_rom() { (cd "$ROM_DIR" && sha256sum --quiet -c "$ICI/rom/SHA256SUMS.3606") || { echo "shadow : ROM differente de rom/SHA256SUMS.3606 ($1)"; exit 100; }; }
verifier_rom debut
make -s -C "$ICI" dsp_tester ${OSMOBB:+OSMOBB=$OSMOBB} ${QOSMO:+QOSMO=$QOSMO} || exit 100
mkdir -p "$ICI/tests/vecteurs"
DSP_TESTER_VECTEURS="$ICI/tests/vecteurs" "$ICI/dsp_tester" --rom-dir "$ROM_DIR" --all > "$ICI/tests/vecteurs/dsp_tester.out" 2>&1
rc=$?
verifier_rom fin
grep -E "^\[|^bilan" "$ICI/tests/vecteurs/dsp_tester.out" | cut -c1-140
exit $rc
