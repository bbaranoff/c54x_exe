#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# tests/vocodeur.sh - the free ROM's full-rate codec (rom-libre/vocodeur.s), in one command.
# Builds the free ROM in a temporary directory, then:
#   vocodeur_test dec, enc : fr_dec / fr_enc called alone in the emulated core, 5000 frames each
#                            (fixed seed) == libgsm gsm_decode / gsm_encode, bit for bit;
#   dsp_tester tx-l1phy, rx-l1phy : the l1phy speech path end to end - microphone on the voice
#                            port (IT 20) coded by the ROM and sent on air == gsm_encode; frames
#                            received on air decoded by the ROM out of DXR == gsm_decode.
# Vectors and outputs in tests/vocodeur/. Exit status: 0 when everything passes.
#   OSMOBB=<osmocom-bb firmware tree> QOSMO=<qosmo tree> tests/vocodeur.sh
set -u
ICI=$(cd "$(dirname "$0")/.." && pwd)
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
bash "$ICI/rom-libre/construire.sh" "$T/rom" >/dev/null || exit 100
make -s -C "$ICI" vocodeur_test dsp_tester ${OSMOBB:+OSMOBB=$OSMOBB} ${QOSMO:+QOSMO=$QOSMO} || exit 100
V="$ICI/tests/vocodeur"; mkdir -p "$V"
r=0
"$ICI/vocodeur_test" --rom-dir "$T/rom" dec --frames 5000 --vecteurs "$V/dec.txt" > "$V/vocodeur_test.out" || r=1
"$ICI/vocodeur_test" --rom-dir "$T/rom" enc --frames 5000 --vecteurs "$V/enc.txt" >> "$V/vocodeur_test.out" || r=1
DSP_TESTER_VECTEURS="$V" "$ICI/dsp_tester" --rom-dir "$T/rom" tx-l1phy rx-l1phy > "$V/dsp_tester.out" 2>&1 || r=1
cat "$V/vocodeur_test.out"
grep -E "^\[|^bilan" "$V/dsp_tester.out" | cut -c1-160
exit $r
