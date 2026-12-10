#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore).
# Not affiliated with or endorsed by Osmocom.
# Copyright (C) 2026 Bastien Baranoff
# Builds the free Calypso DSP ROM (rom.s) into calypso_dsp.*.bin images, the layout c54x_exe loads
# (src/main.c ROMS[]): PROM0 program 7000h-DFFFh, PDROM program and data E000h-FFFFh (vectors at
# FF80h), PROM1-3 and DROM empty. Little-endian 16-bit words.
#   rom-libre/construire.sh [output dir, default rom-libre/images]
# Needs the tic54x binutils of build-tic54x (gas, objcopy) and its ld, built once with:
#   mkdir build-tic54x/ld-build && cd build-tic54x/ld-build && ../binutils-2.42/configure \
#     --target=tic54x-coff --disable-nls --disable-werror --disable-gdb --disable-sim MAKEINFO=true \
#     && make all-ld MAKEINFO=true
set -e
ICI=$(cd "$(dirname "$0")" && pwd)
B=${TIC54X_BUILD:-$ICI/../build-tic54x}     # tic54x-coff binutils build tree (TIC54X_BUILD=... elsewhere)
LD=$B/ld/ld-new; [ -x "$LD" ] || LD=$B/ld-build/ld/ld-new
OUT=${1:-$ICI/images}
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
"$B/gas/as-new" -I "$ICI" -o "$T/rom.o" "$ICI/rom.s"
# The .vect section is linked at 6F80h (below .text) then placed at FF80h: ld 2.42 checks the end of a tic54x
# section in octets, and refuses FF80h + 128 words.
"$LD" -T "$ICI/rom.ld" -o "$T/rom.out" "$T/rom.o"
for s in text boot vect; do "$B/binutils/objcopy" -O binary -j .$s "$T/rom.out" "$T/$s.bin"; done
mkdir -p "$OUT"
python3 - "$T" "$OUT" <<'PY'
import sys, os
t, out = sys.argv[1], sys.argv[2]
def lire(n): return open(os.path.join(t, n + ".bin"), "rb").read()
def image(taille_mots, morceaux):
    b = bytearray(2 * taille_mots)
    for decal, d in morceaux:
        assert 2 * decal + len(d) <= len(b), "debordement"
        b[2 * decal: 2 * decal + len(d)] = d
    return bytes(b)
open(os.path.join(out, "calypso_dsp.PROM0.bin"), "wb").write(image(0x7000, [(0, lire("text"))]))
open(os.path.join(out, "calypso_dsp.PDROM.bin"), "wb").write(image(0x2000, [(0, lire("boot")), (0x1F80, lire("vect"))]))
for n in ("PROM1", "PROM2", "PROM3", "DROM"):
    open(os.path.join(out, "calypso_dsp.%s.bin" % n), "wb").write(b"")
PY
"$B/binutils/nm-new" "$T/rom.out" | sort > "$OUT/rom.sym"   # symbols, for tools/vocodeur_test
(cd "$OUT" && sha256sum calypso_dsp.*.bin > SHA256SUMS)
echo "ROM libre : $OUT"
