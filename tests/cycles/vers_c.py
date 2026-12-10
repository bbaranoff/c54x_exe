#!/usr/bin/env python3
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Copyright (C) 2026 Bastien Baranoff - GPL-2.0-or-later
# c54x_cycles.bin (65536 mots petit-boutistes, table_cycles.py) -> c54x_cycles_tab.c du cœur.
import struct, sys
src, dst = sys.argv[1], sys.argv[2]
t = struct.unpack("<65536H", open(src, "rb").read())
with open(dst, "w") as f:
    f.write("/*\n * c54x_cycles_tab.c - cycles par mot d'opcode C54x, d'apres les tables du chapitre 2 de\n"
            " * SPRU172C et la table 6-17 de SPRU131G. Genere par c54x_exe/tests/cycles/vers_c.py,\n"
            " * ne pas editer. Bits 0-4 : cycles en sequence ; 5-9 : branchement pris ; 10 : 1 cycle\n"
            " * par repetition sous RPT ; 15 : opcode absent des tables.\n *\n"
            " * Copyright (C) 2026 Bastien Baranoff\n * SPDX-License-Identifier: GPL-2.0-or-later\n */\n"
            "#include <stdint.h>\n\nconst uint16_t c54x_cycles_defaut[65536] = {\n")
    for i in range(0, 65536, 16):
        f.write("    " + ",".join("0x%04x" % v for v in t[i:i+16]) + ",\n")
    f.write("};\n")
