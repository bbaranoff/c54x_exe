#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Bastien Baranoff
"""coins_c54x.py - corner cases of the C54x CPU, each tied to a page of SPRU131G
(TMS320C54x DSP CPU Reference Guide), written for tools/isa_test.c.

Every case is assembled by the tic54x gas of build-tic54x (the same binutils as
tools/isa_examples.py) and written to tests/coins/coins_c54x.txt, which is kept
in the repository: replaying needs no assembler.

    tests/coins/coins_c54x.py > tests/coins/coins_c54x.txt     # only when a case changes
    tests/coins.sh                                              # replay

Expected values are worked out by hand from the cited page, never taken from
the core. The program starts at 9000h; data used lives at 1000h-2003h.
"""
import os, re, subprocess, sys, tempfile

ICI = os.path.dirname(os.path.abspath(__file__))
B54 = os.path.join(ICI, "..", "..", "build-tic54x")
AS, OBJDUMP = os.path.join(B54, "gas", "as-new"), os.path.join(B54, "binutils", "objdump")

# (title, asm lines, state before, state after, instructions to run)
# before/after: "REG val" or "M addr val" (hex); PMST reset value is FF80h (IPTR = 1FFh)
CAS = [
 # --- OVM, ST1 bit 9 (p. 4-5) and overflow handling (p. 4-12)
 ("OVM=1 : ADD deborde vers le haut -> 00 7FFF FFFFh, OVA=1 (p. 4-5, 4-12)", ["ADD *AR2, A"],
  ["A 7fffffff", "AR2 1000", "M 1000 1", "SXM 1", "OVM 1", "OVA 0"], ["A 7fffffff", "OVA 1"], 1),
 ("OVM=0 : ADD deborde sans saturer -> 00 8000 0000h, OVA=1 (p. 4-5, 4-12)", ["ADD *AR2, A"],
  ["A 7fffffff", "AR2 1000", "M 1000 1", "SXM 1", "OVM 0", "OVA 0"], ["A 80000000", "OVA 1"], 1),
 ("OVM=1 : SUB deborde vers le bas -> FF 8000 0000h, OVA=1 (p. 4-5, 4-12)", ["SUB *AR2, A"],
  ["A ff80000000", "AR2 1000", "M 1000 1", "SXM 1", "OVM 1", "OVA 0"], ["A ff80000000", "OVA 1"], 1),
 ("OVA reste a 1 jusqu'a un branchement conditionnel sur AOV, qui l'efface (p. 4-12)", ["BC 9010h, AOV"],
  ["A 0", "OVA 1"], ["PC 9010", "OVA 0"], 1),
 # --- SXM, ST1 bit 8 (p. 4-5) and ALU input construction (p. 4-11)
 ("SXM=1 : LD 8000h -> FF FFFF 8000h (p. 4-5, 4-11)", ["LD *AR2, A"],
  ["A 0", "AR2 1000", "M 1000 8000", "SXM 1"], ["A ffffff8000"], 1),
 ("SXM=0 : LD 8000h -> 00 0000 8000h (p. 4-5, 4-11)", ["LD *AR2, A"],
  ["A 0", "AR2 1000", "M 1000 8000", "SXM 0"], ["A 8000"], 1),
 ("SXM=1 : LDU ignore SXM -> 00 0000 8000h (p. 4-5)", ["LDU *AR2, A"],
  ["A 0", "AR2 1000", "M 1000 8000", "SXM 1"], ["A 8000"], 1),
 ("SXM=0 : ADD 8000h << 16 -> bits 39-32 a zero, 00 8000 0000h (p. 4-11)", ["ADD *AR2, 16, A"],
  ["A 0", "AR2 1000", "M 1000 8000", "SXM 0", "OVM 0"], ["A 80000000"], 1),
 ("SXM=1 : ADD 8000h << 16 -> bits 39-32 etendus, FF 8000 0000h (p. 4-11)", ["ADD *AR2, 16, A"],
  ["A 0", "AR2 1000", "M 1000 8000", "SXM 1", "OVM 0"], ["A ff80000000"], 1),
 # --- FRCT, ST1 bit 6 (p. 4-5), multiplier (p. 4-19)
 ("FRCT=0 : MPY 4000h x 4000h -> 1000 0000h (p. 4-5, 4-19)", ["MPY *AR2, A"],
  ["A 0", "T 4000", "AR2 1000", "M 1000 4000", "FRCT 0", "OVM 0"], ["A 10000000"], 1),
 ("FRCT=1 : MPY 4000h x 4000h -> decale de 1, 2000 0000h (p. 4-5, 4-19)", ["MPY *AR2, A"],
  ["A 0", "T 4000", "AR2 1000", "M 1000 4000", "FRCT 1", "OVM 0"], ["A 20000000"], 1),
 ("FRCT=1, OVM=0 : MPY 8000h x 8000h -> 00 8000 0000h (p. 4-5, 4-19)", ["MPY *AR2, A"],
  ["A 0", "T 8000", "AR2 1000", "M 1000 8000", "FRCT 1", "OVM 0"], ["A 80000000"], 1),
 ("FRCT=1, OVM=1 : MPY 8000h x 8000h deborde -> 00 7FFF FFFFh, OVA=1 (p. 4-5 : additionneur du multiplieur)", ["MPY *AR2, A"],
  ["A 0", "T 8000", "AR2 1000", "M 1000 8000", "FRCT 1", "OVM 1", "OVA 0"], ["A 7fffffff", "OVA 1"], 1),
 ("FRCT=1 : MAC 4000h x 4000h + 1 -> 0020 0001h (p. 4-19)", ["MAC *AR2, A"],
  ["A 1", "T 4000", "AR2 1000", "M 1000 4000", "FRCT 1", "OVM 0"], ["A 20000001"], 1),
 # --- rounding: add 2^15 then clear bits 15-0 (p. 4-19)
 ("MACR : 7FFFh + 2^15 = FFFFh, bits 15-0 effaces -> 0 (p. 4-19)", ["MACR *AR2, A"],
  ["A 7fff", "T 0", "AR2 1000", "M 1000 1234", "FRCT 0", "OVM 0"], ["A 0"], 1),
 ("MACR : 8000h + 2^15 = 10000h -> 1 0000h (p. 4-19)", ["MACR *AR2, A"],
  ["A 8000", "T 0", "AR2 1000", "M 1000 1234", "FRCT 0", "OVM 0"], ["A 10000"], 1),
 ("MACR : 3 x 5 + 1 2345h = 1 2354h, + 2^15 = 1 A354h -> 1 0000h (p. 4-19)", ["MACR *AR2, A"],
  ["A 12345", "T 3", "AR2 1000", "M 1000 5", "FRCT 0", "OVM 0"], ["A 10000"], 1),
 ("OVM=1 : MAC 7FFF FFFFh + 1 x 1 deborde -> 00 7FFF FFFFh, OVA=1 (p. 4-5 : additionneur du multiplieur, 4-12)", ["MAC *AR2, A"],
  ["A 7fffffff", "T 1", "AR2 1000", "M 1000 1", "FRCT 0", "OVM 1", "OVA 0"], ["A 7fffffff", "OVA 1"], 1),
 # --- SMUL, PMST bit 1, saturation on multiply (p. 4-6, 4-23)
 ("SMUL=1, OVM=1, FRCT=1 : MAC 8000h x 8000h sature a 7FFF FFFFh avant l'addition -> 7FFF FFFEh (p. 4-23)", ["MAC *AR2, A"],
  ["PMST ff82", "A ffffffffff", "T 8000", "AR2 1000", "M 1000 8000", "FRCT 1", "OVM 1"], ["A 7ffffffe"], 1),
 ("SMUL=0, OVM=1, FRCT=1 : MAC 8000h x 8000h, seul le resultat final sature -> 7FFF FFFFh (p. 4-23)", ["MAC *AR2, A"],
  ["PMST ff80", "A ffffffffff", "T 8000", "AR2 1000", "M 1000 8000", "FRCT 1", "OVM 1"], ["A 7fffffff"], 1),
 # --- SST, PMST bit 0, saturation on store (p. 4-15)
 ("SST=1, SXM=1 : STH de 01 0000 0000h sature a 7FFF FFFFh -> 7FFFh, A inchange (p. 4-15)", ["STH A, *AR2"],
  ["PMST ff81", "A 100000000", "AR2 1000", "M 1000 0", "SXM 1"], ["M 1000 7fff", "A 100000000"], 1),
 ("SST=1, SXM=1 : STH de FE 0000 0000h sature a 8000 0000h -> 8000h (p. 4-15)", ["STH A, *AR2"],
  ["PMST ff81", "A fe00000000", "AR2 1000", "M 1000 0", "SXM 1"], ["M 1000 8000"], 1),
 ("SST=0 : STH de 01 2345 6789h sans saturation -> 2345h (p. 4-15)", ["STH A, *AR2"],
  ["PMST ff80", "A 123456789", "AR2 1000", "M 1000 0", "SXM 1"], ["M 1000 2345"], 1),
 # --- C16, ST1 bit 7 (p. 4-5), dual 16-bit (p. 4-25)
 ("C16=1 : DADD 0001 0001h + 0003 FFFFh -> deux additions 16 bits, sans retenue entre moities : 0004 0000h (p. 4-5, 4-25)", ["DADD *AR2, A, B"],
  ["A 3ffff", "B 0", "AR2 1000", "M 1000 1", "M 1001 1", "C16 1", "SXM 1", "OVM 0"], ["B 40000"], 1),
 ("C16=0 : DADD 0001 0001h + 0003 FFFFh -> addition 32 bits : 0005 0000h (p. 4-5)", ["DADD *AR2, A, B"],
  ["A 3ffff", "B 0", "AR2 1000", "M 1000 1", "M 1001 1", "C16 0", "SXM 1", "OVM 0"], ["B 50000"], 1),
 ("C16=1 : DADD 0002 0003h + 0001 0004h -> 0003 0007h (p. 4-25)", ["DADD *AR2, A, B"],
  ["A 10004", "B 0", "AR2 1000", "M 1000 2", "M 1001 3", "C16 1", "SXM 1", "OVM 0"], ["B 30007"], 1),
 # --- circular addressing (p. 5-16): buffer of R = BK words on a 2^N boundary, 2^N > R
 ("Circulaire BK=5 : *AR2+% a l'indice 4 revient a la base 1000h, lit 1004h (p. 5-16)", ["ADD *AR2+%, A"],
  ["A 0", "BK 5", "AR2 1004", "M 1004 7", "SXM 1"], ["AR2 1000", "A 7"], 1),
 ("Circulaire BK=5 : *AR2-% a l'indice 0 va a l'indice 4, 1004h (p. 5-16)", ["ADD *AR2-%, A"],
  ["A 0", "BK 5", "AR2 1000", "M 1000 9", "SXM 1"], ["AR2 1004", "A 9"], 1),
 ("Circulaire BK=5, AR0=3 : *AR2+0% a l'indice 3 -> 3 + 3 - 5 = 1, 1001h (p. 5-16)", ["ADD *AR2+0%, A"],
  ["A 0", "BK 5", "AR0 3", "AR2 1003", "M 1003 2", "SXM 1"], ["AR2 1001", "A 2"], 1),
 ("Circulaire BK=8 (N=4, base sur 16 mots) : *AR2+% a l'indice 7 -> 1000h (p. 5-16)", ["ADD *AR2+%, A"],
  ["A 0", "BK 8", "AR2 1007", "M 1007 1", "SXM 1"], ["AR2 1000"], 1),
 ("Circulaire BK=5, base 1010h : *AR2+% a 1014h -> 1010h, les bits hauts restent (p. 5-16, 5-17)", ["ADD *AR2+%, A"],
  ["A 0", "BK 5", "AR2 1014", "M 1014 3", "SXM 1"], ["AR2 1010", "A 3"], 1),
 # --- repeat single (p. 6-20): operand + 1 executions
 ("RPT #3 : ADD *AR2+ execute 4 fois -> 1+2+3+4 = 10 (p. 6-20)", ["RPT #3", "ADD *AR2+, A"],
  ["A 0", "AR2 1000", "M 1000 1", "M 1001 2", "M 1002 3", "M 1003 4", "SXM 1"], ["A a", "AR2 1004"], 1),
 ("RPT #0 : une seule execution (p. 6-20)", ["RPT #0", "ADD *AR2+, A"],
  ["A 0", "AR2 1000", "M 1000 1", "M 1001 2", "SXM 1"], ["A 1", "AR2 1001"], 1),
 ("RPTZ A, #3 : A mis a zero puis MAC 4 fois -> 2 x (1+2+3+4) = 14h (p. 6-20)", ["RPTZ A, #3", "MAC *AR2+, A"],
  ["A 1234", "T 2", "AR2 1000", "M 1000 1", "M 1001 2", "M 1002 3", "M 1003 4", "FRCT 0", "OVM 0"], ["A 14", "AR2 1004"], 1),
 ("RPT #2 : MVDK, l'adresse absolue avance a chaque repetition (p. 6-20)", ["RPT #2", "MVDK *AR2+, 2000h"],
  ["AR2 1000", "M 1000 a", "M 1001 b", "M 1002 c", "M 2000 0", "M 2001 0", "M 2002 0", "M 2003 0"],
  ["M 2000 a", "M 2001 b", "M 2002 c", "M 2003 0", "AR2 1003"], 1),
 # --- branches (p. 6-7)
 ("BD : les deux mots suivants sont executes, puis PC = 9010h (p. 6-7)", ["BD 9010h", "ADD *AR2, A", "ADD *AR2, A"],
  ["A 0", "AR2 1000", "M 1000 1", "SXM 1"], ["A 2", "PC 9010"], 3),
 ("B : le mot suivant n'est pas execute, PC = 9010h (p. 6-7)", ["B 9010h", "ADD *AR2, A"],
  ["A 0", "AR2 1000", "M 1000 1", "SXM 1"], ["A 0", "PC 9010"], 1),
 ("BC non pris : on continue a 9002h (p. 6-7)", ["BC 9010h, AEQ", "ADD *AR2, B"],
  ["A 5", "B 0", "AR2 1000", "M 1000 1", "SXM 1"], ["PC 9002", "B 0"], 1),
 ("BCD pris : les deux mots suivants sont executes, puis PC = 9010h (p. 6-7)", ["BCD 9010h, AEQ", "ADD *AR2, B", "ADD *AR2, B"],
  ["A 0", "B 0", "AR2 1000", "M 1000 1", "SXM 1"], ["B 2", "PC 9010"], 3),
 ("BCD non pris : les deux mots suivants sont executes, puis 9004h (p. 6-7)", ["BCD 9010h, AEQ", "ADD *AR2, B", "ADD *AR2, B"],
  ["A 5", "B 0", "AR2 1000", "M 1000 1", "SXM 1"], ["B 2", "PC 9004"], 3),
]


def assembler(lignes):
    with tempfile.TemporaryDirectory() as d:
        src, obj = os.path.join(d, "c.s"), os.path.join(d, "c.o")
        open(src, "w").write(" .text\n" + "".join(" %s\n" % l for l in lignes))
        subprocess.run([AS, "-o", obj, src], check=True, capture_output=True)
        out = subprocess.run([OBJDUMP, "-d", obj], check=True, capture_output=True, text=True).stdout
    mots = []
    for l in out.splitlines():
        m = re.match(r"\s*[0-9a-f]+:\s+([0-9a-f]{4})\b", l)
        if m:
            mots.append(m.group(1))
    return mots


def main():
    print("# Coins du CPU C54x, chacun cite sa page de SPRU131G. Ecrit par tests/coins/coins_c54x.py, ne pas editer a la main.")
    for n, (titre, asm, avant, apres, pas) in enumerate(CAS, 1):
        print("T %d %s | %s" % (n, titre, " ; ".join(asm)))
        print("W " + " ".join(assembler(asm)))
        if pas != 1:
            print("N %d" % pas)
        for b in avant:
            print("B " + b)
        for a in apres:
            print("A " + a)
        print("E")


if __name__ == "__main__":
    sys.exit(main())
