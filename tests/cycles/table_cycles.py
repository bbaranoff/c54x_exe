#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Copyright (C) 2026 Bastien Baranoff
"""table_cycles.py - cycles per C54x opcode word, from the manuals, for the core's optional cycle count.

Sources:
  - SPRU172C chapter 2 (Instruction Set Summary), tables 2-1 to 2-26: words and cycles of every
    syntax, data in DARAM; "+1 word +1 cycle with a long-offset indirect or absolute Smem".
    Branches, calls, returns: a/b for taken (cond. true) / not taken (cond. false), [c] delayed.
  - SPRU131G table 6-17 (p. 6-20): instructions that take 1 cycle per repetition after the first
    under RPT.
  - binutils tic54x-opc.c (build-tic54x): opcode/mask of each syntax, the disassembler's order.

Output (written in this directory):
  c54x_cycles.bin  65536 little-endian uint16, one per first opcode word:
                   bits 0-4 cycles if sequential (condition false), bits 5-9 cycles if the PC jumps
                   (condition true), bit 10: 1 cycle when repeated (table 6-17), bit 15: no row found
                   (counted 1 cycle).
  c54x_cycles.txt  how every binutils syntax was matched to a manual row, for review.

    tests/cycles/table_cycles.py SPRU172C.txt     # pdftotext -layout of spru172c.pdf (ti.com)
"""
import os, re, struct, sys

ICI = os.path.dirname(os.path.abspath(__file__))
OPC = os.path.join(ICI, "..", "..", "build-tic54x", "binutils-2.42", "opcodes", "tic54x-opc.c")
REPETE_1 = {"firs", "macd", "macp", "mvdk", "mvdm", "mvdp", "mvkd", "mvmd", "mvpd", "reada", "writa"}

ENTREE = re.compile(r'\{\s*"([^"]+)",\s*(\d),\s*\d,\s*\d,\s*0x([0-9A-Fa-f]+),\s*0x([0-9A-Fa-f]+),\s*\{([^}]*)\},\s*([^,]*),')

def charger_opc():
    src = open(OPC, encoding="utf-8", errors="replace").read()
    i, j = src.find("tic54x_optab[]"), src.find("tic54x_paroptab[]")
    def lire(s, par):
        out = []
        for m in ENTREE.finditer(s):
            nom = m.group(1)
            if nom == "???": continue
            ops = [o.strip().replace("OPT|", "") for o in m.group(5).split(",") if o.strip()]
            out.append(dict(nom=nom, mots=int(m.group(2)), op=int(m.group(3), 16), masque=int(m.group(4), 16),
                            ops=ops, drap=m.group(6), par=par))
        return out
    return lire(src[i:j], False) + lire(src[j:], True)

# operand tokens, binutils side and manual side
TOK_OPC = {"OP_Smem": "SMEM", "OP_Xmem": "XMEM", "OP_Ymem": "YMEM", "OP_Lmem": "LMEM", "OP_Sind": "SIND",
           "OP_SRC": "SRC", "OP_SRC1": "SRC", "OP_DST": "DST", "OP_RND": "SRC", "OP_SHIFT": "SHIFT", "OP_SHFT": "SHFT",
           "OP_ASM": "ASM", "OP_TS": "TS", "OP_lk": "LK", "OP_lku": "LK", "OP_k8": "K", "OP_k8u": "K",
           "OP_k5": "K", "OP_k3": "K", "OP_k9": "K", "OP_K": "K", "OP_16": "16", "OP_pmad": "PMAD",
           "OP_xpmad": "PMAD", "OP_dmad": "DMAD", "OP_MMR": "MMR", "OP_MMRX": "MMR", "OP_MMRY": "MMR",
           "OP_PA": "PA", "OP_A": "A", "OP_B": "B", "OP_T": "T", "OP_DP": "DP", "OP_ARP": "ARP", "OP_ARX": "ARX",
           "OP_SBIT": "SBIT", "OP_N": "N", "OP_CC": "COND", "OP_CC2": "COND", "OP_CC3": "COND", "OP_BITC": "BITC",
           "OP_CPL": "CPL", "OP_031": "K", "OP_12": "K", "OP_123": "K", "OP_SP": "SP", "OP_xpmad_ms7": "PMAD"}

def toks_manuel(s):
    s = s.replace("[", " ").replace("]", " ").replace(",", " ")
    out = []
    for t in s.split()[1:]:
        u = t.upper()
        if u in ("SMEM", "XMEM", "YMEM", "LMEM", "SIND", "SRC", "DST", "SHIFT", "SHFT", "ASM", "TS", "16", "PMAD",
                 "DMAD", "MMR", "PA", "A", "B", "T", "DP", "ARP", "SBIT", "N", "BITC", "SP", "CPL"):
            out.append(u)
        elif u in ("EXTPMAD",): out.append("PMAD")
        elif u.startswith("#LK"): out.append("LK")
        elif u.startswith("#K") or u in ("K",): out.append("K")
        elif u in ("COND", "CC"): out.append("COND")
        elif u.startswith("AR") and u[2:] in ("X", "N"): out.append("ARX")
        elif u in ("MMRX", "MMRY"): out.append("MMR")
    return out

LIGNE = re.compile(r"^\s{0,3}([A-Z][A-Z0-9]*(?:\[[A-Z]+\])?(?:\s+[^\s].*?)?)\s{2,}.*\s(\d)\s+((?:\d[‡§]?/?)+(?:\[\d[¶§]\])?)\s+\d+[AB]?(?:,\s*\d+[AB]?)?,?\s+(\d-\d+)\s*$")

def lignes_manuel(doc):
    txt = open(doc, encoding="utf-8", errors="replace").read().replace("Á", "")
    debut, fin = txt.find("Table 2–1."), txt.find("Chapter 3") if "Chapter 3" in txt else len(txt)
    debut = txt.find("Table 2–1.", txt.find("Instruction Set Summary"))
    zone = txt[debut:]
    zone = zone[:zone.find("Instruction Classes and Cycles", 2000)]
    rows, prec = [], None
    for l in zone.split("\n"):
        m = LIGNE.match(l)
        if m:
            prec = dict(syntaxe=m.group(1).strip(), mots=int(m.group(2)), cyc=m.group(3), page=m.group(4))
            rows.append(prec)
        elif prec and re.match(r"^\s*\[\d[¶§]\]\s*$", l):     # "[3¶]" on the next line
            prec["cyc"] += l.strip()
        elif prec and re.match(r"^\s{30,}.*\[\d¶\]\s*\S*\s*$", l) and "[" not in prec["cyc"]:
            prec["cyc"] += re.search(r"\[\d¶\]", l).group(0)
    return rows

def cycles(s):
    """'1' -> (1,1,None); '4/[2¶]' -> (4,4,2); '5‡/3§/[3¶]' -> (taken 5, not 3, delayed 3)"""
    d = re.search(r"\[(\d)[¶§]\]", s)
    delai = int(d.group(1)) if d else None
    s2 = re.sub(r"\[\d[¶§]\]", "", s)
    pris = re.search(r"(\d)‡", s2); non = re.search(r"(\d)§", s2)
    if pris and non: return int(non.group(1)), int(pris.group(1)), delai
    n = int(re.match(r"\d", s2).group(0))
    return n, n, delai

def noms(syntaxe):
    """'B[D] pmad' -> [('b', False), ('bd', True)], 'MAC[R] ...' -> mac, macr"""
    mn = syntaxe.split()[0]
    m = re.match(r"([A-Z0-9]+)\[([A-Z]+)\]", mn)
    if m:
        return [(m.group(1).lower(), False), ((m.group(1) + m.group(2)).lower(), m.group(2) == "D")]
    return [(mn.lower(), False)]

def main():
    doc = sys.argv[1]
    rows = lignes_manuel(doc)
    par_nom = {}
    for r in rows:
        for nom, delai in noms(r["syntaxe"]):
            par_nom.setdefault(nom, []).append((r, delai))
    opc = charger_opc()
    rapport, choix = [], []
    for e in opc:
        cand = par_nom.get(e["nom"], [])
        if e["par"]:
            # parallel load/store pairs (tables 2-22 to 2-25): one word, one cycle
            choix.append((1, 1, "parallele 1 mot 1 cycle (tables 2-22 a 2-25)"))
            rapport.append("%-8s %04x/%04x %-40s -> parallele, 1" % (e["nom"], e["op"], e["masque"], ",".join(e["ops"])))
            continue
        tk = sorted(TOK_OPC.get(o, o) for o in e["ops"])
        best = None
        for r, delai in cand:
            if r["mots"] != e["mots"]: continue
            tm = sorted(toks_manuel(r["syntaxe"]))
            score = -len(set(tk) ^ set(tm))
            if best is None or score > best[0]: best = (score, r, delai, [])
            elif score == best[0]: best[3].append(r)
        if best is None:
            choix.append(None)
            rapport.append("%-8s %04x/%04x %-40s -> AUCUNE LIGNE (1 cycle)" % (e["nom"], e["op"], e["masque"], ",".join(e["ops"])))
            continue
        _, r, delai, egaux = best
        seq, pris, d = cycles(r["cyc"])
        if delai and d: seq = pris = d
        autres = {cycles(x["cyc"])[:2] for x in egaux}
        amb = " (AMBIGU : %s)" % sorted(autres) if autres - {(seq, pris)} else ""
        if autres - {(seq, pris)}:
            seq = max([seq] + [a[0] for a in autres]); pris = max([pris] + [a[1] for a in autres])
        choix.append((seq, pris, r["syntaxe"]))
        rapport.append("%-8s %04x/%04x %-40s -> %-45s W%d %-12s p. %s : %d/%d%s" % (
            e["nom"], e["op"], e["masque"], ",".join(e["ops"]), r["syntaxe"], r["mots"], r["cyc"], r["page"], seq, pris, amb))
    tab = [0] * 65536
    for w in range(65536):
        for e, c in zip(opc, choix):
            if (w & e["masque"]) != e["op"]: continue
            if c is None:
                tab[w] = 1 | (1 << 5) | 0x8000; break
            seq, pris = c[0], c[1]
            # long-offset indirect / absolute Smem: I=1 and MOD 12..15 (+1 word, +1 cycle)
            if "OP_Smem" in e["ops"] and not e["par"] and (w & 0x80) and ((w >> 3) & 0xF) >= 12:
                seq += 1; pris += 1
            v = seq | (pris << 5)
            if e["nom"] in REPETE_1: v |= 1 << 10
            tab[w] = v; break
        else:
            tab[w] = 1 | (1 << 5) | 0x8000
    open(os.path.join(ICI, "c54x_cycles.bin"), "wb").write(struct.pack("<65536H", *tab))
    trous = sum(1 for v in tab if v & 0x8000)
    with open(os.path.join(ICI, "c54x_cycles.txt"), "w") as f:
        f.write("# genere par table_cycles.py depuis SPRU172C chapitre 2 et tic54x-opc.c ; %d lignes du manuel, "
                "%d syntaxes binutils, %d mots d'opcode sans ligne (comptes 1 cycle)\n" % (len(rows), len(opc), trous))
        f.write("\n".join(rapport) + "\n")
    print("%d lignes du manuel, %d syntaxes, %d sans ligne, %d mots d'opcode sans ligne" %
          (len(rows), len(opc), sum(1 for c in choix if c is None), trous))

if __name__ == "__main__":
    main()
