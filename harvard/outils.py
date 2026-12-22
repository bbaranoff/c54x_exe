"""Numbers, symbols of the free ROM, assembler and disassembler (gas and objdump tic54x)."""
import bisect
import os
import re
import struct
import subprocess
import tempfile

from . import couleur as c
from .vif import Erreur

ICI = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OBJDUMP = os.environ.get("OBJDUMP", ICI + "/build-tic54x/binutils/objdump")
GAS = os.environ.get("GAS", ICI + "/build-tic54x/gas/as-new")


class Symboles:
    """rom.sym, beside the ROM the DSP runs (free ROM only; the TI ROM has none)."""

    def __init__(self, dossier):
        self.par_nom, self.code = {}, []
        try:
            for l in open(os.path.join(dossier or "", "rom.sym")):
                a, t, n = l.split()
                if t in "tT" and not n.startswith("."):
                    self.par_nom[n] = int(a, 16)
                    self.code.append((int(a, 16), n))
        except (OSError, ValueError):
            pass
        self.code.sort()
        self.adr = [a for a, _ in self.code]

    def proche(self, a, ecart=0x400):
        i = bisect.bisect_right(self.adr, a) - 1
        if i < 0 or a - self.adr[i] > ecart:
            return ""
        d = a - self.adr[i]
        return self.code[i][1] + ("+%x" % d if d else "")

    def exact(self, a):
        return [n for x, n in self.code if x == a]


def nombre(t):
    """1234, 0x1234 (hex), 1:8000 (page 1)."""
    try:
        if ":" in t:
            p, o = t.split(":", 1)
            return int(p, 16) << 16 | int(o, 16)
        return int(t, 16)
    except ValueError:
        raise Erreur("invalid number: %s (hex: 7020, 0x7020, 1:8000)" % t)


def compte(t):
    try:
        n = int(t, 0)
    except ValueError:
        raise Erreur("invalid count: %s" % t)
    if not 0 < n <= 0x40000:
        raise Erreur("count out of range: %s" % t)
    return n


def desassembler(mots, a):
    """[(address, words, text)]"""
    if not os.access(OBJDUMP, os.X_OK):
        raise Erreur("objdump tic54x is missing (%s): make tic54x-tools" % OBJDUMP)
    with tempfile.NamedTemporaryFile() as f:
        f.write(struct.pack("<%dH" % len(mots), *mots))
        f.flush()
        r = subprocess.run([OBJDUMP, "-D", "-z", "-b", "binary", "-m", "tms320c54x", "--adjust-vma=%d" % (a & 0xffff), f.name],
                           capture_output=True, text=True).stdout
    out = []
    for l in r.splitlines():
        m = re.match(r"^ *([0-9a-f]+):\s+([0-9a-f]{4})\s*(.*)$", l)
        if not m:
            continue
        ad, mo, t = int(m.group(1), 16), m.group(2), m.group(3).strip()
        if t or not out:
            out.append([ad, [mo], " ".join(t.split())])
        else:
            out[-1][1].append(mo)
    return out


def assembler(texte):
    if re.fullmatch(r"(?:[0-9a-fA-F]{1,4}\s*)+", texte) and not re.fullmatch(r"(?i)abdst", texte):
        return [int(x, 16) for x in texte.split()]
    if not os.access(GAS, os.X_OK):
        raise Erreur("gas tic54x is missing (%s): make tic54x-tools" % GAS)
    with tempfile.TemporaryDirectory() as d:
        open(d + "/a.s", "w").write("\t.text\n\t%s\n" % texte)
        r = subprocess.run([GAS, "-o", d + "/a.o", d + "/a.s"], capture_output=True, text=True)
        if r.returncode:
            raise Erreur("assembly rejected: " + r.stderr.strip().splitlines()[-1])
        r = subprocess.run([OBJDUMP, "-dz", d + "/a.o"], capture_output=True, text=True).stdout
    return [int(x, 16) for x in re.findall(r"^ *[0-9a-f]+:\s+([0-9a-f]{4})", r, re.M)]


def afficher_code(lignes, sym, pc=None, page=0):
    for a, mots, t in lignes:
        for n in sym.exact(a) if page == 0 else []:
            print(c.bleu(n + ":"))
        cible = re.search(r"\b0x([0-9a-f]{4})\b", t)
        note = ""
        if cible and c.SAUTS.match(t.split()[0]):
            s = sym.proche(int(cible.group(1), 16))
            note = c.gris("  ; " + s) if s else ""
        fl = c.rouge(" => ") if a == pc else "    "
        print("%s%s %-15s %s%s" % (fl, c.cyan("%x:%04x" % (page, a) if page else "%04x" % a), " ".join(mots), c.insn(t), note))


def afficher_mots(mots, a, noms=None):
    for i in range(0, len(mots), 8):
        l = mots[i:i + 8]
        txt = "".join(chr(b) if 32 <= b < 127 else "." for m in l for b in (m >> 8, m & 255))
        print("    %s  %-39s  %s" % (c.cyan("%04x" % ((a + i) & 0xffff)), " ".join(c.mot(m) for m in l), c.gris(txt)))
