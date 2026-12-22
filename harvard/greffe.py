"""A graft on the free ROM of the running DSP: it hands the ARM a block of ours instead of the decoded one.

nb_wb/nb_w (rom-libre/rom.s) write the decoded xCCH block in a_cd, then branch to nb_fin_fac. The
target of that branch (one word) is moved to a few instructions written in an empty part of the
program memory: when a block is waiting and the logical channel is the wanted one, they copy it over
a_cd, before the ARM reads it. retirer() puts the word back.
"""
import time

from .outils import assembler
from .vif import Erreur

CODE, DRAPEAU, TAMPON, A_CD = 0xd800, 0x6fa0, 0x6fa1, 0x09d2
CCCH, BCCH, SACCH = 1, 2, 3
MOTS = 15           # status, -, corrected bits, then 23 bytes (low byte first)
TCHT, TCHA = 13, 14 # DSP tasks: TCH/F bursts (speech, FACCH), SACCH of a TCH


def programme(retour, tache):
    """[(label, instruction)]. SACCH: the block of the TCHA task. BCCH or CCCH: outside a TCH, told apart by
    the L3 type, low byte of a_cd[4] (18..1f: system information)."""
    return [("", "LD *(%#x), A" % DRAPEAU), ("", "BC {fin}, AEQ"),
            ("", "SUB #%d, A" % SACCH), ("", "BC {sacch}, AEQ"),
            ("", "LD *(%#x), A" % tache), ("", "SUB #%d, A" % TCHT), ("", "BC {fin}, AEQ"),
            ("", "SUB #%d, A" % (TCHA - TCHT)), ("", "BC {fin}, AEQ"),
            ("", "LD *(%#x), A" % (A_CD + 4)), ("", "AND #0xf8, A"), ("", "SUB #0x18, A"), ("", "BC {bcch}, AEQ"),
            ("", "LD *(%#x), A" % DRAPEAU), ("", "SUB #%d, A" % CCCH), ("", "BC {fin}, ANEQ"), ("", "B {copie}"),
            ("bcch", "LD *(%#x), A" % DRAPEAU), ("", "SUB #%d, A" % BCCH), ("", "BC {fin}, ANEQ"), ("", "B {copie}"),
            ("sacch", "LD *(%#x), A" % tache), ("", "SUB #%d, A" % TCHA), ("", "BC {fin}, ANEQ"),
            ("copie", "STM #%#x, AR2" % TAMPON), ("", "STM #%#x, AR4" % A_CD), ("", "STM #%d, AR3" % (MOTS - 1)),
            ("mot", "LD *AR2+, A"), ("", "STL A, *AR4+"), ("", "BANZ {mot}, *AR3-"),
            ("", "ST #0, *(%#x)" % DRAPEAU),
            ("fin", "B %#x" % retour)]


def assembler_a(lignes, base):
    faux = {e: base for e, _ in lignes if e}
    adr, a = {}, base
    for e, t in lignes:
        if e:
            adr[e] = a
        a += len(assembler(t.format(**{k: "%#x" % v for k, v in faux.items()})))
    return [m for _, t in lignes for m in assembler(t.format(**{k: "%#x" % v for k, v in adr.items()}))]


class Greffe:
    def __init__(self, dsp, sym):
        self.dsp = dsp
        try:
            debut, self.retour = sym.par_nom["nb_a_cd"], sym.par_nom["nb_fin_fac"]
            sym.par_nom["nb_fire_ok"]
        except KeyError:
            raise Erreur("this needs the free ROM and its symbols (osmo-all --rom-free)")
        m = dsp.prog(debut, 64)
        # the variable of the task: LD *(V_NB_TACHE), A; SUB #TCHT, A, just before nb_fire_ok
        t = dsp.prog(sym.par_nom["nb_fire_ok"] - 6, 4)
        if t[0] != 0x10f8 or t[2:] != [0xf010, TCHT]:
            raise Erreur("nb_fire_ok is not as expected: another version of the free ROM")
        code = assembler_a(programme(self.retour, t[1]), CODE)
        k = [i for i in range(63) if m[i] == 0xf073 and m[i + 1] in (self.retour, CODE)]
        if not k:
            raise Erreur("the branch to nb_fin_fac is not where it is expected: another version of the free ROM")
        self.saut = debut + k[0] + 1
        self.deja = m[k[0] + 1] == CODE
        zone = dsp.prog(CODE, len(code))
        if any(zone) and zone != code:
            raise Erreur("P:%04x is not empty" % CODE)
        if not self.deja and any(dsp.data(DRAPEAU, 1 + MOTS)):
            raise Erreur("D:%04x is not empty" % DRAPEAU)
        self.n = len(code)
        dsp.ecrire_mots("D", DRAPEAU, [0])
        dsp.ecrire_mots("P", CODE, code)
        dsp.ecrire_mots("P", self.saut, [CODE])     # one word: the DSP sees the old target or the new one

    def livrer(self, canal, octets, faux=0, attente=3.0):
        """The next block of this logical channel is this one. faux: number of wrong bits, FIRE error."""
        o = (list(octets) + [0x2b] * 23)[:23] + [0]
        m = [0x8040 if faux else 0x8000, 0, faux] + [o[i] | o[i + 1] << 8 for i in range(0, 24, 2)]
        self.dsp.ecrire_mots("D", TAMPON, m)
        self.dsp.ecrire_mots("D", DRAPEAU, [canal])
        fin = time.time() + attente
        while self.dsp.data(DRAPEAU)[0]:
            if time.time() > fin:
                self.dsp.ecrire_mots("D", DRAPEAU, [0])
                raise Erreur("no %s block went by in %g s: has the state of the mobile changed?" % ({CCCH: "CCCH", BCCH: "BCCH", SACCH: "SACCH"}[canal], attente))
            time.sleep(0.002)

    def recopier(self, type3, attente=6.0):
        """The 23 bytes of the next good block of this L3 type, as the network sends it."""
        fin = time.time() + attente
        while time.time() < fin:
            m = self.dsp.data(A_CD, MOTS)
            if m[0] & 0x60 == 0 and m[4] & 0xff == type3 and m[3] >> 8 == 0x06 and m == self.dsp.data(A_CD, MOTS):
                return [b for x in m[3:] for b in (x & 0xff, x >> 8)][:23]
            time.sleep(0.003)
        raise Erreur("no block of type %02x in %g s: is the mobile camped and idle?" % (type3, attente))

    def sacch(self, attente=4.0):
        """The two bytes in front of a SACCH block of the network: power and timing advance, to be kept."""
        fin = time.time() + attente
        while time.time() < fin:
            m = self.dsp.data(A_CD, MOTS)
            o = [b for x in m[3:] for b in (x & 0xff, x >> 8)]
            if o[3] == 0x03 and o[5] == 0x06 and o[6] in (0x05, 0x06, 0x1d, 0x1e) and m == self.dsp.data(A_CD, MOTS):
                return bytes(o[:2])
            time.sleep(0.003)
        raise Erreur("no SI5/SI6 on the SACCH in %g s: is there a call on a TCH/F?" % attente)

    def retirer(self):
        if not self.dsp.vivant():
            return
        self.dsp.ecrire_mots("P", self.saut, [self.retour])
        self.dsp.ecrire_mots("D", DRAPEAU, [0])
        time.sleep(0.1)                              # the DSP has left the graft (a frame: 4.6 ms)
        self.dsp.ecrire_mots("P", CODE, [0] * self.n)
        self.dsp.ecrire_mots("D", DRAPEAU, [0] * (1 + MOTS))
