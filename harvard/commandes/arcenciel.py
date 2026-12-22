"""rainbow: the DSP forces steps of the mobile in the order of the rainbow, not in the order of GSM."""
import json
import os
import re
import sys
import time

from .. import banc, couleur as c
from ..greffe import BCCH, CCCH, Greffe
from ..shell import ETAT, commande
from ..vif import Erreur
from .controle import CAT


class Etapes:
    """Each step: an absurd block the DSP hands over, filled with the signature (40c3 deadbeef)."""

    def __init__(self, g, sig, tmsi):
        self.g, self.s, self.i, self.t3212 = g, sig, 0, 0
        n = len(sig)
        self.tmsis = [bytes(sig[(k + x) % n] for x in range(4)) for k in (n - 4, 0, n - 2, 2)]
        if tmsi in self.tmsis:
            raise Erreur("%s is the TMSI of the mobile: it would answer the paging" % tmsi.hex())
        self.si3 = g.recopier(0x1b)

    def octet(self, bon=lambda x: True):
        """The next byte of the signature that suits."""
        for _ in self.s:
            self.i += 1
            if bon(self.s[(self.i - 1) % len(self.s)]):
                return self.s[(self.i - 1) % len(self.s)]
        return 0xff

    def livrer(self, canal, octets, faux=0):
        b = bytes(octets)
        self.g.livrer(canal, (b + self.s * 23)[:23], faux)

    def rouge(self):            # l1ctl.c: Dropping frame with N bit errors: 64 = 40, 195 = c3, 222 = de...
        for _ in range(2):
            self.livrer(BCCH, b"", self.octet(lambda x: x))

    def jaune(self):            # gsm48_rr.c: PAGING REQUEST, "not for us"
        a, b, x, y = self.tmsis
        self.livrer(CCCH, b"\x3d\x06\x21\x00\x05\xf4" + a + b"\x17\x05\xf4" + b)
        self.livrer(CCCH, b"\x4d\x06\x24\x00" + a + b + x + y)

    def _si3(self):             # the SI3 of the cell with another T3212 (longer: no early location update)
        self.t3212 = self.octet(lambda x: x > self.si3[12] and x != self.t3212)
        self.g.livrer(BCCH, self.si3[:12] + [self.t3212] + self.si3[13:])

    def vert(self):             # gsm48_mm.c: New T3212 while timer is running: 23040 s = 40, 70200 s = c3...
        self._si3()
        self._si3()

    def bleu(self):             # gsm48_rr.c: IMMEDIATE ASSIGNMENT nobody asked for; channel and reference: the signature
        for k in (0, 2):
            d = bytes(self.s[(k + x) % len(self.s)] for x in range(7))
            self.livrer(CCCH, b"\x2d\x06\x3f\x00" + d + b"\x00")

    def indigo(self):           # gsm322.c: Sysinfo of selected cell is now received or updated
        self._si3()
        self._si3()

    def violet(self):           # gsm48_rr.c: RSLms UNIT DATA IND, for a message type that does not exist
        for _ in range(2):
            self.livrer(CCCH, b"\x01\x06\x7f")


# step, log category, level, lines to wait for
ORDRE = [("rouge", "l1c", "notice", 2), ("jaune", "pag", "info", 8), ("vert", "mm", "info", 1),
         ("bleu", "rr", "info", 5), ("indigo", "cs", "info", 1), ("violet", "rsl", "debug", 4)]


def etape(v, e, j, nom, cat, niveau, n):
    """Force one step; the lines the mobile wrote."""
    j.seek(0, 2)
    v("logging level %s %s" % (cat, niveau))
    try:
        t = ""
        for _ in range(2):                          # once more if the mobile said nothing
            getattr(e, nom)()
            fin = time.time() + 0.8                 # the ARM, the serial line, the mobile, tmux, the log
            while t.count("\n") < n and time.time() < fin:
                time.sleep(0.02)
                t += j.read().decode("utf-8", "replace")
            if t.strip():
                break
    finally:
        v("logging level %s error" % cat)
    time.sleep(0.03)
    return (t + j.read().decode("utf-8", "replace")).replace("\r", "")


@commande("rainbow", CAT, "[times] [signature]", ("arcenciel",))
def rainbow(sh, args):
    """A rainbow in the log of the mobile, in the original colours of osmocom: the DSP forces its steps.
    Code grafted on the free ROM hands the ARM absurd blocks (frames full of wrong bits, pagings, channels
    nobody asked for...), their fields filled with a signature in hex, default 40c3deadbeef. The lines are the ones the mobile really writes; at each step only
    the log level of its category is open. Everything is put back at the end, also on Ctrl-C."""
    fois = int(args[0], 0) if args else 3
    if fois < 1:
        raise Erreur("usage: rainbow [times] [signature]")
    try:
        sig = bytes.fromhex(args[1] if len(args) > 1 else "40c3deadbeef")
    except ValueError:
        sig = b""
    if not 4 <= len(sig) <= 20:
        raise Erreur("a signature: 4 to 20 bytes in hex, e.g. 40c3deadbeef")
    m = re.search(r"TMSI 0x([0-9a-f]{8})", banc.vty("mobile", "show subscriber 1"))
    tmsi = bytes.fromhex(m.group(1)) if m else b""
    if "radio resource layer state: idle" not in banc.vty("mobile", "show ms 1") or "camped normally" not in banc.vty("mobile", "show ms 1"):
        raise Erreur("the mobile must be camped and idle (mobile: its state)")
    cats = [x[1] for x in ORDRE] + ["plmn"]
    conf = banc.vty("mobile", "show running-config").split("log stderr", 1)
    if len(conf) < 2:
        raise Erreur("the mobile does not log on stderr")
    entree = "log stderr" + conf[1].split("\n", 1)[0]
    conf = conf[1].split("\nlog ", 1)[0]
    avant = {k: m.group(1) for k in cats for m in [re.search(r"logging level %s (\w+)" % k, conf)] if m}
    # the levels are noted on disk first: a run that was killed (-9) is repaired by the next one
    note, qui = os.path.join(ETAT, "rainbow.json"), banc.demarrage("mobile")
    try:
        n = json.load(open(note))
        avant = n["niveaux"] if n["mobile"] == qui else avant
    except (OSError, ValueError, KeyError):
        pass
    fic = banc.journaux().get("mobile")
    if not fic:
        raise Erreur("no log mobile in " + banc.LOGS)
    with open(note, "w") as f:
        json.dump({"mobile": qui, "niveaux": avant}, f)
    v = banc.Vty("mobile")
    vues, manque = 0, 0
    try:
        v("configure terminal")
        v(entree)
        for k in avant:
            v("logging level %s error" % k)
        g = Greffe(sh.dsp, sh.sym)
        try:
            e = Etapes(g, sig, tmsi)
            with open(fic, "rb") as j:
                for _ in range(fois):
                    for x in ORDRE:
                        t = etape(v, e, j, *x)
                        sys.stdout.write(t if c.ACTIF else re.sub(r"\033\[[0-9;]*m", "", t))
                        sys.stdout.flush()
                        vues += t.count("\n")
                        manque += not t.strip()
        finally:
            g.retirer()
    finally:
        v.fermer()                  # perhaps interrupted in the middle of an answer: a new session
        v = banc.Vty("mobile")
        v("configure terminal")
        v(entree)
        for k, n in avant.items():
            v("logging level %s %s" % (k, n))
        v.fermer()
        os.unlink(note)
    print(c.gris("  %d lines written by the mobile; ROM and log levels put back" % vues))
    if manque:
        print(c.rouge("  %d steps without a line" % manque))
    return not manque
