"""rainbow: the DSP forces steps of the mobile, in the order of the rainbow or at random, idle or during a call."""
import fcntl
import json
import os
import random
import re
import struct
import sys
import time

from .. import banc, couleur as c
from .. import api
from ..greffe import BCCH, CCCH, SACCH, Greffe
from ..shell import ETAT, commande
from ..vif import Erreur
from .controle import CAT

SIGNATURE = "40c3deadbeef"
IDLE, APPEL = "idle", "call"
CONSOLES = {"arm": "qosmocon", "dsp": "dspcon"}     # the two other logs: what the ARM prints, what the DSP shows
SGR = ["1;31", "31", "33", "1;33", "32", "1;32", "36", "1;36", "34", "1;34", "35", "1;35", "38;5;208", "38;5;199", "38;5;51"]
NUMEROS = ["1337", "31337", "40c3", "42", "0118999", "4004", "1984", "2600"]
TEXTES = ["40C3 1337", "31337 H4X0R", "DEADBEEF", "ALL YOUR BASE", "FREE KEVIN", "DONT PANIC 42", "HACK THE PLANET",
          "NO CARRIER", "+++ATH0", "I AM ROOT", "C0FFEE 40C3", "0xDEADBEEF", "CAFEBABE", "THE CAKE IS A LIE",
          "PWNED BY A DSP", "CAT /DEV/RANDOM", "BE EXCELLENT", "418 IM A TEAPOT"]
ORDRES = {}         # name -> (where, function, {log category: level}, lines to wait for, what it does)


def ordre(ou, nom, n, texte, **niveaux):
    def f(fn):
        ORDRES[nom] = (ou, fn, niveaux, n, texte)
        return fn
    return f


def sept_bits(t):
    """GSM 7-bit alphabet (the same as ASCII for these texts), packed."""
    return sum(b << 7 * i for i, b in enumerate(t.encode())).to_bytes((7 * len(t) + 7) // 8, "little")


def bcd(n):
    """Digits, and * # a b c: two per byte."""
    q = ["0123456789*#abc".index(x) for x in n] + [15] * (len(n) % 2)
    return bytes(q[k] | q[k + 1] << 4 for k in range(0, len(q), 2))


def tlv(t, *v):
    v = b"".join(bytes([x]) if isinstance(x, int) else x for x in v)
    return bytes([t, len(v)]) + v


class Etapes:
    """The absurd blocks, their fields filled with the signature."""

    def __init__(self, g, j, sig, tmsi, hasard):
        self.g, self.j, self.s, self.i, self.hasard, self.tmsi = g, j, sig, 0, hasard, tmsi
        self.compteur = None
        self.t3212, self._si, self.entete, self.ns, self.ti = 0, None, None, None, None

    def octet(self, bon=lambda x: True):
        """A byte of the signature that suits: the next one, or any."""
        if self.hasard:
            return random.choice([x for x in self.s if bon(x)] or [0xff])
        for _ in self.s:
            self.i += 1
            if bon(self.s[(self.i - 1) % len(self.s)]):
                return self.s[(self.i - 1) % len(self.s)]
        return 0xff

    def bout(self, k, n):
        """n bytes of the signature from k (anywhere in it at random)."""
        k = random.randrange(len(self.s)) if self.hasard else k
        return bytes(self.s[(k + x) % len(self.s)] for x in range(n))

    def un_tmsi(self, k):
        t = self.bout(k, 4)         # never the one of the mobile: it would answer the paging
        return t if t != self.tmsi else bytes(4)

    def mots(self, n):
        """n words of 16 bits: the signature, sometimes 1337 and its friends."""
        o = self.bout(0, 2 * n)
        w = [o[k] << 8 | o[k + 1] for k in range(0, 2 * n, 2)]
        return [random.choice((0x1337, 1337, 31337, 0xc0de, x, x, x)) for x in w] if self.hasard else w

    # ---- idle: BCCH and CCCH
    def livrer(self, canal, octets, faux=0):
        b = bytes(octets)
        self.g.livrer(canal, (b + self.s * 23)[:23], faux)

    def si3(self):
        """The SI3 of the cell with another T3212 (longer: no early location update), nothing else changed."""
        self._si = self._si or self.g.recopier(0x1b)
        self.t3212 = self.octet(lambda x: x > self._si[12] and x != self.t3212)
        self.g.livrer(BCCH, self._si[:12] + [self.t3212] + self._si[13:])

    # ---- call: the SACCH, which carries no speech. Link of the call: SAPI 0 on the FACCH, not touched.
    def sacch(self, octets, faux=0):
        self.entete = self.entete or self.g.sacch()
        self.g.livrer(SACCH, (self.entete + bytes(octets) + b"\x2b" * 23)[:23], faux)

    def lien(self):
        """A LAPDm link of our own, SAPI 3 on the SACCH (the one of the SMS). P = 0: the BTS ignores the UA."""
        if self.ns is None:
            self.sacch(b"\x0f\x2f\x01")
            self.ns = 0

    def couper(self):
        if self.ns is not None:
            self.sacch(b"\x0f\x43\x01")
            self.ns = None

    def couche3(self, *octets):
        """A layer 3 message, in as many frames as needed: 18 bytes in each."""
        self.lien()
        o = b"".join(bytes([x]) if isinstance(x, int) else x for x in octets)
        for k in range(0, len(o), 18):
            b = o[k:k + 18]
            self.sacch(bytes([0x0f, self.ns << 1, len(b) << 2 | (k + 18 < len(o)) << 1 | 1]) + b)
            self.ns = (self.ns + 1) % 8

    def seul(self, *octets):
        """A message that opens a transaction of its own; cutting our link frees it, with its answers."""
        self.couche3(*octets)
        time.sleep(0.15)
        self.couper()


# ---- red
@ordre(IDLE, "errors", 1, "a frame of the BCCH or of the CCCH full of wrong bits", l1c="notice")
def errors(e):
    e.livrer(random.choice((BCCH, CCCH)) if e.hasard else BCCH, b"", e.octet(lambda x: x))


@ordre(APPEL, "loss", 2, "a SACCH block lost: the radio link counter goes down by one", l1c="notice")
def loss(e):
    e.sacch(b"", e.octet(lambda x: x))


# ---- yellow
@ordre(IDLE, "paging1", 3, "PAGING REQUEST 1, two TMSI", pag="info")
def paging1(e):
    e.livrer(CCCH, b"\x3d\x06\x21\x00\x05\xf4" + e.un_tmsi(-4) + b"\x17\x05\xf4" + e.un_tmsi(0))


@ordre(IDLE, "paging2", 3, "PAGING REQUEST 2, two TMSI", pag="info")
def paging2(e):
    e.livrer(CCCH, b"\x2d\x06\x22\x00" + e.un_tmsi(0) + e.un_tmsi(-4))


@ordre(IDLE, "paging3", 5, "PAGING REQUEST 3, four TMSI", pag="info")
def paging3(e):
    e.livrer(CCCH, b"\x4d\x06\x24\x00" + b"".join(e.un_tmsi(k) for k in (-4, 0, -2, 2)))


@ordre(IDLE, "paging-imei", 2, "a paging by IMEI, which does not exist", pag="info")
def paging_imei(e):
    ch = [int(x) for x in str(int.from_bytes(e.bout(0, 6), "big")).zfill(15)[:15]]
    mi = [ch[0] << 4 | 8 | 2] + [ch[k] | ch[k + 1] << 4 for k in range(1, 15, 2)]
    e.livrer(CCCH, [0x31, 0x06, 0x21, 0x00, 8] + mi)


def _cc(nom, n, texte, *octets):
    """A message of the call control, on our link, for the transaction of the call."""
    @ordre(APPEL, nom, n, texte, cc="info", mncc="info")
    def f(e):
        e.couche3(3 | e.ti, *(x(e) if callable(x) else x for x in octets))


def _cause(e):
    return 0x80 | e.octet()


_cc("notify", 3, "NOTIFY: call suspended, resumed...", 0x3e, _cause)
_cc("status", 2, "STATUS, the cause is a byte of the signature", 0x3d, 2, 0xe0, _cause, 0x0a)
_cc("facility", 3, "FACILITY: a supplementary service nobody knows", 0x3a, 4, *[Etapes.octet] * 4)
_cc("userinfo", 3, "USER INFORMATION: the signature as user data", 0x10, 0x7e, 5, 0x04, *[Etapes.octet] * 4)
_cc("hold-reject", 3, "HOLD REJECT of a hold nobody asked for", 0x1a, 2, 0xe0, _cause)
_cc("retrieve-reject", 3, "RETRIEVE REJECT of a call that is not on hold", 0x1e, 2, 0xe0, _cause)


# ---- green
@ordre(IDLE, "t3212", 1, "SI3 with another periodic update timer", mm="info", rr="info", cs="info")
def t3212(e):
    e.si3()


@ordre(APPEL, "network-name", 1, "MM INFORMATION: a network called DEADBEEF", mm="info")
def network_name(e):
    e.couche3(0x05, 0x32, tlv(0x43, 0x80, sept_bits(e.bout(-4, 4).hex().upper())))


# ---- blue
@ordre(IDLE, "assign", 3, "IMMEDIATE ASSIGNMENT of a channel nobody asked for", rr="info")
def assign(e):
    e.livrer(CCCH, b"\x2d\x06\x3f\x00" + e.bout(0, 7) + b"\x00")


@ordre(IDLE, "assign-hopping", 3, "the same on a hopping channel", rr="info")
def assign_hopping(e):
    e.livrer(CCCH, bytes([0x2d, 0x06, 0x3f, 0x00, 0x08 | e.octet() & 7, 0x10 | e.octet() & 0xef, e.octet()])
             + e.bout(2, 4) + b"\x00")


@ordre(IDLE, "assign-two", 4, "IMMEDIATE ASSIGNMENT EXTENDED: two phones that do not exist", rr="info")
def assign_two(e):
    e.livrer(CCCH, b"\x49\x06\x39\x00" + b"\x40" + e.bout(1, 6) + b"\x41" + e.bout(3, 6) + b"\x00")


@ordre(APPEL, "unknown", 1, "a system information whose type is a byte of the signature", rr="notice")
def unknown(e):
    e.sacch(b"\x03\x03\x49\x06" + bytes([e.octet(lambda x: x not in (5, 6, 0x1d, 0x1e))]) + e.bout(0, 16))


# ---- dark blue
@ordre(IDLE, "sysinfo", 1, "SI3 changed: the cell selection takes it", cs="info")
def sysinfo(e):
    e.si3()


# ---- violet
@ordre(IDLE, "nonsense", 2, "a CCCH message type that does not exist", rsl="debug")
def nonsense(e):
    e.livrer(CCCH, b"\x01\x06\x7f")


@ordre(APPEL, "nonsense-sacch", 2, "a SACCH message type that does not exist", rsl="debug")
def nonsense_sacch(e):
    e.sacch(b"\x03\x03\x49\x06\x7f" + e.bout(0, 16))


# ---- white
@ordre(APPEL, "link", 2, "the DSP cuts then opens again a signalling link of its own", sum="info", mm="info")
def link(e):
    e.lien()
    e.couper()
    e.lien()


# ---- the logs of the ARM (qosmocon) and of the DSP (dspcon)
@ordre(None, "arm-error", 4, "ARM: the DSP reports errors 16579 (40c3), 57005 (dead), 48879 (beef), 1337", arm="")
def arm_error(e, n=4):
    a = api.adresse("d_error_status")
    for w in (e.mots(n - 1) + [1337])[-n:]:
        e.j.teinter("arm")
        e.g.dsp.ecrire_mots("D", a, [w])        # sync.c prints it at the next frame, and clears it
        e.j.attendre("arm", "DSP Error Status: %d" % w)


@ordre(APPEL, "arm-power", 1, "ARM: a transmit power taken from the signature, until the next SACCH block", arm="", rr="info")
def arm_power(e):
    e.entete = e.entete or e.g.sacch()
    vrai, e.entete = e.entete, bytes([e.entete[0] & 0xe0 | e.octet(lambda x: x & 31 != e.entete[0] & 31) & 31]) + e.entete[1:]
    e.j.teinter("arm")
    try:
        e.sacch(b"\x03\x03\x49\x06\x7f" + e.bout(0, 16))
        e.j.attendre("arm", "L1CTL_PARAM_REQ")
    finally:
        e.entete = vrai


class Compteur:
    """The frame counter of c54x_exe, on its stack (servir() in src/pont.c). It is only used to show the state
    of the DSP one frame out of 217: a multiple of 217 makes it speak at once. rendre() gives the count back."""

    def __init__(self, dsp, j):
        self.pid, self.j, self.a, self.ecart = dsp.pid, j, None, None
        m = re.findall(r" fn=(\d+) .*frames=(\d+)", j.fin("dsp"))
        z = re.search(r"^([0-9a-f]+)-([0-9a-f]+) .*\[stack\]", open("/proc/%d/maps" % self.pid).read(), re.M)
        if not m or not z:
            return
        self.ecart = int(m[-1][1]) - int(m[-1][0])
        a, b = int(z.group(1), 16), int(z.group(2), 16)
        with open("/proc/%d/mem" % self.pid, "rb") as f:
            vues = []
            for _ in range(30):                     # never down, one per frame, just above the last one shown
                f.seek(a)
                vues.append(struct.unpack("<%dQ" % ((b - a) // 8), f.read(b - a)))
                time.sleep(0.006)
        bas = int(m[-1][1])
        bons = [k for k, x in enumerate(vues[0]) if bas <= x <= bas + 300 and vues[-1][k] - x >= 25
                and all(0 <= v[k] - u[k] <= 15 for u, v in zip(vues, vues[1:]))]
        # the frame number may pass the test too: the counter is ahead of it
        if bons and self.ecart > 0:
            self.a = a + 8 * max(bons, key=lambda k: vues[-1][k])

    def _acces(self, v=None):
        with open("/proc/%d/mem" % self.pid, "rb" if v is None else "r+b", buffering=0) as f:
            f.seek(self.a)
            return struct.unpack("<Q", f.read(8))[0] if v is None else f.write(struct.pack("<Q", v))

    def forcer(self, fin, chiffres):
        """The next frame is shown, with a count that ends in these digits: ...31337."""
        m = 10 ** chiffres
        n = 217 * (fin * pow(217, -1, m) % m)
        self._acces(n - 1)
        return n

    def rendre(self):
        m = re.findall(r" fn=(\d+) .*frames=(\d+)", self.j.fin("dsp"))
        if m:
            self._acces(int(m[-1][0]) + self.ecart + self._acces() - int(m[-1][1]))


MAGIE = [0x40c3, 0xdead, 0xbeef, 0x1337, 0xcafe, 0xbabe, 0xc0de, 0xf00d, 0xface, 0xfeed, 0x0bad, 0xd00d, 0xc0ff, 0xee00,
         0x7a69, 0x2600, 0x0042, 0x1984, 0xabad, 0x1dea, 0x8bad, 0x0ff1, 0xce00, 0xdada, 0xbabb]
FINS = [(1337, 4), (31337, 5), (16579, 5), (2600, 4), (1984, 4), (4033, 4), (42, 2), (57005, 5), (48879, 5)]


@ordre(None, "dsp-words", 8, "DSP: 40c3 dead beef 1337 cafe babe... in a_sch, in the synchronisation, in its counter", dsp="")
def dsp_words(e, n=8):
    d, sch, syn = e.g.dsp, 0x0837, api.adresse("d_fb_det") + 2
    # read by the ARM only during a synchronisation, and d_fb_det stays at 0: nothing follows these words
    avant = d.data(syn, 3)
    if e.compteur is None:
        e.compteur = Compteur(d, e.j)
    force = e.compteur.a is not None
    try:
        for k in range(n if force else 1):
            w = e.mots(7) if k == 0 else random.sample(MAGIE, 7)
            if w[0] & 0x8000:                   # the bit that says "a SCH was decoded"
                w[0] = random.choice([x for x in MAGIE if x < 0x8000])
            e.j.teinter("dsp")
            texte, fin = "a_sch=%04x %04x" % (w[0], w[1]), time.time() + (0.15 if force else 1.5)
            if force:
                d.ecrire_mots("D", sch, w[:4])
                d.ecrire_mots("D", syn, w[4:])
                e.compteur.forcer(*random.choice(FINS))
            while time.time() < fin and not e.j.vu("dsp", texte):   # the ARM clears a_sch meanwhile
                for _ in range(20):
                    d.ecrire_mots("D", sch, w[:4])
                    d.ecrire_mots("D", syn, w[4:])
    finally:
        if force:
            time.sleep(0.03)
            e.compteur.rendre()
        d.ecrire_mots("D", syn, avant)
        d.ecrire_mots("D", sch, [0x0100, 0, 0, 0])


# ---- fake calls, SMS, USSD
@ordre(APPEL, "fake-call", 8, "a second call comes in, from 1337, 31337, 40c3...", cc="info", mncc="info")
def fake_call(e):
    # transaction 1, speech, calling number; without call waiting the mobile answers busy, to our link
    e.seul(0x13, 0x05, tlv(0x04, 0xa0), tlv(0x5c, 0x81, bcd(random.choice(NUMEROS))))


@ordre(APPEL, "fake-sms", 8, "an SMS from 1337, 40c3... It is logged, not kept among the messages", lsms="info")
def fake_sms(e):
    n, t, quand = random.choice(NUMEROS), random.choice(TEXTES), time.localtime()
    scts = b"".join(bytes([x % 10 << 4 | x // 10]) for x in (quand[0] % 100, *quand[1:6])) + b"\x00"
    # of type "status report", which the mobile decodes and logs like the others but does not write to sms.txt
    tpdu = bytes([0x02, len(n), 0x81]) + bcd(n) + b"\x00\x00" + scts + bytes([len(t)]) + sept_bits(t)
    rp = bytes([0x01, e.octet()]) + b"\x04\x91" + bcd("491337") + b"\x00" \
        + bytes([len(tpdu)]) + tpdu
    e.seul(0x09, tlv(0x01, rp))


def _ss(e, *composant):
    e.seul(0x0b, 0x3b, tlv(0x1c, tlv(0xa1, tlv(0x02, e.octet() & 0x7f), *composant)))


@ordre(APPEL, "fake-ussd", 4, "a USSD of the network: ALL YOUR BASE, 40C3 1337...", ss="info")
def fake_ussd(e):
    _ss(e, tlv(0x02, 0x3c), tlv(0x30, tlv(0x04, 0x0f), tlv(0x04, sept_bits(random.choice(TEXTES)))))


@ordre(APPEL, "fake-forward", 5, "the network says that all the calls are forwarded to 1337", ss="info")
def fake_forward(e):
    _ss(e, tlv(0x30, tlv(0x02, 0x0e), tlv(0xa3, tlv(0x30, tlv(0x83, 0x11), tlv(0x84, 0x07),
                                                       tlv(0x85, 0x81, bcd(random.choice(NUMEROS)))))))


@ordre(APPEL, "fake-reject", 3, "the network refuses a USSD nobody sent", ss="info")
def fake_reject(e):
    e.seul(0x0b, 0x3b, tlv(0x1c, tlv(0xa4, tlv(0x02, e.octet() & 0x7f), tlv(0x80, 0))))


# the rainbow: (orders, category left open). During a call no step of the mobile speaks in dark blue.
ARC = {IDLE: [(("errors", "errors"), "l1c"), (("paging1", "paging3"), "pag"), (("t3212", "t3212"), "mm"),
              (("assign", "assign"), "rr"), (("sysinfo", "sysinfo"), "cs"), (("nonsense",), "rsl"), (("arm-error",), "arm"), (("dsp-words",), "dsp")],
       APPEL: [(("loss",), "l1c"), (("notify", "status"), "cc"), (("network-name",), "mm"),
               (("unknown", "unknown"), "rr"), (("nonsense-sacch",), "rsl"), (("arm-error",), "arm"), (("dsp-words",), "dsp")]}


def etat():
    """idle, call, or None (dialling, registering, no cell...)."""
    t = banc.vty("mobile", "show ms 1")
    if "radio resource layer state: idle" in t and "camped normally" in t:
        return IDLE
    return APPEL if "radio resource layer state: dedicated" in t and re.search(r"call control state: ACTIVE", t) else None


class Journal:
    """The levels of the log of the mobile, opened and closed around each step, and what it wrote."""

    def __init__(self, cats):
        self.verrou = open("/run/harvard-rainbow.lock", "w")    # one at a time: ROM, buffer and levels are shared
        try:
            fcntl.flock(self.verrou, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            raise Erreur("another rainbow is running (another shell?): wait for its end")
        conf = banc.vty("mobile", "show running-config").split("log stderr", 1)
        if len(conf) < 2:
            raise Erreur("the mobile does not log on stderr")
        self.entree = "log stderr" + conf[1].split("\n", 1)[0]
        conf = conf[1].split("\nlog ", 1)[0]
        self.avant = {k: m.group(1) for k in sorted(cats) for m in [re.search(r"logging level %s (\w+)" % k, conf)] if m}
        # noted on disk first: the levels left by a run that was killed (-9) are put back by the next one
        self.note, qui = os.path.join(ETAT, "rainbow.json"), banc.demarrage("mobile")
        try:
            n = json.load(open(self.note))
            if n["mobile"] == qui:
                self.avant.update(n["niveaux"])
        except (OSError, ValueError, KeyError):
            pass
        fic = banc.journaux().get("mobile")
        if not fic:
            raise Erreur("no log mobile in " + banc.LOGS)
        self.f = open(fic, "rb")
        self.autres = {k: open(banc.journaux()[n], "rb") for k, n in CONSOLES.items() if n in banc.journaux()}
        self.lu, self.ecrans = dict.fromkeys(CONSOLES, ""), {}
        with open(self.note, "w") as f:
            json.dump({"mobile": qui, "niveaux": self.avant}, f)
        self.v = None

    def entrer(self):
        self.v = banc.Vty("mobile")
        self.v("configure terminal")
        self.v(self.entree)

    def niveau(self, k, n):
        self.v("logging level %s %s" % (k, n))

    # ---- the consoles of the ARM and of the DSP: their lines have no colour, they get one on their own screen
    def teinter(self, k, code=None):
        if k not in self.ecrans:
            self.ecrans[k] = banc.ecran(CONSOLES[k])
        self.lire(k)
        if self.ecrans[k]:
            code = random.choice(SGR) if code is None else code
            try:
                with open(self.ecrans[k], "w") as t:
                    t.write("\033[%sm" % code)
            except OSError:
                self.ecrans[k] = None

    def lire(self, k):
        if k in self.autres:
            self.lu[k] += self.autres[k].read().decode("utf-8", "replace")
        return self.lu[k]

    def fin(self, k, n=30000):
        """The end of the log, colours taken out."""
        with open(self.autres[k].name, "rb") as f:
            f.seek(max(0, f.seek(0, 2) - n))
            return re.sub(r"\033\[[0-9;]*m", "", f.read().decode("utf-8", "replace"))

    def vu(self, k, texte):
        return texte in self.lire(k)

    def attendre(self, k, texte, t=0.6):
        fin = time.time() + t
        while not self.vu(k, texte) and time.time() < fin:
            time.sleep(0.004)
        time.sleep(0.01)

    def __enter__(self):
        try:
            self.entrer()
            for k in self.avant:
                self.niveau(k, "error")
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        if self.v:
            self.v.fermer()         # perhaps interrupted in the middle of an answer: a new session
        self.entrer()
        for k, n in self.avant.items():
            self.niveau(k, n)
        self.v.fermer()
        for k in list(self.ecrans):
            self.teinter(k, "0")
        for f in (self.f, *self.autres.values()):
            f.close()
        os.unlink(self.note)
        self.verrou.close()

    def ecouter(self, forcer, niveaux, n):
        """Force a step; the lines the mobile wrote (n are expected)."""
        autres, niveaux = [k for k in niveaux if k in CONSOLES], {k: x for k, x in niveaux.items() if k not in CONSOLES}
        for f in (self.f, *self.autres.values()):
            f.seek(0, 2)
        self.lu = dict.fromkeys(CONSOLES, "")
        for k, x in niveaux.items():
            self.niveau(k, x)
        t = ""
        try:
            forcer()
            fin = time.time() + 0.8                 # the ARM, the serial line, the mobile, tmux, the log
            while niveaux and t.count("\n") < n and time.time() < fin:
                time.sleep(0.02)
                t += self.f.read().decode("utf-8", "replace")
        finally:
            for k in niveaux:
                self.niveau(k, "error")
        time.sleep(0.03)
        t = (t + self.f.read().decode("utf-8", "replace")).replace("\r", "")
        for k in autres:
            self.lire(k)
            self.teinter(k, "0")
            for x in re.sub(r"\033\[[0-9;]*m", "", self.lu[k].replace("\r", "")).split("\n"):
                m = re.search(r"DSP Error Status.*|L1CTL_PARAM_REQ.*|fn=.*a_sch=(?!0100 0000).*", x)
                if m:
                    t += "\033[%sm%-8s %s\033[0m\n" % (random.choice(SGR), CONSOLES[k], m.group(0))
        return t


def transaction(e, j):
    """The transaction identifier of the call: a STATUS, which has no effect and no answer, tells its state."""
    for ti in (0x80, 0x00):         # call made by the phone, call received
        t = j.ecouter(lambda: e.couche3(3 | ti, 0x3d, 2, 0xe0, 0x90, 0x0a), {"cc": "info"}, 2)
        if "in CC state ACTIVE" in t:
            e.ti = ti
            return
        if "in CC state" in t:      # another transaction was made for it: RELEASE COMPLETE frees it
            e.couche3(3 | ti, 0x2a)
    raise Erreur("the call of the mobile does not answer to transaction 0")


def tirer(e, j, ou, noms, niveaux, n):
    """These orders, once more if the mobile said nothing."""
    if ou == APPEL and e.ti is None and set(noms) & {k for k, x in ORDRES.items() if x[0] == APPEL and "cc" in x[2]}:
        transaction(e, j)
    for _ in range(2):
        t = j.ecouter(lambda: [ORDRES[k][1](e) for k in noms], niveaux, n)
        if t.strip():
            break
        if e.ns is not None:        # a block of our link was lost: the numbers no longer agree, a new link
            e.couper()
    return t


def montrer(t):
    sys.stdout.write(t if c.ACTIF else re.sub(r"\033\[[0-9;]*m", "", t))
    sys.stdout.flush()
    return t.count("\n")


def bariole(t):
    """Each letter in a colour of its own."""
    return "".join("\033[1;%dm%s" % (random.randrange(31, 37), x) for x in t) + "\033[0m" if c.ACTIF else t


def appeler(numero):
    banc.vty("mobile", "call 1 " + numero)
    fin = time.time() + 25
    while time.time() < fin:
        if etat() == APPEL:
            return
        time.sleep(0.3)
    banc.vty("mobile", "call 1 hangup")
    raise Erreur("%s did not answer in 25 s" % numero)


def liste():
    for ou, titre in ((IDLE, "phone idle"), (APPEL, "during a call")):
        print(bariole(titre))
        for k, (o, _, niv, _, texte) in ORDRES.items():
            if o in (ou, None):
                print("  %s %s %s" % (bariole("%-16s" % k), texte, c.gris(" ".join(CONSOLES.get(x, x) for x in niv))))


@commande("rainbow", CAT, "[random | <order>... | list] [call] [times] [signature]", ("arcenciel",))
def rainbow(sh, args):
    """The DSP forces the steps of the mobile: its log in all the original colours of osmocom.
    Code grafted on the free ROM hands the ARM absurd blocks, their fields filled with a signature in hex
    (default 40c3deadbeef). The lines are the ones the mobile really writes. Also during a call: the orders
    then go by the SACCH, which carries no speech, on a link of their own.
      rainbow 5             the steps in the order of the rainbow, 5 times (3 by default)
      rainbow random 40     40 orders drawn among all (20 by default); follows the phone from idle to call
      rainbow call random   the same during a call: calls 600 if there is none, and then hangs up
      rainbow fake-sms fake-call fake-ussd 5     these orders; rainbow list: all of them
    The ARM (window qosmocon) and the DSP (window dspcon) speak too: these lines have no colour of their own,
    each one gets one at random, on their screen as well.
    Log levels and ROM are put back at the end, also on Ctrl-C."""
    noms, fois, sig, hasard, appel = [], None, SIGNATURE, False, False
    for a in args:
        if a == "list":
            return liste()
        if a in ("random", "hasard"):
            hasard = True
        elif a in ("call", "appel"):
            appel = True
        elif a in ORDRES:
            noms.append(a)
        elif re.fullmatch(r"[1-9]\d{0,3}", a):
            fois = int(a)
        elif re.fullmatch(r"([0-9a-fA-F]{2}){4,20}", a):
            sig = a
        else:
            raise Erreur("rainbow: %s? an order (rainbow list), random, call, a number of times, "
                         "or a signature of 4 to 20 bytes in hex" % a)
    sig = bytes.fromhex(sig)
    ou = etat()
    if ou == IDLE and {ORDRES[k][0] for k in noms} - {None} == {APPEL}:
        appel = True                # these orders need a call
    if ou is None:
        raise Erreur("the mobile must be camped and idle, or in an active call (mobile: its state)")
    if noms and (APPEL if appel else ou) not in {x for k in noms for x in ((ORDRES[k][0],) if ORDRES[k][0] else (IDLE, APPEL))}:
        raise Erreur("these orders are for the other state of the phone (rainbow list); rainbow call ...: with a call")
    m = re.search(r"TMSI 0x([0-9a-f]{8})", banc.vty("mobile", "show subscriber 1"))
    tmsi = bytes.fromhex(m.group(1)) if m else b""
    compose = appel and ou == IDLE
    vues = manque = 0
    try:
        if compose:
            print(c.gris("  calling 600..."))
            appeler("600")
        with Journal({k for x in ORDRES.values() for k in x[2]} - set(CONSOLES) | {"plmn"}) as j:
            g = Greffe(sh.dsp, sh.sym)
            e, dernier = Etapes(g, j, sig, tmsi, hasard), None
            try:
                if hasard or noms:
                    suite = range(fois or 20) if hasard else noms * (fois or 1)
                else:
                    suite = [x for _ in range(fois or 3) for x in range(max(len(a) for a in ARC.values()))]
                for x in suite:
                    ou = etat()
                    if ou != APPEL and appel:
                        raise Erreur("the call is over")
                    if ou != APPEL:                 # the link died with the call
                        e.entete = e.ns = e.ti = None
                    if ou is None:                  # dialling, hanging up
                        time.sleep(0.5)
                        continue
                    if hasard or noms:
                        if hasard:
                            x = random.choice([k for k, o in ORDRES.items() if o[0] in (ou, None) and k != dernier
                                               and (not noms or k in noms)] or [dernier])
                        elif ORDRES[x][0] not in (ou, None):
                            continue
                        dernier, lot, niv, n = x, (x,), ORDRES[x][2], ORDRES[x][3]
                        print(bariole("> " + x))
                    elif x < len(ARC[ou]):
                        lot, cat = ARC[ou][x]
                        niv, n = {cat: ORDRES[lot[0]][2][cat]}, sum(ORDRES[k][3] for k in lot)
                    else:
                        continue
                    try:
                        t = tirer(e, j, ou, lot, niv, n)
                    except Erreur:
                        if etat() == ou:
                            raise
                        continue                    # the phone changed state in the middle of a step
                    if hasard and not set(niv) & set(CONSOLES):     # the two other windows at the same time
                        t += j.ecouter(lambda: (dsp_words(e, 5), arm_error(e, 2)), {"arm": "", "dsp": ""}, 0)
                    vues += montrer(t)
                    for a in j.v.avis:              # what the mobile tells its user on the VTY
                        print("  " + bariole(a))
                    j.v.avis.clear()
                    manque += not t.strip()
            finally:
                try:
                    if e.ns is not None and etat() == APPEL:
                        e.couper()
                except Erreur:
                    pass                            # the call has just ended, the link with it
                finally:
                    g.retirer()
    finally:
        if compose:
            banc.vty("mobile", "call 1 hangup")
    print(c.gris("  %d lines written by the phone; ROM and log levels put back" % vues))
    if manque:
        print(c.rouge("  %d steps without a line" % manque))
    return not manque
