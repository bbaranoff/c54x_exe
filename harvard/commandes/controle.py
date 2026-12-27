import time

from .. import banc, couleur as c
from ..shell import commande
from ..vif import Erreur
from .etat import montrer

CAT = "Live DSP: control"


@commande("stop", CAT)
def stop(sh, args):
    """Pause the running DSP at a frame boundary (SIGUSR1); the ARM waits: the whole phone stops.
    A long pause makes the mobile lose the cell. go resumes."""
    if sh.dsp.en_pause():
        raise Erreur("already paused: go")
    sh.dsp.pause()
    print(c.rouge("  PAUSED") + "  (go: resume)")
    montrer(sh, sh.dsp.regs())


@commande("go", CAT)
def go(sh, args):
    """Resume the DSP after stop."""
    if not sh.dsp.en_pause():
        raise Erreur("no pause in progress")
    a = sh.dsp.regs()
    sh.dsp.reprise()
    time.sleep(0.3)
    b = sh.dsp.regs()
    print(c.vert("  RUNNING") + "  0.3 s later: +%d frames, +%d instructions" % (b["FN"] - a["FN"], (b["INSN_COUNT"] - a["INSN_COUNT"]) & 0xffffffff))


@commande("pause", CAT, "[seconds]")
def pause(sh, args):
    """stop, wait (default 1.5 s: the voice cuts out audibly), go."""
    s = float(args[0]) if args else 1.5
    stop(sh, [])
    try:
        time.sleep(s)
    finally:
        go(sh, [])


def _attendre(test, secondes):
    fin = time.time() + secondes
    while True:
        if test():
            return True
        if time.time() >= fin:
            return False
        time.sleep(0.5)


TEXTE = {"mcc": lambda v: "%03d" % v, "mnc": lambda v: "%03d" % (v - 1000) if v >= 1000 else "%02d" % v, "lac": str, "ci": str}


def _dit(vals):
    """{field: value in the DSP} -> what the mobile displays, joined as in a CGI; -1: off."""
    if all(v < 0 for v in vals.values()):
        return "off"
    return "-".join("off" if v < 0 else TEXTE[k](v) for k, v in vals.items())


def _identite(sh, nom, cmd, vals, duree=None):
    """lac, cell_id, mcc, mnc, cgi: forces fields of the identity of the cell. vals: {field: value written in the DSP},
    in the order of a CGI; all -1: off. duree: None (until the mobile is registered with them), seconds, or keep."""
    d = sh.dsp
    avant = {k: d.force(k) for k in vals}

    def ecrire(x):
        for k, v in x.items():
            d.force(k, v)

    if all(v < 0 for v in vals.values()):
        # not in the middle of a location update: the ACCEPT would no longer be the one of the cell
        _attendre(lambda: banc.cellule()[1], 20)
        ecrire(vals)
        print("  %s no longer forced (it was %s)" % (nom, _dit(avant)))
        return _retour(avant)
    if duree not in (None, "keep"):
        try:
            duree = float(duree)
        except ValueError:
            raise Erreur("a number of seconds, or keep")
        if not 0 < duree < float("inf"):
            raise Erreur("a number of seconds above 0, or keep")

    def vu(cgi):
        return all(cgi.get(k) == TEXTE[k](v) for k, v in vals.items())

    if not d.coherent():
        print(c.rouge("  this c54x_exe writes SI3 only: the mobile will update its location in a loop.") + " Install the new one, restart the bench")
    if duree is None and vu(banc.cellule()[0]):
        raise Erreur("the mobile already has %s %s: another value" % (nom, _dit(vals)))
    ecrire(vals)
    print("  %s forced to %s in the DSP (it was %s)" % (nom, c.jaune(_dit(vals)), _dit(avant))
          + (", until: %s off" % cmd if duree == "keep" else " for %g s" % duree if duree else ""))
    if duree == "keep":
        return True
    ok = False
    try:
        fin = time.time() + (duree or 40)
        while time.time() < fin:
            if not ok:
                cgi, repos = banc.cellule()
                if vu(cgi) and repos:
                    ok = True
                    print(c.vert("  the mobile is registered with %s %s" % (nom, _dit(vals))) + "  (VTY of the mobile, show ms)")
            if ok and not duree:
                break
            time.sleep(0.5)
        if not ok:
            print(c.rouge("  the mobile did not register with %s %s" % (nom, _dit(vals))))
        if not ok or duree:
            _attendre(lambda: banc.cellule()[1], 20)
    finally:
        if d.vivant() and all(d.force(k) == v for k, v in vals.items()):
            ecrire(avant)
            print("  setting restored")
    _retour({k: v for k, v in vals.items() if avant[k] < 0})
    return ok


def _retour(anciens):
    """The mobile reads the BCCH again, sees the real cell and registers once; without it, say how to get out.
    anciens: the fields that are no longer forced, with the value they had."""
    anciens = {k: v for k, v in anciens.items() if v >= 0}
    if not anciens:
        return True
    vue, reel = {}, banc.cellule_reelle()

    def revenu():
        cgi, repos = banc.cellule()
        vue.update(cgi)
        return repos and bool(cgi) and all(cgi[k] == reel[k] if reel else cgi[k] != TEXTE[k](v) for k, v in anciens.items())

    if _attendre(revenu, 60):
        print(c.vert("  the mobile is back on the real cell: %s" % "-".join(vue.values())))
        return True
    print(c.rouge("  the mobile is not back after 60 s") + ": in its VTY (telnet 127.0.0.1 4247), enable, configure terminal, ms 1, shutdown, no shutdown")
    return False


def _entier(nom, bits):
    def lire(t):
        try:
            v = int(t, 0)
        except ValueError:
            raise Erreur("%s: a number, 0 to %d" % (nom, bits))
        if not 0 <= v <= bits:
            raise Erreur("%s: 0 to %d" % (nom, bits))
        return v
    return lire


def _mcc(t):
    if not (t.isascii() and t.isdigit() and len(t) <= 3):
        raise Erreur("a MCC has 3 digits at most: 208, 1 for 001")
    return int(t)


def _mnc(t):
    if not (t.isascii() and t.isdigit() and len(t) <= 3):
        raise Erreur("a MNC has 3 digits at most: 410, 01, 1 for 01")
    return int(t) + (1000 if len(t) == 3 else 0)


def _un(sh, args, champ, nom, cmd, defaut, lire):
    if len(args) > 2:
        raise Erreur("usage: %s [value] [seconds|keep] | off" % cmd)
    v = -1 if args[:1] == ["off"] else lire(args[0] if args else defaut)
    return _identite(sh, nom, cmd, {champ: v}, args[1] if len(args) > 1 else None)


_lac, _ci = _entier("a LAC", 0xffff), _entier("a cell id", 0xffff)


@commande("lac", CAT, "[lac] [seconds|keep] | off")
def lac(sh, args):
    """Change the LAC of the cell in what the DSP hands to the ARM (SI3, SI4, SI6, LOCATION UPDATING ACCEPT).
    Alone: until the mobile is registered with it, then the real one comes back. seconds: for that long.
    keep: until lac off (or the end of this c54x_exe: nothing is saved). The network does not change."""
    return _un(sh, args, "lac", "LAC", "lac", "777", _lac)


@commande("cell_id", CAT, "[cell_id] [seconds|keep] | off", alias=("ci",))
def cell_id(sh, args):
    """Change the cell id (SI3, SI6), as lac does for the LAC."""
    return _un(sh, args, "ci", "cell id", "cell_id", "777", _ci)


@commande("mcc", CAT, "[mcc] [seconds|keep] | off")
def mcc(sh, args):
    """Change the MCC (default 208; 1 is 001), as lac does for the LAC. The mobile sees another country: it may
    have to select this network, and it can lose the service for a while."""
    return _un(sh, args, "mcc", "MCC", "mcc", "208", _mcc)


@commande("mnc", CAT, "[mnc] [seconds|keep] | off")
def mnc(sh, args):
    """Change the MNC (default 77; 1 is 01, 001 has 3 digits), as lac does for the LAC. The mobile sees another operator: it may
    have to select this network, and it can lose the service for a while."""
    return _un(sh, args, "mnc", "MNC", "mnc", "77", _mnc)


@commande("cgi", CAT, "[mcc mnc lac cell_id | mcc-mnc-lac-cell_id] [seconds|keep] | off")
def cgi(sh, args):
    """Change MCC, MNC, LAC and cell id at once, as lac does for the LAC: cgi 001 01 777 6001, cgi 001-01-777-6001
    or CGI=001-01-777-6001; zeros are added on the left: cgi 1 1 777 6001. off: none of the four is forced any more. Alone: the cell of the mobile, the real one."""
    if not args:
        d, x = sh.dsp, banc.cellule()
        print("  the mobile: %s%s" % ("-".join(x[0].values()) or "no cell", "" if x[1] else "  (not registered, or busy)"))
        print("  the network: %s" % "-".join((banc.cellule_reelle() or {"": "the BSC does not answer"}).values()))
        print("  forced in the DSP: %s" % _dit({k: d.force(k) for k in TEXTE}))
        return True
    if args == ["off"]:
        return _identite(sh, "CGI", "cgi", dict.fromkeys(TEXTE, -1))
    m = args[0].split("-") if "-" in args[0] else args[:4]
    reste = args[1:] if "-" in args[0] else args[4:]
    if len(m) != 4 or len(reste) > 1:
        raise Erreur("a CGI is mcc mnc lac cell_id: cgi 001 01 777 6001 [seconds|keep], or cgi off")
    dec = lambda f, t: f(t.lstrip("0") or "0") if t.isdigit() else f(t)      # 0001: decimal, as displayed
    return _identite(sh, "CGI", "cgi", {"mcc": _mcc(m[0]), "mnc": _mnc(m[1]), "lac": dec(_lac, m[2]), "ci": dec(_ci, m[3])},
                     reste[0] if reste else None)


@commande("sb", CAT, "[word0] [word1] [seconds]")
def sb(sh, args):
    """Write over a_sch, the decoded SCH the ARM reads (default 40c3 2026, 1.2 s). The mobile may lose sync."""
    m = [int(x, 16) for x in args[:2]] or [0x40c3, 0x2026]
    fin = time.time() + (float(args[2]) if len(args) > 2 else 1.2)
    e, a = "D", 0x0837
    print("  before: " + " ".join("%04x" % x for x in sh.dsp.data(a, 2)))
    while time.time() < fin:
        sh.dsp.ecrire_mots(e, a, m)
    print("  during: " + c.jaune(" ".join("%04x" % x for x in sh.dsp.data(a, 2))))


@commande("si3", CAT, "[cell_id] [seconds]")
def si3(sh, args):
    """Relabel the cell_id of every SI3 that goes through a_cd (default 777, 1.5 s)."""
    v = int(args[0], 0) if args else 777
    if not 0 <= v <= 0xffff:
        raise Erreur("a cell_id is 16 bits")
    fin, n, vu = time.time() + (float(args[1]) if len(args) > 1 else 1.5), 0, None
    while time.time() < fin:
        a, b = sh.dsp.data(0x09d6, 2)
        if a & 0xff == 0x1b:
            ancien = (a >> 8) << 8 | b & 0xff
            if ancien != v:
                vu = vu if vu is not None else ancien
                sh.dsp.ecrire_mots("D", 0x09d6, [a & 0xff | v >> 8 << 8, b & 0xff00 | v & 0xff])
                n += 1
    print("  %s SI3 relabelled%s" % (c.jaune(n), " (cell_id was %d)" % vu if n else ": none seen, the mobile must be reading the BCCH"))
    return n > 0
