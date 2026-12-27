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


def _identite(sh, args, champ, nom, defaut, lire, texte):
    """lac, cell_id, mcc, mnc: one field of the identity of the cell. lire: text -> value written in the DSP;
    texte: this value -> what the mobile displays (show ms)."""
    d = sh.dsp
    dit = lambda v: "off" if v < 0 else texte(v)

    def vu(v):
        return banc.cellule()[0].get(champ) == texte(v)

    if args[:1] == ["off"]:
        avant = d.force(champ)
        # not in the middle of a location update: the ACCEPT would no longer be the one of the cell
        _attendre(lambda: banc.cellule()[1], 20)
        d.force(champ, -1)
        print("  %s no longer forced (it was %s)" % (nom, dit(avant)))
        return _retour(champ, texte(avant) if avant >= 0 else None)
    v = lire(args[0] if args else defaut)
    duree = args[1] if len(args) > 1 else None
    if duree not in (None, "keep"):
        try:
            duree = float(duree)
        except ValueError:
            raise Erreur("a number of seconds, or keep")
        if not 0 < duree < float("inf"):
            raise Erreur("a number of seconds above 0, or keep")
    if not d.coherent():
        print(c.rouge("  this c54x_exe writes SI3 only: the mobile will update its location in a loop.") + " Install the new one, restart the bench")
    avant = d.force(champ)
    if duree is None and vu(v):
        raise Erreur("the mobile already has %s %s: another value" % (nom, texte(v)))
    d.force(champ, v)
    print("  %s forced to %s in the DSP (it was %s)" % (nom, c.jaune(texte(v)), dit(avant))
          + (", until: %s off" % _commande(champ) if duree == "keep" else " for %g s" % duree if duree else ""))
    if duree == "keep":
        return True
    ok = False
    try:
        fin = time.time() + (duree or 40)
        while time.time() < fin:
            if not ok:
                cgi, repos = banc.cellule()
                if cgi.get(champ) == texte(v) and repos:
                    ok = True
                    print(c.vert("  the mobile is registered with %s %s" % (nom, texte(v))) + "  (VTY of the mobile, show ms)")
            if ok and not duree:
                break
            time.sleep(0.5)
        if not ok:
            print(c.rouge("  the mobile did not register with %s %s" % (nom, texte(v))))
            _attendre(lambda: banc.cellule()[1], 20)
        elif duree:
            _attendre(lambda: banc.cellule()[1], 20)
    finally:
        if d.vivant() and d.force(champ) == v:
            d.force(champ, avant)
            print("  setting restored")
    if avant < 0:
        _retour(champ, texte(v))
    return ok


def _commande(champ):
    return "cell_id" if champ == "ci" else champ


def _retour(champ, ancien):
    """The mobile reads the BCCH again, sees the real cell and registers once; without it, say how to get out."""
    if ancien is None:
        return True

    def revenu():
        cgi, repos = banc.cellule()
        return repos and champ in cgi and cgi[champ] != ancien

    if _attendre(revenu, 60):
        print(c.vert("  the mobile is back on the real cell: %s" % "-".join(banc.cellule()[0].values())))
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
    if not (t.isascii() and t.isdigit() and len(t) == 3):
        raise Erreur("a MCC has 3 digits: 208")
    return int(t)


def _mnc(t):
    if not (t.isascii() and t.isdigit() and len(t) in (2, 3)):
        raise Erreur("a MNC has 2 or 3 digits: 01, 410")
    return int(t) + (1000 if len(t) == 3 else 0)


@commande("lac", CAT, "[lac] [seconds|keep] | off")
def lac(sh, args):
    """Change the LAC of the cell in what the DSP hands to the ARM (SI3, SI4, SI6, LOCATION UPDATING ACCEPT).
    Alone: until the mobile is registered with it, then the real one comes back. seconds: for that long.
    keep: until lac off (or the end of this c54x_exe: nothing is saved). The network does not change."""
    return _identite(sh, args, "lac", "LAC", "777", _entier("a LAC", 0xffff), str)


@commande("cell_id", CAT, "[cell_id] [seconds|keep] | off", alias=("ci",))
def cell_id(sh, args):
    """Change the cell id (SI3, SI6), as lac does for the LAC."""
    return _identite(sh, args, "ci", "cell id", "777", _entier("a cell id", 0xffff), str)


@commande("mcc", CAT, "[mcc] [seconds|keep] | off")
def mcc(sh, args):
    """Change the MCC, 3 digits (default 208), as lac does for the LAC. The mobile sees another country: it may
    have to select this network, and it can lose the service for a while."""
    return _identite(sh, args, "mcc", "MCC", "208", _mcc, lambda v: "%03d" % v)


@commande("mnc", CAT, "[mnc] [seconds|keep] | off")
def mnc(sh, args):
    """Change the MNC, 2 or 3 digits (default 77), as lac does for the LAC. The mobile sees another operator: it may
    have to select this network, and it can lose the service for a while."""
    return _identite(sh, args, "mnc", "MNC", "77", _mnc, lambda v: "%03d" % (v - 1000) if v >= 1000 else "%02d" % v)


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
