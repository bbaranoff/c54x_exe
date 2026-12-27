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


@commande("lac", CAT, "[lac] [seconds|keep] | off")
def lac(sh, args):
    """Change the LAC of the SI3 the DSP hands to the ARM until the mobile decodes it, then put it back.
    The mobile sees another location area: it may update its location or lose the cell for a while.
    keep: stay forced, without a restart, until lac off (or the end of this c54x_exe: nothing is saved)."""
    d = sh.dsp
    if args and args[0] == "off":
        avant = d.lac()
        d.lac(-1)
        print("  SI3 LAC no longer forced" + (" (it was %d)" % avant if avant >= 0 else ": it was already off"))
        return True
    v = int(args[0], 0) if args else 777
    if not 0 <= v <= 0xffff:
        raise Erreur("a LAC is 16 bits")
    if args[1:] == ["keep"]:
        avant = d.lac()
        d.lac(v)
        print("  SI3 LAC forced to %s in the DSP (it was %s), kept until: lac off" % (c.jaune(v), "off" if avant < 0 else avant))
        return True
    fin = time.time() + (float(args[1]) if len(args) > 1 else 20)
    if v in banc.lacs():
        raise Erreur("the mobile already has LAC %d: another value" % v)
    avant = d.lac()
    print("  SI3 LAC forced to %s in the DSP (it was %s)" % (c.jaune(v), "off" if avant < 0 else avant))
    d.lac(v)
    try:
        while time.time() < fin:
            if v in banc.lacs():
                print(c.vert("  the mobile decoded LAC %d" % v) + "  (VTY of the mobile, show cell 1)")
                return True
            time.sleep(0.5)
        print(c.rouge("  the mobile did not decode LAC %d (does it read the BCCH?)" % v))
        return False
    finally:
        if d.vivant() and d.lac() == v:
            d.lac(avant)
            print("  setting restored")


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
