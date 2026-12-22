import collections
import time

from .. import api, couleur as c
from ..outils import afficher_code, desassembler
from ..shell import commande
from ..vif import IRQ

CAT = "Live DSP: state"
ST0 = [(12, "TC"), (11, "C"), (10, "OVA"), (9, "OVB")]
ST1 = [(15, "BRAF"), (14, "CPL"), (13, "XF"), (12, "HM"), (11, "INTM"), (9, "OVM"), (8, "SXM"), (7, "C16"), (6, "FRCT"), (5, "CMPT")]
PMST = [(6, "MP/MC"), (5, "OVLY"), (4, "AVIS"), (3, "DROM"), (2, "CLKOFF"), (1, "SMUL"), (0, "SST")]


def montrer(sh, r, av=None):
    def v(n, l):
        t = "%0*x" % (l, r[n])
        return c.jaune(t) if av and av[n] != r[n] else c.gris(t) if r[n] == 0 else t
    print("  PC %s:%s %s  %s  fn %d  insn %d" % (v("XPC", 1), c.rouge("%04x" % r["PC"]), c.bleu(sh.sym.proche(r["PC"]) or "?"),
                                              c.gris("IDLE") if r["IDLE"] else c.vert("RUNNING"), r["FN"], r["INSN_COUNT"]))
    print("  A  %s   B  %s   T  %s   TRN %s   SP %s" % (v("A", 10), v("B", 10), v("T", 4), v("TRN", 4), v("SP", 4)))
    print("  " + "  ".join("%s %s" % (c.cyan("AR%d" % i), v("AR%d" % i, 4)) for i in range(8)))
    print("  ST0 %s  ST1 %s  PMST %s  IMR %s  IFR %s  BK %s  BRC %s  RSA %s  REA %s" % tuple(
        v(n, 4) for n in "ST0 ST1 PMST IMR IFR BK BRC RSA REA".split()))
    fl = [n for b, n in ST0 if r["ST0"] >> b & 1] + [n for b, n in ST1 if r["ST1"] >> b & 1] + [n for b, n in PMST if r["PMST"] >> b & 1]
    print("  ARP %d  DP %03x  ASM %02x  %s" % (r["ST0"] >> 13, r["ST0"] & 0x1ff, r["ST1"] & 0x1f, c.magenta(" ".join(fl))))


@commande("regs", CAT, "", ("r",))
def regs(sh, args):
    """The registers of the running DSP, read without stopping it."""
    montrer(sh, sh.dsp.regs())


@commande("dsp", CAT)
def dsp(sh, args):
    """Everything at a glance: registers, code at PC, armed interrupts, tasks."""
    r = sh.dsp.regs()
    print(c.gras("c54x_exe pid %d%s" % (sh.dsp.pid, c.rouge("  PAUSED") if sh.dsp.en_pause() else "")))
    montrer(sh, r)
    print(c.gras("code at PC"))
    afficher_code(desassembler(sh.dsp.prog(r["XPC"] << 16 | r["PC"], 6), r["PC"]), sh.sym, r["PC"], r["XPC"])
    print(c.gras("armed interrupts"))
    irq(sh, [])
    print(c.gras("tasks"))
    tasks(sh, [])


@commande("irq", CAT)
def irq(sh, args):
    """The armed interrupts (IMR), pending ones (IFR), and where their vector goes."""
    r = sh.dsp.regs()
    base = r["PMST"] & 0xff80
    for b in range(16):
        if r["IMR"] >> b & 1:
            a = base + (b + 16) * 4
            l = desassembler(sh.dsp.prog(a, 4), a)[0]
            v = l[2].split()[-1]
            s = sh.sym.proche(int(v, 16)) if v.startswith("0x") else ""
            print("  bit %2d  vector %s  %-14s %s %s%s" % (b, c.cyan("%04x" % a), IRQ.get(b, "?"), c.insn(l[2]), c.bleu(s),
                                                         c.rouge("  PENDING") if r["IFR"] >> b & 1 else ""))


@commande("stack", CAT, "[words]")
def stack(sh, args):
    """The stack of the running DSP; words that look like return addresses get their symbol."""
    sp = sh.dsp.regs()["SP"]
    n = min(int(args[0], 0) if args else 12, 0x10000 - sp)
    for i, m in enumerate(sh.dsp.data(sp, n)):
        print("  %s %s  %s  %s" % (c.rouge("SP") if i == 0 else "  ", c.cyan("%04x" % (sp + i)), c.mot(m), c.bleu(sh.sym.proche(m, 0x80))))


@commande("tasks", CAT)
def tasks(sh, args):
    """The tasks the ARM asks for, in the two write pages."""
    for p in ("W0", "W1"):
        a = api.PAGES[p][0]
        m = sh.dsp.data(a, 17)
        t = api.table()
        print("  %s  %s" % (c.jaune(p), "  ".join(
            "%s %s" % (n, c.gris("none") if m[x - a] == 0 else c.vert(api.decoder(n, m[x - a])))
            for x, n in sorted(t.items()) if a <= x < a + 17 and n.startswith("d_task"))))


@commande("stats", CAT, "[seconds]")
def stats(sh, args):
    """Measure the rhythm: frames and instructions per second (a GSM cell: 216.7 frames/s)."""
    s = float(args[0]) if args else 1.0
    t, a = time.monotonic(), sh.dsp.regs()
    time.sleep(s)
    b = sh.dsp.regs()
    t = time.monotonic() - t
    f, i = (b["FN"] - a["FN"]) / t, ((b["INSN_COUNT"] - a["INSN_COUNT"]) & 0xffffffff) / t
    print("  %s frames/s (%.0f%% of real time)   %.2f Minsn/s   %.0f insn/frame" % (c.vert("%.1f" % f), 100 * f / 216.68, i / 1e6, i / f if f else 0))


@commande("prof", CAT, "[seconds]", ("top",))
def prof(sh, args):
    """Where the DSP spends its instructions: samples of the last executed PC, by routine.
    Samples in IDLE are counted apart. A sampling profile: rare routines can be missed."""
    fin = time.time() + (float(args[0]) if args else 2)
    d, k, n, idle = sh.dsp, collections.Counter(), 0, 0
    while time.time() < fin:
        n += 1
        if d.champ("idle"):
            idle += 1
        else:
            pc = d.champ("last_exec_pc")
            k[(sh.sym.proche(pc) or "%03x0" % (pc >> 4)).split("+")[0]] += 1
    tot = sum(k.values())
    print("  %d samples, %s in IDLE" % (n, c.gris("%.1f%%" % (100 * idle / n))))
    for s, x in k.most_common(20):
        p = 100 * x / tot
        print("  %5.1f%%  %s %s" % (p, c.vert("#" * max(1, round(p / 2.5))), s))


@commande("hist", CAT, "[seconds]")
def hist(sh, args):
    """The tasks seen in the write pages, over some seconds."""
    fin, k = time.time() + (float(args[0]) if args else 3), collections.Counter()
    champs = [(x, n) for x, n in sorted(api.table().items()) if n.startswith("d_task") and x < 0x0828]
    while time.time() < fin:
        m = sh.dsp.data(0x0800, 40)
        for x, n in champs:
            if m[x - 0x800]:
                k[n + "  " + api.decoder(n, m[x - 0x800])] += 1
        time.sleep(0.001)
    for s, x in k.most_common(15):
        print("  %6d  %s" % (x, s))
    if not k:
        print(c.gris("  no task"))
