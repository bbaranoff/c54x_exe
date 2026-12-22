import os
import struct
import time

from .. import couleur as c
from ..outils import afficher_code, afficher_mots, assembler, compte, desassembler, nombre
from ..shell import commande
from ..vif import Erreur

CAT = "Live DSP: program and data"


def lire(sh, e, a, n):
    sh.verifier(e, a, n)
    return sh.dsp.prog(a, n) if e == "P" else sh.dsp.data(a, n)


def cible(sh, args, defaut, espace=None):
    """[address] [count] -> space, address, count"""
    e, a = sh.adresse(args[0]) if args else (sh.espace, sh.adr)
    return espace or e, a, compte(args[1]) if len(args) > 1 else defaut


@commande("disasm", CAT, "[address] [words]", ("p", "u"))
def disasm(sh, args):
    """Disassemble the program memory of the running DSP (default: the selected address).
    disasm pc 12 ; disasm it_trame 40 ; disasm 1:8000"""
    if args or sh.espace == "P":
        ancien, sh.espace = sh.espace, "P"
        try:
            e, a, n = cible(sh, args, 24)
        finally:
            sh.espace = ancien
    else:
        raise Erreur("select P first, or give an address")
    r = sh.dsp.regs()
    pc = r["PC"] if r["XPC"] == a >> 16 else None
    afficher_code(desassembler(lire(sh, "P", a, n), a), sh.sym, pc, a >> 16)


@commande("read", CAT, "[address] [words]", ("x",))
def read(sh, args):
    """Read words in the running DSP, in the selected space (hex and text)."""
    e, a, n = cible(sh, args, 64)
    print(c.gris("  %s, c54x_exe pid %d" % (e, sh.dsp.pid)))
    afficher_mots(lire(sh, e, a, n), a)


@commande("d", CAT, "<address> [words]", ("drom",))
def d(sh, args):
    """Read the data memory of the running DSP, whatever the selected space."""
    e, a, n = cible(sh, args, 16, "D")
    afficher_mots(lire(sh, "D", a, n), a)


@commande("update", CAT, "<address> <words...>", ("w",))
def update(sh, args):
    """Write words in the running DSP (selected space, or P: / D:), then read them back.
    It changes the DSP of the bench at once: update D:0f00 1234 5678"""
    e, a = sh.adresse(args[0])
    m = [nombre(x) for x in args[1:]]
    if not m or max(m) > 0xffff:
        raise Erreur("usage: update <address> <16-bit hex words...>")
    avant = lire(sh, e, a, len(m))
    sh.dsp.ecrire_mots(e, a, m)
    apres = lire(sh, e, a, len(m))
    for i, (x, y, z) in enumerate(zip(avant, m, apres)):
        print("    %s:%s  %04x -> %s%s" % (e, c.cyan("%04x" % (a + i)), x, c.vert("%04x" % z),
                                          "" if y == z else c.rouge("  (the DSP wrote over it)")))


@commande("patch", CAT, "<address> <instruction>")
def patch(sh, args):
    """Assemble one instruction and write it in the program memory of the running DSP.
    patch P:9100 "LD #0x1234, A" - the words it replaces are shown: update puts them back."""
    e, a = sh.adresse(args[0])
    return update(sh, ["P:%x:%04x" % (a >> 16, a & 0xffff)] + ["%x" % m for m in assembler(" ".join(args[1:]))])


@commande("find", CAT, "<word...>")
def find(sh, args):
    """Search a sequence of words in the selected space (? = any word): find f073 ?"""
    mo = [None if x == "?" else nombre(x) for x in args]
    if not mo:
        raise Erreur("usage: find <hex words...>")
    m = lire(sh, sh.espace, 0, 0x40000 if sh.espace == "P" else 0x10000)
    k = 0
    for i in range(len(m) - len(mo) + 1):
        if all(x is None or m[i + j] == x for j, x in enumerate(mo)):
            k += 1
            if k <= 40:
                print("    %s:%s  %s" % (sh.espace, c.cyan("%x:%04x" % (i >> 16, i & 0xffff)), sh.sym.proche(i) if sh.espace == "P" else ""))
    print(c.gris("    %d found%s" % (k, ", the first 40 shown" if k > 40 else "")))


@commande("watch", CAT, "<address> [words] [seconds]")
def watch(sh, args):
    """Follow words of the running DSP: every change, with the frame number. Ctrl-C stops."""
    e, a = sh.adresse(args[0])
    n = compte(args[1]) if len(args) > 1 else 1
    fin = time.time() + (float(args[2]) if len(args) > 2 else 10)
    av, k = lire(sh, e, a, n), 0
    afficher_mots(av, a)
    while time.time() < fin and k < 200:
        m = lire(sh, e, a, n)
        if m != av:
            fn = sh.dsp.regs()["FN"]
            for i, (x, y) in enumerate(zip(av, m)):
                if x != y:
                    print("    fn=%-8d %s  %s -> %s" % (fn, c.cyan("%04x" % (a + i)), c.mot(x), c.jaune("%04x" % y)))
                    k += 1
            av = m
        time.sleep(0.002)
    print(c.gris("    %d changes" % k))


@commande("snap", CAT, "[name]")
def snap(sh, args):
    """Photograph the two memories of the running DSP; diff compares with it."""
    n = args[0] if args else "avant"
    sh.photos[n] = (time.time(), sh.dsp.prog(0, 0x40000), sh.dsp.data(0, 0x10000))
    print("  photo %s taken" % c.vert(n))


@commande("diff", CAT, "[name]")
def diff(sh, args):
    """What changed in the two memories since the photo (snap)."""
    n = args[0] if args else "avant"
    if n not in sh.photos:
        raise Erreur("no photo %s: snap %s first" % (n, n))
    t, p, d = sh.photos[n]
    for e, av, ap in (("P", p, sh.dsp.prog(0, 0x40000)), ("D", d, sh.dsp.data(0, 0x10000))):
        # P: the overlaid RAM is the data memory, already in D
        ch = [i for i in range(len(av)) if av[i] != ap[i] and (e == "D" or i & 0xffff >= 0x2800)]
        plages = []
        for i in ch:
            if plages and i - plages[-1][1] <= 8:
                plages[-1][1] = i
                plages[-1][2] += 1
            else:
                plages.append([i, i, 1])
        print("  %s: %s words changed in %.1f s, %d ranges" % (c.bleu(e), c.jaune(len(ch)), time.time() - t, len(plages)))
        for a, b, k in plages[:30]:
            print("    %s  %4d words  %04x -> %04x ..." % (c.cyan("%x:%04x-%04x" % (a >> 16, a & 0xffff, b & 0xffff)), k, av[a], ap[a]))
        if len(plages) > 30:
            print(c.gris("    ... %d more" % (len(plages) - 30)))


@commande("export", CAT, "<directory>")
def export(sh, args):
    """Write what the running DSP holds: program.bin, data.bin (little-endian words), regs.txt."""
    d = os.path.abspath(args[0])
    os.makedirs(d, exist_ok=True)
    fic = [os.path.join(d, x) for x in ("program.bin", "data.bin", "regs.txt")]
    if any(os.path.exists(f) for f in fic):
        raise Erreur("%s already holds an export: another directory" % d)
    for f, m in ((fic[0], sh.dsp.prog(0, 0x40000)), (fic[1], sh.dsp.data(0, 0x10000))):
        open(f, "wb").write(struct.pack("<%dH" % len(m), *m))
    open(fic[2], "w").write("".join("%s %x\n" % x for x in sh.dsp.regs().items()))
    print("  " + "\n  ".join(fic))


@commande("verify", CAT)
def verify(sh, args):
    """Compare the program memory of the process with the image files it was started with."""
    dos = sh.dsp.option("--rom-dir")
    if not dos:
        raise Erreur("the DSP was started without --rom-dir")
    print(c.gris("  " + dos))
    ok = True
    for f, a in (("PROM0", 0x7000), ("PROM1", 0x18000), ("PROM2", 0x28000), ("PROM3", 0x38000), ("PDROM", 0xe000)):
        try:
            b = open("%s/calypso_dsp.%s.bin" % (dos, f), "rb").read()
        except OSError:
            b = b""
        if not b:
            print("    %-6s %s" % (f, c.gris("empty")))
            continue
        x = struct.unpack("<%dH" % (len(b) // 2), b)
        y = sh.dsp.prog(a, len(x))
        dif = [i for i in range(len(x)) if x[i] != y[i]]
        ok = ok and not dif
        print("    %-6s %6d words  %s" % (f, len(x), c.rouge("%d differ, first at %04x" % (len(dif), (a + dif[0]) & 0xffff)) if dif else c.vert("identical")))
    return ok
