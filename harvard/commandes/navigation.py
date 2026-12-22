from .. import api, couleur as c
from ..shell import commande

CAT = "Navigation"
CARTE = [("P", [(0x0060, 0x27ff, "overlaid DARAM / API RAM (PMST.OVLY)"), (0x7000, 0xdfff, "PROM0"), (0xe000, 0xff7f, "PDROM"),
                (0xff80, 0xffff, "interrupt vectors (IPTR 1ff)"), (0x18000, 0x1ffff, "PROM1 (XPC 1)"),
                (0x28000, 0x2ffff, "PROM2 (XPC 2)"), (0x38000, 0x3ffff, "PROM3 (XPC 3)")]),
         ("D", [(0x0000, 0x001f, "registers of the core"), (0x0020, 0x005f, "peripheral registers"), (0x0060, 0x07ff, "DARAM"),
                (0x0800, 0x27ff, "API RAM, shared with the ARM"), (0x2800, 0x6fff, "data RAM"),
                (0x9000, 0xdfff, "DROM"), (0xe000, 0xffff, "PDROM")])]


@commande("select", CAT, "<P|D|address|name>", ("cd",))
def select(sh, args):
    """Choose the space and the address the next commands work on.
    select D ; select 1:8000 ; select boucle (a symbol of the free ROM) ; select d_task_d ; select pc"""
    t = args[0]
    if t.upper() in ("P", "D"):
        sh.espace, sh.adr = t.upper(), 0x7000 if t.upper() == "P" else 0x0800
    else:
        e, a = sh.adresse(t)
        sh.verifier(e, a)
        sh.espace, sh.adr = e, a


@commande("tree", CAT)
def tree(sh, args):
    """The memory map of the two spaces, with what is filled in the running DSP."""
    d = sh.dsp
    for e, zones in CARTE:
        print(c.bleu({"P": "P  program", "D": "D  data"}[e]))
        for a, b, n in zones:
            m = (d.prog if e == "P" else d.data)(a, b - a + 1)
            plein = sum(1 for x in m if x)
            j = round(10 * plein / len(m) + 0.49)
            print("  %s  %s %5.1f%%  %s" % (c.cyan("%x:%04x-%04x" % (a >> 16, a & 0xffff, b & 0xffff)),
                                           c.vert("#" * j) + c.gris("." * (10 - j)), 100 * plein / len(m), n))
            if a == 0x0800 and e == "D":
                for p, (x, l) in api.PAGES.items():
                    print("     %s  %s" % (c.cyan("%04x-%04x" % (x, x + l - 1)), c.jaune(p)))


@commande("symbols", CAT, "[pattern]", ("sym",))
def symbols(sh, args):
    """The symbols of the free ROM (rom.sym), and the fields of the API RAM, that contain the pattern."""
    sh.dsp_ou_rien()
    m = args[0].lower() if args else ""
    l = [("P", a, n) for a, n in sh.sym.code if m in n.lower()]
    l += [("D", a, n) for a, n in sorted(api.table().items()) if m in n.lower()]
    for e, a, n in l:
        print("    %s %s  %s" % (e, c.cyan("%04x" % a), n))
    print(c.gris("    %d symbols" % len(l)))
