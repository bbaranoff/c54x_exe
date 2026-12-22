from .. import api, couleur as c
from ..outils import compte
from ..shell import commande
from ..vif import Erreur
from .memoire import update

CAT = "API RAM (ARM <-> DSP)"


@commande("api", CAT, "[name|page|address] [words]", ("d@",))
def lire_api(sh, args):
    """Read the API RAM with the names of its fields, decoded: api W0 ; api d_task_d ; api NDB ; api 0837 5"""
    t = args[0] if args else "W0"
    if t.upper() in api.PAGES:
        a, n = api.PAGES[t.upper()]
    else:
        e, a = sh.adresse(t)
        n = 8
    if len(args) > 1:
        n = compte(args[1])
    if not 0x800 <= a <= 0x2800 - n:
        raise Erreur("outside the API RAM (0800-27ff)")
    tab = api.table()
    for i, m in enumerate(sh.dsp.data(a, n)):
        nom = tab.get(a + i, "")
        print("  %-5s %s  %s  %-20s %s" % (c.jaune("%-5s" % api.page(a + i)), c.cyan("%04x" % (a + i)), c.mot(m), nom, c.vert(api.decoder(nom, m))))


@commande("api_write", CAT, "<name|address> <words...>", ("d@!",))
def ecrire_api(sh, args):
    """Write in the API RAM: the DSP and the ARM both see it at once."""
    e, a = sh.adresse(args[0])
    if not 0x800 <= a < 0x2800:
        raise Erreur("outside the API RAM (0800-27ff)")
    return update(sh, ["D:%x" % a] + args[1:])


@commande("fields", CAT, "[pattern]")
def fields(sh, args):
    """The named fields of the API RAM."""
    for a, n in sorted(api.table().items()):
        if not args or args[0].lower() in n:
            print("  %s %s  %s" % (c.jaune("%-5s" % api.page(a)), c.cyan("%04x" % a), n))
