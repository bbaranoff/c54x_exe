import os
import subprocess
import time

from .. import banc, couleur as c
from ..shell import ETAT, commande
from ..vif import Erreur

CAT = "Bench (osmo-all)"


@commande("statut", CAT, "", ("status",))
def statut(sh, args):
    """osmo-all status."""
    return subprocess.run(["osmo-all", "status"]).returncode == 0


@commande("vty", CAT, "<program> <command...>")
def vty(sh, args):
    """One command on a VTY of the bench: mobile, bsc, bts, msc, hlr, mgw, stp, or a port.
    vty mobile show ms 1 ; vty msc show subscriber all ; vty bsc show bts 0"""
    if len(args) < 2:
        raise Erreur("usage: vty <%s> <command>" % "|".join(banc.VTY))
    print(banc.vty(args[0], " ".join(args[1:])))


@commande("mobile", CAT)
def mobile(sh, args):
    """Where the phone is: service, cell, radio state."""
    print(banc.vty("mobile", "show ms 1"))


@commande("call", CAT, "[number]", ("appel",))
def call(sh, args):
    """The phone of the bench calls (default 600, the echo test); hangup ends it."""
    n = args[0] if args else "600"
    if not n.strip("+*#").isdigit():
        raise Erreur("invalid number")
    print(banc.vty("mobile", "call 1 " + n) or "  calling " + c.vert(n))


@commande("hangup", CAT)
def hangup(sh, args):
    """End the call of the phone."""
    print(banc.vty("mobile", "call 1 hangup") or "  hung up")


@commande("logs", CAT, "[name] [lines]")
def logs(sh, args):
    """The logs of osmo-all (/tmp/osmo-all): the list, or the end of one."""
    j = banc.journaux()
    if not args:
        for n, f in j.items():
            print("  %s %9d  %s" % (c.vert("%-12s" % n), os.path.getsize(f), f))
        return
    if args[0] not in j:
        raise Erreur("no log %s: %s" % (args[0], " ".join(j)))
    subprocess.run(["tail", "-n", str(int(args[1]) if len(args) > 1 else 20), j[args[0]]])


@commande("gdb", CAT, "<command...>")
def gdb(sh, args):
    """One command in the gdb of the ARM (the layer 1 firmware), which stops meanwhile: gdb fn ; gdb l1 ; gdb tasks"""
    if not args:
        raise Erreur("usage: gdb <command>")
    print(banc.gdb(" ".join(args)))


@commande("dit", CAT, "<text>")
def dit(sh, args):
    """Make the firmware of the ARM print a text (gdb: demo dit); it comes out in the log qosmocon."""
    if not args:
        raise Erreur("usage: dit <text>")
    print(banc.gdb("demo dit " + " ".join(args)))


@commande("options", CAT)
def options(sh, args):
    """The osmo-all options that ombre would restart the bench with."""
    print("  osmo-all " + " ".join(banc.options(sh.dsp_ou_rien())))


@commande("ombre", CAT, "[lac|off]")
def ombre(sh, args):
    """RESTART THE WHOLE BENCH with the SI3 LAC forced from the start (calls and registrations are lost).
    osmo-all stop, then osmo-all with the options of the running bench (see options), or HARVARD_OSMO_ALL."""
    n = args[0] if args else "777"
    if n != "off" and not (n.isdigit() and int(n) <= 0xffff):
        raise Erreur("usage: ombre [lac|off]")
    o = banc.options(sh.dsp_ou_rien())
    env = {k: v for k, v in os.environ.items() if not k.startswith("CALYPSO_SHADOW")}
    if n != "off":
        env["CALYPSO_SHADOW_LAC"] = n
    f = os.path.join(ETAT, "ombre.log")
    print("  osmo-all stop ; %sosmo-all %s   %s" % ("CALYPSO_SHADOW_LAC=%s " % n if n != "off" else "", " ".join(o), c.gris(f)))
    with open(f, "w") as j:
        subprocess.run(["osmo-all", "stop"], stdout=j, stderr=j, stdin=subprocess.DEVNULL)
        r = subprocess.run(["osmo-all"] + o, env=env, stdout=j, stderr=j, stdin=subprocess.DEVNULL).returncode
    if r:
        raise Erreur("osmo-all failed: see " + f)
    for _ in range(50):
        d = sh.dsp_ou_rien()
        if d and d.lac() == (-1 if n == "off" else int(n)):
            print(c.vert("  bench restarted, SI3 LAC " + n))
            return True
        time.sleep(1)
    raise Erreur("the DSP did not come back with this setting in 50 s: see " + f)
