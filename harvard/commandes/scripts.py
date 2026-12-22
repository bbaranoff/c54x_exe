import os
import time

from .. import couleur as c
from ..shell import SCRIPTS, commande

CAT = "Scripts and shell"


@commande("help", CAT, "[command]", ("aide", "?", "menu"))
def aide(sh, args):
    """The commands by category, or the details of one."""
    sh.aide(args[0] if args else None)


@commande("scripts", CAT)
def liste(sh, args):
    """The scripts of harvard/scripts/, with their first line."""
    for f in sorted(os.listdir(SCRIPTS)):
        if f.endswith(".harvard"):
            print("  %s %s" % (c.vert("%-14s" % f[:-8]), open(os.path.join(SCRIPTS, f)).readline().lstrip("# ").rstrip()))


@commande("run_script", CAT, "<script> [arguments]", ("script",))
def run_script(sh, args):
    """Run a script: one command per line, # comments, $1 or ${1:-default}; it stops at the first failure."""
    return sh.script(args[0], args[1:])


@commande("repeat", CAT, "<times> <command...>")
def repeat(sh, args):
    """Repeat a command, one second apart: repeat 5 regs"""
    import shlex
    for i in range(int(args[0], 0)):
        if i:
            time.sleep(1)
        if not sh.executer(shlex.join(args[1:])):
            return False


@commande("try", CAT, "<command...>")
def essayer(sh, args):
    """Run a command; a failure does not stop the script."""
    import shlex
    sh.executer(shlex.join(args))


@commande("sleep", CAT, "<seconds>")
def sleep(sh, args):
    """Wait."""
    time.sleep(float(args[0]))


@commande("echo", CAT, "<text>")
def echo(sh, args):
    """Print a title (for scripts)."""
    print("\n" + c.gras("== " + " ".join(args)))


@commande("source", CAT)
def source(sh, args):
    """Which c54x_exe is read, and the ROM it runs."""
    d = sh.dsp
    print("  %s pid %d, ROM %s, %d symbols" % (c.vert("c54x_exe"), d.pid, d.option("--rom-dir") or "?", len(sh.sym.code)))


@commande("quit", CAT, "", ("q", "exit"))
def quitter(sh, args):
    """Leave (a paused DSP is resumed)."""
    d = sh.dsp_ou_rien()
    if d and d.en_pause():
        d.reprise()
        print("  DSP resumed")
    sh.fin = True
