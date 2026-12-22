import argparse
import os
import signal
import sys

from .shell import Shell
from . import commandes  # noqa: F401 (registers the commands)

VARS = ("HARVARD_DIR HARVARD_FRAPPE HARVARD_PAUSE HARVARD_OSMO_ALL HARVARD_DEBUG ROM_DIR ISA_TEST OBJDUMP GAS CARTE NO_COLOR OSMO_ALL_LOGS "
        "OSMO_ALL_SESSION GDB_TELNET PYTHONPATH PYTHONDONTWRITEBYTECODE TERM").split()


def main():
    p = argparse.ArgumentParser(prog="harvard.sh", description="Shell on the running Calypso DSP (c54x_exe --arm of osmo-all).")
    p.add_argument("-e", "--execute-command", action="append", default=[], metavar="CMD", help="run CMD, then exit (repeatable)")
    p.add_argument("--script", metavar="FILE", help="run a script (harvard/scripts/ or a file), then exit")
    p.add_argument("--noprompt", action="store_true", help="never interactive")
    p.add_argument("--pid", type=int, help="another c54x_exe --arm than the bench's")
    p.add_argument("--no-root", action="store_true", help="do not restart under sudo (offline commands, API RAM)")
    p.add_argument("commande", nargs=argparse.REMAINDER, help="one command and its arguments, then exit")
    a = p.parse_args()
    if a.commande and a.commande[0] in ("aide", "help"):
        a.no_root = True
    if os.getuid() != 0 and not a.no_root:
        env = ["%s=%s" % (v, os.environ[v]) for v in VARS if v in os.environ]
        sys.stdout.flush()
        try:
            os.execvp("sudo", ["sudo", "env"] + env + [sys.executable, "-m", "harvard"] + sys.argv[1:])
        except FileNotFoundError:
            sys.exit("harvard: root is needed, and sudo is missing (--no-root: without)")
    # killed or terminal closed: the same way out as Ctrl-C, so that what a command changed is put back
    for x in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(x, signal.default_int_handler)
    sh = Shell(a.pid)
    ok = True
    for l in a.execute_command:
        ok = sh.executer(l) and ok
    if a.script:
        ok = sh.executer("run_script " + a.script) and ok
    if a.commande:
        import shlex
        if a.commande == ["repl"] or a.commande == ["menu"]:
            sh.boucle()
        else:
            ok = sh.executer(shlex.join(a.commande) if a.commande[0][:1] != "!" else " ".join(a.commande)) and ok
    elif not (a.execute_command or a.script or a.noprompt):
        sh.boucle()
    sys.exit(0 if ok else 1)


try:
    main()
except BrokenPipeError:
    os.dup2(os.open(os.devnull, os.O_WRONLY), 1)
except KeyboardInterrupt:
    sys.exit(130)
