"""The bench around the DSP: osmo-all, its logs, the VTYs, the gdb console of the ARM."""
import glob
import os
import re
import socket
import subprocess
import time

from .vif import Erreur

LOGS = os.environ.get("OSMO_ALL_LOGS", "/tmp/osmo-all")
SESSION = os.environ.get("OSMO_ALL_SESSION", "osmo-all")
VTY = {"mobile": 4247, "bsc": 4242, "bts": 4241, "msc": 4254, "hlr": 4258, "mgw": 4243, "stp": 4239}
INVITE = rb"[\w()-]+[>#] ?$"
GDB = int(os.environ.get("GDB_TELNET", "44444"))


def _lire(s, motif, t):
    b, fin = b"", time.time() + t
    while time.time() < fin and not re.search(motif, b):
        s.settimeout(max(0.05, fin - time.time()))
        try:
            d = s.recv(65536)
        except socket.timeout:
            break
        if not d:
            break
        b += d
    return b


def _net(b):
    return re.sub(rb"\xff[\xfb-\xfe].|\xff\xfa.*?\xff\xf0", b"", b).decode("utf-8", "replace").replace("\r", "")


def vty(qui, commande):
    port = VTY.get(qui) or (int(qui) if qui.isdigit() else None)
    if not port:
        raise Erreur("VTY: %s, or a port" % ", ".join(VTY))
    try:
        s = socket.create_connection(("127.0.0.1", port), timeout=2)
    except OSError as e:
        raise Erreur("VTY of %s (port %d): %s" % (qui, port, e.strerror or e))
    with s:
        _lire(s, INVITE, 2)
        s.sendall(b"enable\r\n")
        _lire(s, INVITE, 2)
        s.sendall(commande.encode() + b"\r\n")
        t = _net(_lire(s, INVITE, 3))
    # the echo of the command first, the prompt last
    l = [x for x in t.split("\n")[1:] if not re.fullmatch(r"[\w()-]+[>#] ?", x)]
    return "\n".join(l).rstrip()


class Vty:
    """A VTY that stays open: v("command") waits for the prompt."""

    def __init__(self, qui):
        self.s = socket.create_connection(("127.0.0.1", VTY[qui]), timeout=2)
        self.avis = []
        _lire(self.s, INVITE, 2)
        self("enable")

    def __call__(self, commande):
        self.s.sendall(commande.encode() + b"\r\n")
        t = _net(_lire(self.s, INVITE, 3))
        m = re.search(r"% (Unknown command|Ambiguous command|Command incomplete|Invalid|There is no matched).*", t)
        if m:
            raise Erreur("VTY: %s: %s" % (commande, m.group(0)[2:].strip()))
        # what the mobile says to its user, whenever it wants: % Service response: ...
        self.avis += [x[2:].strip() for x in t.split("\n") if x.startswith("% ") and not x.startswith("% (MS")]
        return t

    def fermer(self):
        self.s.close()


def demarrage(nom):
    """"<pid> <start time>" of a program of the bench: the same run, even if a pid is reused."""
    p = subprocess.run(["pgrep", "-o", "-x", nom], capture_output=True, text=True).stdout.strip()
    if not p:
        raise Erreur("%s does not run" % nom)
    return p + " " + open("/proc/%s/stat" % p).read().rsplit(")", 1)[1].split()[19]


def ecran(nom):
    """The terminal of a window of osmo-all (dspcon, qosmocon, mobile...), None without it."""
    p = subprocess.run(["tmux", "list-panes", "-t", SESSION + ":" + nom, "-F", "#{pane_tty}"],
                       capture_output=True, text=True).stdout.split()
    return p[0] if p else None


def lacs():
    """The LAC the mobile decoded for its cells (VTY, show cell 1)."""
    return {int(m, 16) for m in re.findall(r"^\s*\d+[^|]*\|[^|]*\|[^|]*\|\s*0x([0-9a-fA-F]+)", vty("mobile", "show cell 1"), re.M)}


def cellule():
    """What the mobile believes (VTY, show ms): ({mcc, mnc, lac, ci} as text, or {} without a cell; registered and idle?)."""
    t = vty("mobile", "show ms 1")
    m = re.search(r"CGI=(\d+)-(\d+)-(\d+)-(\d+)", t)
    return (dict(zip(("mcc", "mnc", "lac", "ci"), m.groups())) if m else {},
            re.search(r"mobility management layer state: MM idle, normal service", t, re.I) is not None)


def cellule_reelle():
    """The identity the network gives to the cell (VTY of the BSC), as cellule() does; None without an answer."""
    try:
        r = re.search(r"MCC-MNC (\d+)-(\d+)", vty("bsc", "show network"))
        b = re.search(r"has CI (\d+) LAC (\d+)", vty("bsc", "show bts 0"))
    except Erreur:
        return None
    return {"mcc": r.group(1), "mnc": r.group(2), "lac": b.group(2), "ci": b.group(1)} if r and b else None


def gdb(commande, attente=90):
    """One command in the gdb of the ARM (telnet console of osmo-all), then the ARM runs again."""
    try:
        s = socket.create_connection(("127.0.0.1", GDB), timeout=5)
    except OSError:
        raise Erreur("nothing listens on port %d: osmo-all was started with no-gdb" % GDB)
    with s:
        if b"(gdb) " not in _lire(s, rb"\(gdb\) $", 20):
            raise Erreur("the gdb console does not answer (one telnet at a time)")
        s.sendall(b"\x03")
        _lire(s, rb"\(gdb\) $", 5)
        time.sleep(0.5)
        s.sendall(commande.encode() + b"\necho __FIN__\\n\n")
        t = _net(_lire(s, rb"\n__FIN__", attente))
        s.sendall(b"quit\n")
        time.sleep(0.3)
    l = [re.sub(r"^\(gdb\) ", "", x) for x in t.split("__FIN__")[0].split("\n")]
    return "\n".join(x for x in l if x.strip() not in ("echo", "(gdb)", commande) and not x.startswith("echo ")).strip()


def _tourne(nom):
    return subprocess.run(["pgrep", "-x", nom], capture_output=True).returncode == 0


def options(dsp):
    """The osmo-all options that give back the bench that runs now."""
    if os.environ.get("HARVARD_OSMO_ALL"):
        return os.environ["HARVARD_OSMO_ALL"].split()
    o = ["--rom-free" if dsp and "rom-libre" in " ".join(dsp.args) else "--rom-ti"]
    try:
        if re.search(r"encryption a5.* 1", vty("msc", "show running-config")):
            o.append("a51")
    except Erreur:
        pass
    o += [n for p, n in (("osmo-pcu", "gprs"), ("asterisk", "pbx")) if _tourne(p)]
    f = subprocess.run(["tmux", "list-windows", "-t", SESSION, "-F", "#W"], capture_output=True, text=True).stdout.split()
    if "magnetite" in f:
        o.append("magnetite")
    if f and "gdb" not in f:
        o.append("no-gdb")
    return o


def journaux():
    return {os.path.basename(f)[:-4]: f for f in sorted(glob.glob(LOGS + "/*.log"))}
