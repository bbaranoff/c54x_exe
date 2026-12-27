"""The shell: selected address, command registry, help by category, scripts - the shape of pySim-shell."""
import difflib
import os
import re
import shlex
import subprocess
import sys
import time

from . import api, couleur as c, vif
from .outils import Symboles, nombre
from .vif import Erreur

COMMANDES = {}      # name -> (function, category, usage, help)
ALIAS = {}
CATEGORIES = ["Navigation", "Live DSP: program and data", "Live DSP: state", "Live DSP: control", "API RAM (ARM <-> DSP)",
              "Bench (osmo-all)", "Offline: one instruction at a time", "Scripts and shell"]
SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts")
ETAT = os.environ.get("HARVARD_DIR") or os.path.join(
    os.environ.get("XDG_STATE_HOME") or os.path.expanduser("~/.local/state"), "harvard-c54x")


def commande(nom, categorie, usage="", alias=()):
    """Registers a command: function(sh, args), its docstring is the help."""
    def deco(f):
        COMMANDES[nom] = (f, categorie, usage, (f.__doc__ or "").strip())
        for a in alias:
            ALIAS[a] = nom
        return f
    return deco


class Shell:
    def __init__(self, pid=None, dsp=True):
        self.pid_voulu, self.sans_dsp = pid, not dsp
        self._dsp = None
        self.espace, self.adr = "P", 0x7000
        self.sym = Symboles(None)
        self.photos = {}
        self.profondeur = 0
        self.fin = False
        os.makedirs(ETAT, exist_ok=True)
        try:
            self.dsp
        except Erreur:
            pass

    @property
    def dsp(self):
        """The running DSP; found again by itself when the bench has restarted."""
        if self._dsp and self._dsp.vivant():
            return self._dsp
        self._dsp = None
        p = None if self.sans_dsp else vif.trouver(self.pid_voulu)
        if not p:
            raise Erreur("no c54x_exe --arm is running: start the bench with osmo-all (offline commands: help pas)")
        self._dsp = vif.Dsp(p)
        self.sym = Symboles(self._dsp.option("--rom-dir"))
        return self._dsp

    def dsp_ou_rien(self):
        try:
            return self.dsp
        except Erreur:
            return None

    # ---- addresses: 7020, 1:8000, boucle, boucle+4, d_task_d, W0, P:7020, D:0800, pc, sp
    def adresse(self, t):
        """(space, address); the space is the selected one unless the text says otherwise."""
        m = re.match(r"^([PDpd]):(.+)$", t)
        if m:
            return m.group(1).upper(), self.adresse(m.group(2))[1]
        if t.upper() in api.PAGES:
            return "D", api.PAGES[t.upper()][0]
        m = re.match(r"^([A-Za-z_][\w\[\]]*)(?:\+([0-9a-fA-F]+))?$", t)
        if m:
            nom, d = m.group(1), int(m.group(2) or "0", 16)
            if nom in self.sym.par_nom:
                return "P", self.sym.par_nom[nom] + d
            if nom.lower() == "pc":
                r = self.dsp.regs()
                return "P", (r["XPC"] << 16 | r["PC"]) + d
            if re.fullmatch(r"(?i)sp|ar[0-7]", nom):
                return "D", self.dsp.regs()[nom.upper()] + d
            for a, n in sorted(api.table().items()):
                if n == nom or n.split("[")[0] == nom:
                    return "D", a + d
        try:
            return self.espace, nombre(t)
        except Erreur:
            noms = list(self.sym.par_nom) + list(api.table().values())
            p = difflib.get_close_matches(t, noms, 3)
            raise Erreur("unknown address or symbol: %s%s" % (t, " (close: %s)" % ", ".join(p) if p else ""))

    def verifier(self, e, a, n=1):
        if not (0 <= a and a + n <= (0x40000 if e == "P" else 0x10000)):
            raise Erreur("%s:%x, %d words: outside the space" % (e, a, n))

    # ---- execution
    def executer(self, ligne):
        """One line; returns True if it succeeded."""
        ligne = ligne.strip()
        if not ligne or ligne.startswith("#"):
            return True
        if ligne.startswith("!"):
            return subprocess.run(ligne[1:], shell=True).returncode == 0
        ligne = re.sub(r"(?i)^cgi\s*=\s*", "cgi ", ligne)       # CGI=001-01-1-6001, as the mobile writes it
        nom, _, reste = ligne.partition(" ")
        nom = ALIAS.get(nom, nom)
        if nom not in COMMANDES:
            p = difflib.get_close_matches(nom, list(COMMANDES) + list(ALIAS), 3)
            print(c.rouge("unknown command: %s" % nom) + ("  (close: %s)" % ", ".join(p) if p else "  (help)"))
            return False
        try:
            args = shlex.split(reste)
        except ValueError as e:
            print(c.rouge(str(e)))
            return False
        sys.stdout.flush()      # before the output of a program the command may start
        try:
            return COMMANDES[nom][0](self, args) is not False
        except Erreur as e:
            print(c.rouge(str(e)))
        except (IndexError, TypeError, ValueError):
            if os.environ.get("HARVARD_DEBUG"):
                raise
            print("usage: %s %s" % (nom, COMMANDES[nom][2]))
        except KeyboardInterrupt:
            print(c.gris("  (interrupted)"))
        except (OSError, subprocess.SubprocessError) as e:
            print(c.rouge("%s: %s" % (nom, e)))
        return False

    @staticmethod
    def taper(l):
        """Show a command of a script, letter by letter with HARVARD_FRAPPE (seconds per letter)."""
        t = float(os.environ.get("HARVARD_FRAPPE") or 0)
        print(c.vert("harvard") + c.gras("> "), end="", flush=True)
        for x in l:
            print(x, end="", flush=True)
            time.sleep(t)
        print()

    def script(self, nom, args=()):
        for f in (nom, os.path.join(SCRIPTS, nom), os.path.join(SCRIPTS, nom + ".harvard")):
            if os.path.isfile(f):
                break
        else:
            raise Erreur("no script %s (scripts: the list)" % nom)
        if self.profondeur > 8:
            raise Erreur("scripts nested too deep")

        def arg(m):
            i = int(m.group(1) or m.group(3))
            return args[i - 1] if i <= len(args) else (m.group(2) or "")
        self.profondeur += 1
        try:
            for l in open(f):
                l = re.sub(r"\$\{(\d)(?::-([^}]*))?\}|\$(\d)", arg, l).strip()
                if not l or l.startswith("#"):
                    continue
                if not l.startswith("echo"):
                    self.taper(l)
                if not self.executer(l):
                    print(c.rouge("script %s stopped at: %s" % (nom, l)))
                    return False
                time.sleep(0 if l.startswith("echo") else float(os.environ.get("HARVARD_PAUSE") or 0))
                if self.fin:
                    break
        finally:
            self.profondeur -= 1
        return True

    # ---- help
    def aide(self, nom=None):
        if nom:
            nom = ALIAS.get(nom, nom)
            if nom not in COMMANDES:
                raise Erreur("unknown command: %s" % nom)
            _, cat, usage, h = COMMANDES[nom]
            al = [a for a, n in ALIAS.items() if n == nom]
            print("  %s %s   %s" % (c.vert(nom), c.jaune(usage), c.gris("[%s]%s" % (cat, " alias: " + " ".join(al) if al else ""))))
            print("  " + h.replace("\n", "\n  "))
            return
        for cat in CATEGORIES:
            print("\n" + c.bleu(cat))
            for n, (_, ca, usage, h) in COMMANDES.items():
                if ca == cat:
                    g = "%s %s" % (n, usage)
                    print("  %s %s%s %s" % (c.vert(n), c.jaune(usage), " " * max(0, 34 - len(g)), h.split("\n")[0]))
        print("\n" + c.gris("addresses: 7020  1:8000 (page 1)  P:7020  D:0800  boucle+4 (ROM symbol)  d_task_d  W0  pc  sp  ar3\n"
                            "help <command>: the details    TAB: completion    !cmd: the system shell    q: quit"))

    # ---- interactive
    def invite(self):
        def nc(t, k):
            return "\001\033[%sm\002%s\001\033[0m\002" % (k, t) if c.ACTIF else t
        d = self._dsp if self._dsp and self._dsp.vivant() else None
        a = "%x:%04x" % (self.adr >> 16, self.adr & 0xffff) if self.adr > 0xffff else "%04x" % self.adr
        s = self.sym.proche(self.adr) if self.espace == "P" else api.table().get(self.adr, "")
        ou = "%s:%s%s" % (self.espace, a, " " + s if s else "")
        return "%s %s%s " % (nc("harvard", "1;32" if d else "1;31"), nc("(%s)" % ou, "36"), nc(">", "1"))

    def completer(self, texte, etat):
        import readline
        if etat == 0:
            debut = readline.get_line_buffer()[:readline.get_begidx()].split()
            if not debut or debut[0] == "help":
                l = list(COMMANDES) + list(ALIAS)
            elif debut[0] in ("run_script", "script"):
                l = [f[:-8] for f in os.listdir(SCRIPTS) if f.endswith(".harvard")]
            else:
                l = list(self.sym.par_nom) + sorted(set(api.table().values())) + list(api.PAGES)
            self._compl = sorted(x for x in set(l) if x.startswith(texte))
        return self._compl[etat] if etat < len(self._compl) else None

    def boucle(self):
        h = os.path.join(ETAT, "historique")
        try:
            import readline
            readline.set_completer(self.completer)
            readline.set_completer_delims(" \t\n")
            readline.parse_and_bind("tab: complete")
            if os.path.exists(h):
                readline.read_history_file(h)
        except (ImportError, OSError):
            readline = None
        print(c.gras("harvard") + " - the Calypso's TMS320C54x, live. " + c.vert("help") + ": the commands, "
              + c.vert("scripts") + ": the scripts, " + c.vert("run_script visite") + ": the tour, q: quit")
        self.executer("source")
        while not self.fin:
            try:
                l = input(self.invite())
            except EOFError:
                print()
                break
            except KeyboardInterrupt:
                print()
                continue
            self.executer(l)
        if readline:
            try:
                readline.write_history_file(h)
            except OSError:
                pass
