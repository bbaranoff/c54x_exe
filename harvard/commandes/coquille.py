"""The offline side: harvard/coquille.sh, a state on disk and isa_test as the core."""
import os
import subprocess
import sys

from .. import couleur as c
from ..outils import ICI, afficher_code, assembler, desassembler
from ..shell import ETAT, commande
from ..vif import Erreur

CAT = "Offline: one instruction at a time"


def lancer(sh, *args):
    env = dict(os.environ, HARVARD_DIR=ETAT)
    if "ROM_DIR" not in env:
        d = sh.dsp_ou_rien()
        ici = [d and d.option("--rom-dir"), ICI + "/rom", os.path.expanduser("~/.cache/dspcon/rom"), "/opt/GSM/c54x_exe/rom-libre/images"]
        env["ROM_DIR"] = next((x for x in ici if x and os.path.exists(x + "/calypso_dsp.PROM0.bin")), ICI + "/rom")
    sys.stdout.flush()
    return subprocess.run([ICI + "/harvard/coquille.sh"] + list(args), env=env).returncode == 0


def simple(nom, usage, aide, alias=()):
    @commande(nom, CAT, usage, alias)
    def f(sh, args):
        return lancer(sh, nom, *args)
    from ..shell import COMMANDES
    COMMANDES[nom] = (f, CAT, usage, aide)


simple("pas", "<instruction|words>", "Execute one instruction on the shell state and keep the result: pas LD #0x1234, A")
simple("essai", "<instruction>", "The same, without keeping the result.")
simple("cours", "[steps]", "Run the ROM from the PC of the shell state, until a breakpoint, IDLE or the budget.")
simple("arret", "[address...|-]", "Breakpoints of cours: set, list, clear (-).")
simple("reg", "[register value]", "The registers of the shell state: show, or set one.")
simple("etat", "", "The whole shell state (the running DSP: dsp).")
simple("raz", "", "Reset the shell state.")
simple("d!", "<address> <words...>", "Set data words of the shell state.")
simple("p!", "<address> <instruction>", "Set program words of the shell state.")
simple("journal", "[lines]", "The steps made so far.")
simple("sauve", "<file>", "Save the shell state.")
simple("charge", "<file>", "Load a shell state.")
simple("isa", "[-k WORD]", "The examples of TI's SPRU172 against the core.")
simple("rejeu", "[frames]", "c54x_exe --rejouer: a deterministic FB/SB acquisition.")
simple("banc", "[test|--all|--list]", "dsp_tester: the tasks of the ROM, one by one.")


@commande("copie", CAT)
def copie(sh, args):
    """Copy the registers of the running DSP into the shell state: pas and cours go on from there."""
    r = sh.dsp.regs()
    noms = "A B T SP PC ST0 ST1 PMST AR0 AR1 AR2 AR3 AR4 AR5 AR6 AR7 BK BRC RSA REA TRN IMR IFR XPC".split()
    open(ETAT + "/etat.txt", "w").write("".join("%s %x\n" % (n, r[n]) for n in noms))
    print("  registers of pid %d copied (PC %04x); the data words are not" % (sh.dsp.pid, r["PC"]))


@commande("asm", CAT, "<instruction>")
def asm(sh, args):
    """Assemble one instruction: asm LD #0x1234, A"""
    m = assembler(" ".join(args))
    if not m:
        raise Erreur("no word")
    print("  " + c.jaune(" ".join("%04x" % x for x in m)))
    afficher_code(desassembler(m, 0), sh.sym)


@commande("dis", CAT, "<words...>")
def dis(sh, args):
    """Disassemble words: dis f020 1234"""
    m = [int(x, 16) for x in args]
    if not m or max(m) > 0xffff:
        raise Erreur("usage: dis <hex words>")
    afficher_code(desassembler(m, 0), sh.sym)
