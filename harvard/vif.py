"""The live process: c54x_exe --arm, read and written through /proc/<pid>/mem while it runs.

Nothing is attached and nothing is stopped: a read is a snapshot, consistent to within a few
instructions. gdb gives the offsets of C54xState from the executable (built with -g), once.
"""
import os
import re
import signal
import struct
import subprocess
import time

TAILLE = {"a": 8, "b": 8, "pc": 4, "insn_count": 4, "idle": 1, "running": 1}
CHAMPS = ("prog data pc xpc idle running a b ar t sp st0 st1 pmst imr ifr bk brc rsa rea trn "
          "insn_count last_exec_pc last_exec_op").split()
REGS16 = "t sp st0 st1 pmst imr ifr bk brc rsa rea trn xpc last_exec_pc last_exec_op".split()
# 0000-001f of the data space: the registers, which are fields of the core (c54x_mem.c, data_read)
MMR = ("IMR IFR - - - - ST0 ST1 AL AH AG BL BH BG T TRN AR0 AR1 AR2 AR3 AR4 AR5 AR6 AR7 "
       "SP BK BRC RSA REA PMST XPC -").split()
IRQ = {4: "voice port (VSP)", 12: "TPU frame", 14: "DMA / INT10n"}
PAUSE = "/dev/shm/calypso_dsp_pause"


class Erreur(Exception):
    """A message for the user, not a bug."""


def trouver(pid=None):
    """The pid of the bench's c54x_exe --arm, None if it does not run."""
    if pid:
        return int(pid) if os.path.exists("/proc/%s/mem" % pid) else None
    for p in sorted(int(x) for x in os.listdir("/proc") if x.isdigit()):
        try:
            if open("/proc/%d/comm" % p).read().strip() != "c54x_exe":
                continue
            if b"--arm" not in open("/proc/%d/cmdline" % p, "rb").read().split(b"\0"):
                continue
            # another phone of the interface (magnetite...) has its own /dev/shm: not this bench
            if os.getuid() == 0 and os.readlink("/proc/%d/ns/mnt" % p) != os.readlink("/proc/self/ns/mnt"):
                continue
            return p
        except OSError:
            continue
    return None


class Dsp:
    def __init__(self, pid):
        self.pid = pid
        self.debut = self._debut()
        self.args = open("/proc/%d/cmdline" % pid, "rb").read().decode().split("\0")[:-1]
        try:
            self.fd = os.open("/proc/%d/mem" % pid, os.O_RDWR)
        except OSError as e:
            raise Erreur("c54x_exe pid %d: %s (it runs as root: use harvard.sh without --no-root)" % (pid, e.strerror))
        exe = shm = None
        for l in open("/proc/%d/maps" % pid):
            c = l.split()
            if len(c) < 6:
                continue
            deb = int(c[0].split("-")[0], 16)
            if exe is None and os.path.basename(c[5]).startswith("c54x_exe") and int(c[2], 16) == 0:
                exe = deb
            if shm is None and c[5].endswith("/calypso_api_ram"):
                shm = deb
        if exe is None or shm is None:
            raise Erreur("c54x_exe pid %d: no API RAM window (is it --arm?)" % pid)
        self.dec, self.sym = self._decalages()
        self.exe = exe
        self.base = shm - 0x800 * 2 - self.dec["data"]     # data[0x0800] is mapped on the API RAM

    def _debut(self):
        return open("/proc/%d/stat" % self.pid).read().rsplit(")", 1)[1].split()[19]

    def vivant(self):
        try:
            return self._debut() == self.debut
        except OSError:
            return False

    def _decalages(self):
        cmds = ["-ex", "set debuginfod enabled off"]
        for c in CHAMPS:
            cmds += ["-ex", 'printf "C %s %%ld\\n", (long)&((C54xState*)0)->%s' % (c, c)]
        cmds += ["-ex", 'printf "S fn %ld\\n", (long)&g_c54x_exe_fn',
                 "-ex", 'printf "S lac %ld\\n", (long)&\'pont.c\'::ombre_descendante::lac']
        for c in ("mcc", "mnc", "ci"):                     # after 2026-12-27: absent from an older c54x_exe
            cmds += ["-ex", 'printf "S %s %%ld\\n", (long)&\'pont.c\'::ombre_descendante::%s' % (c, c)]
        try:
            r = subprocess.run(["gdb", "-nx", "-q", "-batch"] + cmds + ["/proc/%d/exe" % self.pid],
                               capture_output=True, text=True).stdout
        except FileNotFoundError:
            raise Erreur("gdb is missing: it locates the state of the core in the process")
        dec = {n: int(v) for t, n, v in re.findall(r"^([CS]) (\w+) (\d+)$", r, re.M) if t == "C"}
        sym = {n: int(v) for t, n, v in re.findall(r"^([CS]) (\w+) (\d+)$", r, re.M) if t == "S"}
        if len(dec) != len(CHAMPS):
            raise Erreur("gdb finds no C54xState in the executable (built without -g?)")
        return dec, sym

    # ---- raw memory
    def lire(self, adr, n):
        try:
            b = os.pread(self.fd, n, adr)
        except OSError as e:
            raise Erreur("read of pid %d: %s" % (self.pid, e.strerror))
        if len(b) != n:
            raise Erreur("c54x_exe pid %d is gone" % self.pid)
        return b

    def ecrire(self, adr, b):
        if os.pwrite(self.fd, b, adr) != len(b):
            raise Erreur("write refused")

    def _global(self, nom):
        if nom not in self.sym:
            raise Erreur("%s: not found in the executable" % nom)
        return self.exe + self.sym[nom]

    # ---- registers
    def champ(self, nom):
        n = TAILLE.get(nom, 2)
        return int.from_bytes(self.lire(self.base + self.dec[nom], n), "little")

    def regs(self):
        r = {c.upper(): self.champ(c) for c in REGS16 + ["pc", "insn_count", "idle", "running"]}
        r["PC"] &= 0xffff
        r["A"], r["B"] = self.champ("a") & 0xffffffffff, self.champ("b") & 0xffffffffff
        for i, v in enumerate(struct.unpack("<8H", self.lire(self.base + self.dec["ar"], 16))):
            r["AR%d" % i] = v
        r["FN"] = struct.unpack("<I", self.lire(self._global("fn"), 4))[0]
        return r

    # ---- the two spaces of the Harvard machine
    def _segments(self, a, n, pmst):
        """prog_fetch: PMST.OVLY and 0x60 <= pc < 0x2800 (every page) reads data[pc], else prog[]."""
        while n > 0:
            off, l, champ, x = a & 0xffff, n, "prog", a
            if pmst & 0x20:
                if off < 0x60:
                    l = 0x60 - off
                elif off < 0x2800:
                    l, champ, x = 0x2800 - off, "data", off
                else:
                    l = 0x10000 - off
            l = min(l, n)
            yield self.base + self.dec[champ] + 2 * x, l
            a, n = a + l, n - l

    def prog(self, a, n=1):
        b = b"".join(self.lire(adr, 2 * l) for adr, l in self._segments(a, n, self.champ("pmst")))
        return list(struct.unpack("<%dH" % n, b))

    def data(self, a, n=1):
        m = list(struct.unpack("<%dH" % n, self.lire(self.base + self.dec["data"] + 2 * a, 2 * n)))
        if a < 0x20:
            r = self.regs()
            for ac in "AB":
                r[ac + "L"], r[ac + "H"], r[ac + "G"] = r[ac] & 0xffff, r[ac] >> 16 & 0xffff, r[ac] >> 32
            for i in range(a, min(0x20, a + n)):
                m[i - a] = r.get(MMR[i], 0)
        return m

    def ecrire_mots(self, espace, a, mots):
        if espace == "P":
            i = 0
            for adr, l in self._segments(a, len(mots), self.champ("pmst")):
                self.ecrire(adr, struct.pack("<%dH" % l, *mots[i:i + l]))
                i += l
        else:
            if a < 0x20:
                raise Erreur("0000-001f are the registers of the core: not written here")
            self.ecrire(self.base + self.dec["data"] + 2 * a, struct.pack("<%dH" % len(mots), *mots))

    # ---- identity of the cell forced by the emulator (src/pont.c, ombre_descendante): mcc, mnc, lac, ci
    def force(self, nom, valeur=None):
        if nom not in self.sym:
            raise Erreur("this c54x_exe is too old for that: install the new one and restart the bench")
        adr = self._global(nom)
        if valeur is not None:
            self.ecrire(adr, struct.pack("<i", valeur))
        return struct.unpack("<i", self.lire(adr, 4))[0]

    def coherent(self):
        """The LAI is written in SI3, SI4, SI6 and LU ACCEPT (an older c54x_exe: in SI3 only, the mobile loops)."""
        return "ci" in self.sym

    def lac(self, valeur=None):
        return self.force("lac", valeur)

    # ---- pause at a frame boundary (SIGUSR1 / SIGUSR2 of c54x_exe)
    def _attendre(self, etat, t):
        fin = time.time() + t
        while time.time() < fin:
            try:
                if open(PAUSE).read().startswith("ETAT " + etat) or "\nETAT " + etat in open(PAUSE).read():
                    return True
            except OSError:
                pass
            time.sleep(0.05)
        return False

    def en_pause(self):
        try:
            return "ETAT pause" in open(PAUSE).read()
        except OSError:
            return False

    def pause(self):
        if os.path.exists(PAUSE):
            os.unlink(PAUSE)
        os.kill(self.pid, signal.SIGUSR1)
        if not self._attendre("pause", 5):
            os.kill(self.pid, signal.SIGUSR2)
            raise Erreur("no pause after 5 s (does the ARM still run?): cancelled")

    def reprise(self):
        os.kill(self.pid, signal.SIGUSR2)
        self._attendre("reprise", 3)

    def option(self, nom):
        return self.args[self.args.index(nom) + 1] if nom in self.args[:-1] else None
