/* dspcon - the Calypso DSP for qosmocon: c54x_exe on the mask-ROM, ready for QEMU.
 *
 * [2026-12-04] The pendant of qosmocon (qosmo/tools/qosmocon): qosmocon starts
 * qemu-system-arm -M calypso and loads the ARM firmware, dspcon starts the
 * C54x on the TI mask-ROM (calypso_dsp.*.bin) and serves it to QEMU on a
 * socket. QEMU joins it through CALYPSO_DSP_EXTERN=<socket>; from then on the
 * DSP runs frame-locked on the ARM (src/pont.c: one GO per TDMA frame).
 *
 *   dspcon [-r ROMDIR] [-s SOCKET] [-L LOG] [-P PIDFILE] [-w SECONDS] [--rom ROM.txt | ROM.txt] [-- c54x_exe options]
 *
 *   ROM.txt  [2026-12-06] the TI mask-ROM dump as FreeCalypso publishes it (dsp-rom-3606-dump.txt,
 *            address and fetch command in dspcon -h): converted into calypso_dsp.*.bin in ROMDIR
 *            (-r, else ~/.cache/dspcon/rom), which c54x_exe then reads. The ROM is not ours to ship.
 *   -r  directory of calypso_dsp.*.bin          (default $GSM_ROOT, else /opt/GSM, then ~/.cache/dspcon/rom
 *       when the ROM is not there; c54x_exe --rom-dir)
 *   -s  socket QEMU joins                       (default /tmp/calypso_dsp.sock)
 *   -L  log of c54x_exe                         (default: standard output)
 *   -P  pid file (the pid of dspcon: SIGTERM to dspcon stops c54x_exe)
 *   -w  seconds to wait for QEMU, then a warning (default 0: no limit, no warning)
 *   -b  c54x_exe binary                         (default: next to dspcon, then PATH)
 *
 * It prints, on its standard output:
 *   dspcon: DSP ready on SOCKET (c54x_exe pid N, ROM ROMDIR)
 *   dspcon: synchronised on qosmocon (ARM connected)
 * [2026-12-06] HOT PLUG: qosmocon may come and go (start in any order). When it leaves,
 * c54x_exe waits for the next one on the same socket; the firmware of the next one
 * reboots the DSP. Every arrival and departure is printed (in yellow on a terminal).
 * and exits with the status of c54x_exe. The API RAM shm is made 0666
 * (the umask would leave 0644, and harvard.sh, run as a user, writes it).
 */
#define _GNU_SOURCE
#include <glob.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <libgen.h>
#include <limits.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static pid_t dsp_pid = -1;

static void stop(int sig)
{
	if (dsp_pid > 0)
		kill(dsp_pid, SIGTERM);
	signal(sig, SIG_DFL);
	raise(sig);
}

#define ROM_URL "https://www.freecalypso.org/pub/GSM/Calypso/dsp-rom-3606-dump.txt"
#define ROM_SHA256 "e35798f50fd0a29aa61cd53e417c010d7f172582c7bc055211daab8af1e05470"

static void usage(const char *n)
{
	fprintf(stderr,
		"usage: %s [-r ROMDIR] [-s SOCKET] [-L LOG] [-P PIDFILE] [-w SECONDS] [-b C54X_EXE] [-v 0|1|2] [-q] [--rom ROM.txt | ROM.txt | --dl-rom-web] [-- c54x_exe options]\n"
		"  c54x_exe on the TI mask-ROM, served to QEMU (qosmocon) on SOCKET:\n"
		"  CALYPSO_DSP_EXTERN=SOCKET qosmocon ... firmware.bin\n"
		"\n"
		"  ROM.txt  the TI Calypso DSP mask-ROM dump (version 3606), published by FreeCalypso:\n"
		"             " ROM_URL "\n"
		"           to fetch it:\n"
		"             curl -fLO " ROM_URL "\n"
		"             sha256sum dsp-rom-3606-dump.txt   # " ROM_SHA256 "\n"
		"           then:\n"
		"             %s --rom dsp-rom-3606-dump.txt      (or just: dspcon dsp-rom-3606-dump.txt)\n"
		"           or let dspcon fetch it (your choice: the ROM is in no package, nothing is fetched without it):\n"
		"             %s --dl-rom-web\n"
		"           (--dl-rom-web fetches, checks and converts it, then ends: it starts no DSP. Then: dspcon)\n"
		"           It is converted into calypso_dsp.*.bin in ROMDIR (-r, else ~/.cache/dspcon/rom).\n"
		"           Without ROM.txt: the calypso_dsp.*.bin already in ROMDIR (-r, default $GSM_ROOT, else /opt/GSM,\n"
		"           then ~/.cache/dspcon/rom when the ROM is not there).\n"
		"  -r ROMDIR   directory of calypso_dsp.*.bin\n"
		"  -s SOCKET   socket QEMU joins (default /tmp/calypso_dsp.sock)\n"
		"  -L LOG      log of c54x_exe (default: standard output)\n"
		"  -P PIDFILE  pid file of dspcon\n"
		"  -w SECONDS  wait for QEMU, then a warning (default 0: no limit)\n"
		"  -b C54X_EXE the c54x_exe binary (default: next to dspcon, then PATH)\n"
		"  -v LEVEL    verbosity (default 1, or $DSPCON_VERBOSE):\n"
		"                0  only the lines of dspcon (ready, qosmocon joined or left, errors);\n"
		"                   with -L the output of c54x_exe still goes to LOG\n"
		"                1  also the output of c54x_exe\n"
		"                2  also one line per frame (c54x_exe --verbeux)\n"
		"  -q          as -v 0;  --verbose: as -v 2\n", n, n, n);
	exit(2);
}

/* [2026-12-06] ROM.txt -> calypso_dsp.*.bin in dest (tools/dsp_txt2bin.py of this tree, as
 * rom/fetch-rom.sh does), Registers.bin from the tree, sums checked against rom/SHA256SUMS.3606.
 * Paths go through the environment: nothing of them is interpreted by the shell. */
static int rom_from_txt(const char *txt, const char *dest)
{
	char self[PATH_MAX], tree[PATH_MAX];
	ssize_t n = readlink("/proc/self/exe", self, sizeof(self) - 1);

	if (access(txt, R_OK) != 0) {
		fprintf(stderr, "dspcon: ROM dump %s: %s\n  fetch it: curl -fLO " ROM_URL "\n", txt, strerror(errno));
		return -1;
	}
	if (n <= 0)
		return -1;
	self[n] = 0;
	snprintf(tree, sizeof(tree), "%s", dirname(self));
	setenv("DSPCON_TXT", txt, 1);
	setenv("DSPCON_DEST", dest, 1);
	setenv("DSPCON_TREE", tree, 1);
	n = system("set -e; mkdir -p \"$DSPCON_DEST\"\n"
		   "python3 \"$DSPCON_TREE/tools/dsp_txt2bin.py\" \"$DSPCON_TXT\" \"$DSPCON_DEST/calypso_dsp.bin\" >/dev/null\n"
		   /* Registers is not ROM: the snapshot of this tree (reset state of the core), ALWAYS -
		    * the converter writes one from the dump's « regs » section, which is not it. */
		   "cp -f \"$DSPCON_TREE/rom/calypso_dsp.Registers.bin\" \"$DSPCON_DEST/\"\n"
		   "if [ -f \"$DSPCON_TREE/rom/SHA256SUMS.3606\" ]; then\n"
		   "  (cd \"$DSPCON_DEST\" && sha256sum -c --quiet \"$DSPCON_TREE/rom/SHA256SUMS.3606\" >/dev/null 2>&1) \\\n"
		   "    || echo \"dspcon: this dump is not the 3606 ROM (sums differ from rom/SHA256SUMS.3606): used as is\" >&2\n"
		   "fi\n");
	unsetenv("DSPCON_TXT"); unsetenv("DSPCON_DEST"); unsetenv("DSPCON_TREE");
	if (n != 0) {
		fprintf(stderr, "dspcon: conversion of %s failed (python3, %s/tools/dsp_txt2bin.py)\n", txt, tree);
		return -1;
	}
	return 0;
}

/* [2026-12-06] fs.protected_regular: in /dev/shm (sticky), opening with O_CREAT a file that
 * ANOTHER user owns is refused (EACCES), root included, unless the owner is the owner of the
 * directory (root). A bench run once as a user then as root left such files: c54x_exe died on
 * calypso_api_ram, QEMU silently stopped publishing calypso_horloge (no registration: the
 * bridge dated the uplink 300 000 frames off). Root gives them to root, 0666: every account
 * can then reopen them. Another account can only be told. */
static void shm_partage(void)
{
	glob_t g;
	struct stat sb;
	size_t i;
	int autres = 0;

	if (glob("/dev/shm/calypso_*", 0, NULL, &g) != 0)
		return;
	for (i = 0; i < g.gl_pathc; i++) {
		if (lstat(g.gl_pathv[i], &sb) != 0 || !S_ISREG(sb.st_mode))
			continue;
		if (geteuid() == 0) {
			if (sb.st_uid != 0 && chown(g.gl_pathv[i], 0, 0) != 0)
				autres++;
			chmod(g.gl_pathv[i], 0666);
		} else if (sb.st_uid != 0 && sb.st_uid != geteuid()) {
			autres++;
		}
	}
	globfree(&g);
	if (autres)
		fprintf(stderr, "%d file(s) /dev/shm/calypso_* belong to another account: the phone cannot "
			"reopen them. As root: chown root /dev/shm/calypso_*\n", autres);
}

static const char *c54x_binary(const char *opt)
{
	static char path[PATH_MAX];
	char self[PATH_MAX];
	ssize_t n;

	if (opt)
		return opt;
	n = readlink("/proc/self/exe", self, sizeof(self) - 1);
	if (n > 0) {
		self[n] = 0;
		snprintf(path, sizeof(path), "%s/c54x_exe", dirname(self));
		if (access(path, X_OK) == 0)
			return path;
	}
	return "c54x_exe";
}

static double now(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

/* [2026-12-06] The interface Osmocom <-> phone (interface repository, `interface --help`):
 * KEY=VALUE lines of /etc/default/osmo-interface (OSMO_INTERFACE), then of its defaults
 * ($GSM_ROOT/interface/interface.env, OSMO_INTERFACE_DEFAULTS). The environment wins, then the
 * first file: setenv(..., 0). no_rf and dspcon/qosmocon read the same files. */
static int interface_file(const char *path)
{
	char line[512];
	int n = 0;
	FILE *f = fopen(path, "r");

	if (!f)
		return 0;
	while (fgets(line, sizeof(line), f)) {
		char *k = line, *v, *e;

		while (*k == ' ' || *k == '\t')
			k++;
		if (!strncmp(k, "export ", 7))
			k += 7;
		if (!((*k >= 'A' && *k <= 'Z') || (*k >= 'a' && *k <= 'z') || *k == '_'))
			continue;
		v = strchr(k, '=');
		if (!v)
			continue;
		for (e = k; e < v; e++)
			if (!((*e >= 'A' && *e <= 'Z') || (*e >= 'a' && *e <= 'z') ||
			      (*e >= '0' && *e <= '9') || *e == '_'))
				break;
		if (e != v)
			continue;
		*v++ = 0;
		e = v + strcspn(v, "#\r\n");
		while (e > v && (e[-1] == ' ' || e[-1] == '\t'))
			e--;
		*e = 0;
		if (e > v + 1 && (*v == '"' || *v == '\'') && e[-1] == *v) {
			e[-1] = 0;
			v++;
		}
		setenv(k, v, 0);
		n++;
	}
	fclose(f);
	return n;
}

/* c54x_exe runs in lockstep against osmo-bts-trx on the wall clock: 4.615 ms a frame, every frame.
 * dspcon puts itself in SCHED_FIFO on a dedicated cpu before the fork, so c54x_exe inherits both from
 * its first frame. Without it the measured worst frames (28-43 ms, one per run, never the same frame,
 * with an ordinary instruction count) are the scheduler's, not the DSP's; with it the replay has no
 * frame above 6 ms.
 * The cpu is the one banc-rt (osmo-banc-perf) gives the DSP: BANC_RT_CPU_DSP, otherwise the first
 * thread of the third physical core, its SMT sibling left empty (a busy sibling costs the DSP 20-40 %).
 * Settings: /etc/default/osmo-banc-perf, then the environment. BANC_RT=0: nothing. BANC_RT_PRIO (2):
 * SCHED_FIFO priority, kept under osmo-bts-trx (banc-rt puts it at PRIO + 1). BANC_RT_NICE (-10):
 * fallback when real time is refused (no root, no rtprio). */
static int cpu_dsp_defaut(void)
{
	int vus[1024] = { 0 }, n = 0, premier[3];
	char p[96], l[64];

	for (int c = 0; c < 1024 && n < 3; c++) {
		snprintf(p, sizeof(p), "/sys/devices/system/cpu/cpu%d/topology/thread_siblings_list", c);
		FILE *f = fopen(p, "r");
		if (!f)
			break;
		if (!fgets(l, sizeof(l), f))
			l[0] = 0;
		fclose(f);
		if (vus[c])
			continue;
		premier[n++] = c;
		for (char *q = l; *q;) {               /* "4-5" or "4,10" */
			char *fin;
			long d = strtol(q, &fin, 10), e2 = d;
			if (fin == q)
				break;
			if (*fin == '-')
				e2 = strtol(fin + 1, &fin, 10);
			for (long k = d; k <= e2 && k < 1024; k++)
				vus[k] = 1;
			q = *fin ? fin + 1 : fin;
		}
	}
	return n == 3 ? premier[2] : -1;
}

/* After the fork, dspcon only relays and watches: back to SCHED_OTHER, off the DSP cpu. */
static void relais_ordinaire(void)
{
	struct sched_param sp = { 0 };
	cpu_set_t moi, tous;
	long n = sysconf(_SC_NPROCESSORS_CONF);

	if (sched_getaffinity(0, sizeof(moi), &moi) == 0 && CPU_COUNT(&moi) == 1) {
		CPU_ZERO(&tous);
		for (long c = 0; c < n && c < CPU_SETSIZE; c++)
			if (!CPU_ISSET(c, &moi))
				CPU_SET(c, &tous);
		sched_setaffinity(0, sizeof(tous), &tous);
	}
	sched_setscheduler(0, SCHED_OTHER, &sp);
}

static void perf_rt(void)
{
	int actif = 1, prio = 2, nice_v = -10, cpu = -2, pol;
	char l[256];
	const char *e;
	struct sched_param sp;
	FILE *f = fopen("/etc/default/osmo-banc-perf", "r");

	if (f) {
		while (fgets(l, sizeof(l), f)) {
			if (!strncmp(l, "BANC_RT=", 8)) actif = atoi(l + 8) != 0;
			else if (!strncmp(l, "BANC_RT_PRIO=", 13)) prio = atoi(l + 13);
			else if (!strncmp(l, "BANC_RT_NICE=", 13)) nice_v = atoi(l + 13);
			else if (!strncmp(l, "BANC_RT_CPU_DSP=", 16) && l[16] >= '0' && l[16] <= '9') cpu = atoi(l + 16);
		}
		fclose(f);
	}
	if ((e = getenv("BANC_RT")) && *e) actif = atoi(e) != 0;
	if ((e = getenv("BANC_RT_PRIO")) && *e) prio = atoi(e);
	if ((e = getenv("BANC_RT_NICE")) && *e) nice_v = atoi(e);
	if ((e = getenv("BANC_RT_CPU_DSP")) && *e) cpu = atoi(e);
	if (!actif)
		return;
	if (cpu == -2)
		cpu = cpu_dsp_defaut();
	if (cpu >= 0) {
		cpu_set_t ens;
		CPU_ZERO(&ens);
		CPU_SET(cpu, &ens);
		if (sched_setaffinity(0, sizeof(ens), &ens) == 0)
			fprintf(stderr, "dspcon: perf: cpu %d\n", cpu);
		else
			fprintf(stderr, "dspcon: perf: cpu %d refused (%s)\n", cpu, strerror(errno));
	}
	pol = sched_getscheduler(0);
	if (pol == SCHED_FIFO || pol == SCHED_RR)
		return;
	if (prio > 49) prio = 49;
	memset(&sp, 0, sizeof(sp));
	sp.sched_priority = prio;
	if (prio > 0 && sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
		fprintf(stderr, "dspcon: perf: SCHED_FIFO %d\n", prio);
		return;
	}
	if (nice_v < 0 && setpriority(PRIO_PROCESS, 0, nice_v) == 0) {
		fprintf(stderr, "dspcon: perf: nice %d (real time refused: root or rtprio)\n", nice_v);
		return;
	}
	fprintf(stderr, "dspcon: perf: no priority (root or rtprio needed): frames may be late under load\n");
}

/* [2026-12-07] THE BENCH PROFILE OF osmo-operator, WHAT THE c54x_exe PROCESS READS, BY DEFAULT AT EVERY RUN.
 * osmo-operator set it (startup_scripts/14-demarrage.sh, the « ROM max » profile of scripts/dsp-rom-max.sh
 * in /etc/default/osmo-banc, perf.sh), with c54x_exe/run.sh; it was lost when the bench was split into
 * dspcon / qosmocon / interface (« TOA AVG is not 16 qbits » came back). Each variable is in the package
 * of the program that reads it: here those of c54x_exe (qosmo's l1-dsp sources and src/pont.c, montant.c),
 * QEMU's in qosmocon (qosmo), the bridge's in interface.env. A value already given wins: setenv(.., 0).
 *   CALYPSO_BSP_NB_MARGE=2       NB TOA 4 = 16 qbits, what the osmocom-bb layer1 wants (code default 3: 20)
 *   NORM_TC .. BCTC_ETENDU       the C54x core as the silicon (TC, delay slots, OVM, MAC, extended BC tc)
 *   CALYPSO_A5=1, CALYPSO_VSP=1  the A5 coprocessor (the ROM deciphers), the voice port (ROM vocoder)
 *   MONTANT_*                    the uplink by the ROM: access burst, SDCCH/SACCH, final bursts
 *   CALYPSO_RHEA_DMA_XFER=1      without it the API page is never filled: no SB, no BCCH, no SI
 *   LOCKSTEP, STREAM             one frame at a time, in FN order, with QEMU
 *   PONT_DONE_TOT, PONT_DSP_SLICE, CALYPSO_REJEU_ENREG   perf.sh */
static const char *const profil_banc[][2] = {
	{ "CALYPSO_BSP_NB_MARGE", "2" },
	{ "CALYPSO_NORM_TC", "0" },
	{ "CALYPSO_C54X_BCTC_NORM", "1" },
	{ "CALYPSO_C54X_BCD_CARRY", "1" },
	{ "CALYPSO_C54X_OVM_LOGIQUE", "1" },
	{ "CALYPSO_MAC", "1" },
	{ "CALYPSO_C54X_BCD_TC", "1" },
	{ "CALYPSO_C54X_BC_TC", "1" },
	{ "CALYPSO_C54X_BCTC_COMBO", "1" },
	{ "CALYPSO_C54X_BCTC_ETENDU", "1" },
	{ "CALYPSO_A5", "1" },
	{ "CALYPSO_VSP", "1" },
	{ "MONTANT_EFFACE_TASK_RA", "0" },
	{ "MONTANT_ROM_UL", "1" },
	{ "MONTANT_ROM_TX", "1" },
	{ "CALYPSO_RHEA_DMA_XFER", "1" },
	{ "CALYPSO_PONT_LOCKSTEP", "1" },
	{ "CALYPSO_BSP_STREAM", "1" },
	{ "PONT_DONE_TOT", "1" },
	{ "PONT_DSP_SLICE", "0" },
	{ "CALYPSO_REJEU_ENREG", "0" },
};

static void profil_par_defaut(void)
{
	size_t i;

	for (i = 0; i < sizeof(profil_banc) / sizeof(profil_banc[0]); i++)
		setenv(profil_banc[i][0], profil_banc[i][1], 0);
}

/* [2026-12-07] INSNS=auto of osmo-operator (14-demarrage.sh, c54x_exe/run.sh insns_auto): a CEILING of
 * instructions per frame, the maximum frequency of cpu 0 divided by the number of cpus, times one TDMA
 * frame (4.615 ms), never below 130000 (a TCH frame needs up to 87000). It costs nothing when unused:
 * c54x_exe stops at the DSP's IDLE. Given when the command line has no --insns. */
static long insns_auto(void)
{
	long khz = 0, n = sysconf(_SC_NPROCESSORS_CONF), v;
	FILE *f = fopen("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq", "r");

	if (f) {
		if (fscanf(f, "%ld", &khz) != 1)
			khz = 0;
		fclose(f);
	}
	if (khz <= 0 || n <= 0)
		return 130000;
	v = (long)((double)khz * 1000.0 / (double)n * 0.004615);
	return v < 130000 ? 130000 : v;
}

static void interface_load(void)
{
	char def[PATH_MAX];
	const char *l = getenv("OSMO_INTERFACE"), *d = getenv("OSMO_INTERFACE_DEFAULTS");
	const char *root = getenv("GSM_ROOT");

	interface_file(l && *l ? l : "/etc/default/osmo-interface");
	if (!(d && *d)) {
		snprintf(def, sizeof(def), "%s/interface/interface.env", root && *root ? root : "/opt/GSM");
		d = def;
	}
	if (!interface_file(d))
		fprintf(stderr, "interface : %s illisible : réglages par défaut du programme\n", d);
}

/* [2026-12-06] Its role, in yellow, on every start (stderr; plain when not a terminal) */
/* Is someone LISTENING on this unix socket? Read from /proc/net/unix (flag __SO_ACCEPTCON), never
 * by connecting: the one listening would take that for its peer. A file left by a dead process is
 * not a listener. */
static int socket_listened(const char *path)
{
	char line[512];
	size_t n = strlen(path);
	int found = 0;
	FILE *f = fopen("/proc/net/unix", "r");

	if (!f)
		return 0;
	while (fgets(line, sizeof(line), f)) {
		unsigned long flags = 0;
		size_t l = strlen(line);
		const char *p;

		while (l && (line[l - 1] == '\n' || line[l - 1] == ' '))
			line[--l] = 0;
		if (l < n + 1 || strcmp(line + l - n, path) || line[l - n - 1] != ' ')
			continue;
		p = strchr(line, ':');                 /* Num: RefCount Protocol Flags Type St Inode Path */
		if (p && sscanf(p + 1, "%*x %*x %lx", &flags) == 1 && (flags & 0x10000))
			found = 1;
	}
	fclose(f);
	return found;
}

/* ONE DSP per /dev/shm: c54x_exe and its bridge write fixed /dev/shm/calypso_* files, so a second one - even
 * on another socket - breaks the phone already running. A lock held for the life of the process
 * (and of its children). One more phone has its own /dev/shm: sudo interface instance N dspcon. */
static int shm_lock(void)
{
	int fd = open("/dev/shm/calypso_dspcon.lock", O_RDWR | O_CREAT, 0666);

	if (fd < 0)
		return 0;                              /* no /dev/shm to protect */
	if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
		close(fd);
		return -1;
	}
	return 0;
}

static void role(const char *texte)
{
	int tty = isatty(2);
	fprintf(stderr, "%s%s%s\n", tty ? "\033[1;33m" : "", texte, tty ? "\033[0m" : "");
}

int main(int argc, char **argv)
{
	const char *rom = (getenv("GSM_ROOT") && *getenv("GSM_ROOT")) ? getenv("GSM_ROOT") : "/opt/GSM", *sock = "/tmp/calypso_dsp.sock", *log = NULL;
	const char *pidfile = NULL, *bin = NULL, *rom_txt = NULL;
	int rom_given = 0, dl_rom_web = 0;
	/* [2026-12-06] verbosity: 0 dspcon only, 1 + c54x_exe (default), 2 + one line per frame */
	int verb = (getenv("DSPCON_VERBOSE") && *getenv("DSPCON_VERBOSE")) ? atoi(getenv("DSPCON_VERBOSE")) : 1;
	static char last[4096];
	static char rom_dl[PATH_MAX];
	static char rom_cache[PATH_MAX];
	const char *shm = getenv("CALYPSO_API_RAM_SHM") ? getenv("CALYPSO_API_RAM_SHM") : "/dev/shm/calypso_api_ram";
	int opt, wait_s = 0, p[2], out, i, st, a = 0, ready = 0, joined = 0;
	char **args, buf[4096], line[4096];
	size_t ll = 0;
	double t0;
	struct stat sb;
	FILE *f;
	role("dspcon : le téléphone, côté DSP - c54x_exe sur la ROM masque, servi à QEMU (qosmocon)");

	static const struct option longs[] = {
		{ "rom", required_argument, NULL, 'R' },	/* --rom ROM.txt: as the ROM.txt argument */
		{ "dl-rom-web", no_argument, NULL, 'W' },	/* fetch the dump from FreeCalypso, convert it, end */
		{ "dsl-rom-web", no_argument, NULL, 'W' },
		{ "rom-dir", required_argument, NULL, 'r' },
		{ "verbose", no_argument, NULL, 'V' },
		{ "quiet", no_argument, NULL, 'q' },
		{ "help", no_argument, NULL, 'h' },
		{ NULL, 0, NULL, 0 }
	};

	while ((opt = getopt_long(argc, argv, "+r:s:L:P:w:b:v:qh", longs, NULL)) != -1) {
		switch (opt) {
		case 'R': rom_txt = optarg; break;
		case 'W': dl_rom_web = 1; break;
		case 'r': rom = optarg; rom_given = 1; break;
		case 's': sock = optarg; break;
		case 'L': log = optarg; break;
		case 'P': pidfile = optarg; break;
		case 'w': wait_s = atoi(optarg); break;
		case 'b': bin = optarg; break;
		case 'v': verb = atoi(optarg); break;
		case 'q': verb = 0; break;
		case 'V': verb = 2; break;
		default: usage(argv[0]);
		}
	}
	/* [2026-12-06] ROM.txt: the first argument that is not after « -- » */
	if (!rom_txt && optind < argc && strcmp(argv[optind - 1], "--")) {
		rom_txt = argv[optind++];
		if (optind < argc && !strcmp(argv[optind], "--"))
			optind++;
	}
	/* [2026-12-06] --dl-rom-web: the TI ROM is redistributed by nobody here; the user asks for it,
	 * it is fetched from FreeCalypso into ~/.cache/dspcon, its SHA-256 checked, then used as --rom. */
	if (dl_rom_web && !rom_txt) {
		const char *home = getenv("HOME");

		snprintf(rom_dl, sizeof(rom_dl), "%s/.cache/dspcon/dsp-rom-3606-dump.txt", home && *home ? home : "/tmp");
		setenv("DSPCON_DL", rom_dl, 1);
		fprintf(stderr, "dspcon: --dl-rom-web: " ROM_URL " -> %s\n", rom_dl);
		if (system("set -e; mkdir -p \"$(dirname \"$DSPCON_DL\")\"\n"
			   "if ! echo \"" ROM_SHA256 "  $DSPCON_DL\" | sha256sum -c --quiet >/dev/null 2>&1; then\n"
			   "  curl -fsSL --retry 2 -o \"$DSPCON_DL.part\" " ROM_URL "\n"
			   "  echo \"" ROM_SHA256 "  $DSPCON_DL.part\" | sha256sum -c --quiet\n"
			   "  mv \"$DSPCON_DL.part\" \"$DSPCON_DL\"\n"
			   "fi\n") != 0) {
			fprintf(stderr, "dspcon: --dl-rom-web: download or SHA-256 check failed (" ROM_URL ")\n");
			return 1;
		}
		unsetenv("DSPCON_DL");
		rom_txt = rom_dl;
	}
	if (rom_txt) {
		if (!rom_given) {
			const char *home = getenv("HOME");
			snprintf(rom_cache, sizeof(rom_cache), "%s/.cache/dspcon/rom", home && *home ? home : "/tmp");
			rom = rom_cache;
		}
		if (rom_from_txt(rom_txt, rom) != 0)
			return 1;
		/* [2026-12-07] --dl-rom-web only fetches and converts, then ends: no DSP is started (it was
		 * started before, and had to be stopped with Ctrl-C). Then: dspcon. */
		if (dl_rom_web) {
			fprintf(stderr, "dspcon: --dl-rom-web: ROM ready in %s. Now: dspcon\n", rom);
			return 0;
		}
	} else if (!rom_given) {
		/* [2026-12-06] no option: $GSM_ROOT (else /opt/GSM) first, and when the ROM is not there,
		 * the directory --dl-rom-web converted it into (~/.cache/dspcon/rom). Without this a
		 * plain « dspcon » after « dspcon --dl-rom-web » ended on « ROM missing ». */
		const char *home = getenv("HOME");
		char ici[PATH_MAX + 32], cache[PATH_MAX + 32];

		snprintf(ici, sizeof(ici), "%s/calypso_dsp.PROM0.bin", rom);
		snprintf(rom_cache, sizeof(rom_cache), "%s/.cache/dspcon/rom", home && *home ? home : "/tmp");
		snprintf(cache, sizeof(cache), "%s/calypso_dsp.PROM0.bin", rom_cache);
		if (access(ici, R_OK) != 0 && access(cache, R_OK) == 0) {
			fprintf(stderr, "dspcon: ROM not in %s, taken from %s\n", rom, rom_cache);
			rom = rom_cache;
		}
	}
	bin = c54x_binary(bin);
	if (socket_listened(sock) || shm_lock() < 0) {
		fprintf(stderr, "dspcon: a DSP already runs here (%s, or the lock /dev/shm/calypso_dspcon.lock): stop it first.\n"
			"        One more phone has its own /dev/shm: sudo interface instance N dspcon\n", sock);
		return 1;
	}
	shm_partage();
	interface_load();
	perf_rt();
	/* [2026-12-06] the pacing qosmocon gives QEMU by default (LOCKSTEP=1, STREAM=1): c54x_exe shows it
	 * in « clocking: ». [2026-12-07] with it, the whole bench profile (profil_banc above). */
	profil_par_defaut();

	static char insns_txt[32];

	args = calloc(argc + 10, sizeof(char *));
	args[a++] = (char *)bin;
	/* --arm first: the bench finds the DSP with pgrep 'c54x_exe --arm' */
	args[a++] = "--arm"; args[a++] = (char *)sock;
	args[a++] = "--rom-dir"; args[a++] = (char *)rom;
	if (verb >= 2)
		args[a++] = "--verbeux";
	for (i = optind; i < argc; i++)
		args[a++] = argv[i];
	for (i = optind; i < argc && strcmp(argv[i], "--insns"); i++)
		;
	if (i == argc) {
		snprintf(insns_txt, sizeof(insns_txt), "%ld", insns_auto());
		args[a++] = "--insns"; args[a++] = insns_txt;
	}
	args[a] = NULL;

	if (log) {
		out = open(log, O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (out < 0) {
			fprintf(stderr, "dspcon: cannot write %s: %s\n", log, strerror(errno));
			return 1;
		}
	} else {
		out = dup(1);
	}
	if (pipe(p) < 0) {
		perror("dspcon: pipe");
		return 1;
	}
	fcntl(p[0], F_SETPIPE_SZ, 1 << 20);   /* c54x_exe must never wait on the relay */
	unlink(sock);
	dsp_pid = fork();
	if (dsp_pid < 0) {
		perror("dspcon: fork");
		return 1;
	}
	if (dsp_pid == 0) {
		prctl(PR_SET_PDEATHSIG, SIGTERM);
		dup2(p[1], 1);
		dup2(p[1], 2);
		close(p[0]); close(p[1]); close(out);
		execvp(bin, args);
		fprintf(stderr, "dspcon: exec %s: %s\n", bin, strerror(errno));
		_exit(127);
	}
	close(p[1]);
	relais_ordinaire();
	signal(SIGTERM, stop);
	signal(SIGINT, stop);
	signal(SIGHUP, stop);
	if (pidfile && (f = fopen(pidfile, "w"))) {
		fprintf(f, "%d\n", getpid());
		fclose(f);
	}

	/* relay the output of c54x_exe to the log, watch the socket and the join */
	t0 = now();
	for (;;) {
		struct pollfd pf = { p[0], POLLIN, 0 };
		int r = poll(&pf, 1, 100);
		ssize_t n;

		if (r > 0) {
			n = read(p[0], buf, sizeof(buf));
			if (n <= 0)
				break;
			if ((verb >= 1 || log) && write(out, buf, n) < 0)
				;
			for (i = 0; i < n; i++) {
				if (buf[i] == '\n' || ll == sizeof(line) - 1) {
					line[ll] = 0;
					if (ll)
						memcpy(last, line, ll + 1);
					/* quiet: what c54x_exe complains about is still said (« ROM missing »: it goes on
					 * without its ROM, and nothing else would tell) */
					if (verb < 1 && !log && (strstr(line, "missing") || strstr(line, "rror") || strstr(line, "ERR")
								  || strstr(line, "annot") || strstr(line, "ailed"))) {
						printf("dspcon: c54x_exe: %s\n", line);
						fflush(stdout);
					}
					ll = 0;
					/* [2026-12-06] hot plug: every QEMU that comes and goes */
					if (strstr(line, "ARM connected")) {
						joined++;
						role(joined == 1 ? "dspcon: synchronised on qosmocon (ARM connected)"
							     : "dspcon: qosmocon joined again (ARM connected): its firmware reboots the DSP");
					} else if (strstr(line, "ARM disconnected")) {
						role("dspcon: qosmocon left - the DSP waits for the next one (still on its socket)");
					}
				} else {
					line[ll++] = buf[i];
				}
			}
		}
		if (!ready && stat(sock, &sb) == 0 && S_ISSOCK(sb.st_mode)) {
			ready = 1;
			chmod(shm, 0666);
			printf("dspcon: DSP ready on %s (c54x_exe pid %d, ROM %s)\n", sock, dsp_pid, rom);
			fflush(stdout);
		}
		if (wait_s > 0 && !joined && now() - t0 > wait_s) {
			printf("dspcon: no QEMU on %s after %d s (CALYPSO_DSP_EXTERN=%s qosmocon ...)\n",
			       sock, wait_s, sock);
			fflush(stdout);
			wait_s = 0;
		}
	}
	if (waitpid(dsp_pid, &st, 0) < 0)
		return 1;
	if (WIFSIGNALED(st)) {
		printf("dspcon: c54x_exe killed by signal %d\n", WTERMSIG(st));
		return 128 + WTERMSIG(st);
	}
	if (verb < 1 && !log && WEXITSTATUS(st) != 0 && last[0])	/* quiet: its last word, when it fails */
		printf("dspcon: c54x_exe: %s\n", last);
	printf("dspcon: c54x_exe exited (%d)\n", WEXITSTATUS(st));
	return WEXITSTATUS(st);
}
