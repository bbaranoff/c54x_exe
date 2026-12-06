/* dspcon - the Calypso DSP for qosmocon: c54x_exe on the mask-ROM, ready for QEMU.
 *
 * [2026-12-04] The pendant of qosmocon (qosmo/tools/qosmocon): qosmocon starts
 * qemu-system-arm -M calypso and loads the ARM firmware, dspcon starts the
 * C54x on the TI mask-ROM (calypso_dsp.*.bin) and serves it to QEMU on a
 * socket. QEMU joins it through CALYPSO_DSP_EXTERN=<socket>; from then on the
 * DSP runs frame-locked on the ARM (src/pont.c: one GO per TDMA frame).
 *
 *   dspcon [-r ROMDIR] [-s SOCKET] [-L LOG] [-P PIDFILE] [-w SECONDS] [-- c54x_exe options]
 *
 *   -r  directory of calypso_dsp.*.bin          (default $GSM_ROOT, else /opt/GSM; c54x_exe --rom-dir)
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
#include <errno.h>
#include <fcntl.h>
#include <libgen.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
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

static void usage(const char *n)
{
	fprintf(stderr,
		"usage: %s [-r ROMDIR] [-s SOCKET] [-L LOG] [-P PIDFILE] [-w SECONDS] [-b C54X_EXE] [-- c54x_exe options]\n"
		"  c54x_exe on the TI mask-ROM, served to QEMU (qosmocon) on SOCKET:\n"
		"  CALYPSO_DSP_EXTERN=SOCKET qosmocon ... firmware.bin\n", n);
	exit(2);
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
static void role(const char *texte)
{
	int tty = isatty(2);
	fprintf(stderr, "%s%s%s\n", tty ? "\033[1;33m" : "", texte, tty ? "\033[0m" : "");
}

int main(int argc, char **argv)
{
	const char *rom = (getenv("GSM_ROOT") && *getenv("GSM_ROOT")) ? getenv("GSM_ROOT") : "/opt/GSM", *sock = "/tmp/calypso_dsp.sock", *log = NULL;
	const char *pidfile = NULL, *bin = NULL;
	const char *shm = getenv("CALYPSO_API_RAM_SHM") ? getenv("CALYPSO_API_RAM_SHM") : "/dev/shm/calypso_api_ram";
	int opt, wait_s = 0, p[2], out, i, st, a = 0, ready = 0, joined = 0;
	char **args, buf[4096], line[4096];
	size_t ll = 0;
	double t0;
	struct stat sb;
	FILE *f;
	role("dspcon : le téléphone, côté DSP - c54x_exe sur la ROM masque, servi à QEMU (qosmocon)");

	while ((opt = getopt(argc, argv, "+r:s:L:P:w:b:h")) != -1) {
		switch (opt) {
		case 'r': rom = optarg; break;
		case 's': sock = optarg; break;
		case 'L': log = optarg; break;
		case 'P': pidfile = optarg; break;
		case 'w': wait_s = atoi(optarg); break;
		case 'b': bin = optarg; break;
		default: usage(argv[0]);
		}
	}
	bin = c54x_binary(bin);
	interface_load();
	/* [2026-12-06] the pacing qosmocon gives QEMU by default (run.sh MODE=dsp: LOCKSTEP=1,
	 * STREAM=1): c54x_exe shows it in « clocking: ». Fallback when the interface does not set them. */
	setenv("CALYPSO_PONT_LOCKSTEP", "1", 0);
	setenv("CALYPSO_BSP_STREAM", "1", 0);

	args = calloc(argc + 8, sizeof(char *));
	args[a++] = (char *)bin;
	/* --arm first: the bench finds the DSP with pgrep 'c54x_exe --arm' */
	args[a++] = "--arm"; args[a++] = (char *)sock;
	args[a++] = "--rom-dir"; args[a++] = (char *)rom;
	for (i = optind; i < argc; i++)
		args[a++] = argv[i];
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
			if (write(out, buf, n) < 0)
				;
			for (i = 0; i < n; i++) {
				if (buf[i] == '\n' || ll == sizeof(line) - 1) {
					line[ll] = 0;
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
	printf("dspcon: c54x_exe exited (%d)\n", WEXITSTATUS(st));
	return WEXITSTATUS(st);
}
