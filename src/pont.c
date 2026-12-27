/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
/*
 * pont.c - server side of the ARM/DSP bridge.
 *
 * The ARM (osmocom-bb layer1) runs under QEMU (qosmo, CALYPSO_DSP_EXTERN=1);
 * the C54x runs in this process. Both share the API RAM through
 * /dev/shm/calypso_api_ram and lock step frame by frame over
 * /tmp/calypso_dsp.sock. The per-frame sequence below mirrors, section by
 * section, what qosmo-dsp/hw/arm/calypso/calypso_trx.c:calypso_tdma_tick()
 * does with its internal DSP; divergences between the two originate here.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <math.h>
#include <sys/stat.h>
#include <osmocom/core/bits.h>
#include <osmocom/coding/gsm0503_coding.h>
#include "calypso_c54x.h"
#include "calypso_bsp.h"
#include "calypso_twl3025.h"
#include "calypso_rhea_dma.h"
#include "calypso_a5.h"
#include "calypso_vsp.h"
#include "calypso_rif.h"
#include "hw/arm/calypso/calypso_api.h"
#include "hw/arm/calypso/calypso_dsp_pont.h"
#include "pont.h"
#include "tsp_tx.h"
#include "calypso_gmsk.h"
#include "cellule.h"
#include "montant.h"
#include "carte_tx.h"
#include "lai_dl.h"
#include "hw/arm/calypso/calypso_debug.h"

extern uint32_t g_c54x_exe_fn;          /* main.c: value returned by calypso_trx_get_fn() */

static volatile sig_atomic_t g_stop;
static void sur_signal(int sig) { (void)sig; g_stop = 1; }

/* COOPERATIVE STOP / GO ON THE RUNNING DSP (harvard.sh stop / go). */
#define PONT_PAUSE_FICHIER "/dev/shm/calypso_dsp_pause"
static volatile sig_atomic_t g_pause;
static void sur_pause(int sig) { g_pause = (sig == SIGUSR1); }
static void pause_ecrire(const C54xState *dsp, const char *etat)
{
    FILE *f = fopen(PONT_PAUSE_FICHIER ".tmp", "w");
    if (!f) return;
    fprintf(f, "ETAT %s\nFN %u\nPC %04x\nXPC %x\nIDLE %d\nRUNNING %d\nINSN %u\nLAST_PC %04x\nLAST_OP %04x\n",
            etat, g_c54x_exe_fn, dsp->pc & 0xffff, dsp->xpc, dsp->idle, dsp->running, dsp->insn_count,
            dsp->last_exec_pc, dsp->last_exec_op);
    fprintf(f, "A %llx\nB %llx\nT %x\nSP %x\nST0 %x\nST1 %x\nPMST %x\nIMR %x\nIFR %x\nBK %x\nBRC %x\nRSA %x\nREA %x\nTRN %x\n",
            (unsigned long long)(dsp->a & 0xFFFFFFFFFFULL), (unsigned long long)(dsp->b & 0xFFFFFFFFFFULL),
            dsp->t, dsp->sp, dsp->st0, dsp->st1, dsp->pmst, dsp->imr, dsp->ifr, dsp->bk, dsp->brc, dsp->rsa, dsp->rea, dsp->trn);
    for (int i = 0; i < 8; i++) fprintf(f, "AR%d %x\n", i, dsp->ar[i]);
    fprintf(f, "RPT %d %x %x\nDELAY %d %x\n", dsp->rpt_active, dsp->rpt_count, dsp->rpt_pc, dsp->delay_slots, dsp->delayed_pc);
    fclose(f);
    rename(PONT_PAUSE_FICHIER ".tmp", PONT_PAUSE_FICHIER);
}
static void pause_cooperative(C54xState *dsp)
{
    pause_ecrire(dsp, "pause");
    printf("pont : PAUSE (SIGUSR1) fn=%u pc=%04x xpc=%x idle=%d: state in %s, SIGUSR2 to resume\n",
           g_c54x_exe_fn, dsp->pc & 0xffff, dsp->xpc, dsp->idle, PONT_PAUSE_FICHIER);
    fflush(stdout);
    while (g_pause && !g_stop) usleep(10000);
    pause_ecrire(dsp, "reprise");
    printf("pont : RESUME fn=%u pc=%04x\n", g_c54x_exe_fn, dsp->pc & 0xffff);
    fflush(stdout);
}

C54xState *pont_allouer_dsp(void)
{
    size_t off = offsetof(C54xState, data) % 4096;
    size_t decal = off ? 4096 - off : 0;
    void *brut = NULL;
    if (posix_memalign(&brut, 4096, sizeof(C54xState) + 4096) != 0) {
        fprintf(stderr, "pont : posix_memalign\n");
        return NULL;
    }
    memset(brut, 0, sizeof(C54xState) + 4096);
    C54xState *s = (C54xState *)((char *)brut + decal);
    uint16_t *fenetre = &s->data[C54X_API_BASE];
    if (((uintptr_t)fenetre & 4095) != 0) {
        fprintf(stderr, "pont : API window not aligned (%p)\n", (void *)fenetre);
        return NULL;
    }

    int fd = shm_open(CALYPSO_PONT_SHM, O_RDWR | O_CREAT, 0666);
    if (fd < 0 && errno == EACCES) fd = shm_open(CALYPSO_PONT_SHM, O_RDWR, 0);
    if (fd < 0) {
        fprintf(stderr, "pont : shm_open(%s) : %s\n", CALYPSO_PONT_SHM, strerror(errno));
        return NULL;
    }
    if (fchmod(fd, 0666) < 0) {
        fprintf(stderr, "pont : fchmod(%s, 0666) : %s\n", CALYPSO_PONT_SHM, strerror(errno));
    }
    if (ftruncate(fd, CALYPSO_PONT_SHM_BYTES) < 0) {
        fprintf(stderr, "pont : ftruncate : %s\n", strerror(errno));
        close(fd);
        return NULL;
    }
    void *map = mmap(fenetre, CALYPSO_PONT_SHM_BYTES, PROT_READ | PROT_WRITE,
                     MAP_SHARED | MAP_FIXED, fd, 0);
    close(fd);
    if (map == MAP_FAILED || map != (void *)fenetre) {
        fprintf(stderr, "pont : mmap MAP_FIXED : %s\n", strerror(errno));
        return NULL;
    }
    memset(fenetre, 0, CALYPSO_PONT_SHM_BYTES);
    return s;
}

static bool envoyer(int fd, uint32_t type, uint32_t a, uint32_t b)
{
    CalypsoPontMsg m = { type, a, b };
    return send(fd, &m, sizeof(m), MSG_NOSIGNAL) == (ssize_t)sizeof(m);
}

static void sonde_dossier(const char *d)
{
    (void)mkdir(d, 0700);
}

static FILE *sonde_fopen(const char *nom, const char *mode)
{
    char d[128]; struct stat st;
    const char *b = strrchr(nom, '/');
    if (!b || (size_t)(b - nom) >= sizeof d) return NULL;
    memcpy(d, nom, (size_t)(b - nom)); d[b - nom] = 0;
    int dfd = open(d, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (dfd < 0 || fstat(dfd, &st) < 0 || st.st_uid != geteuid() || (st.st_mode & 022)) {
        static int dit;
        if (!dit++) fprintf(stderr, "[tx-sonde] %s refused (not a private directory of this user): probe off\n", d);
        if (dfd >= 0) close(dfd);
        return NULL;
    }
    int fd = openat(dfd, b + 1, O_WRONLY | O_CREAT | O_NOFOLLOW | O_CLOEXEC | (mode[0] == 'a' ? O_APPEND : O_TRUNC), 0600);
    close(dfd);
    if (fd < 0) return NULL;
    FILE *f = fdopen(fd, mode);
    if (!f) close(fd);
    return f;
}

static C54xState *dsp_global_tx;   /* the DSP, for the RACH dating outside the frame loop */

/* ── SHADOW MODE: the ROM encodes, the host encodes, both are compared ───────── PONT_TX_OMBRE=1. */
static int g_omb = -1, g_omb_att;
static uint8_t g_omb_l2[23];
static unsigned long g_omb_blocs, g_omb_parfaits, g_omb_ok[4], g_omb_n[4];
static int ombre_reglage(const char *nom, int max)
{
    const char *e = calypso_getenv(nom);
    int v = (e && *e) ? atoi(e) : -1;
    if (v < 0 || v > max) return -1;
    printf("  [ombre-dl] %s=%d: forced\n", nom, v);
    return v;
}
static void ombre_descendante(uint16_t *api_ram, uint32_t fn)
{
    /* -2: not read yet, -1: not forced. harvard finds these by name and writes them while the DSP runs */
    static volatile int mcc = -2, mnc = -2, lac = -2, ci = -2;
    static int sb = -2;
    if (lac == -2) lac = ombre_reglage("CALYPSO_SHADOW_LAC", 0xffff);
    if (ci == -2)  ci  = ombre_reglage("CALYPSO_SHADOW_CI", 0xffff);
    if (mcc == -2) mcc = ombre_reglage("CALYPSO_SHADOW_MCC", 999);
    if (mnc == -2) { const char *e = calypso_getenv("CALYPSO_SHADOW_MNC");       /* 01: 2 digits, 001: 3 digits */
                     mnc = ombre_reglage("CALYPSO_SHADOW_MNC", 999);
                     if (mnc >= 0 && strlen(e) > 2) mnc += 1000; }
    if (sb == -2)  { const char *e = calypso_getenv("CALYPSO_SHADOW_SB");
                     sb = (e && *e == '1') ? 1 : 0;
                     if (sb) printf("  [ombre-dl] SB a_sch forced to 40C3 2026 (CCC 2026; DESTRUCTIVE: sync loss)\n"); }
    if (!api_ram) return;
    LaiForce f = { mcc, mnc, lac, ci };
    const char *nom = lai_dl_poser(&api_ram[(API_NDB + NDB_A_CD) / 2 + 3], &f);   /* SI3, SI4, SI6, LU ACCEPT */
    static unsigned long n;
    if (nom && (++n <= 5 || n % 200 == 0))
        printf("  [ombre-dl] fn=%u %s: mcc %d mnc %d lac %d ci %d forced (-1: no; #%lu)\n",
               fn, nom, f.mcc, f.mnc >= 1000 ? f.mnc - 1000 : f.mnc, f.lac, f.ci, n);
    if (sb) {
        for (unsigned base = 0x0037; ; base = 0x004b) {    /* a_sch[0] R0=0x0837, R1=0x084b; index = adr - 0x0800 */
            api_ram[base] = 0x40c3; api_ram[base + 1] = 0x2026;   /* CCC 2026, readable marker */
            if (base == 0x004b) break;
        }
    }
}
static void tx_ombre_pose(const uint16_t *api_ram, int blud_avant)
{
    if (g_omb < 0) { const char *e = calypso_getenv("PONT_TX_OMBRE"); g_omb = (e && *e == '1'); if (g_omb) printf("  [ombre] active\n"); }
    if (!g_omb || !blud_avant) return;
    const uint16_t *w = &api_ram[(API_NDB + NDB_A_CU) / 2];
    for (int i = 0; i < 23; i += 2) {
        g_omb_l2[i] = (uint8_t)(w[3 + i / 2] & 0xff);
        if (i + 1 < 23) g_omb_l2[i + 1] = (uint8_t)(w[3 + i / 2] >> 8);
    }
    g_omb_att = 1;
}
static void tx_ombre_compare(const C54xState *dsp, uint32_t fn)
{
    if (g_omb <= 0 || !g_omb_att) return;
    g_omb_att = 0;
    ubit_t e[1024] = {0};
    if (gsm0503_xcch_encode(e, g_omb_l2) != 0) return;
    unsigned ok = 0, n = 0, okg[4] = {0}, ng[4] = {0};
    sonde_dossier("/tmp/tx-sonde");
    FILE *f = sonde_fopen("/tmp/tx-sonde/ombre.txt", "a");
    if (f) { fprintf(f, "# fn=%u L2=", fn); for (int i = 0; i < 23; i++) fprintf(f, "%02x ", g_omb_l2[i]); fprintf(f, "\n"); }
    for (int p = 0; p < 512; p++) {
        int i = g_carte_tx[p];
        if (i < 0) continue;
        unsigned bit = (dsp->data[0x4280 + p / 16] >> (15 - p % 16)) & 1u, att = e[i] & 1u;
        n++; ng[p / 128]++;
        if (bit == att) { ok++; okg[p / 128]++; }
        else if (f) fprintf(f, "  p=%d (g%d q=%d) i=%d rom=%u host=%u\n", p, p / 128, p % 128, i, bit, att);
    }
    if (f) fclose(f);
    FILE *g = sonde_fopen("/tmp/tx-sonde/reel.txt", "a");
    if (g) {
        for (int i = 0; i < 23; i++) fprintf(g, "%02x", g_omb_l2[i]);
        fprintf(g, " ");
        for (int w = 0; w < 32; w++) fprintf(g, "%04x", dsp->data[0x4280 + w]);
        fprintf(g, "\n"); fclose(g);
    }
    g_omb_blocs++; g_omb_parfaits += (ok == n);
    for (int g = 0; g < 4; g++) { g_omb_ok[g] += okg[g]; g_omb_n[g] += ng[g]; }
    printf("  [ombre] fn=%u L2=%02x %02x %02x.. %u/%u known bits identical (g0 %u/%u g1 %u/%u g2 %u/%u g3 %u/%u) | blocks=%lu perfect=%lu\n", fn,
           g_omb_l2[0], g_omb_l2[1], g_omb_l2[2], ok, n, okg[0], ng[0], okg[1], ng[1], okg[2], ng[2], okg[3], ng[3], g_omb_blocs, g_omb_parfaits);
    fflush(stdout);
}

/* UPLINK xCCH BURSTS SENT BY THE ROM -> pont.py. */
#define ROM_UL_SHM      "/dev/shm/calypso_xcch_ul_rom"
#define ROM_UL_SLOTS    8
#define ROM_UL_SLOT_SZ  1024    /* seq(4) fn(4) l2(23) .(1) bits(4 x 116 ubits) flux(4 x 116 ubits) */
#define ROM_UL_FLUX     0x3f9b  /* uplink A5 key stream the ROM XORs onto 0x3f8a (PROM0 0x85d1) */
#define ROM_UL_PTR      0x3d9b
#define ROM_UL_BURST    0x3f8a
static uint8_t g_romul_l2_pose[23];     /* last L2 posted in a_cu (tx_rom_pose) */
static void tx_rom_pose(const uint16_t *api_ram, int blud_avant)
{
    if (!blud_avant) return;
    const uint16_t *w = &api_ram[(API_NDB + NDB_A_CU) / 2];
    for (int i = 0; i < 23; i++)
        g_romul_l2_pose[i] = (uint8_t)(i & 1 ? w[3 + i / 2] >> 8 : w[3 + i / 2] & 0xff);
}

#define GSM_HYPERFRAME 2715648u
static struct { bool valide; uint32_t fn; bool dec_valide; int32_t dec; uint32_t tick, tick_dec; bool tache_tx; } g_tsp_fn;
static uint32_t gsmtime2fn(unsigned t1, unsigned t2, unsigned t3)
{
    return (1326u * t1 + 51u * ((t3 + 26u - t2) % 26u) + t3) % GSM_HYPERFRAME;
}
static void rach_dfn_noter(const C54xState *dsp, uint32_t tick);
static void scruter_ra_c(void);
static void rach_pend_echeance(uint32_t tick);
static struct { bool actif; uint32_t tick; uint8_t bits[148]; } g_rach_pend;
static uint32_t g_rom_emis_tick = 0xffffffffu;   /* last non-NB burst sent by the ROM (RACH) */
static void rach_pend_publier(uint32_t tick_emis, const char *quoi);
static void tx_tsp_dater(const C54xState *dsp, uint32_t tick)
{
    const uint16_t *api = &dsp->data[0x800];
    uint16_t v = api[(API_NDB + NDB_D_DSP_PAGE) / 2];
    unsigned pg = (v & B_GSM_PAGE) ? 1u : 0u;
    const uint16_t *w = &api[API_W_PAGE(pg) / 2];
    bool datee = (w[WP_D_TASK_D / 2] & 0x7fff) != 0 || (w[WP_D_TASK_U / 2] & 0x7fff) != 0;
    g_tsp_fn.tick = tick; g_tsp_fn.valide = false;
    g_tsp_fn.tache_tx = (v & B_GSM_TASK) && ((w[WP_D_TASK_RA / 2] & 0x7fff) != 0 || (w[WP_D_TASK_U / 2] & 0x7fff) != 0);
    if (v & B_GSM_TASK) rach_dfn_noter(dsp, tick);
    rach_pend_echeance(tick);
    if ((tick % 64u) == 0) scruter_ra_c();   /* RA_C read as it comes, not only at the next RACH */
    if (!(v & B_GSM_TASK) || !datee) return;
    unsigned t2 = w[12] & 0x1f, t3 = (w[12] >> 5) & 0x3f, t1 = w[13] & 0x7ff;
    if (t2 >= 26 || t3 >= 51) return;
    if (t1 == 0 && t2 == 0 && t3 == 0) return;
    g_tsp_fn.fn = gsmtime2fn(t1, t2, t3); g_tsp_fn.valide = true;
    g_tsp_fn.dec = (int32_t)((g_tsp_fn.fn + GSM_HYPERFRAME - (tick % GSM_HYPERFRAME)) % GSM_HYPERFRAME);
    g_tsp_fn.dec_valide = true;
    g_tsp_fn.tick_dec = tick;
    calypso_bsp_off_mobile_a5fn(tick, g_tsp_fn.fn);   /* the idle offset follows the dedicated one */
}
static uint32_t g_rach_ticks[16]; static unsigned g_rach_w;
static int rach_corr_idx_reset;
static void scruter_ra_c(void)
{
    static FILE *f; static long pos = -1;
    if (!f) {
        const char *e = calypso_getenv("CALYPSO_RVINTERF_LOG");
        f = fopen(e && *e ? e : "/tmp/c54x-pont/rvinterf.log", "r");
        if (!f) return;
        fseek(f, 0, SEEK_END); pos = ftell(f);
    }
    char l[256];
    clearerr(f); fseek(f, pos, SEEK_SET);
    while (fgets(l, sizeof l, f)) {
        pos = ftell(f);
        const char *p = strstr(l, "L1: RA_C");
        if (!p) continue;
        unsigned r = (unsigned)strtoul(p + 8, NULL, 10) % 42432u;
        /* the RACH whose tick is closest to r (mod 42432), among the last 16 */
        int best = -1; long bd = 1L << 30;
        for (unsigned k = 0; k < 16 && k < g_rach_w; k++) {
            uint32_t t = g_rach_ticks[(g_rach_w - 1 - k) % 16];
            uint32_t f0; if (!calypso_bsp_fn_mobile_du_tick(t, &f0)) f0 = t;
            long d = (long)((r + 42432u - f0 % 42432u) % 42432u); if (d > 21216) d -= 42432; if (d < 0) d = -d;
            if (d < bd) { bd = d; best = (int)((g_rach_w - 1 - k) % 16); }
        }
        if (best >= 0 && bd < 40) { calypso_bsp_off_mobile_rac(g_rach_ticks[best], r); rach_corr_idx_reset = 1; }
    }
}
static int rach_corr(uint32_t tick)
{
    static int on = -1, idx; static uint32_t t_prec; static unsigned dedie_prec; static bool vu;
    rach_corr_idx_reset = 0;
    static const int seq[5] = { 0, +1, -1, +2, -2 };   /* +-2 seen between two accesses */
    if (on < 0) { const char *e = calypso_getenv("CALYPSO_RACH_CORR"); on = !(e && *e == '0'); }
    if (!on) return 0;
    static int rot = -1;
    if (rot < 0) { const char *e = calypso_getenv("CALYPSO_RACH_ROTATION"); rot = (e && *e == '1'); }
    if (!vu || (uint32_t)(tick - t_prec) > 8) {      /* a new RACH (both paths land on the same tick) */
        scruter_ra_c();
        rach_corr_idx_reset = 0;
        g_rach_ticks[g_rach_w++ % 16] = tick;
        unsigned d = calypso_bsp_dedie_entrees();
        if (vu && d == dedie_prec && (uint32_t)(tick - t_prec) < 1000) {
            idx = (idx + 1) % 5;
            if (rot) printf("  [rach-corr] RACH with no channel since tick %u: correction %+d\n", t_prec, seq[idx]);
        }
        dedie_prec = d; t_prec = tick; vu = true;
    }
    return rot ? seq[idx] : 0;
}
/* RACH DATED BY d_fn. */
static struct { bool valide; uint32_t tick; unsigned fn104; } g_rach_dfn;
static void rach_dfn_noter(const C54xState *dsp, uint32_t tick)
{
    if (!dsp) return;
    const uint16_t *api = &dsp->data[0x800];
    uint16_t v = api[(API_NDB + NDB_D_DSP_PAGE) / 2];
    const uint16_t *w = &api[API_W_PAGE((v & B_GSM_PAGE) ? 1u : 0u) / 2];
    if (!(w[WP_D_TASK_RA / 2] & 0x7fff)) return;
    unsigned f104 = (unsigned)(w[WP_D_FN / 2] >> 8);
    if (f104 >= 104 || w[WP_D_FN / 2] == 0) return;
    g_rach_dfn.valide = true; g_rach_dfn.tick = tick; g_rach_dfn.fn104 = f104;
}
static bool rach_dfn_caler(uint32_t tick, uint32_t estime, uint32_t *fn)
{
    static int on = -1, k = 0;
    /* the TI firmware does not set d_fn on the RACH task (0 -> wrong alignment of +6): off by
     * default */
    if (on < 0) { const char *e = calypso_getenv("CALYPSO_RACH_DFN"); on = (e && *e == '1');
                  e = calypso_getenv("CALYPSO_RACH_DFN_K"); k = (e && *e) ? atoi(e) : 0; }
    if (!on || !g_rach_dfn.valide || (uint32_t)(tick - g_rach_dfn.tick + 2) > 4) return false;
    int d = ((int)g_rach_dfn.fn104 + k - (int)(estime % 104) + 2 * 104) % 104;
    if (d >= 52) d -= 104;
    if (d < -6 || d > 6) return false;
    *fn = (estime + GSM_HYPERFRAME + (uint32_t)d) % GSM_HYPERFRAME;
    static unsigned n;
    if (++n <= 40 || n % 100 == 0)
        printf("  [rach-dfn] tick=%u d_fn%%104=%u estimated=%u -> fn %u (%+d)\n", tick, g_rach_dfn.fn104, estime, *fn, d);
    return true;
}
static uint32_t tx_tsp_fn(uint32_t tick, int *source)
{
    if (g_tsp_fn.valide && g_tsp_fn.tick == tick) { *source = 1; return g_tsp_fn.fn; }
    static int ttl = -1;
    if (ttl < 0) { const char *e = calypso_getenv("CALYPSO_TSP_DEC_TTL"); ttl = (e && *e) ? atoi(e) : 102; }
    if (g_tsp_fn.dec_valide && (ttl == 0 || (uint32_t)(tick - g_tsp_fn.tick_dec) <= (uint32_t)ttl)) {
        *source = 2; return (uint32_t)((tick + (uint32_t)g_tsp_fn.dec) % GSM_HYPERFRAME);
    }
    scruter_ra_c();   /* the RA_C of the previous RACH BEFORE estimating */
    { uint32_t f, c; if (calypso_bsp_fn_mobile_du_tick(tick, &f)) { *source = 4;
          if (rach_dfn_caler(tick, f, &c)) { rach_corr(tick); return c; }   /* rach_corr: RACH queue for RA_C */
          return (uint32_t)((f + GSM_HYPERFRAME + rach_corr(tick)) % GSM_HYPERFRAME); } }
    /* firmware without a_a5fn (TI L1, Magnetite): the BTS frame of the TS0 alignment */
    { uint32_t f; if (calypso_bsp_fn_bts_du_tick(tick, &f)) { *source = 3; return f; } }
    *source = 0; return tick;
}
#define ROM_TX_SHM   "/dev/shm/calypso_tx_rom"
#define ROM_TX_SLOTS 256
#define ROM_TX_SZ    160
static int g_ring_fd = -1;
static uint32_t g_ring_w;
static bool ring_publier(int type, const uint8_t *bits, int tsc, int offset, uint8_t src, uint32_t fn_gsm)
{
    if (g_ring_fd < 0) {
        g_ring_fd = open(ROM_TX_SHM, O_RDWR | O_CREAT, 0666);
        if (g_ring_fd < 0 && errno == EACCES) g_ring_fd = open(ROM_TX_SHM, O_RDWR);
        if (g_ring_fd < 0 || ftruncate(g_ring_fd, 8 + ROM_TX_SLOTS * ROM_TX_SZ) < 0) return false;
        uint32_t h[2] = { 0, ROM_TX_SLOTS };
        if (pwrite(g_ring_fd, h, sizeof h, 0) < 0) return false;
    }
    uint8_t slot[ROM_TX_SZ] = {0};
    g_ring_w++;
    memcpy(slot, &g_ring_w, 4); memcpy(slot + 4, &fn_gsm, 4);
    slot[8] = (uint8_t)type; slot[9] = (uint8_t)(tsc < 0 ? 0xff : tsc); slot[10] = (uint8_t)(offset < 0 ? 0xff : offset);
    slot[11] = src;
    memcpy(slot + 12, bits, 148);
    off_t off = 8 + (off_t)((g_ring_w - 1) % ROM_TX_SLOTS) * ROM_TX_SZ;
    return pwrite(g_ring_fd, slot, sizeof slot, off) >= 0 && pwrite(g_ring_fd, &g_ring_w, 4, 0) >= 0;
}
static int trx_page_mode(void)
{
    static int m = -1;
    if (m < 0) { const char *e = calypso_getenv("CALYPSO_BSP_TRX"); m = (e && *e == '1') ? 1 : 0; }
    return m;
}
static void tx_tsp_publier(const C54xState *dsp, uint32_t fn)
{
    static int actif = -1;
    static unsigned n_rach, n_nb, n_inconnu, n_sb, n_dummy, n_fb;
    static int chaque = -1;
    if (actif < 0) {
        const char *e = calypso_getenv("MONTANT_ROM_TX"); actif = !(e && *e == '0');
        e = calypso_getenv("MONTANT_ROM_TX_CHAQUE"); chaque = (e && *e == '1') ? 1 : 0;
        if (chaque) printf("  [rom-tx] MONTANT_ROM_TX_CHAQUE=1: one burst published on EVERY frame with a TX task (TRX mode)\n");
        if (trx_page_mode()) { actif = 0; printf("  [rom-tx] TRX mode: bursts are published from the extcode page (tx_page_publier), not from the TSP script\n"); }
        else printf("  [rom-tx] final uplink burst from the ROM (TSP script 0x3cbb) -> %s: %s\n", ROM_TX_SHM,
               actif ? "active" : "off (MONTANT_ROM_TX=0)");
    }
    if (!actif) return;
    struct tsp_tx_burst b; bool nouveau = false;
    if (!tsp_tx_lire(dsp->data, &b, &nouveau)) return;
    if (!nouveau && !(chaque && g_tsp_fn.tache_tx && g_tsp_fn.tick == fn)) return;
    /* THE EXTCODE'S SCH (trx firmware) COMES OUT HALF WRONG ON THIS BENCH. */
    if (b.type == TSP_TX_SB && chaque) {
        static int recode = -1; static unsigned n_sb, n_recodes, n_sans_page, n_bits_faux;
        if (recode < 0) { const char *e = calypso_getenv("MONTANT_ROM_TX_SB_RECODE"); recode = !(e && *e == '0'); }
        if (recode) {
            n_sb++;
            /* Both pages each carry an sch word: that of this SB and that of the previous SB (10 or
             * 11 frames earlier). */
            int fait = 0; uint32_t fn_best = 0; ubit_t code_best[78];
            for (unsigned base = 0x2000; base <= 0x2200; base += 0x200) {
                uint32_t sch = dsp->data[base + 32] | ((uint32_t)dsp->data[base + 33] << 16);
                uint8_t info[4] = { sch & 0xff, (sch >> 8) & 0xff, (sch >> 16) & 0xff, (sch >> 24) & 0xff };
                ubit_t code[78];
                if (gsm0503_sch_encode(code, info) < 0) continue;
                if (memcmp(code, b.bits + 3, 39) != 0) continue;         /* not the page of this burst */
                uint32_t t1 = ((sch >> 23) & 1) | ((sch >> 7) & 0x1fe) | ((sch & 3) << 9);
                uint32_t t2 = (sch >> 18) & 0x1f, t3 = (((sch >> 24) & 1) | (((sch >> 16) & 3) << 1)) * 10 + 1;
                uint32_t fnsb = 51 * 26 * t1 + 51 * ((t3 + 26 - t2) % 26) + t3;
                if (!fait || (int32_t)(fnsb - fn_best) > 0) { fn_best = fnsb; memcpy(code_best, code, sizeof code); }
                fait = 1;
            }
            if (fait) {
                int faux = 0;
                for (int k = 0; k < 39; k++) faux += (b.bits[106 + k] != code_best[39 + k]);
                n_bits_faux += (unsigned)faux;
                if (faux) { memcpy(b.bits + 106, code_best + 39, 39); n_recodes++; }
            } else n_sans_page++;
            if (n_sb <= 3 || n_sb % 1000 == 0)
                printf("  [rom-tx] SB re-encoded (SCH prosthesis): %u SB, %u re-encoded, %u without sch page, %.1f wrong bits/SB on average\n",
                       n_sb, n_recodes, n_sans_page, n_sb ? (double)n_bits_faux / n_sb : 0.0);
        }
    }
    if (b.type != TSP_TX_NB) g_rom_emis_tick = fn;
    if (g_rach_pend.actif && b.type != TSP_TX_NB && (uint32_t)(fn - g_rach_pend.tick) <= 2)
        rach_pend_publier(fn, "ROM transmission");
    int src = 0;
    uint32_t fn_gsm = tx_tsp_fn(fn, &src);
    uint8_t octet_src = (uint8_t)src;
    {
        uint32_t fa;
        if (b.type == TSP_TX_NB && calypso_a5_dernier(&fa)) {
            int32_t d = (int32_t)((fn_gsm + GSM_HYPERFRAME - fa) % GSM_HYPERFRAME);
            if (d <= 1 || d >= (int32_t)GSM_HYPERFRAME - 1) octet_src |= 0x80;
            /* [2026-12-17] CONTROLE A5 MONTANT : trame annoncee a la BTS (fn_gsm) contre le COUNT du
             * dernier calcul A5 (fa). La BTS dechiffre avec fn_gsm : un ecart et elle ne voit jamais de
             * trame chiffree valide, ne passe pas le descendant en chiffre, le mobile perd tout. */
            {
                static unsigned long h[9], n; int32_t e = d > (int32_t)GSM_HYPERFRAME / 2 ? d - (int32_t)GSM_HYPERFRAME : d;
                h[e >= -3 && e <= 3 ? e + 3 : 7]++; if (src != 1) h[8]++;
                if (++n == 1 || n % 400 == 0) {
                    printf("  [a5-ul] %lu NB : fn-COUNT -3:%lu -2:%lu -1:%lu 0:%lu +1:%lu +2:%lu +3:%lu hors:%lu | datation hors a_a5fn:%lu (derniere src=%d e=%d)\n",
                           n, h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8], src, (int)e);
                    fflush(stdout);
                }
            }
        }
    }
    /* bits 4-6: the timeslot the firmware transmits on (TCH TS1..7; 0 = TS0): the air carries the
     * burst at this TRX timeslot */
    octet_src |= (uint8_t)((montant_tn_dedie() & 7) << 4);
    if (!ring_publier(b.type, b.bits, b.tsc, b.offset, octet_src, fn_gsm)) { actif = 0; return; }
    uint32_t w_compte = g_ring_w;
    if (b.type == TSP_TX_RACH) n_rach++; else if (b.type == TSP_TX_NB) n_nb++; else if (b.type == TSP_TX_SB) n_sb++; else if (b.type == TSP_TX_DUMMY) n_dummy++; else if (b.type == TSP_TX_FB) n_fb++; else n_inconnu++;
    static int nlog;
    if (nlog++ < 6 || (b.type == TSP_TX_RACH && n_rach <= 3))
        printf("  [rom-tx] #%u tick=%u fn=%u (%s) %s%s offset=%d @%04x: %s...\n", w_compte, fn, fn_gsm,
               src == 1 ? "a_a5fn" : src == 2 ? "tick+dec" : src == 3 ? "BSP alignment" : "BARE TICK",
               b.type == TSP_TX_RACH ? "RACH" : b.type == TSP_TX_NB ? "NB" : b.type == TSP_TX_SB ? "SB" : b.type == TSP_TX_DUMMY ? "DUMMY" : b.type == TSP_TX_FB ? "FB" : "?", b.type == TSP_TX_NB ? (char[]){' ', 'T', 'S', 'C', (char)('0' + b.tsc), 0} : "",
               b.offset, b.adresse, (char[]){ '0' + b.bits[0], '0' + b.bits[1], '0' + b.bits[2], '0' + b.bits[3], '0' + b.bits[4], '0' + b.bits[5], '0' + b.bits[6], '0' + b.bits[7], 0 });
    if ((n_rach + n_nb + n_sb + n_dummy + n_fb + n_inconnu) % 2000 == 0)
        printf("  [rom-tx] %u bursts published: RACH %u, NB %u, SB %u, DUMMY %u, FB %u, unknown %u\n", n_rach + n_nb + n_sb + n_dummy + n_fb + n_inconnu, n_rach, n_nb, n_sb, n_dummy, n_fb, n_inconnu);
}

static uint16_t g_apm_tick_r[2][4];
static void apm_trace_tick(const uint16_t *api_ram, uint32_t tick, uint32_t b)
{
    for (int pg = 0; pg < 2; pg++) {
        const uint16_t *r = &api_ram[API_R_PAGE(pg) / 2];
        g_apm_tick_r[pg][0] = r[4]; g_apm_tick_r[pg][1] = r[12]; g_apm_tick_r[pg][2] = r[13]; g_apm_tick_r[pg][3] = r[14];
    }
    (void)tick; (void)b;
}
static void apm_trace_done(const uint16_t *api_ram, uint16_t avant[2][4]);
static void apm_jamais_nul_corps(uint16_t *api_ram);
static void apm_jamais_nul(uint16_t *api_ram)
{
    uint16_t done_avant[2][4];
    for (int pg = 0; pg < 2; pg++) {
        const uint16_t *r = &api_ram[API_R_PAGE(pg) / 2];
        done_avant[pg][0] = r[4]; done_avant[pg][1] = r[12]; done_avant[pg][2] = r[13]; done_avant[pg][3] = r[14];
    }
    apm_jamais_nul_corps(api_ram);
    apm_trace_done(api_ram, done_avant);
}
static void apm_jamais_nul_corps(uint16_t *api_ram)
{
    /* TI firmware: noise instead of zeros, a PM = 0 makes its L1 reset the DSP (L1 recovery). */
    static int env = -2;
    if (env == -2) { const char *e = calypso_getenv("CALYPSO_BSP_BRUIT_FOND"); env = (e && *e) ? (*e == '1') : -1; }
    if (!(env == 1 || (env < 0 && calypso_bsp_firmware_ti()))) return;
    for (int pg = 0; pg < 2; pg++) {
        uint16_t *a = &api_ram[(API_R_PAGE(pg) + RP_A_PM) / 2];
        uint16_t avant[3] = { a[0], a[1], a[2] };
        int depile[3] = { -2, -2, -2 };
        for (int k = 0; k < 3; k++)
            if ((a[k] >> 5) == 0) a[k] = calypso_bsp_rssi_apm();
        /* PROBE [apm-fort]: PMs replaced with the MAV of a REAL burst (idle, ARFCN 1), or a frame
         * where a window received one. */
        {
            static unsigned long b_burst, b_bruit, b_vide, b_t0; static uint32_t b_tick;
            for (int k = 0; k < 3; k++) {
                if (depile[k] >= 5000) b_burst++; else if (depile[k] >= 0) b_bruit++; else if (depile[k] == -1) b_vide++;
            }
            if (g_c54x_exe_fn - b_tick >= 255) {
                b_tick = g_c54x_exe_fn;
                printf("  [apm-bilan] fn=%u over 255 frames: PM <- burst %lu, <- noise %lu, queue empty %lu\n",
                       g_c54x_exe_fn, b_burst, b_bruit, b_vide);
                b_burst = b_bruit = b_vide = 0; (void)b_t0;
            }
        }
        static unsigned n_fort;
        if ((calypso_bsp_pm_mav_fort() || depile[0] >= 5000 || depile[1] >= 5000 || depile[2] >= 5000) &&
            (n_fort++ < 20 || n_fort % 50 == 0)) {
            char t[256]; calypso_bsp_pm_mav_texte(t, sizeof t);
            uint16_t *r = &api_ram[API_R_PAGE(pg) / 2];
            printf("  [apm-fort] page=%d d_task_md=%04x d_task_d=%04x a_pm %04x->%04x %04x->%04x %04x->%04x popped %d %d %d | mav %s\n",
                   pg, r[4], r[0], avant[0], a[0], avant[1], a[1], avant[2], a[2], depile[0], depile[1], depile[2], t);
        }
    }
    for (int pg = 0; pg < 2; pg++) {
        uint16_t *r = &api_ram[API_R_PAGE(pg) / 2];
        if (((r[0] & 0x7fff) || (r[4] & 0xff)) && (r[9] >> 5) == 0) r[9] = calypso_bsp_rssi_apm();
    }
    for (int pg = 0; pg < 2; pg++) {
        uint16_t *r = &api_ram[API_R_PAGE(pg) / 2];
        uint16_t md = r[4];
        if (!(md & 0x200)) continue;
        int n = md & 0xff; if (n > 8) n = 8;
        uint16_t avant[8];
        for (int k = 0; k < n; k++) avant[k] = r[12 + k];
        for (int k = 3; k < n; k++)      /* 15..19: not written by the DSP on this path, rest of the queue */
            if ((r[12 + k] >> 5) == 0) r[12 + k] = calypso_bsp_rssi_apm_suivante(NULL);
        /* PROBE [apm]: in idle (Magnetite) the BA measurement of ARFCN 1 can fall to the floor even
         * with one MAV per window. */
        static unsigned long n_apm;
        if (++n_apm <= 60 || n_apm % 200 == 0) {
            char t[256]; calypso_bsp_pm_mav_texte(t, sizeof t);
            printf("  [apm] #%lu page=%d md=%04x n=%d :", n_apm, pg, md, n);
            for (int k = 0; k < n; k++) printf(" %04x->%04x", avant[k], r[12 + k]);
            printf(" | mav %s\n", t);
        }
    }
}

static void apm_trace_done(const uint16_t *api_ram, uint16_t avant[2][4])
{
    return;
}

static int rach_emission_on(void)
{
    static int on = -1;
    if (on < 0) { const char *e = calypso_getenv("CALYPSO_RACH_EMISSION"); on = !(e && *e == '0'); }
    return on;
}
static void rach_pend_publier(uint32_t tick_emis, const char *quoi)
{
    if (!g_rach_pend.actif) return;
    g_rach_pend.actif = false;
    uint32_t f; int src = 3;
    if (!calypso_bsp_fn_bts_du_tick(tick_emis, &f)) { f = tx_tsp_fn(tick_emis, &src); }
    rach_corr(g_rach_pend.tick);   /* RACH queue (RA_C reading) */
    if (!ring_publier(TSP_TX_RACH, g_rach_pend.bits, -1, 8, (uint8_t)src, f)) return;
    static unsigned n;
    if (++n <= 40 || n % 100 == 0)
        printf("  [rach-air] RACH set tick=%u, sent tick=%u (%s) -> BTS fn %u published to the air [%u]\n",
               g_rach_pend.tick, tick_emis, quoi, f, n);
}
static void rach_pend_echeance(uint32_t tick)
{
    if (g_rach_pend.actif && (uint32_t)(tick - g_rach_pend.tick) >= 3)
        rach_pend_publier(g_rach_pend.tick + 1, "no transmission seen, set+1");
}
void tx_rach_vers_air(uint8_t ra, uint8_t bsic, uint32_t tick)
{
    static int env = -2;
    if (env == -2) { const char *e = calypso_getenv("CALYPSO_RACH_VERS_AIR"); env = (e && *e) ? (*e == '1') : -1; }
    if (!(env == 1 || (env < 0 && calypso_bsp_firmware_ti()))) return;
    /* the WHOLE ACCESS BURST (05.02 5.2.7), like the ROM path (tsp_tx.c, offset 8): 8 extended tail
     * bits, 41 of sync, the 36 coded ones, 3 of tail. */
    static const char queue[] = "00111010", sync[] = "01001011011111111001100110101010001111000";
    uint8_t code[36], bits[148] = {0};
    if (gsm0503_rach_ext_encode(code, ra, bsic, false) < 0) return;
    for (int i = 0; i < 8; i++) bits[i] = (uint8_t)(queue[i] - '0');
    for (int i = 0; i < 41; i++) bits[8 + i] = (uint8_t)(sync[i] - '0');
    memcpy(bits + 49, code, 36);
    if (rach_emission_on()) {
        if (g_rach_pend.actif) rach_pend_publier(g_rach_pend.tick + 1, "replaced");
        g_rach_pend.actif = true; g_rach_pend.tick = tick; memcpy(g_rach_pend.bits, bits, 148);
        if (g_rom_emis_tick == tick) rach_pend_publier(tick, "ROM transmission, same tick");   /* already transmitted */
        return;
    }
    int src = 0;
    rach_dfn_noter(dsp_global_tx, tick);
    uint32_t fn_gsm = tx_tsp_fn(tick, &src);
    if (!ring_publier(TSP_TX_RACH, bits, -1, 8, (uint8_t)src, fn_gsm)) return;
    static unsigned n;
    if (++n <= 20 || n % 100 == 0)
        printf("  [rach-air] RACH ra=0x%02x bsic=%u tick=%u -> BTS fn %u (%s) published to the air [%u]\n",
               ra, bsic, tick, fn_gsm, src == 1 ? "a_a5fn" : src == 2 ? "tick+dec" : src == 3 ? "BSP alignment" : src == 4 ? "mobile fn (SB)" : "BARE TICK", n);
}

/* TRX MODE: PUBLICATION FROM THE EXTCODE PAGE. */
static void tx_page_publier(const C54xState *dsp, uint32_t tick, int w_page)
{
    static int nslots = -1, tx_start = 0; static unsigned n_pub;
    static const char DUMMY_148[] = "0001111101101110110000010100100111000001001000100000001111100011100010111000101110001010111010010100011001100111001111010011111000100101111101010000";
    static const char *const TSC8[8] = {
        "00100101110000100010010111", "00101101110111100010110111", "01000011101110100100001110",
        "01000111101101000100011110", "00011010111001000001101011", "01001110101100000100111010",
        "10100111110110001010011111", "11101111000100101110111100" };
    if (nslots < 0) {
        const char *e = calypso_getenv("CALYPSO_TRX_TX_SLOTS"); nslots = (e && *e) ? atoi(e) : 1;
        if (nslots < 1) nslots = 1;
        if (nslots > 8) nslots = 8;
        e = calypso_getenv("CALYPSO_TRX_TX_START"); tx_start = (e && *e) ? atoi(e) & 7 : 0;
        printf("  [rom-tx] publishing from the extcode page: %d TX slot(s) starting at TS%d\n", nslots, tx_start);
    }
    const uint16_t *db = &dsp->data[w_page ? 0x2200 : 0x2000];
    uint32_t fn_tag = tick - 1;                       /* the DSP frame where these bursts left */
    int tsc = dsp->data[0x2401] & 7;
    for (int p = 0; p < nslots; p++) {
        unsigned cmd = db[2 * p], ptr = db[2 * p + 1];
        uint8_t bits[148]; int type, offset = 0, tscp = -1;
        memset(bits, 0, sizeof bits);
        switch (cmd) {
        case 1: type = TSP_TX_FB; break;                                          /* 148 zeros */
        case 2: {
            uint32_t sch = db[32] | ((uint32_t)db[33] << 16);
            uint8_t info[4] = { sch & 0xff, (sch >> 8) & 0xff, (sch >> 16) & 0xff, (sch >> 24) & 0xff };
            ubit_t code[78];
            if (gsm0503_sch_encode(code, info) < 0) continue;
            static const char SYNC_SB[] = "1011100101100010000001000000111100101101010001010111011000011011";
            for (int k = 0; k < 39; k++) { bits[3 + k] = code[k]; bits[106 + k] = code[39 + k]; }
            for (int k = 0; k < 64; k++) bits[42 + k] = (uint8_t)(SYNC_SB[k] - '0');
            type = TSP_TX_SB;
            break; }
        case 3: for (int k = 0; k < 148; k++) bits[k] = (uint8_t)(DUMMY_148[k] - '0'); type = TSP_TX_DUMMY; break;
        case 5: {                                                                  /* NB: 116 bits + TSC */
            if (ptr + 8 > 0x200) continue;
            const uint16_t *w = &db[ptr];
            uint8_t pb[15];
            for (int k = 0; k < 7; k++) { pb[2 * k] = w[k] >> 8; pb[2 * k + 1] = w[k] & 0xff; }
            pb[14] = w[7] >> 8;
            for (int k = 0; k < 58; k++) bits[3 + k] = (pb[k >> 3] >> (7 - (k & 7))) & 1;          /* 57 data + hl */
            for (int k = 0; k < 58; k++) bits[87 + k] = (pb[(58 + k) >> 3] >> (7 - ((58 + k) & 7))) & 1;   /* hu + 57 data */
            for (int k = 0; k < 26; k++) bits[61 + k] = (uint8_t)(TSC8[tsc][k] - '0');
            type = TSP_TX_NB; tscp = tsc;
            break; }
        default: continue;                                                         /* 0 (nothing) or AB */
        }
        uint8_t src = (uint8_t)(((tx_start + p) & 7) << 4);
        ring_publier(type, bits, tscp, offset, src, fn_tag);
        n_pub++;
        if (n_pub <= 4 || n_pub % 20000 == 0)
            printf("  [rom-tx] page: #%u tick=%u slot %d (TS%d) cmd=%u -> %s\n", n_pub, fn_tag, p, (tx_start + p) & 7, cmd,
                   type == TSP_TX_FB ? "FB" : type == TSP_TX_SB ? "SB" : type == TSP_TX_DUMMY ? "DUMMY" : "NB");
    }
}

static void tx_rom_publier(const C54xState *dsp, uint32_t fn)
{
    static int actif = -1, fd = -1;
    static uint16_t prev;
    static unsigned masque;
    static uint8_t l2[23], bits[4 * 116], flux[4 * 116];
    static uint32_t w_compte, fn0;
    if (actif < 0) {
        const char *e = calypso_getenv("MONTANT_ROM_UL"); actif = !(e && *e == '0');
        prev = dsp->data[ROM_UL_PTR];
        printf("  [rom-ul] uplink xCCH bursts from the ROM (0x3f8a) -> %s: %s\n", ROM_UL_SHM, actif ? "active" : "off (MONTANT_ROM_UL=0)");
    }
    if (!actif) return;
    uint16_t p = dsp->data[ROM_UL_PTR];
    if (p == prev) return;
    prev = p;
    if (p < 0x4280 || p >= 0x42a0 || (p - 0x4280) % 8) { masque = 0; return; }
    unsigned b = ((p - 0x4280) / 8 + 3) & 3;
    if (b == 0) { masque = 0; memcpy(l2, g_romul_l2_pose, 23); fn0 = fn; }
    uint8_t *o = &bits[b * 116], *x = &flux[b * 116];
    for (int i = 0; i < 116; i++) {
        /* 57 data, hl, hu, 57 data. */
        int k = i < 57 ? i : (i < 59 ? 126 + (i - 57) : i - 2);
        o[i] = (dsp->data[ROM_UL_BURST + k / 16] >> (15 - k % 16)) & 1;
        x[i] = (dsp->data[ROM_UL_FLUX + k / 16] >> (15 - k % 16)) & 1;
    }
    masque |= 1u << b;
    if (b != 3) return;
    if (masque != 0xf) { masque = 0; return; }
    masque = 0;
    if (fd < 0) {
        fd = open(ROM_UL_SHM, O_RDWR | O_CREAT, 0666);
        if (fd < 0 && errno == EACCES) fd = open(ROM_UL_SHM, O_RDWR);
        if (fd < 0 || ftruncate(fd, 8 + ROM_UL_SLOTS * ROM_UL_SLOT_SZ) < 0) { actif = 0; return; }
        uint32_t h[2] = { 0, ROM_UL_SLOTS };
        if (pwrite(fd, h, sizeof h, 0) < 0) { actif = 0; return; }
    }
    uint8_t slot[ROM_UL_SLOT_SZ] = {0};
    w_compte++;
    memcpy(slot, &w_compte, 4); memcpy(slot + 4, &fn0, 4);
    memcpy(slot + 8, l2, 23); memcpy(slot + 32, bits, sizeof bits); memcpy(slot + 32 + sizeof bits, flux, sizeof flux);
    off_t off = 8 + (off_t)((w_compte - 1) % ROM_UL_SLOTS) * ROM_UL_SLOT_SZ;
    if (pwrite(fd, slot, sizeof slot, off) < 0 || pwrite(fd, &w_compte, 4, 0) < 0) return;
    static int nlog;
    if (nlog++ < 4) printf("  [rom-ul] block %u published (fn burst0=%u, L2=%02x %02x %02x..)\n", w_compte, fn0, l2[0], l2[1], l2[2]);
}

double pont_dsp_mhz = 104.0;
static uint64_t g_cyc_trame0;
static bool g_cyc_plafond;               /* set by the first TICK: the cap only applies to the live path */
static uint64_t cyc_budget(void) { return (uint64_t)(pont_dsp_mhz * 1e6 * 120.0 / 26000.0); }   /* 120/26 ms */
#define FIN_DE_TRAME (1 << 30)          /* instruction budget of the end of frame under the cycle cap */

static int c54x_run_plafond(C54xState *dsp, int budget)
{
    int fait = 0;
    while (fait < budget && !dsp->idle && dsp->running) {
        int n = budget - fait;
        if (dsp->cyc_tab && g_cyc_plafond) {
            uint64_t c = dsp->cyc_compte - g_cyc_trame0, b = cyc_budget();
            if (c >= b) break;
            if ((uint64_t)n > (b - c + 3) / 4) n = (int)((b - c + 3) / 4);   /* 4 cycles per insn at most: no overshoot past a few cycles */
            if (n < 1) n = 1;
        }
        int ex = c54x_run(dsp, n);
        fait += ex;
        if (ex <= 0) break;
    }
    return fait;
}

/* MID-FRAME INJECTION (PONT_RX_MODE=milieu, the default). */
static bool g_tick_irq_trame = true;   /* TICK.b bit 16: the ARM armed the DSP frame interrupt */
static struct { bool actif; const char *iq_mode; int amp; uint32_t fn; unsigned long *injectes; bool udp; } g_inj;
static void injecter_burst(C54xState *dsp, const char *iq_mode, int amp, uint32_t fn, unsigned long *injectes);

/* TCH RECORDER (ARM side). */
static uint16_t g_enreg_api[CALYPSO_API_WORDS];
static bool g_enreg_api_ok;
static void enreg_api_prendre(const uint16_t *api_ram)
{
    static int actif = -1;
    if (actif < 0) {
        const char *e = calypso_getenv("CALYPSO_REJEU_ENREG");
        actif = !(e && *e == '0');
    }
    if (!actif) return;
    memcpy(g_enreg_api, api_ram, sizeof g_enreg_api);
    g_enreg_api_ok = true;
}
static void enreg_api_diff(const uint16_t *api_ram, uint32_t tick, int fenetre)
{
    FILE *f = calypso_bsp_enreg_fichier();
    if (!f || !g_enreg_api_ok) return;
    static uint8_t buf[8 + 4 * CALYPSO_API_WORDS];
    unsigned n = 0;
    for (unsigned i = 0; i < CALYPSO_API_WORDS; i++) {
        if (api_ram[i] == g_enreg_api[i]) continue;
        uint8_t *q = buf + 8 + 4 * n++;
        q[0] = i >> 8; q[1] = i; q[2] = api_ram[i] >> 8; q[3] = api_ram[i];
    }
    buf[0] = 'A'; buf[1] = tick >> 24; buf[2] = tick >> 16; buf[3] = tick >> 8; buf[4] = tick;
    buf[5] = (uint8_t)fenetre; buf[6] = n >> 8; buf[7] = n;
    fwrite(buf, 1, 8 + 4 * n, f);
    fflush(f);
}
/* Starting state, once, at the first recorded TICK (DSP handed over, at rest): 'S' whole API RAM,
 * 'D' registers then data memory of the C54x. */
typedef struct {
    int64_t a, b; uint16_t ar[8], t, trn, sp, bk, brc, rsa, rea, st0, st1, pmst, imr, ifr, xpc;
    uint32_t pc; uint8_t idle, running;
} EnregRegs;
static void enreg_base(FILE *f, const C54xState *dsp, const uint16_t *api_ram, uint32_t tick)
{
    uint8_t h[5] = { 'S', tick >> 24, tick >> 16, tick >> 8, tick };
    fwrite(h, 1, 5, f);
    fwrite(api_ram, sizeof(uint16_t), CALYPSO_API_WORDS, f);
    EnregRegs r = { .a = dsp->a, .b = dsp->b, .t = dsp->t, .trn = dsp->trn, .sp = dsp->sp, .bk = dsp->bk,
                    .brc = dsp->brc, .rsa = dsp->rsa, .rea = dsp->rea, .st0 = dsp->st0, .st1 = dsp->st1,
                    .pmst = dsp->pmst, .imr = dsp->imr, .ifr = dsp->ifr, .xpc = dsp->xpc, .pc = dsp->pc,
                    .idle = dsp->idle, .running = dsp->running };
    memcpy(r.ar, dsp->ar, sizeof r.ar);
    h[0] = 'D';
    fwrite(h, 1, 5, f);
    fwrite(&r, sizeof r, 1, f);
    fwrite(dsp->data, sizeof(uint16_t), C54X_DATA_SIZE, f);
    /* 'P': the low PROGRAM memory 0x0000-0x7FFF. */
    h[0] = 'P';
    fwrite(h, 1, 5, f);
    fwrite(dsp->prog, sizeof(uint16_t), 0x8000, f);
}
static void enreg_tick(const C54xState *dsp, const uint16_t *api_ram, uint32_t tick, bool irq, bool deux, long budget)
{
    FILE *f = calypso_bsp_enreg_fichier();
    if (!f) return;
    static bool base;
    if (!base) { base = true; enreg_base(f, dsp, g_enreg_api_ok ? g_enreg_api : api_ram, tick); }
    uint8_t h[10] = { 'T', tick >> 24, tick >> 16, tick >> 8, tick, (uint8_t)((irq ? 1 : 0) | (deux ? 2 : 0)),
                      (uint8_t)(budget >> 24), (uint8_t)(budget >> 16), (uint8_t)(budget >> 8), (uint8_t)budget };
    fwrite(h, 1, sizeof h, f);
}

/* THE DSP AND THE ARM IN PARALLEL (PONT_DONE_TOT, 1 by default). */
static int g_done_tot = -1;
static int g_reste_b;

static uint32_t jouer_trame(C54xState *dsp, long budget, bool *init_done, uint32_t *insns, int phase)
{
    uint32_t drapeaux = 0;
    uint32_t avant = dsp->insn_count;
    static int fait_a;          /* phase A instructions, charged to phase B's budget */
    static bool etait_idle_a;   /* idle state at the frame start, for PONT_DONE_API_IRQ */

    if (phase == 2) goto phase_b;

    if (dsp->running && !*init_done) {
        if (!dsp->idle) {
            c54x_run(dsp, (int)budget);
        }
        if (dsp->idle) {
            *init_done = true;
            drapeaux |= PONT_DONE_INIT;
        }
    }
    if (dsp->running) {
        etait_idle_a = dsp->idle;
        /* Wake on a level-held or pending interrupt. */
        if (dsp->idle && calypso_rhea_dma_irq_level() && (dsp->imr & (1u << 14)) &&
            !(dsp->ifr & (1u << 14)))
            c54x_interrupt_ex(dsp, 30, 14);
        if (dsp->idle && (dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800))
            dsp->idle = false;
        if ((dsp->imr & (1u << C54X_IT_TPU_FRAME_BIT)) && g_tick_irq_trame) {
            if (dsp->idle && montant_sur_tch() && calypso_rhea_dma_rx_armed() && calypso_rhea_dma_one_shot() &&
                calypso_reglage("PONT_TCH_FENETRE_PENDANTE", 0)) {
                static int16_t vide[2 * 256];
                int nwin = calypso_rhea_dma_get_len_words() / 2;
                if (nwin >= 150 && nwin < 190) {              /* a normal-burst window, not SB (191) nor PM (64) */
                    calypso_rif_flush();
                    calypso_bsp_rx_burst(0, g_c54x_exe_fn - 1, vide, 2 * nwin);
                    if (calypso_rhea_dma_irq_level() && (dsp->imr & (1u << 14)) && !(dsp->ifr & (1u << 14)))
                        c54x_interrupt_ex(dsp, 30, 14);
                    if ((dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800)) dsp->idle = false;
                    if (!dsp->idle) c54x_run_plafond(dsp, (int)budget / 2);
                }
            }
            tx_tsp_dater(dsp, g_c54x_exe_fn);     /* the GSM fn of the page the ROM is about to read */
            if (dsp->api_ram) montant_avant_trame(dsp->api_ram, g_c54x_exe_fn);
            c54x_interrupt_ex(dsp, C54X_IT_TPU_FRAME_VEC, C54X_IT_TPU_FRAME_BIT);
        }
        if (g_inj.actif || phase == 1) {
            int fait = 0;
            if (!dsp->idle) fait = c54x_run_plafond(dsp, (int)budget / 8);   /* the ISR arms DMA2 */
            /* Deliver only once the receive window is armed. */
            int tch_idle = calypso_reglage("PONT_TCH_DEPOT_IDLE", 1);   /* read live */
            bool jusqua_idle = tch_idle && montant_sur_tch();
            while (!dsp->idle && (jusqua_idle || !calypso_rhea_dma_rx_armed()) && fait < (int)budget / 2) {
                /* 0: the cycle cap of the frame is reached, nothing more will run in this frame.
                 * Without this exit the loop never ended (a DSP that does not reach IDLE on the
                 * TCH): c54x_exe span at 100 %, the phone froze, keypad and screen with it. */
                int f = c54x_run_plafond(dsp, 256);
                if (f <= 0) break;
                fait += f;
            }
            fait_a = fait;
            if (phase == 1) {
                if (dsp->idle)    drapeaux |= PONT_DONE_IDLE;
                if (dsp->running) drapeaux |= PONT_DONE_RUNNING;
                if (*init_done)   drapeaux |= PONT_DONE_INIT;
                *insns = dsp->insn_count - avant;
                return drapeaux | PONT_DONE_PHASE_A;
            }
phase_b:
            fait = fait_a;
            if (dsp->api_ram) montant_capter_fu(dsp->api_ram, g_c54x_exe_fn);   /* before the ROM reads a_fu */
            if (g_inj.udp) calypso_bsp_service(g_inj.fn);
            if (g_inj.iq_mode) injecter_burst(dsp, g_inj.iq_mode, g_inj.amp, g_inj.fn, g_inj.injectes);
            if (dsp->idle && calypso_rhea_dma_irq_level() && (dsp->imr & (1u << 14)) && !(dsp->ifr & (1u << 14)))
                c54x_interrupt_ex(dsp, 30, 14);
            if (dsp->idle && (dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800)) dsp->idle = false;
            int fin = (dsp->cyc_tab && g_cyc_plafond) ? FIN_DE_TRAME : (int)budget - fait;
            if (g_done_tot && phase == 2) g_reste_b = fin;
            else if (!dsp->idle) c54x_run_plafond(dsp, fin);
        } else if (!dsp->idle) {
            c54x_run_plafond(dsp, (dsp->cyc_tab && g_cyc_plafond) ? FIN_DE_TRAME : (int)budget);
        }
        if (!etait_idle_a && dsp->idle) {
            drapeaux |= PONT_DONE_API_IRQ;
        }
    }
    if (dsp->idle)    drapeaux |= PONT_DONE_IDLE;
    if (dsp->running) drapeaux |= PONT_DONE_RUNNING;
    if (*init_done)   drapeaux |= PONT_DONE_INIT;
    *insns = dsp->insn_count - avant;
    return drapeaux;
}

/* Synthetic I/Q injection. */
#define IQ_N 148
static void iq_synthese(const char *mode, int amp, uint32_t fn, int16_t *iq)
{
    static unsigned seed = 12345;
    double dphi = 0;
    bool bruit = false;
    if (!strcmp(mode, "fcch")) {
        dphi = M_PI / 2;
    } else if (!strcmp(mode, "noise")) {
        bruit = true;
    } else if (!strncmp(mode, "tone:", 5)) {
        dphi = atof(mode + 5);
    }
    for (int k = 0; k < IQ_N; k++) {
        if (bruit) {
            seed = seed * 1103515245u + 12345u; int a = (int)((seed >> 16) % (2 * amp + 1)) - amp;
            seed = seed * 1103515245u + 12345u; int b = (int)((seed >> 16) % (2 * amp + 1)) - amp;
            iq[2 * k] = (int16_t)a; iq[2 * k + 1] = (int16_t)b;
        } else {
            double ph = dphi * k;
            iq[2 * k]     = (int16_t)lrint(amp * cos(ph));
            iq[2 * k + 1] = (int16_t)lrint(amp * sin(ph));
        }
    }
    (void)fn;
}

/* Recorded-cell replay, paced by the DSP frame clock. */
typedef struct { uint32_t fn; int16_t *iq; int fcch; } ReelBurst;
static ReelBurst *g_reel;
static unsigned   g_reel_n, g_reel_util;
static int        g_reel_nsym;
static unsigned   g_reel_base;

/* Decimate a stored burst to the 1 sample/symbol the correlator works at. */
static int reelle_decimer(const ReelBurst *b, int16_t *iq, int max_i16)
{
    int decim = g_reel_nsym / 148;
    if (decim < 1) decim = 1;
    int n = 0;
    for (int k = 0; k * decim < g_reel_nsym && n <= max_i16 - 2; k++) {
        iq[n++] = b->iq[2 * (k * decim)];
        iq[n++] = b->iq[2 * (k * decim) + 1];
    }
    return n;
}

/* Is this burst an FCCH? */
static int reelle_est_fcch(const ReelBurst *b)
{
    int16_t iq[2 * 256];
    int n = reelle_decimer(b, iq, (int)(sizeof(iq) / sizeof(iq[0])));
    int ns = n / 2;
    if (ns < 32) return 0;
    double accr = 0, acci = 0, den = 0;
    for (int k = 1; k < ns; k++) {
        double i0 = iq[2*(k-1)], q0 = iq[2*(k-1)+1];
        double i1 = iq[2*k],     q1 = iq[2*k+1];
        accr += i1*i0 + q1*q0;
        acci += q1*i0 - i1*q0;
        den  += sqrt((i0*i0 + q0*q0) * (i1*i1 + q1*q1));
    }
    if (den <= 0) return 0;
    double coh  = sqrt(accr*accr + acci*acci) / den;
    double dphi = atan2(acci, accr);
    return coh > 0.90 && fabs(dphi - M_PI_2) < 0.30;
}

/* Where does the recording sit in the 51-multiframe? */
static void reelle_caler(void)
{
    unsigned fcch[64], nf = 0;
    for (unsigned i = 0; i < g_reel_n && nf < 64; i++)
        if (g_reel[i].fcch) fcch[nf++] = i;

    unsigned i40 = 0; int trouve = 0;
    for (unsigned k = 0; k + 1 < nf; k++)
        if (fcch[k + 1] - fcch[k] == 11) { i40 = fcch[k]; trouve = 1; break; }

    if (!trouve) {
        g_reel_base = 0;
        printf("pont : WARNING — multiframe phase undetermined (%u FCCH found, "
               "no gap of 11); aligned to 0, reading stays clocked by fn\n", nf);
        return;
    }
    g_reel_base = (40u + 51u - (i40 % 51u)) % 51u;   /* i40 == 40 - base (mod 51) */
    unsigned ecart_tag = (g_reel[0].fn + 51u - g_reel_base) % 51u;
    printf("pont : %u FCCH found in the capture (gaps 10/11), phase aligned on the signal: "
           "base=%u; the file fn tags are shifted by +%u mod 51\n",
           nf, g_reel_base, ecart_tag);
}

/* Recorded-cell replay, addressed by the ARM frame number. */
static void reelle_injecter(C54xState *dsp, uint32_t fn, unsigned long *injectes)
{
    if (!g_reel_util) return;
    unsigned idx = (fn + g_reel_util - (g_reel_base % g_reel_util)) % g_reel_util;
    const ReelBurst *b = &g_reel[idx];

    int16_t iq[2 * 256];
    int n_iq = reelle_decimer(b, iq, (int)(sizeof(iq) / sizeof(iq[0])));

    /* The burst keeps its OWN frame number: it is the provenance of the samples, and
     * calypso_bsp_rx_burst only ever logs it. */
    calypso_bsp_rx_burst(0, b->fn, iq, n_iq);
    (*injectes)++;
}

static int reelle_charger(const char *chemin)
{
    FILE *f = fopen(chemin, "rb");
    if (!f) { fprintf(stderr, "pont : real cell not found: %s\n", chemin); return 0; }
    uint32_t hdr[4];
    if (fread(hdr, sizeof(hdr), 1, f) != 1) { fclose(f); return 0; }
    unsigned n = hdr[0], nsym = hdr[1], bsic = hdr[2];
    if (!n || !nsym || nsym > 4096) { fclose(f); return 0; }
    g_reel = calloc(n, sizeof(*g_reel));
    if (!g_reel) { fclose(f); return 0; }
    for (unsigned i = 0; i < n; i++) {
        uint32_t e[2];
        if (fread(e, sizeof(e), 1, f) != 1) { n = i; break; }
        int16_t *iq = malloc((size_t)nsym * 2 * sizeof(int16_t));
        if (!iq || fread(iq, sizeof(int16_t) * 2, nsym, f) != nsym) { free(iq); n = i; break; }
        g_reel[i].fn = e[0];
        g_reel[i].iq = iq;
    }
    fclose(f);
    g_reel_n = n; g_reel_nsym = (int)nsym;

    /* Only a WHOLE number of 51-multiframes may be looped: 311 = 6*51 + 5, so wrapping on all 311
     * shifted the phase by 5 at every turn. */
    g_reel_util = (n / 51u) * 51u;

    for (unsigned i = 0; i < g_reel_n; i++)
        g_reel[i].fcch = reelle_est_fcch(&g_reel[i]);

    printf("pont : REAL cell %s — %u consecutive frames at %d samples/symbol, BSIC=%u, "
           "fn %u..%u, %u frames played (%u 51-multiframes, %u dropped), addressed by fn\n",
           chemin, n, nsym / 148, bsic, n ? g_reel[0].fn : 0, n ? g_reel[n - 1].fn : 0,
           g_reel_util, g_reel_util / 51u, n - g_reel_util);
    reelle_caler();
    return (int)g_reel_util;
}

/* Inject one burst (synthetic cell or plain signal) into the RIF/BSP path. */

static void injecter_burst(C54xState *dsp, const char *iq_mode, int amp, uint32_t fn,
                           unsigned long *injectes)
{
        int16_t iq[2 * 256];
        int n_iq = 2 * IQ_N;
        if (!strncmp(iq_mode, "reelle", 6)) {
            static int charge = 0;
            if (!charge) { const char *p = strchr(iq_mode, ':');
                charge = reelle_charger(p ? p + 1 : "/opt/GSM/cellule_reelle.bin"); if (!charge) charge = -1; }
            if (charge > 0) reelle_injecter(dsp, fn, injectes);
            return;
        }
        if (!strncmp(iq_mode, "cell", 4)) {
            /* cell[:bsic[:offset[:margin]]] : full cell, FCCH/SCH/dummy bursts */
            static int bsic = -1; static double dec = 0.5; static int marge = 21;
            if (bsic < 0) { bsic = 42; const char *p = strchr(iq_mode, ':');
                if (p) { bsic = atoi(p + 1) & 0x3f; p = strchr(p + 1, ':');
                    if (p) { dec = atof(p + 1); p = strchr(p + 1, ':'); if (p) marge = atoi(p + 1); } }
                if (marge > 50) marge = 50;
                if (strstr(iq_mode, "all")) cellule_sch_partout = 1;
                printf("pont : cell BSIC=%d (NCC=%d BCC=%d), sampling at %.2f symbol, "
                       "SCH in a window of %d samples (DARAM len=%u words)%s\n",
                       bsic, bsic >> 3, bsic & 7, dec, 148 + 2 * marge, calypso_bsp_get_daram_len(),
                       cellule_sch_partout ? ", SCH on all non-FCCH frames" : ""); }
            int marge_eff = calypso_rhea_dma_one_shot() ? marge : 0;
            { int nwin = calypso_rhea_dma_one_shot() ? calypso_rhea_dma_get_len_words() / 2 : 0;
              static int mnb = -2; static int mauto = 0;
              if (mnb == -2) { const char *e = calypso_getenv("PONT_NB_MARGE"); mnb = 3;
                               if (e && !strcmp(e, "auto")) mauto = 1; else if (e && *e) mnb = atoi(e); }
              int m_nb = mauto ? (int)((fn / 51u) % 8u) : mnb;
              static int tsc = -2; static int tauto = 0;
              if (tsc == -2) { const char *e = calypso_getenv("CELLULE_TSC"); tsc = -1;
                               if (e && !strcmp(e, "auto")) tauto = 1; else if (e && *e) tsc = atoi(e) & 7; }
              cellule_tsc_force = tauto ? (int)((fn / 51u) % 8u) : tsc;
              cellule_marge_nb = (nwin >= 150 && nwin < 190) ? m_nb : (nwin >= 190 ? marge : -1);
              cellule_fenetre_nb = nwin; }
            char t = cellule_burst(fn, (uint8_t)bsic, amp, dec, marge_eff, iq, &n_iq);
            static unsigned nS, nF, nB, nC, tot;
            if (t == 'S') nS++; else if (t == 'F') nF++; else if (t == 'B') nB++; else if (t == 'C') nC++;
            if (++tot % 5000 == 1) printf("pont : bursts injected FCCH=%u SCH=%u BCCH=%u CCCH=%u (fn=%u)\n", nF, nS, nB, nC, fn);
        } else {
            iq_synthese(iq_mode, amp, fn, iq);
        }
        calypso_bsp_rx_burst(0, fn, iq, n_iq);
        (*injectes)++;
}

/* SB encoder: exact inverse of l1s_decode_sb (prim_fbsb.c), identical to shunt_encode_sb in
 * qemu-calypso. */
static uint32_t pont_encode_sb(uint8_t bsic, uint16_t t1, uint8_t t2, uint8_t t3)
{
    uint8_t t3p = (t3 == 0) ? 0 : (uint8_t)((t3 - 1) / 10);
    uint32_t sb = 0;
    sb |= ((uint32_t)(bsic & 0x3f)) << 2;
    sb |= ((uint32_t)(t1 & 0x001)) << 23;
    sb |= ((uint32_t)(t1 & 0x1fe)) << 7;
    sb |= ((uint32_t)(t1 & 0x600)) >> 9;
    sb |= ((uint32_t)(t2 & 0x1f))  << 18;
    sb |= ((uint32_t)(t3p & 1))    << 24;
    sb |= ((uint32_t)(t3p & 6))    << 15;
    return sb;
}

static void servir(int fd, C54xState *dsp, uint16_t *api_ram, long insns, bool verbeux,
                   const char *iq_mode, int amp)
{
    bool injecter = iq_mode && *iq_mode && strcmp(iq_mode, "none") != 0;
    unsigned long injectes = 0;
    const uint16_t *a_sync = &api_ram[(API_NDB + NDB_A_SYNC_DEMOD) / 2];
    bool init_done = false;
    unsigned long trames = 0, irqs = 0, resets = 0;
    uint64_t insns_total = 0;
    const uint16_t *d_fb_det = &api_ram[(API_NDB + NDB_D_FB_DET) / 2];
    const uint16_t *a_sch0 = &api_ram[(API_R_PAGE(0) + RP_A_SCH) / 2];

    CalypsoPontMsg m;
    if (recv(fd, &m, sizeof(m), 0) != (ssize_t)sizeof(m) || m.type != PONT_HELLO ||
        m.a != CALYPSO_API_WORDS || m.b != CALYPSO_PONT_MAGIC) {
        fprintf(stderr, "pont : invalid handshake (type=%u a=%u)\n", m.type, m.a);
        return;
    }
    envoyer(fd, PONT_HELLO_OK, CALYPSO_API_WORDS, CALYPSO_PONT_MAGIC);
    printf("pont : ARM connected, API RAM %u words, %ld insn/frame\n", CALYPSO_API_WORDS, insns);
    fflush(stdout);

    unsigned reset_differe = 0;
    uint32_t reset_differe_dl = 0, reset_differe_b = 0;
    /* hot plug: QEMU leaving ends THIS session only; c54x_exe waits for the next QEMU (accept
     * loop), whose firmware reboots the DSP (PONT_RESET). */
    bool arm_perdu = false;
    while (!g_stop && !arm_perdu) {
        if (g_pause) pause_cooperative(dsp);
        if (reset_differe) {
            reset_differe--;
            memset(&m, 0, sizeof m);
            m.type = PONT_RESET;
            m.a = reset_differe_dl;
            m.b = reset_differe_b;
            printf("pont : reset held while waiting for GO, applied now\n");
        } else {
            struct pollfd pfd = { .fd = fd, .events = POLLIN };
            if (poll(&pfd, 1, 200) <= 0) {
                continue;
            }
            ssize_t n = recv(fd, &m, sizeof(m), 0);
            if (n != (ssize_t)sizeof(m)) {
                printf("pont : ARM disconnected (%zd)\n", n);
                break;
            }
        }
        switch (m.type) {
        case PONT_RESET: {
            /* THE TI bootCode. */
            static uint16_t api_avant[0x2000];
            const bool boot_ti = api_ram[0xff80 - 0xe000] == 0xF073 && api_ram[0xff81 - 0xe000] == 0xFE00;
            if (boot_ti) memcpy(api_avant, api_ram, sizeof api_avant);
            c54x_reset(dsp);
            /* TI's loader is at 0xb410 of TI's ROM only (orm #0x28,*(0x1d)). Another ROM (the free
             * one) starts by its own reset vector and has its own loader, which takes the download
             * sequence of TI's firmware: the API is given back, nothing else. */
            const bool chargeur_ti = dsp->prog[0xb410] == 0x69f8 && dsp->prog[0xb411] == 0x001d && dsp->prog[0xb412] == 0x0028;
            if (boot_ti && !chargeur_ti) {
                memcpy(api_ram, api_avant, sizeof api_avant);
                for (int i = 0; i < 0x2000; i++) dsp->data[0x0800 + i] = api_avant[i];
                printf("pont : TI bootCode in the API, but no TI loader at 0xb410 (another ROM): reset vector of this ROM\n");
            } else if (boot_ti) {
                /* Executing the bootCode itself (program window 0xE000) crashes the DSP (SP-CORRUPT
                 * at PC 0: C035 memory modes not emulated). */
                memcpy(api_ram, api_avant, sizeof api_avant);
                for (int i = 0; i < 0x2000; i++) dsp->data[0x0800 + i] = api_avant[i];
                dsp->st1 = 0x2900; dsp->st0 = 0x1800; dsp->sp = 0x5AC8;
                dsp->pc = 0xb410;
                printf("pont : TI bootCode in the API (0xff80 = b 0xfe00): API kept, DSP in the ROM loader 0xb410\n");
            }
            dsp->running = true;
            init_done = false;
            api_ram[(API_NDB + NDB_D_DSP_PAGE) / 2] = 0;
            resets++;
            calypso_bsp_set_firmware_ti((m.b & PONT_RESET_FW_TI) != 0);
            printf("pont : RESET #%lu (DL_STATUS=0x%04x) fn=%u pc=0x%04x%s\n",
                   resets, m.a, g_c54x_exe_fn, dsp->pc, calypso_bsp_firmware_ti() ? " (TI firmware)" : "");
            break;
        }
        case PONT_TICK: {
            g_c54x_exe_fn = m.a;
            g_tick_irq_trame = (m.b & CALYPSO_PONT_TICK_IRQ_TRAME) != 0;
            apm_trace_tick(api_ram, m.a, m.b);
            bool deux_phases = (m.b & CALYPSO_PONT_TICK_DEUX_PHASES) != 0;
            bool done_envoye = false;
            g_cyc_trame0 = dsp->cyc_compte;
            g_cyc_plafond = true;
            m.b &= 1u;
            enreg_tick(dsp, api_ram, m.a, g_tick_irq_trame, deux_phases, insns);
            enreg_api_diff(api_ram, m.a, 0);
            calypso_bsp_set_tpu_offset((int)m.c);   /* firmware RX window */
            /* AFC relay, closing the loop. */
            { unsigned wp = m.b & 1u;
              int16_t dac = (int16_t)api_ram[(wp ? 0x14u : 0x00u) + 15u];
              static int16_t prev; static int first = 1;
              if (first || dac != prev) { calypso_twl3025_set_afc_dac(dac); prev = dac; first = 0; } }
            static int rx_mode = -1;   /* 0 = milieu, 1 = apres, 2 = avant */
            if (rx_mode < 0) { const char *e = calypso_getenv("PONT_RX_MODE"); const char *a = calypso_getenv("PONT_RX_APRES");
                               rx_mode = (e && !strcmp(e, "apres")) ? 1 : (e && !strcmp(e, "avant")) ? 2
                                       : (a && *a == '1') ? 1 : (a && *a == '0') ? 2 : 0; }
            bool rx_apres = (rx_mode == 1);
            if (rx_mode == 2 && injecter && init_done) injecter_burst(dsp, iq_mode, amp, m.a, &injectes);
            /* Real chain: drain UDP socket 6702 (bursts from the bridge/BTS) and hand them to the
             * DSP. */
            if (init_done && rx_mode != 0) calypso_bsp_service(m.a);
            g_inj.actif = (rx_mode == 0 && init_done);
            g_inj.iq_mode = (rx_mode == 0 && injecter) ? iq_mode : NULL;
            g_inj.amp = amp; g_inj.fn = m.a; g_inj.injectes = &injectes; g_inj.udp = (rx_mode == 0 && init_done);
            uint32_t ninsn = 0;
            bool init_avant = init_done;
            uint32_t drapeaux = jouer_trame(dsp, insns, &init_done, &ninsn, deux_phases ? 1 : 0);
            if (deux_phases) {
                /* Phase A done: the ROM's frame ISR has written the R page (previous burst) and
                 * armed the window. */
                enreg_api_prendre(api_ram);
                ombre_descendante(api_ram, m.a);
                {
                    int w_page = (api_ram[(API_NDB + NDB_D_DSP_PAGE) / 2] & B_GSM_PAGE) ? 1 : 0;
                    if (trx_page_mode()) tx_page_publier(dsp, m.a, w_page);
                }
                apm_jamais_nul(api_ram);
                envoyer(fd, PONT_DONE, drapeaux & ~PONT_DONE_API_IRQ, ninsn);
                bool go = false;
                while (!g_stop && !go) {
                    struct pollfd pg = { .fd = fd, .events = POLLIN };
                    if (poll(&pg, 1, 2000) <= 0) { static unsigned nt; if (nt++ < 3) printf("pont : PONT_GO expected (fn=%u)\n", m.a); continue; }
                    CalypsoPontMsg g;
                    ssize_t ng = recv(fd, &g, sizeof(g), 0);
                    if (ng != (ssize_t)sizeof(g)) { printf("pont : ARM disconnected while waiting for GO (%zd)\n", ng); arm_perdu = true; break; }
                    if (g.type == PONT_GO) go = true;
                    else if (g.type == PONT_RESET) { reset_differe = 1; reset_differe_dl = g.a; reset_differe_b = g.b; }
                    else { static unsigned nx; if (nx++ < 3) printf("pont : message %u received while waiting for GO, ignored\n", g.type); }
                }
                if (!go) break;
                enreg_api_diff(api_ram, m.a, 1);
                uint32_t n2 = 0;
                if (g_done_tot < 0) { const char *e = calypso_getenv("PONT_DONE_TOT"); g_done_tot = !(e && *e == '0'); }
                g_reste_b = 0;
                drapeaux = jouer_trame(dsp, insns, &init_done, &n2, 2);
                ninsn += n2;
                if (g_done_tot) {
                    ombre_descendante(api_ram, m.a);
                    envoyer(fd, PONT_DONE, drapeaux & ~PONT_DONE_API_IRQ, ninsn);
                    done_envoye = true;
                    if (g_reste_b > 0 && !dsp->idle && dsp->running) {
                        uint32_t av = dsp->insn_count;
                        c54x_run_plafond(dsp, g_reste_b);
                        ninsn += dsp->insn_count - av;
                    }
                    g_reste_b = 0;
                }
            }
            g_inj.actif = false;
            if (rx_apres && injecter && init_done && dsp->running) {
                injecter_burst(dsp, iq_mode, amp, m.a, &injectes);
                /* DMA completion inside the same frame: wake on the held INT10n line, then let the
                 * DSP run the completion ISR and background work through to IDLE. */
                uint32_t avant = dsp->insn_count;
                if (dsp->idle && calypso_rhea_dma_irq_level() && (dsp->imr & (1u << 14)) &&
                    !(dsp->ifr & (1u << 14)))
                    c54x_interrupt_ex(dsp, 30, 14);
                if (dsp->idle && (dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800)) dsp->idle = false;
                if (!dsp->idle) c54x_run_plafond(dsp, (int)insns);
                ninsn += dsp->insn_count - avant;
            }
            /* STREAM PUMP (same as rejouer.c). */
            for (int k = 0; k < 40 && dsp->running; k++) {   /* 13 page pairs per 1250-symbol frame */
                int relivre = calypso_bsp_sb_retenter();
                relivre |= calypso_bsp_nb_retenter();
                if (!calypso_rhea_dma_pump(dsp) && !relivre) break;
                if (dsp->idle && (dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800)) dsp->idle = false;
                uint32_t av2 = dsp->insn_count;
                if (!dsp->idle) c54x_run_plafond(dsp, (int)insns / 4);
                ninsn += dsp->insn_count - av2;
                drapeaux = (drapeaux & ~PONT_DONE_IDLE) | (dsp->idle ? PONT_DONE_IDLE : 0);
            }
            if (init_done && dsp->running)
                ninsn += calypso_vsp_trame(dsp, c54x_run_plafond, m.a);
            drapeaux = (drapeaux & ~PONT_DONE_IDLE) | (dsp->idle ? PONT_DONE_IDLE : 0);
            /* Canned results: scaffolding to prove the pipeline through to the LU, not an end
             * state. */
            {
                static int can_toa = -2;
                if (can_toa == -2) { const char *e = calypso_getenv("PONT_CAN_TOA"); can_toa = (e && *e) ? atoi(e) : -1; }
                if (can_toa >= 0 && *d_fb_det)
                    api_ram[(API_NDB + NDB_A_SYNC_DEMOD) / 2 + D_TOA] = (uint16_t)can_toa;
                /* SB: the firmware reads a_serv_demod[D_TOA] from the read page and expects about
                 * 4. */
                static int can_nb = -2;
                if (can_nb == -2) { const char *e = calypso_getenv("PONT_CAN_NB_TOA"); can_nb = (e && *e) ? atoi(e) : -1;
                                    if (can_nb >= 0) printf("  [pont] PONT_CAN_NB_TOA=%d: NB TOA fixed\n", can_nb); }
                /* init_done: during the boot these API RAM words carry the DSP code the ARM
                 * downloads; writing there would break the download. */
                if (can_nb >= 0 && init_done) {
                    for (int pg = 0; pg < 2; pg++) {
                        uint16_t *r = &api_ram[API_R_PAGE(pg) / 2];
                        if (r[RP_D_TASK_D / 2] && r[RP_D_TASK_D / 2] <= 40) r[RP_A_SERV_DEMOD / 2 + D_TOA] = (uint16_t)can_nb;
                    }
                }
                static int can_sb = -2;
                if (can_sb == -2) { const char *e = calypso_getenv("PONT_CAN_SB_TOA"); can_sb = (e && *e) ? atoi(e) : -1; }
                if (can_sb >= 0) {
                    api_ram[(API_R_PAGE(0) + RP_A_SERV_DEMOD) / 2 + D_TOA] = (uint16_t)can_sb;
                    api_ram[(API_R_PAGE(1) + RP_A_SERV_DEMOD) / 2 + D_TOA] = (uint16_t)can_sb;
                }
                static int can_sb_full = -2, can_sb_bsic = 7;
                if (can_sb_full == -2) { const char *e = calypso_getenv("PONT_CAN_SB"); can_sb_full = (e && *e) ? 1 : 0; if (e && *e) can_sb_bsic = atoi(e) & 0x3f; }
                if (can_sb_full) {
                    int md0 = api_ram[4] & 0xff, md1 = api_ram[0x18] & 0xff;   /* d_task_md on W pages 0 and 1 */
                    if (md0 == 6 || md1 == 6) {
                        uint32_t bfn = m.a;
                        uint32_t p51 = bfn % 51;
                        if (!(p51 % 10 == 1 && p51 <= 41)) bfn += (51 + 1 - (int)p51) % 51;  /* snap to an SCH frame */
                        uint32_t sb = pont_encode_sb((uint8_t)can_sb_bsic, bfn / 1326, bfn % 26, bfn % 51);
                        for (int pg = 0; pg < 2; pg++) {
                            uint16_t *a = &api_ram[(API_R_PAGE(pg) + RP_A_SCH) / 2];
                            a[0] = 0x8000;                 /* B_SCH_CRC clear = CRC OK */
                            a[1] = 0x2034;                 /* echo value, as the DSP writes it */
                            a[3] = (uint16_t)(sb & 0xffff);
                            a[4] = (uint16_t)(sb >> 16);
                        }
                        static int nlog = 0;
                        if (nlog < 8) { printf("  [can-sb] fn=%u -> sb=0x%08x BSIC=%d (T1=%u T2=%u T3=%u)\n",
                                                bfn, sb, can_sb_bsic, bfn/1326, bfn%26, bfn%51); nlog++; }
                    }
                }
            }
            /* [2026-12-17] CONTROLE SCH : la trame que le SCH décodé annonce contre celle que le flux de
             * cette instance croit déposer (calypso_bsp_fn_bts_du_tick). Un écart montre un flux mal
             * étiqueté : en clair rien ne se voit, chiffré tout est perdu et le RACH est mal daté. */
            {
                static uint16_t vu[2][2];
                for (int pg = 0; pg < 2; pg++) {
                    const uint16_t *a = &api_ram[(API_R_PAGE(pg) + RP_A_SCH) / 2];
                    if (!(a[0] & 0x8000) || (a[0] & 0x0100) || (a[3] == vu[pg][0] && a[4] == vu[pg][1])) continue;
                    vu[pg][0] = a[3]; vu[pg][1] = a[4];
                    uint32_t sch = a[3] | ((uint32_t)a[4] << 16);
                    uint32_t t1 = ((sch >> 23) & 1) | ((sch >> 7) & 0x1fe) | ((sch & 3) << 9);
                    uint32_t t2 = (sch >> 18) & 0x1f, t3 = (((sch >> 24) & 1) | (((sch >> 16) & 3) << 1)) * 10 + 1;
                    if (t2 > 25 || t3 > 50) continue;
                    uint32_t fnsb = 51 * 26 * t1 + 51 * ((t3 + 26 - t2) % 26) + t3, lab;
                    if (!calypso_bsp_fn_bts_du_tick(m.a, &lab)) continue;
                    int32_t d = (int32_t)((fnsb + GSM_HYPERFRAME - lab % GSM_HYPERFRAME) % GSM_HYPERFRAME);
                    if (d > (int32_t)GSM_HYPERFRAME / 2) d -= (int32_t)GSM_HYPERFRAME;
                    static int32_t d_prec = 0x7fffffff; static unsigned n, n_meme;
                    n++;
                    if (d != d_prec || n_meme % 200 == 0)
                        printf("  [sch-ctl] SCH fn=%u (T1=%u T2=%u T3=%u) flux fn=%u ecart=%d (#%u)\n", fnsb, t1, t2, t3, lab, (int)d, n);
                    n_meme = (d == d_prec) ? n_meme + 1 : 0; d_prec = d;
                    fflush(stdout);
                }
            }
            if (*d_fb_det) calypso_bsp_toa_feedback((int)(int16_t)a_sync[0]);  /* native TOA tracking loop */
            /* UPLINK. */
            tx_ombre_compare(dsp, m.a);
            tx_rom_publier(dsp, m.a);
            tx_tsp_publier(dsp, m.a);
            dsp_global_tx = dsp;
            { int blud_avant = (api_ram[(API_NDB + NDB_A_CU) / 2] & B_BLUD) != 0;
              montant_scruter(api_ram, m.a, m.b & 1u);
              tx_ombre_pose(api_ram, blud_avant);
              tx_rom_pose(api_ram, blud_avant); }
            trames++;
            insns_total += ninsn;
            if (drapeaux & PONT_DONE_API_IRQ) irqs++;
            enreg_api_prendre(api_ram);
            if (!done_envoye) { apm_jamais_nul(api_ram); ombre_descendante(api_ram, m.a); envoyer(fd, PONT_DONE, drapeaux, ninsn); }
            if (!init_avant && init_done) {
                printf("pont : DSP booted (first IDLE) fn=%u insn=%u\n", m.a, dsp->insn_count);
            }
            if (verbeux || (trames % 217) == 0) {
                printf("  fn=%-7u page=%u insn=%-7u %s%s%s  d_fb_det=%-5u a_sch=%04x %04x %04x %04x"
                       " sync=%04x %04x %04x  | frames=%lu irq=%lu iq=%lu\n",
                       m.a, m.b, ninsn,
                       (drapeaux & PONT_DONE_IDLE) ? "IDLE " : "busy ",
                       (drapeaux & PONT_DONE_API_IRQ) ? "IRQ-API " : "",
                       (drapeaux & PONT_DONE_INIT) ? "" : "boot ",
                       *d_fb_det, a_sch0[0], a_sch0[1], a_sch0[2], a_sch0[3],
                       a_sync[0], a_sync[1], a_sync[2], trames, irqs, injectes);
            }
            fflush(stdout);
            break;
        }
        case PONT_DCCH:
            /* QEMU read the dedicated channel in the firmware's L1CTL stream (calypso_dcch_tap.c):
             * a = TN, b = kind, c = subchannel. */
            if (m.b == 4)
                printf("pont : dedicated channel armed: TS%u PDCH (GPRS)\n", m.a);
            else
                printf("pont : dedicated channel %s: TS%u SDCCH/%s SS=%u\n",
                       m.b == 0xFF ? "released" : "armed", m.a, m.b ? "8" : "4", m.c);
            calypso_bsp_set_dedie((int)m.a, (int)m.b, (int)m.c);
            if (m.b == 0xFF || (int)m.a <= 0) {
                montant_canal_libere();
            }
            break;
        case PONT_BYE:
            printf("pont : BYE\n");
            return;
        default:
            fprintf(stderr, "pont : unknown message type=%u\n", m.type);
            break;
        }
    }
    printf("pont : session summary: %lu frames, %lu API IRQ, %lu reset, %llu insn\n",
           trames, irqs, resets, (unsigned long long)insns_total);
    montant_bilan();
}

int pont_serveur(C54xState *dsp, uint16_t *api_ram, const char *socket_path,
                 long insns, bool verbeux, const char *iq_mode, int amp)
{
    signal(SIGINT, sur_signal);
    signal(SIGTERM, sur_signal);
    signal(SIGUSR1, sur_pause);
    signal(SIGUSR2, sur_pause);
    { static int16_t rempl[2 * 148];         /* TS1..TS7 of the C0 carrier: dummy bursts */
      cellule_factice(amp, 0.5, rempl);
      calypso_bsp_set_remplissage(rempl, 2 * 148); }

    int srv = socket(AF_UNIX, SOCK_SEQPACKET, 0);
    if (srv < 0) {
        fprintf(stderr, "pont : socket : %s\n", strerror(errno));
        return 1;
    }
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    snprintf(sa.sun_path, sizeof(sa.sun_path), "%s", socket_path);
    unlink(socket_path);
    if (bind(srv, (struct sockaddr *)&sa, sizeof(sa)) < 0 || listen(srv, 1) < 0) {
        fprintf(stderr, "pont : bind/listen(%s) : %s\n", socket_path, strerror(errno));
        close(srv);
        return 1;
    }
    chmod(socket_path, 0666);
    if (iq_mode && *iq_mode && strcmp(iq_mode, "none") != 0)
        printf("pont : I/Q injection \"%s\" amplitude %d every frame (DARAM 0x%04x, %u words)\n",
               iq_mode, amp, calypso_bsp_get_daram_addr(), calypso_bsp_get_daram_len());
    printf("pont : waiting for the ARM on %s (API RAM: /dev/shm%s)\n"
           "       QEMU side: CALYPSO_DSP_EXTERN=1 qemu-system-arm -M calypso ...\n",
           socket_path, CALYPSO_PONT_SHM);
    fflush(stdout);

    while (!g_stop) {
        struct pollfd pfd = { .fd = srv, .events = POLLIN };
        if (poll(&pfd, 1, 200) <= 0) {
            continue;
        }
        int fd = accept(srv, NULL, NULL);
        if (fd < 0) {
            continue;
        }
        servir(fd, dsp, api_ram, insns, verbeux, iq_mode, amp);
        close(fd);
        fflush(stdout);
    }
    close(srv);
    unlink(socket_path);
    return 0;
}
