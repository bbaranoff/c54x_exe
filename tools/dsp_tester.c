/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * dsp_tester.c - function tester for the Calypso DSP (TI 3606 mask-ROM).
 *
 * Without QEMU or ARM: the tester PLAYS the osmocom-bb ARM (tools/dsp_banc_commun.c:
 * dsp_power_on, l1_sync, TDMA scheduler, items of prim_*.c copied) and the
 * BTS (synthetic bursts coded by libosmocoding, GMSK-modulated like the
 * bench BSP). For each DSP function it posts the task codes in the API RAM
 * exactly like the firmware, runs the frames, reads the outputs (R pages,
 * NDB, uplink bursts sent) and compares them with the libosmocoding
 * reference. One PASS / FAIL / NON-IMPL line per function.
 *
 * A test that reveals a defect of the DSP (or of the emulated core) stays
 * FAIL, with the diagnosis; no workaround is applied to make it pass.
 *
 *   ./dsp_tester --list            the tests
 *   ./dsp_tester --all             everything
 *   ./dsp_tester fb sb nb ...      the named tests
 *   options: -v (per-frame detail), --rom-dir DIR, --insns N (budget/frame),
 *            --bsic N
 * Exit code: number of FAILs.
 *
 * Each test runs in a child process, starting from the already booted DSP
 * (fork after dsp_power_on): identical starting state, and a crash of the
 * core only takes its own test down.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <sched.h>
#include <sys/mount.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <stdarg.h>
#include <unistd.h>
#include <signal.h>
#include <sys/wait.h>
#include <math.h>
#include "dsp_banc_commun.h"
#include "calypso_rhea_dma.h"
#include "verbosite.h"
#include <osmocom/core/bits.h>
#include <osmocom/coding/gsm0503_coding.h>
#include <gsm.h>
#include <osmocom/gsm/a5.h>
#include <osmocom/codec/codec.h>

/* ---- verdicts ---------------------------------------------------------------- */
enum { V_PASS = 0, V_FAIL = 1, V_NONIMPL = 2 };
static const char *NOMV[] = { "PASS", "FAIL", "NON-IMPL" };
static char g_detail[8192];
static size_t g_dl;
static int g_v;                      /* -v */
static int g_trace;                  /* --trace N: trace level of the core (src/verbosite.c) */
static void det(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void det(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(g_detail + g_dl, sizeof g_detail - g_dl, fmt, ap);
    va_end(ap);
    if (n > 0) { g_dl += (size_t)n; if (g_dl >= sizeof g_detail) g_dl = sizeof g_detail - 1; }
}
static void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void vlog(const char *fmt, ...)
{
    if (!g_v) return;
    va_list ap; va_start(ap, fmt);
    printf("      ");
    vprintf(fmt, ap);
    va_end(ap);
}

static struct banc_boot g_boot;
static int g_boot_rc;

/* ---- helpers -------------------------------------------------------------- */
static uint32_t g_alea = 0x1234567u;
static uint8_t alea8(void) { g_alea = g_alea * 1103515245u + 12345u; return (uint8_t)(g_alea >> 16); }
/* 23-byte L2 block determined by a seed: unique content per block, so that
 * a stale a_cd cannot pass for a good decode. */
static void l2_bloc(uint32_t graine, uint8_t l2[23])
{
    uint32_t s = graine * 2654435761u + 0x9e3779b9u;
    for (int i = 0; i < 23; i++) { s = s * 1103515245u + 12345u; l2[i] = (uint8_t)(s >> 16); }
    l2[0] = (uint8_t)(graine >> 8); l2[1] = (uint8_t)graine;     /* readable in the traces */
}
static void hex23(char *o, const uint8_t *b, int n)
{
    for (int i = 0; i < n; i++) sprintf(o + 3 * i, "%02x ", b[i]);
    if (n) o[3 * n - 1] = 0; else o[0] = 0;
}
static uint32_t gsmtime2fn(unsigned t1, unsigned t2, unsigned t3)
{
    return 51u * 26u * t1 + 51u * (((int)t3 - (int)t2 + 26 * 3) % 26) + t3;
}
#define BITFREQ_DIV_PI    86208
#define ANG2FREQ_SCALING  (2 << 15)
#define ANGLE_TO_FREQ(a)  ((int)(int16_t)(a) * BITFREQ_DIV_PI / ANG2FREQ_SCALING)
#define BITS_PER_TDMA     1250
static unsigned popdiff(const uint8_t *a, const uint8_t *b, int n)
{
    unsigned d = 0; for (int i = 0; i < n; i++) d += (a[i] & 1) != (b[i] & 1); return d;
}

/* current radio source + content of the cell's blocks */
static uint8_t g_l2_cell[64][23];
static const uint8_t *cellule_nb_alea(uint32_t fn0, int p51)
{
    (void)p51;
    uint8_t *l2 = g_l2_cell[(fn0 / 51 * 10 + (unsigned)p51) % 64];
    l2_bloc(fn0, l2);
    return l2;
}

/* ===================================================================== */
/*  boot / idle / checksum                                                */
/* ===================================================================== */
static int t_boot(void)
{
    det("chargeur : BL_STATUS=%u apres %ld insn ; demarrage 0x7000 -> IDLE en %ld insn ; version API %04x %04x",
        g_boot.bl_status, g_boot.insn_chargeur, g_boot.insn_demarrage, g_boot.version1, g_boot.version2);
    if (g_boot_rc || g_boot.bl_status != 1 || !g_boot.idle) { det("\nle DSP n'a pas atteint l'IDLE"); return V_FAIL; }
    if (g_boot.version1 != 0x3606) { det("\nversion attendue 3606 (calypso_api.h API_VERSION_VALUE)"); return V_FAIL; }
    return V_PASS;
}

static int scenario_vide(uint32_t fn) { (void)fn; return TDMA_IFLG_DSP; }
static int t_idle(void)
{
    /* The ARM closes an empty scenario on every frame (W page zeroed by
     * l1_sync, no task): the ROM gets the frame IT, reads an empty page and
     * must return to IDLE, without error. */
    banc_source = banc_cellule;
    banc_crochet_l1s = scenario_vide;
    uint32_t i0 = banc_dsp->insn_count;
    banc_courir(100);
    long moy = (long)(banc_dsp->insn_count - i0) / 100;
    det("100 trames, %lu IT trame ; %ld insn/trame en moyenne, max %ld ; trames finies hors IDLE : %lu ; d_error_status : %lu",
        banc_stats.irq_trame, moy, banc_stats.insn_max, banc_stats.pas_idle_fin, banc_stats.erreurs_dsp);
    if (banc_stats.irq_trame < 99) { det("\nIT trame non prise (IMR=%04x)", banc_dsp->imr); return V_FAIL; }
    if (banc_stats.pas_idle_fin || banc_stats.erreurs_dsp) return V_FAIL;
    if (moy == 0) { det("\nle DSP n'execute rien sur l'IT trame"); return V_FAIL; }
    return V_PASS;
}

static int g_chk_vu;
static int chk_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    dsp_api.db_w->d_task_md = CHECKSUM_DSP_TASK;
    dsp_api.ndb->d_fb_mode = 1;
    return 0;
}
static const struct tdma_sched_item chk_set[] = { SCHED_ITEM_DT(chk_cmd, 0, 0, 0), SCHED_END_FRAME(), SCHED_END_SET() };
static int t_checksum(void)
{
    /* calypso/dsp.c dsp_checksum_task(): d_task_md = CHECKSUM_DSP_TASK (33),
     * then a_pm[0] = code version, a_pm[1] = sum, API 0x08DB = patch. */
    T_DB_DSP_TO_MCU *r0 = (T_DB_DSP_TO_MCU *)&banc_api[0x28], *r1 = (T_DB_DSP_TO_MCU *)&banc_api[0x3C];
    banc_source = banc_cellule;
    tdma_schedule_set(1, chk_set, 0);
    uint16_t av[2][3]; memcpy(av[0], r0->a_pm, 6); memcpy(av[1], r1->a_pm, 6);
    banc_courir(6);
    (void)g_chk_vu;
    det("R0 a_pm=%04x %04x %04x d_task_md=%u | R1 a_pm=%04x %04x %04x d_task_md=%u | patch (API 0x08DB)=%04x",
        r0->a_pm[0], r0->a_pm[1], r0->a_pm[2], r0->d_task_md, r1->a_pm[0], r1->a_pm[1], r1->a_pm[2], r1->d_task_md,
        banc_api[0xDB]);
    int ok = 0;
    for (int p = 0; p < 2; p++) {
        T_DB_DSP_TO_MCU *r = p ? r1 : r0;
        if (r->a_pm[0] == 0x3606 || (r->a_pm[0] && memcmp(av[p], r->a_pm, 6))) ok = 1;
    }
    if (!ok) { det("\naucune page R ne porte de version/somme : tache non executee"); return V_FAIL; }
    return V_PASS;
}

/* ===================================================================== */
/*  FB / SB (layer1/prim_fbsb.c)                                          */
/* ===================================================================== */
static struct { int det, attempt, mode; uint32_t fn_resp; int16_t toa, pm, angle, snr; int freq; } g_fb;
static uint32_t g_fb_cmd_fn;
static int fbdet_cmd(uint8_t p1, uint8_t p2, uint16_t fb_mode)
{
    (void)p1; (void)p2;
    g_fb_cmd_fn = banc_courant.fn;
    dsp_api.db_w->d_task_md = FB_DSP_TASK;
    dsp_api.ndb->d_fb_mode = fb_mode;
    return 0;
}
static int fbdet_resp(uint8_t p1, uint8_t attempt, uint16_t fb_mode)
{
    (void)p1;
    if (g_fb.det) return 0;
    if (!dsp_api.ndb->d_fb_det) {
        if (attempt == 12) g_fb.det = -1;
        return 0;
    }
    l1s_reset_hw();
    /* read_fb_result() */
    g_fb.det = 1; g_fb.attempt = attempt; g_fb.mode = fb_mode; g_fb.fn_resp = banc_courant.fn;
    g_fb.toa = (int16_t)dsp_api.ndb->a_sync_demod[D_TOA];
    g_fb.pm = (int16_t)(dsp_api.ndb->a_sync_demod[D_PM] >> 3);
    g_fb.angle = (int16_t)dsp_api.ndb->a_sync_demod[D_ANGLE];
    g_fb.snr = (int16_t)dsp_api.ndb->a_sync_demod[D_SNR];
    g_fb.freq = ANGLE_TO_FREQ(g_fb.angle);
    dsp_api.ndb->d_fb_det = 0;
    dsp_api.ndb->a_sync_demod[D_TOA] = 0;
    tdma_sched_reset();
    return 0;
}
static const struct tdma_sched_item fb_sched_set[] = {
    SCHED_ITEM_DT(fbdet_cmd, 0, 0, 0), SCHED_END_FRAME(),
    SCHED_END_FRAME(),
    SCHED_ITEM(fbdet_resp, -4, 0, 1), SCHED_END_FRAME(), SCHED_ITEM(fbdet_resp, -4, 0, 2), SCHED_END_FRAME(),
    SCHED_ITEM(fbdet_resp, -4, 0, 3), SCHED_END_FRAME(), SCHED_ITEM(fbdet_resp, -4, 0, 4), SCHED_END_FRAME(),
    SCHED_ITEM(fbdet_resp, -4, 0, 5), SCHED_END_FRAME(), SCHED_ITEM(fbdet_resp, -4, 0, 6), SCHED_END_FRAME(),
    SCHED_ITEM(fbdet_resp, -4, 0, 7), SCHED_END_FRAME(), SCHED_ITEM(fbdet_resp, -4, 0, 8), SCHED_END_FRAME(),
    SCHED_ITEM(fbdet_resp, -4, 0, 9), SCHED_END_FRAME(), SCHED_ITEM(fbdet_resp, -4, 0, 10), SCHED_END_FRAME(),
    SCHED_ITEM(fbdet_resp, -4, 0, 11), SCHED_END_FRAME(), SCHED_ITEM(fbdet_resp, -4, 0, 12), SCHED_END_FRAME(),
    SCHED_END_SET()
};

/* One FB search in mode `mode`, command posted at the next l1_sync.
 * Returns the FCCH frame the firmware derives from it (fn_offset of
 * prim_fbsb.c, with the rounding synchronize_tdma() does through the qbits),
 * -1 if nothing; *residu = TOA offset from the nominal position
 * (23 + n x 1250), in symbols. */
static long une_fb(int mode, uint32_t *debut, int *residu)
{
    memset(&g_fb, 0, sizeof g_fb);
    tdma_schedule_set(0, fb_sched_set, (uint16_t)mode);   /* outside l1_sync: 0 = the next one */
    banc_trame();                         /* this frame's l1_sync posts the command */
    *debut = g_fb_cmd_fn + 1;             /* next_time of the command: 1st search frame */
    for (int k = 0; k < 14 && !g_fb.det; k++) banc_trame();
    if (g_fb.det <= 0) return -1;
    int toa = g_fb.toa - 23;
    int n = (int)lrint((double)toa / BITS_PER_TDMA);
    *residu = toa - n * BITS_PER_TDMA;
    /* prim_fbsb.c: fn_offset = current - attempt + ntdma, and current - attempt = debut */
    return (long)(g_fb.fn_resp - (uint32_t)g_fb.attempt) + n;
}
static int est_fcch(uint32_t f) { return (f % 51) % 10 == 0 && (f % 51) <= 40; }

static int t_fb_mode(int mode, int16_t dac, int hz_attendu, const char *quoi)
{
    banc_source = banc_cellule;
    banc_cfg.afc_dac = dac;
    int ok = 0, n = 0, sautees = 0;
    for (int essai = 0; essai < 6; essai++) {
        banc_courir(3 + 7 * (unsigned)essai);           /* different positions relative to the FCCH */
        uint32_t debut; int residu = 0;
        long fcch = une_fb(mode, &debut, &residu);
        n++;
        uint32_t premiere = debut; while (!est_fcch(premiere)) premiere++;
        if (fcch < 0) { det("essai %d : recherche des fn=%u, pas de FB en 12 trames (FCCH en %u)\n", essai, debut, premiere); continue; }
        int fe = g_fb.freq - hz_attendu;
        int juste = fcch >= (long)debut && est_fcch((uint32_t)fcch) && abs(residu) <= 64 &&
                    abs(fe) <= (hz_attendu ? abs(hz_attendu) / 4 : 100);
        if (juste && fcch != (long)premiere) sautees++;
        det("essai %d : recherche des fn=%u -> FB%d att=%d TOA=%d (residu %+d symb.) PM=%d angle=%d (%+d Hz) SNR=%d ; FCCH deduite %ld%s%s\n",
            essai, debut, mode, g_fb.attempt, g_fb.toa, residu, g_fb.pm, g_fb.angle, g_fb.freq, g_fb.snr, fcch,
            fcch == (long)premiere ? "" : est_fcch((uint32_t)fcch) ? " (une FCCH sautee)" : " (PAS une trame FCCH)",
            juste ? "" : "  <- FAUX");
        ok += juste;
    }
    det("%s : %d/%d detections justes (FCCH reelle, TOA a +-64 symboles, frequence %+d Hz +-%d) ; %d fois la 1re FCCH sautee",
        quoi, ok, n, hz_attendu, hz_attendu ? abs(hz_attendu) / 4 : 100, sautees);
    return ok == n ? V_PASS : V_FAIL;
}
static int t_fb0(void) { return t_fb_mode(0, -700, 0, "FB mode 0 (acquisition)"); }
static int t_fb1(void) { return t_fb_mode(1, -700, 0, "FB mode 1 (poursuite)"); }
/* calypso_twl3025.c: (dac + 700) x 287 / (2^15/947) Hz, ~8.29 Hz/LSB. The VCXO
 * pulls by +60 LSB: the received carrier appears at -497 Hz, so the firmware
 * loop (afc_correct: dac += norm x err / slope) brings it back towards -700. */
static int t_fb_afc(void)
{
    int hz = (int)lrint(-60.0 * 287.0 / (32768.0 / 947.0));
    return t_fb_mode(0, -700 + 60, hz, "FB mode 0, VCXO +60 LSB (d_afc -640)");
}

/* SB */
static struct { int fait, crc_ok; uint32_t sb; int16_t toa, pm, angle, snr; uint32_t fn_resp; uint16_t a0; } g_sb[3];
static int sbdet_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    dsp_api.db_w->d_task_md = SB_DSP_TASK;
    dsp_api.ndb->d_fb_mode = 0;
    return 0;
}
static int sbdet_resp(uint8_t p1, uint8_t attempt, uint16_t p3)
{
    (void)p1; (void)p3;
    if (attempt > 2) return 0;
    g_sb[attempt].fait = 1;
    g_sb[attempt].fn_resp = banc_courant.fn;
    dsp_api.r_page_used = 1;
    g_sb[attempt].a0 = dsp_api.db_r->a_sch[0];
    if (dsp_api.db_r->a_sch[0] & (1 << B_SCH_CRC)) return 0;
    g_sb[attempt].crc_ok = 1;
    g_sb[attempt].toa = (int16_t)dsp_api.db_r->a_serv_demod[D_TOA];
    g_sb[attempt].pm = (int16_t)(dsp_api.db_r->a_serv_demod[D_PM] >> 3);
    g_sb[attempt].angle = (int16_t)dsp_api.db_r->a_serv_demod[D_ANGLE];
    g_sb[attempt].snr = (int16_t)dsp_api.db_r->a_serv_demod[D_SNR];
    g_sb[attempt].sb = dsp_api.db_r->a_sch[3] | (uint32_t)dsp_api.db_r->a_sch[4] << 16;
    return 0;
}
static const struct tdma_sched_item sb_sched_set[] = {
    SCHED_ITEM_DT(sbdet_cmd, 0, 0, 1), SCHED_END_FRAME(),
    SCHED_ITEM_DT(sbdet_cmd, 0, 0, 2), SCHED_END_FRAME(),
    SCHED_END_FRAME(),
    SCHED_ITEM(sbdet_resp, -4, 0, 1), SCHED_END_FRAME(),
    SCHED_ITEM(sbdet_resp, -4, 0, 2), SCHED_END_FRAME(),
    SCHED_END_SET()
};
/* l1s_decode_sb() */
static uint8_t decode_sb(uint32_t sb, uint32_t *fn)
{
    unsigned t1 = ((sb >> 23) & 1) | ((sb >> 7) & 0x1fe) | ((sb << 9) & 0x600);
    unsigned t2 = (sb >> 18) & 0x1f;
    unsigned t3p = ((sb >> 24) & 1) | ((sb >> 15) & 6);
    *fn = gsmtime2fn(t1, t2, t3p * 10 + 1);
    return (sb >> 2) & 0x3f;
}

static int t_sb(void)
{
    /* The SB command targets each SCH frame directly (p51 = 1, 11, .., 41):
     * the 1st command of sb_sched_set has next_time = SCH frame. */
    banc_source = banc_cellule;
    int n = 0, ok = 0, crc_faux = 0, faux = 0, rate = 0, fen = 0;
    char ligne[400];
    for (int k = 0; k < 20; k++) {
        uint32_t c = banc_fn();                 /* current_time of the next l1_sync */
        uint32_t s = c + 2; while ((s % 51) % 10 != 1 || (s % 51) > 41) s++;
        unsigned long fen0 = banc_stats.depots_fenetre_sb;
        memset(g_sb, 0, sizeof g_sb);
        while (banc_fn() < s - 2) banc_trame();
        /* l1_sync(s-2) schedules the set at +1: cmd1 at l1_sync(s-1), next_time s */
        tdma_schedule_set(1, sb_sched_set, 0);
        for (int i = 0; i < 6; i++) banc_trame();
        n++;
        bool dans_fenetre = banc_stats.depots_fenetre_sb > fen0;
        fen += dans_fenetre;
        uint32_t fn_dec = 0; uint8_t bsic = 0;
        if (g_sb[1].crc_ok) {
            bsic = decode_sb(g_sb[1].sb, &fn_dec);
            bool juste = bsic == banc_bsic && fn_dec == s;
            if (juste) ok++; else { faux++; crc_faux++; }
            snprintf(ligne, sizeof ligne, "SCH fn=%u : CRC ok, BSIC=%u fn=%u TOA=%d SNR=%d%s\n", s, bsic, fn_dec,
                     g_sb[1].toa, g_sb[1].snr, juste ? "" : "  <- CONTENU FAUX");
        } else {
            rate++;
            snprintf(ligne, sizeof ligne, "SCH fn=%u : CRC KO%s (2e essai sur trame factice : %s)\n", s,
                     dans_fenetre ? "" : ", jamais livre dans une fenetre SB", g_sb[2].crc_ok ? "CRC ok ?!" : "CRC KO");
            if (g_sb[2].crc_ok) faux++;
        }
        if (g_v || !g_sb[1].crc_ok || faux) det("%s", ligne);
        vlog("%s", ligne);
    }
    det("%d SCH vises : %d decodes justes, %d CRC KO, %d CRC ok au contenu faux ; %d livres dans une fenetre SB",
        n, ok, rate, faux, fen);
    (void)crc_faux;
    if (faux) return V_FAIL;
    /* a healthy receiver decodes a clean SCH every time; 1 in 20 is tolerated */
    return (ok >= n - 1) ? V_PASS : V_FAIL;
}

/* FB0 -> FB1 -> SB, like l1s_fbsb_req() + the responses of prim_fbsb.c */
static int t_fbsb(void)
{
    banc_source = banc_cellule;
    banc_cfg.afc_dac = -700;
    banc_courir(7);
    uint32_t debut; int residu;
    long f0 = une_fb(0, &debut, &residu);
    if (f0 < 0) { det("FB0 introuvable"); return V_FAIL; }
    det("FB0 : TOA=%d %+d Hz -> FCCH %ld\n", g_fb.toa, g_fb.freq, f0);
    long f1 = une_fb(1, &debut, &residu);
    if (f1 < 0) { det("FB1 introuvable"); return V_FAIL; }
    det("FB1 : TOA=%d %+d Hz -> FCCH %ld\n", g_fb.toa, g_fb.freq, f1);
    /* delay = fn_offset + 11 - fn - 1, scheduled in the l1_sync of the response */
    int toa = g_fb.toa - 23;
    int ntdma = toa < 0 ? -1 : toa / BITS_PER_TDMA;
    int fn_offset = (int)g_fb.fn_resp - g_fb.attempt + ntdma;
    /* we are past the response frame: the set starts at the next l1_sync */
    int delay = fn_offset + 11 - (int)banc_fn() - 1;
    if (delay < 0) delay = 0;
    uint32_t s_vise = (uint32_t)(fn_offset + 11);
    /* The SCH the window can catch: the cell's first SCH frame from s_vise on. With the FB TOA
     * the ROM reports here (8755 = 7 x 1250 + 5, 18 symbols before the nominal 23, the same value
     * as on the live bench) the firmware's truncating toa / 1250 lands s_vise on the FCCH frame
     * before the SCH; the firmware does not compare with s_vise, it takes the clock the SB
     * carries. Expected: the cell's clock at that SCH. */
    uint32_t s_cell = s_vise;
    while (!((s_cell % 51) % 10 == 1 && (s_cell % 51) <= 41)) s_cell++;
    memset(g_sb, 0, sizeof g_sb);
    tdma_schedule_set((uint8_t)(delay + 1), sb_sched_set, 0);
    for (int i = 0; i < delay + 8; i++) banc_trame();
    for (int a = 1; a <= 2; a++) {
        if (!g_sb[a].crc_ok) { det("SB essai %d : CRC KO\n", a); continue; }
        uint32_t fn_dec; uint8_t bsic = decode_sb(g_sb[a].sb, &fn_dec);
        det("SB essai %d : CRC ok BSIC=%u fn=%u (vise %u, SCH de la cellule %u) TOA=%d\n", a, bsic, fn_dec, s_vise, s_cell, g_sb[a].toa);
        if (bsic == banc_bsic && fn_dec == s_cell) {
            /* THE TOA OF THE SB, AS THE FIRMWARE USES IT (prim_fbsb.c l1s_sbdet_resp): toa -= 23,
             * qbits = toa * 4; qbits < 0 adds a frame to fn_offset (> QBITS_PER_TDMA removes one)
             * and synchronize_tdma() moves the TPU by almost a whole frame. Measured on the bench
             * (2026-12-10): the free ROM gave 21 where the TI ROM gives 23 for the same SCH, the
             * firmware answered qbits=4992 and its clock ran one frame ahead of the BTS: every
             * normal burst of a block got the frame before (b0 the SCH), FIRE KO on every BCCH. */
            int q = (g_sb[a].toa - 23) * 4, saut = q < 0 ? 1 : q > 5000 ? -1 : 0;   /* QBITS_PER_TDMA */
            if (saut) {
                det("acquisition : TOA du SB %d -> qbits %d, le firmware decale son horloge de %+d trame", g_sb[a].toa, q, saut);
                return V_FAIL;
            }
            /* THE FRAME THE RESULT IS READ IN. On the first successful attempt the firmware sets
             * current_time = SCH fn + SB2_LATENCY (2), whatever the attempt: the result must
             * become readable exactly 2 frames after the SCH. One frame early and the ARM clock
             * runs one frame ahead of the cell (measured on the bench 2026-12-10 with the free ROM:
             * the window of burst 0 of every BCCH block got the SCH). */
            /* a_sch[0] OF A DECODED SCH: B_BLUD (bit 15) set, as the TI ROM writes it (8000h; 8100h
             * with a CRC error). The bench reads this word to realign its stream after the SCH it
             * plays ahead in the window of attempt 1 (calypso_bsp.c sc_rom_a_decode); without
             * B_BLUD it counted a failure, did not realign, and the firmware clock stayed one frame
             * ahead of the BTS (bench, free ROM, 2026-12-10). */
            if (g_sb[a].a0 != 0x8000) {
                det("acquisition : a_sch[0]=%04x pour un SCH decode (ROM TI : 8000, B_BLUD)", g_sb[a].a0);
                return V_FAIL;
            }
            int ecart = (int)g_sb[a].fn_resp - (int)(fn_dec + 2);
            if (ecart) {
                det("acquisition : SB lu a la trame %u, le firmware se cale sur %u (SCH %u + 2) : horloge %+d trame",
                    g_sb[a].fn_resp, fn_dec + 2, fn_dec, -ecart);
                return V_FAIL;
            }
            det("acquisition complete FB0/FB1/SB : BSIC %u, horloge %u, qbits %d", bsic, fn_dec, q);
            return V_PASS;
        }
    }
    det("SB non decode apres FB1 (SCH vise %u)", s_vise);
    return V_FAIL;
}

/* ===================================================================== */
/*  downlink NB (layer1/prim_rx_nb.c)                                      */
/* ===================================================================== */
static struct { int n_blocs, ok, fire, faux, vide, mauvais_id, err_tot; uint16_t tache; uint8_t chan_type;
                uint32_t blocs_fn[64]; int toa[4], snr[4]; char premier_ko[400]; } g_nb;
static uint8_t g_nb_l2_attendu[23];
static const uint8_t *(*g_nb_l2_de)(uint32_t fn0);
static int nb_resp(uint8_t p1, uint8_t burst_id, uint16_t p3)
{
    (void)p1; (void)p3;
    if (dsp_api.db_r->d_task_d == 0) { g_nb.vide++; return 0; }          /* "EMPTY" */
    if (dsp_api.db_r->d_burst_d != burst_id) { g_nb.mauvais_id++; return 0; }
    g_nb.toa[burst_id] = (int16_t)dsp_api.db_r->a_serv_demod[D_TOA];
    g_nb.snr[burst_id] = dsp_api.db_r->a_serv_demod[D_SNR];
    if (burst_id == 3) {
        uint32_t fn0 = banc_courant.fn - 4;       /* rx of burst 0 */
        uint8_t l2[23];
        uint16_t fire = (dsp_api.ndb->a_cd[0] & ((1 << B_FIRE1) | (1 << B_FIRE0))) >> B_FIRE0;
        uint16_t err = dsp_api.ndb->a_cd[2];
        dsp_memcpy_from_api(l2, &dsp_api.ndb->a_cd[3], 23, 0);
        const uint8_t *att = g_nb_l2_de(fn0);
        g_nb.n_blocs++;
        g_nb.err_tot += err;
        bool egal = att && !memcmp(l2, att, 23);
        if (!fire && egal) g_nb.ok++;
        else {
            if (fire) g_nb.fire++; else g_nb.faux++;
            if (!g_nb.premier_ko[0]) {
                char h1[80], h2[80]; hex23(h1, l2, 8); hex23(h2, att ? att : l2, 8);
                snprintf(g_nb.premier_ko, sizeof g_nb.premier_ko, "bloc fn0=%u : a_cd0=%04x FIRE=%u err=%u L2 %s.. attendu %s..",
                         fn0, dsp_api.ndb->a_cd[0], fire, err, h1, h2);
            }
        }
        vlog("bloc fn0=%u a_cd0=%04x FIRE=%u err=%u %s TOA=%d/%d/%d/%d\n", fn0, dsp_api.ndb->a_cd[0], fire, err,
             egal ? "L2 egal" : "L2 DIFFERENT", g_nb.toa[0], g_nb.toa[1], g_nb.toa[2], g_nb.toa[3]);
        dsp_api.db_w->d_task_d = 0;
    }
    dsp_api.r_page_used = 1;
    return 0;
}
static int nb_cmd(uint8_t p1, uint8_t burst_id, uint16_t p3)
{
    (void)p1; (void)p3;
    dsp_load_tch_param(&banc_suivant, SIG_ONLY_MODE, g_nb.chan_type, 0, 0, 0, 0);
    dsp_load_rx_task(g_nb.tache, burst_id, banc_bsic & 7);
    return 0;
}
static const struct tdma_sched_item nb_sched_set[] = {
    SCHED_ITEM_DT(nb_cmd, 0, 0, 0), SCHED_END_FRAME(),
    SCHED_ITEM_DT(nb_cmd, 0, 0, 1), SCHED_END_FRAME(),
    SCHED_ITEM(nb_resp, -4, 0, 0), SCHED_ITEM_DT(nb_cmd, 0, 0, 2), SCHED_END_FRAME(),
    SCHED_ITEM(nb_resp, -4, 0, 1), SCHED_ITEM_DT(nb_cmd, 0, 0, 3), SCHED_END_FRAME(),
    SCHED_ITEM(nb_resp, -4, 0, 2), SCHED_END_FRAME(),
    SCHED_ITEM(nb_resp, -4, 0, 3), SCHED_END_FRAME(),
    SCHED_END_SET()
};
static const uint8_t *nb_l2_cellule(uint32_t fn0) { return cellule_nb_alea(fn0, (int)(fn0 % 51)); }

/* Read n xCCH blocks of the cell at position p51 (2 = BCCH, 6 = CCCH,
 * 22 = SDCCH/4 n0, 42 = SACCH/4 ...) with task `tache`. */
static int nb_lecture(uint16_t tache, uint8_t chan_type, int p51, int modulo, int n_blocs, const char *quoi)
{
    memset(&g_nb, 0, sizeof g_nb);
    g_nb.tache = tache; g_nb.chan_type = chan_type;
    g_nb_l2_de = nb_l2_cellule;
    banc_source = banc_cellule;
    banc_cellule_nb = cellule_nb_alea;
    banc_mframe_ajouter(nb_sched_set, (uint16_t)modulo, (uint16_t)p51, 0);
    uint32_t lim = banc_fn() + (uint32_t)(modulo * (n_blocs + 1) + 10);
    while (g_nb.n_blocs < n_blocs && banc_fn() < lim) banc_trame();
    banc_mframe_vider();
    det("%s (tache %u) : %d/%d blocs decodes justes, %d FIRE KO, %d contenu faux, %d erreurs canal au total ; "
        "R vide %d, d_burst_d faux %d ; TOA dernier bloc %d/%d/%d/%d",
        quoi, tache, g_nb.ok, g_nb.n_blocs, g_nb.fire, g_nb.faux, g_nb.err_tot, g_nb.vide, g_nb.mauvais_id,
        g_nb.toa[0], g_nb.toa[1], g_nb.toa[2], g_nb.toa[3]);
    if (g_nb.premier_ko[0]) det("\n1er echec : %s", g_nb.premier_ko);
    if (g_nb.n_blocs == 0) { det("\naucun bloc rendu"); return V_FAIL; }
    return (g_nb.ok == g_nb.n_blocs && g_nb.n_blocs >= n_blocs) ? V_PASS : V_FAIL;
}
static int t_nb_bcch(void) { return nb_lecture(ALLC_DSP_TASK, SDCCH_4, 2, 51, 8, "BCCH norm. (ALLC, comme osmocom-bb)"); }
/* DMA IT WITHOUT A TRANSFER, measured on the bench (BCCH, free ROM): in the frames of bursts 0 and 3
 * the DSP took a DMA interrupt (vector 30, IFR bit 14) after arming its NB window and BEFORE the
 * burst was deposited -- DMA2_CTRL read back 00A1h, ENABLE still 1. The ROM processed the other
 * page, stale since an FB window, and then the real burst found no window: 60 coded bits wrong per
 * block, no SI read. Here the same interrupt is raised after phase A of every frame. */
static void it_dma_parasite(uint32_t fn)
{
    (void)fn;
    if (!(banc_dsp->imr & (1u << 14))) return;
    c54x_interrupt_ex(banc_dsp, 30, 14);
    banc_dsp->idle = false;                     /* taken now, as the bridge wakes the DSP on it */
    for (int k = 0; k < 400 && !banc_dsp->idle && banc_dsp->running; k++) c54x_run(banc_dsp, 256);
}
static int t_nb_it(void)
{
    banc_crochet_phase_a = it_dma_parasite;
    int v = nb_lecture(ALLC_DSP_TASK, SDCCH_4, 2, 51, 8, "BCCH, IT DMA parasite avant chaque burst");
    banc_crochet_phase_a = NULL;
    return v;
}

/* ===================================================================== */
/*  downlink xCCH: ROM against libosmocoding, without then with noise      */
/* ===================================================================== */
/* The cell sends BCCH block k = vecteur(20000 + k) (k = fn0 / 51). The ROM decodes it (task 24,
 * nb_lecture). On the same noisy I/Q the host decodes too: ideal coherent receiver (phase and
 * timing known: bit = Re(s (-j)^(k+3)) < 0, checked at 0 errors on 7300 noise-free bits), soft
 * bits scaled to the amplitude, then gsm0503_xcch_decode. The host chain is a reference for the
 * decoder, not a realistic receiver: it knows what the ROM has to estimate. */
static void vecteur(uint32_t k, uint8_t *o, int n);
static uint8_t g_rx_l2[64][23];
static const uint8_t *cellule_nb_vecteur(uint32_t fn0, int p51)
{
    (void)p51;
    uint8_t *l2 = g_rx_l2[(fn0 / 51) % 64];
    vecteur(20000u + fn0 / 51, l2, 23);
    return l2;
}
static const uint8_t *nb_l2_vecteur(uint32_t fn0) { return cellule_nb_vecteur(fn0, 2); }
static struct { sbit_t s[4 * 116]; uint32_t fn0; int n; unsigned blocs, ok, err, bits; } g_hote;
static void hote_iq(uint32_t fn, char type, const int16_t *iq, int n, int amp)
{
    (void)type; (void)n;
    uint32_t p51 = fn % 51;
    if (p51 < 2 || p51 > 5) return;                 /* BCCH: 2..5 */
    uint32_t fn0 = fn - (p51 - 2);
    if (p51 == 2) { g_hote.fn0 = fn0; g_hote.n = 0; }
    if (g_hote.fn0 != fn0) return;
    sbit_t *d = g_hote.s + 116 * (p51 - 2);
    for (int i = 0; i < 116; i++) {
        int k = i < 58 ? 3 + i : 87 + (i - 58);
        /* Re(s (-j)^m), m = k + 3: m % 4 = 0 -> I, 1 -> Q, 2 -> -I, 3 -> -Q */
        int m = (k + 3) % 4, si = iq[2 * k], sq = iq[2 * k + 1];
        double v = (m == 0 ? si : m == 1 ? sq : m == 2 ? -si : -sq) * 127.0 / amp;
        d[i] = (sbit_t)(v > 127 ? 127 : v < -127 ? -127 : lrint(v));
    }
    if (++g_hote.n == 4) {
        uint8_t l2[23]; int ne = 0, nb = 0;
        int r = gsm0503_xcch_decode(l2, g_hote.s, &ne, &nb);
        g_hote.blocs++; g_hote.err += (unsigned)ne; g_hote.bits += (unsigned)nb;
        g_hote.ok += r == 0 && !memcmp(l2, cellule_nb_vecteur(fn0, 2), 23);
    }
}
static int rx_xcch(int n_blocs, double sigma, int *rom_ok, int *rom_n, int *rom_err)
{
    memset(&g_hote, 0, sizeof g_hote);
    banc_bruit_sigma = sigma;
    banc_crochet_iq = hote_iq;
    memset(&g_nb, 0, sizeof g_nb);
    g_nb.tache = ALLC_DSP_TASK; g_nb.chan_type = SDCCH_4;
    g_nb_l2_de = nb_l2_vecteur;
    banc_source = banc_cellule;
    banc_cellule_nb = cellule_nb_vecteur;
    banc_mframe_ajouter(nb_sched_set, 51, 2, 0);
    uint32_t lim = banc_fn() + (uint32_t)(51 * (n_blocs + 1) + 10);
    while (g_nb.n_blocs < n_blocs && banc_fn() < lim) banc_trame();
    banc_mframe_vider();
    banc_crochet_iq = NULL;
    banc_bruit_sigma = 0;
    banc_cellule_nb = cellule_nb_alea;
    *rom_ok = g_nb.ok; *rom_n = g_nb.n_blocs; *rom_err = g_nb.err_tot;
    return g_nb.ok == g_nb.n_blocs && g_nb.n_blocs == n_blocs ? V_PASS : V_FAIL;
}
static int t_rx_xcch(void)
{
    int ok, n, err;
    int v = rx_xcch(200, 0, &ok, &n, &err);
    det("BCCH sans bruit, 200 vecteurs (zero, un, damiers, aleatoires) : ROM %d/%d blocs justes (%d erreurs canal) ; "
        "hote (recepteur ideal + gsm0503_xcch_decode) %u/%u", ok, n, err, g_hote.ok, g_hote.blocs);
    if (g_nb.premier_ko[0]) det("\n1er echec ROM : %s", g_nb.premier_ko);
    return (v == V_PASS && g_hote.ok == g_hote.blocs && g_hote.blocs >= 199) ? V_PASS : V_FAIL;
}
/* Error rate against noise, no pass threshold: tests/vecteurs/rx-bruit.csv. sigma per I/Q
 * component at amplitude 30000: Es/N0 = 30000^2 / (2 sigma^2). */
static int t_rx_bruit(void)
{
    const char *d = getenv("DSP_TESTER_VECTEURS");
    char nom[512]; snprintf(nom, sizeof nom, "%s/rx-bruit.csv", d && *d ? d : ".");
    FILE *f = fopen(nom, "w");
    if (f) fprintf(f, "sigma,es_n0_db,blocs,rom_blocs_ok,rom_bler,rom_erreurs_canal,hote_blocs_ok,hote_bler,hote_erreurs_canal,hote_ber_brut\n");
    static const double sigmas[] = { 0, 3000, 6000, 9000, 12000, 15000, 18000, 21000, 24000, 27000, 30000, 36000 };
    for (unsigned i = 0; i < sizeof sigmas / sizeof sigmas[0]; i++) {
        int ok, n, err;
        rx_xcch(100, sigmas[i], &ok, &n, &err);
        double esn0 = sigmas[i] > 0 ? 10 * log10(30000.0 * 30000.0 / (2 * sigmas[i] * sigmas[i])) : 99;
        det("sigma %5.0f (Es/N0 %5.1f dB) : ROM %3d/%d blocs justes, %5d erreurs canal | hote %3u/%u, %5u erreurs canal sur %u bits\n",
            sigmas[i], esn0, ok, n, err, g_hote.ok, g_hote.blocs, g_hote.err, g_hote.bits);
        if (f) fprintf(f, "%.0f,%.2f,%d,%d,%.4f,%d,%u,%.4f,%u,%.5f\n", sigmas[i], esn0, n, ok, n ? 1.0 - (double)ok / n : 1.0, err,
                       g_hote.ok, g_hote.blocs ? 1.0 - (double)g_hote.ok / g_hote.blocs : 1.0, g_hote.err,
                       g_hote.bits ? (double)g_hote.err / g_hote.bits : 0.0);
    }
    if (f) fclose(f);
    det("courbe : %s (pas de seuil de reussite)", nom);
    return V_PASS;
}

/* ===================================================================== */
/*  uplink NB (layer1/prim_tx_nb.c)                                        */
/* ===================================================================== */
static struct { uint16_t tache; uint8_t l2[16][23]; uint32_t fn_cmd[16][4]; int n_blocs; int sacch; } g_tx;
/* L2 content of block i of the run (NULL: l2_bloc of the frame) */
static void (*g_tx_motif)(int i, uint8_t l2[23]);
static int tx_resp(uint8_t p1, uint8_t burst_id, uint16_t p3)
{
    (void)p1; (void)burst_id; (void)p3;
    dsp_api.r_page_used = 1;
    return 0;
}
static int tx_cmd(uint8_t p1, uint8_t burst_id, uint16_t p3)
{
    (void)p3;
    if (burst_id == 0) {
        uint16_t *info = dsp_api.ndb->a_cu;
        int b = g_tx.n_blocs < 16 ? g_tx.n_blocs : 15;
        if (g_tx_motif) g_tx_motif(g_tx.n_blocs, g_tx.l2[b]);
        else l2_bloc(0x7000u + (uint32_t)banc_suivant.fn, g_tx.l2[b]);
        info[0] = (1 << B_BLUD);
        info[1] = 0;
        info[2] = 0;
        dsp_memcpy_to_api(&info[3], g_tx.l2[b], 23, 0);
        g_tx.n_blocs++;
    }
    if (g_tx.n_blocs >= 1 && g_tx.n_blocs <= 16) g_tx.fn_cmd[g_tx.n_blocs - 1][burst_id & 3] = banc_suivant.fn;
    if (p1 == 2) dsp_load_tch_param(&banc_suivant, SIG_ONLY_MODE, SDCCH_4, 0, 0, 0, 0);
    else         dsp_load_tch_param(&banc_suivant, SIG_ONLY_MODE, INVALID_CHANNEL, 0, 0, 0, 0);
    dsp_load_tx_task(g_tx.tache, burst_id, banc_bsic & 7);
    return 0;
}
static const struct tdma_sched_item nb_sched_set_ul[] = {
    SCHED_ITEM_DT(tx_cmd, 3, 2, 0), SCHED_END_FRAME(),
    SCHED_ITEM_DT(tx_cmd, 3, 2, 1), SCHED_END_FRAME(),
    SCHED_ITEM(tx_resp, -4, 2, 0), SCHED_ITEM_DT(tx_cmd, 3, 2, 2), SCHED_END_FRAME(),
    SCHED_ITEM(tx_resp, -4, 2, 1), SCHED_ITEM_DT(tx_cmd, 3, 2, 3), SCHED_END_FRAME(),
    SCHED_ITEM(tx_resp, -4, 2, 2), SCHED_END_FRAME(),
    SCHED_ITEM(tx_resp, -4, 2, 3), SCHED_END_FRAME(),
    SCHED_END_SET()
};

/* Compare the bursts sent (banc_ul) after each block command with
 * gsm0503_xcch_encode; a5: expected stream XORed (algo, Kc) at the burst's fn. */
static int ul_comparer_xcch(int a5_algo, const uint8_t *kc, const char *quoi)
{
    int blocs_ok = 0, bursts_ok = 0, bursts_n = 0, manquants = 0;
    char premier[600] = "";
    int tsp_ok = 0; char premier_tsp[200] = "";
    for (int b = 0; b < g_tx.n_blocs && b < 16; b++) {
        ubit_t e[4 * 116];
        gsm0503_xcch_encode(e, g_tx.l2[b]);
        int bon = 0;
        for (int k = 0; k < 4; k++) {
            uint32_t f = g_tx.fn_cmd[b][k];
            /* the burst sent for frame f: captured at the end of frame f */
            const struct banc_ul_burst *u = NULL;
            for (int i = 0; i < banc_n_ul && i < BANC_UL_MAX; i++)
                if (banc_ul[i].fn == f) u = &banc_ul[i];
            bursts_n++;
            if (!u) { manquants++; if (!premier[0]) snprintf(premier, sizeof premier, "bloc %d burst %d (fn %u) : aucun burst emis (0x3d9b immobile)", b, k, f); continue; }
            uint8_t att[116];
            memcpy(att, e + 116 * k, 116);
            if (a5_algo) {
                ubit_t dl[114], ul[114];
                osmo_a5(a5_algo, kc, f, dl, ul);
                for (int j = 0; j < 57; j++) { att[j] ^= ul[j]; att[59 + j] ^= ul[57 + j]; }
            }
            /* the burst that reaches the air (bridge PONT_UL_RAW=1): the final normal burst of the
             * TSP script, 3 tail, 57, hl, TSC (d_ctrl_system), hu, 57, 3 tail */
            {
                static const char *tsc26[8] = { "00100101110000100010010111", "00101101110111100010110111",
                    "01000011101110100100001110", "01000111101101000100011110", "00011010111001000001101011",
                    "01001110101100000100111010", "10100111110110001010011111", "11101111000100101110111100" };
                char nb[149]; int p = 0;
                memcpy(nb, "000", 3); p = 3;
                for (int j = 0; j < 58; j++) nb[p++] = '0' + att[j];
                memcpy(nb + p, tsc26[banc_bsic & 7], 26); p += 26;
                for (int j = 58; j < 116; j++) nb[p++] = '0' + att[j];
                memcpy(nb + p, "000", 3); p += 3; nb[p] = 0;
                int vu = 0; char flux[161];
                for (int i = 0; i < banc_n_tsp && i < BANC_UL_MAX && !vu; i++) {
                    const struct banc_tsp_burst *t = &banc_tsp[i];
                    for (int w = 0; w < 16; w++) for (int b2 = 0; b2 < 10; b2++) flux[10 * w + b2] = '0' + ((t->mots[w] >> (15 - b2)) & 1);
                    flux[160] = 0;
                    vu = strstr(flux, nb) != NULL;
                }
                tsp_ok += vu;
                if (!vu && !premier_tsp[0])
                    snprintf(premier_tsp, sizeof premier_tsp, "bloc %d burst %d (fn %u) : burst normal de 148 bits absent du script TSP", b, k, f);
            }
            unsigned d = popdiff(u->bits, att, 116);
            if (!d && u->rang == k) { bon++; bursts_ok++; continue; }
            if (!premier[0]) {
                int dec = 99;
                if (a5_algo) {            /* ciphered at another frame? */
                    for (int df = -3; df <= 3; df++) {
                        uint8_t a2[116]; memcpy(a2, e + 116 * k, 116);
                        ubit_t dl[114], ul[114]; osmo_a5(a5_algo, kc, f + df, dl, ul);
                        for (int j = 0; j < 57; j++) { a2[j] ^= ul[j]; a2[59 + j] ^= ul[57 + j]; }
                        if (!popdiff(u->bits, a2, 116)) { dec = df; break; }
                    }
                }
                unsigned dclair = popdiff(u->bits, e + 116 * k, 116);
                snprintf(premier, sizeof premier, "bloc %d burst %d (fn %u, rang ROM %d) : %u bits faux sur 116 (%u contre le burst en clair)%s",
                         b, k, f, u->rang, d, dclair,
                         dec != 99 ? (dec ? " ; chiffre avec le flux d'une autre trame" : "") : "");
                if (dec != 99 && dec) { size_t l = strlen(premier); snprintf(premier + l, sizeof premier - l, " (fn%+d)", dec); }
            }
        }
        if (bon == 4) blocs_ok++;
    }
    det("%s : %d/%d blocs identiques a gsm0503_xcch_encode%s (%d/%d bursts, %d non emis)",
        quoi, blocs_ok, g_tx.n_blocs, a5_algo ? " + A5" : "", bursts_ok, bursts_n, manquants);
    det(" ; burst final dans le script TSP : %d/%d", tsp_ok, bursts_n);
    if (premier[0]) det("\n1er ecart : %s", premier);
    if (premier_tsp[0]) det("\n1er ecart TSP : %s", premier_tsp);
    return (g_tx.n_blocs > 0 && blocs_ok == g_tx.n_blocs && tsp_ok == bursts_n) ? V_PASS : V_FAIL;
}

static int ul_bloc(uint16_t tache, int p51, int modulo, int n_blocs, int a5, const uint8_t *kc, const char *quoi)
{
    memset(&g_tx, 0, sizeof g_tx);
    g_tx.tache = tache;
    banc_source = banc_cellule;
    if (a5) dsp_load_ciph_param(a5, kc);
    banc_mframe_ajouter(nb_sched_set_ul, (uint16_t)modulo, (uint16_t)p51, 0);
    uint32_t lim = banc_fn() + (uint32_t)(modulo * (n_blocs + 1) + 10);
    while (banc_fn() < lim && g_tx.n_blocs < n_blocs) banc_trame();
    banc_mframe_vider();
    banc_courir(8);
    return ul_comparer_xcch(a5, kc, quoi);
}
static int t_tx_sdcch(void) { return ul_bloc(DUL_DSP_TASK, 22 + 15, 51, 6, 0, NULL, "SDCCH/4 n0 montant (DUL, comme osmocom-bb)"); }
/* Same block, A5/1-ciphered by the ROM: ul_comparer_xcch compares with the osmo_a5(kc, fn) stream
 * of the command's frame (next_time) and tells whether the ROM ciphered with the stream of another
 * frame (fn+-d): at which time the ROM ciphers the uplink (99-couverture.sh:137). */
static int t_tx_sdcch_a5(void)
{
    static const uint8_t kc[8] = { 0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0 };
    return ul_bloc(DUL_DSP_TASK, 22 + 15, 51, 6, 1, kc, "SDCCH/4 n0 montant chiffre A5/1 (DUL)");
}

/* ===================================================================== */
/*  uplink RACH (layer1/prim_rach.c)                                       */
/* ===================================================================== */
/* The firmware writes d_rach = (ra << 8) | (bsic << 2) in the NDB and d_task_ra = RACH_DSP_TASK (10)
 * in the W page (prim_rach.c l1s_tx_rach_cmd). The ROM codes the access burst (36 coded bits) in its
 * mode 2 TX ring (pointer 0x3d97), the serialiser 0x8900 copies it into data[0x3f8a] at the transmit
 * frame, and the transmitter 0x85a2 adds the sync sequence (DROM 0xa0d9, 41 bits) and the tail bits.
 * Here the 36 coded bits found in 0x3f8a are compared with gsm0503_rach_ext_encode(ra, bsic)
 * (bits 49..84 of the 148-bit burst). */
static struct { uint8_t ra, bsic; uint32_t fn_cmd; } g_rach;
static int rach_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    dsp_api.ndb->d_rach = (uint16_t)((g_rach.ra << 8) | (g_rach.bsic << 2));
    dsp_api.db_w->d_task_ra = RACH_DSP_TASK;
    g_rach.fn_cmd = banc_suivant.fn;
    return 0;
}
static int rach_resp(uint8_t p1, uint8_t p2, uint16_t p3) { (void)p1; (void)p2; (void)p3; dsp_api.r_page_used = 1; return 0; }
static const struct tdma_sched_item rach_sched_set[] = {
    SCHED_ITEM_DT(rach_cmd, 3, 1, 0), SCHED_END_FRAME(),
    SCHED_END_FRAME(),
    SCHED_ITEM(rach_resp, -4, 1, 0), SCHED_END_FRAME(),
    SCHED_END_SET()
};
static int t_rach(void)
{
    banc_source = banc_cellule;
    static const char *sync = "01001011011111111001100110101010001111000";   /* 05.02 5.2.7, 41 bits */
    int n = 0, ok36 = 0, ok148 = 0;
    for (int essai = 0; essai < 5; essai++) {
        banc_courir(4);
        g_rach.ra = alea8(); g_rach.bsic = banc_bsic;
        int n0 = banc_n_tsp;
        tdma_schedule_set(0, rach_sched_set, 0);
        banc_courir(6);
        n++;
        ubit_t cod[36];
        gsm0503_rach_ext_encode(cod, g_rach.ra, g_rach.bsic, false);
        /* 1. the 36 coded bits in data[0x3f8a..0x3f8c] (the ROM's coder) */
        const uint16_t *m = banc_dsp->data;
        int d36 = 0;
        for (int k = 0; k < 36; k++) d36 += ((m[0x3f8a + k / 16] >> (15 - k % 16)) & 1) != cod[k];
        /* 2. the final burst (TSP script, transmitter 0x8605): [8 guard][8 extended tail 00111010][41 sync][36][3 tail][guard] */
        char att[8 + 41 + 36 + 3 + 1]; int p = 0;
        memcpy(att, "00111010", 8); p = 8;
        memcpy(att + p, sync, 41); p += 41;
        for (int k = 0; k < 36; k++) att[p++] = '0' + cod[k];
        memcpy(att + p, "000", 3); p += 3; att[p] = 0;
        int trouve = -1; char flux[161];
        for (int i = n0; i < banc_n_tsp; i++) {
            const struct banc_tsp_burst *t = &banc_tsp[i % BANC_UL_MAX];
            for (int w = 0; w < 16; w++) for (int b = 0; b < 10; b++) flux[10 * w + b] = '0' + ((t->mots[w] >> (15 - b)) & 1);
            flux[160] = 0;
            const char *q = strstr(flux, att);
            if (q) { trouve = (int)(q - flux); break; }
        }
        det("essai %d : ra=%02x bsic=%u : 36 bits codes dans 0x3f8a : %d faux ; burst final (TSP, %d capture%s) : [queue 00111010][sync][36][000] %s\n",
            essai, g_rach.ra, g_rach.bsic, d36, banc_n_tsp - n0, banc_n_tsp - n0 > 1 ? "s" : "",
            trouve >= 0 ? "trouve" : "ABSENT");
        if (trouve >= 0) det("          flux de 160 bits : %s (burst a l'offset %d)\n", flux, trouve);
        ok36 += d36 == 0; ok148 += trouve >= 0;
    }
    det("RACH : %d/%d codages (36 bits) = gsm0503_rach_ext_encode ; %d/%d access-bursts complets dans le script TSP de la ROM", ok36, n, ok148, n);
    return (ok36 == n && ok148 == n) ? V_PASS : V_FAIL;
}

/* ===================================================================== */
/*  shadow vectors, fixed seed (tests/COUVERTURE.md, step 1)              */
/* ===================================================================== */
/* Vector k of a run: 0 all-zero, 1 all-one, 2 checkerboard 0x55, 3 checkerboard 0xaa, then
 * random with seed k (xorshift32, independent of g_alea so that adding a test does not move
 * the vectors of the others). */
static uint32_t g_vec_base;
/* DSP_TESTER_VECTEURS=<dir>: every vector (input, ROM output, libosmocoding reference) written
 * to <dir>/<test>.txt, recorded in the repository (tests/vecteurs). */
static FILE *vec_fichier(const char *nom)
{
    const char *d = getenv("DSP_TESTER_VECTEURS");
    if (!d || !*d) return NULL;
    char p[512]; snprintf(p, sizeof p, "%s/%s.txt", d, nom);
    return fopen(p, "w");
}
static void bits_ecrire(FILE *f, const uint8_t *b, int n) { for (int i = 0; i < n; i++) fputc('0' + (b[i] & 1), f); }
static uint32_t xorshift32(uint32_t *x) { *x ^= *x << 13; *x ^= *x >> 17; *x ^= *x << 5; return *x; }
static void vecteur(uint32_t k, uint8_t *o, int n)
{
    static const uint8_t fixe[4] = { 0x00, 0xff, 0x55, 0xaa };
    if (k < 4) { memset(o, fixe[k], (size_t)n); return; }
    uint32_t x = 0x9e3779b9u ^ (k * 2654435761u);
    if (!x) x = 1;
    for (int i = 0; i < n; i++) o[i] = (uint8_t)(xorshift32(&x) >> 24);
}
static void motif_vecteur(int i, uint8_t l2[23]) { vecteur(g_vec_base + (uint32_t)i, l2, 23); }

/* RACH, every BSIC (0..63) with RA 00/ff/55/aa, then 64 seeded RA: 320 vectors. Same check as
 * t_rach, on the 36 coded bits in 0x3f8a (the ROM's coder). */
static int t_rach_vecteurs(void)
{
    banc_source = banc_cellule;
    static const uint8_t bornes[4] = { 0x00, 0xff, 0x55, 0xaa };
    int n = 0, ok = 0; char premier[200] = "";
    FILE *vf = vec_fichier("rach-v");
    if (vf) fprintf(vf, "# vecteur ra bsic rom_36bits(0x3f8a) ref_36bits(gsm0503_rach_ext_encode)\n");
    for (int v = 0; v < 64 * 4 + 64; v++) {
        uint8_t ra, bsic;
        if (v < 256) { bsic = (uint8_t)(v / 4); ra = bornes[v % 4]; }
        else { uint8_t b[2]; vecteur(1000u + (uint32_t)v, b, 2); ra = b[0]; bsic = b[1] & 63; }
        banc_courir(4);
        g_rach.ra = ra; g_rach.bsic = bsic;
        tdma_schedule_set(0, rach_sched_set, 0);
        banc_courir(6);
        ubit_t cod[36];
        gsm0503_rach_ext_encode(cod, ra, bsic, false);
        const uint16_t *m = banc_dsp->data;
        int d = 0;
        for (int k = 0; k < 36; k++) d += ((m[0x3f8a + k / 16] >> (15 - k % 16)) & 1) != cod[k];
        n++; ok += d == 0;
        if (d && !premier[0]) snprintf(premier, sizeof premier, "vecteur %d : ra=%02x bsic=%u : %d bits faux sur 36", v, ra, bsic, d);
        if (vf) {
            uint8_t rom[36];
            for (int k = 0; k < 36; k++) rom[k] = (m[0x3f8a + k / 16] >> (15 - k % 16)) & 1;
            fprintf(vf, "%d %02x %u ", v, ra, bsic); bits_ecrire(vf, rom, 36); fputc(' ', vf); bits_ecrire(vf, cod, 36); fputc('\n', vf);
        }
    }
    if (vf) fclose(vf);
    det("RACH : %d/%d vecteurs (64 BSIC x RA 00/ff/55/aa + 64 aleatoires) = gsm0503_rach_ext_encode", ok, n);
    if (premier[0]) det("\n1er ecart : %s", premier);
    return ok == n ? V_PASS : V_FAIL;
}

/* SDCCH/4 n0 uplink, 13 runs of 16 blocks = 208 vectors (motif_vecteur), the last run
 * across the end of the hyperframe. a5: Kc of run r = vecteur(5000 + r) (runs 0..3: Kc all-zero,
 * all-one, 0x55, 0xaa). */
static int ul_vecteurs(int a5, const char *quoi)
{
    int runs = 13, ok_runs = 0, blocs = 0, blocs_ok = 0;
    FILE *vf = vec_fichier(a5 ? "tx-a5-v" : "tx-sdcch-v");
    if (vf) fprintf(vf, "# serie bloc burst fn kc l2 rom_116bits(0x3f8a) ref_116bits(xcch_encode%s)\n", a5 ? " XOR osmo_a5" : "");
    for (int r = 0; r < runs; r++) {
        if (r == runs - 1) banc_set_fn(2715648u - 51u * 8u);   /* the run crosses the wrap */
        uint8_t kc[8];
        vecteur(a5 ? (uint32_t)r : 0u, kc, 8);
        if (a5 && r >= 4) vecteur(5000u + (uint32_t)r, kc, 8);
        g_vec_base = 16u * (uint32_t)r;
        g_tx_motif = motif_vecteur;
        char q[160];
        snprintf(q, sizeof q, "%s, serie %d (fn %u)", quoi, r, banc_fn());
        int v = ul_bloc(DUL_DSP_TASK, 22 + 15, 51, 16, a5, kc, q);
        g_tx_motif = NULL;
        det("\n");
        for (int b = 0; vf && b < g_tx.n_blocs && b < 16; b++) {
            ubit_t e[4 * 116];
            gsm0503_xcch_encode(e, g_tx.l2[b]);
            for (int k = 0; k < 4; k++) {
                uint32_t f = g_tx.fn_cmd[b][k];
                uint8_t att[116]; memcpy(att, e + 116 * k, 116);
                if (a5) {
                    ubit_t dl[114], ul[114]; osmo_a5(a5, kc, f, dl, ul);
                    for (int j = 0; j < 57; j++) { att[j] ^= ul[j]; att[59 + j] ^= ul[57 + j]; }
                }
                const struct banc_ul_burst *u = NULL;
                for (int i = 0; i < banc_n_ul && i < BANC_UL_MAX; i++) if (banc_ul[i].fn == f) u = &banc_ul[i];
                fprintf(vf, "%d %d %d %u ", r, b, k, f);
                for (int i = 0; i < 8; i++) fprintf(vf, "%02x", a5 ? kc[i] : 0);
                fputc(' ', vf);
                for (int i = 0; i < 23; i++) fprintf(vf, "%02x", g_tx.l2[b][i]);
                fputc(' ', vf);
                if (u) bits_ecrire(vf, u->bits, 116); else fputs("absent", vf);
                fputc(' ', vf); bits_ecrire(vf, att, 116); fputc('\n', vf);
            }
        }
        blocs += g_tx.n_blocs;
        /* ul_bloc counts the blocks; recount here for the total */
        ok_runs += v == V_PASS;
        if (v == V_PASS) blocs_ok += g_tx.n_blocs;
    }
    det("%s : %d/%d series entierement justes, %d blocs dans les series justes sur %d", quoi, ok_runs, runs, blocs_ok, blocs);
    if (a5) dsp_load_ciph_param(0, NULL);
    if (vf) fclose(vf);
    return ok_runs == runs ? V_PASS : V_FAIL;
}
static int t_tx_sdcch_vecteurs(void) { return ul_vecteurs(0, "SDCCH/4 montant, 208 vecteurs"); }
static int t_tx_a5_vecteurs(void)    { return ul_vecteurs(1, "SDCCH/4 montant A5/1, 208 vecteurs, 13 Kc"); }

/* ===================================================================== */
/*  uplink TCH/F: speech FR, FACCH/F, SACCH/TF (layer1/prim_tch.c)         */
/* ===================================================================== */
/* The firmware's schedule (mframe_sched.c mf_tch_f_even: TCH on 0..11 mod 13, TCH_A on 12 mod
 * 26) and commands (l1s_tch_cmd, l1s_tch_a_cmd), TS0, A5 off. Blocks are loaded on the command
 * whose next frame is (fn % 13) % 4 == 3 (FACCH in a_fu, speech in a_du_1 with B_PLAY_UL), SACCH
 * in a_cu at fn % 104 == 12. Reference, as osmo-bts builds it: an 8-burst buffer shifted by 4
 * bursts per block, gsm0503_tch_fr_encode(buf, data, len, net_order = 1); the 4 bursts sent
 * until the next block are buf[0..3]. Speech goes in a_du in TI order (the firmware copies what
 * gapk produced, io-tch-format ti); the reference gets it converted to TS 101 318 FR as montant.c
 * does (ti_fr_to_canon then gsm_from_canon). Every ROM burst is compared at the end of its frame
 * (banc_crochet_fin), the first block of a run is not counted (its first half carries what came
 * before the run). */
#include <osmocom/codec/codec.h>
#define TCH_ATT_MAX 512
static struct {
    int mode, facch, parole, efr, trou, l1phy;
    uint32_t n_sacch;
    uint32_t k, base, n_blocs, sacch_k;
    bool sync;
    ubit_t buf[8 * 116];
    struct { uint32_t fn; uint8_t bits[116]; uint32_t bloc; char quoi; } att[TCH_ATT_MAX];
    unsigned n_att;
    unsigned n, ok, non_emis, ok_s, n_s, non_emis_s, tsp_ok, tsp_n;
    char premier[400], premier_tsp[200];
    FILE *vf;
} g_tch;
static int bit_msb_t(const uint8_t *b, int i) { return (b[i >> 3] >> (7 - (i & 7))) & 1; }
static void ti_vers_fr(const uint8_t ti[33], uint8_t fr[33])
{
    uint8_t canon[33];
    memset(canon, 0, sizeof canon);
    for (int i = 0; i < 260; i++) {
        int si = i >= 182 ? i + 4 : i;
        if (bit_msb_t(ti, si)) canon[gsm610_bitorder[i] >> 3] |= (uint8_t)(0x80 >> (gsm610_bitorder[i] & 7));
    }
    fr[0] = (uint8_t)(0xd0 | (canon[0] >> 4));
    for (int i = 1; i < 33; i++) fr[i] = (uint8_t)((canon[i - 1] << 4) | (canon[i] >> 4));
}
/* gapk fmt_ti.c ti_efr_to_canon then fmt_rtp_efr.c (0xc + 244 bits): the TI buffer holds the
 * 244 EFR bits in gsm660_bitorder, without the repeated bits and the CRC */
static void ti_vers_efr(const uint8_t ti[33], uint8_t efr[31])
{
    uint8_t canon[31];
    memset(canon, 0, sizeof canon);
    for (int i = 0; i < 244; i++) {
        int si = i >= 182 ? i + 4 : i, di, t = gsm660_bitorder[i];
        if (t < 71) di = t;
        else if (t < 73) continue;
        else if (t < 123) di = t - 2;
        else if (t < 125) continue;
        else if (t < 178) di = t - 4;
        else if (t < 180) continue;
        else if (t < 230) di = t - 6;
        else if (t < 232) continue;
        else if (t < 252) di = t - 8;
        else continue;
        if (bit_msb_t(ti, si)) canon[di >> 3] |= (uint8_t)(0x80 >> (di & 7));
    }
    efr[0] = (uint8_t)(0xc0 | (canon[0] >> 4));
    for (int i = 1; i < 31; i++) efr[i] = (uint8_t)((canon[i - 1] << 4) | (canon[i] >> 4));
}
static void tch_attendre(uint32_t fn, const uint8_t *bits, uint32_t bloc, char quoi)
{
    unsigned i = g_tch.n_att++ % TCH_ATT_MAX;
    g_tch.att[i].fn = fn % 2715648u; memcpy(g_tch.att[i].bits, bits, 116);
    g_tch.att[i].bloc = bloc; g_tch.att[i].quoi = quoi;
}
static int tch_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    uint32_t fn = banc_suivant.fn;
    if ((fn % 13) % 4 == 3 && (g_tch.k < g_tch.n_blocs || g_tch.sacch_k < g_tch.n_sacch)) {
        uint8_t data[33]; int len;
        uint8_t v[33]; vecteur(g_tch.base + g_tch.k, v, 33);
        if (g_tch.facch) {
            uint16_t *info = dsp_api.ndb->a_fu;
            info[0] = (1 << B_BLUD); info[1] = 0; info[2] = 0;
            dsp_memcpy_to_api(&info[3], v, 23, 0);
            memcpy(data, v, 23); len = 23;
        } else if (g_tch.l1phy) {
            /* tx-l1phy: io-handler l1phy, the mobile sends no frame; the ROM codes the microphone */
            dsp_api.ndb->d_tch_mode &= ~B_PLAY_UL;
            g_tch.k++;
            goto suite;
        } else if (g_tch.trou && g_tch.k % 3 == 1) {
            /* tx-tch-trou: the mobile has no frame for this block. l1s (prim_tch.c) then clears
             * B_PLAY_UL and leaves a_du_1 without B_BLUD; the block on air must still be a speech
             * codeword: the 06.10 silence frame (06.11 table 1, xmaxc = 0), in TI order */
            static const uint8_t sil[34] = { 0x83,0x80,0x05,0xe1,0xe0,0x08,0x10,0x00,0xe2,0x00,0xb0,0xc5,
                0x86,0x2c,0x31,0x61,0x9e,0x14,0xf3,0xa7,0x9d,0x3c,0xe8,0x1e,0x69,0xb4,0x29,0xe7,0x4f,0x3a,0x79,0xd3,0xce,0x00 };
            memcpy(v, sil, 33);
            dsp_api.ndb->d_tch_mode &= ~B_PLAY_UL;
            ti_vers_fr(v, data); len = 33;
        } else {
            v[22] &= (uint8_t)~0x03; v[23] &= (uint8_t)~0xc0;   /* TI bits 182..185: the gap, not speech */
            if (g_tch.efr) { v[31] = 0; v[32] = 0; }   /* EFR: 244 bits + the gap = 248 bits, 31 bytes */
            volatile uint16_t *tb = dsp_api.ndb->a_du_1;
            dsp_memcpy_to_api(&tb[3], v, 33, 1);
            tb[0] = (1 << B_BLUD); tb[1] = 0; tb[2] = 0;
            dsp_api.ndb->d_tch_mode |= B_PLAY_UL;
            if (g_tch.efr) { ti_vers_efr(v, data); len = 31; }
            else { ti_vers_fr(v, data); len = 33; }
        }
        memmove(g_tch.buf, g_tch.buf + 464, 464);
        memset(g_tch.buf + 464, 0, 464);
        gsm0503_tch_fr_encode(g_tch.buf, data, len, 1);
        /* the 4 next TCH frames (12 mod 13 is the SACCH/idle frame) */
        uint32_t f = fn + 1;
        for (int b = 0; b < 4; f++) {
            if (f % 13 == 12) continue;
            tch_attendre(f, g_tch.buf + 116 * b, g_tch.k, g_tch.facch ? 'F' : 'P');
            b++;
        }
        if (g_tch.vf && !g_tch.n_sacch) {
            fprintf(g_tch.vf, "%s %u %u ", g_tch.facch ? "facch" : "parole", g_tch.k, fn);
            for (int i = 0; i < (g_tch.facch ? 23 : 33); i++) fprintf(g_tch.vf, "%02x", v[i]);
            fputc('\n', g_tch.vf);
        }
        g_tch.k++;
    }
suite:
    dsp_load_tch_param(&banc_suivant, (uint8_t)g_tch.mode, TCH_F, 0, 0, g_tch.sync, 0);
    g_tch.sync = false;
    dsp_load_rx_task(TCHT_DSP_TASK, 0, banc_bsic & 7);
    dsp_load_tx_task(TCHT_DSP_TASK, 0, banc_bsic & 7);
    return 0;
}
static void sacch_entree(FILE *f, uint32_t k, const uint8_t l2[23]);
static uint8_t g_sacch_l2[23];
static int tch_a_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    uint32_t fn = banc_suivant.fn;
    if (fn % 104 == 12) {
        vecteur(9000u + g_tch.sacch_k, g_sacch_l2, 23);
        sacch_entree(g_tch.vf, g_tch.sacch_k, g_sacch_l2);
        uint16_t *info = dsp_api.ndb->a_cu;
        info[0] = (1 << B_BLUD); info[1] = 0; info[2] = 0;
        dsp_memcpy_to_api(&info[3], g_sacch_l2, 23, 0);
        ubit_t e[4 * 116];
        gsm0503_xcch_encode(e, g_sacch_l2);
        for (int b = 0; b < 4; b++) tch_attendre(fn + 26u * (uint32_t)b, e + 116 * b, g_tch.sacch_k, 'S');
        g_tch.sacch_k++;
    }
    dsp_load_tch_param(&banc_suivant, (uint8_t)g_tch.mode, TCH_F, 0, 0, 0, 0);
    dsp_load_rx_task(TCHA_DSP_TASK, 0, banc_bsic & 7);
    dsp_load_tx_task(TCHA_DSP_TASK, 0, banc_bsic & 7);
    return 0;
}
static int tch_resp(uint8_t p1, uint8_t p2, uint16_t p3) { (void)p1; (void)p2; (void)p3; dsp_api.r_page_used = 1; return 0; }
static const struct tdma_sched_item tch_set[] = {
    SCHED_ITEM_DT(tch_cmd, 0, 0, 0), SCHED_END_FRAME(), SCHED_END_FRAME(),
    SCHED_ITEM(tch_resp, 0, 0, -4), SCHED_END_FRAME(), SCHED_END_SET()
};
static const struct tdma_sched_item tch_a_set[] = {
    SCHED_ITEM_DT(tch_a_cmd, 0, 0, 0), SCHED_END_FRAME(), SCHED_END_FRAME(),
    SCHED_ITEM(tch_resp, 0, 0, -4), SCHED_END_FRAME(), SCHED_END_SET()
};
static uint32_t g_tch_dernier_ul;
static void l1phy_ul_fin(uint32_t fn, const struct banc_ul_burst *u);
static void tch_fin(uint32_t fn)
{
    const struct banc_ul_burst *u = NULL;
    if (banc_n_ul && (uint32_t)banc_n_ul != g_tch_dernier_ul) {
        const struct banc_ul_burst *d = &banc_ul[(banc_n_ul - 1) % BANC_UL_MAX];
        if (d->fn == fn) u = d;
    }
    g_tch_dernier_ul = (uint32_t)banc_n_ul;
    if (g_tch.l1phy) l1phy_ul_fin(fn, u);
    for (unsigned i = 0; i < TCH_ATT_MAX && i < g_tch.n_att; i++) {
        if (g_tch.att[i].fn != fn % 2715648u) continue;
        char q = g_tch.att[i].quoi;
        if (q != 'S' && g_tch.att[i].bloc == 0) continue;     /* first block: not counted */
        unsigned d = u ? popdiff(u->bits, g_tch.att[i].bits, 116) : 116;
        /* the final normal burst of the TSP script (what the bridge sends to air, PONT_UL_RAW=1) */
        {
            char nb[149], flux[161]; int p = 0, vu = 0;
            memcpy(nb, "000", 3); p = 3;
            for (int j = 0; j < 58; j++) nb[p++] = '0' + g_tch.att[i].bits[j];
            for (int j = 0; j < 26; j++) nb[p++] = '0' + banc_tsc[banc_bsic & 7][j];
            for (int j = 58; j < 116; j++) nb[p++] = '0' + g_tch.att[i].bits[j];
            memcpy(nb + p, "000", 3); p += 3; nb[p] = 0;
            for (int k = banc_n_tsp - 1; k >= 0 && k >= banc_n_tsp - 3 && !vu; k--) {
                const struct banc_tsp_burst *t = &banc_tsp[k % BANC_UL_MAX];
                if (t->fn != fn) continue;
                for (int w = 0; w < 16; w++) for (int b2 = 0; b2 < 10; b2++) flux[10 * w + b2] = '0' + ((t->mots[w] >> (15 - b2)) & 1);
                flux[160] = 0;
                vu = strstr(flux, nb) != NULL;
            }
            g_tch.tsp_n++; g_tch.tsp_ok += vu;
            if (!vu && !g_tch.premier_tsp[0])
                snprintf(g_tch.premier_tsp, sizeof g_tch.premier_tsp, "%s bloc %u, fn %u : burst normal absent du script TSP",
                         q == 'S' ? "SACCH" : q == 'F' ? "FACCH" : "parole", g_tch.att[i].bloc, fn);
        }
        if (q == 'S') { g_tch.n_s++; g_tch.ok_s += u && !d; g_tch.non_emis_s += !u; }
        else { g_tch.n++; g_tch.ok += u && !d; g_tch.non_emis += !u; }
        if (g_tch.vf && (!g_tch.n_sacch || q == 'S')) {   /* SACCH test: its bursts only */
            fprintf(g_tch.vf, "burst %c %u %u ", q, g_tch.att[i].bloc, fn);
            if (u) bits_ecrire(g_tch.vf, u->bits, 116); else fputs("absent", g_tch.vf);
            fputc(' ', g_tch.vf); bits_ecrire(g_tch.vf, g_tch.att[i].bits, 116); fputc('\n', g_tch.vf);
        }
        if ((!u || d) && !g_tch.premier[0]) {
            unsigned dh = u ? (u->bits[57] != g_tch.att[i].bits[57]) + (u->bits[58] != g_tch.att[i].bits[58]) : 0;
            snprintf(g_tch.premier, sizeof g_tch.premier, "%s bloc %u, fn %u (fn%%13=%u) : %s",
                     q == 'S' ? "SACCH" : q == 'F' ? "FACCH" : "parole", g_tch.att[i].bloc, fn, fn % 13,
                     u ? "" : "aucun burst emis");
            if (u) { size_t l = strlen(g_tch.premier); snprintf(g_tch.premier + l, sizeof g_tch.premier - l, "%u bits faux sur 116 (dont %u bits de vol)", d, dh); }
        }
        g_tch.att[i].fn = 0xffffffffu;
    }
}
static void sacch_entree(FILE *f, uint32_t k, const uint8_t l2[23])
{
    if (!f) return;
    fprintf(f, "sacch %u ", k);
    for (int i = 0; i < 23; i++) fprintf(f, "%02x", l2[i]);
    fputc('\n', f);
}
static int tch_vecteurs(int mode, int facch, uint32_t n_blocs, uint32_t n_sacch, const char *nom, const char *quoi)
{
    int trou = g_tch.trou, l1phy = g_tch.l1phy;
    memset(&g_tch, 0, sizeof g_tch);
    g_tch.trou = trou; g_tch.l1phy = l1phy;
    /* l1s (prim_tch.c:101-111) lifts the vocoder mutes in l1phy mode (audio_mode microphone +
     * loudspeaker) and sets them when the mobile carries the frames (gapk: TRAFFIC_REQ/IND) */
    if (l1phy) dsp_api.ndb->d_tch_mode &= ~(B_MUTE_VOCODEC_UL | B_MUTE_VOCODEC_DL);
    else dsp_api.ndb->d_tch_mode |= B_MUTE_VOCODEC_UL | B_MUTE_VOCODEC_DL;
    g_tch.mode = mode; g_tch.facch = facch; g_tch.parole = !facch; g_tch.n_blocs = n_blocs;
    g_tch.efr = mode == TCH_EFR_MODE; g_tch.n_sacch = n_sacch;
    g_tch.base = facch ? 3000u : 0u; g_tch.sync = true;
    g_tch.vf = vec_fichier(nom);
    if (g_tch.vf) fprintf(g_tch.vf, "# entrees : <facch|parole> bloc fn_commande donnees (parole : ordre TI) ; sacch : vecteur(9000+k)\n"
                                    "# burst <F|P|S> bloc fn rom_116bits ref_116bits (tch_fr_encode net_order=1 | xcch_encode)\n");
    banc_source = banc_cellule;
    banc_sur_tch = true;
    for (int i = 0; i < 12; i++) banc_mframe_ajouter(tch_set, 13, (uint16_t)i, 0);
    banc_mframe_ajouter(tch_a_set, 26, 12, 0);
    banc_crochet_fin = tch_fin;
    g_tch_dernier_ul = (uint32_t)banc_n_ul;
    uint32_t lim = banc_fn() + n_blocs * 5u + n_sacch * 105u + 120u;
    while (banc_fn() < lim && (g_tch.k < n_blocs || g_tch.sacch_k < n_sacch)) banc_trame();
    banc_courir(110);
    banc_mframe_vider();
    banc_crochet_fin = NULL;
    banc_sur_tch = false;
    dsp_api.ndb->d_tch_mode &= ~(B_PLAY_UL | B_MUTE_VOCODEC_UL | B_MUTE_VOCODEC_DL);
    banc_courir(8);
    if (g_tch.vf) fclose(g_tch.vf);
    if (g_tch.l1phy) return V_PASS;     /* judged by t_tx_l1phy */
    det("%s : %u blocs charges ; bursts %s identiques : %u/%u (%u non emis) ; SACCH/TF : %u/%u bursts identiques a gsm0503_xcch_encode (%u non emis)",
        quoi, g_tch.k, facch ? "FACCH" : "parole", g_tch.ok, g_tch.n, g_tch.non_emis, g_tch.ok_s, g_tch.n_s, g_tch.non_emis_s);
    det(" ; burst final dans le script TSP : %u/%u", g_tch.tsp_ok, g_tch.tsp_n);
    if (g_tch.premier[0]) det("\n1er ecart : %s", g_tch.premier);
    if (g_tch.premier_tsp[0]) det("\n1er ecart TSP : %s", g_tch.premier_tsp);
    return (g_tch.n && g_tch.ok == g_tch.n && g_tch.n_s && g_tch.ok_s == g_tch.n_s && g_tch.tsp_ok == g_tch.tsp_n) ? V_PASS : V_FAIL;
}
/* ===================================================================== */
/*  downlink TCH/F in signalling: FACCH/F and SACCH/TF (layer1/prim_tch.c)  */
/* ===================================================================== */
/* The cell sends TCH/F on TS0: on fn % 13 = 0..11 the FACCH/F blocks q = (fn / 13) * 3 + (fn % 13) / 4
 * (L2 = vecteur(30000 + q)), coded by gsm0503_tch_fr_encode (FACCH, h = 1): burst b of quad q
 * carries the even bits of block q (its burst b) and the odd bits of block q - 1 (its burst
 * b + 4), as a BTS sends them; on fn % 104 = 12 + 26 b burst b of SACCH block fn / 104
 * (vecteur(31000 + fn / 104), gsm0503_xcch_encode); fn % 26 = 25 is idle (dummy). The firmware
 * reads a_fd after the burst whose (fn % 13) % 4 == 3 -- block q - 1, which ends in quad q -- and
 * a_cd after SACCH burst 3 (l1s_tch_resp, l1s_tch_a_resp). The first command sets b_sync_tch_dl/ul
 * (l1s.tch_sync): without it the TI ROM never fills a_fd. The first two FACCH blocks and the first SACCH block of the run are not
 * counted (they began before the run). */
static struct { uint32_t q0, s0; bool parti; int parole, a5, l1phy; uint8_t kc[8]; unsigned n, ok, fire, faux, n_s, ok_s, fire_s, faux_s, n_p, ok_p, ko_p;
                char premier[400]; FILE *vf; } g_rxt;
static void ti_vers_fr(const uint8_t ti[33], uint8_t fr[33]);
/* rx-tch-fr: block q is a FACCH/F if q % 5 == 0, else FR speech, canonical TS 101 318 (0xd + 260
 * bits of vecteur(32000 + q)) */
static bool rxt_facch(uint32_t q) { return !g_rxt.parole || (!g_rxt.l1phy && q % 5 == 0); }
static int rxt_bloc(uint32_t q, uint8_t *d)
{
    if (rxt_facch(q)) { vecteur(30000u + q, d, 23); return 23; }
    uint8_t v[33]; vecteur(32000u + q, v, 33);
    memcpy(d, v, 33); d[0] = (uint8_t)(0xd0 | (v[0] & 0x0f));
    return 33;
}
/* rx-a5: the 114 data bits of every TCH/SACCH burst XORed with the downlink A5/1 stream of its
 * frame (osmo_a5), the stealing flags in clear (05.03 5.1) */
static void rxt_chiffrer(uint32_t fn, ubit_t e[116])
{
    if (!g_rxt.a5) return;
    ubit_t dl[114];
    osmo_a5(1, g_rxt.kc, fn, dl, NULL);
    for (int j = 0; j < 57; j++) { e[j] ^= dl[j]; e[59 + j] ^= dl[57 + j]; }
}
static char tch_cellule(uint32_t fn, uint8_t bits[148], int *amp)
{
    (void)amp;
    uint32_t t = fn % 13, r = fn % 104;
    if (t < 12) {
        uint32_t q = (fn / 13) * 3 + t / 4, b = t % 4;
        static ubit_t a[8 * 116], o[8 * 116];
        memset(a, 0, sizeof a); memset(o, 0, sizeof o);
        uint8_t d[33]; int n;
        n = rxt_bloc(q, d); gsm0503_tch_fr_encode(a, d, n, 1);
        n = rxt_bloc(q - 1, d); gsm0503_tch_fr_encode(o, d, n, 1);
        ubit_t e[116];
        for (int i = 0; i < 116; i++) e[i] = a[116 * b + i] | o[116 * (b + 4) + i];
        rxt_chiffrer(fn, e);
        banc_burst_nb(e, banc_bsic & 7, bits);
        return 'N';
    }
    if (r % 26 == 12) {
        uint8_t l2[23]; static ubit_t e[4 * 116];
        vecteur(31000u + fn / 104, l2, 23); gsm0503_xcch_encode(e, l2);
        ubit_t eb[116]; memcpy(eb, e + 116 * ((r - 12) / 26), 116);
        rxt_chiffrer(fn, eb);
        banc_burst_nb(eb, banc_bsic & 7, bits);
        return 'N';
    }
    memcpy(bits, banc_factice, 148);
    return 'D';
}
static void rxt_verifier(const uint16_t *buf, uint32_t att_k, bool sacch, uint32_t fn)
{
    uint8_t l2[23], att[23];
    vecteur(att_k, att, 23);
    uint16_t fire = (buf[0] & ((1 << B_FIRE1) | (1 << B_FIRE0))) >> B_FIRE0;
    dsp_memcpy_from_api(l2, &buf[3], 23, 0);
    bool blud = buf[0] & (1 << B_BLUD), egal = !memcmp(l2, att, 23);
    if (g_rxt.vf) {
        fprintf(g_rxt.vf, "%s %u %u %04x ", sacch ? "sacch" : "facch", att_k, fn, buf[0]);
        for (int i = 0; i < 23; i++) fprintf(g_rxt.vf, "%02x", l2[i]);
        fputc(' ', g_rxt.vf);
        for (int i = 0; i < 23; i++) fprintf(g_rxt.vf, "%02x", att[i]);
        fputc('\n', g_rxt.vf);
    }
    if (sacch) { g_rxt.n_s++; g_rxt.ok_s += blud && !fire && egal; g_rxt.fire_s += !blud || fire; g_rxt.faux_s += blud && !fire && !egal; }
    else { g_rxt.n++; g_rxt.ok += blud && !fire && egal; g_rxt.fire += !blud || fire; g_rxt.faux += blud && !fire && !egal; }
    if ((!blud || fire || !egal) && !g_rxt.premier[0]) {
        char h1[80], h2[80]; hex23(h1, l2, 8); hex23(h2, att, 8);
        int dk = 99;
        for (int d = -4; d <= 4 && dk == 99; d++) { uint8_t a2[23]; vecteur(att_k + (uint32_t)d, a2, 23); if (!memcmp(a2, l2, 23)) dk = d; }
        snprintf(g_rxt.premier, sizeof g_rxt.premier, "%s, burst final fn %u : %s0=%04x FIRE=%u L2 %s.. attendu %s..%s",
                 sacch ? "SACCH" : "FACCH", fn, sacch ? "a_cd" : "a_fd", buf[0], fire, h1, h2,
                 dk != 99 ? " (bloc decale)" : "");
        if (dk != 99) { size_t l = strlen(g_rxt.premier); snprintf(g_rxt.premier + l, sizeof g_rxt.premier - l, " de %+d", dk); }
    }
}
static int rxt_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    bool sync = !g_rxt.parti;     /* l1s.tch_sync: first TCH command after the assignment */
    if (!g_rxt.parti) { g_rxt.parti = true; g_rxt.q0 = (banc_suivant.fn / 13) * 3 + (banc_suivant.fn % 13) / 4 + 2; g_rxt.s0 = banc_suivant.fn / 104 + 1; }
    dsp_load_tch_param(&banc_suivant, g_rxt.parole ? TCH_FS_MODE : SIG_ONLY_MODE, TCH_F, 0, 0, sync, 0);
    dsp_load_rx_task(TCHT_DSP_TASK, 0, banc_bsic & 7);
    dsp_load_tx_task(TCHD_DSP_TASK, 0, banc_bsic & 7);
    return 0;
}
static int rxt_resp(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    uint32_t fn = banc_courant.fn - 1, q = (fn / 13) * 3 + (fn % 13) / 4;
    vlog("rxt fn=%u fn%%13=%u a_fd0=%04x a_fd3=%04x\n", fn, fn % 13, dsp_api.ndb->a_fd[0], dsp_api.ndb->a_fd[3]);
    if ((fn % 13) % 4 == 3 && q >= g_rxt.q0) {
        if (rxt_facch(q - 1)) rxt_verifier(dsp_api.ndb->a_fd, 30000u + q - 1, false, fn);   /* block q - 1 ends in quad q */
        else {
            /* speech: a_dd_0 in TI order (dsp_memcpy_from_api be=1, as l1s_tch_resp), back to canonical */
            volatile uint16_t *tb = dsp_api.ndb->a_dd_0;
            uint8_t ti[34], fr[33], att[33];
            for (int i = 0; i < 17; i++) { ti[2 * i] = (uint8_t)(tb[3 + i] >> 8); ti[2 * i + 1] = (uint8_t)tb[3 + i]; }
            ti_vers_fr(ti, fr);
            rxt_bloc(q - 1, att);
            bool blud = tb[0] & (1 << B_BLUD), fire = tb[0] & ((1 << B_FIRE1) | (1 << B_FIRE0)), egal = !memcmp(fr, att, 33);
            g_rxt.n_p++;
            if (blud && !fire && egal) g_rxt.ok_p++;
            else {
                g_rxt.ko_p++;
                if (!g_rxt.premier[0]) {
                    char h1[80], h2[80]; hex23(h1, fr, 8); hex23(h2, att, 8);
                    snprintf(g_rxt.premier, sizeof g_rxt.premier, "parole bloc %u, burst final fn %u : a_dd_0[0]=%04x trame %s.. attendue %s..",
                             q - 1, fn, tb[0], h1, h2);
                }
            }
            if (g_rxt.vf) {
                fprintf(g_rxt.vf, "parole %u %u %04x ", q - 1, fn, tb[0]);
                for (int i = 0; i < 33; i++) fprintf(g_rxt.vf, "%02x", fr[i]);
                fputc(' ', g_rxt.vf);
                for (int i = 0; i < 33; i++) fprintf(g_rxt.vf, "%02x", att[i]);
                fputc('\n', g_rxt.vf);
            }
        }
        dsp_api.ndb->a_fd[0] = (1 << B_FIRE1); dsp_api.ndb->a_fd[2] = 0xffff;
        dsp_api.ndb->a_dd_0[0] = 0; dsp_api.ndb->a_dd_0[2] = 0xffff;
    }
    dsp_api.r_page_used = 1;
    return 0;
}
static int rxt_a_cmd(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    dsp_load_tch_param(&banc_suivant, SIG_ONLY_MODE, TCH_F, 0, 0, 0, 0);
    dsp_load_rx_task(TCHA_DSP_TASK, 0, banc_bsic & 7);
    return 0;
}
static int rxt_a_resp(uint8_t p1, uint8_t p2, uint16_t p3)
{
    (void)p1; (void)p2; (void)p3;
    uint32_t fn = banc_courant.fn - 1;
    if (fn % 104 == 90 && g_rxt.parti && fn / 104 >= g_rxt.s0) {
        rxt_verifier(dsp_api.ndb->a_cd, 31000u + fn / 104, true, fn);
        dsp_api.ndb->a_cd[0] = (1 << B_FIRE1); dsp_api.ndb->a_cd[2] = 0xffff;
    }
    dsp_api.r_page_used = 1;
    return 0;
}
static const struct tdma_sched_item rxt_set[] = {
    SCHED_ITEM_DT(rxt_cmd, 0, 0, 0), SCHED_END_FRAME(), SCHED_END_FRAME(),
    SCHED_ITEM(rxt_resp, 0, 0, -4), SCHED_END_FRAME(), SCHED_END_SET()
};
static const struct tdma_sched_item rxt_a_set[] = {
    SCHED_ITEM_DT(rxt_a_cmd, 0, 0, 0), SCHED_END_FRAME(), SCHED_END_FRAME(),
    SCHED_ITEM(rxt_a_resp, 0, 0, -4), SCHED_END_FRAME(), SCHED_END_SET()
};
static void vsp_trame(uint32_t fn);
static int rx_tch(int parole, int a5)
{
    int l1phy = g_rxt.l1phy;
    memset(&g_rxt, 0, sizeof g_rxt);
    g_rxt.parole = parole; g_rxt.a5 = a5; g_rxt.l1phy = l1phy;
    if (l1phy) dsp_api.ndb->d_tch_mode &= ~(B_MUTE_VOCODEC_UL | B_MUTE_VOCODEC_DL);   /* as tch_vecteurs */
    else dsp_api.ndb->d_tch_mode |= B_MUTE_VOCODEC_UL | B_MUTE_VOCODEC_DL;
    if (l1phy) banc_crochet_fin = vsp_trame;
    if (a5) { static const uint8_t kc[8] = { 0x1f, 0x2e, 0x3d, 0x4c, 0x5b, 0x6a, 0x79, 0x88 }; memcpy(g_rxt.kc, kc, 8); dsp_load_ciph_param(1, g_rxt.kc); }
    g_rxt.vf = vec_fichier(l1phy ? "rx-l1phy-trames" : a5 ? "rx-a5" : parole ? "rx-tch-fr" : "rx-facch");
    if (g_rxt.vf) fprintf(g_rxt.vf, "# <facch|sacch> vecteur(k) fn_burst_final mot0 l2_rom(a_fd|a_cd) l2_attendu\n");
    banc_source = tch_cellule;
    banc_sur_tch = true;
    for (int i = 0; i < 12; i++) banc_mframe_ajouter(rxt_set, 13, (uint16_t)i, 0);
    banc_mframe_ajouter(rxt_a_set, 26, 12, 0);
    uint32_t lim = banc_fn() + 1200u;
    unsigned n_facch = parole ? 42 : 208;
    if (l1phy) { n_facch = 0; lim = banc_fn() + 1000u; }
    while (banc_fn() < lim && (g_rxt.n < n_facch || g_rxt.n_s < 8 || (l1phy && g_rxt.n_p < 200))) banc_trame();
    banc_crochet_fin = NULL;
    dsp_api.ndb->d_tch_mode &= ~(B_MUTE_VOCODEC_UL | B_MUTE_VOCODEC_DL);
    banc_mframe_vider();
    banc_sur_tch = false;
    banc_source = banc_cellule;
    if (a5) dsp_load_ciph_param(0, NULL);
    banc_courir(8);
    if (g_rxt.vf) fclose(g_rxt.vf);
    if (a5) det("A5/1 descendant (Kc 1f2e3d4c5b6a7988) : ");
    if (parole) det("TCH/F parole FR descendante : parole %u/%u trames justes dans a_dd_0 (%u fausses ou sans B_BLUD) ; ", g_rxt.ok_p, g_rxt.n_p, g_rxt.ko_p);
    det("%sFACCH/F %u/%u blocs justes dans a_fd (%u FIRE KO ou sans B_BLUD, %u contenu faux) ; "
        "SACCH/TF %u/%u blocs justes dans a_cd (%u FIRE KO ou sans B_BLUD, %u contenu faux)",
        parole ? "" : "TCH/F signalisation descendante : ",
        g_rxt.ok, g_rxt.n, g_rxt.fire, g_rxt.faux, g_rxt.ok_s, g_rxt.n_s, g_rxt.fire_s, g_rxt.faux_s);
    if (g_rxt.premier[0]) det("\n1er echec : %s", g_rxt.premier);
    return (g_rxt.n >= n_facch && g_rxt.ok == g_rxt.n && g_rxt.n_s >= 8 && g_rxt.ok_s == g_rxt.n_s &&
            (!parole || (g_rxt.n_p >= 160 && g_rxt.ok_p == g_rxt.n_p))) ? V_PASS : V_FAIL;
}

/* ===================================================================== */
/*  l1phy speech path: the ROM's own FR codec on the voice port (VSP)      */
/* ===================================================================== */
/* vsp_trame: what calypso_vsp_trame (qosmo calypso_vsp.c) does after each frame: 960 samples
 * per 26 frames; for each one, if the ROM armed the port (IMR bit 4, SPC & C0h), DRR = the
 * microphone sample, IT 20, at most 400 instructions, DXR read back. The microphone is a
 * synthetic voice (fixed, a function of the sample index); every sample given and every DXR
 * read is kept. */
/* the free ROM's symbols (rom.sym, written by rom-libre/construire.sh next to the images): the
 * l1phy tests read its rings and its decoded parameters there. A ROM without rom.sym (the TI ROM)
 * does not expose them: those tests fail on it. */
static uint32_t sym_rom(const char *nom)
{
    char c[1024], l[256];
    snprintf(c, sizeof c, "%s/rom.sym", banc_cfg.rom_dir);
    FILE *f = fopen(c, "r");
    if (!f) return 0xffffffffu;
    uint32_t r = 0xffffffffu;
    while (fgets(l, sizeof l, f)) {
        unsigned a; char t, n[64];
        if (sscanf(l, "%x %c %63s", &a, &t, n) == 3 && !strcmp(n, nom)) { r = a; break; }
    }
    fclose(f);
    return r;
}
static struct { uint32_t ulw, ulr, dlw, bfi, par; bool ok; } g_vs;
static bool vs_charger(void)
{
    g_vs.ulw = sym_rom("V_ULW"); g_vs.ulr = sym_rom("V_ULR"); g_vs.dlw = sym_rom("V_DLW");
    g_vs.bfi = sym_rom("V_BFI"); g_vs.par = sym_rom("D_PAR");
    g_vs.ok = g_vs.ulw < 0x10000 && g_vs.ulr < 0x10000 && g_vs.dlw < 0x10000 && g_vs.bfi < 0x10000 && g_vs.par < 0x10000;
    if (!g_vs.ok) det("%s/rom.sym : V_ULW, V_ULR, V_DLW, V_BFI, D_PAR introuvables (la ROM n'expose pas le chemin l1phy de vocodeur.s) ; ", banc_cfg.rom_dir);
    return g_vs.ok;
}
#define VSP_HIST (1 << 18)
static struct { uint32_t reste; uint32_t w; unsigned desarme; int16_t mic[VSP_HIST]; int16_t dxr[VSP_HIST]; uint32_t n_dxr; void (*crochet)(void); } g_vsp;
static int16_t vsp_micro(uint32_t i)
{
    double t = i / 8000.0, f0 = 120 + 50 * sin(2 * M_PI * 0.9 * t), v = 0;
    static double ph; static uint32_t dernier = 0xffffffffu;
    if (i != dernier + 1) ph = 0;
    dernier = i;
    ph += 2 * M_PI * f0 / 8000.0;
    for (int h = 1; h <= 10; h++) v += sin(h * ph) / h;
    uint32_t x = i * 2654435761u; x ^= x >> 13; x *= 0x5bd1e995u; x ^= x >> 15;
    v = v * (0.55 + 0.45 * sin(2 * M_PI * 1.7 * t)) * 11000 + (int)(x % 1601) - 800;
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}
static void vsp_trame(uint32_t fn)
{
    (void)fn;
    C54xState *d = banc_dsp;
    if (g_vsp.crochet) g_vsp.crochet();
    g_vsp.reste += 960;
    unsigned n = g_vsp.reste / 26;
    g_vsp.reste %= 26;
    for (unsigned i = 0; i < n; i++) {
        if (!((d->imr & (1u << 4)) && (d->data[0x22] & 0xC0) == 0xC0)) { g_vsp.desarme++; continue; }
        int16_t e = vsp_micro(g_vsp.w);
        g_vsp.mic[g_vsp.w % VSP_HIST] = e;
        g_vsp.w++;
        d->data[0x20] = (uint16_t)e;
        c54x_interrupt_ex(d, 20, 4);
        if (d->idle && (d->ifr & d->imr) && !(d->st1 & 0x800)) d->idle = false;
        if (!d->idle) c54x_run(d, 400);
        if (g_vsp.n_dxr < VSP_HIST) g_vsp.dxr[g_vsp.n_dxr++] = (int16_t)d->data[0x21];
    }
}

/* tx-l1phy: TCH/F speech, the mobile in l1phy mode (no frame from the ARM, vocoder mutes
 * lifted). After each frame the ROM's microphone read point (V_ULR, vocodeur.s) tells which
 * 160 samples it has just coded, for the block that starts in this frame; the reference is
 * libgsm gsm_encode over the same slices, in the same order (one encoder state). The bursts
 * the ROM sent are decoded (gsm0503_tch_fr_decode, 8 bursts) and must give that frame. */
#define L1P_N 512
static struct {
    uint16_t ulr; bool vu;
    struct { bool ev; int64_t debut; uint8_t bits[4][116]; uint8_t a[4]; } g[L1P_N];
    uint32_t g0; bool g0_ok; unsigned ecart_w;
} g_l1p;
static void l1phy_ul_fin(uint32_t fn, const struct banc_ul_burst *u)
{
    uint32_t t = fn % 13;
    if (t < 12) {
        uint32_t G = (fn / 13) * 3 + t / 4;
        if (!g_l1p.g0_ok) { g_l1p.g0 = G; g_l1p.g0_ok = true; }
        uint32_t i = G - g_l1p.g0;
        if (i < L1P_N) {
            uint16_t ulr = banc_dsp->data[g_vs.ulr], ulw = banc_dsp->data[g_vs.ulw];
            if (g_l1p.vu && ulr != g_l1p.ulr) {
                if (ulw != (uint16_t)g_vsp.w) g_l1p.ecart_w++;
                g_l1p.g[i].ev = true;
                g_l1p.g[i].debut = (int64_t)g_vsp.w - (uint16_t)(ulw - ulr) - 160;
            }
            g_l1p.ulr = ulr; g_l1p.vu = true;
            if (u) { memcpy(g_l1p.g[i].bits[t % 4], u->bits, 116); g_l1p.g[i].a[t % 4] = 1; }
        }
    }
    vsp_trame(fn);
}
static int t_tx_l1phy(void)
{
    if (!vs_charger()) return V_FAIL;
    memset(&g_vsp, 0, sizeof g_vsp);
    memset(&g_l1p, 0, sizeof g_l1p);
    g_tch.l1phy = 1;
    tch_vecteurs(TCH_FS_MODE, 0, 209, 0, "tx-l1phy", "TCH/F parole FR, mode l1phy");
    g_tch.l1phy = 0;
    FILE *vf = vec_fichier("tx-l1phy");
    if (vf) fprintf(vf, "# groupe debut_micro trame_rom(gsm0503_tch_fr_decode) trame_libgsm verdict ; micro : vsp_micro(i)\n");
    gsm ref = gsm_create();
    unsigned n = 0, ok = 0, suite = 0, ruptures = 0; int64_t prec = -1;
    char premier[300] = "";
    for (uint32_t i = 0; i + 1 < L1P_N; i++) {
        if (!g_l1p.g[i].ev) continue;
        gsm_signal s[160]; gsm_frame att;
        for (int k = 0; k < 160; k++) {
            int64_t j = g_l1p.g[i].debut + k;
            s[k] = j < 0 || j >= (int64_t)g_vsp.w ? 0 : g_vsp.mic[j % VSP_HIST];
        }
        gsm_encode(ref, s, att);
        if (prec >= 0) { if (g_l1p.g[i].debut == prec + 160) suite++; else ruptures++; }
        prec = g_l1p.g[i].debut;
        bool complet = true;
        for (int b = 0; b < 4; b++) complet &= g_l1p.g[i].a[b] && g_l1p.g[i + 1].a[b];
        if (!complet || g_l1p.g[i].debut < 0) continue;      /* before the microphone: not judged */
        sbit_t sb[8 * 116];
        for (int b = 0; b < 8; b++)
            for (int k = 0; k < 116; k++) sb[116 * b + k] = g_l1p.g[i + b / 4].bits[b % 4][k] ? -127 : 127;
        uint8_t fr[33]; int ne, nb;
        int l = gsm0503_tch_fr_decode(fr, sb, 1, 0, &ne, &nb);
        bool egal = l == 33 && !memcmp(fr, att, 33);
        n++; ok += egal;
        if (!egal && !premier[0]) {
            char h1[80], h2[80]; hex23(h1, fr, 8); hex23(h2, att, 8);
            snprintf(premier, sizeof premier, "groupe %u (micro %lld..) : decode %d octets, %s.. attendu %s..",
                     i, (long long)g_l1p.g[i].debut, l, h1, h2);
        }
        if (vf) {
            fprintf(vf, "%u %lld ", i, (long long)g_l1p.g[i].debut);
            for (int k = 0; k < 33; k++) fprintf(vf, "%02x", fr[k]);
            fputc(' ', vf);
            for (int k = 0; k < 33; k++) fprintf(vf, "%02x", att[k]);
            fprintf(vf, " %s\n", egal ? "ok" : "ECART");
        }
    }
    gsm_destroy(ref);
    if (vf) fclose(vf);
    det("parole FR montante codee par la ROM (micro sur le port voix, %u echantillons) : %u/%u trames sur l'air == gsm_encode (libgsm) ; "
        "lecture du micro : %u blocs a la suite, %u ruptures ; compteur IT 20 de la ROM faux : %u",
        g_vsp.w, ok, n, suite, ruptures, g_l1p.ecart_w);
    if (premier[0]) det("\n1er ecart : %s", premier);
    return (n >= 150 && ok == n && ruptures <= 1 && !g_l1p.ecart_w) ? V_PASS : V_FAIL;
}

/* rx-l1phy: TCH/F speech downlink (every block FR speech, no FACCH), l1phy mode. After each
 * frame, a new block in the ROM's loudspeaker ring (V_DLW, vocodeur.s) is noted with the
 * parameters it decoded (D_PAR) and whether it was a bad frame turned into silence. Checked:
 * (1) from the first block the run counts on, those parameters are the received frames'
 * (gsm_explode), one block after the other; (2) the DXR samples are, without a hole, the
 * ring as libgsm builds it: 64 zeros of margin when it restarts, then gsm_decode of every
 * decoded block (one decoder state), 160 zeros for a silenced one. */
#define RXL_N 400
static struct { uint16_t dlw; unsigned n; struct { uint16_t delta, bfi; int16_t par[76]; } e[RXL_N]; } g_rxl;
static void rxl_crochet(void)
{
    const uint16_t *m = banc_dsp->data;
    uint16_t dlw = m[g_vs.dlw];
    if (dlw != g_rxl.dlw && g_rxl.n < RXL_N) {
        g_rxl.e[g_rxl.n].delta = (uint16_t)(dlw - g_rxl.dlw);
        g_rxl.e[g_rxl.n].bfi = m[g_vs.bfi];
        for (int k = 0; k < 76; k++) g_rxl.e[g_rxl.n].par[k] = (int16_t)m[g_vs.par + k];
        g_rxl.n++;
    }
    g_rxl.dlw = dlw;
}
static int t_rx_l1phy(void)
{
    if (!vs_charger()) return V_FAIL;
    memset(&g_vsp, 0, sizeof g_vsp);
    memset(&g_rxl, 0, sizeof g_rxl);
    g_rxl.dlw = banc_dsp->data[g_vs.dlw];
    g_vsp.crochet = rxl_crochet;
    g_rxt.l1phy = 1;
    int r = rx_tch(1, 0);
    g_vsp.crochet = NULL;
    FILE *vf = vec_fichier("rx-l1phy");
    if (vf) fprintf(vf, "# evenement increment_anneau mauvaise_trame parametres_decodes(76) ; bloc attendu vecteur(32000 + q)\n");
    /* (1) the decoded parameters, from block q0 on */
    unsigned np = 0, okp = 0; int i0 = -1; char prem_p[200] = "";
    for (unsigned i = 0; i < g_rxl.n && i0 < 0; i++) {
        gsm g = gsm_create(); uint8_t d[33]; gsm_signal p[76];
        rxt_bloc(g_rxt.q0, d); gsm_explode(g, d, p); gsm_destroy(g);
        bool eg = g_rxl.e[i].bfi == 0;
        for (int k = 0; k < 76 && eg; k++) eg = p[k] == g_rxl.e[i].par[k];
        if (eg) i0 = (int)i;
    }
    for (unsigned i = i0 < 0 ? g_rxl.n : (unsigned)i0, q = g_rxt.q0; i < g_rxl.n; i++, q++) {
        gsm g = gsm_create(); uint8_t d[33]; gsm_signal p[76];
        rxt_bloc(q, d); gsm_explode(g, d, p); gsm_destroy(g);
        bool eg = g_rxl.e[i].bfi == 0;
        int kd = -1;
        for (int k = 0; k < 76 && eg; k++) if (p[k] != g_rxl.e[i].par[k]) { eg = false; kd = k; }
        np++; okp += eg;
        if (!eg && !prem_p[0]) snprintf(prem_p, sizeof prem_p, "evenement %u (bloc %u) : mauvaise trame %u, parametre %d : rom %d attendu %d",
                                        i, q, g_rxl.e[i].bfi, kd, kd < 0 ? 0 : g_rxl.e[i].par[kd], kd < 0 ? 0 : p[kd]);
    }
    /* (2) the loudspeaker stream */
    static int16_t ref[VSP_HIST];
    uint32_t nr = 0;
    gsm dec = gsm_create();
    for (unsigned i = 0; i < g_rxl.n; i++) {
        if (vf) {
            fprintf(vf, "%u %u %u", i, g_rxl.e[i].delta, g_rxl.e[i].bfi);
            for (int k = 0; k < 76; k++) fprintf(vf, " %d", g_rxl.e[i].par[k]);
            fputc('\n', vf);
        }
        if (g_rxl.e[i].delta == 224) for (int k = 0; k < 64 && nr < VSP_HIST; k++) ref[nr++] = 0;
        gsm_signal y[160] = { 0 };
        if (g_rxl.e[i].bfi < 2) { gsm_frame f; gsm_implode(dec, (gsm_signal *)g_rxl.e[i].par, f); gsm_decode(dec, f, y); }
        for (int k = 0; k < 160 && nr < VSP_HIST; k++) ref[nr++] = y[k];
    }
    gsm_destroy(dec);
    if (vf) fclose(vf);
    g_rxt.l1phy = 0;
    /* DXR: zeros while the ring is empty, then the ring: aligned on the first non-zero sample */
    int64_t o = -1;
    {
        uint32_t r0 = 0, d0 = 0;
        while (r0 < nr && !ref[r0]) r0++;
        while (d0 < g_vsp.n_dxr && !g_vsp.dxr[d0]) d0++;
        if (r0 < nr && d0 < g_vsp.n_dxr && d0 >= r0) o = d0 - r0;
    }
    uint32_t nc = 0, okc = 0, prem = 0xffffffffu;
    if (o >= 0)
        for (uint32_t k = 0; o + k < g_vsp.n_dxr && k < nr; k++) {
            nc++;
            if (g_vsp.dxr[o + k] == ref[k]) okc++;
            else if (prem == 0xffffffffu) prem = k;
        }
    det(" ; mode l1phy : parametres decodes par la ROM == gsm_explode des trames recues : %u/%u blocs ; haut-parleur (DXR) : "
        "%s%u/%u echantillons == gsm_decode (libgsm) des %u blocs de l'anneau, a la suite",
        okp, np, o < 0 ? "debut introuvable, " : "", okc, nc, g_rxl.n);
    if (prem_p[0]) det("\n1er ecart parametres : %s", prem_p);
    if (prem != 0xffffffffu) det("\n1er ecart haut-parleur : echantillon %u du flux (bloc %u)", prem, prem / 160);
    return (r == V_PASS && np >= 150 && okp == np && nc >= 150 * 160 && okc == nc) ? V_PASS : V_FAIL;
}
static int t_rx_facch(void) { return rx_tch(0, 0); }
static int t_rx_tch_fr(void) { return rx_tch(1, 0); }
static int t_rx_a5(void) { return rx_tch(1, 1); }
static int t_tx_facch(void) { return tch_vecteurs(SIG_ONLY_MODE, 1, 209, 0, "tx-facch", "TCH/F signalisation, FACCH/F 208 blocs + SACCH/TF"); }
static int t_tx_tch_fr(void) { return tch_vecteurs(TCH_FS_MODE, 0, 209, 0, "tx-tch-fr", "TCH/F parole FR, 208 trames (ordre TI) + SACCH/TF"); }
static int t_tx_tch_trou(void)
{
    int r = (g_tch.trou = 1, tch_vecteurs(TCH_FS_MODE, 0, 209, 0, "tx-tch-trou", "TCH/F parole FR, un bloc sur 3 sans trame de l'ARM (silence attendu) + SACCH/TF"));
    return r;
}
static int t_tx_tch_efr(void) { return tch_vecteurs(TCH_EFR_MODE, 0, 209, 0, "tx-tch-efr", "TCH/F parole EFR, 208 trames (ordre TI) + SACCH/TF"); }
/* SACCH/TF: 200 blocks (one per 104 frames) while the TCH carries FR speech */
static int t_tx_sacch_tch(void) { return tch_vecteurs(TCH_FS_MODE, 0, 0, 201, "tx-sacch-tch", "SACCH/TF 200 blocs (TCH/F en parole FR)"); }

/* ===================================================================== */
/*  l1rom (free rewrite of the ROM tasks) against the ROM, RACH            */
/* ===================================================================== */
/* The ARM posts the RACH; l1rom_frame() (shadow) reads the same W page and NDB and builds its
 * 88-bit access burst; the ROM then runs. Compared: the C's 36 coded bits with 0x3f8a, and the
 * C's whole burst [extended tail][sync][36][tail] with the ROM's final TSP stream. */
#include "l1-rom.h"
_Static_assert(offsetof(T_NDB_MCU_DSP, d_rach) / 2 == L1_NDB_D_RACH, "l1-rom.h: d_rach");
_Static_assert(offsetof(T_DB_MCU_TO_DSP, d_task_ra) / 2 == L1_DB_D_TASK_RA, "l1-rom.h: d_task_ra");
_Static_assert((BASE_API_NDB - BASE_API_W_PAGE_0) / 2 == L1_API_NDB, "l1-rom.h: NDB");
_Static_assert((BASE_API_W_PAGE_1 - BASE_API_W_PAGE_0) / 2 == L1_API_W_PAGE_1, "l1-rom.h: W page 1");
_Static_assert(offsetof(T_NDB_MCU_DSP, a_cu) / 2 == L1_NDB_A_CU, "l1-rom.h: a_cu");
_Static_assert(offsetof(T_NDB_MCU_DSP, d_a5mode) / 2 == L1_NDB_D_A5MODE, "l1-rom.h: d_a5mode");
_Static_assert(offsetof(T_DB_MCU_TO_DSP, d_task_u) / 2 == L1_DB_D_TASK_U, "l1-rom.h: d_task_u");
_Static_assert(offsetof(T_DB_MCU_TO_DSP, d_burst_u) / 2 == L1_DB_D_BURST_U, "l1-rom.h: d_burst_u");
static uint8_t g_c_burst[L1_RACH_BURST_BITS]; static int g_c_n;
static void c_tx(void *priv, enum l1_task t, const uint8_t *bits, int n)
{
    (void)priv; (void)t;
    memcpy(g_c_burst, bits, (size_t)n); g_c_n = n;
}
static int t_rach_c(void)
{
    banc_source = banc_cellule;
    l1rom_set_impl(L1_TASK_RACH, L1_IMPL_SHADOW);
    struct l1rom l1 = { .api = banc_api, .tx_burst = c_tx };
    static const uint8_t bornes[4] = { 0x00, 0xff, 0x55, 0xaa };
    int n = 0, ok36 = 0, ok88 = 0, absent = 0; char premier[300] = "";
    for (int v = 0; v < 64 * 4 + 64; v++) {
        uint8_t ra, bsic;
        if (v < 256) { bsic = (uint8_t)(v / 4); ra = bornes[v % 4]; }
        else { uint8_t b[2]; vecteur(1000u + (uint32_t)v, b, 2); ra = b[0]; bsic = b[1] & 63; }
        banc_courir(4);
        g_rach.ra = ra; g_rach.bsic = bsic;
        int n0 = banc_n_tsp;
        tdma_schedule_set(0, rach_sched_set, 0);
        g_c_n = 0;
        /* run frame by frame: l1rom reads the W page the ARM has just written */
        for (int f = 0; f < 6; f++) {
            banc_courir(1);
            if (!g_c_n) {
                int page = ((const uint16_t *)dsp_api.db_w - banc_api) == L1_API_W_PAGE_1;
                l1rom_frame(&l1, page);
            }
        }
        n++;
        if (g_c_n != L1_RACH_BURST_BITS) { absent++; if (!premier[0]) snprintf(premier, sizeof premier, "vecteur %d : l1rom n'a vu aucune tache RACH", v); continue; }
        const uint16_t *m = banc_dsp->data;
        int d = 0;
        for (int k = 0; k < 36; k++) d += ((m[0x3f8a + k / 16] >> (15 - k % 16)) & 1) != g_c_burst[49 + k];
        char att[L1_RACH_BURST_BITS + 1];
        for (int k = 0; k < L1_RACH_BURST_BITS; k++) att[k] = '0' + g_c_burst[k];
        att[L1_RACH_BURST_BITS] = 0;
        int trouve = 0; char flux[161];
        for (int i = n0; i < banc_n_tsp && !trouve; i++) {
            const struct banc_tsp_burst *t = &banc_tsp[i % BANC_UL_MAX];
            for (int w = 0; w < 16; w++) for (int b = 0; b < 10; b++) flux[10 * w + b] = '0' + ((t->mots[w] >> (15 - b)) & 1);
            flux[160] = 0;
            trouve = strstr(flux, att) != NULL;
        }
        ok36 += d == 0; ok88 += trouve;
        if ((d || !trouve) && !premier[0])
            snprintf(premier, sizeof premier, "vecteur %d : ra=%02x bsic=%u : %d bits faux sur 36 dans 0x3f8a, burst de 88 bits %s dans le script TSP",
                     v, ra, bsic, d, trouve ? "trouve" : "ABSENT");
    }
    l1rom_set_impl(L1_TASK_RACH, L1_IMPL_ROM);
    det("l1rom RACH contre la ROM : %d vecteurs ; 36 bits = 0x3f8a : %d ; burst de 88 bits dans le script TSP : %d ; tache non vue : %d", n, ok36, ok88, absent);
    if (premier[0]) det("\n1er ecart : %s", premier);
    return (ok36 == n && ok88 == n) ? V_PASS : V_FAIL;
}

/* l1rom SDCCH/SACCH uplink against the ROM: the 208 blocks of tx-sdcch-v (13 series of 16, the
 * last one across the fn wrap), DUL. Each frame, l1rom_frame() (shadow) reads the W page the ARM
 * has just written; its 116-bit burst is compared with the one the ROM sends for the same command
 * (banc_ul at the command's fn) and with gsm0503_xcch_encode. */
static struct { uint8_t bits[16][4][116]; int vu[16][4]; int bloc; } g_cd;
static void cd_tx(void *priv, enum l1_task t, const uint8_t *bits, int n)
{
    (void)priv;
    if (t != L1_TASK_DCCH_UL || n != 116) return;
    int b = (int)(dsp_api.db_w->d_burst_u & 3);
    if (b == 0) g_cd.bloc++;
    int k = g_cd.bloc - 1;
    if (k < 0 || k >= 16) return;
    memcpy(g_cd.bits[k][b], bits, 116); g_cd.vu[k][b] = 1;
}
static int t_dcch_c(void)
{
    l1rom_set_impl(L1_TASK_DCCH_UL, L1_IMPL_SHADOW);
    struct l1rom l1 = { .api = banc_api, .tx_burst = cd_tx };
    int n = 0, ok_rom = 0, ok_ref = 0, absent = 0; char premier[300] = "";
    for (int r = 0; r < 13; r++) {
        if (r == 12) banc_set_fn(2715648u - 51u * 8u);
        memset(&g_tx, 0, sizeof g_tx); memset(&g_cd, 0, sizeof g_cd);
        g_tx.tache = DUL_DSP_TASK;
        banc_source = banc_cellule;
        g_vec_base = 16u * (uint32_t)r;
        g_tx_motif = motif_vecteur;
        banc_mframe_ajouter(nb_sched_set_ul, 51, 22 + 15, 0);
        uint32_t lim = banc_fn() + 51u * 17u + 10u;
        uint16_t prec[4] = { 0xffff, 0xffff, 0xffff, 0xffff };
        while (banc_fn() < lim && g_tx.n_blocs <= 16) {
            banc_trame();
            const uint16_t *db = (const uint16_t *)dsp_api.db_w;
            uint16_t cle[4] = { db[L1_DB_D_TASK_U], db[L1_DB_D_BURST_U], db[L1_DB_D_FN], (uint16_t)g_tx.n_blocs };
            if ((db[L1_DB_D_TASK_U] & L1_TASK_MASK) && memcmp(cle, prec, sizeof cle)) {
                memcpy(prec, cle, sizeof cle);
                l1rom_frame(&l1, (db - banc_api) == L1_API_W_PAGE_1);
            }
            if (g_tx.n_blocs >= 16 && g_cd.vu[15][3]) break;
        }
        banc_mframe_vider();
        banc_courir(8);
        g_tx_motif = NULL;
        for (int b = 0; b < 16 && b < g_tx.n_blocs; b++) {
            ubit_t e[4 * 116];
            gsm0503_xcch_encode(e, g_tx.l2[b]);
            for (int k = 0; k < 4; k++) {
                n++;
                const struct banc_ul_burst *u = NULL;
                for (int i = 0; i < banc_n_ul && i < BANC_UL_MAX; i++) if (banc_ul[i].fn == g_tx.fn_cmd[b][k]) u = &banc_ul[i];
                if (!g_cd.vu[b][k]) { absent++; if (!premier[0]) snprintf(premier, sizeof premier, "serie %d bloc %d burst %d : l1rom n'a rien emis", r, b, k); continue; }
                int dr = u ? (int)popdiff(u->bits, g_cd.bits[b][k], 116) : -1;
                int de = (int)popdiff(e + 116 * k, g_cd.bits[b][k], 116);
                ok_rom += dr == 0; ok_ref += de == 0;
                if ((dr || de) && !premier[0])
                    snprintf(premier, sizeof premier, "serie %d bloc %d burst %d (fn %u) : %d bits faux contre la ROM%s, %d contre gsm0503_xcch_encode",
                             r, b, k, g_tx.fn_cmd[b][k], dr, u ? "" : " (ROM : aucun burst)", de);
            }
        }
    }
    l1rom_set_impl(L1_TASK_DCCH_UL, L1_IMPL_ROM);
    det("l1rom SDCCH montant contre la ROM : %d bursts (208 blocs) ; = ROM : %d ; = gsm0503_xcch_encode : %d ; non emis par l1rom : %d",
        n, ok_rom, ok_ref, absent);
    if (premier[0]) det("\n1er ecart : %s", premier);
    return (n == 832 && ok_rom == n && ok_ref == n) ? V_PASS : V_FAIL;
}

/* ===================================================================== */
/*  test table                                                             */
/* ===================================================================== */
/* TOA of the FB when the FCCH is in the VERY FIRST search frame (command at
 * p51 = 9, search from p51 = 10: FCCH). FBPOS_MODE=0|1 (default 1).
 * With BANC_FB_DECAL=k (offset of the burst from the window opening), gives the
 * TOA of the FB as a function of k, without the 48-page terms of a distant FCCH. */
static int t_fb_pos(void)
{
    banc_source = banc_cellule;
    banc_cfg.afc_dac = -700;
    const char *em = getenv("FBPOS_MODE");
    int mode = em ? atoi(em) : 1;
    int vus = 0;
    for (int essai = 0; essai < 3; essai++) {
        uint32_t cible = (banc_fn() / 51 + 2) * 51 + 9;
        while (banc_fn() < cible) banc_trame();
        uint32_t debut; int residu = 0;
        long fcch = une_fb(mode, &debut, &residu);
        if (fcch < 0 || g_fb.det <= 0) { det("essai %d : debut=%u (p51=%u) : pas de FB\n", essai, debut, debut % 51); continue; }
        vus++;
        det("essai %d : debut=%u (p51=%u) FB%d att=%d TOA=%d PM=%d angle=%d\n",
            essai, debut, debut % 51, mode, g_fb.attempt, g_fb.toa, g_fb.pm, g_fb.angle);
    }
    return vus ? V_PASS : V_FAIL;
}

typedef struct { const char *nom, *tache, *desc; int (*f)(void); } Test;
static const Test TESTS[] = {
    { "boot",      "-",            "chargeur + dsp_power_on() du firmware, IDLE, version API", t_boot },
    { "idle",      "0 (aucune)",   "scenario vide chaque trame : IT trame, retour IDLE, pas d'erreur", t_idle },
    { "checksum",  "33 CHECKSUM",  "dsp_checksum_task() : version/somme du code dans a_pm", t_checksum },
    { "fb0",       "5 FB, mode 0", "detection FCCH (d_fb_det, a_sync_demod : TOA -> trame, angle -> Hz)", t_fb0 },
    { "fb1",       "5 FB, mode 1", "detection FCCH en poursuite", t_fb1 },
    { "fbpos",     "5 FB",         "TOA FB, FCCH dans la 1re trame de recherche (FBPOS_MODE, BANC_FB_DECAL)", t_fb_pos },
    { "fb-afc",    "5 FB, mode 0", "erreur de frequence mesuree avec un VCXO decale (+60 LSB)", t_fb_afc },
    { "sb",        "6 SB",         "SCH : CRC (a_sch[0]), BSIC et T1/T2/T3 (a_sch[3..4]) sur 20 SCH", t_sb },
    { "fbsb",      "5,5,6",        "acquisition complete FB0 -> FB1 -> SB (prim_fbsb.c)", t_fbsb },
    { "nb",        "24 ALLC",      "BCCH : 8 blocs, a_cd FIRE + 23 octets == gsm0503_xcch_encode", t_nb_bcch },
    { "nb-it",     "24 ALLC",      "BCCH, IT DMA levee avant le depot du burst (banc) : 8 blocs justes", t_nb_it },
    { "rach",      "10 RACH",      "access-burst montant : codage ROM (0x3f8a) et burst final (script TSP) == 05.03/05.02", t_rach },
    { "tx-sdcch",  "12 DUL",       "SDCCH montant : a_cu -> bursts 0x3f8a == gsm0503_xcch_encode", t_tx_sdcch },
    { "tx-sdcch-a5","12 DUL + A5", "SDCCH montant chiffre : bursts 0x3f8a == xcch_encode XOR osmo_a5(kc, fn de la commande)", t_tx_sdcch_a5 },
    { "rach-v",    "10 RACH",      "RACH : 64 BSIC x RA 00/ff/55/aa + 64 aleatoires (320 vecteurs) == gsm0503_rach_ext_encode", t_rach_vecteurs },
    { "tx-sdcch-v","12 DUL",       "SDCCH montant : 208 blocs (zero, un, damiers, aleatoires, fin d'hypertrame) == gsm0503_xcch_encode", t_tx_sdcch_vecteurs },
    { "rx-xcch",   "24 ALLC",      "BCCH descendant sans bruit, 200 vecteurs : ROM == hote (gsm0503_xcch_decode) == vecteur emis", t_rx_xcch },
    { "rx-bruit",  "24 ALLC",      "BCCH sous bruit croissant : taux d'erreur ROM et hote, courbe CSV, sans seuil (mesure)", t_rx_bruit },
    { "rx-tch-fr",  "13+14 TCHT/A", "TCH/F parole FR descendante, 1 bloc sur 5 en FACCH/F : a_dd_0 (ordre TI) == trame FR, a_fd == FACCH", t_rx_tch_fr },
    { "rx-a5",      "13+14 TCHT/A + A5", "TCH/F descendant chiffre A5/1 (parole FR, FACCH/F, SACCH/TF) : dechiffre par la ROM == vecteurs", t_rx_a5 },
    { "rx-facch",  "13+14 TCHT/A", "FACCH/F et SACCH/TF descendants (TCH/F en signalisation), 208 + 8 blocs : a_fd / a_cd == vecteurs", t_rx_facch },
    { "tx-facch",  "13+14 TCHT/A", "FACCH/F montant (TCH en signalisation), 208 blocs == gsm0503_tch_fr_encode ; SACCH/TF == xcch_encode", t_tx_facch },
    { "tx-tch-trou", "13+14 TCHT/A", "parole FR montante, un bloc sur 3 sans trame (B_PLAY_UL nul) : trame de silence 06.10 codee", t_tx_tch_trou },
    { "tx-tch-fr", "13+14 TCHT/A", "parole FR montante, 208 trames TI == gsm0503_tch_fr_encode (net_order 1) ; SACCH/TF == xcch_encode", t_tx_tch_fr },
    { "tx-tch-efr","13+14 TCHT/A", "parole EFR montante, 208 trames TI == gsm0503_tch_fr_encode (EFR, net_order 1) ; SACCH/TF == xcch_encode", t_tx_tch_efr },
    { "tx-l1phy",  "13+14 TCHT/A", "parole FR montante en mode l1phy : micro sur le port voix (IT 20), code par la ROM == gsm_encode (libgsm)", t_tx_l1phy },
    { "rx-l1phy",  "13+14 TCHT/A", "parole FR descendante en mode l1phy : DXR du port voix == gsm_decode (libgsm) des trames recues", t_rx_l1phy },
    { "tx-sacch-tch","14 TCHA",    "SACCH/TF montant, 200 blocs == gsm0503_xcch_encode (TCH/F en parole FR)", t_tx_sacch_tch },
    { "rach-c",    "10 RACH",      "l1rom (C libre) contre la ROM : 320 RACH, 36 bits codes et burst complet de 88 bits", t_rach_c },
    { "dcch-c",    "12 DUL",       "l1rom SDCCH montant contre la ROM : 208 blocs, burst par burst, et contre gsm0503_xcch_encode", t_dcch_c },
    { "tx-a5-v",   "12 DUL + A5",  "SDCCH montant A5/1 : 208 blocs, 13 Kc == xcch_encode XOR osmo_a5", t_tx_a5_vecteurs },
};
#define N_TESTS (int)(sizeof TESTS / sizeof TESTS[0])

/* One test in a child, from the booted DSP. */
static int lancer(const Test *t)
{
    int tube[2];
    /* DSP_TESTER_NOFORK=1: the test runs in this process (gdb, gprof); a crash takes everything down. */
    static int nofork = -1;
    if (nofork < 0) { const char *e = getenv("DSP_TESTER_NOFORK"); nofork = (e && *e == '1') ? 1 : 0; }
    banc_cycles_nom = t->nom;
    if (nofork) {
        g_dl = 0; g_detail[0] = 0;
        int v = t->f();
        printf("[%-8s] %-10s %-14s %s\n", NOMV[v], t->nom, t->tache, g_detail);
        return v;
    }
    if (pipe(tube) < 0) { perror("pipe"); return V_FAIL; }
    fflush(stdout);
    pid_t p = fork();
    if (p == 0) {
        close(tube[0]);
        alarm(900);
        g_dl = 0; g_detail[0] = 0;
        int v = t->f();
        fflush(stdout);
        char buf[sizeof g_detail + 4];
        buf[0] = (char)v;
        memcpy(buf + 1, g_detail, g_dl + 1);
        if (write(tube[1], buf, g_dl + 2) < 0) _exit(3);
        close(tube[1]);
        _exit(0);
    }
    close(tube[1]);
    static char buf[sizeof g_detail + 4];
    ssize_t n = 0, r;
    while ((r = read(tube[0], buf + n, sizeof buf - 1 - (size_t)n)) > 0) n += r;
    close(tube[0]);
    int st = 0;
    waitpid(p, &st, 0);
    int v;
    const char *d;
    char crash[200];
    if (n >= 2) { v = buf[0]; buf[n] = 0; d = buf + 1; }
    else {
        v = V_FAIL;
        snprintf(crash, sizeof crash, "le test s'est arrete sans verdict (%s %d) : plantage du coeur ou delai depasse",
                 WIFSIGNALED(st) ? "signal" : "code", WIFSIGNALED(st) ? WTERMSIG(st) : WEXITSTATUS(st));
        d = crash;
    }
    printf("[%-8s] %-10s %-14s ", NOMV[v], t->nom, t->tache);
    /* first line of the detail on the verdict line, the rest indented */
    const char *q = d;
    while (*q) {
        const char *e = strchr(q, '\n');
        size_t l = e ? (size_t)(e - q) : strlen(q);
        if (q != d) printf("%38s", "");
        printf("%.*s\n", (int)l, q);
        q += l + (e ? 1 : 0);
    }
    if (!*d) printf("\n");
    return v;
}

static void usage(const char *p)
{
    printf("usage : %s [-v] [--trace 0..6] [--rom-dir DIR] [--cycles TABLE SORTIE.csv] [--insns N] [--bsic N] (--all | --list | TEST...)\n", p);
}

/* --cycles TABLE SORTIE: cycle count of the core per SPRU172C (tests/cycles/c54x_cycles.bin),
 * one CSV line per frame in SORTIE. Off by default. */
static const char *g_cyc_table, *g_cyc_sortie;
static uint16_t g_cyc_tab[65536];

/* THE TESTER MUST NOT TOUCH A LIVE BENCH (seen 2026-12-09: the phone lost its cell for the whole
 * duration of every test run, 4 min 20 s without a single FCCH). The BSP model it links
 *   - sends every uplink burst of the tests to 127.0.0.1:5702, the TRXD port of the bridge of a
 *     running bench, which hands them to the BTS and takes their sender for the DSP;
 *   - publishes the frame it wants in /dev/shm/calypso_horloge, to which that bridge slaves the BTS
 *     clock.
 * So the tester runs in its own network namespace (loopback only, nobody listening) and its own
 * mount namespace with an empty /dev/shm, which also keeps the tests independent of whatever a
 * bench left there. Without the right to do so (not root), it says so and at least keeps the
 * clock to itself. */
static void isoler_du_banc(void)
{
    setenv("CALYPSO_BSP_HORLOGE", "0", 1);
    int reseau = unshare(CLONE_NEWNET) == 0;
    if (reseau) {                                   /* loopback up: the BSP binds its own port */
        int fd = socket(AF_INET, SOCK_DGRAM, 0);
        struct ifreq r; memset(&r, 0, sizeof r); strcpy(r.ifr_name, "lo");
        if (fd >= 0) {
            if (ioctl(fd, SIOCGIFFLAGS, &r) == 0) { r.ifr_flags |= IFF_UP; ioctl(fd, SIOCSIFFLAGS, &r); }
            close(fd);
        }
    }
    int shm = unshare(CLONE_NEWNS) == 0
              && mount(NULL, "/", NULL, MS_REC | MS_PRIVATE, NULL) == 0
              && mount("tmpfs", "/dev/shm", "tmpfs", 0, NULL) == 0;
    if (!reseau || !shm) {
        fprintf(stderr, "dsp_tester : ATTENTION, pas isole d'un banc en marche (%s%s) : le lancer en root, "
                        "ou banc arrete\n", reseau ? "" : "reseau ", shm ? "" : "/dev/shm");
    }
}

int main(int argc, char **argv)
{
    isoler_du_banc();
    int tous = 0, liste = 0, n_choix = 0;
    const char *choix[64];
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "-v")) g_v = 1;
        else if (!strcmp(a, "--all")) tous = 1;
        else if (!strcmp(a, "--list")) liste = 1;
        else if (!strcmp(a, "--rom-dir") && i + 1 < argc) banc_cfg.rom_dir = argv[++i];
        else if (!strcmp(a, "--insns") && i + 1 < argc) banc_cfg.budget = atol(argv[++i]);
        else if (!strcmp(a, "--bsic") && i + 1 < argc) banc_bsic = (uint8_t)(atoi(argv[++i]) & 0x3f);
        else if (!strcmp(a, "--trace") && i + 1 < argc) g_trace = atoi(argv[++i]);
        else if (!strcmp(a, "--cycles") && i + 2 < argc) { g_cyc_table = argv[++i]; g_cyc_sortie = argv[++i]; }
        else if (!strcmp(a, "-h") || !strcmp(a, "--help")) { usage(argv[0]); return 0; }
        else if (a[0] == '-') { usage(argv[0]); return 255; }
        else if (n_choix < 64) choix[n_choix++] = a;
    }
    if (liste) {
        for (int i = 0; i < N_TESTS; i++) printf("  %-10s %-14s %s\n", TESTS[i].nom, TESTS[i].tache, TESTS[i].desc);
        return 0;
    }
    if (!tous && !n_choix) { usage(argv[0]); return 255; }
    for (int k = 0; k < n_choix; k++) {
        int vu = 0;
        for (int i = 0; i < N_TESTS; i++) if (!strcmp(choix[k], TESTS[i].nom)) vu = 1;
        if (!vu) { fprintf(stderr, "test inconnu : %s (--list)\n", choix[k]); return 255; }
    }
    banc_cfg.verbeux = g_v;
    /* The core probes write to stderr; filtered like in c54x_exe
     * (src/verbosite.c). The children write into the same pipe, the
     * filtering thread stays in the parent. */
    verbosite_installer(g_trace);
    if (banc_init() < 0) return 255;
    if (g_cyc_table) {
        FILE *t = fopen(g_cyc_table, "rb");
        if (!t || fread(g_cyc_tab, 2, 65536, t) != 65536) { fprintf(stderr, "table de cycles illisible : %s\n", g_cyc_table); return 255; }
        fclose(t);
        for (int i = 0; i < 65536; i++) { const uint8_t *b = (const uint8_t *)&g_cyc_tab[i]; g_cyc_tab[i] = (uint16_t)(b[0] | b[1] << 8); }
        banc_cycles_f = fopen(g_cyc_sortie, "w");
        if (!banc_cycles_f) { perror(g_cyc_sortie); return 255; }
        setvbuf(banc_cycles_f, NULL, _IOLBF, 0);
        fprintf(banc_cycles_f, "test,fn,cycles,instructions\n");
        c54x_cycles_table(banc_dsp, g_cyc_tab);
        banc_cycles_nom = "boot";
    }
    g_boot_rc = banc_dsp_power_on(&g_boot);
    printf("dsp_tester : ROM %s (API %04x), %ld insn/trame, BSIC %u ; l'ARM et la BTS sont simules, rien n'est envoye au dehors\n",
           banc_cfg.rom_dir, g_boot.version1, banc_cfg.budget, banc_bsic);
    int n[3] = { 0, 0, 0 };
    for (int i = 0; i < N_TESTS; i++) {
        int pris = tous;
        for (int k = 0; k < n_choix; k++) if (!strcmp(choix[k], TESTS[i].nom)) pris = 1;
        if (!pris) continue;
        n[lancer(&TESTS[i])]++;
    }
    printf("bilan : %d PASS, %d FAIL, %d NON-IMPL\n", n[0], n[1], n[2]);
    verbosite_retirer();
    if (g_trace) verbosite_bilan(stdout);
    return n[1] > 254 ? 254 : n[1];
}
