/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
/*
 * montant.c - uplink side of the DSP setup: RACH, SDCCH, SACCH, FACCH, speech.
 *
 * WHY THIS FILE EXISTS
 * --------------------
 * Under CALYPSO_DSP_EXTERN=1, calypso_l1_do_init() calls calypso_l1_disable():
 * no layer 1 is registered in QEMU, so calypso_l1_do_rach_written() and
 * calypso_l1_do_page_written() (calypso_l1_dispatch.c) are no-ops. In the
 * grgsm setup those were the functions publishing the uplink into the
 * /dev/shm side-bands that pont.py consumes (pont/uplink.py):
 *
 *   /dev/shm/calypso_rach           RACH        (ra, bsic)
 *   /dev/shm/calypso_sdcch_ul       SDCCH UL    (23-byte L2 block)
 *   /dev/shm/calypso_tch_facch_ul   FACCH UL
 *   /dev/shm/calypso_tch_sacch_ul   SACCH UL
 *   /dev/shm/calypso_tch_ul         speech (ring of FR frames)
 *
 * Without the RACH there is no IMM ASS, hence no SDCCH and never a LOCATION
 * UPDATING ACCEPT.
 *
 * HOW
 * ---
 * This process holds the shared API RAM, so the captures of
 * qosmo-grgsm/hw/arm/calypso/calypso_l1_grgsm.c are reproduced as is, but
 * triggered by POLLING once per frame instead of QEMU's write callbacks. The
 * call site (pont.c, end of PONT_TICK) matches the end of the ARM scenario:
 * dsp_end_scenario() has just written d_dsp_page = B_GSM_TASK | page, and the
 * task words of that W page are current.
 *
 * The RACH is the only case where polling is not equivalent to a callback:
 * the firmware writes d_rach (prim_rach.c:72) then d_task_ra, and nobody
 * clears them afterwards (sync.c:307 only zeroes them on ABORT). Triggering
 * is therefore EDGE based: first non-zero value, or a value different from
 * the previous one. Accepted blind spot: two consecutive attempts with the
 * same (RA, BSIC), about 1/256 since gsm48_rr draws the RA at random; the
 * next attempt goes through. MONTANT_CONSOMME_RACH=1 zeroes d_rach after
 * publication, which makes the trigger exact at the cost of a write into the
 * API window the ROM might read.
 *
 * This module does not speak TRXD: calypso_bsp_send_rach_ra() exists (dead
 * code) but would send the access burst to 127.0.0.1:5702, the DOWNLINK
 * socket of pont.py, whose run_data() does "self.bts_data = addr" on every
 * packet received: the burst would be read back as downlink and the BTS
 * address overwritten. The side-band path goes through the uplink machinery
 * of pont.py, the one already proven in the grgsm setup.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include "hw/arm/calypso/calypso_api.h"
#include "hw/arm/calypso/calypso_debug.h"
#include "calypso_bsp.h"
#include "montant.h"
#include <osmocom/core/bits.h>
#include <osmocom/coding/gsm0503_coding.h>   /* downlink FACCH prosthesis */
#include <osmocom/gsm/a5.h>                  /* downlink FACCH/H prosthesis (A5 of the BTS bursts) */
#include <osmocom/gsm/protocol/gsm_04_08.h>  /* GSM_MACBLOCK_LEN */

#define SHM_RACH        "/dev/shm/calypso_rach"
#define SHM_SDCCH_UL    "/dev/shm/calypso_sdcch_ul"
#define SHM_FACCH_UL    "/dev/shm/calypso_tch_facch_ul"
#define SHM_SACCH_UL    "/dev/shm/calypso_tch_sacch_ul"
#define SHM_TCH_UL      "/dev/shm/calypso_tch_ul"
#define SHM_KC          "/dev/shm/calypso_kc_l1"
#define SHM_TCH_FW      "/dev/shm/calypso_tch_firmware"   /* the TCH the TI firmware is on: seq(4) tn(1) tsc(1) */

/* Sizes and layouts: pont/uplink.py. */
#define REC_RACH        16      /* 12 read: seq(4) ra(1) bsic(1) ..(2) fn(4) */
#define REC_L2          48      /* 39 read: seq(4) l1s(4) fn(4) task(2) . */
#define TCH_UL_SLOTS    16
#define TCH_UL_SLOT_SZ  64      /* TCH_UL_SLOT */
#define TCH_UL_FR_OFS   16      /* TCH_UL_FR_OFS */
#define TCH_UL_FMT_OFS  12      /* TCH_UL_FMT_OFS: speech format of the slot */
#define TCH_UL_FMT_FR   0
#define TCH_UL_FMT_HR   2       /* 14 bytes, TS 101 318 GSM-HR */
#define HR_BYTES        14
#define FR_BYTES        33

/* Search window for the L2 header in a_cu (SDCCH_UL_WINDOW_OFS of calypso_l1_grgsm.c). */
#define SDCCH_UL_WINDOW_OFS  6

#define SDCCH_UL_REPETE_DEFAUT 0

/* Minimum number of frames between two published RACHs: one attempt by the mobile spans several
 * frames and the same d_rach stays readable meanwhile. */
#define RACH_GARDE_TRAMES 4

static struct {
    unsigned long rach, sdcch, facch, sacch, parole;
    uint16_t prev_rach;
    uint32_t fn_rach;
    bool     rach_vu;      /* at least one RACH published */
    bool     base_rach;    /* the reference value has been taken */
    /* Last uplink SDCCH block published, for the duplicate filter. */
    uint8_t  sdcch_dernier[23];
    uint32_t sdcch_trame;
    bool     sdcch_a_dernier;
    bool     blud_vu;          /* a_cu has already announced a block via B_BLUD */
    unsigned sans_blud;        /* uplink tasks seen without B_BLUD */
    bool     dedie_arme;
    int      sd_tn, sd_genre, sd_ss;
    bool     sd_valide;        /* an SDCCH is known (dcch_cfg armed) */
    int      tch_tn, tch_tsc;  /* bridge announcement: 0 = no TCH announced */
    bool     sur_tch;          /* the BSP plays the TCH timeslot */
    bool     tch_demi;         /* the firmware is on a TCH/H (tap kind 3) */
    int      tch_demi_ss;      /* its subchannel (downlink FACCH/H prosthesis) */
} g;
static int g_tn_tch_sb;   /* TCH TS seen on the side-band (0: TS0 / no TCH) */

/* Read tasks the ARM posts in d_task_d of the W page (osmocom-bb firmware,
 * include/calypso/l1_environment.h:45-52). */
#ifndef DDL_DSP_TASK
#define DDL_DSP_TASK 26
#endif
#ifndef ADL_DSP_TASK
#define ADL_DSP_TASK 27
#endif
/* d_tch_mode: fourth word of the NDB (dsp_api.h:121, rejouer.c:623). */
#define NDB_D_TCH_MODE 0x006u

static int journal(void)
{
    static int n = -1;
    if (n < 0) {
        const char *e = calypso_getenv("MONTANT_DEBUG");
        n = (e && *e) ? atoi(e) : 20;   /* the first 20 events, by default */
    }
    return n;
}

static int sb_ouvrir(const char *chemin, off_t taille)
{
    int fd = open(chemin, O_CREAT | O_RDWR, 0644);
    if (fd < 0 && errno == EACCES) fd = open(chemin, O_RDWR);
    if (fd >= 0 && ftruncate(fd, taille) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static void sb_ecrire(int fd, const void *buf, size_t n, off_t off)
{
    if (fd >= 0 && pwrite(fd, buf, n, off) < 0) {
        return;
    }
}

static void publier_l2(int *fdp, const char *chemin, uint32_t *seq,
                       const uint8_t *l2, uint16_t task_u, uint32_t fn)
{
    if (*fdp == -2) {
        *fdp = sb_ouvrir(chemin, REC_L2);
    }
    uint8_t buf[REC_L2];
    memset(buf, 0, sizeof(buf));
    (*seq)++;
    memcpy(buf + 0, seq, 4);
    memcpy(buf + 4, &fn, 4);
    memcpy(buf + 8, &fn, 4);
    memcpy(buf + 12, &task_u, 2);
    buf[14] = (uint8_t)(fn % 51u);
    memcpy(buf + 16, l2, 23);
    sb_ecrire(*fdp, buf, sizeof(buf), 0);
}

static void noter_ul(uint32_t fn, uint8_t type, uint16_t etat, const uint8_t *data, int n)
{
    static FILE *f;
    static unsigned nrec;
    static uint32_t fn_prec;
    if (!f || (uint32_t)(fn - fn_prec) > 500u) {
        if (f) fclose(f);
        f = fopen("/dev/shm/calypso_add_ul.bin", "wb");
        nrec = 0;
    }
    fn_prec = fn;
    if (!f || nrec >= 16000) return;
    uint8_t r[48];
    memset(r, 0, sizeof r);
    memcpy(r, &fn, 4);
    r[4] = type; r[5] = (uint8_t)n;
    memcpy(r + 6, &etat, 2);
    memcpy(r + 12, data, n > 36 ? 36 : n);
    fwrite(r, 1, sizeof r, f);
    if ((++nrec % 32) == 0) fflush(f);
}
static void publier_parole(const uint8_t *trame, int n, uint8_t fmt, uint32_t fn)
{
    static int fd = -2;
    static uint32_t seq;
    if (fd == -2) {
        fd = sb_ouvrir(SHM_TCH_UL, 8 + TCH_UL_SLOTS * TCH_UL_SLOT_SZ);
        uint32_t hdr[2] = { 0, TCH_UL_SLOTS };
        sb_ecrire(fd, hdr, sizeof(hdr), 0);
    }
    uint8_t buf[TCH_UL_SLOT_SZ];
    memset(buf, 0, sizeof(buf));
    seq++;
    memcpy(buf + 0, &seq, 4);
    memcpy(buf + 4, &fn, 4);
    memcpy(buf + 8, &fn, 4);
    buf[TCH_UL_FMT_OFS] = fmt;
    memcpy(buf + TCH_UL_FR_OFS, trame, (size_t)n);
    /* Header (the write counter) last: pont.py reads the header first, then the slot; the other
     * order would hand it a half-written slot. */
    sb_ecrire(fd, buf, sizeof(buf), 8 + (off_t)((seq - 1) % TCH_UL_SLOTS) * TCH_UL_SLOT_SZ);
    sb_ecrire(fd, &seq, 4, 0);
}

/* Uplink block deposited by the firmware in the NDB: word 0 = header (B_BLUD flags "block ready"),
 * data from word 3 on. */
static bool prendre_ul(uint16_t *api_ram, unsigned off, uint8_t *out, int n)
{
    uint16_t *w = &api_ram[(API_NDB + off) / 2];
    static struct { unsigned off; bool publie; uint8_t contenu[FR_BYTES]; } vu[4];
    static int nvu;
    int k;
    for (k = 0; k < nvu && vu[k].off != off; k++) { }
    if (k == nvu && nvu < 4) { vu[nvu].off = off; vu[nvu].publie = false; nvu++; }
    if (!(w[0] & B_BLUD)) {
        if (k < nvu) vu[k].publie = false;     /* the ROM consumed it: the next posting is published */
        return false;
    }
    for (int i = 0; i < n; i += 2) {
        uint16_t v = w[3 + i / 2];
        uint8_t premier = (n == FR_BYTES) ? (uint8_t)(v >> 8) : (uint8_t)(v & 0xff);
        uint8_t second  = (n == FR_BYTES) ? (uint8_t)(v & 0xff) : (uint8_t)(v >> 8);
        out[i] = premier;
        if (i + 1 < n) {
            out[i + 1] = second;
        }
    }
    if (k < nvu) {
        if (vu[k].publie && memcmp(vu[k].contenu, out, (size_t)n) == 0) return false;   /* already published, not yet consumed */
        vu[k].publie = true;
        memcpy(vu[k].contenu, out, (size_t)n);
    }
    return true;
}

#include <osmocom/codec/codec.h>
static int bit_msb(const uint8_t *b, int i) { return (b[i >> 3] >> (7 - (i & 7))) & 1; }
static void mettre_bit_msb(uint8_t *b, int i, int v)
{
    if (v) b[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
    else   b[i >> 3] &= (uint8_t)~(0x80 >> (i & 7));
}
static int parole_ti_convertie(void)
{
    static int conv = -1;
    if (conv < 0) { const char *e = calypso_getenv("MONTANT_PAROLE_TI"); conv = !(e && *e == '0'); }
    return conv;
}

static void parole_ti_vers_fr(uint8_t fr[FR_BYTES])
{
    if (!parole_ti_convertie()) return;
    uint8_t canon[FR_BYTES];
    memset(canon, 0, sizeof canon);
    for (int i = 0; i < 260; i++) {                 /* ti_fr_to_canon */
        int si = i >= 182 ? i + 4 : i;
        mettre_bit_msb(canon, gsm610_bitorder[i], bit_msb(fr, si));
    }
    fr[0] = (uint8_t)(0xd0 | (canon[0] >> 4));      /* gsm_from_canon: 0xd + 260 bits */
    for (int i = 1; i < FR_BYTES; i++)
        fr[i] = (uint8_t)((canon[i - 1] << 4) | (canon[i] >> 4));
}

/* ON A TCH/H a_du HOLDS A GSM-HR FRAME, IN TI FORMAT TOO. */
static void parole_ti_vers_hr(const uint8_t ti[FR_BYTES], uint8_t hr[HR_BYTES])
{
    memset(hr, 0, HR_BYTES);
    if (!parole_ti_convertie()) { memcpy(hr, ti, HR_BYTES); return; }
    int voiced = (bit_msb(ti, 94) << 1) | bit_msb(ti, 93);
    const uint16_t *ordre = voiced ? gsm620_voiced_bitorder : gsm620_unvoiced_bitorder;
    for (int i = 0; i < 112; i++)
        mettre_bit_msb(hr, ordre[i], bit_msb(ti, i >= 95 ? i + 4 : i));
}

static void parole_vers_pont(uint8_t ti[FR_BYTES], uint16_t task, uint32_t fn)
{
    noter_ul(fn, 1, task, ti, FR_BYTES);            /* raw, TI format (a_du) */
    if (g.tch_demi) {
        uint8_t hr[HR_BYTES];
        parole_ti_vers_hr(ti, hr);
        noter_ul(fn, 0, task, hr, HR_BYTES);        /* converted to HR, what the bridge gets */
        publier_parole(hr, HR_BYTES, TCH_UL_FMT_HR, fn);
        return;
    }
    parole_ti_vers_fr(ti);
    noter_ul(fn, 0, task, ti, FR_BYTES);            /* converted to FR, what the bridge gets */
    publier_parole(ti, FR_BYTES, TCH_UL_FMT_FR, fn);
}

static int fd_facch = -2;
static uint32_t seq_facch;

void montant_capter_fu(uint16_t *api_ram, uint32_t fn)
{
    if (!g.sur_tch) return;
    uint8_t l2[23];
    if (prendre_ul(api_ram, NDB_A_FU, l2, 23)) {
        publier_l2(&fd_facch, SHM_FACCH_UL, &seq_facch, l2, TCHT_DSP_TASK, fn);
        if (g.facch++ < (unsigned long)journal())
            printf("  [montant] FACCH UL fn=%u (at GO)\n", fn);
    }
    {
        uint8_t fr[FR_BYTES];
        if (prendre_ul(api_ram, NDB_A_DU_1, fr, FR_BYTES)) {
            parole_vers_pont(fr, TCHT_DSP_TASK, fn);
            if (g.parole++ < (unsigned long)journal())
                printf("  [montant] speech UL fn=%u (at GO)\n", fn);
        }
    }
}

static bool capture_tch_ul(uint16_t *api_ram, uint16_t task_u, uint32_t fn)
{
    static int fd_sacch = -2;
    static uint32_t seq_sacch;
    uint8_t l2[23], fr[FR_BYTES];

    switch (task_u & 0x7FFF) {
    case TCHT_DSP_TASK:
        if (prendre_ul(api_ram, NDB_A_FU, l2, 23)) {
            publier_l2(&fd_facch, SHM_FACCH_UL, &seq_facch, l2, task_u, fn);
            if (g.facch++ < (unsigned long)journal())
                printf("  [montant] FACCH UL fn=%u task=0x%04x\n", fn, task_u);
        }
        if (prendre_ul(api_ram, NDB_A_DU_1, fr, FR_BYTES)) {
            parole_vers_pont(fr, task_u, fn);
            if (g.parole++ < (unsigned long)journal())
                printf("  [montant] speech UL fn=%u\n", fn);
        }
        return true;
    case TCHA_DSP_TASK:
        if (prendre_ul(api_ram, NDB_A_CU, l2, 23)) {
            publier_l2(&fd_sacch, SHM_SACCH_UL, &seq_sacch, l2, task_u, fn);
            if (g.sacch++ < (unsigned long)journal())
                printf("  [montant] SACCH UL fn=%u task=0x%04x\n", fn, task_u);
        }
        return true;
    case TCHD_DSP_TASK:
        return true;
    default:
        return false;
    }
}

/* Uplink SDCCH / SACCH. */
#define SDCCH_TTL             60   /* frames, like SDCCH_UL_DEDUP_TICKS */

static void publier_sdcch(uint16_t task_u, uint32_t fn, const uint8_t *l2)
{
    static int fd = -2;
    static uint32_t seq;
    if (l2[1] == 0x03) {      /* empty frame (UI without data) */
        return;
    }
    publier_l2(&fd, SHM_SDCCH_UL, &seq, l2, task_u, fn);
    if (g.sdcch++ < (unsigned long)journal()) {
        printf("  [montant] SDCCH UL fn=%u task=0x%04x L2=", fn, task_u);
        for (int k = 0; k < 23; k++) printf("%02x%s", l2[k], k == 22 ? "" : " ");
        printf("\n");
    }
}

/* Heuristic path: window scan, duplicate filter on the useful content, republication after
 * SDCCH_TTL frames. */
static void capture_sdcch_fenetre(uint16_t *api_ram, uint16_t task_u, uint32_t fn)
{
    uint8_t fen[30];
    const uint8_t *src = (const uint8_t *)api_ram + API_NDB + NDB_A_CU + SDCCH_UL_WINDOW_OFS;
    memcpy(fen, src, sizeof(fen));

    int kk = 0;
    for (int j = 0; j <= 6; j++) {
        uint8_t a = fen[j], c = fen[j + 1], l = fen[j + 2];
        int sapi = (a >> 2) & 7;
        bool addr_ok = (a & 0x01) && ((a & 0x60) == 0) && (sapi == 0 || sapi == 3);
        bool ctrl_ok = (c != 0x2b) && (c != 0xff);
        bool len_ok = (l & 0x01) && ((l >> 2) <= 20);
        if (addr_ok && ctrl_ok && len_ok) {
            kk = j;
            break;
        }
    }
    const uint8_t *l2 = fen + kk;
    unsigned utile = 3u + (unsigned)(l2[2] >> 2);
    if (utile > 23u) {
        utile = 23u;
    }
    if (g.sdcch_a_dernier && !memcmp(g.sdcch_dernier, l2, utile) &&
        (uint32_t)(fn - g.sdcch_trame) < SDCCH_TTL) {
        return;
    }
    memcpy(g.sdcch_dernier, l2, 23);
    g.sdcch_trame = fn;
    g.sdcch_a_dernier = true;
    publier_sdcch(task_u, fn, l2);
}

static void capture_sdcch_ul(uint16_t *api_ram, uint16_t task_u, uint32_t fn)
{
    {
        uint8_t l2[23];
        if (prendre_ul(api_ram, NDB_A_CU, l2, 23)) {
            g.blud_vu = true;
            publier_sdcch(task_u, fn, l2);
            return;
        }
        if (g.blud_vu) {
            return;               /* the flag works: nothing to publish */
        }
        /* B_BLUD never seen while the firmware posts uplink tasks: the ROM may consume it first. */
        if (++g.sans_blud == 400) {
            printf("  [montant] a_cu: B_BLUD never seen in %u uplink tasks, "
                   "switching to the heuristic window\n", g.sans_blud);
        }
        if (g.sans_blud < 400) {
            return;
        }
    }
    capture_sdcch_fenetre(api_ram, task_u, fn);
}

/* The dedicated channel, read directly from the side-band written by the QEMU L1CTL tap
 * (calypso_dcch_tap.c) and already read by pont.py. */
static void scruter_dcch(uint32_t fn)
{
    static int fd = -2;
    static uint32_t seq;
    static uint32_t dernier_essai = UINT32_MAX;

    if (fd < 0) {
        /* At most one open attempt per frame, compared by equality so that the hyperframe
         * wrap-around (~3 h 29) never blocks a reopen. */
        if (fn == dernier_essai) {
            return;
        }
        dernier_essai = fn;
        fd = open("/dev/shm/calypso_dcch_cfg", O_RDONLY);
        if (fd < 0) {
            return;
        }
    }
    uint8_t b[16];
    if (pread(fd, b, sizeof(b), 0) != (ssize_t)sizeof(b)) {
        return;
    }
    uint32_t s2;
    memcpy(&s2, b, 4);
    if (!s2 || s2 == seq) {
        return;
    }
    seq = s2;
    int genre = b[4], ss = b[5], tn = b[6];
    if (genre == 4) {
        /* PDCH (GPRS, firmware l1gprs_fw.c, tap calypso_dcch_tap.c): the BSP plays the whole TN,
         * like a TCH; no SDCCH memorised, no TCH switch. */
        printf("  [montant] dedicated channel (side-band seq=%u): PDCH TS%d (GPRS), all frames to the BSP\n", seq, tn);
        fflush(stdout);
        calypso_bsp_set_dedie(tn, 4, 0);
        g.dedie_arme = true;
        return;
    }
    /* Kind 2/3: the QEMU tap (calypso_dcch_tap.c) announces the TCH (TCH/F, TCH/H). */
    if (genre == 2 || genre == 3) {
        g_tn_tch_sb = tn;   /* TCH TS, to label the published uplink bursts (air) */
        g.tch_demi = (genre == 3);  /* uplink speech published as GSM-HR (parole_vers_pont) */
        g.tch_demi_ss = ss & 1;     /* downlink FACCH/H prosthesis */
        /* With an A5/1-ciphered SDCCH neither the bridge nor the air reads the ASSIGNMENT COMMAND,
         * so calypso_tch_cfg never comes. */
        if (!g.tch_tn && tn >= 1 && tn <= 7) {
            g.tch_tn = tn;
            printf("  [montant] TCH: slot TS%d taken from the side-band (no calypso_tch_cfg announcement)\n", tn);
        } else if (tn >= 1 && tn <= 7 && g.tch_tn != tn) {
            /* [2026-12-16] The firmware posts its TCH task BEFORE the side-band speaks, and the TPU
             * window then still reads the SDCCH's slot (TS1): the BSP stayed on TS1 for the whole call
             * (no FACCH, no speech: "Assignment Failure" on every annex call). The side-band (the
             * L1CTL tap) knows the slot: it wins, and the BSP follows if it is already on the TCH. */
            printf("  [montant] TCH: side-band says TS%d, not TS%d: slot corrected%s\n", tn, g.tch_tn,
                   g.sur_tch ? ", BSP moved" : "");
            g.tch_tn = tn;
            if (g.sur_tch) calypso_bsp_set_dedie(tn, 2 /* BSP_DEDIE_TCH */, 0);
        }
        printf("  [montant] dedicated channel (side-band seq=%u): TCH/%c TS%d SS=%d, firmware on the TCH "
               "(%s%s)\n", seq, genre == 2 ? 'F' : 'H', tn, ss,
               g.sur_tch ? "BSP already on the TCH" : "BSP not switched yet",
               g.sd_valide ? ", SDCCH remembered" : "");
        fflush(stdout);
        return;
    }
    printf("  [montant] dedicated channel (side-band seq=%u): %s TS%d SDCCH/%d SS=%d%s\n",
           seq, genre == 0xFF ? "released" : "armed", tn, genre == 1 ? 8 : 4, ss,
           (genre != 0xFF && g.sur_tch) ? " (remembered: the firmware is on the TCH)" : "");
    g_tn_tch_sb = 0;
    g.tch_demi = false;
    if (genre == 0xFF) {
        calypso_bsp_set_dedie(0, 0xFF, 0);
        g.dedie_arme = false;
        g.sd_valide = false;
        g.sur_tch = false;
        montant_canal_libere();
        return;
    }
    /* The SDCCH is MEMORISED: the BSP returns to it when the firmware leaves the TCH (ASSIGNMENT
     * FAILURE). */
    g.sd_tn = tn;
    g.sd_genre = genre;
    g.sd_ss = ss;
    g.sd_valide = true;
    if (g.sur_tch) {
        return;
    }
    calypso_bsp_set_dedie(tn, genre, ss);
    g.dedie_arme = true;
}

/* Hand the memorised SDCCH back to the BSP (or release it if there is none). */
static void revenir_sdcch(const char *raison, uint32_t fn)
{
    g.sur_tch = false;
    if (g.sd_valide) {
        printf("  [montant] %s at fn=%u: BSP returned to SDCCH TS%d SS=%d\n",
               raison, fn, g.sd_tn, g.sd_ss);
        calypso_bsp_set_dedie(g.sd_tn, g.sd_genre, g.sd_ss);
        g.dedie_arme = true;
    } else {
        printf("  [montant] %s at fn=%u: no known SDCCH, dedicated channel released\n",
               raison, fn);
        calypso_bsp_set_dedie(0, 0xFF, 0);
        g.dedie_arme = false;
    }
    fflush(stdout);
}

/* MONTANT_TCH_TACHE=0: arm the BSP as soon as the bridge announces the TCH. */
static bool tch_sur_tache(void)
{
    static int v = -1;
    if (v < 0) {
        const char *e = calypso_getenv("MONTANT_TCH_TACHE");
        v = (e && *e == '0') ? 0 : 1;
    }
    return v != 0;
}

static void scruter_tch(uint32_t fn)
{
    static int fd = -1;
    static uint32_t seq, dernier_essai = UINT32_MAX;

    if (fd < 0) {
        if (fn == dernier_essai) {
            return;
        }
        dernier_essai = fn;
        fd = open("/dev/shm/calypso_tch_cfg", O_RDONLY);
        if (fd < 0) {
            return;
        }
    }
    uint8_t b[16];
    if (pread(fd, b, sizeof(b), 0) != (ssize_t)sizeof(b)) {
        return;
    }
    uint32_t s2;
    memcpy(&s2, b, 4);
    if (s2 == seq) {
        return;
    }
    seq = s2;
    int tn = b[4], tsc = b[5];
    if (!s2) {
        /* Full release (Tch.close). */
        int etait = g.tch_tn;
        g.tch_tn = 0;
        if (g.sur_tch) {
            printf("  [montant] TCH (seq=0): released TS%d\n", etait);
            calypso_bsp_set_dedie(0, 0xFF, 0);
            g.sur_tch = false;
            g.dedie_arme = false;
            montant_canal_libere();
        } else if (etait) {
            printf("  [montant] TCH (seq=0): announcement TS%d withdrawn (the firmware was not there)\n", etait);
        }
        return;
    }
    if (tn <= 0 || tn > 7) {
        /* Given up by the bridge (ASSIGNMENT FAILURE, mobile back on the SDCCH): the SDCCH is still
         * alive, and so is the Kc. */
        int etait = g.tch_tn;
        g.tch_tn = 0;
        printf("  [montant] TCH (seq=%u): announcement TS%d dropped by the bridge\n", seq, etait);
        if (g.sur_tch) {
            revenir_sdcch("TCH dropped", fn);
        }
        return;
    }
    g.tch_tn = tn;
    g.tch_tsc = tsc;
    if (!tch_sur_tache()) {
        printf("  [montant] TCH (seq=%u): armed TS%d TSC=%d - all its frames (MONTANT_TCH_TACHE=0)\n",
               seq, tn, tsc);
        calypso_bsp_set_dedie(tn, 2 /* BSP_DEDIE_TCH */, 0);
        g.sur_tch = true;
        g.dedie_arme = true;
        return;
    }
    printf("  [montant] TCH (seq=%u): TS%d TSC=%d announced by the bridge, "
           "BSP switches at the firmware's first TCH task\n", seq, tn, tsc);
    fflush(stdout);
}

/* THE SDCCH <-> TCH SWITCH FOLLOWS THE FIRMWARE. */
/* d_fn PROBE: the position the firmware gives the DSP in the 104-multiframe (dsp.c:537, d_fn =
 * fn_report | (fn%104) << 8), on TCH tasks. */
static void sonde_dfn(uint16_t *api_ram, unsigned pg, bool taches, uint32_t fn)
{
    static unsigned n;
    if (!taches || !g.sur_tch || n >= 24) {
        return;
    }
    uint16_t t = api_ram[(API_W_PAGE(pg) + WP_D_TASK_D) / 2] & 0x7fffu;
    uint16_t dfn = api_ram[(API_W_PAGE(pg) + WP_D_FN) / 2];
    if (t != TCHA_DSP_TASK) {
        return;
    }
    n++;
    printf("  [d_fn] tick=%u task=%u fn_report=%u fn%%104=%u\n",
           fn, t, dfn & 0xffu, (dfn >> 8) & 0xffu);
}

static void suivre_tache_tch(uint16_t *api_ram, unsigned pg, bool taches, uint32_t fn)
{
    static bool sans_annonce_dit;
    if (!taches || !tch_sur_tache()) {
        return;
    }
    uint16_t t = api_ram[(API_W_PAGE(pg) + WP_D_TASK_D) / 2] & 0x7fffu;
    bool tache_tch = (t == TCHT_DSP_TASK || t == TCHA_DSP_TASK || t == TCHD_DSP_TASK);
    bool tache_bloc = (t == ALLC_DSP_TASK || t == DDL_DSP_TASK || t == ADL_DSP_TASK);

    if (tache_tch && !g.sur_tch) {
        if (!g.tch_tn) {
            int tn_tpu = calypso_bsp_fenetre_tn();
            if (tn_tpu >= 1 && tn_tpu <= 7) {
                g.tch_tn = tn_tpu;
                printf("  [montant] TCH: task %u posted at fn=%u without announcement (calypso_tch_cfg): "
                       "slot TS%d read from the TPU window\n", t, fn, tn_tpu);
            } else {
                if (!sans_annonce_dit) {
                    sans_annonce_dit = true;
                    printf("  [montant] TCH: task %u posted at fn=%u without bridge announcement "
                           "(calypso_tch_cfg): unknown slot (TPU %d), BSP unchanged\n", t, fn, tn_tpu);
                }
                return;
            }
        }
        sans_annonce_dit = false;
        printf("  [montant] TCH: the firmware posts task %u at fn=%u, BSP switches to TS%d (TSC=%d)\n",
               t, fn, g.tch_tn, g.tch_tsc);
        fflush(stdout);
        calypso_bsp_set_dedie(g.tch_tn, 2 /* BSP_DEDIE_TCH */, 0);
        g.sur_tch = true;
        g.dedie_arme = true;
        return;
    }
    /* TI FIRMWARE: ALLC AFTER THE TCH IS NOT NECESSARILY THE SDCCH. */
    const int ti = calypso_bsp_firmware_ti();
    static bool attente_ul; static uint32_t attente_fn;
    if (tache_bloc && g.sur_tch) {
        if (!ti) {
            revenir_sdcch("the firmware went back to the SDCCH (ALLC task)", fn);
        } else {
            g.sur_tch = false;
            g.dedie_arme = false;
            calypso_bsp_set_dedie(0, 0xFF, 0);
            attente_ul = g.sd_valide;
            attente_fn = fn;
            printf("  [montant] TI firmware: ALLC task after the TCH at fn=%u: BSP returned to TS0, back to the SDCCH "
                   "only on an uplink task%s\n", fn, g.sd_valide ? "" : " (no known SDCCH)");
            fflush(stdout);
        }
        return;
    }
    if (attente_ul) {
        uint16_t u = api_ram[(API_W_PAGE(pg) + WP_D_TASK_U) / 2] & 0x7fffu;
        if (u) {
            attente_ul = false;
            revenir_sdcch("TI firmware: uplink task after the TCH (assignment failure)", fn);
        } else if ((uint32_t)(fn - attente_fn) > 102u) {
            attente_ul = false;
            printf("  [montant] TI firmware: no uplink task 102 frames after the TCH (fn=%u): idle\n", fn);
        }
    }
}

/* a_fd PROBE: DOWNLINK FACCH ON THE TCH. */
static void noter_dl(uint32_t fn, uint8_t type, uint16_t etat, uint16_t err,
                     const uint8_t *data, int n)
{
    static FILE *f;
    static unsigned nrec;
    static uint32_t fn_prec;
    if (!f || (uint32_t)(fn - fn_prec) > 500u) {
        if (f) fclose(f);
        f = fopen("/dev/shm/calypso_add_dl.bin", "wb");
        nrec = 0;
    }
    fn_prec = fn;
    if (!f || nrec >= 8000) return;
    uint8_t r[48];
    memset(r, 0, sizeof r);
    memcpy(r, &fn, 4);
    r[4] = type; r[5] = (uint8_t)n;
    memcpy(r + 6, &etat, 2);
    memcpy(r + 8, &err, 2);
    memcpy(r + 12, data, n > 36 ? 36 : n);
    fwrite(r, 1, sizeof r, f);
    if ((++nrec % 32) == 0) fflush(f);
}

static void sonde_afd(uint16_t *api_ram, uint32_t fn)
{
    static int sonde = -1;
    static uint16_t prec;
    static unsigned long ok, ko;
    if (sonde < 0) {
        const char *e = calypso_getenv("MONTANT_AFD");
        sonde = (e && *e == '0') ? 0 : 1;
    }
    if (!sonde || !g.sur_tch) {
        return;
    }
    uint16_t etat = api_ram[(API_NDB + NDB_A_FD) / 2];
    if ((etat & B_BLUD) && etat != prec) {
        const uint8_t *d = (const uint8_t *)api_ram + API_NDB + NDB_A_FD + 6;
        uint16_t mode = api_ram[(API_NDB + NDB_D_TCH_MODE) / 2];
        bool fire = (etat & 0x0040) != 0;          /* B_FIRE1 */
        if (fire) ko++; else ok++;
        noter_dl(fn, 1, etat, api_ram[(API_NDB + NDB_A_FD) / 2 + 2], d, 23);
        if ((ok + ko) <= 60 || ((ok + ko) % 50) == 0) {
            printf("  [a_fd] fn=%u fn%%13=%u state=%04x BLUD=1 FIRE=%d d_tch_mode=%04x "
                   "L2=%02x %02x %02x %02x | ok=%lu ko=%lu\n",
                   fn, fn % 13u, etat, fire ? 1 : 0, mode, d[0], d[1], d[2], d[3], ok, ko);
        }
    }
    prec = etat;
}

/* a_dd PROBE: DOWNLINK SPEECH ON THE TCH. */
static void sonde_add(uint16_t *api_ram, uint32_t fn)
{
    static int sonde = -1;
    static uint16_t prec;
    static unsigned long vues, ko, bfi;
    static uint32_t fn_dernier;
    if (sonde < 0) {
        const char *e = calypso_getenv("MONTANT_ADD");
        sonde = (e && *e == '0') ? 0 : 1;
    }
    if (!sonde || !g.sur_tch) {
        return;
    }
    uint16_t etat = api_ram[(API_NDB + NDB_A_DD_0) / 2];
    if ((etat & B_BLUD) && etat != prec) {
        bool fire = (etat & 0x0040) != 0;
        bool mauvaise = (etat & 0x0004) != 0;      /* B_BFI */
        uint16_t erreurs = api_ram[(API_NDB + NDB_A_DD_0) / 2 + 2];
        {
            const uint16_t *w = &api_ram[(API_NDB + NDB_A_DD_0) / 2];
            uint8_t fr[FR_BYTES];
            for (int k = 0; k < FR_BYTES; k += 2) {       /* high byte first, like prendre_ul */
                fr[k] = (uint8_t)(w[3 + k / 2] >> 8);
                if (k + 1 < FR_BYTES) fr[k + 1] = (uint8_t)(w[3 + k / 2] & 0xff);
            }
            parole_ti_vers_fr(fr);
            noter_dl(fn, 0, etat, erreurs, fr, FR_BYTES);
        }
        vues++;
        if (fire) ko++;
        if (mauvaise) bfi++;
        if (vues <= 20 || vues % 100 == 0) {
            printf("  [a_dd] fn=%u state=%04x FIRE=%d BFI=%d err=%u (gap %u frames) | seen=%lu ko=%lu bfi=%lu\n",
                   fn, etat, fire ? 1 : 0, mauvaise ? 1 : 0, erreurs, fn - fn_dernier, vues, ko, bfi);
        }
        fn_dernier = fn;
    }
    prec = etat;
}

bool montant_sur_tch(void)
{
    return g.sur_tch;
}

/* Timeslot the firmware transmits on: the TCH TS announced by the side-band (kind 2/3) until it is
 * released, 0 otherwise (SDCCH/4 on TS0, RACH). */
int montant_tn_dedie(void)
{
    return g_tn_tch_sb;
}

void tx_rach_vers_air(uint8_t ra, uint8_t bsic, uint32_t tick);   /* pont.c */

static void publier_rach(uint8_t ra, uint8_t bsic, uint32_t fn)
{
    tx_rach_vers_air(ra, bsic, fn);
    static int fd = -2;
    static uint32_t seq;
    if (fd == -2) {
        fd = sb_ouvrir(SHM_RACH, REC_RACH);
    }
    uint8_t buf[REC_RACH];
    memset(buf, 0, sizeof(buf));
    seq++;
    memcpy(buf + 0, &seq, 4);
    buf[4] = ra;
    buf[5] = bsic;
    memcpy(buf + 8, &fn, 4);
    sb_ecrire(fd, buf, sizeof(buf), 0);
    g.sdcch_a_dernier = false;
    if (g.rach++ < (unsigned long)journal())
        printf("  [montant] RACH ra=0x%02x bsic=%u fn=%u -> %s\n", ra, bsic, fn, SHM_RACH);
}

/* ── THE Kc: THE BRIDGE CAN NEITHER CIPHER NOR DECIPHER WITHOUT IT ───────── */
#define KC_RECLEN        32
#define KC_PUBLIER_TOUTES 22   /* frames between two polls, like grgsm */
#define KC_GRACE_CLAIR    5    /* cf. */

/* Raised by montant_canal_libere(): the next poll must publish the return to clear WITHOUT waiting
 * for the grace period. */
static bool g_kc_liberer;

static void publier_kc(uint16_t *api_ram)
{
    static int actif = -1, fd = -1, tick, clair_en_attente;
    static uint32_t seq;
    static uint8_t dernier[KC_RECLEN];
    static bool a_dernier;

    if (actif < 0) {
        const char *e = calypso_getenv("MONTANT_KC");
        actif = (e && *e == '0') ? 0 : 1;
    }
    if (!actif) {
        return;
    }
    uint16_t mode = api_ram[(API_NDB + NDB_D_A5MODE) / 2];
    uint8_t mode_algo = (mode >= 1 && mode <= 3) ? (uint8_t)mode : 0;
    bool bascule = (a_dernier && mode_algo != dernier[4]) || g_kc_liberer;
    if (!bascule && ++tick < KC_PUBLIER_TOUTES) {
        return;
    }
    tick = 0;
    const uint16_t *kw = &api_ram[(API_NDB + NDB_A_KC) / 2];
    uint8_t rec[KC_RECLEN] = {0};
    bool nul = true;
    for (int i = 0; i < 4; i++) {
        rec[6 + 6 - 2 * i] = (uint8_t)(kw[i] >> 8);
        rec[6 + 7 - 2 * i] = (uint8_t)(kw[i] & 0xFF);
    }
    for (int i = 6; i < 14; i++) {
        if (rec[i]) {
            nul = false;
        }
    }
    uint8_t algo = (mode >= 1 && mode <= 3 && !nul) ? (uint8_t)mode : 0;
    if (!algo) {
        memset(rec + 6, 0, 8);
    }
    rec[4] = algo;
    rec[5] = algo ? 8 : 0;
    rec[14] = 0xFF;

    if (a_dernier && !memcmp(dernier + 4, rec + 4, KC_RECLEN - 4)) {
        clair_en_attente = 0;
        g_kc_liberer = false;
        return;
    }
    if (!algo && a_dernier && dernier[4] && !g_kc_liberer &&
        ++clair_en_attente < KC_GRACE_CLAIR) {
        return;   /* ciphered -> clear: wait, the Kc may come back */
    }
    clair_en_attente = 0;
    g_kc_liberer = false;

    if (fd < 0 && (fd = open(SHM_KC, O_WRONLY | O_CREAT, 0644)) < 0) {
        actif = 0;
        return;
    }
    seq++;
    memcpy(rec, &seq, 4);
    if (pwrite(fd, rec, sizeof rec, 0) != (ssize_t)sizeof rec) {
        close(fd); fd = -1; seq--;
        return;
    }
    memcpy(dernier, rec, sizeof rec);
    a_dernier = true;
    if (algo) {
        printf("  [montant] ciphering A5/%u: Kc published to %s (seq=%u)\n",
               algo, SHM_KC, seq);
    } else {
        printf("  [montant] back to clear (seq=%u)\n", seq);
    }
    fflush(stdout);
}

void calypso_bsp_set_dedie_ti(int actif);   /* calypso_bsp.c */
static bool g_ti_dedie;

/* DOWNLINK FACCH PROSTHESIS (TI firmware). */
static void prothese_parole_dl(uint16_t *api_ram, const uint8_t fr[FR_BYTES], int ne, uint32_t e)
{
    static unsigned n_ok;
    int mode = calypso_reglage("CALYPSO_PROTHESE_PAROLE_DL", 1);
    if (!mode) return;
    uint16_t *dd = &api_ram[(API_NDB + NDB_A_DD_0) / 2];
    if (mode == 1 && (dd[0] & B_BLUD) && !(dd[0] & 0x0004)) return;   /* the ROM already has it good */
    uint8_t canon[FR_BYTES], ti[FR_BYTES + 1];
    memset(canon, 0, sizeof canon);
    for (int i = 0; i < 260; i++)                   /* gsm_to_canon: the leading 0xd nibble is skipped */
        mettre_bit_msb(canon, i, bit_msb(fr, i + 4));
    memset(ti, 0, sizeof ti);
    for (int i = 0; i < 260; i++) {                 /* ti_fr_from_canon */
        int si = i >= 182 ? i + 4 : i;
        mettre_bit_msb(ti, si, bit_msb(canon, gsm610_bitorder[i]));
    }
    dd[0] = (uint16_t)((dd[0] & ~0x0044u) | B_BLUD);   /* block present, neither FIRE nor BFI */
    dd[2] = (uint16_t)ne;
    for (int k = 0; k < FR_BYTES; k += 2)              /* high byte first, like sonde_add */
        dd[3 + k / 2] = (uint16_t)((ti[k] << 8) | (k + 1 < FR_BYTES ? ti[k + 1] : 0));
    if (n_ok++ < 40 || n_ok % 500 == 0)
        printf("  [parole-dl] fn=%u: BTS FR frame placed in a_dd (%d err) [%u]\n", e, ne, n_ok);
}

/* [2026-12-16] THE KEY OF A CIPHERED TCH/F (an instance on the TI ROM, A5/1 network): the bursts
 * calypso_bsp_tch_burst hands over are the ones of the air, still ciphered; the prosthesis below
 * decoded them as clear, and under A5/1 neither the FACCH (the UA of the assignment: "Assignment
 * Failure") nor the speech ever passed. d_a5mode and a_kc as the firmware sets them for its dedicated
 * channel (same layout as suivre_cle_tchh); d_a5mode 0 = a clear call: no keystream. */
static uint8_t g_cle_tchf[8];
static int g_cle_tchf_algo;

static void suivre_cle_tchf(const uint16_t *api_ram)
{
    if (!g_ti_dedie) {
        g_cle_tchf_algo = 0;   /* new connection: a new Kc will come */
        return;
    }
    uint16_t mode = api_ram[(API_NDB + NDB_D_A5MODE) / 2];
    /* d_a5mode drops to 0 for a few frames around a channel change (seen on the TS1 -> TS2
     * assignment): keep the key for as long as the dedicated connection holds. */
    if (mode < 1 || mode > 3) return;
    const uint16_t *kw = &api_ram[(API_NDB + NDB_A_KC) / 2];
    uint8_t k8[8];
    bool nul = true;
    for (int i = 0; i < 4; i++) {
        k8[6 - 2 * i] = (uint8_t)(kw[i] >> 8);
        k8[7 - 2 * i] = (uint8_t)(kw[i] & 0xFF);
    }
    for (int i = 0; i < 8; i++) {
        if (k8[i]) nul = false;
    }
    if (!nul) {
        if (g_cle_tchf_algo != mode || memcmp(g_cle_tchf, k8, sizeof k8))
            printf("  [cle-tchf] A5/%u key %02x%02x%02x%02x%02x%02x%02x%02x\n", mode,
                   k8[0], k8[1], k8[2], k8[3], k8[4], k8[5], k8[6], k8[7]);
        memcpy(g_cle_tchf, k8, sizeof g_cle_tchf);
        g_cle_tchf_algo = mode;
    }
}

static void prothese_facch_dl(uint16_t *api_ram)
{
    static uint32_t deja = 0xffffffffu;
    static unsigned n_ok;
    uint32_t e;
    if (!calypso_reglage("CALYPSO_PROTHESE_FACCH_DL", 1) || !g_ti_dedie) return;
    if (!calypso_bsp_tch_dernier_fn(&e) || e == deja) return;
    deja = e;
    if (e % 26u == 12u || e % 26u == 25u || (e % 13u) % 4u != 3u) return;
    uint32_t seq[8]; int n = 0;
    for (uint32_t f = e; n < 8; f--) {
        if (f % 26u == 12u || f % 26u == 25u) continue;
        seq[7 - n++] = f;
    }
    sbit_t soft[8 * 116];
    for (int k = 0; k < 8; k++) {
        uint8_t b[148];
        if (!calypso_bsp_tch_burst(seq[k], b)) return;
        if (g_cle_tchf_algo) {
            ubit_t ks[114];
            if (osmo_a5(g_cle_tchf_algo, g_cle_tchf, seq[k], ks, NULL) < 0) return;
            for (int j = 0; j < 57; j++) {      /* pont/gsm.py a5_xor */
                b[3 + j]  ^= ks[j];
                b[88 + j] ^= ks[57 + j];
            }
        }
        for (int j = 0; j < 58; j++) {
            soft[k * 116 + j]      = b[3 + j]  ? -127 : 127;
            soft[k * 116 + 58 + j] = b[87 + j] ? -127 : 127;
        }
    }
    uint8_t l2[33]; int ne = 0, nb = 0;
    int rc = gsm0503_tch_fr_decode(l2, soft, 1, 0, &ne, &nb);
    {
        static unsigned n_bloc, n_23, n_33;
        n_bloc++; n_23 += rc == 23; n_33 += rc == FR_BYTES;
        if (n_bloc % 200 == 0)
            printf("  [tchf-dl] %u blocks: %u FACCH, %u speech (A5/%d)\n", n_bloc, n_23, n_33, g_cle_tchf_algo);
    }
    if (rc == FR_BYTES) { prothese_parole_dl(api_ram, l2, ne, e); return; }
    if (rc != 23) return;
    uint16_t *fd = &api_ram[(API_NDB + NDB_A_FD) / 2];
    fd[0] = B_BLUD;                 /* block present, B_FIRE1/B_FIRE0 at 0: CRC good */
    fd[2] = (uint16_t)ne;
    for (int k = 0; k < 12; k++)
        fd[3 + k] = (uint16_t)(l2[2 * k] | (2 * k + 1 < 23 ? l2[2 * k + 1] << 8 : 0));
    if (n_ok++ < 40 || n_ok % 100 == 0)
        printf("  [facch-dl] fn=%u: BTS FACCH placed in a_fd (%02x %02x %02x %02x, %d err) [%u]\n",
               e, l2[0], l2[1], l2[2], l2[3], ne, n_ok);
    fflush(stdout);
}

/* DOWNLINK FACCH/H PROSTHESIS (osmocom firmware, TCH/H). */
static int facchh_decoder(uint8_t b6[6][148], const uint32_t fns[6], int algo,
                          const uint8_t key[8], uint8_t out[GSM_MACBLOCK_LEN + 10], int *ne)
{
    sbit_t soft[8 * 116];
    memset(soft, 0, sizeof soft);
    for (int k = 0; k < 6; k++) {
        uint8_t b[148];
        memcpy(b, b6[k], sizeof b);
        if (algo) {
            ubit_t ks[114];
            if (osmo_a5(algo, key, fns[k], ks, NULL) < 0) return -1;
            for (int j = 0; j < 57; j++) {      /* pont/gsm.py a5_xor */
                b[3 + j]  ^= ks[j];
                b[88 + j] ^= ks[57 + j];
            }
        }
        for (int j = 0; j < 58; j++) {          /* pont/gsm.py coded_from_burst */
            soft[k * 116 + j]      = b[3 + j]  ? -127 : 127;
            soft[k * 116 + 58 + j] = b[87 + j] ? -127 : 127;
        }
    }
    int nb = 0;
    return gsm0503_tch_hr_decode2(out, soft, 0, ne, &nb);
}

static uint8_t g_cle_tchh[8];
static int g_cle_tchh_algo;

static void suivre_cle_tchh(const uint16_t *api_ram)
{
    if (!g.tch_demi) {
        g_cle_tchh_algo = 0;   /* new connection: a new Kc will come */
        return;
    }
    uint16_t mode = api_ram[(API_NDB + NDB_D_A5MODE) / 2];
    const uint16_t *kw = &api_ram[(API_NDB + NDB_A_KC) / 2];
    if (mode < 1 || mode > 3) return;
    uint8_t k8[8];
    bool nul = true;
    for (int i = 0; i < 4; i++) {           /* same layout as publier_kc */
        k8[6 - 2 * i] = (uint8_t)(kw[i] >> 8);
        k8[7 - 2 * i] = (uint8_t)(kw[i] & 0xFF);
    }
    for (int i = 0; i < 8; i++) {
        if (k8[i]) nul = false;
    }
    if (!nul) {
        memcpy(g_cle_tchh, k8, sizeof g_cle_tchh);
        g_cle_tchh_algo = mode;
    }
}

static void prothese_facchh_dl(uint16_t *api_ram)
{
    static uint32_t deja = 0xffffffffu;
    static unsigned n_ok, n_ko;
    const uint8_t *cle = g_cle_tchh;
    int cle_algo = g_cle_tchh_algo;
    if (!g.tch_demi) return;
    uint32_t e;
    if (!calypso_reglage("CALYPSO_PROTHESE_FACCHH_DL", 1)) return;
    if (!calypso_bsp_tch_dernier_fn(&e) || e == deja) return;
    deja = e;
    unsigned t = e % 26u;
    if (t == 12u || t == 25u) return;
    unsigned t_norm = (t + 26u - (unsigned)g.tch_demi_ss) % 26u;
    if (t_norm != 15u && t_norm != 23u && t_norm != 6u) return;
    uint32_t fns[6];
    uint8_t b6[6][148];
    int n = 0;
    for (uint32_t f = e; n < 6; f--) {
        unsigned m = f % 26u;
        if (m == 12u || m == 25u) continue;
        unsigned p = m < 12u ? m : m - 13u;
        if ((int)(p % 2u) != g.tch_demi_ss) continue;
        fns[5 - n++] = f;
    }
    for (int k = 0; k < 6; k++) {
        if (!calypso_bsp_tch_burst(fns[k], b6[k])) return;
    }
    uint8_t l2[GSM_MACBLOCK_LEN + 10];
    int ne = 0, rc = -1;
    bool chiffre = false;
    if (cle_algo) {
        rc = facchh_decoder(b6, fns, cle_algo, cle, l2, &ne);
        chiffre = (rc == GSM_MACBLOCK_LEN);
    }
    if (rc != GSM_MACBLOCK_LEN) rc = facchh_decoder(b6, fns, 0, cle, l2, &ne);
    if (rc != GSM_MACBLOCK_LEN) {
        if (rc != 14 && (n_ko++ < 20 || n_ko % 500 == 0)) {
            printf("  [facchh-dl] fn=%u SS=%d: no FACCH/H (rc=%d, A5/%d %s) [%u]\n",
                   e, g.tch_demi_ss, rc, cle_algo, cle_algo ? "then clear" : "absent", n_ko);
            fflush(stdout);
        }
        return;
    }
    uint16_t *fd = &api_ram[(API_NDB + NDB_A_FD) / 2];
    if ((fd[0] & B_BLUD) && !(fd[0] & 0x0060u)) return;   /* the ROM already posted a good one */
    fd[0] = B_BLUD;                 /* block present, B_FIRE1/B_FIRE0 at 0: CRC good */
    fd[2] = (uint16_t)ne;
    for (int k = 0; k < 12; k++)
        fd[3 + k] = (uint16_t)(l2[2 * k] | (2 * k + 1 < GSM_MACBLOCK_LEN ? l2[2 * k + 1] << 8 : 0));
    if (n_ok++ < 40 || n_ok % 100 == 0)
        printf("  [facchh-dl] fn=%u SS=%d: BTS FACCH/H placed in a_fd (%02x %02x %02x %02x, %d err, %s) [%u]\n",
               e, g.tch_demi_ss, l2[0], l2[1], l2[2], l2[3], ne, chiffre ? "deciphered" : "clear", n_ok);
    fflush(stdout);
}

/* DOWNLINK SACCH/TH PROSTHESIS (osmocom firmware, TCH/H). */
static void prothese_sacchth_dl(uint16_t *api_ram)
{
    static uint32_t deja = 0xffffffffu;
    static unsigned n_ok, n_ko;
    uint32_t e;
    if (!g.tch_demi || !calypso_reglage("CALYPSO_PROTHESE_SACCHTH_DL", 1)) return;
    if (!g.tch_tn || !calypso_bsp_tch_dernier_fn(&e) || e == deja) return;
    deja = e;
    unsigned base = (12u + 26u * ((unsigned)g.tch_tn / 2u) + 13u * (unsigned)g.tch_demi_ss) % 104u;
    if (e % 104u != (base + 78u) % 104u) return;
    sbit_t soft[4 * 116];
    for (int k = 0; k < 4; k++) {
        uint32_t f = e - 26u * (uint32_t)(3 - k);
        uint8_t b[148];
        if (!calypso_bsp_tch_burst(f, b)) return;
        if (g_cle_tchh_algo) {
            ubit_t ks[114];
            if (osmo_a5(g_cle_tchh_algo, g_cle_tchh, f, ks, NULL) < 0) return;
            for (int j = 0; j < 57; j++) {      /* pont/gsm.py a5_xor */
                b[3 + j]  ^= ks[j];
                b[88 + j] ^= ks[57 + j];
            }
        }
        for (int j = 0; j < 58; j++) {          /* pont/gsm.py coded_from_burst */
            soft[k * 116 + j]      = b[3 + j]  ? -127 : 127;
            soft[k * 116 + 58 + j] = b[87 + j] ? -127 : 127;
        }
    }
    uint8_t l2[GSM_MACBLOCK_LEN];
    int ne = 0, nb = 0;
    if (gsm0503_xcch_decode(l2, soft, &ne, &nb) != 0) {
        if (n_ko++ < 20 || n_ko % 200 == 0) {
            printf("  [sacchth-dl] fn=%u TS%d SS=%d: SACCH/TH unreadable (A5/%d) [%u]\n",
                   e, g.tch_tn, g.tch_demi_ss, g_cle_tchh_algo, n_ko);
            fflush(stdout);
        }
        return;
    }
    uint16_t *cd = &api_ram[(API_NDB + NDB_A_CD) / 2];
    if ((cd[0] & B_BLUD) && !(cd[0] & 0x0060u)) return;   /* the ROM already posted a good one */
    cd[0] = B_BLUD;                 /* block present, B_FIRE1/B_FIRE0 at 0: CRC good */
    cd[2] = (uint16_t)ne;
    for (int k = 0; k < 12; k++)
        cd[3 + k] = (uint16_t)(l2[2 * k] | (2 * k + 1 < GSM_MACBLOCK_LEN ? l2[2 * k + 1] << 8 : 0));
    if (n_ok++ < 20 || n_ok % 100 == 0)
        printf("  [sacchth-dl] fn=%u TS%d SS=%d: BTS SACCH/TH placed in a_cd (%02x %02x %02x %02x, %d err) [%u]\n",
               e, g.tch_tn, g.tch_demi_ss, l2[0], l2[1], l2[2], l2[3], ne, n_ok);
    fflush(stdout);
}

/* THE TCH OF THE TI FIRMWARE, TOLD TO THE BRIDGE. The bridge codes the uplink TCH of a Magnetite
 * that is not the bench mobile (pont/annexes.py) and arms it on the ASSIGNMENT COMMAND it reads on
 * the SDCCH; under A5 that message is ciphered, the bridge does not read it, nobody coded the SABM
 * and the call ended in "Assignment Failure". This DSP reads it deciphered (a_cd): the timeslot and
 * the training sequence go to SHM_TCH_FW when the firmware posts its first TCH task, tn = 0 when
 * it leaves the TCH. */
static void annoncer_tch_firmware(void)
{
    static int fd = -1; static uint32_t seq; static bool prec;
    if (g.sur_tch == prec) return;
    prec = g.sur_tch;
    if (!calypso_bsp_firmware_ti()) return;
    if (fd < 0 && (fd = open(SHM_TCH_FW, O_WRONLY | O_CREAT, 0644)) < 0) return;
    uint8_t rec[16] = { 0 };
    if (!seq) seq = (uint32_t)time(NULL) & 0x3fffffffu;   /* a restart never repeats the last one */
    seq++;
    memcpy(rec, &seq, 4);
    rec[4] = g.sur_tch ? (uint8_t)g.tch_tn : 0;
    rec[5] = (uint8_t)g.tch_tsc;
    if (pwrite(fd, rec, sizeof rec, 0) != (ssize_t)sizeof rec) { close(fd); fd = -1; }
}

/* VOICE BY THE HOST: NO ROM CODEC (CALYPSO_TI_VOCODEUR_OFF, PONT_VOIX_HOTE=1 by default).
 * Magnetite only (the TI firmware, PONT_RESET_FW_TI), and only on its traffic channel: the other
 * modes, VSP included, keep their vocoder; and off the TCH the shared RAM is not the TI L1's
 * (the OsmocomBB DSP dump uses it as its buffer: a word with bit 7 would lose it).
 * B_VOCODER_ON is cleared from d_ctrl_tch on BOTH W pages, and montant_avant_trame() does it again
 * just before the frame interrupt: the ROM must never see the bit come and go. It initialises its
 * speech encoder once per TCH, at the first frame (0:bcd3 raises the request, bit 0 of 0x3fbf);
 * a frame with the vocoder off consumes the request without initialising anything (0:e68d), and a
 * later frame with the vocoder on then runs the encoder on pointers left at 0 (1:e10f: ar4, ar5
 * from 0x4a73, 0x4a74): it writes over the memory-mapped registers, ST0 and ST1 included, and the
 * DSP ends up executing zeros. Clearing the bit on the page of the tick only, after the DSP had
 * run, let the ROM see 0x0091 on one frame and 0x0011 on the next. */
static void vocodeur_off(uint16_t *api_ram, uint32_t fn)
{
    static int defaut = -1;
    if (defaut < 0) { const char *e = calypso_getenv("PONT_VOIX_HOTE"); defaut = (e && *e == '1'); }
    if (!g.sur_tch || !calypso_bsp_firmware_ti() || !calypso_reglage("CALYPSO_TI_VOCODEUR_OFF", defaut)) return;
    for (unsigned p = 0; p < 2; p++) {
        uint16_t *ctrl = &api_ram[(API_W_PAGE(p) + 0x12u) / 2];   /* d_ctrl_tch, word 9 of the W page */
        if (*ctrl & 0x0080) {
            static unsigned n_voc;
            *ctrl &= (uint16_t)~0x0080u;
            if (n_voc++ == 0) {
                printf("  [vocodeur-off] tick=%u: B_VOCODER_ON cleared from d_ctrl_tch (voice by the host) -> %04x\n", fn, *ctrl);
                fflush(stdout);
            }
        }
    }
}

/* Just before the frame interrupt reaches the DSP: what the ROM must not read in the page it is
 * about to take (the firmware fills the other one meanwhile). */
/* CALYPSO_PONT_PAGES=<n>: the pages as the DSP finds them, for the first n frames (and again after
 * a frame number that goes back): what the ARM posted (W page named by d_dsp_page) and what the R
 * pages hold. Words: 0800h W0, 0814h W1, 0828h R0, 083Ch R1, 08D4h d_dsp_page. */
static void pages_dire(const uint16_t *a, uint32_t fn)
{
    static long n = -1; static long dits; static uint32_t fn_av;
    if (n < 0) { const char *e = calypso_getenv("CALYPSO_PONT_PAGES"); n = (e && *e) ? atol(e) : 0; }
    if (!n) return;
    if (fn < fn_av) dits = 0;
    fn_av = fn;
    unsigned pg = a[0xd4], p = pg & 1;
    if (dits >= n || !(pg & 2)) return;      /* only the frames where the ARM posted a page (B_GSM_TASK) */
    dits++;
    const uint16_t *w = &a[p ? 0x14 : 0], *r0 = &a[0x28], *r1 = &a[0x3c];
    printf("  [pages] fn=%u pg=%04x W%u d=%x bd=%x u=%x md=%x dbg=%04x ra=%x afc=%04x | R0 d=%x md=%x dbg=%04x demod=%04x,%04x,%04x,%04x pm=%x,%x | R1 d=%x md=%x dbg=%04x demod=%04x,%04x,%04x,%04x pm=%x,%x\n",
           fn, pg, p, w[0], w[1], w[2], w[4], w[6], w[7], w[15],
           r0[0], r0[4], r0[6], r0[8], r0[9], r0[10], r0[11], r0[12], r0[13],
           r1[0], r1[4], r1[6], r1[8], r1[9], r1[10], r1[11], r1[12], r1[13]);
}

void montant_avant_trame(uint16_t *api_ram, uint32_t fn)
{
    vocodeur_off(api_ram, fn);
    pages_dire(api_ram, fn);
}

void montant_scruter(uint16_t *api_ram, uint32_t fn, unsigned page)
{
    static int coupe = -1;
    if (coupe < 0) {
        const char *e = calypso_getenv("MONTANT");
        coupe = (e && *e == '0') ? 1 : 0;
    }
    if (coupe || !api_ram) {
        return;
    }

    /* Which W page carries the tasks? */
    uint16_t v_page = api_ram[(API_NDB + NDB_D_DSP_PAGE) / 2];
    bool taches = (v_page & B_GSM_TASK) != 0;
    unsigned pg = taches ? ((v_page & B_GSM_PAGE) ? 1u : 0u) : (page & 1u);

    {
        static uint16_t a5_prec = 0xffff, kc_prec[4];
        uint16_t a5 = api_ram[(API_NDB + 0x1ce) / 2];
        const uint16_t *kc = &api_ram[(API_NDB + 0x2ce) / 2];
        if (a5 != a5_prec || memcmp(kc, kc_prec, sizeof kc_prec)) {
            printf("  [a5-arm] tick=%u d_a5mode=%u a_kc=%04x %04x %04x %04x%s\n", fn, a5, kc[0], kc[1], kc[2], kc[3],
                   g.sur_tch ? "  (BSP on the TCH)" : "");
            fflush(stdout);
            a5_prec = a5; memcpy(kc_prec, kc, sizeof kc_prec);
        }
    }
    scruter_dcch(fn);
    scruter_tch(fn);      /* the TCH announcement by the bridge */
    suivre_tache_tch(api_ram, pg, taches, fn);   /* the switch, by the firmware */
    sonde_dfn(api_ram, pg, taches, fn);
    if (taches) calypso_bsp_dfn_observe(fn, api_ram[(API_W_PAGE(pg) + WP_D_FN) / 2], api_ram[(API_W_PAGE(pg) + WP_D_TASK_D) / 2]);
    if (taches) {   /* a_a5fn = words 12 and 13 of the W page (dsp_api.h) */
        const uint16_t *w5 = &api_ram[API_W_PAGE(pg) / 2];
        calypso_bsp_a5fn_observe(fn, w5[12], w5[13], w5[WP_D_TASK_D / 2]);
    }

    /* d_ctrl_tch of BOTH W pages around a TCH start (the 14 first ticks of each TCH, and any tick
     * where one of them carries a sync bit): which page the firmware synchronises on, against
     * the one the two corrections below patch. */
    {
        static unsigned n_tch; static bool prec;
        uint16_t c0 = api_ram[(API_W_PAGE(0) + 0x12u) / 2], c1 = api_ram[(API_W_PAGE(1) + 0x12u) / 2];
        if (g.sur_tch && !prec) n_tch = 0;
        prec = g.sur_tch;
        if ((g.sur_tch && n_tch < 14) || (taches && ((c0 | c1) & 0x0300) && n_tch < 40)) {
            n_tch++;
            printf("  [ctrl-tch] tick=%u pg=%u taches=%d tch=%d W0: task_d=%04x ctrl=%04x | W1: task_d=%04x ctrl=%04x\n", fn, pg, taches, g.sur_tch,
                   api_ram[(API_W_PAGE(0) + WP_D_TASK_D) / 2], c0, api_ram[(API_W_PAGE(1) + WP_D_TASK_D) / 2], c1);
            fflush(stdout);
        }
    }
    /* B_SYNC_TCH_DL FOR THE TI L1. */
    {
        /* n = 1: on the page carrying bit 8; n > 1: on the (n-1)-th following task page (shifts the
         * phase). */
        int sync_dl = calypso_reglage("CALYPSO_TI_SYNC_DL", 1);   /* live, /dev/shm/calypso_reglages */
        static int attente = -1;
        static bool fait_tch;   /* once per TCH */
        uint16_t *ctrl = &api_ram[(API_W_PAGE(pg) + 0x12u) / 2];   /* d_ctrl_tch, word 9 of the W page */
        uint16_t td = api_ram[(API_W_PAGE(pg) + WP_D_TASK_D) / 2] & 0x7fffu;
        if (!g.sur_tch) { fait_tch = false; attente = -1; }   /* a countdown does not outlive its TCH */
        /* Only on a traffic channel (the firmware's TCH task seen, suivre_tache_tch above): elsewhere
         * the shared RAM is not the TI L1's, e.g. the OsmocomBB DSP dump uses it as its buffer, and
         * a word of the ROM with bit 8 got bit 9 (0x2cf7d: 11cc -> 13cc). */
        if (sync_dl > 0 && taches && g.sur_tch) {
            /* ALSO ON THE FIRST TCH TASK: the TI L1 may set d_ctrl_tch=0x0091 (without bit 8) from
             * the first TCH page on, so bit 8 alone is not a reliable trigger. */
            if ((*ctrl & 0x0100) && !(*ctrl & 0x0200)) attente = sync_dl - 1;
            else if (td == TCHT_DSP_TASK && !fait_tch && !(*ctrl & 0x0200)) { attente = sync_dl - 1; fait_tch = true; }
            else if (attente > 0) attente--;
            if (attente == 0) {
                *ctrl |= 0x0200;
                printf("  [sync-dl] tick=%u page W%u: d_ctrl_tch |= B_SYNC_TCH_DL -> %04x (setting %d)\n", fn, pg, *ctrl, sync_dl);
                fflush(stdout);
                attente = -1;
            }
        }
    }
    vocodeur_off(api_ram, fn);   /* voice by the host: no ROM codec */
    suivre_cle_tchf(api_ram);
    prothese_facch_dl(api_ram);
    suivre_cle_tchh(api_ram);
    prothese_facchh_dl(api_ram);  /* TCH/H, osmocom firmware */
    prothese_sacchth_dl(api_ram);

    {
        uint16_t md0 = api_ram[(API_W_PAGE(0) + WP_D_TASK_MD) / 2] & 0xff;
        uint16_t md1 = api_ram[(API_W_PAGE(1) + WP_D_TASK_MD) / 2] & 0xff;
        bool cherche_synchro = (md0 == FB_DSP_TASK || md0 == SB_DSP_TASK ||
                                md1 == FB_DSP_TASK || md1 == SB_DSP_TASK);
        static int fb_libere = -1;
        if (fb_libere < 0) { const char *e = calypso_getenv("MONTANT_TI_FB_LIBERE"); fb_libere = (e && *e == '1'); }
        const int ti_fb = calypso_bsp_firmware_ti() && !fb_libere;
        if (g.dedie_arme && cherche_synchro && ti_fb && g_ti_dedie) {
            static unsigned n_v;
            if (n_v++ < 5 || n_v % 200 == 0)
                printf("  [montant] %s task posted in dedicated mode (TI neighbour monitoring): channel kept [%u]\n",
                       (md0 == FB_DSP_TASK || md1 == FB_DSP_TASK) ? "FB" : "SB", n_v);
        } else
        if (g.dedie_arme && cherche_synchro) {
            printf("  [montant] %s task posted: the mobile is searching for sync, "
                   "dedicated channel released (TS0 returned to FCCH/SCH)\n",
                   (md0 == FB_DSP_TASK || md1 == FB_DSP_TASK) ? "FB" : "SB");
            g.dedie_arme = false;
            g.sur_tch = false;
            g.sd_valide = false;
            if (calypso_bsp_firmware_ti()) g.tch_tn = 0;   /* announcement read in a_cd: one channel only */
            calypso_bsp_set_dedie(0, 0xFF, 0);
            montant_canal_libere();
        }
    }
    sonde_afd(api_ram, fn);
    sonde_add(api_ram, fn);

    {
        if ((g.dedie_arme || g_ti_dedie)) {
            static uint16_t prec;
            static unsigned long ok, ko;
            uint16_t etat = api_ram[(API_NDB + NDB_A_CD) / 2];
            /* TI dedicated mode: every block (etat != prec alone would hide consecutive FIRE KO) */
            static uint8_t d_prec[4];
            const uint8_t *d = (const uint8_t *)api_ram + API_NDB + NDB_A_CD + 6;
            bool nouveau = (etat != prec) || (g_ti_dedie && memcmp(d, d_prec, 4) != 0);
            if ((etat & B_BLUD) && nouveau) {
                memcpy(d_prec, d, 4);
                bool fire = (etat & 0x0040) != 0;
                /* TI FIRMWARE: THE ASSIGNMENT COMMAND READ WHERE THE DSP DELIVERS IT. */
                {
                    static int ass_off = -1;
                    if (ass_off < 0) { const char *e = calypso_getenv("MONTANT_TI_ASS"); ass_off = (e && *e == '0'); }
                    const int ti_ass = calypso_bsp_firmware_ti() && !ass_off;
                    if (ti_ass && !fire && d[0] == 0x03 && (d[1] & 1) == 0 && (d[2] >> 2) >= 5 && d[3] == 0x06 && d[4] == 0x2e) {
                        int tn = d[5] & 7, tsc = d[6] >> 5, saut = (d[6] >> 4) & 1;
                        bool tch = (d[5] >> 3) == 1 || (d[5] >> 4) == 1;
                        printf("  [montant] ASSIGNMENT COMMAND read in a_cd (tick %u): %s TS%d TSC=%d%s%s\n", fn,
                               (d[5] >> 3) == 1 ? "TCH/F" : (d[5] >> 4) == 1 ? "TCH/H" : "not a TCH", tn, tsc,
                               saut ? " with hopping" : "", (tch && tn) ? " -> TCH announced" : "");
                        if (tch && tn) { g.tch_tn = tn; g.tch_tsc = tsc; }
                    }
                }
                if (fire) ko++; else ok++;
                {   /* [2026-12-16] every block of the first seconds of a connection, with the BTS
                     * frame: to see whether the UA of the SABM reaches the firmware */
                    static unsigned debut; static bool etait_dedie;
                    bool dedie = g.dedie_arme || g_ti_dedie;
                    if (dedie && !etait_dedie) debut = 0;
                    etait_dedie = dedie;
                    uint32_t fb = 0;
                    if (debut++ < 40 && calypso_bsp_fn_bts_du_tick(fn, &fb))
                        printf("  [a_cd+] tick=%u fn_bts=%u p51=%u %s L2=%02x %02x %02x %02x %02x %02x\n",
                               fn, fb, fb % 51u, fire ? "FIRE KO" : "ok", d[0], d[1], d[2], d[3], d[4], d[5]);
                }
                if ((ok + ko) <= 60 || ((ok + ko) % 50) == 0) {
                    printf("  [a_cd] fn=%u p51=%u p102=%u state=%04x %s "
                           "L2=%02x %02x %02x %02x | ok=%lu ko=%lu\n",
                           fn, fn % 51u, fn % 102u, etat, fire ? "FIRE KO" : "ok",
                           d[0], d[1], d[2], d[3], ok, ko);
                }
            }
            prec = etat;
        } else {
            /* IN IDLE (BCCH/CCCH): count the blocks, show the KO. An unchanged block (empty paging)
             * is not counted twice. */
            static uint8_t d_prec[4]; static uint16_t e_prec;
            static unsigned long ok, ko;
            uint16_t etat = api_ram[(API_NDB + NDB_A_CD) / 2];
            const uint8_t *d = (const uint8_t *)api_ram + API_NDB + NDB_A_CD + 6;
            if ((etat & B_BLUD) && (etat != e_prec || memcmp(d, d_prec, 4) != 0)) {
                memcpy(d_prec, d, 4);
                bool fire = (etat & 0x0040) != 0;
                if (fire) ko++; else ok++;
                uint32_t fb = 0;
                calypso_bsp_fn_bts_du_tick(fn, &fb);
                if ((fire && (ko <= 40 || ko % 50 == 0)) || (ok + ko) % 200 == 0)
                    printf("  [a_cd-idle] tick=%u fn_bts=%u p51=%u %s L2=%02x %02x %02x %02x | ok=%lu ko=%lu\n",
                           fn, fb, fb % 51u, fire ? "FIRE KO" : "ok", d[0], d[1], d[2], d[3], ok, ko);
            }
            e_prec = etat;
        }
    }

    uint16_t *wp = &api_ram[API_W_PAGE(pg) / 2];
    uint16_t task_u  = taches ? wp[WP_D_TASK_U / 2] : 0;
    uint16_t task_ra = wp[WP_D_TASK_RA / 2];
    uint16_t d_rach  = api_ram[(API_NDB + NDB_D_RACH) / 2];

    /* DEDICATED UPLINK PROBE (Magnetite, classic BTS). */
    {
        static unsigned reste;
        static bool arme;
        uint16_t td0 = api_ram[(API_W_PAGE(0) + WP_D_TASK_D) / 2] & 0x7fffu;
        uint16_t td1 = api_ram[(API_W_PAGE(1) + WP_D_TASK_D) / 2] & 0x7fffu;
        uint16_t cu0 = api_ram[(API_NDB + NDB_A_CU) / 2];
        if (!arme && (td0 == ALLC_DSP_TASK || td1 == ALLC_DSP_TASK)) {
            arme = true;
            reste = 300;
            printf("  [ul-dedie] first ALLC task (tick %u): probing the uplink over 300 frames\n", fn);
        }
        if (reste) {
            reste--;
            printf("  [ul-dedie] tick=%u dsp_page=%04x pg=%u W0 d=%u u=%u W1 d=%u u=%u a_cu[0]=%04x\n", fn, v_page, pg,
                   td0, api_ram[(API_W_PAGE(0) + WP_D_TASK_U) / 2] & 0x7fffu,
                   td1, api_ram[(API_W_PAGE(1) + WP_D_TASK_U) / 2] & 0x7fffu, cu0);
        }
        if (arme && task_u == 0 && (cu0 & B_BLUD))
            capture_sdcch_ul(api_ram, 0, fn);
        /* Dedicated state of the TI firmware: active while an uplink task has been seen in the last
         * 102 frames. */
        /* Based on the UPLINK TASKS (d_task_u, 11/12): ALLC (24) also serves the BCCH and the CCCH
         * in idle, so it would trigger the offset in idle too. */
        static uint32_t derniere_allc;
        static bool vu_allc;
        uint16_t tu0 = api_ram[(API_W_PAGE(0) + WP_D_TASK_U) / 2] & 0x7fffu;
        uint16_t tu1 = api_ram[(API_W_PAGE(1) + WP_D_TASK_U) / 2] & 0x7fffu;
        if (tu0 || tu1) { derniere_allc = fn; vu_allc = true; }
        bool dedie = vu_allc && (uint32_t)(fn - derniere_allc) < 102u;
        if (dedie != g_ti_dedie) {
            g_ti_dedie = dedie;
            calypso_bsp_set_dedie_ti(dedie);
        }
    }

    /* RACH: the task, not the value. */
    bool tache_rach = ((task_ra & 0x7fffu) == RACH_DSP_TASK);
    bool front_valeur = false;
    if (!g.base_rach) {
        g.base_rach = true;
        g.prev_rach = d_rach;
    } else if (d_rach != g.prev_rach) {
        front_valeur = (d_rach != 0);
        g.prev_rach = d_rach;
    }
    static int front_seul = -1;
    static bool tache_avant;
    if (front_seul < 0) {
        const char *ea = calypso_getenv("MONTANT_EFFACE_TASK_RA");
        front_seul = (ea && *ea == '0');
        if (front_seul)
            printf("  [montant] RACH published on the d_task_ra edge\n");
    }
    bool nouveau_rach = !front_seul || !tache_avant || front_valeur;
    tache_avant = tache_rach;
    /* DEFERRED RACH (MONTANT_RACH_DIFFERE=N frames, Magnetite: 1 via run.sh). */
    static int differe = -1;
    static bool rach_attente;
    static uint32_t fn_attente;
    if (differe < 0) {
        const char *e = calypso_getenv("MONTANT_RACH_DIFFERE");
        differe = (e && *e) ? atoi(e) : 0;
        if (differe > 0) printf("  [montant] RACH delayed by %d frame(s): d_rach read after the d_task_ra edge\n", differe);
    }
    if (rach_attente && (uint32_t)(fn - fn_attente) >= (uint32_t)differe) {
        rach_attente = false;
        if (d_rach != 0)
            publier_rach((uint8_t)(d_rach >> 8), (uint8_t)((d_rach & 0xff) >> 2), fn_attente);
        g.prev_rach = d_rach;
    }
    if (d_rach != 0 && tache_rach && nouveau_rach &&
        (!g.rach_vu || (uint32_t)(fn - g.fn_rach) >= RACH_GARDE_TRAMES)) {
        if (differe > 0) { rach_attente = true; fn_attente = fn; }
        else publier_rach((uint8_t)(d_rach >> 8), (uint8_t)((d_rach & 0xff) >> 2), fn);
        g.prev_rach = d_rach;
        g.fn_rach = fn;
        g.rach_vu = true;
        if (g.rach <= (unsigned long)journal())
            printf("  [montant]   trigger: %s (task_ra=0x%04x d_rach=0x%04x)\n",
                   tache_rach ? "d_task_ra=RACH_DSP_TASK" : "d_rach transition",
                   task_ra, d_rach);
        static int consomme = -1;
        if (consomme < 0) {
            const char *e = calypso_getenv("MONTANT_CONSOMME_RACH");
            consomme = (e && *e == '1') ? 1 : 0;
        }
        if (consomme) {
            api_ram[(API_NDB + NDB_D_RACH) / 2] = 0;
            g.prev_rach = 0;
        }
        static int efface_ra = -1;
        if (efface_ra < 0) {
            const char *e = calypso_getenv("MONTANT_EFFACE_TASK_RA");
            efface_ra = (e && *e == '1') ? 1 : 0;
            printf("  [montant] d_task_ra %s\n", efface_ra ? "cleared before the ROM (MONTANT_EFFACE_TASK_RA=1): RACH encoded by the bridge"
                                                           : "left to the ROM: it encodes the access burst (MONTANT_EFFACE_TASK_RA=1 for the old behaviour)");
        }
        if (task_ra && efface_ra) {
            wp[WP_D_TASK_RA / 2] = 0;   /* like qosmo-dsp/calypso_trx.c:1955 */
        }
    }

    /* SDCCH / SACCH / FACCH / speech: same dispatch as the gr-gsm layer 1. */
    if (task_u != 0 && !capture_tch_ul(api_ram, task_u, fn)) {
        capture_sdcch_ul(api_ram, task_u, fn);
    }

    publier_kc(api_ram);
    annoncer_tch_firmware();
}

void montant_canal_libere(void)
{
    g.sdcch_a_dernier = false;
    g_kc_liberer = true;
}

void montant_bilan(void)
{
    if (g.rach || g.sdcch || g.facch || g.sacch || g.parole) {
        printf("  uplink published: RACH %lu, SDCCH %lu, FACCH %lu, SACCH %lu, speech %lu\n",
               g.rach, g.sdcch, g.facch, g.sacch, g.parole);
    } else {
        printf("  uplink: nothing published (no d_rach nor d_task_u seen in the API RAM)\n");
    }
}
