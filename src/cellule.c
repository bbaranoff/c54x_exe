/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
/*
 * cellule.c - cell synchronisation bursts for the DSP.
 *
 * FCCH = 148 zero bits (45.002 5.2.4). SCH = 3 tail + 39 + 64 extended training
 * sequence (45.002 5.2.5) + 39 + 3 tail; the 78 coded bits come from
 * gsm0503_sch_encode() of libosmocoding fed with sb_info (BSIC + T1'/T2/T3',
 * 44.018 9.1.30). Dummy burst: the fixed pattern of 45.002 5.2.6. Burst
 * assembly follows osmo-bts sched_lchan_fcch_sch.c and scheduler.c.
 */
#include <string.h>
#include <math.h>
#include "hw/arm/calypso/calypso_debug.h"
#include <stdlib.h>
#include <osmocom/core/bits.h>
#include <osmocom/coding/gsm0503_coding.h>
#include "calypso_gmsk.h"
#include "cellule.h"

static const uint8_t train_sb[64] = {
    1,0,1,1,1,0,0,1,0,1,1,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0,1,1,1,1,
    0,0,1,0,1,1,0,1,0,1,0,0,0,1,0,1,0,1,1,1,0,1,1,0,0,0,0,1,1,0,1,1,
};
static const uint8_t factice[148] = {
    0,0,0,
    1,1,1,1,1,0,1,1,0,1,1,1,0,1,1,0,0,0,0,0,1,0,1,0,0,1,0,0,1,1,1,0,
    0,0,0,0,1,0,0,1,0,0,0,1,0,0,0,0,0,0,0,1,1,1,1,1,0,0,0,1,1,1,0,0,
    0,1,0,1,1,1,0,0,0,1,0,1,1,1,0,0,0,1,0,1,0,1,1,1,0,1,0,0,1,0,1,0,
    0,0,1,1,0,0,1,1,0,0,1,1,1,0,0,1,1,1,1,0,1,0,0,1,1,1,1,1,0,0,0,1,
    0,0,1,0,1,1,1,1,1,0,1,0,1,0,
    0,0,0,
};

int cellule_sch_partout;      /* diagnostic: emit SCH on every non-FCCH frame */

/* ---- BCCH / CCCH : normal bursts of the synthetic cell ---- */
#include <arpa/inet.h>
#include <osmocom/gsm/gsm48.h>
#include <osmocom/gsm/gsm48_ie.h>
#include <osmocom/gsm/gsm23003.h>
#include <osmocom/gsm/protocol/gsm_04_08.h>
#include <osmocom/gsm/sysinfo.h>

static const uint8_t train_nb[8][26] = {   /* 45.002 table 5.2.3a */
    { 0,0,1,0,0,1,0,1,1,1,0,0,0,0,1,0,0,0,1,0,0,1,0,1,1,1 },
    { 0,0,1,0,1,1,0,1,1,1,0,1,1,1,1,0,0,0,1,0,1,1,0,1,1,1 },
    { 0,1,0,0,0,0,1,1,1,0,1,1,1,0,1,0,0,1,0,0,0,0,1,1,1,0 },
    { 0,1,0,0,0,1,1,1,1,0,1,1,0,1,0,0,0,1,0,0,0,1,1,1,1,0 },
    { 0,0,0,1,1,0,1,0,1,1,1,0,0,1,0,0,0,0,0,1,1,0,1,0,1,1 },
    { 0,1,0,0,1,1,1,0,1,0,1,1,0,0,0,0,0,1,0,0,1,1,1,0,1,0 },
    { 1,0,1,0,0,1,1,1,1,1,0,1,1,0,0,0,1,0,1,0,0,1,1,1,1,1 },
    { 1,1,1,0,1,1,1,1,0,0,0,1,0,0,1,0,1,1,1,0,1,1,1,1,0,0 },
};

int cellule_marge_nb = -1;    /* head margin of a normal burst; < 0: bare 148 samples */
int cellule_tsc_force = -1;   /* training sequence of the normal bursts; < 0: BCC of the BSIC */
double cellule_dec_nb = -1;
double cellule_phase_nb = 0;
int cellule_fenetre_nb = 0;   /* one-shot NB window length in samples (0: 148 + 2 x margin) */
int cellule_sans_bcch;

static int env_int(const char *nom, int defaut)
{
    const char *e = calypso_getenv(nom);
    return (e && *e) ? (int)strtol(e, NULL, 0) : defaut;
}

/* The 23 octets of the L2 frame carried by BCCH block TC (0..7), or by a CCCH block (tc < 0). */
static const uint8_t *cellule_l2(int tc)
{
    static uint8_t si1[23], si2[23], si3[23], si4[23], pag[23];
    static int pret;
    if (!pret) {
        pret = 1;
        struct osmo_location_area_id lai = {
            .plmn = { .mcc = (uint16_t)env_int("CELLULE_MCC", 1),
                      .mnc = (uint16_t)env_int("CELLULE_MNC", 1), .mnc_3_digits = false },
            .lac = (uint16_t)env_int("CELLULE_LAC", 1) };
        uint16_t ci = (uint16_t)env_int("CELLULE_CI", 6001);
        int arfcn = env_int("CELLULE_ARFCN", 514) & 0x3ff;
        struct gsm48_rach_control rach = { .re = 1, .cell_bar = 0, .tx_integer = 9, .max_trans = 3,
                                           .t2 = 0x00, .t3 = 0x00 };
        struct gsm48_cell_sel_par csp = { .ms_txpwr_max_ccch = 0, .cell_resel_hyst = 2,
                                          .rxlev_acc_min = 0, .neci = 1, .acs = 0 };
        memset(si1, GSM_MACBLOCK_PADDING, 23); memset(si2, GSM_MACBLOCK_PADDING, 23);
        memset(si3, GSM_MACBLOCK_PADDING, 23); memset(si4, GSM_MACBLOCK_PADDING, 23);
        memset(pag, GSM_MACBLOCK_PADDING, 23);

        struct gsm48_system_information_type_1 *s1 = (void *)si1;
        s1->header.l2_plen = (uint8_t)((21 << 2) | 1);
        s1->header.rr_protocol_discriminator = GSM48_PDISC_RR;
        s1->header.skip_indicator = 0;
        s1->header.system_information = GSM48_MT_RR_SYSINFO_1;
        memset(s1->cell_channel_description, 0, 16);
        s1->cell_channel_description[0] = (uint8_t)(0x8e | ((arfcn >> 9) & 1));
        s1->cell_channel_description[1] = (uint8_t)((arfcn >> 1) & 0xff);
        s1->cell_channel_description[2] = (uint8_t)((arfcn & 1) << 7);
        s1->rach_control = rach;
        {
            static struct gsm_sysinfo_freq f[1024];
            memset(f, 0, sizeof f);
            gsm48_decode_freq_list(f, s1->cell_channel_description, 16, 0xce, 1);
            int n = 0, ok = 0;
            for (int i = 0; i < 1024; i++) if (f[i].mask) { n++; if (i == arfcn) ok = 1; }
            if (!ok || n != 1)
                printf("cell: SI1 cell channel description WRONG (%d ARFCN decoded, %d expected %s)\n",
                       n, arfcn, ok ? "present" : "ABSENT");
        }

        /* SI2: no neighbour (bitmap 0 all clear), all NCC permitted */
        struct gsm48_system_information_type_2 *s2 = (void *)si2;
        s2->header.l2_plen = (uint8_t)((22 << 2) | 1);
        s2->header.rr_protocol_discriminator = GSM48_PDISC_RR;
        s2->header.skip_indicator = 0;
        s2->header.system_information = GSM48_MT_RR_SYSINFO_2;
        memset(s2->bcch_frequency_list, 0, 16);
        s2->ncc_permitted = 0xff;
        s2->rach_control = rach;

        /* SI3: identity, combined CCCH, IMSI attach, no periodic LU. */
        struct gsm48_system_information_type_3 *s3 = (void *)si3;
        s3->header.l2_plen = (uint8_t)((18 << 2) | 1);
        s3->header.rr_protocol_discriminator = GSM48_PDISC_RR;
        s3->header.skip_indicator = 0;
        s3->header.system_information = GSM48_MT_RR_SYSINFO_3;
        s3->cell_identity = htons(ci);
        gsm48_generate_lai2(&s3->lai, &lai);
        s3->control_channel_desc.ccch_conf = 1;        /* 1 CCCH combined with SDCCH/4 */
        s3->control_channel_desc.bs_ag_blks_res = 1;
        s3->control_channel_desc.att = 1;
        s3->control_channel_desc.bs_pa_mfrms = 0;      /* 2 multiframes */
        s3->control_channel_desc.t3212 = 0;
        s3->cell_options.radio_link_timeout = 7;
        s3->cell_options.dtx = 2;
        s3->cell_options.pwrc = 0;
        s3->cell_sel_par = csp;
        s3->rach_control = rach;

        /* SI4: identity again, no CBCH; rest octets all L */
        struct gsm48_system_information_type_4 *s4 = (void *)si4;
        s4->header.l2_plen = (uint8_t)((12 << 2) | 1);
        s4->header.rr_protocol_discriminator = GSM48_PDISC_RR;
        s4->header.skip_indicator = 0;
        s4->header.system_information = GSM48_MT_RR_SYSINFO_4;
        gsm48_generate_lai2(&s4->lai, &lai);
        s4->cell_sel_par = csp;
        s4->rach_control = rach;

        /* CCCH: PAGING REQUEST TYPE 1, page mode normal, no identity (the fill osmo-bts sends on an
         * idle paging block) */
        static const uint8_t vide[] = { 0x15, 0x06, 0x21, 0x00, 0x01, 0xf0 };
        memcpy(pag, vide, sizeof vide);

        printf("cell: BCCH SI1-4 MCC=%03u MNC=%02u LAC=%u CI=%u ARFCN=%d, CCCH = empty paging\n",
               lai.plmn.mcc, lai.plmn.mnc, lai.lac, ci, arfcn);
    }
    if (tc < 0) return pag;
    switch (tc & 3) { case 0: return si1; case 1: return si2; case 2: return si3; default: return si4; }
}

/* Normal burst bid (0..3) of the block starting at fn0, or -1 if no block starts there. */
static int cellule_nb(uint32_t fn0, int bid, uint8_t bsic, uint8_t bits[148])
{
    static uint32_t fn_cache = 0xffffffffu;
    static ubit_t bursts[4 * 116];
    if (fn0 != fn_cache) {
        uint32_t p51 = fn0 % 51;
        const uint8_t *l2;
        if (p51 == 2)                                   l2 = cellule_l2((int)((fn0 / 51) % 8));
        else if (p51 == 6 || p51 == 12 || p51 == 16)    l2 = cellule_l2(-1);
        else return -1;
        gsm0503_xcch_encode(bursts, l2);
        fn_cache = fn0;
    }
    /* CELLULE_NB_REPEAT=<k>: burst k of the block in all four positions, to hand the ROM's decoder
     * four bursts it is known to demodulate. */
    { static int rep = -2; if (rep == -2) rep = env_int("CELLULE_NB_REPEAT", -1); if (rep >= 0 && rep < 4) bid = rep; }
    const ubit_t *b = bursts + bid * 116;
    memset(bits, 0, 3);
    memcpy(bits + 3, b, 58);                    /* 57 data + hl */
    memcpy(bits + 61, train_nb[cellule_tsc_force >= 0 ? cellule_tsc_force & 7 : bsic & 7], 26);
    memcpy(bits + 87, b + 58, 58);              /* hu + 57 data */
    memset(bits + 145, 0, 3);
    return 0;
}

/* sb_info of 44.018 9.1.30 for frame fn, byte layout of osmo-bts sched_lchan_fcch_sch.c. */
static void sb_info_de_fn(uint32_t fn, uint8_t bsic, uint8_t sb_info[4])
{
    uint32_t t1 = fn / 1326, t2 = fn % 26, t3 = fn % 51;
    uint32_t t3p = t3 ? (t3 - 1) / 10 : 0;
    sb_info[0] = (uint8_t)(((bsic & 0x3f) << 2) | ((t1 & 0x600) >> 9));
    sb_info[1] = (uint8_t)((t1 & 0x1fe) >> 1);
    sb_info[2] = (uint8_t)(((t1 & 0x001) << 7) | ((t2 & 0x1f) << 2) | ((t3p & 0x6) >> 1));
    sb_info[3] = (uint8_t)(t3p & 0x1);
}
/* Caller sets the head margin; the tail margin is trimmed to keep 190 complex samples in total. */
int cellule_marge_fin = -1;

char cellule_burst(uint32_t fn, uint8_t bsic, int amp, double decalage, int marge, int16_t *iq, int *n_iq)
{
    uint8_t bits[148];
    uint32_t p51 = fn % 51;
    char type;
    if (p51 % 10 == 0 && p51 <= 40) {
        memset(bits, 0, sizeof(bits));
        type = 'F';
    } else if ((p51 % 10 == 1 && p51 <= 41) || cellule_sch_partout) {
        uint8_t sb_info[4];
        sb_info_de_fn(fn, bsic, sb_info);
        ubit_t code[78];
        gsm0503_sch_encode(code, sb_info);
        /* Demodulator impulse response: flip exactly ONE of the 78 coded bits and watch which
         * soft-bit positions at 0x2c72 move. */
        {
            static int inv = -2; static long invfn = -2;
            if (inv == -2) { const char *e = calypso_getenv("REJEU_INVERSER_BIT"); inv = e ? atoi(e) : -1; }
            if (invfn == -2) { const char *e = calypso_getenv("REJEU_INVERSER_FN"); invfn = e ? atol(e) : -1; }
            if (inv >= 0 && inv < 78 && (invfn < 0 || (long)fn == invfn)) code[inv] ^= 1;
        }
        memset(bits, 0, 3);
        memcpy(bits + 3, code, 39);
        memcpy(bits + 42, train_sb, 64);
        memcpy(bits + 106, code + 39, 39);
        memset(bits + 145, 0, 3);
        {
            static int im = -2; static long imfn = -2;
            if (im == -2) { const char *e = calypso_getenv("REJEU_INVERSER_MIDAMBULE");
                            im = e ? atoi(e) : -1; }
            if (imfn == -2) { const char *e = calypso_getenv("REJEU_INVERSER_FN");
                              imfn = e ? atol(e) : -1; }
            if (im >= 0 && im < 64 && (imfn < 0 || (long)fn == imfn)) bits[42 + im] ^= 1;
        }
        type = 'S';
    } else if (!cellule_sans_bcch && p51 >= 2 && p51 <= 49 && p51 % 10 >= 2 &&
               cellule_nb(fn - ((p51 % 10 - 2) & 3), (int)((p51 % 10 - 2) & 3), bsic, bits) == 0) {
        type = (p51 <= 5) ? 'B' : 'C';
    } else {
        memcpy(bits, factice, 148);
        type = '.';
    }
    /* CELLULE_NB_FINE=1 : burst position swept from 2.3 to 4.7 samples in 0.1 steps by multiframe
     * (head margin + sampling instant together) */
    if (type == 'B' || type == 'C') {
        static int fine = -2; if (fine == -2) fine = env_int("CELLULE_NB_FINE", 0);
        if (fine && cellule_marge_nb >= 0) {
            double total = 2.3 + 0.1 * (double)((fn / 51u) % 25u);
            cellule_marge_nb = (int)total; decalage = total - (double)cellule_marge_nb;
            cellule_dec_nb = decalage;
        }
    }
    int m_tete = -1, m_fin = 0;
    if (type == 'S' && marge > 0) {
        m_tete = marge;
        m_fin = (cellule_marge_fin >= 0) ? cellule_marge_fin : marge;
    } else if ((type == 'B' || type == 'C') && cellule_marge_nb >= 0) {
        /* the ROM takes 151 samples for an NB window (ALGTH 604): 3 + 148 */
        /* exactly the window: a frame longer than the DMA window leaves samples in the RIF and the
         * next burst starts on them */
        m_tete = cellule_marge_nb;
        m_fin = cellule_fenetre_nb > m_tete + 148 ? cellule_fenetre_nb - m_tete - 148 : 0;
    }
    if (type == 'B' || type == 'C') { static int nb_amp = -2; if (nb_amp == -2) nb_amp = env_int("CELLULE_NB_AMP", -1); if (nb_amp > 0) amp = nb_amp; }
    if (type == 'B' || type == 'C') {
        static int mode = -2; static double d = 0;
        if (mode == -2) { const char *e = calypso_getenv("CELLULE_NB_DEC"); mode = 0;
                          if (e && !strcmp(e, "auto")) mode = 2; else if (e && *e) { mode = 1; d = atof(e); } }
        if (mode == 1) decalage = d; else if (mode == 2) decalage = 0.25 * (double)((fn / 51u) % 4u);
        cellule_dec_nb = decalage;
    }
    /* CELLULE_NB_SHIFT=<n> (experiment): transmit the normal burst with its bits shifted n
     * positions earlier (bit i+n at position i, zeros at the end). */
    if (type == 'B' || type == 'C') {
        static int nsh = -2; if (nsh == -2) nsh = env_int("CELLULE_NB_SHIFT", 0);
        if (nsh > 0) { for (int i = 0; i < 148; i++) bits[i] = (i + nsh < 148) ? bits[i + nsh] : 0; }
        else if (nsh < 0) { for (int i = 147; i >= 0; i--) bits[i] = (i + nsh >= 0) ? bits[i + nsh] : 0; }
    }
    /* CELLULE_NB_PHASE=<deg>|auto : carrier phase of the normal bursts (auto: 0, 22.5, 45, 67.5
     * degrees by multiframe). */
    double phase0 = 0.0;
    if (type == 'B' || type == 'C') {
        static int pm = -2; static double pd = 0;
        if (pm == -2) { const char *e = calypso_getenv("CELLULE_NB_PHASE"); pm = 0;
                        if (e && !strcmp(e, "auto")) pm = 2; else if (e && *e) { pm = 1; pd = atof(e); } }
        if (pm == 1) phase0 = pd * M_PI / 180.0; else if (pm == 2) phase0 = 22.5 * (double)((fn / 51u) % 4u) * M_PI / 180.0;
        /* CELLULE_NB_PHASE=quad : 0, 90, 180, 270 degrees by multiframe */
        { static int q = -1; if (q < 0) { const char *e = calypso_getenv("CELLULE_NB_PHASE"); q = (e && !strcmp(e, "quad")) ? 1 : 0; }
          if (q) phase0 = 90.0 * (double)((fn / 51u) % 4u) * M_PI / 180.0; }
        cellule_phase_nb = phase0 * 180.0 / M_PI;
    }
    static int nb_msk = -2; if (nb_msk == -2) nb_msk = env_int("CELLULE_NB_MSK", 0);
    if (nb_msk && (type == 'B' || type == 'C')) {
        int16_t *o = iq + 2 * (m_tete >= 0 ? m_tete : 0);
        double ph = phase0; int prev = 1;
        for (int k = 0; k < 148; k++) {
            int d = (bits[k] & 1) ^ prev; prev = bits[k] & 1;
            double al = 1.0 - 2.0 * d;
            double pk = ph + al * (M_PI / 2.0) * decalage;     /* phase at the sampling instant */
            o[2*k] = (int16_t)lrint(amp * cos(pk)); o[2*k+1] = (int16_t)lrint(amp * sin(pk));
            ph += al * (M_PI / 2.0);
        }
        if (m_tete >= 0) {
            memset(iq, 0, (size_t)m_tete * 2 * sizeof(int16_t));
            memset(iq + 2 * (m_tete + 148), 0, (size_t)m_fin * 2 * sizeof(int16_t));
            *n_iq = 2 * (148 + m_tete + m_fin);
        } else *n_iq = 2 * 148;
        return type;
    }
    /* CELLULE_SB_AMP=<n>: amplitude of the SCH only (FCCH and NB keep amp). */
    if (type == 'S') { static int sba = -2; if (sba == -2) sba = env_int("CELLULE_SB_AMP", -1); if (sba > 0) amp = sba; }
    /* CELLULE_SB_PHASE=<deg> : carrier phase of the SCH burst */
    if (type == 'S') { static int sp = -2; if (sp == -2) sp = env_int("CELLULE_SB_PHASE", 0); phase0 = sp * M_PI / 180.0; }
    int16_t *burst_iq = iq;
    int fen_n = 148;              /* samples covered by the SCH spread and noise */
    if (m_tete >= 0) {
        static int garde = -2; if (garde == -2) garde = env_int("CELLULE_SB_GARDE", 0);
        int tot = m_tete + 148 + m_fin;
        if (type == 'S' && garde > 0 && tot <= 512) {
            uint8_t ext[512]; uint32_t seed = fn * 2654435761u + 99u;
            for (int k = 0; k < tot; k++) {
                int i = k - m_tete;
                if (i >= 0 && i < 148) ext[k] = bits[i];
                else if (garde == 1) ext[k] = 0;
                else if (garde == 3) ext[k] = 1;
                else { seed = seed * 1103515245u + 12345u; ext[k] = (uint8_t)((seed >> 16) & 1); }
            }
            { static double fc = -2; if (fc == -2) { const char *e = calypso_getenv("CELLULE_SB_FC"); fc = (e && *e) ? atof(e) : 0; }
              if (fc > 0) gmsk_moduler_filtre(ext, tot, amp, phase0, decalage, fc, iq);
              else gmsk_moduler(ext, tot, amp, phase0, decalage, iq); }
            *n_iq = 2 * tot;
            burst_iq = iq;            /* spread and noise over the whole window */
            fen_n = tot;
        } else {
            memset(iq, 0, (size_t)m_tete * 2 * sizeof(int16_t));
            { static double fc = -2; if (fc == -2) { const char *e = calypso_getenv("CELLULE_SB_FC"); fc = (e && *e) ? atof(e) : 0; }
              if (type == 'S' && fc > 0) gmsk_moduler_filtre(bits, 148, amp, phase0, decalage, fc, iq + 2 * m_tete);
              else gmsk_moduler(bits, 148, amp, phase0, decalage, iq + 2 * m_tete); }
            memset(iq + 2 * (m_tete + 148), 0, (size_t)m_fin * 2 * sizeof(int16_t));
            *n_iq = 2 * (148 + m_tete + m_fin);
            burst_iq = iq + 2 * m_tete;
        }
    } else {
        gmsk_moduler(bits, 148, amp, phase0, decalage, iq);
        *n_iq = 2 * 148;
    }
    /* CELLULE_NB_ISI=<h1>[,<h2>[,<h3>]] : causal tail on the normal bursts, y[n] = x[n] + h1 x[n-1]
     * + h2 x[n-2] + h3 x[n-3]. */
    if (type == 'B' || type == 'C') {
        static int isi_n = -2; static double h[4];
        if (isi_n == -2) { isi_n = 0; const char *e = calypso_getenv("CELLULE_NB_ISI");
            if (e && *e) { char tmp[64]; strncpy(tmp, e, sizeof tmp - 1); tmp[sizeof tmp - 1] = 0;
                for (char *t = strtok(tmp, ","); t && isi_n < 3; t = strtok(NULL, ",")) h[++isi_n] = atof(t); } }
        if (isi_n > 0) {
            double xi[148], xq[148];
            for (int k = 0; k < 148; k++) { xi[k] = burst_iq[2*k]; xq[k] = burst_iq[2*k+1]; }
            for (int k = 0; k < 148; k++) {
                double yi = xi[k], yq = xq[k];
                for (int d = 1; d <= isi_n; d++) if (k - d >= 0) { yi += h[d] * xi[k-d]; yq += h[d] * xq[k-d]; }
                if (yi > 32767) yi = 32767;
                if (yi < -32768) yi = -32768;
                if (yq > 32767) yq = 32767;
                if (yq < -32768) yq = -32768;
                burst_iq[2*k] = (int16_t)lrint(yi); burst_iq[2*k+1] = (int16_t)lrint(yq);
            }
        }
    }
    /* CELLULE_NB_SYM=<a> : symmetric spread y[n] = x[n] + a (x[n-1] + x[n+1]) on the normal bursts,
     * timing unchanged. */
    if (type == 'B' || type == 'C') {
        /* default 0.3 since 2026-09-21 (the value that decodes SI1-4); 0 disables */
        static double a = -2; if (a == -2) { const char *e = calypso_getenv("CELLULE_NB_SYM"); a = (e && *e) ? atof(e) : 0.3; }
        gmsk_elargir(burst_iq, 148, a);
    }
    /* CELLULE_SB_SYM=<a>: the same spread on the SCH. */
    if (type == 'S') {
        static double a = -2; if (a == -2) { const char *e = calypso_getenv("CELLULE_SB_SYM"); a = (e && *e) ? atof(e) : 0.0; }
        if (a != 0.0) gmsk_elargir(burst_iq, fen_n, a);
    }
    /* CELLULE_SB_ISI=<h1>[,<h2>[,<h3>]]: the CAUSAL tail of CELLULE_NB_ISI, on the SCH. */
    if (type == 'S') {
        static int isi_n = -2; static double h[4];
        if (isi_n == -2) { isi_n = 0; const char *e = calypso_getenv("CELLULE_SB_ISI");
            if (e && *e) { char tmp[64]; strncpy(tmp, e, sizeof tmp - 1); tmp[sizeof tmp - 1] = 0;
                for (char *t = strtok(tmp, ","); t && isi_n < 3; t = strtok(NULL, ",")) h[++isi_n] = atof(t); } }
        if (isi_n > 0) {
            double norm = 1.0; for (int d = 1; d <= isi_n; d++) norm += fabs(h[d]);
            double xi[512], xq[512];
            for (int k = 0; k < fen_n; k++) { xi[k] = burst_iq[2*k]; xq[k] = burst_iq[2*k+1]; }
            for (int k = 0; k < fen_n; k++) {
                double yi = xi[k], yq = xq[k];
                for (int d = 1; d <= isi_n; d++) if (k - d >= 0) { yi += h[d] * xi[k-d]; yq += h[d] * xq[k-d]; }
                burst_iq[2*k] = (int16_t)lrint(yi / norm); burst_iq[2*k+1] = (int16_t)lrint(yq / norm);
            }
        }
    }
    if (type == 'S') {
        static double sigma = -2; if (sigma == -2) { const char *e = calypso_getenv("CELLULE_SB_NOISE"); sigma = (e && *e) ? atof(e) : 0.0; }
        if (sigma > 0) {
            static uint32_t graine = 0xffffffffu;   /* CELLULE_SB_NOISE_SEED: another noise realisation */
            if (graine == 0xffffffffu) graine = (uint32_t)env_int("CELLULE_SB_NOISE_SEED", 0);
            uint32_t seed = fn * 2654435761u + 777u + graine * 7919u;
            for (int k = 0; k < 2 * fen_n; k++) {
                seed = seed * 1103515245u + 12345u; double u1 = ((seed >> 8) & 0xffff) / 65536.0 + 1e-6;
                seed = seed * 1103515245u + 12345u; double u2 = ((seed >> 8) & 0xffff) / 65536.0;
                double g = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
                double v = burst_iq[k] + sigma * g;
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                burst_iq[k] = (int16_t)lrint(v);
            }
        }
    }
    /* CELLULE_NB_NOISE=<sigma> : Gaussian noise on the normal bursts (deterministic seed per
     * frame). */
    if (type == 'B' || type == 'C') {
        static double sigma = -2; if (sigma == -2) { const char *e = calypso_getenv("CELLULE_NB_NOISE"); sigma = (e && *e) ? atof(e) : 0.0; }
        if (sigma > 0) {
            uint32_t seed = fn * 2654435761u + 12345u;
            for (int k = 0; k < 296; k++) {
                /* Box-Muller on a small LCG */
                seed = seed * 1103515245u + 12345u; double u1 = ((seed >> 8) & 0xffff) / 65536.0 + 1e-6;
                seed = seed * 1103515245u + 12345u; double u2 = ((seed >> 8) & 0xffff) / 65536.0;
                double g = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
                double v = burst_iq[k] + sigma * g;
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                burst_iq[k] = (int16_t)lrint(v);
            }
        }
    }
    /* CELLULE_NB_ZERO_DC=1 (experiment): remove the mean of the 148 samples of a normal burst. */
    if (type == 'B' || type == 'C') {
        static int zdc = -2; if (zdc == -2) zdc = env_int("CELLULE_NB_ZERO_DC", 0);
        if (zdc) {
            long si = 0, sq = 0;
            for (int k = 0; k < 148; k++) { si += burst_iq[2*k]; sq += burst_iq[2*k+1]; }
            int mi = (int)(si / 148), mq = (int)(sq / 148);
            for (int k = 0; k < 148; k++) { burst_iq[2*k] = (int16_t)(burst_iq[2*k] - mi); burst_iq[2*k+1] = (int16_t)(burst_iq[2*k+1] - mq); }
        }
    }
    return type;
}

/* Expected 78 coded bits for a frame, to compare sign by sign with the soft bits the DSP produces. */
void cellule_code_attendu(uint32_t fn, uint8_t bsic, unsigned char *code78)
{
    uint8_t sb_info[4];
    sb_info_de_fn(fn, bsic, sb_info);
    ubit_t code[78];
    gsm0503_sch_encode(code, sb_info);
    for (int i = 0; i < 78; i++) code78[i] = (unsigned char)code[i];
}

/* Reference demodulator, in C, to prove the samples handed to the DSP do carry the message. */
#include <math.h>
int cellule_demod_reference(const int16_t *x, int n_ech, unsigned char *bits148, int *offset)
{
    static double alpha[512];
    if (n_ech > 512) n_ech = 512;
    for (int n = 1; n < n_ech; n++) {
        double i0 = x[2*(n-1)], q0 = x[2*(n-1)+1];
        double i1 = x[2*n],     q1 = x[2*n+1];
        /* x[n] * conj(x[n-1]) */
        double re = i1*i0 + q1*q0, im = q1*i0 - i1*q0;
        alpha[n] = atan2(im, re);
    }
    alpha[0] = 0;
    /* reference alpha of the midamble: d_j = t_j XOR t_{j-1}, burst positions 43..105 */
    double ref[63];
    for (int j = 1; j < 64; j++) ref[j-1] = (train_sb[j] ^ train_sb[j-1]) ? -1.0 : 1.0;
    int best = -1; double bestv = -1e30;
    for (int k = 0; k + 63 < n_ech; k++) {
        double acc = 0;
        for (int j = 0; j < 63; j++) acc += ref[j] * alpha[k + j];
        if (acc > bestv) { bestv = acc; best = k; }
    }
    if (best < 0) return -1;
    /* the midamble starts 43 symbols into the burst */
    int b0 = best - 43;
    *offset = b0;
    if (b0 < 0 || b0 + 148 > n_ech) return -1;
    int prev = 1;
    for (int i = 0; i < 148; i++) {
        int d = (alpha[b0 + i] < 0) ? 1 : 0;   /* alpha = 1-2d */
        bits148[i] = (unsigned char)(d ^ prev);
        prev = bits148[i];
    }
    return 0;
}

int cellule_demod_d(const int16_t *x, int n_ech, int b0, unsigned char *d148)
{
    if (b0 < 1 || b0 + 148 > n_ech) return -1;
    for (int i = 0; i < 148; i++) {
        int n = b0 + i;
        double i0 = x[2*(n-1)], q0 = x[2*(n-1)+1];
        double i1 = x[2*n],     q1 = x[2*n+1];
        double im = q1*i0 - i1*q0, re = i1*i0 + q1*q0;
        d148[i] = (unsigned char)(atan2(im, re) < 0 ? 1 : 0);
    }
    return 0;
}

int cellule_train_sb(int i) { return (i >= 0 && i < 64) ? train_sb[i] : -1; }

/* The dummy burst (45.002 5.2.6) as 148 GMSK samples: what the BCCH carrier transmits on every
 * timeslot that carries nothing else. */
void cellule_factice(int amp, double decalage, int16_t *iq)
{
    gmsk_moduler(factice, 148, amp, 0.0, decalage, iq);
}

/* The 148 bits of the TN0 burst of frame fn as cellule_burst() sends them, for probes that look for
 * them inside the DSP memory. */
int cellule_bits_attendus(uint32_t fn, uint8_t bsic, uint8_t bits[148])
{
    uint32_t p51 = fn % 51;
    if (cellule_sans_bcch || p51 < 2 || p51 > 49 || p51 % 10 < 2) return -1;
    return cellule_nb(fn - ((p51 % 10 - 2) & 3), (int)((p51 % 10 - 2) & 3), bsic, bits);
}

int cellule_bloc_attendu(uint32_t fn, uint8_t bsic, uint8_t code456[456], uint8_t info184[184])
{
    uint32_t p51 = fn % 51;
    if (cellule_sans_bcch || p51 < 2 || p51 > 49 || p51 % 10 < 2) return -1;
    uint32_t fn0 = fn - ((p51 % 10 - 2) & 3);
    uint8_t bits[148]; uint8_t data[4][114];
    for (int b = 0; b < 4; b++) {
        if (cellule_nb(fn0, b, bsic, bits) < 0) return -1;
        memcpy(data[b], bits + 3, 57); memcpy(data[b] + 57, bits + 88, 57);
    }
    for (int k = 0; k < 456; k++) {
        int b = k & 3, j = 2 * ((49 * k) % 57) + ((k % 8) / 4);
        code456[k] = data[b][j];
    }
    uint32_t tc = (fn0 / 51) % 8;
    const uint8_t *l2 = (p51 <= 5) ? cellule_l2((int)tc) : cellule_l2(-1);
    for (int i = 0; i < 184; i++) info184[i] = (l2[i / 8] >> (i % 8)) & 1;
    return 0;
}

/* The 228 bits the Viterbi decoder must output: 184 information bits, 40 Fire parity bits, 4 tail
 * bits (45.003 4.1.1-4.1.2). */
#include <osmocom/core/crc64gen.h>
#include <osmocom/coding/gsm0503_parity.h>
int cellule_u228_attendu(uint32_t fn, uint8_t bsic, uint8_t u228[228])
{
    uint8_t code[456], info[184];
    if (cellule_bloc_attendu(fn, bsic, code, info) < 0) return -1;
    memcpy(u228, info, 184);
    osmo_crc64gen_set_bits(&gsm0503_fire_crc40, info, 184, u228 + 184);
    memset(u228 + 224, 0, 4);
    return 0;
}
