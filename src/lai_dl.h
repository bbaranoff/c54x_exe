/* lai_dl.h - harvard « lac », « cell_id », « mcc », « mnc » (and CALYPSO_SHADOW_LAC, _CI, _MCC, _MNC): the identity
 * of the cell, in every downlink message that carries it.
 * SI3 alone is not enough: the mobile compares the LAI of the cell (SI3, SI4, SI6) with the one of the
 * LOCATION UPDATING ACCEPT. If they differ it updates its location again as soon as the channel is released,
 * for ever (2026-12-27: a LU every 5 s, an authentication every 4 LU). */
#ifndef LAI_DL_H
#define LAI_DL_H
#include <stdint.h>

/* -1: not forced. mnc: 0..99 = 2 digits, 1000..1999 = 3 digits (1000 + the value) */
typedef struct { int mcc, mnc, lac, ci; } LaiForce;

static inline uint8_t lai_dl_lire(const uint16_t *w, int i) { return (uint8_t)(w[i / 2] >> (8 * (i & 1))); }
static inline int lai_dl_ecrire(uint16_t *w, int i, int v)       /* 1 if the byte changes */
{
    if (lai_dl_lire(w, i) == (v & 0xff)) return 0;
    w[i / 2] = (uint16_t)((i & 1) ? (w[i / 2] & 0x00ff) | (v & 0xff) << 8 : (w[i / 2] & 0xff00) | (v & 0xff));
    return 1;
}

/* l2: the 23 bytes of a block in the API RAM (a_cd[3..], low byte first). Name of the message, NULL if it does not
 * carry the identity of the cell; *lai: offset of the LAI (3 bytes of PLMN, 2 of LAC), *ci: of the cell id, 0 without. */
static inline const char *lai_dl_message(const uint16_t *l2, int *lai, int *ci)
{
    uint8_t o[7];
    for (int i = 0; i < 7; i++) o[i] = lai_dl_lire(l2, i);
    if (o[1] == 0x06 && o[2] == 0x1b) { *lai = 5; *ci = 3; return "SI3"; }                   /* BCCH */
    if (o[1] == 0x06 && o[2] == 0x1c) { *lai = 3; *ci = 0; return "SI4"; }                   /* BCCH */
    if (o[2] == 0x03 && o[3] == 0x03 && o[5] == 0x06 && o[6] == 0x1e) { *lai = 9; *ci = 7; return "SI6"; } /* SACCH, after 2 bytes of L1 */
    if (o[0] == 0x03 && !(o[1] & 1) && o[3] == 0x05 && (o[4] & 0x3f) == 0x02) { *lai = 5; *ci = 0; return "LU ACCEPT"; } /* I frame */
    return 0;
}

/* Writes what is forced; name of the message if it changed, NULL otherwise. */
static inline const char *lai_dl_poser(uint16_t *l2, const LaiForce *f)
{
    int p, c, n = 0;
    const char *nom = lai_dl_message(l2, &p, &c);
    if (!nom) return 0;
    if (f->mcc >= 0) {                                   /* 24.008 10.5.1.3: BCD, MNC digit 3 = f with 2 digits */
        n += lai_dl_ecrire(l2, p, (f->mcc / 10 % 10) << 4 | (f->mcc / 100 % 10));
        n += lai_dl_ecrire(l2, p + 1, (lai_dl_lire(l2, p + 1) & 0xf0) | f->mcc % 10);
    }
    if (f->mnc >= 0) {
        int v = f->mnc % 1000, trois = f->mnc >= 1000;
        int d1 = trois ? v / 100 : v / 10 % 10, d2 = trois ? v / 10 % 10 : v % 10, d3 = trois ? v % 10 : 0xf;
        n += lai_dl_ecrire(l2, p + 1, (lai_dl_lire(l2, p + 1) & 0x0f) | d3 << 4);
        n += lai_dl_ecrire(l2, p + 2, d2 << 4 | d1);
    }
    if (f->lac >= 0) { n += lai_dl_ecrire(l2, p + 3, f->lac >> 8); n += lai_dl_ecrire(l2, p + 4, f->lac); }
    if (f->ci >= 0 && c) { n += lai_dl_ecrire(l2, c, f->ci >> 8); n += lai_dl_ecrire(l2, c + 1, f->ci); }
    return n ? nom : 0;
}
#endif
