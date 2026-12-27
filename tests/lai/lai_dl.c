/* the identity of the cell in the downlink messages that carry it, and nothing else (src/lai_dl.h): tests/lai.sh */
#include <stdio.h>
#include <string.h>
#include "../../src/lai_dl.h"
static int ko;
/* lai, ci: the offsets expected, 0 = the message must not change */
static void cas(const char *nom, const uint8_t *m, int n, int lai, int ci)
{
    static const struct { LaiForce f; uint8_t plmn[3]; int lac, ci; } E[] = {
        { { -1, -1, -1, -1 }, { 0x00, 0xf1, 0x10 }, 1, 6001 },
        { { -1, -1, 777, -1 }, { 0x00, 0xf1, 0x10 }, 777, 6001 },
        { { -1, -1, -1, 40000 }, { 0x00, 0xf1, 0x10 }, 1, 40000 },
        { { 208, -1, -1, -1 }, { 0x02, 0xf8, 0x10 }, 1, 6001 },
        { { -1, 20, -1, -1 }, { 0x00, 0xf1, 0x02 }, 1, 6001 },
        { { 310, 1410, 0xabcd, 0 }, { 0x13, 0x00, 0x14 }, 0xabcd, 0 },      /* 310-410 */
        { { 0, 0, 0, 0 }, { 0x00, 0xf0, 0x00 }, 0, 0 },
    };
    int ok = 1;
    for (unsigned e = 0; e < sizeof E / sizeof *E; e++) {
        uint8_t v[24], r[24]; uint16_t w[12];
        memset(v, 0x2b, 24); memcpy(v, m, n);
        for (int i = 0; i < 12; i++) w[i] = (uint16_t)(v[2 * i] | v[2 * i + 1] << 8);
        const char *a = lai_dl_poser(w, &E[e].f), *b = lai_dl_poser(w, &E[e].f);
        if (lai) { memcpy(v + lai, E[e].plmn, 3); v[lai + 3] = E[e].lac >> 8; v[lai + 4] = E[e].lac & 0xff; }
        if (ci)  { v[ci] = E[e].ci >> 8; v[ci + 1] = E[e].ci & 0xff; }
        for (int i = 0; i < 12; i++) { r[2 * i] = w[i] & 0xff; r[2 * i + 1] = w[i] >> 8; }
        int change = lai && e && !(e == 2 && !ci);
        ok = ok && !b && !!a == change && (!a || !strncmp(nom, a, strlen(a))) && !memcmp(r, v, 24);
    }
    printf("%s %s\n", ok ? "PASS" : "FAIL", nom); ko += !ok;
}
#define CAS(nom, lai, ci, ...) do { const uint8_t m[] = { __VA_ARGS__ }; cas(nom, m, sizeof m, lai, ci); } while (0)
int main(void)
{
    CAS("SI3", 5, 3, 0x49, 0x06, 0x1b, 0x17, 0x71, 0x00, 0xf1, 0x10, 0x00, 0x01, 0xc8);
    CAS("SI4", 3, 0, 0x31, 0x06, 0x1c, 0x00, 0xf1, 0x10, 0x00, 0x01, 0x65);
    CAS("SI6", 9, 7, 0x05, 0x00, 0x03, 0x03, 0x2d, 0x06, 0x1e, 0x17, 0x71, 0x00, 0xf1, 0x10, 0x00, 0x01, 0x28);
    CAS("LU ACCEPT + TMSI", 5, 0, 0x03, 0x64, 0x35, 0x05, 0x02, 0x00, 0xf1, 0x10, 0x00, 0x01, 0x17, 0x05, 0xf4, 1, 2, 3, 4);
    CAS("SI1", 0, 0, 0x55, 0x06, 0x19, 0x8f, 0, 0, 0, 0, 0, 1);
    CAS("SI5", 0, 0, 0x05, 0x00, 0x03, 0x03, 0x49, 0x06, 0x1d, 0, 0, 0, 0, 0, 0, 1);
    CAS("paging 1", 0, 0, 0x15, 0x06, 0x21, 0x00, 0x01, 0xf0, 0x2b, 0x2b, 0x00, 0x01);
    CAS("AUTH REQUEST", 0, 0, 0x03, 0x20, 0x4d, 0x05, 0x12, 0x00, 0xf1, 0x10, 0x00, 0x01);
    CAS("LU REJECT", 0, 0, 0x03, 0x20, 0x0d, 0x05, 0x04, 0x0b, 0x2b, 0x2b, 0x00, 0x01);
    CAS("CP-DATA of an SMS", 0, 0, 0x0f, 0x20, 0x4d, 0x09, 0x01, 0x00, 0xf1, 0x10, 0x00, 0x01);
    CAS("empty UI", 0, 0, 0x03, 0x03, 0x01);
    printf("%s\n", ko ? "KO" : "OK"); return ko != 0;
}
