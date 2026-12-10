/* rejeu_banc.c - replays outside the bench a TCH recorded by c54x_exe.
 *
 * Input: /dev/shm/calypso_rejeu_tch.bin (calypso_bsp.c + pont.c,
 * CALYPSO_REJEU_ENREG). Records:
 *   'S' tick, whole API RAM           'D' tick, registers, data memory
 *   'T' tick, flags, budget           'A' tick, window, n x (word, value)
 *   'B' tick, tn, fn, one_shot, nwin, n, I/Q
 * The DSP is booted like tools/tch_rejeu, the 'S'/'D' state is loaded, then
 * each tick in the order of pont.c: ARM writes before the TICK, frame
 * interrupt, phase A until the IDLE (TCH), ARM writes between A and the GO,
 * I/Q deliveries, rest of the budget, DMA pump. Every SACCH (a_cd) and
 * FACCH (a_fd) result is printed.
 *
 * If the replay reproduces the bench's Fire KO, one can iterate here without
 * restarting the bench; REJEU_SANS_D=1 keeps the local boot state instead of 'D'.
 *
 * Diagnostics (with REJEU_TRACE=1): REJEU_STOP_W=adr (writes of one word, offending PC),
 * REJEU_STOP_NW=n (number of writes before stopping, 6), REJEU_ANNEAU_W=n (n instructions before
 * the 1st write), REJEU_STOP_PC=pc, REJEU_STOP_TMIN=tick (ignore before this tick),
 * REJEU_PEEK=adr:n,... (memory at the breakpoint). The API RAM is dsp->data[0x0800..]:
 * a_dd_0 = 0x09f0.
 *
 * Uplink and downlink of the TCH:
 *   REJEU_TX=1        each final uplink burst (TSP script, src/tsp_tx.c): fn of the W page, type,
 *                     TSC, hl/hu, 148 bits -- to decode offline (libosmocoding, A5 at the ROM's fn)
 *   REJEU_TX_PHASE=1  at which point of the tick the ROM finishes this script (phase A, B, DMA pump)
 *   REJEU_BLUD=1      who sets / clears B_BLUD of a_cu, a_fu, a_du (ARM at T, ROM at T+1)
 *   REJEU_DL=1        each downlink burst delivered (window 0): fn of the bridge, fn of the W page
 *                     (a_a5fn, both must be equal), demodulated bits (roughly: TSC at 14/26)
 *   REJEU_CHRONO=1    time the replay loop (without ROM loading or the local boot)
 *   CALYPSO_C54X_RAPIDE=1  use the live bench's fast core path
 *
 *   ./rejeu_banc [fichier] [ticks max]
 */
#include <stdio.h>
#include <sys/resource.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <limits.h>
#include <unistd.h>
#include <pwd.h>
#include "qemu/thread.h"
#include "calypso_c54x.h"
#include "calypso_bsp.h"
#include "calypso_rhea_dma.h"
#include "tsp_tx.h"
#include "calypso_vsp.h"
#include "hw/arm/calypso/calypso_api.h"
#include <math.h>
#include <osmocom/core/bits.h>
#include <osmocom/gsm/a5.h>

uint32_t g_c54x_exe_fn;
extern int c54x_rapide;
uint32_t calypso_trx_get_fn(void) { return g_c54x_exe_fn; }
QemuMutex calypso_pcb_daram_lock;
void cpu_physical_memory_rw(uint64_t addr, void *buf, uint64_t len, bool wr)
{ (void)addr; if (!wr) memset(buf, 0, len); }

#define API_WORDS 0x2000u          /* API window as seen by the DSP: data 0x0800..0x27ff */
#define ENREG_API_WORDS CALYPSO_API_WORDS   /* size of the API RAM recorded by pont.c */
#define NDB 0xD4u
#define W_PAGE(p) ((p) ? 0x14u : 0x00u)   /* T_DB_MCU_TO_DSP, 17 words (like src/rejouer.c) */
static uint32_t g_page_it_fn; static unsigned g_page_it_pg; static uint16_t g_page_it_td, g_page_it_tu, g_page_it_tra, g_page_it_ctrl, g_it_tch_mode, g_it_du1;
#define PARAM 0x431u
#define BL_ADDR_HI_W 0x7FCu
#define BL_SIZE_W 0x7FDu
#define BL_ADDR_LO_W 0x7FEu
#define BL_STATUS_W 0x7FFu

typedef struct {
    int64_t a, b; uint16_t ar[8], t, trn, sp, bk, brc, rsa, rea, st0, st1, pmst, imr, ifr, xpc;
    uint32_t pc; uint8_t idle, running;
} EnregRegs;

static C54xState *dsp;
static uint16_t *api;
static uint8_t *fichier;
static size_t taille;

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }

static long pump(long max, int stop_idle)
{
    long b = 0;
    while (b < max && dsp->running) {
        int ex = c54x_run(dsp, 256); if (ex <= 0) break; b += ex;
        if (stop_idle && dsp->idle) break;
    }
    return b;
}

static void reveil(void)
{
    if (dsp->idle && calypso_rhea_dma_irq_level() && (dsp->imr & (1u << 14)) && !(dsp->ifr & (1u << 14)))
        c54x_interrupt_ex(dsp, 30, 14);
    if (dsp->idle && (dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800)) dsp->idle = false;
}

static void boot(void)
{
    memset(api, 0, API_WORDS * 2);
    long b = 0;
    while (api[BL_STATUS_W] != 1 && b < 8000000) { int ex = c54x_run(dsp, 256); if (ex <= 0) break; b += ex; }
    api[BL_ADDR_HI_W] = 0; api[BL_ADDR_LO_W] = 0x7000; api[BL_SIZE_W] = 0; api[BL_STATUS_W] = 2;
    b = pump(4000000, 1);
    printf("boot local : %ld insn, idle=%d\n", b, dsp->idle);
}

/* PROBE (REJEU_SONDE=1): where does the ROM store the SACCH bursts?
 * For each burst of the channel (slot 0 delivered by the BSP), the bits are
 * recovered by differential GMSK demodulation (polarity locked on the TSC7),
 * deciphered (Kc and d_a5mode taken from the API RAM), then at the tick where
 * a_cd changes the DSP memory is searched for the 116 bits of each of the
 * four bursts of the block (soft bits: negative or positive sign = 1). */
static const uint8_t TSC7[26] = {1,1,1,0,1,1,1,1,0,0,0,1,0,0,1,0,1,1,1,0,1,1,1,1,0,0};
static struct { uint32_t fn; uint8_t b[148]; } memo[4096];
static int nmemo;
/* Differential GMSK demodulation of a delivered burst (148 bits, polarity locked on the TSC7);
 * returns the TSC score (0..26) or -1 if the window is too short. */
static int demod_burst(const int16_t *iq, int n, int marge, uint8_t *out, int *polarite)
{
    if (n / 2 < marge + 148) return -1;
    uint8_t d[148], b[2][148];
    for (int k = 0; k < 148; k++) {
        int i0 = 2 * (marge + k), i1 = i0 - 2;
        double ph1 = atan2(iq[i0 + 1], iq[i0]);
        double ph0 = k ? atan2(iq[i1 + 1], iq[i1]) : 0;
        double dp = ph1 - ph0;
        while (dp > M_PI) dp -= 2 * M_PI;
        while (dp < -M_PI) dp += 2 * M_PI;
        d[k] = dp > 0;
    }
    int best = -1, bs = -1;
    for (int pol = 0; pol < 2; pol++) {
        uint8_t prev = 0;
        for (int k = 0; k < 148; k++) { uint8_t dd = d[k] ^ pol; b[pol][k] = dd ^ prev; prev = b[pol][k]; }
        int sc = 0; for (int k = 0; k < 26; k++) sc += b[pol][61 + k] == TSC7[k];
        if (sc > bs) { bs = sc; best = pol; }
    }
    memcpy(out, b[best], 148); *polarite = best;
    return bs;
}
static void memo_burst(uint32_t fn, const int16_t *iq, int n, int marge)
{
    uint8_t b[148]; int pol;
    int bs = demod_burst(iq, n, marge, b, &pol);
    if (bs < 0) return;
    int slot = nmemo % 4096; nmemo++;
    memo[slot].fn = fn; memcpy(memo[slot].b, b, 148);
    static int nlog; if (nlog++ < 3) printf("  [sonde] burst fn=%u : TSC %d/26 (differentielle, pol=%d)\n", fn, bs, pol);
}
static const uint8_t *memo_trouver(uint32_t fn)
{
    /* Exact bits of the BSP probe (calypso_sacch_tf.bin), if any. */
    static uint8_t (*vrai)[156]; static int nvrai = -1;
    if (nvrai < 0) {
        nvrai = 0;
        const char *nom = getenv("REJEU_BITS");
        FILE *f = nom ? fopen(nom, "rb") : NULL;
        if (f) { vrai = malloc(4096 * 156); while (nvrai < 4096 && fread(vrai[nvrai], 1, 156, f) == 156) nvrai++; fclose(f); }
        if (nom) printf("  [sonde] %d bursts exacts lus dans %s\n", nvrai, nom);
    }
    for (int i = 0; i < nvrai; i++) if (be32(vrai[i] + 4) == fn) return vrai[i] + 8;
    if (getenv("REJEU_BITS")) return NULL;
    for (int i = 0; i < 4096 && i < nmemo; i++) if (memo[i].fn == fn) return memo[i].b;
    return NULL;
}
static void sonde_bloc(uint32_t fn_dernier)
{
    uint8_t kc[8]; uint16_t *akc = &api[NDB + 0x2CE / 2]; int algo = api[NDB + 0x1CE / 2];
    for (int i = 0; i < 4; i++) { kc[7 - 2 * i] = akc[i] & 0xff; kc[6 - 2 * i] = akc[i] >> 8; }
    for (int k = 0; k < 4; k++) {
        uint32_t fn = fn_dernier - 26 * (3 - k);
        const uint8_t *b0 = memo_trouver(fn);
        if (!b0) { printf("    burst %d fn=%u : non enregistre\n", k, fn); continue; }
        uint8_t b[148]; memcpy(b, b0, 148);
        if (algo) { ubit_t dl[114], ul[114]; osmo_a5(algo, kc, fn, dl, ul);
            for (int j = 0; j < 57; j++) { b[3 + j] ^= dl[j]; b[88 + j] ^= dl[57 + j]; } }
        uint8_t t[116]; memcpy(t, b + 3, 58); memcpy(t + 58, b + 87, 58);
        int best[2] = {0, 0}; unsigned ad[2] = {0, 0};
        for (unsigned a = 0x60; a + 116 < C54X_DATA_SIZE; a++) {
            int m0 = 0, m1 = 0;
            for (int i = 0; i < 116; i++) { int16_t v = (int16_t)dsp->data[a + i];
                if (v != 0) { if ((v < 0) == (t[i] != 0)) m0++; if ((v > 0) == (t[i] != 0)) m1++; } }
            if (m0 > best[0]) { best[0] = m0; ad[0] = a; }
            if (m1 > best[1]) { best[1] = m1; ad[1] = a; }
        }
        /* also as 57+57 without the stealing bits (e[] only) */
        uint8_t e[114]; memcpy(e, b + 3, 57); memcpy(e + 57, b + 88, 57);
        int be = 0; unsigned ae = 0;
        for (unsigned a = 0x60; a + 114 < C54X_DATA_SIZE; a++) {
            int m = 0; for (int i = 0; i < 114; i++) { int16_t v = (int16_t)dsp->data[a + i]; if (v != 0 && (v < 0) == (e[i] != 0)) m++; }
            if (m > be) { be = m; ae = a; }
        }
        printf("    burst %d fn=%u (fn%%104=%u) : 116b neg %d@%04x pos %d@%04x | 114b neg %d@%04x\n",
               k, fn, fn % 104, best[0], ad[0], best[1], ad[1], be, ae);
    }
}

/* REJEU_TRACE=1: step by step, ring of the last instructions, stop as soon as
 * SP leaves the stack or PC falls into low DARAM (< 0x0800, outside OVLY). */
uint16_t prog_fetch(C54xState *s, uint16_t pc);
uint16_t data_read(C54xState *s, uint16_t addr);
#define ANNEAU 4096
static struct { uint16_t pc, op, op2, sp, st0, st1, ar[8]; uint32_t tick; int64_t a, b; } anneau[ANNEAU];
static unsigned apos;
static uint16_t *g_pcs; static unsigned long *g_pcs_cpt; static int g_npcs;
static unsigned long *g_pcplage; static unsigned g_pclo, g_pchi;
static void pcplage_resume(void)
{
    for (unsigned a = g_pclo; a <= g_pchi; a++) if (g_pcplage[a - g_pclo]) printf("PCH %04x %lu\n", a, g_pcplage[a - g_pclo]);
}
static void pcs_resume(void)
{
    for (int q = 0; q < g_npcs; q++) printf("PCS %04x : %lu\n", g_pcs[q], g_pcs_cpt[q]);
}
static int trace_on = -1, plante;
static long courir(long n);
static int vsp_courir(C54xState *d, int n) { (void)d; return (int)courir(n); }
static long courir(long n)
{
    if (trace_on < 0) trace_on = getenv("REJEU_TRACE") != NULL;
    /* Loop up to the budget, like the bench (pont.c c54x_run_profile): c54x_run yields by itself at
     * an interruptible point after CALYPSO_DSP_YIELD instructions (32768 by default). A single call
     * would lose the rest of each phase's budget and the DSP would not finish its work. */
    if (!trace_on) {
        long k = 0;
        while (k < n && dsp->running && !dsp->idle) {
            int r = c54x_run(dsp, (int)(n - k));
            if (r <= 0) break;
            k += r;
        }
        return k;
    }
    long k = 0;
    for (; k < n && dsp->running && !dsp->idle && !plante; k++) {
        unsigned i = apos++ & (ANNEAU - 1);
        uint16_t pc = dsp->pc & 0xffff;
        anneau[i].pc = pc; anneau[i].op = prog_fetch(dsp, pc); anneau[i].op2 = prog_fetch(dsp, pc + 1);
        anneau[i].sp = dsp->sp; anneau[i].st0 = dsp->st0; anneau[i].st1 = dsp->st1; anneau[i].tick = g_c54x_exe_fn;
        memcpy(anneau[i].ar, dsp->ar, sizeof dsp->ar); anneau[i].a = dsp->a; anneau[i].b = dsp->b;
        {   /* REJEU_PCPLAGE=lo-hi: histogram of the PCs executed in the range (end of replay) */
            static int init; static unsigned lo, hi; static unsigned long *h;
            if (!init) { init = 1; const char *e = getenv("REJEU_PCPLAGE");
                if (e && sscanf(e, "%x-%x", &lo, &hi) == 2 && hi >= lo) { h = calloc(hi - lo + 1, sizeof *h); g_pcplage = h; g_pclo = lo; g_pchi = hi; atexit(pcplage_resume); } }
            if (h && pc >= lo && pc <= hi && dsp->xpc == 0) h[pc - lo]++;
        }
        {   /* REJEU_PCS=pc1,pc2,...: number of executions of each PC (summary at end of replay) */
            static int npcs = -1; static uint16_t pcs[32]; static unsigned long cpt[32];
            if (npcs < 0) { npcs = 0; const char *e = getenv("REJEU_PCS");
                while (e && *e && npcs < 32) { pcs[npcs++] = (uint16_t)strtoul(e, (char **)&e, 16); if (*e == ',') e++; else break; }
                if (npcs) atexit(pcs_resume); }
            for (int q = 0; q < npcs; q++) if (pc == pcs[q]) cpt[q]++;
            g_pcs = pcs; g_pcs_cpt = cpt; g_npcs = npcs;
        }
        {   /* REJEU_CODEC=file (with REJEU_TRACE=1): the ROM's FR coder, frame by frame.
             * SO = the 160 samples it reads (PDROM 0xe6af, already (s>>3)<<2 like Gsm_Preprocess),
             * ENC = the frame it returns (0x0a24, TI format: c000 52b0 0000 then 260 bits). With
             * CALYPSO_VSP_UL_FICHIER (test microphone), tools/cmp_codeur.py compares them with libgsm. */
            static int vt = -1; static FILE *fv;
            if (vt < 0) { const char *e = getenv("REJEU_CODEC"); vt = e && *e; if (vt) fv = fopen(e, "w"); if (!fv) vt = 0; }
            if (vt && dsp->xpc == 0) {
                if (pc == 0xe6af) { fprintf(fv, "SO"); for (int j = 0; j < 160; j++) fprintf(fv, " %d", (int16_t)dsp->data[0x2bfd + j]); fprintf(fv, "\n"); }
                if (pc == 0xe3fe) { fprintf(fv, "ENC fn=%u A", g_page_it_fn); for (int j = 0; j < 20; j++) fprintf(fv, " %04x", dsp->data[0x0a24 + j]); fprintf(fv, "\n"); }
            }
        }
        {   /* REJEU_MOTS=1: the burst buffer 0x3f8a..0x3f91 as the packing routine receives it,
             * BEFORE the A5 XOR (PC 0x85cb) -- to correlate with the transmitted bits (verif_codage). */
            static int mots = -1; if (mots < 0) mots = getenv("REJEU_MOTS") != NULL;
            if (mots && pc == 0x85cb) {
                printf("MOTS tick=%u fn=%u :", g_c54x_exe_fn, g_page_it_fn);
                for (int j = 0; j < 8; j++) printf(" %04x", dsp->data[0x3f8a + j]);
                printf("\n");
            }
        }
        static int wa = -2; static uint16_t wv;
        if (wa == -2) { const char *e = getenv("REJEU_STOP_W"); wa = e ? (int)strtoul(e, NULL, 16) : -1; }
        if (wa >= 0) wv = dsp->data[wa];
        c54x_run(dsp, 1);
        uint16_t npc = dsp->pc & 0xffff;
        static long tmin = -2; if (tmin == -2) { const char *e = getenv("REJEU_STOP_TMIN"); tmin = e ? atol(e) : 0; }
        if (wa >= 0 && dsp->data[wa] != wv && (long)g_c54x_exe_fn >= tmin) {
            printf("ECRITURE data[%04x] %04x -> %04x par pc=%04x tick=%u : AR0=%04x AR2=%04x AR3=%04x AR4=%04x BK=%04x "
                   "[4bcc]=%04x d_task_md(W0/W1)=%04x/%04x d_task_d=%04x/%04x\n",
                   wa, wv, dsp->data[wa], pc, g_c54x_exe_fn, dsp->ar[0], dsp->ar[2], dsp->ar[3], dsp->ar[4], dsp->bk,
                   dsp->data[0x4bcc], api[4], api[0x14 + 4], api[0], api[0x14]);
            if (getenv("REJEU_ANNEAU_W")) {
                int m = atoi(getenv("REJEU_ANNEAU_W"));
                for (int j = m; j > 0; j--) {
                    unsigned q = (apos - j) & (ANNEAU - 1);
                    printf("  %4d pc=%04x op=%04x %04x ar0=%04x ar2=%04x ar3=%04x ar4=%04x ar5=%04x sp=%04x\n", -j, anneau[q].pc,
                           anneau[q].op, anneau[q].op2, anneau[q].ar[0], anneau[q].ar[2], anneau[q].ar[3], anneau[q].ar[4], anneau[q].ar[5], anneau[q].sp);
                }
                exit(4);
            }
            static int nw; if (++nw >= (getenv("REJEU_STOP_NW") ? atoi(getenv("REJEU_STOP_NW")) : 6)) exit(4);
        }
        if (dsp->sp < 0x5900 || dsp->sp > 0x5c00 || (getenv("REJEU_STOP_PC") && (long)g_c54x_exe_fn >= (getenv("REJEU_STOP_TMIN") ? atol(getenv("REJEU_STOP_TMIN")) : 0) && npc == (uint16_t)strtoul(getenv("REJEU_STOP_PC"), NULL, 16)) || (getenv("REJEU_STOP_DEBUG") && dsp->data[0x08dc] != 0x0074 && g_c54x_exe_fn > 6200)) {
            plante = 1;
            printf("PLANTAGE tick=%u pc=%04x sp=%04x xpc=%d\n", g_c54x_exe_fn, npc, dsp->sp, dsp->xpc);
            {   /* REJEU_PEEK=start:n[,start:n...]: memory read through data_read at the breakpoint */
                const char *pk = getenv("REJEU_PEEK");
                while (pk && *pk) {
                    unsigned a0 = strtoul(pk, (char **)&pk, 16), m = 1;
                    if (*pk == ':') m = strtoul(pk + 1, (char **)&pk, 10);
                    printf("PEEK %04x:", a0);
                    for (unsigned i = 0; i < m; i++) printf(" %04x", data_read(dsp, (uint16_t)(a0 + i)));
                    printf("\n");
                    if (*pk == ',') pk++; else break;
                }
            }
            int m = getenv("REJEU_ANNEAU") ? atoi(getenv("REJEU_ANNEAU")) : 120;
            for (int j = m; j > 0; j--) {
                unsigned q = (apos - j) & (ANNEAU - 1);
                printf("  %4d t=%u pc=%04x op=%04x %04x sp=%04x st0=%04x st1=%04x ar=%04x %04x %04x %04x %04x %04x %04x %04x a=%010llx b=%010llx\n",
                       -j, anneau[q].tick, anneau[q].pc, anneau[q].op, anneau[q].op2, anneau[q].sp, anneau[q].st0, anneau[q].st1,
                       anneau[q].ar[0], anneau[q].ar[1], anneau[q].ar[2], anneau[q].ar[3], anneau[q].ar[4], anneau[q].ar[5],
                       anneau[q].ar[6], anneau[q].ar[7], (unsigned long long)(anneau[q].a & 0xFFFFFFFFFFULL),
                       (unsigned long long)(anneau[q].b & 0xFFFFFFFFFFULL));
            }
            exit(3);
        }
    }
    return k;
}

/* REJEU_TX_PHASE=1: at which point of the tick does the ROM finish the uplink burst in the TSP
 * script (after phase A, after phase B, at which iteration of the DMA pump)? Compares the 16
 * BULDATA words with the last read, without touching the `nouveau` of tsp_tx_lire (local copy). */
static void tsp_phase(uint32_t tick, const char *etape, int k)
{
    static uint16_t vu[16]; static int actif = -1;
    if (actif < 0) actif = getenv("REJEU_TX_PHASE") != NULL;
    if (!actif) return;
    struct tsp_tx_burst tb; bool nouveau;
    const uint16_t *d = dsp->data;
    uint16_t mots[16] = {0}; bool trouve = false;
    for (unsigned a = 0x3cbb; a + 18 <= 0x3d00 && !trouve; a++) {
        if (d[a] != 0x1c0a) continue;
        int ok = 1; for (int i = 0; i < 16; i++) if ((d[a + 2 + i] & 0x3e) != 0x06 && (d[a + 2 + i] & 0x3e) != 0x04) { ok = 0; break; }
        if (ok) { memcpy(mots, &d[a + 2], sizeof mots); trouve = true; }
    }
    if (!trouve || memcmp(mots, vu, sizeof vu) == 0) return;
    memcpy(vu, mots, sizeof vu);
    (void)tb; (void)nouveau;
    printf("tick=%u SCRIPT TSP nouveau : %s%s%d\n", tick, etape, k >= 0 ? " iteration " : "", k >= 0 ? k : 0);
}

/* One tick = the records between two 'T'. */
typedef struct { size_t debut, fin; uint32_t tick; uint8_t drap; long budget; } Tick;

/* Where the TI ROM is (it is in no package: dspcon --dl-rom-web puts it in ~/.cache/dspcon/rom of the
 * user who ran it, root under sudo): REJEU_ROM_DIR, $GSM_ROOT, /opt/GSM, ~/.cache/dspcon/rom (HOME, then
 * the home of SUDO_USER), /root/.cache/dspcon/rom. The first directory that has calypso_dsp.PROM0.bin. */
static const char *rom_dir(void)
{
    static char d[PATH_MAX];
    const char *e, *home = getenv("HOME"), *su = getenv("SUDO_USER");
    char sudo_home[PATH_MAX] = "";
    if (su && *su) { struct passwd *pw = getpwnam(su); if (pw) snprintf(sudo_home, sizeof sudo_home, "%s", pw->pw_dir); }
    const char *cand[8]; int n = 0;
    if ((e = getenv("REJEU_ROM_DIR")) && *e) cand[n++] = e;
    if ((e = getenv("GSM_ROOT")) && *e) cand[n++] = e;
    cand[n++] = "/opt/GSM";
    char h1[PATH_MAX] = "", h2[PATH_MAX] = "";
    if (home && *home) { snprintf(h1, sizeof h1, "%s/.cache/dspcon/rom", home); cand[n++] = h1; }
    if (*sudo_home)    { snprintf(h2, sizeof h2, "%s/.cache/dspcon/rom", sudo_home); cand[n++] = h2; }
    cand[n++] = "/root/.cache/dspcon/rom";
    for (int i = 0; i < n; i++) {
        snprintf(d, sizeof d, "%s/calypso_dsp.PROM0.bin", cand[i]);
        if (access(d, R_OK) == 0) { snprintf(d, sizeof d, "%s", cand[i]); return d; }
    }
    return NULL;
}

/* The whole state of the DSP in 64 bits (FNV-1a): program and data memory, registers. Two cores that
 * replay the same recording to the same empreinte computed the same thing, bit for bit. */
static uint64_t empreinte(const C54xState *s)
{
    uint64_t h = 1469598103934665603ULL;
#define EMP(p, n) do { const uint8_t *b_ = (const uint8_t *)(p); for (size_t i_ = 0; i_ < (n); i_++) { h ^= b_[i_]; h *= 1099511628211ULL; } } while (0)
    EMP(s->prog, sizeof s->prog); EMP(s->data, sizeof s->data);
    EMP(&s->a, sizeof s->a); EMP(&s->b, sizeof s->b); EMP(s->ar, sizeof s->ar);
    EMP(&s->t, sizeof s->t); EMP(&s->trn, sizeof s->trn); EMP(&s->sp, sizeof s->sp); EMP(&s->bk, sizeof s->bk);
    EMP(&s->brc, sizeof s->brc); EMP(&s->rsa, sizeof s->rsa); EMP(&s->rea, sizeof s->rea);
    EMP(&s->st0, sizeof s->st0); EMP(&s->st1, sizeof s->st1); EMP(&s->pmst, sizeof s->pmst);
    EMP(&s->imr, sizeof s->imr); EMP(&s->ifr, sizeof s->ifr); EMP(&s->pc, sizeof s->pc); EMP(&s->xpc, sizeof s->xpc);
#undef EMP
    return h;
}

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

int main(int argc, char **argv)
{
    /* the whole output stays in RAM until exit: no write() inside a frame (a disk stall costs 30 ms) */
    setvbuf(stdout, NULL, _IOFBF, 64 << 20);
    const char *nom = argc > 1 ? argv[1] : "/dev/shm/calypso_rejeu_tch.bin";
    long max_ticks = argc > 2 ? atol(argv[2]) : 100000;
    FILE *f = fopen(nom, "rb");
    if (!f) { perror(nom); return 1; }
    fseek(f, 0, SEEK_END); taille = (size_t)ftell(f); fseek(f, 0, SEEK_SET);
    fichier = malloc(taille);
    if (fread(fichier, 1, taille, f) != taille) { printf("lecture courte\n"); return 1; }
    fclose(f);

    setenv("CALYPSO_BSP_PORT", "16703", 1);
    setenv("CALYPSO_BSP_BIND_ADDR", "127.0.0.1", 1);
    setenv("CALYPSO_BSP_HORLOGE", "0", 1);
    setenv("CALYPSO_C54X_IRQ_LEVEL", "1", 0);
    setenv("CALYPSO_BSP_STREAM", "1", 0);
    setenv("CALYPSO_RHEA_DMA_XFER", "1", 0);
    setenv("CALYPSO_REJEU_ENREG", "0", 1);
    const char *rapide = getenv("CALYPSO_C54X_RAPIDE");
    if (rapide && *rapide) c54x_rapide = *rapide != '0';
    qemu_mutex_init(&calypso_pcb_daram_lock);
    dsp = c54x_init();
    api = &dsp->data[0x800];
    c54x_set_api_ram(dsp, api);
    static const struct { const char *s; uint32_t a; bool p; } R[] = {
        { "PROM0", 0x07000, true }, { "PROM1", 0x18000, true }, { "PROM2", 0x28000, true },
        { "PROM3", 0x38000, true }, { "DROM", 0x09000, false }, { "PDROM", 0x0E000, false }, { "PDROM", 0x0E000, true } };
    const char *rom = rom_dir();
    if (!rom) {
        printf("ROM : calypso_dsp.PROM0.bin introuvable (REJEU_ROM_DIR, $GSM_ROOT, /opt/GSM, ~/.cache/dspcon/rom,"
               " /root/.cache/dspcon/rom) - dspcon --dl-rom-web\n");
        return 1;
    }
    for (unsigned i = 0; i < 7; i++) {
        char c[PATH_MAX]; snprintf(c, sizeof c, "%s/calypso_dsp.%s.bin", rom, R[i].s);
        if (c54x_load_section(dsp, c, R[i].a, R[i].p) < 0) { printf("ROM %s\n", c); return 1; }
    }
    { char c[PATH_MAX]; snprintf(c, sizeof c, "%s/calypso_dsp.Registers.bin", rom); c54x_load_registers(dsp, c); }
    c54x_reset(dsp);
    calypso_bsp_init(dsp);
    boot();

    /* First pass: the starting state and the split into ticks. */
    static Tick ticks[40000]; int nt = 0;
    size_t p = 0;
    while (p < taille) {
        uint8_t k = fichier[p];
        size_t l;
        switch (k) {
        case 'S': l = 5 + (size_t)ENREG_API_WORDS * 2; break;
        case 'D': l = 5 + sizeof(EnregRegs) + C54X_DATA_SIZE * 2; break;
        case 'P': l = 5 + 0x8000 * 2; break;   /* program memory 0x0000-0x7FFF */
        case 'T': l = 10; break;
        case 'A': l = 8 + 4 * (size_t)be16(fichier + p + 6); break;
        case 'B': l = 15 + 2 * (size_t)be16(fichier + p + 13); break;
        default: printf("enregistrement inconnu 0x%02x a %zu\n", k, p); goto fini;
        }
        if (p + l > taille) break;
        if (k == 'S') {
            memcpy(api, fichier + p + 5, API_WORDS * 2);
            printf("etat 'S' pose (tick %u)\n", be32(fichier + p + 1));
        } else if (k == 'P' && !getenv("REJEU_SANS_D")) {
            memcpy(dsp->prog, fichier + p + 5, 0x8000 * 2);
            printf("etat 'P' pose : memoire programme 0x0000-0x7FFF\n");
        } else if (k == 'D' && !getenv("REJEU_SANS_D")) {
            EnregRegs r; memcpy(&r, fichier + p + 5, sizeof r);
            uint16_t sauve_api[API_WORDS]; memcpy(sauve_api, api, sizeof sauve_api);
            memcpy(dsp->data, fichier + p + 5 + sizeof r, C54X_DATA_SIZE * 2);
            memcpy(api, sauve_api, sizeof sauve_api);    /* 'S' is authoritative for the API RAM */
            dsp->a = r.a; dsp->b = r.b; memcpy(dsp->ar, r.ar, sizeof r.ar); dsp->t = r.t; dsp->trn = r.trn;
            dsp->sp = r.sp; dsp->bk = r.bk; dsp->brc = r.brc; dsp->rsa = r.rsa; dsp->rea = r.rea;
            dsp->st0 = r.st0; dsp->st1 = r.st1; dsp->pmst = r.pmst; dsp->imr = r.imr; dsp->ifr = r.ifr;
            dsp->xpc = r.xpc; dsp->pc = r.pc; dsp->idle = r.idle; dsp->running = r.running;
            printf("etat 'D' pose : pc=%04x sp=%04x idle=%d imr=%04x\n", r.pc & 0xffff, r.sp, r.idle, r.imr);
            {   /* REJEU_POKE=adr=val[,adr=val...]: patch the starting state */
                const char *e = getenv("REJEU_POKE");
                while (e && *e) {
                    unsigned a, v; if (sscanf(e, "%x=%x", &a, &v) != 2) break;
                    printf("poke data[%04x] = %04x (etait %04x)\n", a, v, dsp->data[a & 0xffff]);
                    dsp->data[a & 0xffff] = (uint16_t)v;
                    e = strchr(e, ','); if (e) e++;
                }
            }
        } else if (k == 'T') {
            if (nt > 0) ticks[nt - 1].fin = p;
            if (nt < 40000) {
                ticks[nt].debut = p; ticks[nt].tick = be32(fichier + p + 1);
                ticks[nt].drap = fichier[p + 5]; ticks[nt].budget = (long)be32(fichier + p + 6);
                nt++;
            }
        }
        p += l;
    }
fini:
    if (nt > 0) ticks[nt - 1].fin = p;
    printf("%d ticks enregistres (%u..%u)\n", nt, nt ? ticks[0].tick : 0, nt ? ticks[nt - 1].tick : 0);

    uint16_t prec_cd = 0xffff, prec_fd = 0xffff;
    int sacch_ok = 0, sacch_ko = 0;
    unsigned long tx_n = 0, tx_rach = 0, tx_nb = 0, tx_inc = 0;   /* final uplink bursts (TSP script) */
    unsigned long tx_hist26[26] = {0};
    static char tx_dernier[16] = "-";
    uint16_t prec_dd = 0; unsigned long parole_n = 0, parole_bfi = 0, parole_err = 0;
    struct timespec debut, fin;
    bool chrono = getenv("REJEU_CHRONO") && clock_gettime(CLOCK_MONOTONIC, &debut) == 0;
    int it;
    /* REJEU_EMPREINTE_PAS=n: the empreinte every n ticks, to find where two cores part */
    const char *pas_e = getenv("REJEU_EMPREINTE_PAS");
    const long pas = pas_e && *pas_e ? atol(pas_e) : 0;
    double *dt_trame = chrono ? calloc(nt + 1, sizeof(double)) : NULL;
    struct timespec t_prec = debut;
    uint64_t *ins_trame = chrono ? calloc(nt + 1, sizeof(uint64_t)) : NULL, ins_prec = dsp->insn_count;
    /* per frame: voluntary switches (blocked in a syscall), involuntary (preempted), page faults */
    long (*ru_trame)[3] = chrono ? calloc(nt + 1, sizeof *ru_trame) : NULL;
    struct rusage ru_prec;
    getrusage(RUSAGE_THREAD, &ru_prec);
    for (it = 0; it < nt && it < max_ticks; it++) {
        if (dt_trame && it > 0) {
            struct timespec t_now;
            clock_gettime(CLOCK_MONOTONIC, &t_now);
            dt_trame[it - 1] = 1000. * (t_now.tv_sec - t_prec.tv_sec) + 1e-6 * (t_now.tv_nsec - t_prec.tv_nsec);
            t_prec = t_now;
            ins_trame[it - 1] = dsp->insn_count - ins_prec; ins_prec = dsp->insn_count;
            { struct rusage ru; getrusage(RUSAGE_THREAD, &ru);
              ru_trame[it - 1][0] = ru.ru_nvcsw - ru_prec.ru_nvcsw; ru_trame[it - 1][1] = ru.ru_nivcsw - ru_prec.ru_nivcsw;
              ru_trame[it - 1][2] = (ru.ru_minflt + ru.ru_majflt) - (ru_prec.ru_minflt + ru_prec.ru_majflt); ru_prec = ru; }
        }
        if (pas > 0 && it % pas == 0) printf("EMPREINTE @%d : %016llx\n", it, (unsigned long long)empreinte(dsp));
        Tick *t = &ticks[it];
        g_c54x_exe_fn = t->tick;
        long budget = t->budget;
        /* REJEU_BUDGET=n: forced budget per tick (the bench records INSNS) */
        if (getenv("REJEU_BUDGET")) budget = atol(getenv("REJEU_BUDGET"));
        uint32_t dernier_livre = 0xffffffffu;
        /* ARM writes, window 0 */
        for (size_t q = t->debut; q < t->fin;) {
            uint8_t k = fichier[q];
            size_t l = k == 'T' ? 10 : k == 'A' ? 8 + 4 * (size_t)be16(fichier + q + 6)
                     : k == 'B' ? 15 + 2 * (size_t)be16(fichier + q + 13) : 0;
            if (!l) break;
            if (k == 'A' && fichier[q + 5] == 0)
                for (unsigned i = 0, n = be16(fichier + q + 6); i < n; i++) {
                    unsigned a = be16(fichier + q + 8 + 4 * i);
                    if (a < API_WORDS) api[a] = be16(fichier + q + 10 + 4 * i);
                }
            q += l;
        }
        {   /* REJEU_TCH_MODE_AND / _OR (hex): force bits of d_tch_mode (NDB word 3) on every
             * tick, after the ARM writes -- e.g. AND=7fff clears B_MUTE_VOCODEC_UL. */
            static int lu; static unsigned m_and = 0xffff, m_or = 0;
            if (!lu) { lu = 1; const char *e;
                       if ((e = getenv("REJEU_TCH_MODE_AND"))) m_and = strtoul(e, NULL, 16);
                       if ((e = getenv("REJEU_TCH_MODE_OR")))  m_or  = strtoul(e, NULL, 16);
                       if (m_and != 0xffff || m_or) printf("d_tch_mode force a chaque tick : AND %04x OR %04x\n", m_and, m_or); }
            if (m_and != 0xffff || m_or) api[NDB + 3] = (uint16_t)((api[NDB + 3] & m_and) | m_or);
        }
        {   /* REJEU_W16_BIT14=1: when the ARM sets B_TASK_ABORT (bit 15 of d_ctrl_system, word 16
             * of the W page), add bit 14 -- the ROM (PROM0 0xa569) then only starts task 43 (speech
             * decoder) if this bit comes with it. */
            static int on = -1; static unsigned long n;
            if (on < 0) on = getenv("REJEU_W16_BIT14") != NULL;
            for (int pg = 0; on && pg < 2; pg++) {
                uint16_t *w16 = &api[W_PAGE(pg) + 16];
                if (!(*w16 & 0x4000)) { *w16 |= 0x4000; if (n++ < 3) printf("tick=%u : d_ctrl_system page %d |= 0x4000\n", t->tick, pg); }
            }
        }
        /* REJEU_MISC_TASK=1: B_MISC_TASK (bit 3) in d_dsp_page, like the TI stack -- the ROM
         * only starts task 34 (audio commands -> task 64 -> speech decoder 0xc4f7) if this bit
         * is set (PROM0 0xb0f9, 0x3fb0 = copy of d_dsp_page). */
        if (getenv("REJEU_MISC_TASK") && (api[NDB + 0] & 0x0002)) api[NDB + 0] |= 0x0008;
        /* REJEU_SYNC_DL=1: the TI L1 sets B_SYNC_TCH_UL (bit 8 of d_ctrl_tch, W word 9) at the first
         * TCH but never bit 9 (B_SYNC_AMR at TI, B_SYNC_TCH_DL for the ROM and osmocom dsp.c): set it. */
        /* REJEU_SYNC_DL=2: like montant.c, also on the first page with a TCH task (task_d 13):
         * the Magnetite TI L1 sets d_ctrl_tch=0x0091, without bit 8. */
        if (getenv("REJEU_SYNC_DL")) {
            static bool fait;
            int mode2 = atoi(getenv("REJEU_SYNC_DL")) == 2;
            for (int pg = 0; pg < 2; pg++) {
                uint16_t *c = &api[W_PAGE(pg) + 9];
                bool tch = (api[W_PAGE(pg) + 0] & 0x7fff) == 13;
                if (!(*c & 0x0200) && ((*c & 0x0100) || (mode2 && tch && !fait))) {
                    *c |= 0x0200; fait = true;
                    printf("tick=%u : d_ctrl_tch page %d |= B_SYNC_TCH_DL (%04x)\n", t->tick, pg, *c);
                }
            }
        }
        {   /* REJEU_DU1_VERS_DU0=1: the speech frame the firmware posts in a_du_1
             * (prim_tch.c: tch_sub ? a_du_0 : a_du_1) is copied into a_du_0 -- the ROM re-reads
             * a_du_0 at PC 0x909c once per block, never a_du_1 beyond the dispatch. */
            static int on = -1; static unsigned long n;
            if (on < 0) on = getenv("REJEU_DU1_VERS_DU0") != NULL;
            uint16_t *du1 = &api[NDB + 0x134 / 2], *du0 = &api[NDB + 0x2A0 / 2];
            if (on && (du1[0] & 0x8000)) {
                memcpy(du0, du1, 22 * sizeof(uint16_t));
                du1[0] &= 0x7fff;
                if (n++ < 3) printf("tick=%u : a_du_1 -> a_du_0 (en-tete %04x)\n", t->tick, du0[0]);
            }
        }
        {   /* REJEU_DD0=1: each downlink speech frame (a_dd_0, B_BLUD, words 3..19, TI format)
             * with its tick -- libgsm reference to judge the output of the ROM vocoder. */
            static int on = -1; static uint16_t prec[22];
            if (on < 0) on = getenv("REJEU_DD0") != NULL;
            uint16_t *dd0 = &api[NDB + 0x238 / 2];
            if (on && (dd0[0] & 0x8000) && memcmp(dd0 + 3, prec + 3, 17 * 2)) {
                printf("DD0 tick=%u hdr=%04x :", t->tick, dd0[0]);
                for (int i = 0; i < 17; i++) printf(" %04x", dd0[3 + i]);
                printf("\n");
                memcpy(prec, dd0, sizeof prec);
            }
        }
        {   /* REJEU_DU1=1: each speech frame posted by the ARM (a_du_1 with B_BLUD, TI format,
             * words 3.. high byte first), with the fn of the W page -- reference for offline
             * comparison with the ROM's coding (verif_codage.py). */
            static int on = -1; static uint16_t prec[22];
            if (on < 0) on = getenv("REJEU_DU1") != NULL;
            uint16_t *du1 = &api[NDB + 0x134 / 2];
            if (on && (du1[0] & 0x8000) && memcmp(du1 + 3, prec + 3, 17 * 2)) {
                uint16_t v = api[NDB + 0]; unsigned pg = (v & 1u) ? 1u : 0u; const uint16_t *w = &api[W_PAGE(pg)];
                unsigned t2 = w[12] & 0x1f, t3 = (w[12] >> 5) & 0x3f, t1 = w[13] & 0x7ff;
                uint32_t f = (1326u * t1 + 51u * ((t3 + 26u - t2) % 26u) + t3) % 2715648u;
                printf("DU1 tick=%u fn=%u :", t->tick, f);
                for (int i = 0; i < 17; i++) printf(" %04x", du1[3 + i]);
                printf("\n");
                memcpy(prec, du1, sizeof prec);
            }
        }
        /* phase A: like jouer_trame(phase 1) */
        reveil();
        if ((dsp->imr & (1u << C54X_IT_TPU_FRAME_BIT)) && (t->drap & 1))
            {   /* GSM fn of the W page the ROM is about to read at this IT (like pont.c tx_tsp_dater) */
                uint16_t v = api[NDB + 0]; unsigned pg = (v & 1u) ? 1u : 0u; const uint16_t *w = &api[W_PAGE(pg)];
                unsigned t2 = w[12] & 0x1f, t3 = (w[12] >> 5) & 0x3f, t1 = w[13] & 0x7ff;
                g_page_it_fn = (1326u * t1 + 51u * ((t3 + 26u - t2) % 26u) + t3) % 2715648u;
                g_page_it_pg = pg; g_page_it_td = w[0]; g_page_it_tu = w[2]; g_page_it_tra = w[7];
                g_page_it_ctrl = w[9];   /* d_ctrl_tch (W 0x0809 / 0x081d) */
                g_it_tch_mode = api[NDB + 3];          /* d_tch_mode (NDB word 3): B_PLAY_UL, mutes */
                g_it_du1 = api[NDB + 0x134 / 2];       /* a_du_1[0]: B_BLUD = speech frame from the ARM */
            }
            c54x_interrupt_ex(dsp, C54X_IT_TPU_FRAME_VEC, C54X_IT_TPU_FRAME_BIT);
        long fait = 0;
        if (!dsp->idle) fait = courir(budget / 8);
        while (!dsp->idle && fait < budget / 2) fait += courir(256);
        tsp_phase(t->tick, "fin de phase A", -1);
        /* ARM writes, window 1, then I/Q deliveries in order */
        for (size_t q = t->debut; q < t->fin;) {
            uint8_t k = fichier[q];
            size_t l = k == 'T' ? 10 : k == 'A' ? 8 + 4 * (size_t)be16(fichier + q + 6)
                     : k == 'B' ? 15 + 2 * (size_t)be16(fichier + q + 13) : 0;
            if (!l) break;
            if (k == 'A' && fichier[q + 5] == 1) {
                for (unsigned i = 0, n = be16(fichier + q + 6); i < n; i++) {
                    unsigned a = be16(fichier + q + 8 + 4 * i);
                    if (a < API_WORDS) api[a] = be16(fichier + q + 10 + 4 * i);
                }
                if (getenv("REJEU_W16_BIT14")) { api[W_PAGE(0) + 16] |= 0x4000; api[W_PAGE(1) + 16] |= 0x4000; }
                if (getenv("REJEU_MISC_TASK") && (api[NDB + 0] & 0x0002)) api[NDB + 0] |= 0x0008;   /* B_MISC_TASK */
            }
            if (k == 'B') {
                int n = be16(fichier + q + 13);
                static int16_t iq[1024];
                size_t qb = q;
                /* REJEU_IQ_DECAL=n: on the TCH task ticks (td=0x000d), deliver the I/Q recorded at
                 * tick +n (window 0) -- which alignment makes the ROM read the UA of the FACCH? */
                {   static int dec = 9999;
                    if (dec == 9999) { const char *e = getenv("REJEU_IQ_DECAL"); dec = e ? atoi(e) : 0; }
                    if (dec && fichier[q + 5] == 0 && g_page_it_td == 0x000d && it + dec >= 0 && it + dec < nt) {
                        Tick *u = &ticks[it + dec];
                        for (size_t r = u->debut; r < u->fin;) {
                            uint8_t kk = fichier[r];
                            size_t ll = kk == 'T' ? 10 : kk == 'A' ? 8 + 4 * (size_t)be16(fichier + r + 6)
                                      : kk == 'B' ? 15 + 2 * (size_t)be16(fichier + r + 13) : 0;
                            if (!ll) break;
                            if (kk == 'B' && fichier[r + 5] == 0) { qb = r; break; }
                            r += ll;
                        }
                    }
                }
                n = be16(fichier + qb + 13);
                memcpy(iq, fichier + qb + 15, 2 * (size_t)(n > 1024 ? 1024 : n));
                calypso_bsp_rx_burst(fichier[q + 5], be32(fichier + qb + 6), iq, n);
                if (fichier[q + 5] == 0) dernier_livre = be32(fichier + q + 6);
                if (fichier[q + 5] == 0 && getenv("REJEU_SONDE")) {
                    int nwin = be16(fichier + q + 11) / 2, marge = nwin >= 190 ? 21 : nwin >= 150 ? 3 : 0;
                    memo_burst(be32(fichier + q + 6), iq, n, marge);
                }
                /* REJEU_DL=1: each downlink burst delivered (window 0), with the fn the bridge gave
                 * it and the fn of the W page (a_a5fn) read at this tick's IT: both must be equal
                 * for the ROM to decipher at the right fn. Demodulated bits to decipher/decode
                 * offline (libosmocoding). */
                if (fichier[q + 5] == 0 && getenv("REJEU_DL")) {
                    int nwin = be16(fichier + q + 11) / 2, marge = nwin >= 190 ? 21 : nwin >= 150 ? 3 : 0;
                    uint8_t b[148]; int pol; int sc = demod_burst(iq, n, marge, b, &pol);
                    if (sc >= 0) {
                        char s[149]; for (int i = 0; i < 148; i++) s[i] = '0' + b[i]; s[148] = 0;
                        printf("DL tick=%u fn=%u fnW=%u td=%04x nwin=%d tsc=%d/26 pol=%d : %s\n", t->tick, be32(fichier + q + 6),
                               g_page_it_fn, g_page_it_td, nwin, sc, pol, s);
                    }
                }
            }
            q += l;
        }
        /* phase B: rest of the budget, then the DMA pump of pont.c */
        reveil();
        tsp_phase(t->tick, "apres les livraisons I/Q (avant phase B)", -1);
        if (!dsp->idle && budget - fait > 0) courir(budget - fait);
        tsp_phase(t->tick, "fin de phase B", -1);
        for (int k = 0; k < 40 && dsp->running; k++) {
            if (!calypso_rhea_dma_pump(dsp)) break;
            if (dsp->idle && (dsp->ifr & dsp->imr) && !(dsp->st1 & 0x800)) dsp->idle = false;
            if (!dsp->idle) courir(budget / 4);
            tsp_phase(t->tick, "pompe DMA", k);
        }
        /* voice port (CALYPSO_VSP=1, with CALYPSO_VSP_SHM=0 outside the bench) */
        if (dsp->running) calypso_vsp_trame(dsp, vsp_courir, g_page_it_fn);
        {   /* the ROM's final uplink burst (TSP script, src/tsp_tx.c), REJEU_TX=1: every burst */
            struct tsp_tx_burst tb; bool nouveau = false;
            if (tsp_tx_lire(dsp->data, &tb, &nouveau) && nouveau) {
                tx_n++; if (tb.type == TSP_TX_RACH) tx_rach++; else if (tb.type == TSP_TX_NB) tx_nb++; else tx_inc++;
                snprintf(tx_dernier, sizeof tx_dernier, "%s%s", tb.type == TSP_TX_RACH ? "RACH" : tb.type == TSP_TX_NB ? "NB" : "?",
                         tb.type == TSP_TX_NB ? (tb.bits[60] || tb.bits[87] ? "/vol" : "/parole") : "");
                /* GSM fn of the W page designated by d_dsp_page (a_a5fn, see pont.c tx_tsp_dater) */
                uint32_t fn_gsm = g_page_it_fn;
                tx_hist26[fn_gsm % 26]++;
                if (getenv("REJEU_TX")) {   /* current Kc/algo, to decipher offline */
                    static char kc_prec[40];
                    char kcs[40]; uint16_t *akc = &api[NDB + 0x2CE / 2];
                    snprintf(kcs, sizeof kcs, "%d %04x%04x%04x%04x", api[NDB + 0x1CE / 2], akc[3], akc[2], akc[1], akc[0]);
                    if (strcmp(kcs, kc_prec)) { printf("KC algo,kc(a_kc[3..0])= %s\n", kcs); strcpy(kc_prec, kcs); }
                }
                if (getenv("REJEU_TX") || tx_n <= 12) {
                    char bits[149]; for (int i = 0; i < 148; i++) bits[i] = '0' + tb.bits[i]; bits[148] = 0;
                    printf("tick=%u fn=%u (a_a5fn page %u a l'IT, taches d/u/ra %04x/%04x/%04x) TX %s tsc=%d fn%%26=%u fn%%51=%u hl=%d hu=%d : %s\n", t->tick, fn_gsm, g_page_it_pg,
                           g_page_it_td, g_page_it_tu, g_page_it_tra, tb.type == TSP_TX_RACH ? "RACH" : tb.type == TSP_TX_NB ? "NB" : "?", tb.tsc, fn_gsm % 26, fn_gsm % 51,
                           tb.bits[60], tb.bits[87], bits);
                }
            }
        }
        {   /* REJEU_CTRL=1: per tick, what the ROM reads at the IT (d/u tasks, d_ctrl_tch of the
             * W page) and what it sends at the end of the tick -- to tell whether uplink speech is
             * missing for lack of d_ctrl_tch = TCH_F/FS (0x0011) or for another reason. */
            static int ctrl_on = -1; static unsigned long tx_avant;
            if (ctrl_on < 0) ctrl_on = getenv("REJEU_CTRL") != NULL;
            char scr[64] = "-";
            if (ctrl_on && (g_page_it_tu || g_page_it_td)) {   /* any TSP script (0x1c0a + 16 words 0x04/0x06) */
                int k = 0; scr[0] = 0;
                for (unsigned a = 0x0080; a + 18 < 0x8000 && k < 4; a++) {
                    if (dsp->data[a] != 0x1c0a) continue;
                    int ok = 1; for (int i = 0; i < 16; i++) { uint16_t v = dsp->data[a + 2 + i] & 0x3e; if (v != 0x06 && v != 0x04) { ok = 0; break; } }
                    if (ok) { k += snprintf(scr + strlen(scr), sizeof scr - strlen(scr), "%s%04x", k ? "," : "", a) > 0; }
                }
                if (!scr[0]) strcpy(scr, "-");
            }
            if (ctrl_on && (g_page_it_tu || g_page_it_td))
                printf("SCR %s ", scr), printf("CTRL tick=%u fn=%u fn%%26=%u pg=%u td=%04x tu=%04x ctrl_tch=%04x tch_mode=%04x du1=%04x du1_fin=%04x tx=%s\n", t->tick, g_page_it_fn,
                       g_page_it_fn % 26, g_page_it_pg, g_page_it_td, g_page_it_tu, g_page_it_ctrl, g_it_tch_mode, g_it_du1,
                       api[NDB + 0x134 / 2],
                       tx_n == tx_avant ? "-" : tx_dernier);
            tx_avant = tx_n;
        }
        uint16_t *cd = &api[NDB + 0x1FC / 2], *fd = &api[NDB + 0x21A / 2];
        uint16_t *dd = &api[NDB + 0x238 / 2];   /* a_dd_0: downlink speech */
        {   /* REJEU_BLUD=1: who clears B_BLUD of the uplink buffers (a_cu, a_fu, a_du)?
             * At the end of the tick (after the ROM); the sets are recorded ARM writes. */
            static int blud_on = -1; static uint16_t blud_prec[3];
            if (blud_on < 0) blud_on = getenv("REJEU_BLUD") != NULL;
            if (blud_on) {
                static const unsigned off[3] = { NDB_A_CU, NDB_A_FU, NDB_A_DU_1 };
                static const char *nom[3] = { "a_cu", "a_fu", "a_du" };
                for (int i = 0; i < 3; i++) {
                    uint16_t v = api[(API_NDB + off[i]) / 2] & B_BLUD;
                    if (v != blud_prec[i]) { printf("tick=%u BLUD %s %s (fin de tick)\n", t->tick, nom[i], v ? "pose" : "EFFACE"); blud_prec[i] = v; }
                }
            }
        }
        {   static int dit;
            if (!dsp->idle && dit < 5) { dit++; printf("tick=%u : DSP PAS A L'IDLE en fin de tick, pc=%04x sp=%04x\n", t->tick, dsp->pc & 0xffff, dsp->sp); } }
        {   /* REJEU_DUMP=t1-t2,dir: DSP data memory at the end of the tick */
            const char *e = getenv("REJEU_DUMP");
            unsigned t1, t2; char dos[512];
            if (e && sscanf(e, "%u-%u,%511s", &t1, &t2, dos) == 3 && t->tick >= t1 && t->tick <= t2) {
                char nm[600]; snprintf(nm, sizeof nm, "%s/mem_%u.bin", dos, t->tick);
                FILE *fm = fopen(nm, "wb"); if (fm) { fwrite(dsp->data, 2, C54X_DATA_SIZE, fm); fclose(fm); }
            }
        }
        if (getenv("REJEU_SONDE") && dernier_livre != 0xffffffffu && dernier_livre % 104 == 12) {
            printf("tick=%u fn=%u (4e burst SACCH TS2) : a_cd0=%04x %s err=%u\n", t->tick, dernier_livre, cd[0],
                   (cd[0] & 0x8000) ? ((cd[0] & 0x40) ? "FIRE KO" : "ok") : "pas de BLUD", cd[2]);
            sonde_bloc(dernier_livre);
        }
        if (cd[0] != prec_cd && (cd[0] & 0x8000)) {
            bool ko = cd[0] & (1u << 6);
            ko ? sacch_ko++ : sacch_ok++;
            printf("tick=%u SACCH a_cd0=%04x %s err=%u L2=%02x %02x %02x %02x\n", t->tick, cd[0],
                   ko ? "FIRE KO" : "ok", cd[2], cd[3] & 0xff, cd[3] >> 8, cd[4] & 0xff, cd[4] >> 8);

        }
        if (fd[0] != prec_fd && (fd[0] & 0x8000))
            printf("tick=%u FACCH a_fd0=%04x %s L2=%02x %02x %02x\n", t->tick, fd[0],
                   (fd[0] & (1u << 6)) ? "FIRE KO" : "ok", fd[3] & 0xff, fd[3] >> 8, fd[4] & 0xff);
        /* a_dd_0: B_BLUD (bit 15), B_BFI (bit 2), word 2 = errors reported by
         * the ROM. One line per speech frame (REJEU_PAROLE=1) and a summary;
         * used to study the B_BFI outside the bench. */
        if (dd[0] != prec_dd && (dd[0] & 0x8000)) {
            parole_n++; if (dd[0] & 0x4) parole_bfi++; parole_err += dd[2];
            if (getenv("REJEU_PAROLE"))
                printf("tick=%u PAROLE a_dd0=%04x BFI=%d err=%u\n", t->tick, dd[0], (dd[0] & 0x4) ? 1 : 0, dd[2]);
        }
        prec_cd = cd[0]; prec_fd = fd[0]; prec_dd = dd[0];
    }
    if (chrono && it && clock_gettime(CLOCK_MONOTONIC, &fin) == 0) {
        double ms = 1000. * (fin.tv_sec - debut.tv_sec) + 1e-6 * (fin.tv_nsec - debut.tv_nsec);
        printf("REJEU CHRONO : %d ticks, %.3f ms/trame (%.3f s)\n", it, ms / it, ms / 1000.);
        if (dt_trame) {
            dt_trame[it - 1] = 1000. * (fin.tv_sec - t_prec.tv_sec) + 1e-6 * (fin.tv_nsec - t_prec.tv_nsec);
            ins_trame[it - 1] = dsp->insn_count - ins_prec;
            { uint64_t mx = 0; int kx = 0; double ns = 0; for (int k = 0; k < it; k++) { if (ins_trame[k] > mx) { mx = ins_trame[k]; kx = k; } ns += dt_trame[k] * 1e6 / (ins_trame[k] ? ins_trame[k] : 1); }
              printf("REJEU CHRONO insns : max %llu (trame %d, %.1f ms)\n", (unsigned long long)mx, kx, dt_trame[kx]); }
            int hors = 0;
            for (int k = 0; k < it; k++) hors += dt_trame[k] > 4.615;
            printf("REJEU CHRONO lentes :");
            for (int k = 0; k < it; k++) if (dt_trame[k] > 4.615) printf(" %d:%.1fms/%lluk/vol%ld/inv%ld/pf%ld", k, dt_trame[k], (unsigned long long)(ins_trame[k] / 1000), ru_trame[k][0], ru_trame[k][1], ru_trame[k][2]);
            printf("\n");
            qsort(dt_trame, it, sizeof(double), cmp_double);
            printf("REJEU CHRONO trame : max %.3f ms, p99.9 %.3f, p99 %.3f, mediane %.3f ; %d/%d trames > 4.615 ms\n",
                   dt_trame[it - 1], dt_trame[(int)(it * 0.999)], dt_trame[(int)(it * 0.99)], dt_trame[it / 2], hors, it);
        }
    }
    printf("SACCH : %d bonnes, %d Fire KO\n", sacch_ok, sacch_ko);
    printf("TX (script TSP) : %lu bursts, RACH %lu, NB %lu, inconnus %lu\n", tx_n, tx_rach, tx_nb, tx_inc);
    printf("TX par fn%%26 (a_a5fn) :"); for (int i = 0; i < 26; i++) printf(" %d:%lu", i, tx_hist26[i]); printf("\n");
    if (parole_n) printf("PAROLE : %lu trames, %lu BFI, %.1f erreurs/trame\n", parole_n, parole_bfi, (double)parole_err / parole_n);
    printf("EMPREINTE DSP : %016llx (%d ticks)\n", (unsigned long long)empreinte(dsp), it);
    return 0;
}
