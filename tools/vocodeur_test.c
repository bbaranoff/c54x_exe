/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
 * emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
 * Not affiliated with or endorsed by Osmocom or TI.
 */
/* vocodeur_test - the free ROM's full-rate codec (rom-libre/vocodeur.s) against libgsm, bit for bit.
 *
 * The ROM is loaded in the emulated C54x core and its routines are called one by one (address
 * from rom.sym, written by construire.sh; return on vt_retour). Fixed seeds, vectors written to
 * tests/vecteurs/vocodeur-*.txt when asked.
 *
 *   vocodeur_test --rom-dir DIR [dec] [--frames N] [--vecteurs FILE]
 *
 * dec : frames (half random parameters over their full ranges, half libgsm encodings of a
 *       synthetic voice) go through fr_dec and gsm_decode, both keeping their state from frame
 *       to frame; the 160 samples of every frame must be equal. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <gsm.h>
#include "calypso_c54x.h"

static C54xState *dsp;
static uint64_t *g_prof;   /* VOCODEUR_PROFIL=file: instructions (cycles with a table) per PC */
static struct { char nom[64]; uint32_t adr; } g_sym[2048];
static int g_nsym;

static uint32_t sym(const char *n)
{
    for (int i = 0; i < g_nsym; i++) if (!strcmp(g_sym[i].nom, n)) return g_sym[i].adr;
    fprintf(stderr, "symbole absent de rom.sym : %s\n", n);
    exit(2);
}

static int charger(const char *rep)
{
    char c[1024];
    snprintf(c, sizeof c, "%s/rom.sym", rep);
    FILE *f = fopen(c, "r");
    if (!f) { fprintf(stderr, "%s absent (rom-libre/construire.sh l'ecrit)\n", c); return -1; }
    char l[256];
    while (fgets(l, sizeof l, f) && g_nsym < 2048) {
        unsigned a; char t, n[64];
        if (sscanf(l, "%x %c %63s", &a, &t, n) == 3) { g_sym[g_nsym].adr = a; snprintf(g_sym[g_nsym].nom, 64, "%s", n); g_nsym++; }
    }
    fclose(f);
    dsp = c54x_init();
    if (!dsp) return -1;
    c54x_set_api_ram(dsp, &dsp->data[C54X_API_BASE]);
    static const struct { const char *s; uint32_t a; bool p; } R[] = {
        { "PROM0", 0x07000, true }, { "PDROM", 0x0E000, false }, { "PDROM", 0x0E000, true } };
    for (unsigned i = 0; i < sizeof R / sizeof R[0]; i++) {
        snprintf(c, sizeof c, "%s/calypso_dsp.%s.bin", rep, R[i].s);
        if (c54x_load_section(dsp, c, R[i].a, R[i].p) < 0) { fprintf(stderr, "ROM manquante : %s\n", c); return -1; }
    }
    c54x_reset(dsp);
    return 0;
}

/* calls a ROM routine: SP in the ROM's stack (1100h), return address vt_retour */
static long appeler(const char *nom)
{
    uint32_t a = sym(nom), r = sym("vt_retour");
    dsp->sp = 0x1100;
    dsp->sp--; dsp->data[dsp->sp] = (uint16_t)r;
    dsp->pc = a;
    dsp->st1 |= 0x0800;                 /* INTM: no interrupt */
    dsp->running = true; dsp->idle = false;
    uint32_t avant = dsp->insn_count;
    for (long n = 0; n < 20000000; n++) {
        if (dsp->pc == r) return (long)(dsp->insn_count - avant);
        if (g_prof) { uint64_t c0 = dsp->cyc_compte; uint16_t pc = (uint16_t)dsp->pc; c54x_run(dsp, 1); g_prof[pc] += dsp->cyc_tab ? (dsp->cyc_compte - c0) : 1; continue; }
        c54x_run(dsp, 1);
    }
    fprintf(stderr, "%s : pas de retour (pc=%04x)\n", nom, (unsigned)dsp->pc);
    exit(2);
}

static uint32_t g_graine = 12345;
static uint32_t alea(void) { g_graine = g_graine * 1103515245u + 12345u; return g_graine >> 8; }

static void trame(gsm enc, int k, gsm_frame fr)
{
    if (k % 2 == 0) {
        static const int bits[76] = { 6, 6, 5, 5, 4, 4, 3, 3,
            7, 2, 2, 6, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
            7, 2, 2, 6, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
            7, 2, 2, 6, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
            7, 2, 2, 6, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3 };
        gsm_signal p[76];
        for (int i = 0; i < 76; i++) p[i] = (gsm_signal)(alea() % (1u << bits[i]));
        gsm_implode(enc, p, fr);
        return;
    }
    static double ph, f0 = 120;
    gsm_signal s[160];
    for (int i = 0; i < 160; i++) {
        double t = (k * 160 + i) / 8000.0;
        f0 = 110 + 60 * sin(2 * M_PI * 0.7 * t);
        ph += 2 * M_PI * f0 / 8000.0;
        double v = 0;
        for (int h = 1; h <= 12; h++) v += sin(h * ph) / h;
        double env = 0.5 + 0.5 * sin(2 * M_PI * 1.3 * t);
        v = v * env * 9000 + ((int)(alea() % 2001) - 1000);
        if (k % 14 == 5) v *= 3.5;      /* loud frames: saturation paths */
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        s[i] = (gsm_signal)v;
    }
    gsm_encode(enc, s, fr);
}

static int t_dec(int n, FILE *vf)
{
    gsm ref = gsm_create(), enc = gsm_create();
    appeler("voc_init");
    const uint16_t D_PAR = (uint16_t)sym("D_PAR"), D_S = (uint16_t)sym("D_S");
    int ok = 0, premier = -1; long insn_max = 0;
    for (int k = 0; k < n; k++) {
        gsm_frame fr; gsm_signal p[76], att[160];
        trame(enc, k, fr);
        gsm_explode(ref, fr, p);
        gsm_decode(ref, fr, att);
        for (int i = 0; i < 76; i++) dsp->data[D_PAR + i] = (uint16_t)p[i];
        long ni = appeler("fr_dec");
        if (ni > insn_max) insn_max = ni;
        int egal = 1;
        for (int i = 0; i < 160; i++) if ((int16_t)dsp->data[D_S + i] != att[i]) { egal = 0; break; }
        ok += egal;
        if (!egal && premier < 0) {
            premier = k;
            printf("  1er ecart : trame %d\n   rom   :", k);
            for (int i = 0; i < 16; i++) printf(" %d", (int16_t)dsp->data[D_S + i]);
            printf("\n   libgsm:");
            for (int i = 0; i < 16; i++) printf(" %d", att[i]);
            printf("\n");
        }
        if (vf) {
            fprintf(vf, "%d ", k);
            for (int i = 0; i < 33; i++) fprintf(vf, "%02x", fr[i]);
            fprintf(vf, " %s\n", egal ? "ok" : "ECART");
        }
    }
    printf("[%s] dec : %d/%d trames de 160 echantillons identiques a gsm_decode (libgsm) ; %ld instructions au plus par trame\n",
           ok == n ? "PASS    " : "FAIL    ", ok, n, insn_max);
    gsm_destroy(ref); gsm_destroy(enc);
    return ok == n ? 0 : 1;
}

/* PCM of frame k: synthetic voice, full-scale noise, silence, a pure tone, square waves */
static void pcm(int k, gsm_signal *s)
{
    static double ph, ph2;
    int genre = k % 10;
    for (int i = 0; i < 160; i++) {
        double t = (k * 160 + i) / 8000.0, v;
        switch (genre) {
        case 3: v = (int)(alea() % 65536) - 32768; break;                  /* full-scale noise */
        case 6: v = 0; break;                                              /* silence */
        case 8: ph2 += 2 * M_PI * 1000 / 8000.0; v = 30000 * sin(ph2); break;
        case 7: ph2 += 2 * M_PI * (60 + 10 * (k % 7)) / 8000.0; v = 20000 * sin(ph2); break; /* low tone: |r| >= 31130 */
        case 9: v = ((k * 160 + i) / 23) % 2 ? 32767 : -32768; break;      /* square, saturates */
        default: {
            double f0 = 110 + 60 * sin(2 * M_PI * 0.7 * t);
            ph += 2 * M_PI * f0 / 8000.0;
            v = 0;
            for (int h = 1; h <= 12; h++) v += sin(h * ph) / h;
            v = v * (0.5 + 0.5 * sin(2 * M_PI * 1.3 * t)) * (genre == 5 ? 30000 : 9000)
                + ((int)(alea() % 2001) - 1000);
        } }
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        s[i] = (gsm_signal)v;
    }
}

static int t_enc(int n, FILE *vf)
{
    gsm ref = gsm_create();
    appeler("voc_init");
    const uint16_t E_SIN = (uint16_t)sym("E_SIN"), E_PAR = (uint16_t)sym("E_PAR");
    int ok = 0, premier = -1; long insn_max = 0;
    for (int k = 0; k < n; k++) {
        gsm_signal s[160], p[76]; gsm_frame fr;
        pcm(k, s);
        for (int i = 0; i < 160; i++) dsp->data[E_SIN + i] = (uint16_t)s[i];
        gsm_encode(ref, s, fr);
        gsm_explode(ref, fr, p);
        long ni = appeler("fr_enc");
        if (ni > insn_max) insn_max = ni;
        int egal = 1;
        for (int i = 0; i < 76; i++) if ((int16_t)dsp->data[E_PAR + i] != p[i]) { egal = 0; break; }
        ok += egal;
        if (!egal && premier < 0) {
            premier = k;
            printf("  1er ecart : trame %d (genre %d)\n   rom   :", k, k % 10);
            for (int i = 0; i < 76; i++) printf(" %d", (int16_t)dsp->data[E_PAR + i]);
            printf("\n   libgsm:");
            for (int i = 0; i < 76; i++) printf(" %d", p[i]);
            printf("\n");
        }
        if (vf) {
            fprintf(vf, "%d ", k);
            for (int i = 0; i < 33; i++) fprintf(vf, "%02x", fr[i]);
            fprintf(vf, " %s\n", egal ? "ok" : "ECART");
        }
    }
    printf("[%s] enc : %d/%d trames codees comme gsm_encode (libgsm), 76 parametres ; %ld instructions au plus par trame\n",
           ok == n ? "PASS    " : "FAIL    ", ok, n, insn_max);
    gsm_destroy(ref);
    return ok == n ? 0 : 1;
}

int main(int argc, char **argv)
{
    const char *rep = NULL, *vec = NULL, *quoi = "dec";
    int n = 1000;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--rom-dir") && i + 1 < argc) rep = argv[++i];
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) n = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--vecteurs") && i + 1 < argc) vec = argv[++i];
        else quoi = argv[i];
    }
    if (!rep) { fprintf(stderr, "vocodeur_test --rom-dir DIR [dec] [--frames N] [--vecteurs FICHIER]\n"); return 2; }
    if (charger(rep) < 0) return 2;
    const char *pf = getenv("VOCODEUR_PROFIL");
    if (pf) g_prof = calloc(65536, sizeof *g_prof);
    FILE *vf = vec ? fopen(vec, "w") : NULL;
    if (vf) fprintf(vf, "# vocodeur_test %s, graine 12345 : trame k, 33 octets (format libgsm), verdict\n", quoi);
    int r = 1;
    if (!strcmp(quoi, "dec")) r = t_dec(n, vf);
    else if (!strcmp(quoi, "enc")) r = t_enc(n, vf);
    else fprintf(stderr, "test inconnu : %s\n", quoi);
    if (vf) fclose(vf);
    if (g_prof) { FILE *f = fopen(pf, "w"); for (int i = 0; i < 65536; i++) if (g_prof[i]) fprintf(f, "%x %llu\n", i, (unsigned long long)g_prof[i]); fclose(f); }
    return r;
}
