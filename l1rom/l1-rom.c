/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright (C) 2026 Bastien Baranoff */
/*
 * l1-rom.c -- reecriture libre des taches L1 de la ROM DSP du Calypso.
 *
 * Ecrit depuis GSM 05.02 / 05.03 et le contrat de l'API RAM (dsp_api.h
 * d'OsmocomBB), verifie contre la ROM en boite noire (mode shadow).
 * Aucun code derive du desassemblage de la ROM.
 *
 * Etat : repartiteur + selecteur + primitives Q15 + tache RACH.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "l1-rom.h"

/* ------------------------------------------------------------------ */
/* 1. Primitives virgule fixe (semantique C54x : OVM=1, SXM=1, FRCT=1) */
/* ------------------------------------------------------------------ */

static inline int16_t q_sat16(int32_t x)
{
	if (x > 32767) return 32767;
	if (x < -32768) return -32768;
	return (int16_t)x;
}

static inline int32_t q_sat32(int64_t x)
{
	if (x > INT32_MAX) return INT32_MAX;
	if (x < INT32_MIN) return INT32_MIN;
	return (int32_t)x;
}

int16_t q_add(int16_t a, int16_t b) { return q_sat16((int32_t)a + b); }
int16_t q_sub(int16_t a, int16_t b) { return q_sat16((int32_t)a - b); }

/* Q15 x Q15 -> Q31 (FRCT=1 : decalage a gauche de 1, sature sur -1 x -1) */
int32_t q_lmult(int16_t a, int16_t b)
{
	return q_sat32(((int64_t)a * b) << 1);
}

int32_t q_lmac(int32_t acc, int16_t a, int16_t b)
{
	return q_sat32((int64_t)acc + q_lmult(a, b));
}

/* Q31 -> Q15 avec arrondi (equivalent RND puis lecture de AH) */
int16_t q_round(int32_t x)
{
	return (int16_t)(q_sat32((int64_t)x + 0x8000) >> 16);
}

/* ------------------------------------------------------------------ */
/* 2. Selecteur : rom | c | shadow, par tache                          */
/* ------------------------------------------------------------------ */

static enum l1_impl impl[L1_TASK__COUNT];	/* tout a L1_IMPL_ROM par defaut */

static const char *const task_names[L1_TASK__COUNT] = {
	[L1_TASK_RACH] = "rach",
	[L1_TASK_DCCH_UL] = "dcch",
	/* a venir : "fb", "sb", "nb", "pm", "tch", ... */
};

void l1rom_set_impl(enum l1_task t, enum l1_impl i)
{
	if (t < L1_TASK__COUNT)
		impl[t] = i;
}

enum l1_impl l1rom_get_impl(enum l1_task t)
{
	return t < L1_TASK__COUNT ? impl[t] : L1_IMPL_ROM;
}

/* L1ROM="rach=shadow,fb=c" ; tache absente = rom */
void l1rom_config_from_env(void)
{
	const char *env = getenv("L1ROM");
	char buf[256], *tok, *save;

	if (!env)
		return;
	strncpy(buf, env, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	for (tok = strtok_r(buf, ",", &save); tok; tok = strtok_r(NULL, ",", &save)) {
		char *eq = strchr(tok, '=');
		enum l1_impl i;
		int t;

		if (!eq)
			continue;
		*eq++ = '\0';
		if (!strcmp(eq, "c")) i = L1_IMPL_C;
		else if (!strcmp(eq, "shadow")) i = L1_IMPL_SHADOW;
		else i = L1_IMPL_ROM;
		for (t = 0; t < L1_TASK__COUNT; t++)
			if (task_names[t] && !strcmp(tok, task_names[t]))
				impl[t] = i;
	}
}

/* ------------------------------------------------------------------ */
/* 3. Tache RACH (GSM 05.03 par. 4.6, GSM 05.02 par. 5.2.7)            */
/* ------------------------------------------------------------------ */

/* Bits de queue etendus puis sequence de synchro, GSM 05.02 par. 5.2.7 */
static const uint8_t rach_ext_tail[8] = { 0,0,1,1,1,0,1,0 };
static const uint8_t rach_sync[41] = {
	0,1,0,0,1,0,1,1, 0,1,1,1,1,1,1,1, 1,0,0,1,1,0,0,1,
	1,0,1,0,1,0,1,0, 0,0,1,1,1,1,0,0, 0,
};

/*
 * Codage canal : 8 bits d'info -> 36 bits codes.
 *  - 6 bits de parite, g(D) = D^6 + D^5 + D^3 + D^2 + D + 1, reste = tout a 1
 *  - parite XOR BSIC (b(0) = poids fort)
 *  - 4 bits de queue
 *  - convolutif 1/2 : G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4
 */
void l1_rach_encode(uint8_t coded[L1_RACH_CODED_BITS], uint8_t ra, uint8_t bsic)
{
	uint8_t u[18];
	unsigned int reg = 0;
	int k;

	for (k = 0; k < 8; k++)
		u[k] = (ra >> k) & 1;			/* d(0) = poids faible */

	/* division par g(D), registre a 6 bits ; g sans le terme D^6 = 0x2f */
	for (k = 0; k < 8; k++) {
		unsigned int fb = ((reg >> 5) & 1) ^ u[k];
		reg = (reg << 1) & 0x3f;
		if (fb)
			reg ^= 0x2f;
	}
	for (k = 0; k < 6; k++) {
		uint8_t p = !((reg >> (5 - k)) & 1);	/* reste inverse */
		u[8 + k] = p ^ ((bsic >> (5 - k)) & 1);
	}
	for (k = 14; k < 18; k++)
		u[k] = 0;

#define U(i) ((i) < 0 ? 0 : u[i])
	for (k = 0; k < 18; k++) {
		coded[2 * k]     = U(k) ^ U(k - 3) ^ U(k - 4);
		coded[2 * k + 1] = U(k) ^ U(k - 1) ^ U(k - 3) ^ U(k - 4);
	}
#undef U
}

/* Burst d'acces : 8 queue etendue + 41 synchro + 36 codes + 3 queue = 88 */
void l1_rach_burst(uint8_t burst[L1_RACH_BURST_BITS], uint8_t ra, uint8_t bsic)
{
	memcpy(burst, rach_ext_tail, 8);
	memcpy(burst + 8, rach_sync, 41);
	l1_rach_encode(burst + 49, ra, bsic);
	memset(burst + 85, 0, 3);
}

static void task_rach(struct l1rom *l1)
{
	uint16_t d_rach = l1->api[L1_API_NDB + L1_NDB_D_RACH];
	uint8_t burst[L1_RACH_BURST_BITS];

	/* contrat cote ARM (prim_rach.c) : d_rach = (ra << 8) | (bsic << 2) */
	l1_rach_burst(burst, d_rach >> 8, (d_rach >> 2) & 0x3f);

	if (l1->tx_burst)
		l1->tx_burst(l1->priv, L1_TASK_RACH, burst, L1_RACH_BURST_BITS);
}

/* ------------------------------------------------------------------ */
/* 3 bis. SDCCH et SACCH montants (GSM 05.03 par. 4.1, GSM 05.02 5.2.3) */
/* ------------------------------------------------------------------ */

/*
 * Codage canal d'un bloc de 184 bits -> 456 bits :
 *  - code de Fire, g(D) = (D^23 + 1)(D^17 + D^3 + 1) = D^40 + D^26 + D^23 + D^17 + D^3 + 1,
 *    40 bits de parite, reste inverse (par. 4.1.2)
 *  - 4 bits de queue a zero
 *  - convolutif 1/2 : G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4 (par. 4.1.3)
 * Les bits du bloc L2 sont pris octet par octet, poids faible d'abord : d(k) = bit k%8 de l'octet
 * k/8.
 */
void l1_xcch_encode(uint8_t coded[L1_XCCH_CODED_BITS], const uint8_t l2[23])
{
	uint8_t u[228];
	uint64_t reg = 0;
	const uint64_t g = 0x0004820009ULL;	/* g sans le terme D^40 */
	int k;

	for (k = 0; k < 184; k++)
		u[k] = (l2[k / 8] >> (k % 8)) & 1;
	for (k = 0; k < 184; k++) {
		unsigned int fb = (unsigned int)((reg >> 39) & 1) ^ u[k];
		reg = (reg << 1) & 0xffffffffffULL;
		if (fb)
			reg ^= g;
	}
	for (k = 0; k < 40; k++)
		u[184 + k] = !((reg >> (39 - k)) & 1);
	for (k = 224; k < 228; k++)
		u[k] = 0;

#define U(i) ((i) < 0 ? 0 : u[i])
	for (k = 0; k < 228; k++) {
		coded[2 * k]     = U(k) ^ U(k - 3) ^ U(k - 4);
		coded[2 * k + 1] = U(k) ^ U(k - 1) ^ U(k - 3) ^ U(k - 4);
	}
#undef U
}

/*
 * Burst b (0..3) du bloc : entrelacement diagonal par blocs (par. 4.1.4),
 * c(k) va au burst k mod 4, position j = 2((49k) mod 57) + ((k mod 8) div 4) ;
 * puis 57 bits, les deux bits de vol a 1 (par. 4.1.5), 57 bits.
 */
void l1_xcch_burst(uint8_t burst[L1_NB_BITS], const uint8_t coded[L1_XCCH_CODED_BITS], int b)
{
	uint8_t e[114];
	int k;

	for (k = 0; k < L1_XCCH_CODED_BITS; k++)
		if ((k & 3) == b)
			e[2 * ((49 * k) % 57) + ((k & 7) >> 2)] = coded[k];
	memcpy(burst, e, 57);
	burst[57] = 1;
	burst[58] = 1;
	memcpy(burst + 59, e + 57, 57);
}

/* Retour : 1 si la tache est faite ici, 0 si elle reste a la ROM (chiffrement, pas encore ecrit). */
static int task_dcch_ul(struct l1rom *l1, int burst_id)
{
	uint8_t burst[L1_NB_BITS];

	if (l1->api[L1_API_NDB + L1_NDB_D_A5MODE] != 0)
		return 0;			/* A5 : pas encore dans l1rom */
	if (burst_id == 0) {
		/* contrat cote ARM (prim_tx_nb.c) : a_cu = 3 mots d'en-tete puis les 23 octets,
		 * deux par mot, le premier en poids faible (dsp_memcpy_to_api, be = 0) */
		const uint16_t *cu = &l1->api[L1_API_NDB + L1_NDB_A_CU + 3];
		uint8_t l2[23];
		int i;

		for (i = 0; i < 23; i++)
			l2[i] = (uint8_t)(cu[i / 2] >> (8 * (i & 1)));
		l1_xcch_encode(l1->xcch, l2);
		l1->xcch_pret = 1;
	}
	if (!l1->xcch_pret || burst_id < 0 || burst_id > 3)
		return 0;
	l1_xcch_burst(burst, l1->xcch, burst_id);
	if (l1->tx_burst)
		l1->tx_burst(l1->priv, L1_TASK_DCCH_UL, burst, L1_NB_BITS);
	return 1;
}

/* ------------------------------------------------------------------ */
/* 4. Repartiteur : appele a chaque interruption de trame              */
/* ------------------------------------------------------------------ */

/*
 * Lit la page d'ecriture courante (MCU -> DSP), execute en C les taches
 * dont le selecteur n'est pas "rom".
 *
 * Retour : masque des taches que la ROM NE doit PAS executer (impl = c).
 * En shadow, la ROM tourne aussi : l'appelant compare sa sortie avec ce
 * que tx_burst a recu.
 */
uint32_t l1rom_frame(struct l1rom *l1, int w_page)
{
	const uint16_t *db = &l1->api[w_page ? L1_API_W_PAGE_1 : L1_API_W_PAGE_0];
	uint32_t taken = 0;

	if ((db[L1_DB_D_TASK_RA] & L1_TASK_MASK) == L1_RACH_DSP_TASK && impl[L1_TASK_RACH] != L1_IMPL_ROM) {
		task_rach(l1);
		if (impl[L1_TASK_RACH] == L1_IMPL_C)
			taken |= 1u << L1_TASK_RACH;
	}

	{
		uint16_t tu = db[L1_DB_D_TASK_U] & L1_TASK_MASK;

		if ((tu == L1_DUL_DSP_TASK || tu == L1_AUL_DSP_TASK) && impl[L1_TASK_DCCH_UL] != L1_IMPL_ROM &&
		    task_dcch_ul(l1, db[L1_DB_D_BURST_U]) && impl[L1_TASK_DCCH_UL] == L1_IMPL_C)
			taken |= 1u << L1_TASK_DCCH_UL;
	}

	/* a venir, meme forme : d_task_md (PM/FB/SB), d_task_d */

	return taken;
}
