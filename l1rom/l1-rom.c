/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright (C) 2026 Bastien Baranoff */
/*
 * l1-rom.c -- free rewrite of the L1 tasks of the Calypso DSP ROM.
 *
 * The coding is written from GSM 05.02 / 05.03, the API RAM layout from
 * OsmocomBB's dsp_api.h. It is checked against the TI ROM as a black box
 * (shadow mode: the same inputs to both, the outputs compared), not against
 * its instructions. No TI ROM code is copied or translated here. The project
 * does disassemble and trace the TI ROM elsewhere (to debug the emulator, and
 * to record the interface contract in rom-libre/CONTRAT-RX.md), so this is
 * interoperability work, not a strict two-team clean room.
 *
 * Status: dispatcher + selector + Q15 primitives + RACH and SDCCH / SACCH uplink tasks.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "l1-rom.h"

/* ------------------------------------------------------------------ */
/* 1. Fixed-point primitives (C54x semantics: OVM=1, SXM=1, FRCT=1)    */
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

/* Q15 x Q15 -> Q31 (FRCT=1: shift left by 1, saturates on -1 x -1) */
int32_t q_lmult(int16_t a, int16_t b)
{
	return q_sat32(((int64_t)a * b) << 1);
}

int32_t q_lmac(int32_t acc, int16_t a, int16_t b)
{
	return q_sat32((int64_t)acc + q_lmult(a, b));
}

/* Q31 -> Q15 with rounding (as RND then reading AH) */
int16_t q_round(int32_t x)
{
	return (int16_t)(q_sat32((int64_t)x + 0x8000) >> 16);
}

/* ------------------------------------------------------------------ */
/* 2. Selector: rom | c | shadow, per task                            */
/* ------------------------------------------------------------------ */

static enum l1_impl impl[L1_TASK__COUNT];	/* all L1_IMPL_ROM by default */

static const char *const task_names[L1_TASK__COUNT] = {
	[L1_TASK_RACH] = "rach",
	[L1_TASK_DCCH_UL] = "dcch",
	/* to come: "fb", "sb", "nb", "pm", "tch", ... */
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

/* L1ROM="rach=shadow,fb=c"; a task not listed = rom */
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
/* 3. RACH task (GSM 05.03 par. 4.6, GSM 05.02 par. 5.2.7)            */
/* ------------------------------------------------------------------ */

/* Extended tail bits then sync sequence, GSM 05.02 par. 5.2.7 */
static const uint8_t rach_ext_tail[8] = { 0,0,1,1,1,0,1,0 };
static const uint8_t rach_sync[41] = {
	0,1,0,0,1,0,1,1, 0,1,1,1,1,1,1,1, 1,0,0,1,1,0,0,1,
	1,0,1,0,1,0,1,0, 0,0,1,1,1,1,0,0, 0,
};

/*
 * Channel coding: 8 info bits -> 36 coded bits.
 *  - 6 parity bits, g(D) = D^6 + D^5 + D^3 + D^2 + D + 1, remainder = all ones
 *  - parity XOR BSIC (b(0) = MSB)
 *  - 4 tail bits
 *  - rate 1/2 convolutional: G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4
 */
void l1_rach_encode(uint8_t coded[L1_RACH_CODED_BITS], uint8_t ra, uint8_t bsic)
{
	uint8_t u[18];
	unsigned int reg = 0;
	int k;

	for (k = 0; k < 8; k++)
		u[k] = (ra >> k) & 1;			/* d(0) = LSB */

	/* division by g(D), 6-bit register; g without the D^6 term = 0x2f */
	for (k = 0; k < 8; k++) {
		unsigned int fb = ((reg >> 5) & 1) ^ u[k];
		reg = (reg << 1) & 0x3f;
		if (fb)
			reg ^= 0x2f;
	}
	for (k = 0; k < 6; k++) {
		uint8_t p = !((reg >> (5 - k)) & 1);	/* inverted remainder */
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

/* Access burst: 8 extended tail + 41 sync + 36 coded + 3 tail = 88 */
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

	/* ARM-side contract (prim_rach.c): d_rach = (ra << 8) | (bsic << 2) */
	l1_rach_burst(burst, d_rach >> 8, (d_rach >> 2) & 0x3f);

	if (l1->tx_burst)
		l1->tx_burst(l1->priv, L1_TASK_RACH, burst, L1_RACH_BURST_BITS);
}

/* ------------------------------------------------------------------ */
/* 3a. Uplink SDCCH and SACCH (GSM 05.03 par. 4.1, GSM 05.02 5.2.3)   */
/* ------------------------------------------------------------------ */

/*
 * Channel coding of a 184-bit block -> 456 bits:
 *  - Fire code, g(D) = (D^23 + 1)(D^17 + D^3 + 1) = D^40 + D^26 + D^23 + D^17 + D^3 + 1,
 *    40 parity bits, inverted remainder (par. 4.1.2)
 *  - 4 zero tail bits
 *  - rate 1/2 convolutional: G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4 (par. 4.1.3)
 * The bits of the L2 block are taken byte by byte, LSB first: d(k) = bit k%8 of byte
 * k/8.
 */
void l1_xcch_encode(uint8_t coded[L1_XCCH_CODED_BITS], const uint8_t l2[23])
{
	uint8_t u[228];
	uint64_t reg = 0;
	const uint64_t g = 0x0004820009ULL;	/* g without the D^40 term */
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
 * Burst b (0..3) of the block: block diagonal interleaving (par. 4.1.4),
 * c(k) goes to burst k mod 4, position j = 2((49k) mod 57) + ((k mod 8) div 4);
 * then 57 bits, the two stealing flags at 1 (par. 4.1.5), 57 bits.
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

/* Returns 1 if the task is done here, 0 if it is left to the ROM (ciphering, not written in C). */
static int task_dcch_ul(struct l1rom *l1, int burst_id)
{
	uint8_t burst[L1_NB_BITS];

	if (l1->api[L1_API_NDB + L1_NDB_D_A5MODE] != 0)
		return 0;			/* A5: not in l1rom */
	if (burst_id == 0) {
		/* ARM-side contract (prim_tx_nb.c): a_cu = 3 header words then the 23 bytes,
		 * two per word, the first in the low byte (dsp_memcpy_to_api, be = 0) */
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
/* 4. Dispatcher: called at each frame interrupt                     */
/* ------------------------------------------------------------------ */

/*
 * Reads the current write page (MCU -> DSP), runs in C the tasks whose
 * selector is not "rom".
 *
 * Returns the mask of the tasks the ROM must NOT run (impl = c).
 * In shadow mode the ROM runs too: the caller compares its output with
 * what tx_burst received.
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

	/* to come, same form: d_task_md (PM/FB/SB), d_task_d */

	return taken;
}
