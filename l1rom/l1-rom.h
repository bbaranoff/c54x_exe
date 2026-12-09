/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright (C) 2026 Bastien Baranoff
 * Contrat de l'API RAM du DSP Calypso, d'apres dsp_api.h d'OsmocomBB. */
#pragma once
#include <stdint.h>

/*
 * Contrat de l'API RAM, en mots de 16 bits, relatif au debut de l'API RAM
 * (0x0800 dans l'espace donnees du DSP).
 * Verifie contre dsp_api.h d'OsmocomBB (offsetof, 2026-12-09) ; tools/dsp_tester.c le
 * reverifie a la compilation (_Static_assert).
 */
#define L1_API_W_PAGE_0		0x0000	/* MCU -> DSP, page 0 */
#define L1_API_W_PAGE_1		0x0014	/* MCU -> DSP, page 1 */
#define L1_API_R_PAGE_0		0x0028	/* DSP -> MCU, page 0 */
#define L1_API_R_PAGE_1		0x003c	/* DSP -> MCU, page 1 */
#define L1_API_NDB		0x00d4
#define L1_API_PARAM		0x0431

/* T_DB_MCU_TO_DSP */
#define L1_DB_D_TASK_D		0
#define L1_DB_D_BURST_D		1
#define L1_DB_D_TASK_U		2
#define L1_DB_D_BURST_U		3
#define L1_DB_D_TASK_MD		4
#define L1_DB_D_BACKGROUND	5
#define L1_DB_D_DEBUG		6
#define L1_DB_D_TASK_RA		7
#define L1_DB_D_FN		8
#define L1_DB_D_CTRL_TCH	9

/* NDB : offsetof(T_NDB_MCU_DSP, d_rach) / 2 */
#define L1_NDB_D_RACH		358

/* NDB : en-tete (3 mots) + 23 octets du bloc montant SDCCH/SACCH ; mode A5 */
#define L1_NDB_A_CU		306	/* offsetof(T_NDB_MCU_DSP, a_cu) / 2 */
#define L1_NDB_D_A5MODE		231	/* offsetof(T_NDB_MCU_DSP, d_a5mode) / 2 */

#define L1_RACH_DSP_TASK	10	/* RACH_DSP_TASK, l1_environment.h */
#define L1_AUL_DSP_TASK		11	/* SACCH montant */
#define L1_DUL_DSP_TASK		12	/* SDCCH montant */
/* dsp_task_iq_swap() (calypso/dsp.c) peut poser le bit 15 d'une tache : il ne fait pas partie
 * du numero de tache */
#define L1_TASK_MASK		0x7fff

#define L1_RACH_CODED_BITS	36
#define L1_RACH_BURST_BITS	88

enum l1_task {
	L1_TASK_RACH,
	L1_TASK_DCCH_UL,	/* SDCCH et SACCH montants (DUL, AUL) */
	L1_TASK__COUNT
};

enum l1_impl {
	L1_IMPL_ROM,	/* la ROM TI seule */
	L1_IMPL_C,	/* ce fichier seul */
	L1_IMPL_SHADOW,	/* les deux, on compare */
};

struct l1rom {
	uint16_t *api;	/* vue de l'API RAM partagee */
	void *priv;
	/* bits de burst a emettre (un bit par octet), avant modulation */
	void (*tx_burst)(void *priv, enum l1_task task, const uint8_t *bits, int n);
	/* bloc montant SDCCH/SACCH en cours : code au burst 0, emis en 4 bursts */
	uint8_t xcch[456];
	int xcch_pret;
};

void l1rom_set_impl(enum l1_task t, enum l1_impl i);
enum l1_impl l1rom_get_impl(enum l1_task t);
void l1rom_config_from_env(void);
uint32_t l1rom_frame(struct l1rom *l1, int w_page);

void l1_rach_encode(uint8_t coded[L1_RACH_CODED_BITS], uint8_t ra, uint8_t bsic);
void l1_rach_burst(uint8_t burst[L1_RACH_BURST_BITS], uint8_t ra, uint8_t bsic);

#define L1_XCCH_CODED_BITS	456
#define L1_NB_BITS		116	/* 57 donnees, 2 vol, 57 donnees */
void l1_xcch_encode(uint8_t coded[L1_XCCH_CODED_BITS], const uint8_t l2[23]);
void l1_xcch_burst(uint8_t burst[L1_NB_BITS], const uint8_t coded[L1_XCCH_CODED_BITS], int b);

int16_t q_add(int16_t a, int16_t b);
int16_t q_sub(int16_t a, int16_t b);
int32_t q_lmult(int16_t a, int16_t b);
int32_t q_lmac(int32_t acc, int16_t a, int16_t b);
int16_t q_round(int32_t x);
