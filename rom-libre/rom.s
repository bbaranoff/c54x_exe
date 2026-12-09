; SPDX-License-Identifier: GPL-2.0-or-later
; Copyright (C) 2026 Bastien Baranoff
;
; rom.s - ROM libre du DSP Calypso (C54x), ecrite de zero. Version 0 : demarrage, chargeur,
; boucle IDLE, interruption trame. Aucune tache GSM encore (voir l1rom/ pour leur ecriture en C).
;
; Contrat, d'apres osmocom-bb calypso/dsp.c et dsp_api.h (API RAM vue du DSP en 0800h) :
;   chargeur : BL_STATUS = API 07FFh (0FFFh), BL_ADDR_LO = API 07FEh (0FFEh) ;
;              le DSP pose BL_STATUS_IDLE (1), l'ARM ecrit BL_CMD_COPY_BLOCK (2) avec
;              l'adresse de depart (DSP_START = 7000h, taille 0) : on y saute.
;   NDB en API 00D4h (08D4h) : d_dsp_page +0, d_error_status +1, d_version_number1/2 +6/+7.
;   IT trame TPU : INT8, vecteur 28 (IPTR*80h + 70h), bit 12 de IMR/IFR.

        .mmregs
API_BL_STATUS   .set    0FFFh
API_BL_ADDR_LO  .set    0FFEh
NDB             .set    08D4h
NDB_DSP_PAGE    .set    NDB + 0
NDB_ERROR       .set    NDB + 1
NDB_VERSION1    .set    NDB + 6
NDB_VERSION2    .set    NDB + 7
VERSION1        .set    3606h           ; version du contrat d'API (calypso_api.h API_VERSION_VALUE)
VERSION2        .set    0F001h          ; identite : ROM libre "F0", version 1 (la ROM TI met 0000h)
IMR_TRAME       .set    1000h           ; bit 12

        .sect   ".text"                 ; PROM0, 7000h : point d'entree DSP_START
debut:
        SSBX    INTM
        ST      #VERSION1, *(NDB_VERSION1)
        ST      #VERSION2, *(NDB_VERSION2)
        ST      #0, *(NDB_ERROR)
        STM     #0FFFFh, IFR            ; rien en attente
        STM     #IMR_TRAME, IMR         ; seule l'IT trame
        RSBX    INTM
boucle:
        IDLE    1
        B       boucle

; IT trame : lit la page de l'ARM. Version 0 : aucune tache executee.
it_trame:
        PSHM    ST0
        PSHM    ST1
        PSHM    AL
        PSHM    AH
        PSHM    AG
        LD      *(NDB_DSP_PAGE), A      ; B_GSM_PAGE (bit 0) : page ecrite, B_GSM_TASK (bit 1)
        POPM    AG
        POPM    AH
        POPM    AL
        POPM    ST1
        POPM    ST0
        RETE

        .sect   ".boot"                 ; PDROM, E000h : chargeur, atteint par le vecteur RESET
chargeur:
        SSBX    INTM
        STM     #1100h, SP
        ST      #1, *(API_BL_STATUS)    ; BL_STATUS_IDLE
attente:
        LD      *(API_BL_STATUS), A
        SUB     #2, A                   ; BL_CMD_COPY_BLOCK ?
        BC      attente, ANEQ
        LD      *(API_BL_ADDR_LO), A
        AND     #0FFFFh, A
        BACC    A

        .sect   ".vect"                 ; FF80h : 32 vecteurs de 4 mots (IPTR = 1FFh au reset)
        B       chargeur                ; 0 : RESET
        NOP
        NOP
        .loop   27                      ; 1 a 27 : NMI, SINT17..30, INT0..3, TINT, ... : retour
        RETE
        NOP
        NOP
        NOP
        .endloop
        B       it_trame                ; 28 : INT8, IT trame TPU
        NOP
        NOP
        .loop   3                       ; 29 a 31
        RETE
        NOP
        NOP
        NOP
        .endloop
