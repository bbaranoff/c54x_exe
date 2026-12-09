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
W_PAGE0         .set    0800h           ; pages MCU -> DSP, 20 mots chacune
W_PAGE1         .set    0814h
DB_TASK_RA      .set    7
D_RACH          .set    NDB + 358       ; (ra << 8) | (bsic << 2), prim_rach.c
RACH_DSP_TASK   .set    10
; Sorties montantes lues par le banc (c54x_exe pont.c, tools/dsp_banc_commun.c) : ce sont les
; tampons de la ROM TI, gardes tels quels pour que le banc les trouve.
UL_CODE         .set    3F8Ah           ; bits codes, poids fort d'abord
TSP_SCRIPT      .set    3CC1h           ; 1C0Ah, 0, puis 16 mots de 10 bits (bits 15..6) | 06h
; Variables (DARAM)
V_PAGE          .set    2000h           ; base de la page W courante
V_RA            .set    2001h
V_BSIC          .set    2002h
V_REG           .set    2003h
V_H             .set    2004h           ; historique du codeur convolutif
V_N             .set    2005h           ; compteur
V_MOT           .set    2006h
BITS            .set    2010h           ; burst d'acces : 88 mots de 0/1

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
        PSHM    BL
        PSHM    BH
        PSHM    BG
        PSHM    AR2
        PSHM    AR3
        PSHM    AR4
        PSHM    ST0
        SSBX    SXM
        RSBX    OVM
        RSBX    FRCT
        LD      *(NDB_DSP_PAGE), A      ; B_GSM_PAGE (bit 0) : page a lire, B_GSM_TASK (bit 1)
        AND     #1, A
        ST      #W_PAGE0, *(V_PAGE)
        XC      2, ANEQ
        ST      #W_PAGE1, *(V_PAGE)
        NOP
        NOP
        ; RACH : d_task_ra (sans le bit 15 de dsp_task_iq_swap) == 10
        LD      *(V_PAGE), A
        ADD     #DB_TASK_RA, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #RACH_DSP_TASK, A
        BC      pas_rach, ANEQ
        CALL    rach
pas_rach:
        POPM    ST0
        POPM    AR4
        POPM    AR3
        POPM    AR2
        POPM    BG
        POPM    BH
        POPM    BL
        POPM    AG
        POPM    AH
        POPM    AL
        POPM    ST1
        POPM    ST0
        RETE


; ---------------------------------------------------------------------------------------------
; RACH (GSM 05.03 4.6, 05.02 5.2.7) : 8 bits d'info -> 6 bits de parite g(D) = D^6+D^5+D^3+D^2+D+1
; (reste inverse) XOR BSIC -> 4 bits de queue -> convolutif 1/2 (G0 = 1+D^3+D^4,
; G1 = 1+D+D^3+D^4) -> 36 bits. Burst : 8 queue etendue, 41 synchro, 36, 3 queue.
rach:
        LD      *(D_RACH), A
        AND     #0FFFFh, A
        SFTL    A, -8
        STL     A, *(V_RA)
        LD      *(D_RACH), A
        AND     #00FCh, A
        SFTL    A, -2
        STL     A, *(V_BSIC)
        ; queue etendue et synchro, depuis la table en memoire programme
        STM     #BITS, AR2
        RPT     #48
        MVPD    tab_rach, *AR2+
        ; parite : 8 bits de ra, poids faible d'abord
        ST      #0, *(V_REG)
        LD      *(V_RA), A
        STL     A, *(V_MOT)
        STM     #7, AR3
parite:
        LD      *(V_REG), A
        SFTL    A, -5
        XOR     *(V_MOT), A
        AND     #1, A
        LD      A, B                    ; B = bit de retour
        LD      *(V_REG), A
        SFTL    A, 1
        AND     #3Fh, A
        NEG     B
        AND     #2Fh, B
        XOR     B, A
        STL     A, *(V_REG)
        LD      *(V_MOT), A
        SFTL    A, -1
        STL     A, *(V_MOT)
        BANZ    parite, *AR3-
        ; codeur convolutif : u = ra (poids faible d'abord), P = ~reste ^ bsic (poids fort d'abord), 0000
        ST      #0, *(V_H)
        STM     #BITS + 49, AR4
        LD      *(V_RA), A
        STL     A, *(V_MOT)
        STM     #7, AR3
conv_ra:
        LD      *(V_MOT), A
        AND     #1, A
        CALL    conv
        LD      *(V_MOT), A
        SFTL    A, -1
        STL     A, *(V_MOT)
        BANZ    conv_ra, *AR3-
        LD      *(V_REG), A
        XOR     #3Fh, A
        XOR     *(V_BSIC), A
        AND     #3Fh, A
        SFTL    A, 10                   ; bit 5 de P en bit 15
        STL     A, *(V_MOT)
        STM     #5, AR3
conv_p:
        LD      *(V_MOT), A
        AND     #0FFFFh, A
        SFTL    A, -15
        AND     #1, A
        CALL    conv
        LD      *(V_MOT), A
        SFTL    A, 1
        STL     A, *(V_MOT)
        BANZ    conv_p, *AR3-
        STM     #3, AR3
conv_q:
        LD      #0, A
        CALL    conv
        BANZ    conv_q, *AR3-
        ; 3 bits de queue
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ; 36 bits codes en UL_CODE, poids fort d'abord
        STM     #BITS + 49, AR2
        STM     #UL_CODE, AR4
        LD      #36, A
        CALL    paquets16
        ; script TSP : 8 uns, les 88 bits, des uns jusqu'a 160
        ST      #1C0Ah, *(TSP_SCRIPT)
        ST      #0, *(TSP_SCRIPT + 1)
        CALL    tsp_rach
        RET

; conv : A = u (0/1). Met a jour V_H (bit 0 = u(k), 1 = u(k-1), 3 = u(k-3), 4 = u(k-4)) et ecrit
; c(2k) = u(k)^u(k-3)^u(k-4), c(2k+1) = u(k)^u(k-1)^u(k-3)^u(k-4) en *AR4+.
conv:
        LD      *(V_H), B
        SFTL    B, 1
        OR      A, B
        AND     #1Fh, B
        STL     B, *(V_H)
        AND     #19h, B
        CALL    parite5
        STL     B, *AR4+
        LD      *(V_H), B
        AND     #1Bh, B
        CALL    parite5
        STL     B, *AR4+
        RET

; parite5 : B = parite des 5 bits bas de B (A preserve)
parite5:
        PSHM    AL
        PSHM    AH
        PSHM    AG
        LD      B, A
        SFTL    A, -1
        XOR     A, B
        LD      B, A
        SFTL    A, -2
        XOR     A, B
        LD      B, A
        SFTL    A, -4
        XOR     A, B
        AND     #1, B
        POPM    AG
        POPM    AH
        POPM    AL
        RET

; paquets16 : A bits de *AR2+ (0/1) ranges par 16 en *AR4+, poids fort d'abord ; le dernier mot
; partiel est cadre a gauche.
paquets16:
        STL     A, *(V_N)
        LD      #0, B
        STM     #15, AR3
p16_bit:
        SFTL    B, 1
        OR      *AR2+, B
        LD      *(V_N), A
        SUB     #1, A
        STL     A, *(V_N)
        BC      p16_fin, AEQ
        BANZ    p16_bit, *AR3-
        STL     B, *AR4+
        LD      #0, B
        STM     #15, AR3
        B       p16_bit
p16_fin:
        ; cadrer a gauche : AR3 = 16 - (bits du mot) decalages restent a faire
p16_cadre:
        BANZ    p16_dec, *AR3-
        STL     B, *AR4+
        RET
p16_dec:
        SFTL    B, 1
        B       p16_cadre

; tsp_rach : 160 bits = 8 uns, BITS[0..87], 64 uns ; 16 mots (10 bits en 15..6) | 06h en
; TSP_SCRIPT + 2.
tsp_rach:
        STM     #TSP_SCRIPT + 2, AR4
        STM     #BITS, AR2
        ST      #0, *(V_N)              ; rang du bit dans le flux (0..159)
        STM     #15, AR3                ; 16 mots
tsp_mot:
        LD      #0, B
        ST      #9, *(V_MOT)
tsp_bit:
        SFTL    B, 1
        LD      *(V_N), A
        SUB     #8, A
        BC      tsp_un, ALT             ; rang < 8 : un
        SUB     #88, A
        BC      tsp_un, AGEQ            ; rang >= 96 : un
        OR      *AR2+, B
        B       tsp_suite
tsp_un:
        OR      #1, B
tsp_suite:
        LD      *(V_N), A
        ADD     #1, A
        STL     A, *(V_N)
        LD      *(V_MOT), A
        SUB     #1, A
        STL     A, *(V_MOT)
        BC      tsp_bit, AGEQ
        SFTL    B, 6
        OR      #6, B
        STL     B, *AR4+
        BANZ    tsp_mot, *AR3-
        RET

; queue etendue 00111010 puis synchro (05.02 5.2.7), un bit par mot, lus par MVPD
tab_rach:
        .word   0,0,1,1,1,0,1,0
        .word   0,1,0,0,1,0,1,1, 0,1,1,1,1,1,1,1, 1,0,0,1,1,0,0,1
        .word   1,0,1,0,1,0,1,0, 0,0,1,1,1,1,0,0, 0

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
