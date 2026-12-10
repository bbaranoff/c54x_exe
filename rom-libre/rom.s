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
DB_TASK_U       .set    2
DB_BURST_U      .set    3
NDB_A_CU        .set    NDB + 306       ; 3 mots d'en-tete puis 23 octets, deux par mot (poids faible d'abord)
NDB_A5MODE      .set    NDB + 231
AUL_DSP_TASK    .set    11
DUL_DSP_TASK    .set    12
UL_MODE         .set    3FACh           ; 3 : bloc xCCH
UL_PTR          .set    3D9Bh           ; 4280h + 8 * ((burst + 1) mod 4)
V_U             .set    2100h           ; 228 bits : 184 donnees, 40 parite, 4 queue
V_C             .set    2200h           ; 456 bits codes
V_E             .set    2400h           ; 114 bits du burst entrelace
V_BURST         .set    2007h
R_PAGE0         .set    0828h           ; pages DSP -> MCU
R_PAGE1         .set    083Ch
DB_TASK_MD      .set    4
R_A_PM          .set    12
CHECKSUM_DSP_TASK .set  33
V_RPAGE         .set    2009h
V_M             .set    2008h
; Recherche FB (FCCH)
FB_DSP_TASK     .set    5
NDB_FB_DET      .set    NDB + 36        ; d_fb_det (0x08F8)
NDB_SYNC_DEMOD  .set    NDB + 38        ; a_sync_demod : TOA, PM, ANGLE, SNR (0x08FA..)
IMR_DMA         .set    4000h           ; INT10n, fin de transfert DMA2 (vecteur 30, bit 14)
DMA_BUF         .set    0CCEh           ; AAD 099Ch octets dans l'API -> donnees 0800h + 04CEh
FB_ECH_IT       .set    96              ; deux pages de 48 echantillons complexes par IT
FB_SUITE        .set    100             ; echantillons consecutifs a Im(z[n] conj(z[n-1])) > 0
FB_TRAMES       .set    14              ; trames de recherche au plus (le firmware lit 12 essais)
V_SRE           .set    2030h           ; somme de Re(c) sur la suite (32 bits, adresse paire)
V_SIM           .set    2032h           ; somme de Im(c)
V_NUM           .set    2034h
V_FB            .set    2036h           ; 1 : recherche en cours
V_FB_TR         .set    2037h           ; trames depuis l'armement
V_IDX           .set    2038h           ; rang de l'echantillon depuis l'armement
V_RUN           .set    2039h
V_DEB           .set    203Ah           ; rang du debut de la suite
V_I             .set    203Bh
V_Q             .set    203Ch
V_PI            .set    203Dh
V_PQ            .set    203Eh
V_DEN           .set    203Fh
V_TMP           .set    2040h
V_NEG           .set    2041h
V_RE            .set    2042h           ; Re(c) de l'echantillon (32 bits)
V_PAGE_DMA      .set    2044h           ; prochaine page a lire (0 ou 1)
FB_PAGE         .set    48              ; echantillons complexes par page
FB_SAUT         .set    16              ; echantillons du debut de la suite hors de la somme (transitoire)

; Lecture du SB (SCH)
SB_DSP_TASK     .set    6
SB_N            .set    191             ; echantillons complexes de la fenetre (ALGTH 02FCh octets)
SB_R            .set    3000h           ; 191 echantillons (Re, Im) cadres et derotes
SB_C            .set    3180h           ; 48 correlations (Re, Im) avec la sequence d'entrainement
SB_P            .set    31E0h           ; 48 energies, 32 bits
SB_E            .set    3240h           ; 32 valeurs attendues (Re, Im)
SB_PM           .set    3280h           ; 16 metriques de chemin, 32 bits
SB_NPM          .set    32A0h
SB_HIST         .set    3500h           ; un mot de decisions par pas (228 au plus)
SB_CODE         .set    3300h           ; 78 bits codes
SB_A            .set    3380h           ; sequence d'entrainement, 64 mots +1 / -1
SB_CT           .set    3400h           ; sorties du codeur par v : 32 mots c(2k), 32 mots c(2k+1)
SB_SEG          .set    3600h           ; bits decides par un passage de Viterbi (228 au plus)
V_SB_RPAGE      .set    2070h           ; page R de la commande
V_M0            .set    2071h
V_BEST          .set    2072h           ; 32 bits
V_MET           .set    2074h           ; 32 bits
V_PTR           .set    2077h
V_CNT           .set    2078h
V_NS            .set    2079h
V_W             .set    207Ah
V_XR            .set    207Bh
V_XI            .set    207Ch
V_MODE          .set    207Dh
V_S             .set    207Eh
V_D             .set    207Fh
V_BIT           .set    2080h
V_STEP          .set    2081h
V_K1365         .set    2082h
V_NSTEP         .set    2083h
V_CRC           .set    2084h
V_PMSRC         .set    2086h           ; metriques du pas precedent
V_PMDST         .set    2087h           ; metriques du pas en cours
V_NST           .set    2085h           ; etats du Viterbi : 8 (egaliseur) ou 16 (code)
; Lecture d'un bloc xCCH (NB) : BCCH, CCCH, SDCCH, SACCH descendants
NB_N            .set    151             ; echantillons complexes de la fenetre (ALGTH 025Ch octets)
NB_BITS         .set    3800h           ; 4 bursts de 114 bits decides
NB_C            .set    3A00h           ; 456 bits desentrelaces
NB_D            .set    20A0h           ; distance de la paire recue aux 4 sorties du codeur
NDB_A_CD        .set    NDB + 254       ; 3 mots d'en-tete puis 23 octets, deux par mot
DB_CTRL_SYSTEM  .set    16              ; bits 0..2 : TSC
V_NB_BURST      .set    2088h
V_NB_TSC        .set    2089h
V_NB_TACHE      .set    208Ah
V_NB_DST        .set    208Bh
NDB_A_FD        .set    NDB + 269       ; FACCH descendant : en-tete + 23 octets
NDB_A_FU        .set    NDB + 321       ; FACCH montant
DB_FN           .set    8               ; d_fn : bits 0..7 fn_report, bits 8..15 fn % 104
TCHT_DSP_TASK   .set    13
TCHA_DSP_TASK   .set    14
TCH_RX          .set    4400h           ; TCH/F descendant : 12 bursts de 114 bits, rang fn % 13
TX_IB_A         .set    4A00h           ; TCH/F montant : 8 x 114 bits entrelaces, bloc courant
TX_IB_B         .set    4E00h           ;   et bloc precedent (echange a chaque bloc)
V_TBASE         .set    20C0h           ; 8 adresses : burst B (0..7) du bloc a desentrelacer
V_TX_CUR        .set    20C8h
V_TX_PREV       .set    20C9h
V_H_CUR         .set    20CAh           ; bit de vol des blocs courant et precedent
V_H_PREV        .set    20CBh
V_HL            .set    20CCh           ; hl, hu du burst final (tsp_nb)
V_HU            .set    20CDh
V_SRC           .set    20CEh           ; source du bloc a coder (dcch_coder) : a_cu + 3 ou a_fu + 3
V_T             .set    20CFh
V_CDST          .set    20D0h           ; destination des 456 bits codes (dcch_coder) : V_C ou TCH_C
TCH_C           .set    5200h           ; FACCH/F montant : 456 bits codes (le SACCH/T garde V_C
                                        ; entre ses bursts, 26 trames d'ecart)
NDB_A_DD0       .set    NDB + 284       ; parole descendante TCH/F : en-tete + 33 octets ordre TI
NDB_A_DU1       .set    NDB + 154       ; parole montante TCH/F (sous-canal 0)
TCH_HL          .set    4960h           ; hl et hu de chaque burst de l'anneau TCH_RX (12 + 12)
TCH_HU          .set    4970h
TCH_D_UL        .set    5400h           ; parole montante : 272 bits de a_du (TI), puis d(0..259)
TCH_U_UL        .set    5600h           ; u(0..188) : classe 1 reordonnee + parite + queue
CRC_UL          .set    5700h           ; 53 bits : d(0..49) et le reste du CRC3
TCH_D_DL        .set    5800h           ; parole descendante : d(0..259)
TCH_S_DL        .set    5A00h           ; 272 bits ordre TI (182, 4 nuls, 78, 8 nuls)
CRC_DL          .set    5B80h
TCH_SIL         .set    5C00h           ; trame de silence FR (17 mots, ordre TI), copiee de tab_sil
V_VN            .set    20D1h           ; Viterbi du code : paires de pas - 1, pas
V_VSTEP         .set    20D2h
V_PAROLE        .set    20D3h
V_VOL           .set    20D4h           ; bits de vol a 1 du bloc TCH/F (0..8)
V_HLB           .set    20D5h
V_HUB           .set    20D6h
V_A5C           .set    20D7h           ; mot de controle du coprocesseur A5
NDB_A_KC        .set    NDB + 359       ; Kc, 4 mots (dsp_load_ciph_param)
DB_A5FN         .set    12              ; a_a5fn[0] = T3 << 5 | T2, a_a5fn[1] = T1
A5_FLUX         .set    3F93h           ; flux A5 : 8 mots descendants, 8 montants (comme la ROM TI,
                                        ; le pont relit le montant en 3F9Bh)
UL_CNT          .set    3D91h           ; compte des bursts montants (le banc voit chaque burst)
TSP_BUF         .set    2500h           ; 160 bits du burst final, un par mot (tsp_nb)

        .sect   ".text"                 ; PROM0, 7000h : point d'entree DSP_START
debut:
        SSBX    INTM
        ST      #VERSION1, *(NDB_VERSION1)
        ST      #VERSION2, *(NDB_VERSION2)
        ST      #0, *(NDB_ERROR)
        STM     #0FFFFh, IFR            ; rien en attente
        ST      #0, *(V_FB)
        ST      #TX_IB_A, *(V_TX_CUR)
        ST      #TX_IB_B, *(V_TX_PREV)
        ST      #0, *(V_H_CUR)
        ST      #0, *(V_H_PREV)
        CALL    voc_init                ; vocodeur FR (vocodeur.s)
        STM     #IMR_TRAME | IMR_DMA | IMR_VSP, IMR ; IT trame, fin de DMA2, port voix (vocodeur.s)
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
        ST      #R_PAGE0, *(V_RPAGE)
        BC      page0, AEQ              ; (pas de XC : ST #k, *(adr) fait 3 mots)
        ST      #W_PAGE1, *(V_PAGE)
        ST      #R_PAGE1, *(V_RPAGE)
page0:
        CALL    a5_prog
        ; recherche FB en cours : arret apres FB_TRAMES trames
        LD      *(V_FB), A
        BC      fb_pas_actif, AEQ
        LD      *(V_FB_TR), A
        ADD     #1, A
        STL     A, *(V_FB_TR)
        SUB     #FB_TRAMES, A
        CC      fb_arreter, AGEQ
fb_pas_actif:
        ; FB : d_task_md == 5, (re)arme la recherche
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #FB_DSP_TASK, A
        CC      fb_armer, AEQ
        ; SB : d_task_md == 6, arme la fenetre
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #SB_DSP_TASK, A
        CC      sb_armer, AEQ
; bloc xCCH descendant : d_task_d de 17 (NBN) a 27 (ADL), arme la fenetre NB
        LD      *(V_PAGE), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        STL     A, *(V_NB_TACHE)
        SUB     #TCHT_DSP_TASK, A
        BC      dl_tch, AEQ
        SUB     #1, A
        BC      dl_tch, AEQ
        LD      *(V_NB_TACHE), A
        SUB     #17, A
        BC      pas_nb, ALT
        SUB     #11, A
        BC      pas_nb, AGEQ
        CALL    nb_armer
        B       pas_nb
        ; TCH/F : TCHT (13) a chaque trame TCH, rang t = fn % 13 ; TCHA (14), burst b du SACCH/T
dl_tch:
        CALL    nb_armer
        CALL    tch_t
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      dl_tcht, AEQ
        CALL    tcha_b
dl_tcht:
        LD      *(V_T), A
        STL     A, *(V_NB_BURST)
pas_nb:
        ; checksum : d_task_md == 33
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #CHECKSUM_DSP_TASK, A
        CC      checksum, AEQ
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
        ; SDCCH / SACCH montant : d_task_u == 11 ou 12
        LD      *(V_PAGE), A
        ADD     #DB_TASK_U, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2+, A
        AND     #7FFFh, A
        SUB     #AUL_DSP_TASK, A
        BC      dcch_oui, AEQ
        SUB     #1, A
        BC      dcch_oui, AEQ
        SUB     #1, A
        BC      ul_tcht, AEQ
        SUB     #1, A
        BC      pas_dcch, ANEQ
        ; SACCH/T montant : le bloc de a_cu, burst b = (fn_report - 12) / 26
        CALL    tcha_b
        LD      *(V_T), A
        STL     A, *(V_BURST)
        CALL    dcch_ul
        B       pas_dcch
ul_tcht:
        CALL    tch_ul
        B       pas_dcch
dcch_oui:
        LD      *AR2, A
        AND     #3, A
        STL     A, *(V_BURST)
        CALL    dcch_ul
pas_dcch:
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

; ---------------------------------------------------------------------------------------------
; SDCCH / SACCH montant (GSM 05.03 4.1) : au burst 0, le bloc de 23 octets de a_cu est code
; (Fire 40 bits g(D) = D^40+D^26+D^23+D^17+D^3+1 reste inverse, 4 bits de queue, convolutif 1/2) ;
; a chaque burst b, entrelacement c(k) -> burst k mod 4, position 2((49k) mod 57) + ((k mod 8) div 4),
; bits de vol a 1. Chiffrement A5 : pas encore (d_a5mode != 0 : rien n'est emis).
dcch_ul:
        ST      #NDB_A_CU + 3, *(V_SRC)
        ST      #V_C, *(V_CDST)
        ST      #1, *(V_HL)
        ST      #1, *(V_HU)
        LD      *(V_BURST), A
        CC      dcch_coder, AEQ
        ; entrelacement du burst b
        LD      *(V_BURST), A
        STLM    A, AR0
        NOP
        NOP
        LD      #49, B                  ; m = 49 b mod 57
        STLM    B, T
        NOP
        MPY     *(V_BURST), A           ; A = 49 b (T * Smem)
        CALL    mod57
        STL     A, *(V_M)
        LD      #V_C, A
        ADD     *(V_BURST), A
        STLM    A, AR2                  ; c(b), puis pas de 4
        STM     #113, AR3
        ST      #0, *(V_N)              ; parite de i
dcch_ent:
        LD      *(V_M), A
        SFTL    A, 1
        ADD     *(V_N), A
        ADD     #V_E, A
        STLM    A, AR4
        NOP
        NOP
        LD      *AR2, B
        STL     B, *AR4
        MAR     *+AR2(4)
        LD      *(V_N), A
        XOR     #1, A
        STL     A, *(V_N)
        LD      *(V_M), A
        ADD     #25, A                  ; 49 x 4 mod 57
        CALL    mod57
        STL     A, *(V_M)
        BANZ    dcch_ent, *AR3-
        ; 114 bits, poids fort d'abord, puis hl = hu = 1 dans les bits bas du mot 7
        CALL    a5_ul
        STM     #V_E, AR2
        STM     #UL_CODE, AR4
        LD      #114, A
        CALL    paquets16
        LD      *(UL_CODE + 7), A
        OR      #3, A
        STL     A, *(UL_CODE + 7)
        ST      #3, *(UL_MODE)
        LD      *(V_BURST), A
        ADD     #1, A
        AND     #3, A
        SFTL    A, 3
        ADD     #4280h, A
        STL     A, *(UL_PTR)
        CALL    tsp_nb
        RET

; tsp_nb : burst normal final dans le script TSP (comme tsp_rach pour l'acces). 160 bits en TSP_BUF,
; un par mot : 8 uns, 3 queue, e(0..56), hl (V_HL), TSC (26, d_ctrl_system bits 0..2), hu (V_HU),
; e(57..113), 3 queue, 4 uns. Le pont (PONT_UL_RAW=1) n'envoie a l'air que ce script.
tsp_nb:
        LD      *(UL_CNT), A
        ADD     #1, A
        STL     A, *(UL_CNT)
        STM     #TSP_BUF, AR4
        STM     #7, AR3
tn_g1:
        ST      #1, *AR4+
        BANZ    tn_g1, *AR3-
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        STM     #V_E, AR2
        STM     #56, AR3
tn_e1:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    tn_e1, *AR3-
        LD      *(V_HL), A
        STL     A, *AR4+                ; hl
        LD      *(V_PAGE), A
        ADD     #DB_CTRL_SYSTEM, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7, A
        STL     A, *(V_N)
        LD      *(V_N), T
        MPY     #26, A
        ADD     #tab_tsc26, A
        AND     #0FFFFh, A
        STM     #25, AR3
tn_tsc:
        READA   *AR4+
        ADD     #1, A
        BANZ    tn_tsc, *AR3-
        LD      *(V_HU), A
        STL     A, *AR4+                ; hu
        STM     #V_E + 57, AR2
        STM     #56, AR3
tn_e2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    tn_e2, *AR3-
        STM     #6, AR3
tn_g2:
        ST      #0, *AR4+               ; 3 queue, puis 4 uns ci-dessous
        BANZ    tn_g2, *AR3-
        STM     #TSP_BUF + 156, AR4
        ST      #1, *AR4+
        ST      #1, *AR4+
        ST      #1, *AR4+
        ST      #1, *AR4+
        ST      #1C0Ah, *(TSP_SCRIPT)
        ST      #0, *(TSP_SCRIPT + 1)
        STM     #TSP_SCRIPT + 2, AR4
        STM     #TSP_BUF, AR2
        STM     #15, AR3
tn_mot:
        LD      #0, B
        ST      #9, *(V_MOT)
tn_bit:
        SFTL    B, 1
        OR      *AR2+, B
        LD      *(V_MOT), A
        SUB     #1, A
        STL     A, *(V_MOT)
        BC      tn_bit, AGEQ
        SFTL    B, 6
        OR      #6, B
        STL     B, *AR4+
        BANZ    tn_mot, *AR3-
        RET

; ---------------------------------------------------------------------------------------------
; TCH/F (GSM 05.02 7 table 1, 05.03 4.2 et 4.3 ; firmware prim_tch.c). Le firmware pose TCHT (13)
; a chaque trame TCH (fn % 13 = 0..11) et TCHA (14) aux trames SACCH ; d_fn porte fn % 104 (bits
; 8..15) et fn_report = (fn - 13 tn) mod 104 (bits 0..7). Blocs FACCH/F : 8 bursts en diagonale,
; un nouveau bloc tous les 4 bursts (t mod 4 = 0), le precedent fini au burst t mod 4 = 3.
; tch_t : V_T = t = (fn % 104) % 13
tch_t:
        LD      *(V_PAGE), A
        ADD     #DB_FN, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #0FFFFh, A
        SFTL    A, -8
tt_mod:
        SUB     #13, A
        BC      tt_mod, AGEQ
        ADD     #13, A
        STL     A, *(V_T)
        RET

; tcha_b : V_T = burst du SACCH/T = (fn_report - 12) / 26
tcha_b:
        LD      *(V_PAGE), A
        ADD     #DB_FN, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #0FFh, A
        SUB     #12, A
        ST      #0, *(V_T)
tb_div:
        SUB     #26, A
        BC      tb_fin, ALT
        LD      *(V_T), B
        ADD     #1, B
        STL     B, *(V_T)
        B       tb_div
tb_fin:
        LD      *(V_T), A
        AND     #3, A
        STL     A, *(V_T)
        RET

; nb_bases : V_TBASE[B], B = 0..7, adresse du burst B du bloc a desentrelacer. xCCH et SACCH/T :
; NB_BITS + 114 (B mod 4). FACCH/F, bloc fini au rang t : TCH_RX + 114 ((t - 7 + B) mod 12).
nb_bases:
        STM     #V_TBASE, AR4
        STM     #7, AR3
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      nbb_tch, AEQ
        ST      #0, *(V_NS)
nbb_x:
        LD      *(V_NS), A
        AND     #3, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     #NB_BITS, A
        STL     A, *AR4+
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        BANZ    nbb_x, *AR3-
        RET
nbb_tch:
        ST      #0, *(V_VOL)
        LD      *(V_NB_BURST), A
        ADD     #5, A                   ; t - 7 + 12
        STL     A, *(V_NS)
nbb_t:
        LD      *(V_NS), A
nbb_m:
        SUB     #12, A
        BC      nbb_m, AGEQ
        ADD     #12, A
        STL     A, *(V_NS)
        ; bit de vol du bloc : hu des bursts B = 0..3 (AR3 = 7 - B >= 4), hl des bursts 4..7
        ADD     #TCH_HU, A
        LDM     AR3, B
        SUB     #4, B
        BC      nbb_hu, BGEQ
        ADD     #TCH_HL - TCH_HU, A
nbb_hu:
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        ADD     *(V_VOL), A
        STL     A, *(V_VOL)
        LD      *(V_NS), A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     #TCH_RX, A
        STL     A, *AR4+
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        BANZ    nbb_t, *AR3-
        RET

; tch_ul : TCH/F montant, signalisation. Au rang t mod 4 = 0, nouveau bloc : le courant devient le
; precedent ; si a_fu porte B_BLUD, il est code (FIRE, convolutif : dcch_coder) et entrelace sur
; 8 bursts, c(k) -> iB[(k mod 8) 114 + 2 ((49 k) mod 57) + ((k mod 8) div 4)], bit de vol 1, et
; B_BLUD est efface ; sinon bloc nul, bit de vol 0 (la parole n'est pas encore ecrite). Burst
; b = t mod 4 : rangs pairs du bloc courant (son burst b), impairs du precedent (son burst b + 4) ;
; hl = bit de vol du precedent, hu = celui du courant (05.03 4.2.5, gsm0503_tch_burst_map).
tch_ul:
        CALL    tch_t
        LD      *(V_T), A
        AND     #3, A
        BC      tu_burst, ANEQ
        LD      *(V_TX_CUR), A
        LD      *(V_TX_PREV), B
        STL     A, *(V_TX_PREV)
        STL     B, *(V_TX_CUR)
        LD      *(V_H_CUR), A
        STL     A, *(V_H_PREV)
        ST      #0, *(V_H_CUR)
        LD      *(NDB_A_FU), A
        AND     #8000h, A
        BC      tu_parole, AEQ
        ST      #NDB_A_FU + 3, *(V_SRC)
        ST      #TCH_C, *(V_CDST)
        CALL    dcch_coder
        ST      #0, *(NDB_A_FU)         ; bloc pris
        ST      #1, *(V_H_CUR)
        B       tu_ilv
tu_parole:
        LD      *(NDB_A_DU1), A
        AND     #8000h, A
        BC      tu_vide, AEQ
        STM     #NDB_A_DU1 + 3, AR2
        CALL    parole_ul
        ST      #0, *(NDB_A_DU1)        ; trame prise
tu_ilv:
        ST      #0, *(V_NS)             ; k
        ST      #0, *(V_S)              ; 49 k mod 57
        STM     #TCH_C, AR3
        STM     #455, AR4
tu_ent:
        LD      *(V_NS), A
        AND     #7, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        LD      *(V_S), B
        SFTL    B, 1
        ADD     B, A
        LD      *(V_NS), B
        AND     #4, B
        SFTL    B, -2
        ADD     B, A
        ADD     *(V_TX_CUR), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR3+, B
        STL     B, *AR2
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        LD      *(V_S), A
        ADD     #49, A
        SUB     #57, A
        BC      tu_ent_p, AGEQ
        ADD     #57, A
tu_ent_p:
        STL     A, *(V_S)
        BANZ    tu_ent, *AR4-
        B       tu_burst
tu_vide:
        ; pas de trame de l'ARM pour ce bloc (l1s ne pose pas B_BLUD) : le micro code ici
        ; (vocodeur.s, mode l1phy), sauf si l'ARM a coupe le codeur (B_MUTE_VOCODEC_UL, mode
        ; gapk : le mobile n'avait pas de trame) ; alors trame de silence, pour que le bloc reste
        ; un mot de code que la BTS decode (un bloc vide donnait des bursts nuls, identiques, perdus)
        LD      *(NDB_TCH_MODE), A
        AND     #B_MUTE_UL, A
        BC      tu_sil, ANEQ
        CALL    voc_ul
        CALL    parole_ul
        B       tu_ilv
tu_sil:
        STM     #TCH_SIL, AR2
        RPT     #16
        MVPD    tab_sil, *AR2+
        STM     #TCH_SIL, AR2
        CALL    parole_ul
        B       tu_ilv
tu_burst:
        LD      *(V_T), A
        AND     #3, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     *(V_TX_CUR), A
        STLM    A, AR2                  ; courant, burst b, rang 0
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     #456 + 1, A
        ADD     *(V_TX_PREV), A
        STLM    A, AR3                  ; precedent, burst b + 4, rang 1
        STM     #V_E, AR4
        STM     #56, AR0
        NOP
tu_b:
        LD      *AR2, A
        STL     A, *AR4+
        MAR     *+AR2(2)
        LD      *AR3, A
        STL     A, *AR4+
        MAR     *+AR3(2)
        BANZ    tu_b, *AR0-
        CALL    a5_ul
        STM     #V_E, AR2
        STM     #UL_CODE, AR4
        LD      #114, A
        CALL    paquets16
        LD      *(V_H_PREV), A
        SFTL    A, 1
        OR      *(V_H_CUR), A
        OR      *(UL_CODE + 7), A
        STL     A, *(UL_CODE + 7)       ; hl (bit 1), hu (bit 0), comme dcch_ul
        LD      *(V_H_PREV), A
        STL     A, *(V_HL)
        LD      *(V_H_CUR), A
        STL     A, *(V_HU)
        CALL    tsp_nb
        RET

; ---------------------------------------------------------------------------------------------
; Parole TCH/FS (GSM 05.03 3.1). Le tampon TI (a_du / a_dd, 33 octets apres l'en-tete, octet
; pair en poids fort du mot) porte d(0..181), 4 bits nuls, d(182..259) : l'ordre d'importance
; de 05.03 (le pont et gapk convertissent vers le format canonique). Classe 1a d(0..49) : CRC3
; g(D) = D^3 + D + 1, reste inverse. u(i) = d(2i), u(184 - i) = d(2i + 1) (i < 91), u(91..93) =
; parite, u(185..188) = 0 ; convolutif 1/2 -> c(0..377) ; c(378..455) = d(182..259).
parole_ul:
        ; 272 bits (17 mots, ordre TI) en AR2 : a_du_1 + 3, ou la trame de silence
        STM     #TCH_D_UL, AR4
        STM     #16, AR3
pu_mot:
        LD      *AR2+, A
        AND     #0FFFFh, A
        STL     A, *(V_MOT)
        STM     #15, AR0
pu_bit:
        LD      *(V_MOT), A
        SFTL    A, -15
        AND     #1, A
        STL     A, *AR4+
        LD      *(V_MOT), A
        SFTL    A, 1
        STL     A, *(V_MOT)
        BANZ    pu_bit, *AR0-
        BANZ    pu_mot, *AR3-
        ; d(182..259) = bits 186..263 : on les ramene de 4 rangs
        STM     #TCH_D_UL + 186, AR2
        STM     #TCH_D_UL + 182, AR4
        STM     #77, AR0
pu_cl2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pu_cl2, *AR0-
        ; CRC3 : d(0..49), 3 nuls, division, parite = reste inverse
        STM     #TCH_D_UL, AR2
        STM     #CRC_UL, AR4
        STM     #49, AR0
pu_c:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pu_c, *AR0-
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        STM     #CRC_UL, AR2
        CALL    crc3
        ; u
        STM     #TCH_D_UL, AR2
        STM     #TCH_U_UL, AR3
        STM     #TCH_U_UL + 184, AR4
        STM     #90, AR0
pu_u:
        LD      *AR2+, A
        STL     A, *AR3+
        LD      *AR2+, A
        STL     A, *AR4-
        BANZ    pu_u, *AR0-
        LD      *(CRC_UL + 50), A
        XOR     #1, A
        STL     A, *(TCH_U_UL + 91)
        LD      *(CRC_UL + 51), A
        XOR     #1, A
        STL     A, *(TCH_U_UL + 92)
        LD      *(CRC_UL + 52), A
        XOR     #1, A
        STL     A, *(TCH_U_UL + 93)
        ST      #0, *(TCH_U_UL + 185)
        ST      #0, *(TCH_U_UL + 186)
        ST      #0, *(TCH_U_UL + 187)
        ST      #0, *(TCH_U_UL + 188)
        ; convolutif : 189 entrees -> c(0..377) en TCH_C
        ST      #0, *(V_H)
        STM     #TCH_U_UL, AR2
        STM     #TCH_C, AR4
        STM     #188, AR3
pu_conv:
        LD      *AR2+, A
        CALL    conv
        BANZ    pu_conv, *AR3-
        ; classe 2
        STM     #TCH_D_UL + 182, AR2
        STM     #77, AR0
pu_c2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pu_c2, *AR0-
        ST      #0, *(V_H_CUR)          ; parole : bit de vol 0
        RET

; crc3 : AR2 -> 53 bits ; division par D^3 + D + 1 des 50 premiers (le reste reste en 50..52)
crc3:
        STM     #49, AR3
c3_pas:
        LD      *AR2, A
        BC      c3_suite, AEQ
        XORM    #1, *AR2(2)
        XORM    #1, *AR2(3)
c3_suite:
        MAR     *AR2+
        BANZ    c3_pas, *AR3-
        RET

; parole_dl : u(0..188) en SB_SEG (Viterbi), d(182..259) deja en TCH_D_DL. d(0..181) et le
; CRC3, puis a_dd_0 : en-tete (B_BLUD, B_FIRE1 si CRC faux), 33 octets ordre TI.
parole_dl:
        STM     #SB_SEG, AR2
        STM     #SB_SEG + 184, AR3
        STM     #TCH_D_DL, AR4
        STM     #90, AR0
pd_d:
        LD      *AR2+, A
        STL     A, *AR4+
        LD      *AR3-, A
        STL     A, *AR4+
        BANZ    pd_d, *AR0-
        STM     #TCH_D_DL, AR2
        STM     #CRC_DL, AR4
        STM     #49, AR0
pd_c:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pd_c, *AR0-
        LD      *(SB_SEG + 91), A
        STL     A, *AR4+
        LD      *(SB_SEG + 92), A
        STL     A, *AR4+
        LD      *(SB_SEG + 93), A
        STL     A, *AR4+
        STM     #CRC_DL, AR2
        CALL    crc3
        LD      *(CRC_DL + 50), A
        ADD     *(CRC_DL + 51), A
        ADD     *(CRC_DL + 52), A
        SUB     #3, A
        ST      #8000h, *(V_CRC)
        BC      pd_crc_ok, AEQ
        ST      #8040h, *(V_CRC)
pd_crc_ok:
        ; flux TI : d(0..181), 4 nuls, d(182..259), 8 nuls = 272 bits
        STM     #TCH_D_DL, AR2
        STM     #TCH_S_DL, AR4
        STM     #181, AR0
pd_s1:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pd_s1, *AR0-
        RPTZ    A, #3
        STL     A, *AR4+
        STM     #77, AR0
pd_s2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pd_s2, *AR0-
        RPTZ    A, #7
        STL     A, *AR4+
        STM     #NDB_A_DD0, AR4
        LD      *(V_CRC), A
        STL     A, *AR4+
        ST      #0, *AR4+
        LD      *(SB_PM), A
        STL     A, *AR4+
        STM     #TCH_S_DL, AR2
        LD      #272, A
        CALL    paquets16
        CALL    voc_dl                  ; et le haut-parleur (vocodeur.s)
        B       dma_fin

; ---------------------------------------------------------------------------------------------
; A5 (GSM 03.20, 05.03 5) par le coprocesseur du Calypso, ports 2800h..2818h (qosmo
; calypso_a5.c) : a chaque IT trame, si d_a5mode (1 : A5/1, 2 : A5/2) n'est pas nul, Kc et
; COUNT (a_a5fn de la page W : la trame de la tache) sont donnes au coprocesseur, qui rend
; 114 bits descendants et 114 montants (bit 15 du premier mot en tete) : copies en A5_FLUX.
; Le bit d'IT 11 qu'il leve n'est pas servi (IMR) : il est efface. d_a5mode nul : flux nul.
a5_prog:
        STM     #A5_FLUX, AR4
        LD      *(NDB_A5MODE), A
        AND     #3, A
        BC      a5_nul, AEQ
        SFTL    A, 2
        OR      #12h, A
        STL     A, *(V_A5C)
        ST      #0, *(V_TMP)
        PORTW   *(V_TMP), 2800h
        PORTW   *(NDB_A_KC), 2803h
        PORTW   *(NDB_A_KC + 1), 2804h
        PORTW   *(NDB_A_KC + 2), 2805h
        PORTW   *(NDB_A_KC + 3), 2806h
        LD      *(V_PAGE), A
        ADD     #DB_A5FN, A
        STLM    A, AR2
        NOP
        NOP
        PORTW   *AR2+, 2807h
        PORTW   *AR2, 2808h
        PORTW   *(V_A5C), 2800h
        LD      *(V_A5C), A
        OR      #1, A
        STL     A, *(V_A5C)
        PORTW   *(V_A5C), 2800h
        PORTR   2809h, *AR4+
        PORTR   280Ah, *AR4+
        PORTR   280Bh, *AR4+
        PORTR   280Ch, *AR4+
        PORTR   280Dh, *AR4+
        PORTR   280Eh, *AR4+
        PORTR   280Fh, *AR4+
        PORTR   2810h, *AR4+
        PORTR   2811h, *AR4+
        PORTR   2812h, *AR4+
        PORTR   2813h, *AR4+
        PORTR   2814h, *AR4+
        PORTR   2815h, *AR4+
        PORTR   2816h, *AR4+
        PORTR   2817h, *AR4+
        PORTR   2818h, *AR4+
        ST      #0, *(V_TMP)
        PORTW   *(V_TMP), 2800h
        STM     #0800h, IFR
        RET
a5_nul:
        RPTZ    A, #15
        STL     A, *AR4+
        RET

; a5_ul : V_E(0..113) XOR le flux montant ; a5_dl : les 114 bits du burst recu (V_NB_DST) XOR
; le flux descendant. Rien si d_a5mode est nul.
a5_ul:
        STM     #A5_FLUX + 8, AR2
        STM     #V_E, AR4
        B       a5_xor
a5_dl:
        STM     #A5_FLUX, AR2
        LD      *(V_NB_DST), A
        STLM    A, AR4
a5_xor:
        LD      *(NDB_A5MODE), A
        AND     #3, A
        RC      AEQ
        ST      #114, *(V_N)
a5x_mot:
        LD      *AR2+, A
        STL     A, *(V_MOT)
        STM     #15, AR3
a5x_bit:
        LD      *(V_MOT), A
        SFTL    A, -15
        AND     #1, A
        XOR     *AR4, A
        STL     A, *AR4+
        LD      *(V_MOT), A
        SFTL    A, 1
        STL     A, *(V_MOT)
        LD      *(V_N), A
        SUB     #1, A
        STL     A, *(V_N)
        RC      AEQ
        BANZ    a5x_bit, *AR3-
        B       a5x_mot

; mod57 : A = A mod 57 pour 0 <= A < 57 x 64
mod57:
        SUB     #57, A
        BC      mod57, AGEQ
        ADD     #57, A
        RET

dcch_coder:
        ; u(0..183) : octet k/8 du bloc (V_SRC : a_cu ou a_fu), bit k mod 8 (poids faible d'abord)
        LD      *(V_SRC), A
        STLM    A, AR2
        NOP
        NOP
        STM     #V_U, AR4
        STM     #11, AR3                ; 12 mots, 24 octets dont 23 utiles
dc_mot:
        LD      *AR2+, A
        AND     #0FFFFh, A
        STL     A, *(V_MOT)
        STM     #15, AR0
dc_bit:
        LD      *(V_MOT), A
        AND     #1, A
        STL     A, *AR4+
        LD      *(V_MOT), A
        SFTL    A, -1
        STL     A, *(V_MOT)
        BANZ    dc_bit, *AR0-
        BANZ    dc_mot, *AR3-
        ; (les 8 bits en trop du 24e octet, u(184..191), sont recouverts ci-dessous)
        ; division par g(D) sur u(0..223), u(184..223) = 0 au depart
        STM     #V_U + 184, AR4
        RPTZ    A, #39
        STL     A, *AR4+
        STM     #V_U, AR2
        STM     #183, AR3
dc_div:
        LD      *AR2, A
        BC      dc_div_suite, AEQ
        ; XOR de g aux rangs i+14, i+17, i+23, i+37, i+40 (le terme D^40 tombe sur u(i))
        XORM    #1, *AR2(14)
        XORM    #1, *AR2(17)
        XORM    #1, *AR2(23)
        XORM    #1, *AR2(37)
        XORM    #1, *AR2(40)
dc_div_suite:
        MAR     *AR2+
        BANZ    dc_div, *AR3-
        ; u(184..223) = reste inverse ; mais u(0..183) a ete modifie par la division : on relit a_cu
        STM     #V_U + 184, AR2
        STM     #39, AR3
dc_inv:
        XORM    #1, *AR2+
        BANZ    dc_inv, *AR3-
        ; on sauve la parite (deja en place) et on recopie les donnees
        LD      *(V_SRC), A
        STLM    A, AR2
        NOP
        NOP
        STM     #V_U, AR4
        STM     #11, AR3
dc_mot2:
        LD      *AR2+, A
        AND     #0FFFFh, A
        STL     A, *(V_MOT)
        STM     #15, AR0
dc_bit2:
        LD      *AR4, B                 ; ne pas ecraser la parite au-dela de 183
        LDM     AR4, B
        SUB     #V_U + 184, B
        BC      dc_fin2, BGEQ
        LD      *(V_MOT), A
        AND     #1, A
        STL     A, *AR4+
        LD      *(V_MOT), A
        SFTL    A, -1
        STL     A, *(V_MOT)
        BANZ    dc_bit2, *AR0-
        BANZ    dc_mot2, *AR3-
dc_fin2:
        ; 4 bits de queue
        STM     #V_U + 224, AR4
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ; convolutif : 228 entrees -> 456 en V_C
        ST      #0, *(V_H)
        STM     #V_U, AR2
        LD      *(V_CDST), A
        STLM    A, AR4
        STM     #227, AR3
dc_conv:
        LD      *AR2+, A
        CALL    conv
        BANZ    dc_conv, *AR3-
        RET

; ---------------------------------------------------------------------------------------------
; Checksum (calypso/dsp.c dsp_checksum_task) : dans la page R, d_task_md = 33, a_pm[0] = version
; du code (F001h), a_pm[1] = somme sur 16 bits des mots de programme de 7000h a fin_code.
checksum:
        LD      *(V_RPAGE), A
        ADD     #R_A_PM, A
        STLM    A, AR4
        NOP
        NOP
        ST      #VERSION2, *AR4+
        LD      #0, B
        LD      #debut, A
        AND     #0FFFFh, A
        STM     #fin_code - debut - 1, AR3
cs_mot:
        READA   *(V_MOT)
        ADD     *(V_MOT), B
        ADD     #1, A
        BANZ    cs_mot, *AR3-
        STL     B, *AR4+
        ST      #0, *AR4
        LD      *(V_RPAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR4
        NOP
        NOP
        ST      #CHECKSUM_DSP_TASK, *AR4
        RET

; ---------------------------------------------------------------------------------------------
; FB : recherche du FCCH (GSM 05.02 5.2.4 : 148 bits a 0, une sinusoide a +1625/24 kHz, soit
; +pi/2 de phase par symbole). Le DMA2 livre le flux continu des echantillons (I, Q) ; pour
; chacun, c = z[n] conj(z[n-1]). Sur le FCCH, Im(c) > 0 sur tout le burst ; sur des donnees
; GMSK, le signe change au gre des bits. FB_SUITE echantillons de suite a Im(c) > 0 : FCCH.
; Ecart de frequence : arg(c) - pi/2 ~ -Re(c)/Im(c), moyenne sur la suite ; ANGLE en fx1.15
; (ANGLE_TO_FREQ du firmware : angle x 86208 / 65536 Hz, soit angle = 32768 x radians/symbole).
; TOA : 23 + rang du debut de la suite depuis l'armement (le premier echantillon livre est le
; debut de la trame qui suit la commande). PM : poids fort de la somme de Im(c), non calibre.
; SNR : non mesure, 4000h.
fb_armer:
        ST      #1, *(V_FB)
        ST      #0, *(V_FB_TR)
        ST      #0, *(V_IDX)
        ST      #0, *(V_RUN)
        ST      #0, *(V_PI)
        ST      #0, *(V_PQ)
        ST      #0, *(V_PAGE_DMA)
        ST      #0, *(NDB_FB_DET)
        ; DMA2 (CAL207 11) et RIF (12), comme la ROM TI
        ST      #4, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #7002h, *(V_TMP)
        PORTW   *(V_TMP), 0FC20h        ; RAD : RIF RX
        ST      #2, *(V_TMP)
        PORTW   *(V_TMP), 0FC22h        ; RDPTH
        ST      #099Ch, *(V_TMP)
        PORTW   *(V_TMP), 0FC24h        ; AAD
        ST      #00C0h, *(V_TMP)        ; ALGTH : 192 octets = 96 mots = une page de 48 echantillons ;
                                        ; deux pages (DMA_BUF, DMA_BUF + 96), alternees
        PORTW   *(V_TMP), 0FC26h
        ST      #04A9h, *(V_TMP)        ; ENABLE, MAS, IRQ_MODE, DIRECTION (flux continu)
        PORTW   *(V_TMP), 0FC28h
        ST      #0, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #3CA0h, *(V_TMP)        ; SPCR : RRST a 0, le RIF se vide
        PORTW   *(V_TMP), 0003h
        ST      #5D22h, *(V_TMP)        ; SPCR : reception, DMA demasque
        PORTW   *(V_TMP), 0003h
        RET

fb_arreter:
        ST      #0, *(V_FB)
        ST      #04A8h, *(V_TMP)        ; DMA2 sans ENABLE
        PORTW   *(V_TMP), 0FC28h
        RET

; IT fin de DMA2 : 96 echantillons en DMA_BUF
it_dma:
        PSHM    ST0
        PSHM    ST1
        PSHM    AL
        PSHM    AH
        PSHM    AG
        PSHM    BL
        PSHM    BH
        PSHM    BG
        PSHM    T
        PSHM    AR2
        PSHM    AR3
        PSHM    AR4
        PSHM    AR5
        PSHM    AR0
        SSBX    SXM
        RSBX    OVM
        RSBX    FRCT
        PORTR   0FC28h, *(V_TMP)        ; lire DMA2_CTRL acquitte IRQ_STATE
        LD      *(V_FB), A
        BC      dma_fin, AEQ
        SUB     #2, A
        BC      fen_unique, AGEQ
        B       fb_page
        ; FENETRE SB OU NB (ONE_SHOT) : rien a lire tant que le transfert n'est pas fini. Le DMA
        ; remet ENABLE a 0 a la fin d'un transfert ONE_SHOT ; une IT qui le trouve encore a 1
        ; n'est pas celle de la fenetre. Mesure sur le banc (BCCH, bursts 0 et 3) : DMA2_CTRL relu
        ; a 00A1h, la ROM traitait la page 1, figee depuis une fenetre FB, puis armait plus rien
        ; pour le vrai burst arrive ensuite : 60 bits faux par bloc, aucun SI lu.
fen_unique:
        LD      *(V_TMP), B
        AND     #1, B
        BC      dma_fin, BNEQ
        BC      sb_traiter, AEQ         ; V_FB = 2 : fenetre SB
        SUB     #1, A
        BC      nb_traiter, AEQ         ; V_FB = 3 : fenetre NB
        ; une IT par page de 48 echantillons, les deux pages en alternance. Mesure sur le banc :
        ; le CURRENT_PAGE relu dans DMA2_CTRL ne suit pas les pages livrees (lu a 0), on tient
        ; donc la page soi-meme.
fb_page:
        LD      *(V_PAGE_DMA), A
        STM     #DMA_BUF, AR2
        XC      2, ANEQ
        MAR     *+AR2(96)
        NOP
        STM     #FB_PAGE - 1, AR3
fb_ech:
        LD      *AR2+, A
        SFTA    A, -4
        STL     A, *(V_I)
        LD      *AR2+, A
        SFTA    A, -4
        STL     A, *(V_Q)
        LD      *(V_I), T
        MPY     *(V_PI), A              ; I.pI
        MPY     *(V_PQ), B              ; I.pQ
        LD      *(V_Q), T
        MAC     *(V_PQ), A              ; Re(c) = I.pI + Q.pQ
        NEG     B
        MAC     *(V_PI), B              ; Im(c) = Q.pI - I.pQ
        DST     A, *(V_RE)
        LD      *(V_I), A
        STL     A, *(V_PI)
        LD      *(V_Q), A
        STL     A, *(V_PQ)
        LD      *(V_IDX), A
        ADD     #1, A
        STL     A, *(V_IDX)
        BC      fb_casse, BLEQ
        LD      *(V_RUN), A
        BC      fb_suite, ANEQ
        LD      *(V_IDX), A
        SUB     #1, A
        STL     A, *(V_DEB)
        LD      #0, A
        DST     A, *(V_SRE)
        DST     A, *(V_SIM)
fb_suite:
        LD      *(V_RUN), A
        ADD     #1, A
        STL     A, *(V_RUN)
        SUB     #FB_SAUT, A
        BC      fb_suivant, ALEQ        ; transitoire du debut : pas dans la somme
        DADD    *(V_SIM), B
        DST     B, *(V_SIM)
        DLD     *(V_RE), A
        DADD    *(V_SRE), A
        DST     A, *(V_SRE)
        LD      *(V_RUN), A
        SUB     #FB_SUITE, A
        BC      fb_trouve, AGEQ
        B       fb_suivant
; FCCH trouve : resultats dans a_sync_demod, d_fb_det = 1, DMA arrete
fb_trouve:
        ; angle = (-Sre << 15) / Sim, apres avoir ramene Sim sous 8000h
        DLD     *(V_SRE), A
        NEG     A
        DST     A, *(V_NUM)
        DLD     *(V_SIM), B
fb_norm:
        SUB     #1, 15, B               ; B - 8000h
        BC      fb_norm_ok, BLT
        ADD     #1, 15, B
        SFTA    B, -1
        DLD     *(V_NUM), A
        SFTA    A, -1
        DST     A, *(V_NUM)
        B       fb_norm
fb_norm_ok:
        ADD     #1, 15, B
        STL     B, *(V_DEN)
        ST      #0, *(V_NEG)
        DLD     *(V_NUM), A
        BC      fb_pos, AGEQ
        ST      #1, *(V_NEG)
        NEG     A
fb_pos:
        SFTL    A, 15
        STM     #V_DEN, AR2
        RPT     #15
        SUBC    *AR2, A
        AND     #0FFFFh, A
        LD      *(V_NEG), B
        XC      1, BNEQ
        NEG     A
        STL     A, *(NDB_SYNC_DEMOD + 2)        ; ANGLE
        LD      *(V_DEB), A
        ADD     #4, A                           ; 23 - 19 : la ROM TI rend le FCCH 18 symboles avant
                                                ; la position nominale (8755 = 7 x 1250 + 5 sur le
                                                ; banc), et le firmware en deduit la trame du SB par
                                                ; une division tronquee (prim_fbsb.c) ; la suite
                                                ; commence ici un echantillon apres le FCCH
        STL     A, *(NDB_SYNC_DEMOD)            ; TOA
        LD      *(V_SIM + 0), A                 ; poids fort de la somme de Im(c)
        STL     A, *(NDB_SYNC_DEMOD + 1)        ; PM (non calibre)
        ST      #4000h, *(NDB_SYNC_DEMOD + 3)   ; SNR (non mesure)
        ST      #1, *(NDB_FB_DET)
        CALL    fb_arreter
        B       dma_fin
fb_casse:
        ST      #0, *(V_RUN)
fb_suivant:
        BANZ    fb_ech, *AR3-
        LD      *(V_PAGE_DMA), A
        XOR     #1, A
        STL     A, *(V_PAGE_DMA)
dma_fin:
        POPM    AR0
        POPM    AR5
        POPM    AR4
        POPM    AR3
        POPM    AR2
        POPM    T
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
; SB : lecture du SCH (GSM 05.02 5.2.5, 05.03 4.7). Le DMA2 livre une fenetre de 191 echantillons.
;  1. cadrage (>> 6) et derotation : r[n] = z[n] (-j)^n ; le GMSK devient une modulation a deux
;     etats a = 1 - 2 bit, vue a travers un canal h.
;  2. correlation avec les 48 symboles centraux de la sequence d'entrainement de 64 bits :
;     C[m] = (1/48) somme r[m + n] a[n], n = 8..55, pour m = 41..88. C[m] est le coefficient du
;     canal de retard m - T0 (T0 : rang du premier symbole d'entrainement).
;  3. les 4 coefficients consecutifs de plus grande energie : canal h[0..3], T0 = 42 + rang.
;  4. egaliseur de Viterbi a 8 etats (metrique |r - somme h a|^2) sur chaque demi-burst, depart
;     libre : l'un commence 2 symboles avant les donnees, l'autre 4 symboles avant la fin de
;     l'entrainement.
;  5. Viterbi du code convolutif (78 -> 39 bits, depart et arrivee a l'etat 0), CRC de 10 bits
;     g(D) = D^10+D^8+D^6+D^5+D^4+D^2+1, reste inverse.
;  6. a_sch et a_serv_demod dans la page R de la commande. TOA : rang de la fenetre de canal
;     + 2, soit le debut du burst + 2 comme la ROM TI (23 pour un SCH cale : le firmware retire 23,
;     et un TOA plus petit lui fait ajouter une trame a son horloge, prim_fbsb.c). PM : poids fort de l'energie du canal, non calibre. ANGLE : 0, non
;     mesure. SNR : 4000h, non mesure.
sb_armer:
        ST      #02FCh, *(V_XR)         ; ALGTH : 764 octets = 191 echantillons complexes
        ST      #2, *(V_FB)
        ST      #0, *(V_FB_TR)
        LD      *(V_RPAGE), A
        STL     A, *(V_SB_RPAGE)
        ADD     #15, A                  ; a_sch[0] : CRC faux tant que rien n'est decode
        STLM    A, AR2
        NOP
        NOP
        ST      #0100h, *AR2
fen_ports:
        ST      #4, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #7002h, *(V_TMP)
        PORTW   *(V_TMP), 0FC20h        ; RAD : RIF RX
        ST      #2, *(V_TMP)
        PORTW   *(V_TMP), 0FC22h        ; RDPTH
        ST      #099Ch, *(V_TMP)
        PORTW   *(V_TMP), 0FC24h        ; AAD
        LD      *(V_XR), A
        STL     A, *(V_TMP)
        PORTW   *(V_TMP), 0FC26h
        ST      #04ADh, *(V_TMP)        ; ENABLE, ONE_SHOT, MAS, IRQ_MODE, DIRECTION
        PORTW   *(V_TMP), 0FC28h
        ST      #0, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #3920h, *(V_TMP)        ; SPCR : RRST a 0
        PORTW   *(V_TMP), 0003h
        ST      #5922h, *(V_TMP)        ; SPCR : reception, DMA demasque (7922h le masquerait)
        PORTW   *(V_TMP), 0003h
        RET

sb_traiter:
        ST      #0, *(V_FB)
        ; 1. cadrage et derotation. La page ecrite : DMA2_CTRL bascule CURRENT_PAGE (bit 4) a la
        ; fin du transfert et le garde d'une fenetre a l'autre ; relu ici a 1, la fenetre est en
        ; page 0 (AAD), relu a 0, en page 1 (AAD + ALGTH).
        STM     #DMA_BUF, AR2
        LD      *(V_TMP), A
        AND     #10h, A
        BC      sb_page_ok, ANEQ
        STM     #DMA_BUF + 2 * SB_N, AR2
sb_page_ok:
        STM     #SB_R, AR3
        STM     #SB_N - 1, AR4
        CALL    derot
        ; 2. correlations
        STM     #SB_A, AR2
        RPT     #63
        MVPD    tab_sb, *AR2+
        ST      #1365, *(V_K1365)       ; 2 / 48 en Q15
        ST      #SB_R + 2 * (41 + 8), *(V_PTR)
        STM     #SB_C, AR4
        STM     #47, AR5
sb_cm:
        LD      *(V_PTR), A
        STLM    A, AR2
        STM     #SB_A + 8, AR3
        STM     #47, AR0
        LD      #0, A
        LD      #0, B
sb_cn:
        LD      *AR3+, T
        MAC     *AR2+, A
        MAC     *AR2+, B
        BANZ    sb_cn, *AR0-
        SFTA    A, -1
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     *(V_K1365), A
        SFTA    A, -15
        STL     A, *AR4+
        SFTA    B, -1
        STL     B, *(V_TMP)
        LD      *(V_TMP), T
        MPY     *(V_K1365), B
        SFTA    B, -15
        STL     B, *AR4+
        LD      *(V_PTR), A
        ADD     #2, A
        STL     A, *(V_PTR)
        BANZ    sb_cm, *AR5-
        ; energies
        STM     #SB_C, AR2
        STM     #SB_P, AR3
        STM     #47, AR0
sb_p:
        LD      *AR2, T
        MPY     *AR2+, A
        LD      *AR2, T
        MAC     *AR2+, A
        DST     A, *AR3
        MAR     *+AR3(2)
        BANZ    sb_p, *AR0-
        ; 3. fenetre de 5 coefficients de plus grande energie
        ST      #43, *(V_CNT)
        CALL    canal
        ; 4. premier demi-burst : depart a l'echantillon m0, 43 pas, bits 2..40
        LD      *(V_M0), A
        SFTL    A, 1
        ADD     #SB_R, A
        STL     A, *(V_PTR)
        ST      #43, *(V_NSTEP)
        ST      #0, *(V_MODE)
        ST      #8, *(V_NST)
        CALL    sb_viterbi
        STM     #SB_SEG + 2, AR2
        STM     #SB_CODE, AR3
        STM     #38, AR0
sb_c1:
        LD      *AR2+, A
        STL     A, *AR3+
        BANZ    sb_c1, *AR0-
        ; second demi-burst : depart a l'echantillon m0 + 101, 45 pas, bits 4..42
        LD      *(V_M0), A
        ADD     #101, A
        SFTL    A, 1
        ADD     #SB_R, A
        STL     A, *(V_PTR)
        ST      #45, *(V_NSTEP)
        CALL    sb_viterbi
        STM     #SB_SEG + 4, AR2
        STM     #SB_CODE + 39, AR3
        STM     #38, AR0
sb_c2:
        LD      *AR2+, A
        STL     A, *AR3+
        BANZ    sb_c2, *AR0-
        ; 5. code convolutif
        STM     #SB_CT, AR2
        RPT     #63
        MVPD    tab_conv, *AR2+
        ST      #SB_CODE, *(V_PTR)
        ST      #39, *(V_NSTEP)
        ST      #1, *(V_MODE)
        ST      #16, *(V_NST)
        CALL    sb_viterbi
        ; CRC : division de u[0..24] suivi de 10 zeros
        ST      #0, *(V_REG)
        ST      #25, *(V_CNT)
        STM     #SB_SEG, AR2
        STM     #34, AR0
sb_crc:
        LD      *(V_REG), A
        SFTL    A, 1
        STL     A, *(V_REG)
        LD      *(V_CNT), B
        BC      sb_crc_z, BLEQ
        OR      *AR2+, A
        STL     A, *(V_REG)
        SUB     #1, B
        STL     B, *(V_CNT)
sb_crc_z:
        LD      *(V_REG), A
        AND     #400h, A
        BC      sb_crc_n, AEQ
        LD      *(V_REG), A
        XOR     #575h, A
        STL     A, *(V_REG)
sb_crc_n:
        BANZ    sb_crc, *AR0-
        ; parite recue : u[25..34], poids fort d'abord
        LD      #0, B
        STM     #9, AR0
sb_par:
        SFTL    B, 1
        OR      *AR2+, B
        BANZ    sb_par, *AR0-
        LD      *(V_REG), A
        XOR     #3FFh, A
        AND     #3FFh, A
        SUB     B, A
        ST      #8000h, *(V_CRC)        ; B_BLUD : un SCH a ete demodule (ROM TI : 8000h)
        BC      sb_crc_ok, AEQ
        ST      #8100h, *(V_CRC)        ; B_BLUD + B_SCH_CRC : demodule, CRC faux (ROM TI : 8100h)
sb_crc_ok:
        ; 6. resultats dans la page R de la commande
        LD      *(V_SB_RPAGE), A
        ADD     #8, A
        STLM    A, AR4
        NOP
        NOP
        LD      *(V_M0), A
        ADD     #2, A                   ; convention de la ROM TI : debut du burst + 2 (23 cale)
        STL     A, *AR4+                ; a_serv_demod : TOA
        LD      *(V_BEST), A
        STL     A, *AR4+                ; PM (non calibre)
        ST      #0, *AR4+               ; ANGLE (non mesure)
        ST      #4000h, *AR4+           ; SNR (non mesure)
        MAR     *+AR4(3)                ; a_pm[3]
        LD      *(V_CRC), A
        STL     A, *AR4+                ; a_sch[0]
        ST      #0, *AR4+
        ST      #0, *AR4+
        STM     #SB_SEG + 15, AR2       ; a_sch[3] : u[0..15], u[0] en bit 0
        LD      #0, B
        STM     #15, AR0
sb_m3:
        SFTL    B, 1
        OR      *AR2-, B
        BANZ    sb_m3, *AR0-
        STL     B, *AR4+
        STM     #SB_SEG + 24, AR2       ; a_sch[4] : u[16..24]
        LD      #0, B
        STM     #8, AR0
sb_m4:
        SFTL    B, 1
        OR      *AR2-, B
        BANZ    sb_m4, *AR0-
        STL     B, *AR4+
        B       dma_fin

; ---------------------------------------------------------------------------------------------
; NB : lecture d'un bloc xCCH (GSM 05.02 5.2.3, 05.03 4.1). Une fenetre de 151 echantillons par
; burst, quatre bursts par bloc (d_burst_d 0..3).
;  1. cadrage et derotation, comme pour le SB.
;  2. correlation avec les 16 symboles centraux de la sequence d'entrainement (TSC de
;     d_ctrl_system) : C[k] = (1/16) somme r[61 + k + n] a[n], n = 5..20, k = 0..10.
;  3. les 4 coefficients consecutifs de plus grande energie : canal h[0..3], le symbole s du burst
;     est vu a l'echantillon s + m0.
;  4. egaliseur de Viterbi a 8 etats sur chaque demi-burst (depart libre) : symboles 0..64 puis
;     84..147 ; 2 x 57 bits DECIDES (pas de valeur souple) ranges par burst.
;  5. au 4e burst : desentrelacement (c(k) = burst k mod 4, rang 2 (49 k mod 57) + (k mod 8) / 4),
;     Viterbi du code convolutif (456 -> 228, depart et arrivee a l'etat 0) deroule en 8 papillons,
;     controle FIRE g(D) = D^40+D^26+D^23+D^17+D^3+1 (reste inverse), puis a_cd : [0] B_BLUD et
;     FIRE1 en cas d'erreur, [2] nombre de bits codes corriges, [3..14] les 23 octets.
;  6. dans la page R de la commande : d_task_d, d_burst_d, a_serv_demod (TOA : rang de la fenetre
;     de canal + 3, soit le debut du burst + 2 comme la ROM TI ; PM non calibre ; ANGLE 0 et SNR 4000h, non mesures).
nb_armer:
        ST      #3, *(V_FB)
        ST      #0, *(V_FB_TR)
        LD      *(V_RPAGE), A
        STL     A, *(V_SB_RPAGE)
        LD      *(V_PAGE), A
        ADD     #1, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #3, A
        STL     A, *(V_NB_BURST)
        MAR     *+AR2(DB_CTRL_SYSTEM - 1)
        LD      *AR2, A
        AND     #7, A
        STL     A, *(V_NB_TSC)
        ST      #025Ch, *(V_XR)         ; ALGTH : 604 octets = 151 echantillons complexes
        B       fen_ports

nb_traiter:
        ST      #0, *(V_FB)
        STM     #SB_R + 2 * NB_N, AR3   ; au-dela de la fenetre : zero (fin du second demi-burst)
        RPTZ    A, #25
        STL     A, *AR3+
        STM     #DMA_BUF, AR2
        LD      *(V_TMP), A
        AND     #10h, A
        BC      nb_page_ok, ANEQ
        STM     #DMA_BUF + 2 * NB_N, AR2
nb_page_ok:
        STM     #SB_R, AR3
        STM     #NB_N - 1, AR4
        CALL    derot
        ; 2. correlations
        LD      *(V_NB_TSC), A
        SFTL    A, 4
        ADD     #tab_tsc, A
        AND     #0FFFFh, A              ; SXM : une table au-dela de 7FFFh serait etendue en negatif
        STM     #SB_A, AR3
        RPT     #15
        READA   *AR3+
        ST      #SB_R + 2 * 66, *(V_PTR)
        STM     #SB_C, AR4
        STM     #10, AR5
nb_cm:
        LD      *(V_PTR), A
        STLM    A, AR2
        STM     #SB_A, AR3
        STM     #15, AR0
        LD      #0, A
        LD      #0, B
nb_cn:
        LD      *AR3+, T
        MAC     *AR2+, A
        MAC     *AR2+, B
        BANZ    nb_cn, *AR0-
        SFTA    A, -4
        STL     A, *AR4+
        SFTA    B, -4
        STL     B, *AR4+
        LD      *(V_PTR), A
        ADD     #2, A
        STL     A, *(V_PTR)
        BANZ    nb_cm, *AR5-
        STM     #SB_C, AR2
        STM     #SB_P, AR3
        STM     #10, AR0
nb_p:
        LD      *AR2, T
        MPY     *AR2+, A
        LD      *AR2, T
        MAC     *AR2+, A
        DST     A, *AR3
        MAR     *+AR3(2)
        BANZ    nb_p, *AR0-
        ; 3. canal
        ST      #7, *(V_CNT)
        CALL    canal
        ; 4. premier demi-burst : echantillon m0, 65 pas, symboles 0..64 ; e[0..56] = s[3..59]
        LD      *(V_NB_BURST), T
        MPY     #114, A
        ADD     #NB_BITS, A
        LD      *(V_NB_TACHE), B
        SUB     #TCHT_DSP_TASK, B
        BC      nb_dst_ok, BNEQ
        ADD     #TCH_RX - NB_BITS, A    ; TCH/F : burst t dans l'anneau de 12
nb_dst_ok:
        STL     A, *(V_NB_DST)
        LD      *(V_M0), A
        SFTL    A, 1
        ADD     #SB_R, A
        STL     A, *(V_PTR)
        ST      #65, *(V_NSTEP)
        ST      #0, *(V_MODE)
        ST      #8, *(V_NST)
        CALL    sb_viterbi
        LD      *(SB_SEG + 60), A
        STL     A, *(V_HLB)             ; hl = s(60)
        LD      *(V_NB_DST), A
        STLM    A, AR3
        STM     #SB_SEG + 3, AR2
        STM     #56, AR0
nb_c1:
        LD      *AR2+, A
        STL     A, *AR3+
        BANZ    nb_c1, *AR0-
        ; second demi-burst : echantillon m0 + 84, 64 pas, symboles 84..147 ; e[57..113] = s[88..144]
        LD      *(V_M0), A
        ADD     #84, A
        SFTL    A, 1
        ADD     #SB_R, A
        STL     A, *(V_PTR)
        ST      #64, *(V_NSTEP)
        CALL    sb_viterbi
        LD      *(SB_SEG + 3), A
        STL     A, *(V_HUB)             ; hu = s(87)
        LD      *(V_NB_DST), A
        ADD     #57, A
        STLM    A, AR3
        STM     #SB_SEG + 4, AR2
        STM     #56, AR0
nb_c2:
        LD      *AR2+, A
        STL     A, *AR3+
        BANZ    nb_c2, *AR0-
        CALL    a5_dl
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      nb_pas_vol, ANEQ
        LD      *(V_NB_BURST), A
        ADD     #TCH_HL, A
        STLM    A, AR2
        NOP
        NOP
        LD      *(V_HLB), A
        STL     A, *AR2
        MAR     *+AR2(16)               ; TCH_HU
        LD      *(V_HUB), A
        STL     A, *AR2
nb_pas_vol:
        ; 6. page R de la commande
        LD      *(V_SB_RPAGE), A
        STLM    A, AR4
        NOP
        NOP
        LD      *(V_NB_TACHE), A
        STL     A, *AR4+                ; d_task_d
        LD      *(V_NB_BURST), A
        STL     A, *AR4+                ; d_burst_d
        MAR     *+AR4(6)
        LD      *(V_M0), A
        ADD     #3, A                   ; convention de la ROM TI : debut du burst + 2
        STL     A, *AR4+                ; a_serv_demod : TOA
        LD      *(V_BEST), A
        STL     A, *AR4+                ; PM (non calibre)
        ST      #0, *AR4+               ; ANGLE (non mesure)
        ST      #4000h, *AR4+           ; SNR (non mesure)
        LD      *(V_NB_BURST), A
        AND     #3, A                   ; xCCH, SACCH/T : burst 3 ; TCH/F : t mod 4 = 3
        SUB     #3, A
        BC      dma_fin, ANEQ
        CALL    nb_bases
        ; 5. desentrelacement : c(k) = burst B(k) en 2 ((49 k) mod 57) + ((k mod 8) div 4), B(k)
        ;    = k mod 4 (xCCH, 4 bursts) ou k mod 8 (FACCH/F, 8 bursts en diagonale), via V_TBASE
        ST      #0, *(V_NS)             ; k
        ST      #0, *(V_S)              ; 49 k mod 57
        STM     #NB_C, AR3
        STM     #455, AR4
nb_des:
        LD      *(V_NS), A
        AND     #7, A
        ADD     #V_TBASE, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        LD      *(V_S), B
        SFTL    B, 1
        ADD     B, A
        LD      *(V_NS), B
        AND     #4, B
        SFTL    B, -2
        ADD     B, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        STL     A, *AR3+
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        LD      *(V_S), A
        ADD     #49, A
        SUB     #57, A
        BC      nb_des_p, AGEQ
        ADD     #57, A
nb_des_p:
        STL     A, *(V_S)
        BANZ    nb_des, *AR4-
        ; TCH/F : FACCH si au moins 4 des 8 bits de vol sont a 1, sinon parole FR (05.03 3.1) :
        ; classe 2 c(378..455) -> d(182..259), puis Viterbi de 189 pas (+ 1 pas nul : c(378..379)
        ; = 0, l'etat 0 y reste) au lieu de 228.
        ST      #113, *(V_VN)
        ST      #228, *(V_VSTEP)
        ST      #0, *(V_PAROLE)
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      nb_vit, ANEQ
        LD      *(V_VOL), A
        SUB     #4, A
        BC      nb_vit, AGEQ
        ST      #1, *(V_PAROLE)
        ST      #94, *(V_VN)
        ST      #190, *(V_VSTEP)
        STM     #NB_C + 378, AR2
        STM     #TCH_D_DL + 182, AR3
        STM     #77, AR0
nb_cl2:
        LD      *AR2+, A
        STL     A, *AR3+
        BANZ    nb_cl2, *AR0-
        ST      #0, *(NB_C + 378)
        ST      #0, *(NB_C + 379)
nb_vit:
        ; Viterbi du code : metriques sur 16 bits, etat 0 a 0, les autres a 1000. Pour les etats
        ; 2i et 2i+1 (predecesseurs i et i+8), avec d = distance de la paire recue a la sortie
        ; c(2i) du codeur : m(2i) = min(m(i) + d, m(i+8) + 2 - d), m(2i+1) = min(m(i) + 2 - d,
        ; m(i+8) + d). Le bit de l'etat dans le mot de decisions : 1 si le predecesseur est i+8.
        STM     #SB_PM, AR2
        ST      #0, *AR2+
        STM     #14, AR0
nb_vi:
        ST      #1000, *AR2+
        BANZ    nb_vi, *AR0-
        STM     #NB_C, AR3
        STM     #SB_HIST, AR5
        LD      *(V_VN), A
        STLM    A, AR4                  ; 114 (ou 95) fois deux pas
nb_vpas:
        LD      *AR3+, A
        STL     A, *(V_XR)
        LD      *AR3+, B
        ADD     B, A
        STL     A, *(NB_D)
        NEG     A
        ADD     #2, A
        STL     A, *(NB_D + 3)
        LD      #1, A
        SUB     B, A
        ADD     *(V_XR), A
        STL     A, *(NB_D + 1)
        NEG     A
        ADD     #2, A
        STL     A, *(NB_D + 2)
        ST      #0, *AR5
        LD      *(SB_PM + 0), A
        ADD     *(NB_D + 0), A
        LD      *(SB_PM + 8), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_NPM + 0)
        SUB     B, A
        BC      nbv0_0, ALEQ
        STL     B, *(SB_NPM + 0)
        ORM     #1, *AR5
nbv0_0:
        LD      *(SB_PM + 0), A
        ADD     *(NB_D + 3), A
        LD      *(SB_PM + 8), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_NPM + 1)
        SUB     B, A
        BC      nbv0_1, ALEQ
        STL     B, *(SB_NPM + 1)
        ORM     #2, *AR5
nbv0_1:
        LD      *(SB_PM + 1), A
        ADD     *(NB_D + 1), A
        LD      *(SB_PM + 9), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_NPM + 2)
        SUB     B, A
        BC      nbv0_2, ALEQ
        STL     B, *(SB_NPM + 2)
        ORM     #4, *AR5
nbv0_2:
        LD      *(SB_PM + 1), A
        ADD     *(NB_D + 2), A
        LD      *(SB_PM + 9), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_NPM + 3)
        SUB     B, A
        BC      nbv0_3, ALEQ
        STL     B, *(SB_NPM + 3)
        ORM     #8, *AR5
nbv0_3:
        LD      *(SB_PM + 2), A
        ADD     *(NB_D + 0), A
        LD      *(SB_PM + 10), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_NPM + 4)
        SUB     B, A
        BC      nbv0_4, ALEQ
        STL     B, *(SB_NPM + 4)
        ORM     #16, *AR5
nbv0_4:
        LD      *(SB_PM + 2), A
        ADD     *(NB_D + 3), A
        LD      *(SB_PM + 10), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_NPM + 5)
        SUB     B, A
        BC      nbv0_5, ALEQ
        STL     B, *(SB_NPM + 5)
        ORM     #32, *AR5
nbv0_5:
        LD      *(SB_PM + 3), A
        ADD     *(NB_D + 1), A
        LD      *(SB_PM + 11), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_NPM + 6)
        SUB     B, A
        BC      nbv0_6, ALEQ
        STL     B, *(SB_NPM + 6)
        ORM     #64, *AR5
nbv0_6:
        LD      *(SB_PM + 3), A
        ADD     *(NB_D + 2), A
        LD      *(SB_PM + 11), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_NPM + 7)
        SUB     B, A
        BC      nbv0_7, ALEQ
        STL     B, *(SB_NPM + 7)
        ORM     #128, *AR5
nbv0_7:
        LD      *(SB_PM + 4), A
        ADD     *(NB_D + 3), A
        LD      *(SB_PM + 12), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_NPM + 8)
        SUB     B, A
        BC      nbv0_8, ALEQ
        STL     B, *(SB_NPM + 8)
        ORM     #256, *AR5
nbv0_8:
        LD      *(SB_PM + 4), A
        ADD     *(NB_D + 0), A
        LD      *(SB_PM + 12), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_NPM + 9)
        SUB     B, A
        BC      nbv0_9, ALEQ
        STL     B, *(SB_NPM + 9)
        ORM     #512, *AR5
nbv0_9:
        LD      *(SB_PM + 5), A
        ADD     *(NB_D + 2), A
        LD      *(SB_PM + 13), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_NPM + 10)
        SUB     B, A
        BC      nbv0_10, ALEQ
        STL     B, *(SB_NPM + 10)
        ORM     #1024, *AR5
nbv0_10:
        LD      *(SB_PM + 5), A
        ADD     *(NB_D + 1), A
        LD      *(SB_PM + 13), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_NPM + 11)
        SUB     B, A
        BC      nbv0_11, ALEQ
        STL     B, *(SB_NPM + 11)
        ORM     #2048, *AR5
nbv0_11:
        LD      *(SB_PM + 6), A
        ADD     *(NB_D + 3), A
        LD      *(SB_PM + 14), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_NPM + 12)
        SUB     B, A
        BC      nbv0_12, ALEQ
        STL     B, *(SB_NPM + 12)
        ORM     #4096, *AR5
nbv0_12:
        LD      *(SB_PM + 6), A
        ADD     *(NB_D + 0), A
        LD      *(SB_PM + 14), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_NPM + 13)
        SUB     B, A
        BC      nbv0_13, ALEQ
        STL     B, *(SB_NPM + 13)
        ORM     #8192, *AR5
nbv0_13:
        LD      *(SB_PM + 7), A
        ADD     *(NB_D + 2), A
        LD      *(SB_PM + 15), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_NPM + 14)
        SUB     B, A
        BC      nbv0_14, ALEQ
        STL     B, *(SB_NPM + 14)
        ORM     #16384, *AR5
nbv0_14:
        LD      *(SB_PM + 7), A
        ADD     *(NB_D + 1), A
        LD      *(SB_PM + 15), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_NPM + 15)
        SUB     B, A
        BC      nbv0_15, ALEQ
        STL     B, *(SB_NPM + 15)
        ORM     #32768, *AR5
nbv0_15:
        MAR     *AR5+
        LD      *AR3+, A
        STL     A, *(V_XR)
        LD      *AR3+, B
        ADD     B, A
        STL     A, *(NB_D)
        NEG     A
        ADD     #2, A
        STL     A, *(NB_D + 3)
        LD      #1, A
        SUB     B, A
        ADD     *(V_XR), A
        STL     A, *(NB_D + 1)
        NEG     A
        ADD     #2, A
        STL     A, *(NB_D + 2)
        ST      #0, *AR5
        LD      *(SB_NPM + 0), A
        ADD     *(NB_D + 0), A
        LD      *(SB_NPM + 8), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_PM + 0)
        SUB     B, A
        BC      nbv1_0, ALEQ
        STL     B, *(SB_PM + 0)
        ORM     #1, *AR5
nbv1_0:
        LD      *(SB_NPM + 0), A
        ADD     *(NB_D + 3), A
        LD      *(SB_NPM + 8), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_PM + 1)
        SUB     B, A
        BC      nbv1_1, ALEQ
        STL     B, *(SB_PM + 1)
        ORM     #2, *AR5
nbv1_1:
        LD      *(SB_NPM + 1), A
        ADD     *(NB_D + 1), A
        LD      *(SB_NPM + 9), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_PM + 2)
        SUB     B, A
        BC      nbv1_2, ALEQ
        STL     B, *(SB_PM + 2)
        ORM     #4, *AR5
nbv1_2:
        LD      *(SB_NPM + 1), A
        ADD     *(NB_D + 2), A
        LD      *(SB_NPM + 9), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_PM + 3)
        SUB     B, A
        BC      nbv1_3, ALEQ
        STL     B, *(SB_PM + 3)
        ORM     #8, *AR5
nbv1_3:
        LD      *(SB_NPM + 2), A
        ADD     *(NB_D + 0), A
        LD      *(SB_NPM + 10), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_PM + 4)
        SUB     B, A
        BC      nbv1_4, ALEQ
        STL     B, *(SB_PM + 4)
        ORM     #16, *AR5
nbv1_4:
        LD      *(SB_NPM + 2), A
        ADD     *(NB_D + 3), A
        LD      *(SB_NPM + 10), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_PM + 5)
        SUB     B, A
        BC      nbv1_5, ALEQ
        STL     B, *(SB_PM + 5)
        ORM     #32, *AR5
nbv1_5:
        LD      *(SB_NPM + 3), A
        ADD     *(NB_D + 1), A
        LD      *(SB_NPM + 11), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_PM + 6)
        SUB     B, A
        BC      nbv1_6, ALEQ
        STL     B, *(SB_PM + 6)
        ORM     #64, *AR5
nbv1_6:
        LD      *(SB_NPM + 3), A
        ADD     *(NB_D + 2), A
        LD      *(SB_NPM + 11), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_PM + 7)
        SUB     B, A
        BC      nbv1_7, ALEQ
        STL     B, *(SB_PM + 7)
        ORM     #128, *AR5
nbv1_7:
        LD      *(SB_NPM + 4), A
        ADD     *(NB_D + 3), A
        LD      *(SB_NPM + 12), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_PM + 8)
        SUB     B, A
        BC      nbv1_8, ALEQ
        STL     B, *(SB_PM + 8)
        ORM     #256, *AR5
nbv1_8:
        LD      *(SB_NPM + 4), A
        ADD     *(NB_D + 0), A
        LD      *(SB_NPM + 12), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_PM + 9)
        SUB     B, A
        BC      nbv1_9, ALEQ
        STL     B, *(SB_PM + 9)
        ORM     #512, *AR5
nbv1_9:
        LD      *(SB_NPM + 5), A
        ADD     *(NB_D + 2), A
        LD      *(SB_NPM + 13), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_PM + 10)
        SUB     B, A
        BC      nbv1_10, ALEQ
        STL     B, *(SB_PM + 10)
        ORM     #1024, *AR5
nbv1_10:
        LD      *(SB_NPM + 5), A
        ADD     *(NB_D + 1), A
        LD      *(SB_NPM + 13), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_PM + 11)
        SUB     B, A
        BC      nbv1_11, ALEQ
        STL     B, *(SB_PM + 11)
        ORM     #2048, *AR5
nbv1_11:
        LD      *(SB_NPM + 6), A
        ADD     *(NB_D + 3), A
        LD      *(SB_NPM + 14), B
        ADD     *(NB_D + 0), B
        STL     A, *(SB_PM + 12)
        SUB     B, A
        BC      nbv1_12, ALEQ
        STL     B, *(SB_PM + 12)
        ORM     #4096, *AR5
nbv1_12:
        LD      *(SB_NPM + 6), A
        ADD     *(NB_D + 0), A
        LD      *(SB_NPM + 14), B
        ADD     *(NB_D + 3), B
        STL     A, *(SB_PM + 13)
        SUB     B, A
        BC      nbv1_13, ALEQ
        STL     B, *(SB_PM + 13)
        ORM     #8192, *AR5
nbv1_13:
        LD      *(SB_NPM + 7), A
        ADD     *(NB_D + 2), A
        LD      *(SB_NPM + 15), B
        ADD     *(NB_D + 1), B
        STL     A, *(SB_PM + 14)
        SUB     B, A
        BC      nbv1_14, ALEQ
        STL     B, *(SB_PM + 14)
        ORM     #16384, *AR5
nbv1_14:
        LD      *(SB_NPM + 7), A
        ADD     *(NB_D + 1), A
        LD      *(SB_NPM + 15), B
        ADD     *(NB_D + 2), B
        STL     A, *(SB_PM + 15)
        SUB     B, A
        BC      nbv1_15, ALEQ
        STL     B, *(SB_PM + 15)
        ORM     #32768, *AR5
nbv1_15:
        MAR     *AR5+
        BANZ    nb_vpas, *AR4-
        LD      *(V_VSTEP), A
        STL     A, *(V_NSTEP)
        ST      #1, *(V_MODE)
        ST      #16, *(V_NST)
        CALL    sbv_remontee
        LD      *(V_PAROLE), A
        BC      parole_dl, ANEQ
        LD      *(V_NB_TACHE), A        ; TCH/F vole par le FACCH : trame mauvaise au haut-parleur
        SUB     #TCHT_DSP_TASK, A
        BC      nb_pas_fac, ANEQ
        CALL    voc_fac
nb_pas_fac:
        ; FIRE : division de u(0..223) par g ; le reste, ajoute a la parite recue, vaut 40 uns
        STM     #SB_SEG, AR2
        STM     #V_U, AR3
        STM     #223, AR0
nb_cp:
        LD      *AR2+, A
        STL     A, *AR3+
        BANZ    nb_cp, *AR0-
        STM     #V_U, AR2
        STM     #183, AR3
nb_div:
        LD      *AR2, A
        BC      nb_div_suite, AEQ
        XORM    #1, *AR2(14)
        XORM    #1, *AR2(17)
        XORM    #1, *AR2(23)
        XORM    #1, *AR2(37)
        XORM    #1, *AR2(40)
nb_div_suite:
        MAR     *AR2+
        BANZ    nb_div, *AR3-
        STM     #V_U + 184, AR2
        LD      #0, A
        STM     #39, AR0
nb_fs:
        ADD     *AR2+, A
        BANZ    nb_fs, *AR0-
        SUB     #40, A
        ST      #8000h, *(V_CRC)        ; B_BLUD
        BC      nb_fire_ok, AEQ
        ST      #8040h, *(V_CRC)        ; B_FIRE1 : erreur
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      dma_fin, AEQ            ; TCH/F : pas un FACCH (parole, ou rien) : a_fd intact
nb_fire_ok:
        STM     #SB_SEG + 184, AR2      ; le 24e octet n'existe pas
        RPTZ    A, #7
        STL     A, *AR2+
        STM     #NDB_A_CD, AR4
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      nb_a_cd, ANEQ
        STM     #NDB_A_FD, AR4          ; FACCH/F
nb_a_cd:
        LD      *(V_CRC), A
        STL     A, *AR4+
        ST      #0, *AR4+
        LD      *(SB_PM), A
        STL     A, *AR4+                ; bits codes corriges
        STM     #SB_SEG + 15, AR2       ; u(16 w + b) en bit b du mot w
        STM     #11, AR3
nb_w:
        LD      #0, B
        STM     #15, AR0
nb_wb:
        SFTL    B, 1
        OR      *AR2-, B
        BANZ    nb_wb, *AR0-
        STL     B, *AR4+
        MAR     *+AR2(32)
        BANZ    nb_w, *AR3-
        B       dma_fin

; derot : AR2 fenetre (I, Q), AR3 sortie, AR4 nombre d'echantillons - 1. r[n] = (z[n] >> 6) (-j)^n
derot:
        ST      #0, *(V_NS)
sb_rot:
        LD      *AR2+, A
        SFTA    A, -6
        STL     A, *(V_I)
        LD      *AR2+, A
        SFTA    A, -6
        STL     A, *(V_Q)
        LD      *(V_NS), A
        AND     #3, A
        BC      sb_r0, AEQ
        SUB     #1, A
        BC      sb_r1, AEQ
        SUB     #1, A
        BC      sb_r2, AEQ
        LD      *(V_Q), A               ; n = 3 mod 4 : (-Q, I)
        NEG     A
        STL     A, *AR3+
        LD      *(V_I), A
        STL     A, *AR3+
        B       sb_rn
sb_r0:
        LD      *(V_I), A               ; (I, Q)
        STL     A, *AR3+
        LD      *(V_Q), A
        STL     A, *AR3+
        B       sb_rn
sb_r1:
        LD      *(V_Q), A               ; (Q, -I)
        STL     A, *AR3+
        LD      *(V_I), A
        NEG     A
        STL     A, *AR3+
        B       sb_rn
sb_r2:
        LD      *(V_I), A               ; (-I, -Q)
        NEG     A
        STL     A, *AR3+
        LD      *(V_Q), A
        NEG     A
        STL     A, *AR3+
sb_rn:
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        BANZ    sb_rot, *AR4-
        RET

; canal : V_CNT + 1 fenetres de 4 coefficients parmi les energies SB_P ; rend V_M0, V_BEST et la table
; SB_E des valeurs attendues : E[v] = somme h[i] a(i), a(i) = 1 - 2 bit i de v
canal:
        LD      #0, A
        DST     A, *(V_BEST)
        ST      #0, *(V_M0)
        ST      #0, *(V_NS)
        ST      #SB_P, *(V_PTR)
        LD      *(V_CNT), A
        STLM    A, AR0
        NOP
        NOP
sb_f:
        LD      *(V_PTR), A
        STLM    A, AR2
        NOP
        NOP
        DLD     *AR2, A
        MAR     *+AR2(2)
        DADD    *AR2, A
        MAR     *+AR2(2)
        DADD    *AR2, A
        MAR     *+AR2(2)
        DADD    *AR2, A
        DLD     *(V_BEST), B
        SUB     A, B                    ; meilleure - celle-ci
        BC      sb_f_n, BGEQ
        DST     A, *(V_BEST)
        LD      *(V_NS), A
        STL     A, *(V_M0)
sb_f_n:
        LD      *(V_PTR), A
        ADD     #2, A
        STL     A, *(V_PTR)
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        BANZ    sb_f, *AR0-
        ; valeurs attendues : E[v] = somme h[i] a(i), a(i) = 1 - 2 bit i de v
        LD      *(V_M0), A
        SFTL    A, 1
        ADD     #SB_C, A
        STLM    A, AR2
        STM     #3, AR0
        LD      #0, A
        LD      #0, B
sb_e0:
        ADD     *AR2+, A
        ADD     *AR2+, B
        BANZ    sb_e0, *AR0-
        STL     A, *(SB_E)
        STL     B, *(SB_E + 1)
        MAR     *+AR2(-8)               ; retour sur h[0]
        ST      #1, *(V_STEP)
        STM     #3, AR5
sb_ei:
        STM     #SB_E, AR3
        LD      *(V_STEP), A
        SFTL    A, 1
        ADD     #SB_E, A
        STLM    A, AR4
        LD      *(V_STEP), A
        SUB     #1, A
        STLM    A, AR0
        NOP
        NOP
sb_ev:
        LD      *AR2+, A                ; Re h[i]
        SFTA    A, 1
        NEG     A
        ADD     *AR3+, A
        STL     A, *AR4+
        LD      *AR2-, A                ; Im h[i]
        SFTA    A, 1
        NEG     A
        ADD     *AR3+, A
        STL     A, *AR4+
        BANZ    sb_ev, *AR0-
        MAR     *+AR2(2)
        LD      *(V_STEP), A
        SFTL    A, 1
        STL     A, *(V_STEP)
        BANZ    sb_ei, *AR5-
        RET

; Metrique d'une branche, en ligne dans la boucle : A = v (0..2 V_NST - 1) ; rend en A
; pm[v >> 1] + metrique de branche.
; sb_viterbi : V_NST etats (8 ou 16), deux branches par etat. V_PTR : adresse des paires d'entree (une par
; pas), V_NSTEP : nombre de pas, V_MODE : 0 egaliseur (depart libre, arrivee au meilleur etat),
; 1 code convolutif (depart et arrivee a l'etat 0). Etat : les 3 ou 4 derniers bits, le plus recent
; en bit 0 ; v = (etat << 1) | bit entrant. Bits decides en SB_SEG[0..V_NSTEP - 1].
sb_viterbi:
        STM     #SB_PM, AR2
        LD      #0, A
        RPT     #31
        STL     A, *AR2+
        LD      *(V_MODE), A
        BC      sbv_init_ok, AEQ
        STM     #SB_PM + 3, AR2         ; etats 1..15 : 1000
        STM     #14, AR0
sbv_init:
        ST      #1000, *AR2
        MAR     *+AR2(2)
        BANZ    sbv_init, *AR0-
sbv_init_ok:
        ST      #SB_PM, *(V_PMSRC)
        ST      #SB_NPM, *(V_PMDST)
        STM     #SB_HIST, AR5
        LD      *(V_NSTEP), A
        STL     A, *(V_CNT)
sbv_pas:
        LD      *(V_PTR), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2+, A
        STL     A, *(V_XR)
        LD      *AR2+, A
        STL     A, *(V_XI)
        LD      *(V_PTR), A
        ADD     #2, A
        STL     A, *(V_PTR)
        ST      #0, *(V_W)
        ST      #0, *(V_NS)
        ST      #1, *(V_BIT)
        LD      *(V_PMDST), A
        STLM    A, AR4
        LD      *(V_NST), A
        SUB     #1, A
        STLM    A, AR0
        NOP
        NOP
sbv_etat:
        LD      *(V_NS), A              ; branche 0 : v = ns
        STL     A, *(V_D)
        LD      *(V_MODE), B
        BC      sbb_conv0, BNEQ
        SFTL    A, 1
        ADD     #SB_E, A
        STLM    A, AR2
        NOP
        NOP
        LD      *(V_XR), A
        SUB     *AR2+, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     *(V_TMP), A
        LD      *(V_XI), B
        SUB     *AR2, B
        STL     B, *(V_TMP)
        LD      *(V_TMP), T
        MAC     *(V_TMP), A
        B       sbb_pm0
sbb_conv0:
        ADD     #SB_CT, A               ; c(2k) = parite(v & 19h), c(2k+1) = parite(v & 1Bh) : tables
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        XOR     *(V_XR), A
        STL     A, *(V_TMP)
        MAR     *+AR2(32)
        LD      *AR2, A
        XOR     *(V_XI), A
        ADD     *(V_TMP), A
sbb_pm0:
        LD      *(V_D), B
        AND     #1Eh, B
        ADD     *(V_PMSRC), B
        STLM    B, AR2
        NOP
        NOP
        DADD    *AR2, A
        DST     A, *(V_MET)
        LD      *(V_NS), A              ; branche 1 : v = ns + V_NST
        ADD     *(V_NST), A
        STL     A, *(V_D)
        LD      *(V_MODE), B
        BC      sbb_conv1, BNEQ
        SFTL    A, 1
        ADD     #SB_E, A
        STLM    A, AR2
        NOP
        NOP
        LD      *(V_XR), A
        SUB     *AR2+, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     *(V_TMP), A
        LD      *(V_XI), B
        SUB     *AR2, B
        STL     B, *(V_TMP)
        LD      *(V_TMP), T
        MAC     *(V_TMP), A
        B       sbb_pm1
sbb_conv1:
        ADD     #SB_CT, A               ; c(2k) = parite(v & 19h), c(2k+1) = parite(v & 1Bh) : tables
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        XOR     *(V_XR), A
        STL     A, *(V_TMP)
        MAR     *+AR2(32)
        LD      *AR2, A
        XOR     *(V_XI), A
        ADD     *(V_TMP), A
sbb_pm1:
        LD      *(V_D), B
        AND     #1Eh, B
        ADD     *(V_PMSRC), B
        STLM    B, AR2
        NOP
        NOP
        DADD    *AR2, A
        DLD     *(V_MET), B
        SUB     A, B                    ; branche 0 - branche 1
        BC      sbv_x0, BLEQ
        DST     A, *AR4
        LD      *(V_W), A
        OR      *(V_BIT), A
        STL     A, *(V_W)
        B       sbv_suiv
sbv_x0:
        DLD     *(V_MET), A
        DST     A, *AR4
sbv_suiv:
        MAR     *+AR4(2)
        LD      *(V_BIT), A
        SFTL    A, 1
        STL     A, *(V_BIT)
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        BANZ    sbv_etat, *AR0-
        LD      *(V_PMSRC), A           ; les deux tableaux de metriques changent de role
        LD      *(V_PMDST), B
        STL     B, *(V_PMSRC)
        STL     A, *(V_PMDST)
        LD      *(V_W), A
        STL     A, *AR5+
        LD      *(V_CNT), A
        SUB     #1, A
        STL     A, *(V_CNT)
        BC      sbv_pas, AGT
        ; remontee
sbv_remontee:
        ST      #0, *(V_S)
        LD      *(V_MODE), A
        BC      sbv_tb, ANEQ
        LD      *(V_PMSRC), A
        STLM    A, AR2
        NOP
        NOP
        DLD     *AR2, A
        DST     A, *(V_MET)
        ST      #0, *(V_NS)
        LD      *(V_NST), A
        SUB     #2, A
        STLM    A, AR0
        NOP
        NOP
sbv_min:
        MAR     *+AR2(2)
        LD      *(V_NS), A
        ADD     #1, A
        STL     A, *(V_NS)
        DLD     *AR2, A
        DLD     *(V_MET), B
        SUB     A, B                    ; meilleure - celle-ci
        BC      sbv_min_n, BLEQ
        DST     A, *(V_MET)
        LD      *(V_NS), A
        STL     A, *(V_S)
sbv_min_n:
        BANZ    sbv_min, *AR0-
sbv_tb:
        LD      #SB_SEG - 1, A
        ADD     *(V_NSTEP), A
        STLM    A, AR3
        NOP
        NOP
        LD      *(V_NSTEP), A
        STL     A, *(V_CNT)
sbv_tb_pas:
        MAR     *AR5-
        LD      *(V_S), A
        AND     #1, A
        STL     A, *AR3-
        LD      *AR5, B
        AND     #0FFFFh, B
        LD      *(V_S), A
sbv_dec:
        BC      sbv_dec_fin, AEQ
        SFTL    B, -1
        SUB     #1, A
        B       sbv_dec
sbv_dec_fin:
        AND     #1, B
        SFTL    B, 2                    ; bit le plus ancien de l'etat : 2 (8 etats) ou 3 (16)
        LD      *(V_NST), A
        SUB     #16, A
        XC      1, AEQ
        SFTL    B, 1
        LD      *(V_S), A
        SFTL    A, -1
        OR      B, A
        STL     A, *(V_S)
        LD      *(V_CNT), A
        SUB     #1, A
        STL     A, *(V_CNT)
        BC      sbv_tb_pas, AGT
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
; sequence d'entrainement etendue du SB (05.02 5.2.5), a = 1 - 2 bit, lue par MVPD
tab_sb:
        .word   0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,1,0FFFFh,1,0FFFFh,0FFFFh,1,1,1,0FFFFh,1
        .word   1,1,1,1,1,0FFFFh,1,1,1,1,1,1,0FFFFh,0FFFFh,0FFFFh,0FFFFh
        .word   1,1,0FFFFh,1,0FFFFh,0FFFFh,1,0FFFFh,1,0FFFFh,1,1,1,0FFFFh,1,0FFFFh
        .word   1,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh,1,1,1,1,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh
; sequences d'entrainement des NB (05.02 5.2.3), bits 5..20 des 26, en +1 (bit 0) / -1 (bit 1)
; retour des appels directs de tools/vocodeur_test (une routine de la ROM appelee seule)
vt_retour:
        B       vt_retour

        .include "vocodeur.s"

; trame de silence FR (06.10 / 06.11 tableau 1 : LAR 42 39 21 10 9 4 3 2, par sous-trame Nc 40,
; bc 0, Mc 1, xmaxc 0 : excitation nulle), dans l'ordre TI de a_du_1 (d(0..181), 4 bits nuls,
; d(182..259), 05.03 tableau 2)
tab_sil:
        .word   08380h,005E1h,0E008h,01000h,0E200h,0B0C5h,0862Ch,03161h
        .word   09E14h,0F3A7h,09D3Ch,0E81Eh,069B4h,029E7h,04F3Ah,079D3h,0CE00h

; sequences d'entrainement des NB (05.02 5.2.3), 26 bits, un par mot, lues par READA (tsp_nb)
tab_tsc26:
        .word   0,0,1,0,0,1,0,1,1,1,0,0,0,0,1,0,0,0,1,0,0,1,0,1,1,1
        .word   0,0,1,0,1,1,0,1,1,1,0,1,1,1,1,0,0,0,1,0,1,1,0,1,1,1
        .word   0,1,0,0,0,0,1,1,1,0,1,1,1,0,1,0,0,1,0,0,0,0,1,1,1,0
        .word   0,1,0,0,0,1,1,1,1,0,1,1,0,1,0,0,0,1,0,0,0,1,1,1,1,0
        .word   0,0,0,1,1,0,1,0,1,1,1,0,0,1,0,0,0,0,0,1,1,0,1,0,1,1
        .word   0,1,0,0,1,1,1,0,1,0,1,1,0,0,0,0,0,1,0,0,1,1,1,0,1,0
        .word   1,0,1,0,0,1,1,1,1,1,0,1,1,0,0,0,1,0,1,0,0,1,1,1,1,1
        .word   1,1,1,0,1,1,1,1,0,0,0,1,0,0,1,0,1,1,1,0,1,1,1,1,0,0
tab_tsc:
        .word   0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,1,1,1,0FFFFh,1,1,1,0FFFFh,1,1
        .word   0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,0FFFFh,1,1,1,0FFFFh,1,0FFFFh
        .word   1,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,1,1,0FFFFh,1,1,1
        .word   0FFFFh,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh,1,0FFFFh,1,1,1,0FFFFh,1,1,1
        .word   1,0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,1,0FFFFh,1,1,1,1,1,0FFFFh,0FFFFh
        .word   0FFFFh,0FFFFh,1,0FFFFh,1,0FFFFh,0FFFFh,1,1,1,1,1,0FFFFh,1,1,0FFFFh
        .word   0FFFFh,0FFFFh,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh,1,1,1,0FFFFh,1,0FFFFh,1,1
        .word   0FFFFh,0FFFFh,0FFFFh,1,1,1,0FFFFh,1,1,0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh
; sorties du codeur convolutif pour v = (etat << 1) | bit : c(2k), puis c(2k+1)
tab_conv:
        .word   0,1,0,1,0,1,0,1,1,0,1,0,1,0,1,0
        .word   1,0,1,0,1,0,1,0,0,1,0,1,0,1,0,1
        .word   0,1,1,0,0,1,1,0,1,0,0,1,1,0,0,1
        .word   1,0,0,1,1,0,0,1,0,1,1,0,0,1,1,0
fin_code:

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
        .loop   19                      ; 1 a 19 : NMI, SINT17..30, INT0..3, ... : retour
        RETE
        NOP
        NOP
        NOP
        .endloop
        B       it_vsp                  ; 20 : port voix (VSP), un echantillon a 8 kHz
        NOP
        NOP
        .loop   7                       ; 21 a 27 : retour
        RETE
        NOP
        NOP
        NOP
        .endloop
        B       it_trame                ; 28 : INT8, IT trame TPU
        NOP
        NOP
        RETE                            ; 29
        NOP
        NOP
        NOP
        B       it_dma                  ; 30 : INT10n, fin de transfert DMA2
        NOP
        NOP
        RETE                            ; 31
        NOP
        NOP
        NOP
