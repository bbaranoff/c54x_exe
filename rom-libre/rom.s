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
SB_HIST         .set    32C0h           ; un mot de decisions par pas (50 au plus)
SB_CODE         .set    3300h           ; 78 bits codes
SB_A            .set    3380h           ; sequence d'entrainement, 64 mots +1 / -1
SB_CT           .set    3400h           ; sorties du codeur par v : 32 mots c(2k), 32 mots c(2k+1)
SB_SEG          .set    33C0h           ; bits decides par un passage de Viterbi (50 au plus)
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

        .sect   ".text"                 ; PROM0, 7000h : point d'entree DSP_START
debut:
        SSBX    INTM
        ST      #VERSION1, *(NDB_VERSION1)
        ST      #VERSION2, *(NDB_VERSION2)
        ST      #0, *(NDB_ERROR)
        STM     #0FFFFh, IFR            ; rien en attente
        ST      #0, *(V_FB)
        STM     #IMR_TRAME | IMR_DMA, IMR   ; IT trame et fin de DMA2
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
        BC      pas_dcch, ANEQ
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
        LD      *(NDB_A5MODE), A
        RC      ANEQ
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
        RET

; mod57 : A = A mod 57 pour 0 <= A < 57 x 64
mod57:
        SUB     #57, A
        BC      mod57, AGEQ
        ADD     #57, A
        RET

dcch_coder:
        ; u(0..183) : octet k/8 de a_cu, bit k mod 8 (poids faible d'abord)
        STM     #NDB_A_CU + 3, AR2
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
        STM     #NDB_A_CU + 3, AR2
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
        STM     #V_C, AR4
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
        BC      sb_traiter, AEQ         ; V_FB = 2 : fenetre SB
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
;     (a 2 symboles pres). PM : poids fort de l'energie du canal, non calibre. ANGLE : 0, non
;     mesure. SNR : 4000h, non mesure.
sb_armer:
        ST      #2, *(V_FB)
        ST      #0, *(V_FB_TR)
        LD      *(V_RPAGE), A
        STL     A, *(V_SB_RPAGE)
        ADD     #15, A                  ; a_sch[0] : CRC faux tant que rien n'est decode
        STLM    A, AR2
        NOP
        NOP
        ST      #0100h, *AR2
        ST      #4, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #7002h, *(V_TMP)
        PORTW   *(V_TMP), 0FC20h        ; RAD : RIF RX
        ST      #2, *(V_TMP)
        PORTW   *(V_TMP), 0FC22h        ; RDPTH
        ST      #099Ch, *(V_TMP)
        PORTW   *(V_TMP), 0FC24h        ; AAD
        ST      #02FCh, *(V_TMP)        ; ALGTH : 764 octets = 191 echantillons complexes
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
        LD      #0, A
        DST     A, *(V_BEST)
        ST      #0, *(V_M0)
        ST      #0, *(V_NS)
        ST      #SB_P, *(V_PTR)
        STM     #43, AR0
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
        ST      #0, *(V_CRC)
        BC      sb_crc_ok, AEQ
        ST      #0100h, *(V_CRC)        ; B_SCH_CRC : 1 = erreur
sb_crc_ok:
        ; 6. resultats dans la page R de la commande
        LD      *(V_SB_RPAGE), A
        ADD     #8, A
        STLM    A, AR4
        NOP
        NOP
        LD      *(V_M0), A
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
        .loop   27                      ; 1 a 27 : NMI, SINT17..30, INT0..3, TINT, ... : retour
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
