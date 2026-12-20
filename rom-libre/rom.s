; SPDX-License-Identifier: GPL-2.0-or-later
; Copyright (C) 2026 Bastien Baranoff
; Code written with the support of Osmocom's work (osmocom-bb, libosmocore).
; Not affiliated with or endorsed by Osmocom.
;
; rom.s - free ROM of the Calypso DSP (C54x), written from scratch: boot, loader, IDLE loop,
; frame interrupt, FB / SB / NB reception, RACH, SDCCH / SACCH, TCH/F (FACCH, FR speech), A5,
; checksum. The FR vocoder and the voice port are in vocodeur.s; l1rom/ has the tasks in C.
;
; Contract, from osmocom-bb calypso/dsp.c and dsp_api.h (API RAM seen by the DSP at 0800h):
;   loader: BL_STATUS = API 07FFh (0FFFh), BL_ADDR_LO = API 07FEh (0FFEh);
;              BL_SIZE = API 07FDh (0FFDh); the DSP sets BL_STATUS_IDLE (1), the ARM writes
;              BL_CMD_COPY_BLOCK (2) with size 0 to start the DSP: we jump to debut (7000h).
;              BL_CMD_COPY_MODE (4) and the blocks with a size are acknowledged and ignored.
;   NDB at API 00D4h (08D4h): d_dsp_page +0, d_error_status +1, d_version_number1/2 +6/+7.
;   TPU frame IT: INT8, vector 28 (IPTR*80h + 70h), bit 12 of IMR/IFR.

        .mmregs
API_BL_STATUS   .set    0FFFh
API_BL_ADDR_LO  .set    0FFEh
API_BL_SIZE     .set    0FFDh
NDB             .set    08D4h
NDB_DSP_PAGE    .set    NDB + 0
NDB_ERROR       .set    NDB + 1
NDB_VERSION1    .set    NDB + 6
NDB_VERSION2    .set    NDB + 7
VERSION1        .set    3606h           ; API contract version (calypso_api.h API_VERSION_VALUE)
VERSION2        .set    0F001h          ; identity: free ROM "F0", version 1 (the TI ROM sets 0000h)
IMR_TRAME       .set    1000h           ; bit 12
W_PAGE0         .set    0800h           ; MCU -> DSP pages, 20 words each
W_PAGE1         .set    0814h
DB_TASK_RA      .set    7
D_RACH          .set    NDB + 358       ; (ra << 8) | (bsic << 2), prim_rach.c
RACH_DSP_TASK   .set    10
UL_CODE         .set    3F8Ah           ; coded bits, MSB first
TSP_SCRIPT      .set    3CC1h           ; 1C0Ah, 0, then 16 words of 10 bits (bits 15..6) | 06h
; Variables (DARAM)
V_PAGE          .set    2000h           ; base of the current W page
V_RA            .set    2001h
V_BSIC          .set    2002h
V_REG           .set    2003h
V_H             .set    2004h           ; convolutional encoder history
V_N             .set    2005h           ; counter
V_MOT           .set    2006h
BITS            .set    2010h           ; access burst: 88 words of 0/1
DB_TASK_U       .set    2
DB_BURST_U      .set    3
NDB_A_CU        .set    NDB + 306       ; 3 header words then 23 bytes, two per word (low byte first)
NDB_A5MODE      .set    NDB + 231
AUL_DSP_TASK    .set    11
DUL_DSP_TASK    .set    12
UL_MODE         .set    3FACh           ; 3: xCCH block
UL_PTR          .set    3D9Bh           ; 4280h + 8 * ((burst + 1) mod 4)
V_U             .set    2100h           ; 228 bits: 184 data, 40 parity, 4 tail
V_C             .set    2200h           ; 456 coded bits
V_E             .set    2400h           ; 114 bits of the interleaved burst
V_BURST         .set    2007h
R_PAGE0         .set    0828h           ; DSP -> MCU pages
R_PAGE1         .set    083Ch
DB_TASK_MD      .set    4
DB_DEBUG        .set    6               ; d_debug, in the W page and in the R page
R_A_PM          .set    12
CHECKSUM_DSP_TASK .set  33
V_RPAGE         .set    2009h
V_M             .set    2008h
; FB search (FCCH)
FB_DSP_TASK     .set    5
NDB_FB_DET      .set    NDB + 36        ; d_fb_det (0x08F8)
NDB_SYNC_DEMOD  .set    NDB + 38        ; a_sync_demod: TOA, PM, ANGLE, SNR (0x08FA..)
IMR_DMA         .set    4000h           ; INT10n, end of DMA2 transfer (vector 30, bit 14)
DMA_BUF         .set    0CCEh           ; AAD 099Ch bytes in the API -> data 0800h + 04CEh
FB_ECH_IT       .set    96              ; two pages of 48 complex samples per IT
FB_SUITE        .set    100             ; consecutive samples with Im(z[n] conj(z[n-1])) > 0
FB_TRAMES       .set    14              ; search frames at most (the firmware reads 12 attempts)
V_SRE           .set    2030h           ; sum of Re(c) over the run (32 bits, even address)
V_SIM           .set    2032h           ; sum of Im(c)
V_NUM           .set    2034h
V_FB            .set    2036h           ; 1: search in progress
V_FB_TR         .set    2037h           ; frames since arming
V_IDX           .set    2038h           ; sample index since arming
V_RUN           .set    2039h
V_DEB           .set    203Ah           ; index of the start of the run
V_I             .set    203Bh
V_Q             .set    203Ch
V_PI            .set    203Dh
V_PQ            .set    203Eh
V_DEN           .set    203Fh
V_TMP           .set    2040h
V_NEG           .set    2041h
V_RE            .set    2042h           ; Re(c) of the sample (32 bits)
V_PAGE_DMA      .set    2044h           ; next page to read (0 or 1)
FB_PAGE         .set    48              ; complex samples per page
FB_SAUT         .set    16              ; samples at the start of the run left out of the sum (transient)

; SB (SCH) reading
SB_DSP_TASK     .set    6
SB_N            .set    191             ; complex samples in the window (ALGTH 02FCh bytes)
SB_R            .set    3000h           ; 191 samples (Re, Im), scaled and derotated
SB_C            .set    3180h           ; 48 correlations (Re, Im) with the training sequence
SB_P            .set    31E0h           ; 48 energies, 32 bits
SB_E            .set    3240h           ; 32 expected values (Re, Im)
SB_PM           .set    3280h           ; 16 path metrics, 32 bits
SB_NPM          .set    32A0h
SB_BM           .set    32C0h           ; 16 branch metrics of the equalizer, 32 bits (sbe_bm)
SB_HIST         .set    3500h           ; one decision word per step (228 at most)
SB_CODE         .set    3300h           ; 78 coded bits
SB_A            .set    3380h           ; training sequence, 64 words +1 / -1
SB_CT           .set    3400h           ; encoder outputs per v: 32 words c(2k), 32 words c(2k+1)
SB_SEG          .set    3600h           ; bits decided by one Viterbi pass (228 at most)
V_SB_RPAGE      .set    32E0h           ; R page of the command
V_M0            .set    32E1h
V_BEST          .set    32E2h           ; 32 bits
V_MET           .set    32E4h           ; 32 bits
V_PTR           .set    32E7h
V_CNT           .set    32E8h
V_NS            .set    32E9h
V_W             .set    32EAh
V_XR            .set    32EBh
V_XI            .set    32ECh
V_MODE          .set    32EDh
V_S             .set    32EEh
V_D             .set    32EFh
V_BIT           .set    32F0h
V_STEP          .set    32F1h
V_K1365         .set    32F2h
V_NSTEP         .set    32F3h
V_CRC           .set    32F4h
V_PMSRC         .set    32F6h           ; metrics of the previous step
V_PMDST         .set    32F7h           ; metrics of the current step
V_SBI           .set    32F8h           ; SB block scratch (DP page SB_DP)
V_SBQ           .set    32F9h
V_SBT           .set    32FAh
SB_DP           .set    65h             ; DP page of SB_PM, SB_NPM, SB_BM and the SB scalars (3280h-32FFh)
; The SB code (derot to sbv_dec_fin) sets DP = SB_DP and reads that page by direct addressing.
; Write @SYM + n, never @(SYM + n): gas emits an extra 0000h word (ADD DP+0, A) for the latter.
V_NST           .set    32F5h           ; Viterbi states: 8 (equalizer) or 16 (code)
; xCCH block reading (NB): downlink BCCH, CCCH, SDCCH, SACCH
NB_N            .set    151             ; complex samples in the window (ALGTH 025Ch bytes)
NB_BITS         .set    3800h           ; 4 bursts of 114 decided bits
NB_C            .set    3A00h           ; 456 deinterleaved bits
NB_D            .set    20A0h           ; distance of the received pair to the 4 encoder outputs
NDB_A_CD        .set    NDB + 254       ; 3 header words then 23 bytes, two per word
DB_CTRL_SYSTEM  .set    16              ; bits 0..2: TSC
V_NB_BURST      .set    2088h
V_NB_TSC        .set    2089h
V_NB_TACHE      .set    208Ah
V_NB_DST        .set    208Bh
NDB_A_FD        .set    NDB + 269       ; downlink FACCH: header + 23 bytes
NDB_A_FU        .set    NDB + 321       ; uplink FACCH
DB_FN           .set    8               ; d_fn: bits 0..7 fn_report, bits 8..15 fn % 104
TCHT_DSP_TASK   .set    13
TCHA_DSP_TASK   .set    14
TCH_RX          .set    4400h           ; downlink TCH/F: 12 bursts of 114 bits, index fn % 13
TX_IB_A         .set    4A00h           ; uplink TCH/F: 8 x 114 interleaved bits, current block
TX_IB_B         .set    4E00h           ; and previous block (swapped at each block)
V_TBASE         .set    20C0h           ; 8 addresses: burst B (0..7) of the block to deinterleave
V_TX_CUR        .set    20C8h
V_TX_PREV       .set    20C9h
V_H_CUR         .set    20CAh           ; stealing flag of the current and previous blocks
V_H_PREV        .set    20CBh
V_HL            .set    20CCh           ; hl, hu of the final burst (tsp_nb)
V_HU            .set    20CDh
V_SRC           .set    20CEh           ; source of the block to encode (dcch_coder): a_cu + 3 or a_fu + 3
V_T             .set    20CFh
V_CDST          .set    20D0h           ; destination of the 456 coded bits (dcch_coder): V_C or TCH_C
TCH_C           .set    5200h           ; uplink FACCH/F: 456 coded bits (the SACCH/T keeps V_C
                                        ; between its bursts, 26 frames apart)
NDB_A_DD0       .set    NDB + 284       ; downlink TCH/F speech: header + 33 bytes, TI order
NDB_A_DU1       .set    NDB + 154       ; uplink TCH/F speech (subchannel 0)
TCH_HL          .set    4960h           ; hl and hu of each burst of the TCH_RX ring (12 + 12)
TCH_HU          .set    4970h
TCH_D_UL        .set    5400h           ; uplink speech: 272 bits of a_du (TI), then d(0..259)
TCH_U_UL        .set    5600h           ; u(0..188): reordered class 1 + parity + tail
CRC_UL          .set    5700h           ; 53 bits: d(0..49) and the CRC3 remainder
TCH_D_DL        .set    5800h           ; downlink speech: d(0..259)
TCH_S_DL        .set    5A00h           ; 272 bits, TI order (182, 4 zeros, 78, 8 zeros)
CRC_DL          .set    5B80h
TCH_SIL         .set    5C00h           ; FR silence frame (17 words, TI order), copied from tab_sil
V_VN            .set    20D1h           ; code Viterbi: step pairs - 1, step
V_VSTEP         .set    20D2h
V_PAROLE        .set    20D3h
V_VOL           .set    20D4h           ; stealing flags set to 1 in the TCH/F block (0..8)
V_HLB           .set    20D5h
V_HUB           .set    20D6h
V_A5C           .set    20D7h           ; control word of the A5 coprocessor
NDB_A_KC        .set    NDB + 359       ; Kc, 4 words (dsp_load_ciph_param)
DB_A5FN         .set    12              ; a_a5fn[0] = T3 << 5 | T2, a_a5fn[1] = T1
A5_FLUX         .set    3F93h           ; A5 stream: 8 downlink words, 8 uplink (as the TI ROM;
                                        ; the bridge reads the uplink back at 3F9Bh)
UL_CNT          .set    3D91h
TSP_BUF         .set    2500h           ; 160 bits of the final burst, one per word (tsp_nb)
; TCH/F9.6 data (GSM 05.03 3.3): d_ctrl_tch (word 9 of the W page) bits 0..3 = 3 (TCH_96_MODE).
; The speech buffers 5400h-5FFFh are free on a data channel: they hold the rings.
DB_CTRL_TCH     .set    9
TCH_96_MODE     .set    3
RXD             .set    5400h           ; downlink: ring of 24 bursts of 114 decided bits
TXD             .set    5EB0h           ; uplink: ring of 24 bursts, 114 bits packed in 8 words (bit j
                                        ; of the burst = bit j mod 16 of word j / 16)
TXM             .set    5F70h           ; 16 masks 1 << n, then their 16 complements (tab_masque)
V_DATA          .set    20D8h           ; 1: the TCH of this frame is a TCH/F9.6
V_DDEC          .set    20D9h           ; 1: the block being decoded is a data block
V_K1            .set    20DAh           ; Viterbi: value of a sure bit 1 (1; 2 with erasures)
V_K2            .set    20DBh           ; and twice that
V_QB            .set    20DCh           ; uplink ring: first burst of the current block (0, 4 .. 20)
V_RB            .set    20DDh           ; downlink ring: same
V_DF            .set    20DEh           ; first burst of the block to (de)interleave
V_M19           .set    20DFh           ; k mod 19
V_M6J           .set    20E0h           ; 19 (k mod 6)
V_C114          .set    20E1h           ; k mod 114
V_DD            .set    20E2h           ; k div 114
V_PP            .set    20E3h           ; next punctured index, 11 + 15 j
V_CI            .set    20E4h           ; index in the 488 bits of the encoder
V_DT            .set    20E5h           ; burst of bit k
V_DJ            .set    20E6h           ; position of bit k in its burst
V_DV            .set    20E7h           ; value of bit k

        .sect   ".text"                 ; PROM0, 7000h: DSP_START entry point
debut:
        SSBX    INTM
        ST      #VERSION1, *(NDB_VERSION1)
        ST      #VERSION2, *(NDB_VERSION2)
        ST      #0, *(NDB_ERROR)
        STM     #0FFFFh, IFR            ; nothing pending
        ST      #0, *(V_FB)
        ST      #TX_IB_A, *(V_TX_CUR)
        ST      #TX_IB_B, *(V_TX_PREV)
        ST      #0, *(V_H_CUR)
        ST      #0, *(V_H_PREV)
        CALL    voc_init                ; FR vocoder (vocodeur.s)
        STM     #IMR_TRAME | IMR_DMA | IMR_VSP, IMR ; frame IT, end of DMA2, voice port (vocodeur.s)
        RSBX    INTM
boucle:
        IDLE    1
        B       boucle

; Frame IT: reads the ARM's page and runs the tasks it asks for.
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
        LD      *(NDB_DSP_PAGE), A      ; B_GSM_PAGE (bit 0): page to read, B_GSM_TASK (bit 1)
        AND     #1, A
        ST      #W_PAGE0, *(V_PAGE)
        ST      #R_PAGE0, *(V_RPAGE)
        BC      page0, AEQ              ; (no XC: ST #k, *(adr) is 3 words)
        ST      #W_PAGE1, *(V_PAGE)
        ST      #R_PAGE1, *(V_RPAGE)
page0:
        ; Given back in the R page of the same index, as TI's ROM does:
        ; - d_task_md (word 4): the measurements asked for. TI's L1 asks 8 per frame when it scans
        ;   the band; the emulator fills the powers beyond a_pm[2] only if this word says so.
        ; - d_debug (word 6): the ARM's frame stamp, compared with its own count
        ;   (l1_check_com_mismatch).
        ; 100 powers at zero or 100 stamps that differ, and TI's L1 declares the DSP lost and
        ; resets it (L1 recovery).
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        LD      *(V_RPAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR3
        NOP
        NOP
        MVDD    *AR2, *AR3
        MAR     *+AR2(DB_DEBUG - DB_TASK_MD)
        MAR     *+AR3(DB_DEBUG - DB_TASK_MD)
        MVDD    *AR2, *AR3
        CALL    a5_prog
        ; FB search in progress: stop after FB_TRAMES frames
        LD      *(V_FB), A
        BC      fb_pas_actif, AEQ
        LD      *(V_FB_TR), A
        ADD     #1, A
        STL     A, *(V_FB_TR)
        SUB     #FB_TRAMES, A
        CC      fb_arreter, AGEQ
fb_pas_actif:
        ; FB: d_task_md == 5, (re)arms the search
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #FB_DSP_TASK, A
        CC      fb_armer, AEQ
        ; SB: d_task_md == 6, arms the window
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #SB_DSP_TASK, A
        CC      sb_armer, AEQ
; downlink xCCH block: d_task_d from 17 (NBN) to 27 (ADL), arms the NB window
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
        ; TCH/F: TCHT (13) at each TCH frame, index t = fn % 13; TCHA (14), burst b of the SACCH/T
dl_tch:
        CALL    nb_armer
        CALL    tch_t
        CALL    tch_dmode
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      dl_tcht, AEQ
        CALL    tcha_b
dl_tcht:
        LD      *(V_T), A
        STL     A, *(V_NB_BURST)
pas_nb:
        ; checksum: d_task_md == 33
        LD      *(V_PAGE), A
        ADD     #DB_TASK_MD, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #7FFFh, A
        SUB     #CHECKSUM_DSP_TASK, A
        CC      checksum, AEQ
        ; RACH: d_task_ra (without bit 15 of dsp_task_iq_swap) == 10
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
        ; uplink SDCCH / SACCH: d_task_u == 11 or 12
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
        ; uplink SACCH/T: the a_cu block, burst b = (fn_report - 12) / 26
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

; RACH (GSM 05.03 4.6, 05.02 5.2.7): 8 info bits -> 6 parity bits g(D) = D^6+D^5+D^3+D^2+D+1
; (inverted remainder) XOR BSIC -> 4 tail bits -> rate 1/2 convolutional (G0 = 1+D^3+D^4,
; G1 = 1+D+D^3+D^4) -> 36 bits.
rach:
        LD      *(D_RACH), A
        AND     #0FFFFh, A
        SFTL    A, -8
        STL     A, *(V_RA)
        LD      *(D_RACH), A
        AND     #00FCh, A
        SFTL    A, -2
        STL     A, *(V_BSIC)
        ; extended tail and sync, from the table in program memory
        STM     #BITS, AR2
        RPT     #48
        MVPD    tab_rach, *AR2+
        ; parity: 8 bits of ra, LSB first
        ST      #0, *(V_REG)
        LD      *(V_RA), A
        STL     A, *(V_MOT)
        STM     #7, AR3
parite:
        LD      *(V_REG), A
        SFTL    A, -5
        XOR     *(V_MOT), A
        AND     #1, A
        LD      A, B                    ; B = feedback bit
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
        ; convolutional encoder: u = ra (LSB first), P = ~remainder ^ bsic (MSB first), 0000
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
        SFTL    A, 10                   ; bit 5 of P into bit 15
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
        ; 3 tail bits
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ; 36 coded bits in UL_CODE, MSB first
        STM     #BITS + 49, AR2
        STM     #UL_CODE, AR4
        LD      #36, A
        CALL    paquets16
        ; TSP script: 8 ones, the 88 bits, ones up to 160
        ST      #1C0Ah, *(TSP_SCRIPT)
        ST      #0, *(TSP_SCRIPT + 1)
        CALL    tsp_rach
        RET

; Uplink SDCCH / SACCH (GSM 05.03 4.1): at burst 0, the 23-byte block of a_cu is encoded
; (Fire 40 bits g(D) = D^40+D^26+D^23+D^17+D^3+1 inverted remainder, 4 tail bits, rate 1/2);
; at each burst b, interleaving c(k) -> burst k mod 4, position 2((49k) mod 57) + ((k mod 8) div 4),
; stealing flags set to 1.
dcch_ul:
        ST      #NDB_A_CU + 3, *(V_SRC)
        ST      #V_C, *(V_CDST)
        ST      #1, *(V_HL)
        ST      #1, *(V_HU)
        LD      *(V_BURST), A
        CC      dcch_coder, AEQ
        ; interleaving of burst b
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
        STLM    A, AR2                  ; c(b), then step of 4
        STM     #113, AR3
        ST      #0, *(V_N)              ; parity of i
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
        ; 114 bits, MSB first, then hl = hu = 1 in the low bits of word 7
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

; tsp_nb: final normal burst in the TSP script (as tsp_rach for access).
; one per word: 8 ones, 3 tail, e(0..56), hl (V_HL), TSC (26, d_ctrl_system bits 0..2), hu (V_HU),
; e(57..113), 3 tail, 4 ones.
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
        STL     A, *AR4+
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
        STL     A, *AR4+
        STM     #V_E + 57, AR2
        STM     #56, AR3
tn_e2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    tn_e2, *AR3-
        STM     #6, AR3
tn_g2:
        ST      #0, *AR4+               ; 3 tail, then 4 ones below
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

; TCH/F (GSM 05.02 7 table 1, 05.03 4.2 and 4.3; firmware prim_tch.c).
; at each TCH frame (fn % 13 = 0..11) and TCHA (14) at SACCH frames; d_fn carries fn % 104 (bits
; 8..15) and fn_report = (fn - 13 tn) mod 104 (bits 0..7).
; a new block every 4 bursts (t mod 4 = 0), the previous one finished at burst t mod 4 = 3.
; tch_t: V_T = t = (fn % 104) % 13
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

; tcha_b: V_T = burst of the SACCH/T = (fn_report - 12) / 26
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

; nb_bases: V_TBASE[B], B = 0..7, address of burst B of the block to deinterleave.
; NB_BITS + 114 (B mod 4).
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
        ; stealing flag of the block: hu of bursts B = 0..3 (AR3 = 7 - B >= 4), hl of bursts 4..7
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

; tch_ul: uplink TCH/F, signalling.
; previous one; if a_fu carries B_BLUD, it is encoded (FIRE, convolutional: dcch_coder) and interleaved over
; 8 bursts, c(k) -> iB[(k mod 8) 114 + 2 ((49 k) mod 57) + ((k mod 8) div 4)], stealing flag 1, and
; B_BLUD is cleared; otherwise speech (parole_ul), stealing flag 0.
; b = t mod 4: even positions from the current block (its burst b), odd from the previous one (its burst b + 4);
; hl = stealing flag of the previous block, hu = that of the current one (05.03 4.2.5, gsm0503_tch_burst_map).
tch_ul:
        CALL    tch_t
        CALL    tch_dmode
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
        LD      *(V_DATA), A            ; TCH/F9.6: the data block first (TCH_C is its scratch), a FACCH
        CC      data_ul, ANEQ           ; then steals its bits as it does those of speech
        LD      *(NDB_A_FU), A
        AND     #8000h, A
        BC      tu_parole, AEQ
        ST      #NDB_A_FU + 3, *(V_SRC)
        ST      #TCH_C, *(V_CDST)
        CALL    dcch_coder
        ST      #0, *(NDB_A_FU)         ; block taken
        ST      #1, *(V_H_CUR)
        B       tu_ilv
tu_parole:
        LD      *(V_DATA), A
        BC      tu_burst, ANEQ          ; data channel: no speech block
        LD      *(NDB_A_DU1), A
        AND     #8000h, A
        BC      tu_vide, AEQ
        STM     #NDB_A_DU1 + 3, AR2
        CALL    parole_ul
        ST      #0, *(NDB_A_DU1)        ; frame taken
tu_ilv:
        ST      #0, *(V_NS)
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
        ; (vocodeur.s, l1phy mode), unless the ARM muted the encoder (B_MUTE_VOCODEC_UL, gapk
        ; a codeword the BTS decodes (an empty block gave null, identical bursts, lost)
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
        LD      *(V_DATA), A
        BC      tu_b_data, ANEQ
        LD      *(V_T), A
        AND     #3, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     *(V_TX_CUR), A
        STLM    A, AR2                  ; current, burst b, position 0
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     #456 + 1, A
        ADD     *(V_TX_PREV), A
        STLM    A, AR3                  ; previous, burst b + 4, position 1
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
tu_chiffre:
        CALL    a5_ul
        STM     #V_E, AR2
        STM     #UL_CODE, AR4
        LD      #114, A
        CALL    paquets16
        LD      *(V_H_PREV), A
        SFTL    A, 1
        OR      *(V_H_CUR), A
        OR      *(UL_CODE + 7), A
        STL     A, *(UL_CODE + 7)       ; hl (bit 1), hu (bit 0), as dcch_ul
        LD      *(V_H_PREV), A
        STL     A, *(V_HL)
        LD      *(V_H_CUR), A
        STL     A, *(V_HU)
        CALL    tsp_nb
        RET

; TCH/F9.6 uplink burst: the 114 bits of the data ring; a FACCH/F takes the even positions (its
; block is the current one) or the odd ones (the previous one), as it does over speech.
tu_b_data:
        CALL    data_burst
        LD      *(V_H_CUR), A
        BC      tbd_prev, AEQ
        LD      *(V_T), A
        AND     #3, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     *(V_TX_CUR), A
        STLM    A, AR2
        STM     #V_E, AR4
        STM     #56, AR0
        NOP
        NOP
tbd_c:
        LD      *AR2, A
        STL     A, *AR4
        MAR     *+AR2(2)
        MAR     *+AR4(2)
        BANZ    tbd_c, *AR0-
tbd_prev:
        LD      *(V_H_PREV), A
        BC      tu_chiffre, AEQ
        LD      *(V_T), A
        AND     #3, A
        STL     A, *(V_TMP)
        LD      *(V_TMP), T
        MPY     #114, A
        ADD     #456 + 1, A
        ADD     *(V_TX_PREV), A
        STLM    A, AR3
        STM     #V_E + 1, AR4
        STM     #56, AR0
        NOP
        NOP
tbd_p:
        LD      *AR3, A
        STL     A, *AR4
        MAR     *+AR3(2)
        MAR     *+AR4(2)
        BANZ    tbd_p, *AR0-
        B       tu_chiffre

; tch_dmode: V_DATA = 1 if d_ctrl_tch asks for TCH/F9.6
tch_dmode:
        LD      *(V_PAGE), A
        ADD     #DB_CTRL_TCH, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        AND     #0Fh, A
        SUB     #TCH_96_MODE, A
        ST      #0, *(V_DATA)
        RC      ANEQ
        ST      #1, *(V_DATA)
        RET

; TCH/F9.6 (GSM 05.03 3.3). A block is 240 bits, four 60-bit frames of the rate adaptation (the
; mobile's "ti" format: bit i in bit i mod 16 of word 3 + i / 16 of a_du_1 / a_dd_0), 4 tail bits,
; the rate 1/2 code of the xCCH, 488 bits of which the 32 of index 11 + 15 j are not sent, and the
; 456 others go diagonally over 22 bursts: bit k to burst B0 + (k mod 19) + (k div 114), position
; (k mod 19) + 19 (k mod 6). A new block every 4 bursts.
; data_ul: a new block (t mod 4 = 0). a_du_1 if it has B_BLUD, else 240 ones (the idle of V.110).
data_ul:
        STM     #TXM, AR2
        RPT     #31
        MVPD    tab_masque, *AR2+
        LD      *(V_QB), A
        ADD     #4, A
        SUB     #24, A
        BC      du_qb, AGEQ
        ADD     #24, A
du_qb:
        STL     A, *(V_QB)
        STL     A, *(V_DF)
        STM     #V_U, AR4
        LD      *(NDB_A_DU1), A
        AND     #8000h, A
        BC      du_uns, AEQ
        STM     #NDB_A_DU1 + 3, AR2
        STM     #14, AR3
du_mot:
        LD      *AR2+, A
        AND     #0FFFFh, A
        STL     A, *(V_MOT)
        STM     #15, AR0
du_bit:
        LD      *(V_MOT), A
        AND     #1, A
        STL     A, *AR4+
        LD      *(V_MOT), A
        AND     #0FFFFh, A
        SFTL    A, -1
        STL     A, *(V_MOT)
        BANZ    du_bit, *AR0-
        BANZ    du_mot, *AR3-
        ST      #0, *(NDB_A_DU1)        ; block taken
        B       du_queue
du_uns:
        STM     #239, AR0
du_un:
        ST      #1, *AR4+
        BANZ    du_un, *AR0-
du_queue:
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *(V_H)
        STM     #V_U, AR2
        STM     #TCH_C, AR4
        STM     #243, AR3
du_conv:
        LD      *AR2+, A
        CALL    conv
        BANZ    du_conv, *AR3-
        STM     #TCH_C, AR3
        CALL    di_init
        STM     #487, AR0
du_ent:
        LD      *(V_CI), A
        SUB     *(V_PP), A
        BC      du_garde, ANEQ
        LD      *(V_PP), A              ; punctured: not sent
        ADD     #15, A
        STL     A, *(V_PP)
        MAR     *AR3+
        B       du_suiv
du_garde:
        LD      *AR3+, A
        STL     A, *(V_DV)
        CALL    di_pos
        LD      *(V_DT), A
        SFTL    A, 3
        ADD     #TXD, A
        LD      *(V_DJ), B
        SFTL    B, -4
        ADD     B, A
        STLM    A, AR2
        LD      *(V_DJ), A
        AND     #15, A
        ADD     #TXM, A
        LD      *(V_DV), B
        BC      du_m, BNEQ
        ADD     #16, A                  ; bit 0: the complement mask
du_m:
        STLM    A, AR4
        NOP
        NOP
        LD      *AR2, A
        LD      *(V_DV), B
        BC      du_et, BEQ
        OR      *AR4, A
        B       du_st
du_et:
        AND     *AR4, A
du_st:
        STL     A, *AR2
du_suiv:
        LD      *(V_CI), A
        ADD     #1, A
        STL     A, *(V_CI)
        BANZ    du_ent, *AR0-
        RET

; di_init: k = 0
di_init:
        ST      #0, *(V_M19)
        ST      #0, *(V_M6J)
        ST      #0, *(V_C114)
        ST      #0, *(V_DD)
        ST      #11, *(V_PP)
        ST      #0, *(V_CI)
        RET

; di_pos: V_DT = burst of bit k in the ring of 24 (first burst of the block: V_DF), V_DJ = its
; position; then k = k + 1.
di_pos:
        LD      *(V_DF), A
        ADD     *(V_M19), A
        ADD     *(V_DD), A
        SUB     #24, A
        BC      dp_ok, AGEQ
        ADD     #24, A
dp_ok:
        STL     A, *(V_DT)
        LD      *(V_M19), A
        ADD     *(V_M6J), A
        STL     A, *(V_DJ)
        LD      *(V_M19), A
        ADD     #1, A
        SUB     #19, A
        BC      dp_19, AGEQ
        ADD     #19, A
dp_19:
        STL     A, *(V_M19)
        LD      *(V_M6J), A
        ADD     #19, A
        SUB     #114, A
        BC      dp_6, AGEQ
        ADD     #114, A
dp_6:
        STL     A, *(V_M6J)
        LD      *(V_C114), A
        ADD     #1, A
        STL     A, *(V_C114)
        SUB     #114, A
        RC      ANEQ
        ST      #0, *(V_C114)
        LD      *(V_DD), A
        ADD     #1, A
        STL     A, *(V_DD)
        RET

; data_burst: V_E(0..113) = burst V_QB + (t mod 4) of the uplink ring
data_burst:
        LD      *(V_T), A
        AND     #3, A
        ADD     *(V_QB), A
        SFTL    A, 3
        ADD     #TXD, A
        STLM    A, AR2
        STM     #V_E, AR4
        STM     #7, AR3
        NOP
        NOP
db_mot:
        LD      *AR2+, A
        AND     #0FFFFh, A
        STL     A, *(V_MOT)
        STM     #15, AR0
db_bit:
        LD      *(V_MOT), A
        AND     #1, A
        STL     A, *AR4+
        LD      *(V_MOT), A
        AND     #0FFFFh, A
        SFTL    A, -1
        STL     A, *(V_MOT)
        BANZ    db_bit, *AR0-
        BANZ    db_mot, *AR3-
        RET

; rx_copie: the burst just received (V_NB_DST, deciphered) to the downlink ring
rx_copie:
        LD      *(V_NB_BURST), A
        AND     #3, A
        STL     A, *(V_DT)
        BC      rc_idx, ANEQ
        LD      *(V_RB), A
        ADD     #4, A
        SUB     #24, A
        BC      rc_rb, AGEQ
        ADD     #24, A
rc_rb:
        STL     A, *(V_RB)
rc_idx:
        LD      *(V_RB), A
        ADD     *(V_DT), A
        STL     A, *(V_DT)
        LD      *(V_DT), T
        MPY     #114, A
        ADD     #RXD, A
        STLM    A, AR3
        LD      *(V_NB_DST), A
        STLM    A, AR2
        STM     #113, AR0
        NOP
        NOP
rc_b:
        LD      *AR2+, A
        SFTL    A, 1                    ; 0 or 2: 1 is "not received" (data_des)
        STL     A, *AR3+
        BANZ    rc_b, *AR0-
        ; the bits a FACCH/F has stolen are not data: hu = 1, the even positions of the burst (first
        ; half of the FACCH block); hl = 1, the odd ones. Marked burst by burst, the data blocks
        ; that end before the FACCH does need them too.
        MAR     *+AR3(-114)
        LD      *(V_HUB), A
        BC      rc_hl, AEQ
        LDM     AR3, A
        STLM    A, AR2
        CALL    rc_vol
rc_hl:
        LD      *(V_HLB), A
        RC      AEQ
        LDM     AR3, A
        ADD     #1, A
        STLM    A, AR2
rc_vol:
        STM     #56, AR0
        NOP
        NOP
rc_v:
        ST      #1, *AR2
        MAR     *+AR2(2)
        BANZ    rc_v, *AR0-
        RET

; nb_fin_fac: end of the FACCH/F reading of a TCH/F block. On a TCH/F9.6 the data block that ends
; in the same burst is still to be decoded.
nb_fin_fac:
        LD      *(V_DATA), A
        BC      dma_fin, AEQ
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      dma_fin, ANEQ
        B       data_des

; data_des: at t mod 4 = 3, the block that ended 2 bursts ago (its first burst is 23 bursts back:
; V_RB + 4 in the ring) to NB_C(0..487): 0 or 2 for a received bit (the ring holds them so), 1 for
; the 32 that were not sent (the Viterbi then counts 4 for a pair, V_K1 = 2, V_K2 = 4).
data_des:
        LD      *(V_RB), A
        ADD     #4, A
        SUB     #24, A
        BC      dd_df, AGEQ
        ADD     #24, A
dd_df:
        STL     A, *(V_DF)
        CALL    di_init
        STM     #NB_C, AR3
        STM     #487, AR4
dd_ent:
        LD      *(V_CI), A
        SUB     *(V_PP), A
        BC      dd_garde, ANEQ
        LD      *(V_PP), A
        ADD     #15, A
        STL     A, *(V_PP)
        ST      #1, *AR3+
        B       dd_suiv
dd_garde:
        CALL    di_pos
        LD      *(V_DT), T
        MPY     #114, A
        ADD     #RXD, A
        ADD     *(V_DJ), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        STL     A, *AR3+
dd_suiv:
        LD      *(V_CI), A
        ADD     #1, A
        STL     A, *(V_CI)
        BANZ    dd_ent, *AR4-
        ST      #121, *(V_VN)
        ST      #244, *(V_VSTEP)
        ST      #1, *(V_DDEC)
        ST      #2, *(V_K1)
        ST      #4, *(V_K2)
        B       nb_vit2

; data_dl: u(0..239) in SB_SEG (Viterbi) to a_dd_0: B_BLUD, the corrected coded bits, 15 words.
data_dl:
        STM     #NDB_A_DD0, AR4
        ST      #8000h, *AR4+
        ST      #0, *AR4+
        LD      *(SB_PM), A
        SUB     #32, A                  ; the 32 erasures count 1 each
        SFTL    A, -1
        STL     A, *AR4+
        STM     #SB_SEG + 15, AR2       ; u(16 w + b) in bit b of word w
        STM     #14, AR3
dl_w:
        LD      #0, B
        STM     #15, AR0
dl_wb:
        SFTL    B, 1
        OR      *AR2-, B
        BANZ    dl_wb, *AR0-
        STL     B, *AR4+
        MAR     *+AR2(32)
        BANZ    dl_w, *AR3-
        B       dma_fin

; TCH/FS speech (GSM 05.03 3.1).
; byte in the high half of the word) carries d(0..181), 4 zero bits, d(182..259): the importance order
; of 05.03 (the bridge and gapk convert to the canonical format).
; g(D) = D^3 + D + 1, inverted remainder.
; parity, u(185..188) = 0; rate 1/2 convolutional -> c(0..377); c(378..455) = d(182..259).
parole_ul:
        ; 272 bits (17 words, TI order) at AR2: a_du_1 + 3, or the silence frame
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
        STM     #TCH_D_UL + 186, AR2
        STM     #TCH_D_UL + 182, AR4
        STM     #77, AR0
pu_cl2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pu_cl2, *AR0-
        ; CRC3: d(0..49), 3 zeros, division, parity = inverted remainder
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
        ; convolutional: 189 inputs -> c(0..377) in TCH_C
        ST      #0, *(V_H)
        STM     #TCH_U_UL, AR2
        STM     #TCH_C, AR4
        STM     #188, AR3
pu_conv:
        LD      *AR2+, A
        CALL    conv
        BANZ    pu_conv, *AR3-
        ; class 2
        STM     #TCH_D_UL + 182, AR2
        STM     #77, AR0
pu_c2:
        LD      *AR2+, A
        STL     A, *AR4+
        BANZ    pu_c2, *AR0-
        ST      #0, *(V_H_CUR)          ; speech: stealing flag 0
        RET

; crc3: AR2 -> 53 bits; division by D^3 + D + 1 of the first 50 (the remainder stays in 50..52)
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

; parole_dl: u(0..188) in SB_SEG (Viterbi), d(182..259) already in TCH_D_DL.
; CRC3, then a_dd_0: header (B_BLUD, B_FIRE1 if the CRC is wrong), 33 bytes, TI order.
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
        ; TI stream: d(0..181), 4 zeros, d(182..259), 8 zeros = 272 bits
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
        CALL    voc_dl                  ; and the loudspeaker (vocodeur.s)
        B       dma_fin

; A5 (GSM 03.20, 05.03 5) through the Calypso coprocessor, ports 2800h..2818h (qosmo
; calypso_a5.c): at each frame IT, if d_a5mode (1: A5/1, 2: A5/2) is not zero, Kc and
; COUNT (a_a5fn of the W page: the frame of the task) are given to the coprocessor, which returns
; 114 downlink bits and 114 uplink bits (bit 15 of the first word first): copied to A5_FLUX.
; The IT bit 11 it raises is not served (IMR): it is cleared.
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

; a5_ul: V_E(0..113) XOR the uplink stream; a5_dl: the 114 bits of the received burst (V_NB_DST) XOR
; the downlink stream.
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

; mod57: A = A mod 57 for 0 <= A < 57 x 64
mod57:
        SUB     #57, A
        BC      mod57, AGEQ
        ADD     #57, A
        RET

dcch_coder:
        ; u(0..183): byte k/8 of the block (V_SRC: a_cu or a_fu), bit k mod 8 (LSB first)
        LD      *(V_SRC), A
        STLM    A, AR2
        NOP
        NOP
        STM     #V_U, AR4
        STM     #11, AR3                ; 12 words, 24 bytes of which 23 are used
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
        ; (the 8 extra bits of the 24th byte, u(184..191), are overwritten below)
        ; division by g(D) over u(0..223), u(184..223) = 0 at the start
        STM     #V_U + 184, AR4
        RPTZ    A, #39
        STL     A, *AR4+
        STM     #V_U, AR2
        STM     #183, AR3
dc_div:
        LD      *AR2, A
        BC      dc_div_suite, AEQ
        ; XOR of g at positions i+14, i+17, i+23, i+37, i+40 (the D^40 term falls on u(i))
        XORM    #1, *AR2(14)
        XORM    #1, *AR2(17)
        XORM    #1, *AR2(23)
        XORM    #1, *AR2(37)
        XORM    #1, *AR2(40)
dc_div_suite:
        MAR     *AR2+
        BANZ    dc_div, *AR3-
        STM     #V_U + 184, AR2
        STM     #39, AR3
dc_inv:
        XORM    #1, *AR2+
        BANZ    dc_inv, *AR3-
        ; the parity is kept (already in place) and the data copied again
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
        LD      *AR4, B                 ; do not overwrite the parity beyond 183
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
        ; 4 tail bits
        STM     #V_U + 224, AR4
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ST      #0, *AR4+
        ; convolutional: 228 inputs -> 456 in V_C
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

; Checksum (calypso/dsp.c dsp_checksum_task): in the R page, d_task_md = 33, a_pm[0] = code
; version (F001h), a_pm[1] = 16-bit sum of the program words from 7000h to fin_code.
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

; FB: FCCH search (GSM 05.02 5.2.4: 148 zero bits, a sine wave at +1625/24 kHz, i.e.
; +pi/2 of phase per symbol).
; each, c = z[n] conj(z[n-1]).
; data, the sign changes with the bits.
; Frequency offset: arg(c) - pi/2 ~ -Re(c)/Im(c), averaged over the run; ANGLE in fx1.15
; (ANGLE_TO_FREQ of the firmware: angle x 86208 / 65536 Hz, i.e.
; TOA: 23 + index of the start of the run since arming (the first sample delivered is the
; start of the frame after the command).
fb_armer:
        ST      #1, *(V_FB)
        ST      #0, *(V_FB_TR)
        ST      #0, *(V_IDX)
        ST      #0, *(V_RUN)
        ST      #0, *(V_PI)
        ST      #0, *(V_PQ)
        ST      #0, *(V_PAGE_DMA)
        ST      #0, *(NDB_FB_DET)
        ; DMA2 (CAL207 11) and RIF (12), as the TI ROM
        ST      #4, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #7002h, *(V_TMP)
        PORTW   *(V_TMP), 0FC20h        ; RAD: RIF RX
        ST      #2, *(V_TMP)
        PORTW   *(V_TMP), 0FC22h        ; RDPTH
        ST      #099Ch, *(V_TMP)
        PORTW   *(V_TMP), 0FC24h        ; AAD
        ST      #00C0h, *(V_TMP)        ; ALGTH: 192 bytes = 96 words = one page of 48 samples;
                                        ; two pages (DMA_BUF, DMA_BUF + 96), alternating
        PORTW   *(V_TMP), 0FC26h
        ST      #04A9h, *(V_TMP)        ; ENABLE, MAS, IRQ_MODE, DIRECTION (continuous stream)
        PORTW   *(V_TMP), 0FC28h
        ST      #0, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #3CA0h, *(V_TMP)        ; SPCR: RRST at 0, the RIF empties
        PORTW   *(V_TMP), 0003h
        ST      #5D22h, *(V_TMP)        ; SPCR: receive, DMA unmasked
        PORTW   *(V_TMP), 0003h
        RET

fb_arreter:
        ST      #0, *(V_FB)
        ST      #04A8h, *(V_TMP)        ; DMA2 without ENABLE
        PORTW   *(V_TMP), 0FC28h
        RET

; end-of-DMA2 IT: 96 samples in DMA_BUF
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
        PORTR   0FC28h, *(V_TMP)        ; reading DMA2_CTRL acknowledges IRQ_STATE
        LD      *(V_FB), A
        BC      dma_fin, AEQ
        SUB     #2, A
        BC      fen_unique, AGEQ
        B       fb_page
        ; SB OR NB WINDOW (ONE_SHOT): nothing to read until the transfer is finished.
        ; resets ENABLE to 0 at the end of a ONE_SHOT transfer; an IT that still finds it at 1
        ; is not the window's.
        ; for the real burst arriving next: 60 wrong bits per block, no SI read.
fen_unique:
        LD      *(V_TMP), B
        AND     #1, B
        BC      dma_fin, BNEQ
        BC      sb_traiter, AEQ         ; V_FB = 2: SB window
        SUB     #1, A
        BC      nb_traiter, AEQ         ; V_FB = 3: NB window
        ; one IT per page of 48 samples, the two pages alternating.
        ; the CURRENT_PAGE read in DMA2_CTRL does not follow the pages delivered (read as 0), so
        ; the ROM keeps track of the page itself.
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
        BC      fb_suivant, ALEQ        ; start transient: not in the sum
        DADD    *(V_SIM), B
        DST     B, *(V_SIM)
        DLD     *(V_RE), A
        DADD    *(V_SRE), A
        DST     A, *(V_SRE)
        LD      *(V_RUN), A
        SUB     #FB_SUITE, A
        BC      fb_trouve, AGEQ
        B       fb_suivant
; FCCH found: results in a_sync_demod, d_fb_det = 1, DMA stopped
fb_trouve:
        ; angle = (-Sre << 15) / Sim, after bringing Sim below 8000h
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
        ADD     #4, A                           ; 23 - 19: the TI ROM returns the FCCH 18 symbols before
                                                ; the nominal position (8755 = 7 x 1250 + 5 on the
                                                ; a truncated division (prim_fbsb.c); the run
        STL     A, *(NDB_SYNC_DEMOD)            ; TOA
        LD      *(V_SIM + 0), A                 ; high word of the sum of Im(c)
        STL     A, *(NDB_SYNC_DEMOD + 1)        ; PM (not calibrated)
        ST      #4000h, *(NDB_SYNC_DEMOD + 3)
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

; SB: SCH reading (GSM 05.02 5.2.5, 05.03 4.7).
; modulation a = 1 - 2 bit, seen through a channel h.
; C[m] = (1/48) sum r[m + n] a[n], n = 8..55, for m = 41..88.
; channel at delay m - T0 (T0: index of the first training symbol).
; start: one starts 2 symbols before the data, the other 4 symbols before the end of the
; training sequence.
; g(D) = D^10+D^8+D^6+D^5+D^4+D^2+1, inverted remainder.
; + 2, i.e.
; and a smaller TOA makes it add a frame to its clock, prim_fbsb.c).
sb_armer:
        ST      #02FCh, *(V_XR)         ; ALGTH: 764 bytes = 191 complex samples
        ST      #2, *(V_FB)
        ST      #0, *(V_FB_TR)
        LD      *(V_RPAGE), A
        STL     A, *(V_SB_RPAGE)
        ADD     #15, A                  ; a_sch[0]: CRC wrong as long as nothing is decoded
        STLM    A, AR2
        NOP
        NOP
        ST      #0100h, *AR2
fen_ports:
        ST      #4, *(V_TMP)
        PORTW   *(V_TMP), 0F900h
        ST      #7002h, *(V_TMP)
        PORTW   *(V_TMP), 0FC20h        ; RAD: RIF RX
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
        ST      #3920h, *(V_TMP)        ; SPCR: RRST at 0
        PORTW   *(V_TMP), 0003h
        ST      #5922h, *(V_TMP)        ; SPCR: receive, DMA unmasked (7922h would mask it)
        PORTW   *(V_TMP), 0003h
        RET

sb_traiter:
        ST      #0, *(V_FB)
        ; page 0 (AAD); read as 0, in page 1 (AAD + ALGTH).
        STM     #DMA_BUF, AR2
        LD      *(V_TMP), A
        AND     #10h, A
        BC      sb_page_ok, ANEQ
        STM     #DMA_BUF + 2 * SB_N, AR2
sb_page_ok:
        STM     #SB_R, AR3
        STM     #SB_N - 1, AR4
        CALL    derot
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
        ST      #43, *(V_CNT)
        CALL    canal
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
        ; second half-burst: start at sample m0 + 101, 45 steps, bits 4..42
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
        STM     #SB_CT, AR2
        RPT     #63
        MVPD    tab_conv, *AR2+
        ST      #SB_CODE, *(V_PTR)
        ST      #39, *(V_NSTEP)
        ST      #1, *(V_MODE)
        ST      #16, *(V_NST)
        CALL    sb_viterbi
        ; CRC: division of u[0..24] followed by 10 zeros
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
        ; received parity: u[25..34], MSB first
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
        ST      #8000h, *(V_CRC)
        BC      sb_crc_ok, AEQ
        ST      #8100h, *(V_CRC)        ; B_BLUD + B_SCH_CRC: demodulated, CRC wrong (TI ROM: 8100h)
sb_crc_ok:
        LD      *(V_SB_RPAGE), A
        ADD     #8, A
        STLM    A, AR4
        NOP
        NOP
        LD      *(V_M0), A
        ADD     #2, A                   ; TI ROM convention: start of the burst + 2 (23 when aligned)
        STL     A, *AR4+                ; a_serv_demod: TOA
        LD      *(V_BEST), A
        STL     A, *AR4+                ; PM (not calibrated)
        ST      #0, *AR4+
        ST      #4000h, *AR4+
        MAR     *+AR4(3)                ; a_pm[3]
        LD      *(V_CRC), A
        STL     A, *AR4+                ; a_sch[0]
        ST      #0, *AR4+
        ST      #0, *AR4+
        STM     #SB_SEG + 15, AR2       ; a_sch[3]: u[0..15], u[0] in bit 0
        LD      #0, B
        STM     #15, AR0
sb_m3:
        SFTL    B, 1
        OR      *AR2-, B
        BANZ    sb_m3, *AR0-
        STL     B, *AR4+
        STM     #SB_SEG + 24, AR2       ; a_sch[4]: u[16..24]
        LD      #0, B
        STM     #8, AR0
sb_m4:
        SFTL    B, 1
        OR      *AR2-, B
        BANZ    sb_m4, *AR0-
        STL     B, *AR4+
        B       dma_fin

; NB: xCCH block reading (GSM 05.02 5.2.3, 05.03 4.1).
; burst, four bursts per block (d_burst_d 0..3).
; d_ctrl_system): C[k] = (1/16) sum r[61 + k + n] a[n], n = 5..20, k = 0..10.
; is seen at sample s + m0.
; 84..147; 2 x 57 DECIDED bits (no soft value) stored per burst.
; Viterbi of the convolutional code (456 -> 228, start and end in state 0) unrolled into 8 butterflies,
; FIRE check g(D) = D^40+D^26+D^23+D^17+D^3+1 (inverted remainder), then a_cd: [0] B_BLUD and
; FIRE1 on error, [2] number of corrected coded bits, [3..14] the 23 bytes.
; window + 3, i.e.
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
        ST      #025Ch, *(V_XR)         ; ALGTH: 604 bytes = 151 complex samples
        B       fen_ports

nb_traiter:
        ST      #0, *(V_FB)
        STM     #SB_R + 2 * NB_N, AR3   ; beyond the window: zero (end of the second half-burst)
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
        LD      *(V_NB_TSC), A
        SFTL    A, 4
        ADD     #tab_tsc, A
        AND     #0FFFFh, A              ; SXM: a table above 7FFFh would be sign-extended as negative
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
        ST      #7, *(V_CNT)
        CALL    canal
        LD      *(V_NB_BURST), T
        MPY     #114, A
        ADD     #NB_BITS, A
        LD      *(V_NB_TACHE), B
        SUB     #TCHT_DSP_TASK, B
        BC      nb_dst_ok, BNEQ
        ADD     #TCH_RX - NB_BITS, A    ; TCH/F: burst t in the ring of 12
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
        ; second half-burst: sample m0 + 84, 64 steps, symbols 84..147; e[57..113] = s[88..144]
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
        LD      *(V_DATA), A
        CC      rx_copie, ANEQ          ; TCH/F9.6: 22 bursts per block, its own ring
nb_pas_vol:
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
        ADD     #3, A                   ; TI ROM convention: start of the burst + 2
        STL     A, *AR4+                ; a_serv_demod: TOA
        LD      *(V_BEST), A
        STL     A, *AR4+                ; PM (not calibrated)
        ST      #0, *AR4+
        ST      #4000h, *AR4+
        LD      *(V_NB_BURST), A
        AND     #3, A                   ; xCCH, SACCH/T: burst 3; TCH/F: t mod 4 = 3
        SUB     #3, A
        BC      dma_fin, ANEQ
        CALL    nb_bases
        ; = k mod 4 (xCCH, 4 bursts) or k mod 8 (FACCH/F, 8 diagonal bursts), via V_TBASE
        ST      #0, *(V_NS)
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
        ; TCH/F: FACCH if at least 4 of the 8 stealing flags are 1, otherwise FR speech (05.03 3.1):
        ; class 2 c(378..455) -> d(182..259), then a Viterbi of 189 steps (+ 1 null step: c(378..379)
        ; = 0, state 0 stays there) instead of 228.
        ST      #113, *(V_VN)
        ST      #228, *(V_VSTEP)
        ST      #0, *(V_PAROLE)
        ST      #0, *(V_DDEC)
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      nb_vit, ANEQ
        LD      *(V_VOL), A
        SUB     #4, A
        BC      nb_vit, AGEQ
        LD      *(V_DATA), A
        BC      data_des, ANEQ          ; TCH/F9.6 and no FACCH: the data block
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
        ; Code Viterbi: 16-bit metrics, state 0 at 0, the others at 1000.
        ; 2i and 2i+1 (predecessors i and i+8), with d = distance of the received pair to the output
        ; c(2i) of the encoder: m(2i) = min(m(i) + d, m(i+8) + 2 - d), m(2i+1) = min(m(i) + 2 - d,
        ; m(i+8) + d).
        ST      #1, *(V_K1)
        ST      #2, *(V_K2)
nb_vit2:
        STM     #SB_PM, AR2
        ST      #0, *AR2+
        STM     #14, AR0
nb_vi:
        ST      #1000, *AR2+
        BANZ    nb_vi, *AR0-
        STM     #NB_C, AR3
        STM     #SB_HIST, AR5
        LD      *(V_VN), A
        STLM    A, AR4                  ; 114 (or 95) times two steps
nb_vpas:
        LD      *AR3+, A
        STL     A, *(V_XR)
        LD      *AR3+, B
        ADD     B, A
        STL     A, *(NB_D)
        NEG     A
        ADD     *(V_K2), A
        STL     A, *(NB_D + 3)
        LD      *(V_K1), A
        SUB     B, A
        ADD     *(V_XR), A
        STL     A, *(NB_D + 1)
        NEG     A
        ADD     *(V_K2), A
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
        ADD     *(V_K2), A
        STL     A, *(NB_D + 3)
        LD      *(V_K1), A
        SUB     B, A
        ADD     *(V_XR), A
        STL     A, *(NB_D + 1)
        NEG     A
        ADD     *(V_K2), A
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
        LD      *(V_DDEC), A
        BC      data_dl, ANEQ
        LD      *(V_PAROLE), A
        BC      parole_dl, ANEQ
        LD      *(V_NB_TACHE), A        ; TCH/F stolen by the FACCH: bad frame to the loudspeaker
        SUB     #TCHT_DSP_TASK, A
        BC      nb_pas_fac, ANEQ
        CALL    voc_fac
nb_pas_fac:
        ; FIRE: division of u(0..223) by g; the remainder, added to the received parity, gives 40 ones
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
        ST      #8040h, *(V_CRC)        ; B_FIRE1: error
        LD      *(V_NB_TACHE), A
        SUB     #TCHT_DSP_TASK, A
        BC      nb_fin_fac, AEQ         ; TCH/F: not a FACCH (speech, or nothing): a_fd untouched
nb_fire_ok:
        STM     #SB_SEG + 184, AR2      ; the 24th byte does not exist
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
        STL     A, *AR4+                ; corrected coded bits
        STM     #SB_SEG + 15, AR2       ; u(16 w + b) in bit b of word w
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
        B       nb_fin_fac

; derot: AR2 window (I, Q), AR3 output, AR4 number of samples - 1.
derot:
        LD      #SB_DP, DP
        ST      #0, @V_NS
sb_rot:
        LD      *AR2+, A
        SFTA    A, -6
        STL     A, @V_SBI
        LD      *AR2+, A
        SFTA    A, -6
        STL     A, @V_SBQ
        LD      @V_NS, A
        AND     #3, A
        BC      sb_r0, AEQ
        SUB     #1, A
        BC      sb_r1, AEQ
        SUB     #1, A
        BC      sb_r2, AEQ
        LD      @V_SBQ, A               ; n = 3 mod 4: (-Q, I)
        NEG     A
        STL     A, *AR3+
        LD      @V_SBI, A
        STL     A, *AR3+
        B       sb_rn
sb_r0:
        LD      @V_SBI, A
        STL     A, *AR3+
        LD      @V_SBQ, A
        STL     A, *AR3+
        B       sb_rn
sb_r1:
        LD      @V_SBQ, A
        STL     A, *AR3+
        LD      @V_SBI, A
        NEG     A
        STL     A, *AR3+
        B       sb_rn
sb_r2:
        LD      @V_SBI, A
        NEG     A
        STL     A, *AR3+
        LD      @V_SBQ, A
        NEG     A
        STL     A, *AR3+
sb_rn:
        LD      @V_NS, A
        ADD     #1, A
        STL     A, @V_NS
        BANZ    sb_rot, *AR4-
        RET

; channel: V_CNT + 1 windows of 4 coefficients among the SB_P energies; returns V_M0, V_BEST and the table
; SB_E of expected values: E[v] = sum h[i] a(i), a(i) = 1 - 2 bit i of v
canal:
        LD      #SB_DP, DP
        LD      #0, A
        DST     A, @V_BEST
        ST      #0, @V_M0
        ST      #0, @V_NS
        ST      #SB_P, @V_PTR
        LD      @V_CNT, A
        STLM    A, AR0
        NOP
        NOP
sb_f:
        LD      @V_PTR, A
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
        DLD     @V_BEST, B
        SUB     A, B                    ; best - this one
        BC      sb_f_n, BGEQ
        DST     A, @V_BEST
        LD      @V_NS, A
        STL     A, @V_M0
sb_f_n:
        LD      @V_PTR, A
        ADD     #2, A
        STL     A, @V_PTR
        LD      @V_NS, A
        ADD     #1, A
        STL     A, @V_NS
        BANZ    sb_f, *AR0-
        ; expected values: E[v] = sum h[i] a(i), a(i) = 1 - 2 bit i of v
        LD      @V_M0, A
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
        MAR     *+AR2(-8)               ; back to h[0]
        ST      #1, @V_STEP
        STM     #3, AR5
sb_ei:
        STM     #SB_E, AR3
        LD      @V_STEP, A
        SFTL    A, 1
        ADD     #SB_E, A
        STLM    A, AR4
        LD      @V_STEP, A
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
        LD      @V_STEP, A
        SFTL    A, 1
        STL     A, @V_STEP
        BANZ    sb_ei, *AR5-
        RET

; Metric of a branch, inline in the loop: A = v (0..2 V_NST - 1); returns in A
; pm[v >> 1] + branch metric.
; sb_viterbi: V_NST states (8 or 16), two branches per state.
; step), V_NSTEP: number of steps, V_MODE: 0 equalizer (free start, end at the best state),
; 1 convolutional code (start and end in state 0).
; in bit 0; v = (state << 1) | incoming bit.
sb_viterbi:
        LD      #SB_DP, DP
        STM     #SB_PM, AR2
        LD      #0, A
        RPT     #31
        STL     A, *AR2+
        LD      @V_MODE, A
        BC      sbv_init_ok, AEQ
        STM     #SB_PM + 3, AR2         ; states 1..15: 1000
        STM     #14, AR0
sbv_init:
        ST      #1000, *AR2
        MAR     *+AR2(2)
        BANZ    sbv_init, *AR0-
sbv_init_ok:
        ST      #SB_PM, @V_PMSRC
        ST      #SB_NPM, @V_PMDST
        STM     #SB_HIST, AR5
        LD      @V_NSTEP, A
        STL     A, @V_CNT
        LD      @V_MODE, A            ; equalizer (8 states): unrolled path below
        BC      sbe_pas_a, AEQ
sbv_pas:
        LD      @V_PTR, A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2+, A
        STL     A, @V_XR
        LD      *AR2+, A
        STL     A, @V_XI
        LD      @V_PTR, A
        ADD     #2, A
        STL     A, @V_PTR
        ST      #0, @V_W
        ST      #0, @V_NS
        ST      #1, @V_BIT
        LD      @V_PMDST, A
        STLM    A, AR4
        LD      @V_NST, A
        SUB     #1, A
        STLM    A, AR0
        NOP
        NOP
sbv_etat:
        LD      @V_NS, A              ; branch 0: v = ns
        STL     A, @V_D
        LD      @V_MODE, B
        BC      sbb_conv0, BNEQ
        SFTL    A, 1
        ADD     #SB_E, A
        STLM    A, AR2
        NOP
        NOP
        LD      @V_XR, A
        SUB     *AR2+, A
        STL     A, @V_SBT
        LD      @V_SBT, T
        MPY     @V_SBT, A
        LD      @V_XI, B
        SUB     *AR2, B
        STL     B, @V_SBT
        LD      @V_SBT, T
        MAC     @V_SBT, A
        B       sbb_pm0
sbb_conv0:
        ADD     #SB_CT, A               ; c(2k) = parity(v & 19h), c(2k+1) = parity(v & 1Bh): tables
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        XOR     @V_XR, A
        STL     A, @V_SBT
        MAR     *+AR2(32)
        LD      *AR2, A
        XOR     @V_XI, A
        ADD     @V_SBT, A
sbb_pm0:
        LD      @V_D, B
        AND     #1Eh, B
        ADD     @V_PMSRC, B
        STLM    B, AR2
        NOP
        NOP
        DADD    *AR2, A
        DST     A, @V_MET
        LD      @V_NS, A              ; branch 1: v = ns + V_NST
        ADD     @V_NST, A
        STL     A, @V_D
        LD      @V_MODE, B
        BC      sbb_conv1, BNEQ
        SFTL    A, 1
        ADD     #SB_E, A
        STLM    A, AR2
        NOP
        NOP
        LD      @V_XR, A
        SUB     *AR2+, A
        STL     A, @V_SBT
        LD      @V_SBT, T
        MPY     @V_SBT, A
        LD      @V_XI, B
        SUB     *AR2, B
        STL     B, @V_SBT
        LD      @V_SBT, T
        MAC     @V_SBT, A
        B       sbb_pm1
sbb_conv1:
        ADD     #SB_CT, A               ; c(2k) = parity(v & 19h), c(2k+1) = parity(v & 1Bh): tables
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        XOR     @V_XR, A
        STL     A, @V_SBT
        MAR     *+AR2(32)
        LD      *AR2, A
        XOR     @V_XI, A
        ADD     @V_SBT, A
sbb_pm1:
        LD      @V_D, B
        AND     #1Eh, B
        ADD     @V_PMSRC, B
        STLM    B, AR2
        NOP
        NOP
        DADD    *AR2, A
        DLD     @V_MET, B
        SUB     A, B                    ; branch 0 - branch 1
        BC      sbv_x0, BLEQ
        DST     A, *AR4
        LD      @V_W, A
        OR      @V_BIT, A
        STL     A, @V_W
        B       sbv_suiv
sbv_x0:
        DLD     @V_MET, A
        DST     A, *AR4
sbv_suiv:
        MAR     *+AR4(2)
        LD      @V_BIT, A
        SFTL    A, 1
        STL     A, @V_BIT
        LD      @V_NS, A
        ADD     #1, A
        STL     A, @V_NS
        BANZ    sbv_etat, *AR0-
        LD      @V_PMSRC, A           ; the two metric arrays swap roles
        LD      @V_PMDST, B
        STL     B, @V_PMSRC
        STL     A, @V_PMDST
        LD      @V_W, A
        STL     A, *AR5+
        LD      @V_CNT, A
        SUB     #1, A
        STL     A, @V_CNT
        BC      sbv_pas, AGT
        B       sbv_remontee
; sbe: the equalizer (V_MODE = 0, V_NST = 8) unrolled, same decisions as the loop of sbv_etat:
; per step, sbe_bm computes the 16 branch metrics once, then each state takes the smaller of
; pm[ns >> 1] + bm[ns] and pm[4 + (ns >> 1)] + bm[ns + 8] (branch 1 only if strictly smaller).
sbe_pas_a:
        CALL    sbe_bm
        DLD     @SB_PM + 0, A
        DADD    @SB_BM + 0, A
        DLD     @SB_PM + 8, B
        DADD    @SB_BM + 16, B
        SUB     A, B                    ; branch 1 - branch 0 < 0: branch 1
        BC      sbe_a0, BLT
        DST     A, @SB_NPM + 0
sbe_a0r:
        DLD     @SB_PM + 0, A
        DADD    @SB_BM + 2, A
        DLD     @SB_PM + 8, B
        DADD    @SB_BM + 18, B
        SUB     A, B
        BC      sbe_a1, BLT
        DST     A, @SB_NPM + 2
sbe_a1r:
        DLD     @SB_PM + 2, A
        DADD    @SB_BM + 4, A
        DLD     @SB_PM + 10, B
        DADD    @SB_BM + 20, B
        SUB     A, B
        BC      sbe_a2, BLT
        DST     A, @SB_NPM + 4
sbe_a2r:
        DLD     @SB_PM + 2, A
        DADD    @SB_BM + 6, A
        DLD     @SB_PM + 10, B
        DADD    @SB_BM + 22, B
        SUB     A, B
        BC      sbe_a3, BLT
        DST     A, @SB_NPM + 6
sbe_a3r:
        DLD     @SB_PM + 4, A
        DADD    @SB_BM + 8, A
        DLD     @SB_PM + 12, B
        DADD    @SB_BM + 24, B
        SUB     A, B
        BC      sbe_a4, BLT
        DST     A, @SB_NPM + 8
sbe_a4r:
        DLD     @SB_PM + 4, A
        DADD    @SB_BM + 10, A
        DLD     @SB_PM + 12, B
        DADD    @SB_BM + 26, B
        SUB     A, B
        BC      sbe_a5, BLT
        DST     A, @SB_NPM + 10
sbe_a5r:
        DLD     @SB_PM + 6, A
        DADD    @SB_BM + 12, A
        DLD     @SB_PM + 14, B
        DADD    @SB_BM + 28, B
        SUB     A, B
        BC      sbe_a6, BLT
        DST     A, @SB_NPM + 12
sbe_a6r:
        DLD     @SB_PM + 6, A
        DADD    @SB_BM + 14, A
        DLD     @SB_PM + 14, B
        DADD    @SB_BM + 30, B
        SUB     A, B
        BC      sbe_a7, BLT
        DST     A, @SB_NPM + 14
sbe_a7r:
        MAR     *AR5+
        LD      @V_CNT, A
        SUB     #1, A
        STL     A, @V_CNT
        BC      sbe_pas_b, AGT
        ST      #SB_NPM, @V_PMSRC
        ST      #SB_PM, @V_PMDST
        B       sbv_remontee
sbe_a0:
        ADD     A, B
        DST     B, @SB_NPM + 0
        ORM     #1, *AR5
        B       sbe_a0r
sbe_a1:
        ADD     A, B
        DST     B, @SB_NPM + 2
        ORM     #2, *AR5
        B       sbe_a1r
sbe_a2:
        ADD     A, B
        DST     B, @SB_NPM + 4
        ORM     #4, *AR5
        B       sbe_a2r
sbe_a3:
        ADD     A, B
        DST     B, @SB_NPM + 6
        ORM     #8, *AR5
        B       sbe_a3r
sbe_a4:
        ADD     A, B
        DST     B, @SB_NPM + 8
        ORM     #16, *AR5
        B       sbe_a4r
sbe_a5:
        ADD     A, B
        DST     B, @SB_NPM + 10
        ORM     #32, *AR5
        B       sbe_a5r
sbe_a6:
        ADD     A, B
        DST     B, @SB_NPM + 12
        ORM     #64, *AR5
        B       sbe_a6r
sbe_a7:
        ADD     A, B
        DST     B, @SB_NPM + 14
        ORM     #128, *AR5
        B       sbe_a7r
sbe_pas_b:
        CALL    sbe_bm
        DLD     @SB_NPM + 0, A
        DADD    @SB_BM + 0, A
        DLD     @SB_NPM + 8, B
        DADD    @SB_BM + 16, B
        SUB     A, B                    ; branch 1 - branch 0 < 0: branch 1
        BC      sbe_b0, BLT
        DST     A, @SB_PM + 0
sbe_b0r:
        DLD     @SB_NPM + 0, A
        DADD    @SB_BM + 2, A
        DLD     @SB_NPM + 8, B
        DADD    @SB_BM + 18, B
        SUB     A, B
        BC      sbe_b1, BLT
        DST     A, @SB_PM + 2
sbe_b1r:
        DLD     @SB_NPM + 2, A
        DADD    @SB_BM + 4, A
        DLD     @SB_NPM + 10, B
        DADD    @SB_BM + 20, B
        SUB     A, B
        BC      sbe_b2, BLT
        DST     A, @SB_PM + 4
sbe_b2r:
        DLD     @SB_NPM + 2, A
        DADD    @SB_BM + 6, A
        DLD     @SB_NPM + 10, B
        DADD    @SB_BM + 22, B
        SUB     A, B
        BC      sbe_b3, BLT
        DST     A, @SB_PM + 6
sbe_b3r:
        DLD     @SB_NPM + 4, A
        DADD    @SB_BM + 8, A
        DLD     @SB_NPM + 12, B
        DADD    @SB_BM + 24, B
        SUB     A, B
        BC      sbe_b4, BLT
        DST     A, @SB_PM + 8
sbe_b4r:
        DLD     @SB_NPM + 4, A
        DADD    @SB_BM + 10, A
        DLD     @SB_NPM + 12, B
        DADD    @SB_BM + 26, B
        SUB     A, B
        BC      sbe_b5, BLT
        DST     A, @SB_PM + 10
sbe_b5r:
        DLD     @SB_NPM + 6, A
        DADD    @SB_BM + 12, A
        DLD     @SB_NPM + 14, B
        DADD    @SB_BM + 28, B
        SUB     A, B
        BC      sbe_b6, BLT
        DST     A, @SB_PM + 12
sbe_b6r:
        DLD     @SB_NPM + 6, A
        DADD    @SB_BM + 14, A
        DLD     @SB_NPM + 14, B
        DADD    @SB_BM + 30, B
        SUB     A, B
        BC      sbe_b7, BLT
        DST     A, @SB_PM + 14
sbe_b7r:
        MAR     *AR5+
        LD      @V_CNT, A
        SUB     #1, A
        STL     A, @V_CNT
        BC      sbe_pas_a, AGT
        ST      #SB_PM, @V_PMSRC
        ST      #SB_NPM, @V_PMDST
        B       sbv_remontee
sbe_b0:
        ADD     A, B
        DST     B, @SB_PM + 0
        ORM     #1, *AR5
        B       sbe_b0r
sbe_b1:
        ADD     A, B
        DST     B, @SB_PM + 2
        ORM     #2, *AR5
        B       sbe_b1r
sbe_b2:
        ADD     A, B
        DST     B, @SB_PM + 4
        ORM     #4, *AR5
        B       sbe_b2r
sbe_b3:
        ADD     A, B
        DST     B, @SB_PM + 6
        ORM     #8, *AR5
        B       sbe_b3r
sbe_b4:
        ADD     A, B
        DST     B, @SB_PM + 8
        ORM     #16, *AR5
        B       sbe_b4r
sbe_b5:
        ADD     A, B
        DST     B, @SB_PM + 10
        ORM     #32, *AR5
        B       sbe_b5r
sbe_b6:
        ADD     A, B
        DST     B, @SB_PM + 12
        ORM     #64, *AR5
        B       sbe_b6r
sbe_b7:
        ADD     A, B
        DST     B, @SB_PM + 14
        ORM     #128, *AR5
        B       sbe_b7r
; sbe_bm: the input pair of the step (V_PTR, advanced) -> bm[v] = (xr - Re E[v])^2 + (xi - Im E[v])^2
; in SB_BM (differences kept on 16 bits, as sbv_etat); the decision word *AR5 cleared.
sbe_bm:
        STM     #SB_E, AR3              ; the 32 expected values, read in order
        LD      @V_PTR, A
        STLM    A, AR2
        ADD     #2, A
        STL     A, @V_PTR
        ST      #0, *AR5
        LD      *AR2+, A
        STL     A, @V_XR
        LD      *AR2, A
        STL     A, @V_XI
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 0
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 2
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 4
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 6
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 8
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 10
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 12
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 14
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 16
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 18
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 20
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 22
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 24
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 26
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 28
        LD      @V_XR, A
        SUB     *AR3+, A
        STL     A, @V_SBT
        LD      @V_XI, A
        SUB     *AR3+, A
        STL     A, @V_D
        SQUR    @V_SBT, A
        SQURA   @V_D, A
        DST     A, @SB_BM + 30
        RET
        ; traceback
sbv_remontee:
        LD      #SB_DP, DP
        ST      #0, @V_S
        LD      @V_MODE, A
        BC      sbv_tb, ANEQ
        LD      @V_PMSRC, A
        STLM    A, AR2
        NOP
        NOP
        DLD     *AR2, A
        DST     A, @V_MET
        ST      #0, @V_NS
        LD      @V_NST, A
        SUB     #2, A
        STLM    A, AR0
        NOP
        NOP
sbv_min:
        MAR     *+AR2(2)
        LD      @V_NS, A
        ADD     #1, A
        STL     A, @V_NS
        DLD     *AR2, A
        DLD     @V_MET, B
        SUB     A, B                    ; best - this one
        BC      sbv_min_n, BLEQ
        DST     A, @V_MET
        LD      @V_NS, A
        STL     A, @V_S
sbv_min_n:
        BANZ    sbv_min, *AR0-
sbv_tb:
        LD      #SB_SEG - 1, A
        ADD     @V_NSTEP, A
        STLM    A, AR3
        NOP
        NOP
        LD      @V_NSTEP, A
        STL     A, @V_CNT
sbv_tb_pas:
        MAR     *AR5-
        LD      @V_S, A
        AND     #1, A
        STL     A, *AR3-
        LD      @V_S, A               ; bit s of the decision word: one shift by T = -s
        NEG     A
        STLM    A, T
        LD      *AR5, TS, B
sbv_dec_fin:
        AND     #1, B
        SFTL    B, 2                    ; oldest bit of the state: 2 (8 states) or 3 (16)
        LD      @V_NST, A
        SUB     #16, A
        XC      1, AEQ
        SFTL    B, 1
        LD      @V_S, A
        SFTL    A, -1
        OR      B, A
        STL     A, @V_S
        LD      @V_CNT, A
        SUB     #1, A
        STL     A, @V_CNT
        BC      sbv_tb_pas, AGT
        RET

; conv: A = u (0/1).
; c(2k) = u(k)^u(k-3)^u(k-4), c(2k+1) = u(k)^u(k-1)^u(k-3)^u(k-4) to *AR4+.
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

; parite5: B = parity of the 5 low bits of B (A preserved)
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

; paquets16: A bits from *AR2+ (0/1) packed by 16 into *AR4+, MSB first; the last partial
; word is left-aligned.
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
        ; left-align: AR3 = 16 - (bits in the word) shifts left to do
p16_cadre:
        BANZ    p16_dec, *AR3-
        STL     B, *AR4+
        RET
p16_dec:
        SFTL    B, 1
        B       p16_cadre

; tsp_rach: 160 bits = 8 ones, BITS[0..87], 64 ones; 16 words (10 bits in 15..6) | 06h at
; TSP_SCRIPT + 2.
tsp_rach:
        STM     #TSP_SCRIPT + 2, AR4
        STM     #BITS, AR2
        ST      #0, *(V_N)              ; index of the bit in the stream (0..159)
        STM     #15, AR3                ; 16 words
tsp_mot:
        LD      #0, B
        ST      #9, *(V_MOT)
tsp_bit:
        SFTL    B, 1
        LD      *(V_N), A
        SUB     #8, A
        BC      tsp_un, ALT             ; index < 8: one
        SUB     #88, A
        BC      tsp_un, AGEQ            ; index >= 96: one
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

; extended tail 00111010 then sync (05.02 5.2.7), one bit per word, read by MVPD
tab_rach:
        .word   0,0,1,1,1,0,1,0
        .word   0,1,0,0,1,0,1,1, 0,1,1,1,1,1,1,1, 1,0,0,1,1,0,0,1
        .word   1,0,1,0,1,0,1,0, 0,0,1,1,1,1,0,0, 0
; extended training sequence of the SB (05.02 5.2.5), a = 1 - 2 bit, read by MVPD
tab_sb:
        .word   0FFFFh,1,0FFFFh,0FFFFh,0FFFFh,1,1,0FFFFh,1,0FFFFh,0FFFFh,1,1,1,0FFFFh,1
        .word   1,1,1,1,1,0FFFFh,1,1,1,1,1,1,0FFFFh,0FFFFh,0FFFFh,0FFFFh
        .word   1,1,0FFFFh,1,0FFFFh,0FFFFh,1,0FFFFh,1,0FFFFh,1,1,1,0FFFFh,1,0FFFFh
        .word   1,0FFFFh,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh,1,1,1,1,0FFFFh,0FFFFh,1,0FFFFh,0FFFFh
; NB training sequences (05.02 5.2.3), bits 5..20 of the 26, as +1 (bit 0) / -1 (bit 1)
; return of direct calls from tools/vocodeur_test (one ROM routine called alone)
vt_retour:
        B       vt_retour

        .include "vocodeur.s"

; FR silence frame (06.10 / 06.11 table 1: LAR 42 39 21 10 9 4 3 2, per subframe Nc 40,
; bc 0, Mc 1, xmaxc 0: zero excitation), in the TI order of a_du_1 (d(0..181), 4 zero bits,
; d(182..259), 05.03 table 2)
tab_sil:
        .word   08380h,005E1h,0E008h,01000h,0E200h,0B0C5h,0862Ch,03161h
        .word   09E14h,0F3A7h,09D3Ch,0E81Eh,069B4h,029E7h,04F3Ah,079D3h,0CE00h

; NB training sequences (05.02 5.2.3), 26 bits, one per word, read by READA (tsp_nb)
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
; masks of the packed uplink data ring: 1 << n, then the complements
tab_masque:
        .word   1,2,4,8,16,32,64,128,256,512,1024,2048,4096,8192,16384,32768
        .word   0FFFEh,0FFFDh,0FFFBh,0FFF7h,0FFEFh,0FFDFh,0FFBFh,0FF7Fh
        .word   0FEFFh,0FDFFh,0FBFFh,0F7FFh,0EFFFh,0DFFFh,0BFFFh,07FFFh
; convolutional encoder outputs for v = (state << 1) | bit: c(2k), then c(2k+1)
tab_conv:
        .word   0,1,0,1,0,1,0,1,1,0,1,0,1,0,1,0
        .word   1,0,1,0,1,0,1,0,0,1,0,1,0,1,0,1
        .word   0,1,1,0,0,1,1,0,1,0,0,1,1,0,0,1
        .word   1,0,0,1,1,0,0,1,0,1,1,0,0,1,1,0
fin_code:

        .sect   ".boot"                 ; PDROM, E000h: loader, reached through the RESET vector
chargeur:
        SSBX    INTM
        STM     #1100h, SP
pret:
        ST      #1, *(API_BL_STATUS)    ; BL_STATUS_IDLE
attente:
        LD      *(API_BL_STATUS), A
        SUB     #4, A                   ; BL_CMD_COPY_MODE: no mode to keep, acknowledged
        BC      pret, AEQ
        ADD     #2, A                   ; BL_CMD_COPY_BLOCK ?
        BC      attente, ANEQ
        LD      *(API_BL_SIZE), A       ; a block to copy: TI's firmware downloads a patch of TI's ROM
        BC      pret, ANEQ              ; before it starts the DSP. Not code for this ROM: acknowledged, not copied
        B       debut                   ; size 0: the start. Always ours, whatever address is given (TI's
                                        ; firmware names the entry of its patch, OsmocomBB names 7000h)

        .sect   ".vect"                 ; FF80h: 32 vectors of 4 words (IPTR = 1FFh at reset)
        B       chargeur                ; 0: RESET
        NOP
        NOP
        .loop   19                      ; 1 to 19: NMI, SINT17..30, INT0..3, ...: return
        RETE
        NOP
        NOP
        NOP
        .endloop
        B       it_vsp                  ; 20: voice port (VSP), one sample at 8 kHz
        NOP
        NOP
        .loop   7                       ; 21 to 27: return
        RETE
        NOP
        NOP
        NOP
        .endloop
        B       it_trame                ; 28: INT8, TPU frame IT
        NOP
        NOP
        RETE
        NOP
        NOP
        NOP
        B       it_dma                  ; 30: INT10n, end of DMA2 transfer
        NOP
        NOP
        RETE
        NOP
        NOP
        NOP
