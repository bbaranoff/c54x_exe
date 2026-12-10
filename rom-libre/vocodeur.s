; SPDX-License-Identifier: GPL-2.0-or-later AND TU-Berlin-2.0
; Copyright (C) 2026 Bastien Baranoff
;
; vocodeur.s - full-rate speech codec (GSM 06.10) of the free ROM, a port of libgsm 1.0.22
; (the reference used by gapk), bit-exact with it. libgsm's notice, kept as its licence asks:
;
;   Copyright 1992-1994 by Jutta Degener and Carsten Bormann, Technische Universitaet Berlin
;
;   Any use of this software is permitted provided that this notice is not removed and that
;   neither the authors nor the Technische Universitaet Berlin are deemed to have made any
;   representations as to the suitability of this software for any purpose nor are held
;   responsible for any defects of this software. THERE IS ABSOLUTELY NO WARRANTY FOR THIS
;   SOFTWARE.
;
;   Permission to use, copy, modify, and distribute this software for any purpose with or
;   without fee is hereby granted, provided that this notice is not removed and that neither
;   the authors nor the Technische Universitaet Berlin are deemed to have made any
;   representations as to the suitability of this software for any purpose nor are held
;   responsible for any defects of this software. THERE IS ABSOLUTELY NO WARRANTY FOR THIS
;   SOFTWARE.
;
; Arithmetic: SXM = 1, FRCT = 0, OVM = 0. The rest of the ROM keeps its own modes: every entry
; point saves ST1 and restores it.
;   GSM_MULT_R(a, b) : MPY (a * b on 32 bits), + 4000h, SFTA -15. libgsm's macro does not
;                      saturate (-32768 x -32768 gives -32768 as a word).
;   GSM_ADD / GSM_SUB: in the accumulator, then a 16-bit saturation inline (OVM = 1 around
;                      SFTA A, 15 / SFTA A, 1 / SFTA A, -16).
;   Hot loops (short-term filters, long-term synthesis, postprocessing) work on high words:
;   FRCT = 1 and OVM = 1, MPY + 8000h gives GSM_MULT_R in bits 31-16 (no -32768 x -32768 there)
;   and the 32-bit saturation of ADD Smem, 16 is GSM_ADD. Loops in RPTB.
;   gsm_asr / gsm_asl by 0..15 : one LD A, ASM, A.
;   SASR(x, n)       : LD / ADD with a negative shift (arithmetic, SXM).
; No SAT, EXP, NORM or MACR, and no BC on C / NC (the emulated core decodes F808h / F80Ch as
; BANZ).
;
; State in 6000h..63FFh (decoder) and 6400h..67FFh (encoder): zeroed by voc_init, as
; gsm_create() does (nrp = 40).

D_DP0           .set    6000h           ; 280 : reconstructed residual, drp = D_DP0 + 120
D_DRP           .set    6078h
D_V             .set    6120h           ; 9 : short-term synthesis filter state
D_LARPP         .set    6130h           ; 2 x 8 : LARpp[j], LARpp[j ^ 1]
D_J             .set    6140h
D_NRP           .set    6141h
D_MSR           .set    6142h
D_PAR           .set    6150h           ; 76 parameters in : LARc[8], 4 x (Nc, bc, Mc, xmaxc, xMc[13])
D_ERP           .set    61A0h           ; 40
D_WT            .set    61D0h           ; 160
D_S             .set    6270h           ; 160 samples out
D_LARP          .set    6310h           ; 8 : LARp, then rp
VT_FAC          .set    6320h           ; 8  } copied from tab_voc by voc_init
VT_QLB          .set    6328h           ; 4  }
VT_LARK         .set    632Ch           ; 24 } (B x 2, MIC, INVA) for the 8 LAR
VT_NRFAC        .set    6344h           ; 8  }
VT_DLB          .set    634Ch           ; 4  }
VT_H            .set    6350h           ; 11 } weighting filter
VT_LARQ         .set    635Bh           ; 32 } (A, B, MAC, MIC) for the 8 LAR
VT_N            .set    91              ; words of tab_voc
VX_EXP          .set    6380h
VX_MANT         .set    6381h
VX_T1           .set    6382h
VX_T2           .set    6383h
VX_T3           .set    6384h
VX_I            .set    6385h
VX_K            .set    6386h
VX_SRI          .set    6387h
VX_TMP          .set    6388h
VX_BRP          .set    6389h
VX_PW           .set    638Ah
VX_PS           .set    638Bh
VX_PJ           .set    638Ch
VX_PJ1          .set    638Dh
VX_SH           .set    638Eh
VX_JA           .set    638Fh           ; address of the j of the codec half (D_J or E_J)
VX_LB           .set    6390h           ; its LARpp[2][8]
VX_PLARC        .set    6391h           ; its LARc
VOC_FIN_D       .set    63A0h           ; end of the decoder state zeroed by voc_init

; encoder state (gsm_state of the encoding half)
E_DP0           .set    6400h           ; 280 : dp0, dp = E_DP0 + 120
E_DP            .set    6478h
E_E             .set    6520h           ; 50 : e[-5..44], e = E_E + 5
E_U             .set    6560h           ; 8
E_LARPP         .set    6570h           ; 2 x 8
E_J             .set    6580h
E_Z1            .set    6581h
E_LZ2           .set    6582h           ; long (even)
E_MP            .set    6584h
VOC_FIN_E       .set    6590h

; voice port (VSP, SP0 to the ABB codec) and the l1phy speech path
NDB_TCH_MODE    .set    NDB + 3         ; d_tch_mode
B_MUTE_UL       .set    8000h           ; B_MUTE_VOCODEC_UL : no microphone encoding
B_MUTE_DL       .set    4000h           ; B_MUTE_VOCODEC_DL : loudspeaker silent
VSP_DRR         .set    0020h           ; microphone sample (in)
VSP_DXR         .set    0021h           ; loudspeaker sample (out)
VSP_SPC         .set    0022h           ; port control : XRST | RRST
IMR_VSP         .set    0010h           ; IT 20
V_ANU           .set    6A00h           ; 512 : microphone ring
V_AND           .set    6C00h           ; 512 : loudspeaker ring
V_ULW           .set    6E00h           ; ring counters (16 bits, modular)
V_ULR           .set    6E01h
V_DLW           .set    6E02h
V_DLR           .set    6E03h
V_BFI           .set    6E04h           ; consecutive bad frames
VX_MSK          .set    6E05h
VX_IDX          .set    6E06h
TCH_ENC         .set    6E10h           ; 17 : the encoded frame, TI order
VT_D2P          .set    6E30h           ; 260 : tab_d2p
VOC_FIN_V       .set    6E30h
VT_NSH          .set    6F40h           ; 16 : 0, -1, ..., -15 (ASM for asr_v)
; encoder scratch
E_SIN           .set    6600h           ; 160 samples in
E_SO            .set    66A0h           ; 160
E_PAR           .set    6740h           ; 76 parameters out (gsm_explode order)
E_LACF          .set    67A0h           ; 9 longs
E_P             .set    67C0h           ; 9
E_K             .set    67D0h           ; 9
E_X             .set    6800h           ; 40
E_XM            .set    6830h           ; 13
E_WT            .set    6840h           ; 40
EX_NC           .set    6900h
EX_NUM          .set    6901h
EX_DEN          .set    6902h
EX_SMAX         .set    6903h
EX_SCAL         .set    6904h
EX_FAC          .set    6905h
EX_TMP          .set    6906h
EX_K            .set    6907h
EX_SO           .set    6908h
EX_S1           .set    6909h
EX_MSP          .set    690Ah
EX_LSP          .set    690Bh
EX_MSP2         .set    690Ch
EX_DI           .set    690Dh
EX_SAV          .set    690Eh
EX_UI           .set    690Fh
EX_N            .set    6910h
EX_LAM          .set    6911h
EX_R            .set    6912h
EX_S            .set    6913h
EX_XMAX         .set    6914h
EX_EXP          .set    6915h
EX_T1           .set    6916h
EX_T2           .set    6917h
EX_PD           .set    6918h
EX_PDP          .set    6919h
EX_SF           .set    691Ah
EX_I            .set    691Bh
EX_RN           .set    691Ch
EX_P1           .set    691Dh
EX_LS2          .set    6920h           ; longs (even addresses)
EX_LMAX         .set    6922h
EX_LRES         .set    6924h
EX_LPOW         .set    6926h
EX_EM           .set    6928h

; ---------------------------------------------------------------------------------------------
; voc_init : codec state as gsm_create() leaves it
voc_init:
        STM     #D_DP0, AR2
        RPTZ    A, #VOC_FIN_D - D_DP0 - 1
        STL     A, *AR2+
        STM     #E_DP0, AR2
        RPTZ    A, #VOC_FIN_E - E_DP0 - 1
        STL     A, *AR2+
        STM     #V_ULW, AR2
        RPTZ    A, #VOC_FIN_V - V_ULW - 1
        STL     A, *AR2+
        ST      #40, *(D_NRP)
        ST      #1, *(V_BFI)            ; no good frame yet : a bad one gives silence
        STM     #VT_FAC, AR2
        RPT     #VT_N - 1
        MVPD    tab_voc, *AR2+
        STM     #VT_D2P, AR2
        RPT     #259
        MVPD    tab_d2p, *AR2+
        STM     #VT_NSH, AR2
        LD      #0, A
        STM     #15, AR7
vi_n:
        STL     A, *AR2+
        SUB     #1, A
        BANZ    vi_n, *AR7-
        ST      #0C8h, *(VSP_SPC)       ; port armed (the ROM unmasks IT 20)
        RET

; sat16 : A <- A saturated to [-32768, 32767] (GSM_ADD / GSM_SUB, gsm_mult_r's special case).
; Uses B.
sat16:
        LD      A, B
        SUB     #32767, B
        BC      s16_h, BGT
        LD      A, B
        ADD     #1, 15, B
        BC      s16_b, BLT
        RET
s16_h:
        LD      #32767, A
        RET
s16_b:
        LD      #8000h, A               ; -32768 (SXM)
        RET

; asr_v : A >>= *(VX_SH) (0..15), arithmetic. Uses AR0.
asr_v:
        BITF    *(VX_SH), #0FFF0h       ; 0..15 : one shift by ASM = -n
        BC      av_n, TC
        MVDM    *(VX_SH), AR0
        NOP
        NOP
        LD      *AR0(VT_NSH), ASM
        NOP
        LD      A, ASM, A
        RET
av_n:
        MVDM    *(VX_SH), AR0
        NOP
        NOP
av_l:
        BANZ    av_1, *AR0-
        RET
av_1:
        SFTA    A, -1
        B       av_l

; ---------------------------------------------------------------------------------------------
; fr_dec : Gsm_Decoder. In : D_PAR (76 parameters, gsm_explode order). Out : D_S (160).
fr_dec:
        PSHM    ST1
        PSHM    AR5
        PSHM    AR6
        PSHM    AR7
        SSBX    SXM
        RSBX    FRCT
        RSBX    OVM
        STM     #D_PAR + 8, AR5         ; parameters of sub-frame j
        ST      #D_WT, *(VX_PW)
        ST      #3, *(VX_I)
fd_sf:
        CALL    rpe_dec
        CALL    ltp_syn
        STM     #D_DRP, AR3             ; wt[j * 40 + k] = drp[k]
        MVDM    *(VX_PW), AR4
        NOP
        NOP
        RPT     #39
        MVDD    *AR3+, *AR4+
        MVMD    AR4, *(VX_PW)
        MAR     *+AR5(17)
        LD      *(VX_I), A
        SUB     #1, A
        STL     A, *(VX_I)
        BC      fd_sf, AGEQ
        CALL    st_syn
        CALL    post
        POPM    AR7
        POPM    AR6
        POPM    AR5
        POPM    ST1
        RET

; rpe_dec : Gsm_RPE_Decoding, AR5 -> (Nc, bc, Mc, xmaxc, xMc[13]). Out : D_ERP.
rpe_dec:
        CALL    xm_em
        B       rd_inv
; xm_em : APCM_quantization_xmaxc_to_exp_mant, xmaxc = *AR5(3) -> VX_EXP, VX_MANT
xm_em:
        ST      #0, *(VX_EXP)
        LD      *AR5(3), A
        SUB     #15, A
        BC      rd_e0, ALEQ
        LD      *AR5(3), A
        SFTA    A, -3
        SUB     #1, A
        STL     A, *(VX_EXP)
rd_e0:
        LD      *AR5(3), B
        SUB     *(VX_EXP), 3, B
        STL     B, *(VX_MANT)
        BC      rd_m0, BEQ
rd_bm:
        LD      *(VX_MANT), A
        SUB     #7, A
        BC      rd_mf, AGT
        LD      *(VX_MANT), 1, A
        OR      #1, A
        STL     A, *(VX_MANT)
        LD      *(VX_EXP), A
        SUB     #1, A
        STL     A, *(VX_EXP)
        B       rd_bm
rd_mf:
        LD      *(VX_MANT), A
        SUB     #8, A
        STL     A, *(VX_MANT)
        RET
rd_m0:
        ST      #-4, *(VX_EXP)
        ST      #7, *(VX_MANT)
        RET
rd_inv:
        ; APCM_inverse_quantization : temp1 = FAC[mant], temp2 = 6 - exp,
        ; temp3 = gsm_asl(1, temp2 - 1) (0 when temp2 - 1 < 0)
        LD      #VT_FAC, A
        ADD     *(VX_MANT), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        STL     A, *(VX_T1)
        LD      #6, A
        SUB     *(VX_EXP), A
        STL     A, *(VX_T2)
        STL     A, *(VX_SH)
        ST      #0, *(VX_T3)
        SUB     #1, A
        BC      rd_t3, ALT
        STLM    A, AR3
        LD      #1, B
        NOP
rd_sh:
        BANZ    rd_sh1, *AR3-
        STL     B, *(VX_T3)
        B       rd_t3
rd_sh1:
        SFTL    B, 1
        B       rd_sh
rd_t3:
        ; RPE_grid_positioning : ep = 0, ep[Mc + 3 i] = xMp[i]
        STM     #D_ERP, AR2
        RPTZ    A, #39
        STL     A, *AR2+
        LD      #D_ERP, A
        ADD     *AR5(2), A
        STLM    A, AR2
        LDM     AR5, A
        ADD     #4, A
        STLM    A, AR3
        STM     #12, AR4
        NOP
rd_x:
        LD      *AR3+, 1, A             ; temp = (xMc << 1) - 7, << 12
        SUB     #7, A
        STL     A, 12, *(VX_TMP)
        LD      *(VX_T1), T
        MPY     *(VX_TMP), A            ; GSM_MULT_R(temp1, temp)
        ADD     #4000h, A
        SFTA    A, -15
        ADD     *(VX_T3), A             ; GSM_ADD(temp, temp3)
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        CALL    asr_v                   ; gsm_asr(temp, temp2)
        STL     A, *AR2
        MAR     *+AR2(3)
        BANZ    rd_x, *AR4-
        RET

; ltp_syn : Gsm_Long_Term_Synthesis_Filtering, AR5 -> (Ncr, bcr, ...), erp = D_ERP,
; drp = D_DRP [-120..39].
ltp_syn:
        LD      *AR5, A
        SUB     #40, A
        BC      ls_nr, ALT
        LD      *AR5, A
        SUB     #120, A
        BC      ls_nr, AGT
        LD      *AR5, A
        STL     A, *(D_NRP)
ls_nr:
        LD      #VT_QLB, A
        ADD     *AR5(1), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, A
        STL     A, *(VX_BRP)
        LD      #D_DRP, A
        SUB     *(D_NRP), A
        STLM    A, AR2                  ; drp[k - Nr]
        STM     #D_ERP, AR3
        STM     #D_DRP, AR4
        STM     #39, AR7
        LD      *(VX_BRP), T
        SSBX    FRCT                    ; high words (brp > 0), OVM saturation = GSM_ADD
        SSBX    OVM
        STM     #39, BRC
        RPTB    ls_fin - 1
        MPY     *AR2+, A                ; drpp = GSM_MULT_R(brp, drp[k - Nr])
        ADD     #1, 15, A
        ADD     *AR3+, 16, A            ; drp[k] = GSM_ADD(erp[k], drpp)
        STH     A, *AR4+
ls_fin:
        RSBX    OVM
        RSBX    FRCT
        STM     #D_DP0, AR2             ; drp[-120 + k] = drp[-80 + k], k = 0..119
        STM     #D_DP0 + 40, AR3
        NOP
        RPT     #119
        MVDD    *AR3+, *AR2+
        RET

; st_syn : Gsm_Short_Term_Synthesis_Filter, LARcr = D_PAR, wt = D_WT, s = D_S.
st_syn:
        ST      #D_J, *(VX_JA)
        ST      #D_LARPP, *(VX_LB)
        ST      #D_PAR, *(VX_PLARC)
        CALL    lar_prep
        CALL    co_a
        CALL    to_rp
        ST      #13, *(VX_K)
        ST      #D_WT, *(VX_PW)
        ST      #D_S, *(VX_PS)
        CALL    st_flt
        CALL    co_b
        CALL    to_rp
        ST      #14, *(VX_K)
        ST      #D_WT + 13, *(VX_PW)
        ST      #D_S + 13, *(VX_PS)
        CALL    st_flt
        CALL    co_c
        CALL    to_rp
        ST      #13, *(VX_K)
        ST      #D_WT + 27, *(VX_PW)
        ST      #D_S + 27, *(VX_PS)
        CALL    st_flt
        CALL    co_d
        CALL    to_rp
        ST      #120, *(VX_K)
        ST      #D_WT + 40, *(VX_PW)
        ST      #D_S + 40, *(VX_PS)
        CALL    st_flt
        RET

; lar_prep : LARpp_j = LARpp[j], j ^= 1, LARpp_j_1 = LARpp[j] (*(VX_JA) -> j, *(VX_LB) ->
; LARpp), then Decoding_of_the_coded_Log_Area_Ratios(*(VX_PLARC)) -> LARpp_j
lar_prep:
        MVDM    *(VX_JA), AR2
        NOP
        NOP
        LD      *AR2, 3, A
        ADD     *(VX_LB), A
        STL     A, *(VX_PJ)
        LD      *AR2, A
        XOR     #1, A
        STL     A, *AR2
        SFTL    A, 3
        ADD     *(VX_LB), A
        STL     A, *(VX_PJ1)
        MVDM    *(VX_PJ), AR3
        MVDM    *(VX_PLARC), AR2
        STM     #VT_LARK, AR4
        STM     #7, AR7
ss_lar:
        LD      *AR2+, A                ; temp1 = GSM_ADD(LARc, MIC) << 10
        ADD     *AR4(1), A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, 10, *(VX_TMP)
        LD      *(VX_TMP), A            ; temp1 = GSM_SUB(temp1, B_TIMES_TWO)
        SUB     *AR4, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *(VX_TMP)
        LD      *AR4(2), T              ; temp1 = GSM_MULT_R(INVA, temp1)
        MPY     *(VX_TMP), A
        ADD     #4000h, A
        SFTA    A, -15
        STL     A, *(VX_TMP)
        LD      *(VX_TMP), A            ; LARpp = GSM_ADD(temp1, temp1)
        ADD     *(VX_TMP), A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR3+
        MAR     *+AR4(3)
        BANZ    ss_lar, *AR7-
        RET

; Coefficients_0_12 : LARp = GSM_ADD(GSM_ADD(SASR(j_1, 2), SASR(j, 2)), SASR(j_1, 1))
co_a:
        CALL    co_ptr
ca_l:
        LD      *AR2, -2, A
        ADD     *AR3+, -2, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        ADD     *AR2+, -1, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR4+
        BANZ    ca_l, *AR7-
        RET
; Coefficients_13_26 : LARp = GSM_ADD(SASR(j_1, 1), SASR(j, 1))
co_b:
        CALL    co_ptr
cb_l:
        LD      *AR2+, -1, A
        ADD     *AR3+, -1, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR4+
        BANZ    cb_l, *AR7-
        RET
; Coefficients_27_39 : LARp = GSM_ADD(GSM_ADD(SASR(j_1, 2), SASR(j, 2)), SASR(j, 1))
co_c:
        CALL    co_ptr
cc_l:
        LD      *AR2+, -2, A
        ADD     *AR3, -2, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        ADD     *AR3+, -1, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR4+
        BANZ    cc_l, *AR7-
        RET
; Coefficients_40_159 : LARp = LARpp_j
co_d:
        CALL    co_ptr
        RPT     #7
        MVDD    *AR3+, *AR4+
        RET
co_ptr:
        MVDM    *(VX_PJ1), AR2
        MVDM    *(VX_PJ), AR3
        STM     #D_LARP, AR4
        STM     #7, AR7
        NOP
        RET

; to_rp : LARp_to_rp on D_LARP, in place
to_rp:
        STM     #D_LARP, AR2
        STM     #7, AR7
        NOP
tr_l:
        LD      *AR2, A
        BC      tr_neg, ALT
        CALL    tr_mag
        STL     A, *AR2+
        BANZ    tr_l, *AR7-
        RET
tr_neg:
        NEG     A                       ; temp = LARp == MIN_WORD ? MAX_WORD : -LARp
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        CALL    tr_mag
        NEG     A
        STL     A, *AR2+
        BANZ    tr_l, *AR7-
        RET
tr_mag:                                 ; 0 <= A <= 32767
        LD      A, B
        SUB     #11059, B
        BC      tm_1, BGEQ
        SFTA    A, 1
        RET
tm_1:
        LD      A, B
        SUB     #20070, B
        BC      tm_2, BGEQ
        ADD     #11059, A
        RET
tm_2:
        SFTA    A, -2
        ADD     #26112, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        RET

; st_flt : Short_term_synthesis_filtering, rrp = D_LARP, v = D_V, *(VX_K) samples from
; *(VX_PW) to *(VX_PS)
st_flt:
        MVDM    *(VX_PW), AR3
        MVDM    *(VX_PS), AR4
        LD      *(VX_K), A
        SUB     #1, A
        STLM    A, AR7
        NOP
        SSBX    FRCT                    ; as sa_flt : high words, OVM saturation
        SSBX    OVM
sf_k:
        LD      *AR3+, 16, A            ; A(31-16) = sri, A(15-0) = FFFFh : the low word of a
        OR      #0FFFFh, A              ; product is in [0, FFFFh], so A - product keeps the exact
        STM     #D_LARP + 7, AR2        ; high word, and OVM saturates it as GSM_SUB
        STM     #D_V + 7, AR5
        STM     #D_V + 8, AR1
        STM     #7, BRC
        RPTB    sf_fin - 1
        LD      *AR2-, T                ; rrp[i] (never -32768 : gsm_mult_r needs no special case)
        MPY     *AR5, B                 ; tmp2 = gsm_mult_r(rrp[i], v[i])
        ADD     #1, 15, B
        SUB     B, A                    ; sri = GSM_SUB(sri, tmp2)
        OR      #0FFFFh, A
        MPYA    B                       ; v[i + 1] = GSM_ADD(v[i], gsm_mult_r(rrp[i], sri))
        ADD     #1, 15, B
        ADD     *AR5-, 16, B
        STH     B, *AR1-
sf_fin:
        STH     A, *AR4+                ; *sr++ = v[0] = sri
        STH     A, *(D_V)
        BANZ    sf_k, *AR7-
        RSBX    OVM
        RSBX    FRCT
        RET

; post : Postprocessing (deemphasis, truncation and upscaling) of D_S
post:
        STM     #D_S, AR2
        ST      #28180, *(VX_TMP)
        LD      *(VX_TMP), T
        SSBX    FRCT                    ; high words, OVM saturation = GSM_ADD
        SSBX    OVM
        STM     #159, BRC
        RPTB    pp_fin - 1
        MPY     *(D_MSR), A             ; tmp = GSM_MULT_R(msr, 28180)
        ADD     #1, 15, A
        ADD     *AR2, 16, A             ; msr = GSM_ADD(*s, tmp)
        STH     A, *(D_MSR)
        LD      *(D_MSR), 16, A         ; *s = GSM_ADD(msr, msr) & 0xFFF8
        ADD     *(D_MSR), 16, A
        AND     #0FFF8h, 16, A
        STH     A, *AR2+
pp_fin:
        RSBX    OVM
        RSBX    FRCT
        RET

; =============================================================================================
; fr_enc : Gsm_Coder. In : E_SIN (160 samples). Out : E_PAR (76 parameters, gsm_explode order).
fr_enc:
        PSHM    ST1
        PSHM    AR5
        PSHM    AR6
        PSHM    AR7
        SSBX    SXM
        RSBX    FRCT
        RSBX    OVM
        CALL    pre
        CALL    ac
        CALL    refl
        CALL    to_lar
        CALL    quant
        ST      #E_J, *(VX_JA)          ; Gsm_Short_Term_Analysis_Filter
        ST      #E_LARPP, *(VX_LB)
        ST      #E_PAR, *(VX_PLARC)
        CALL    lar_prep
        CALL    co_a
        CALL    to_rp
        ST      #13, *(VX_K)
        ST      #E_SO, *(VX_PS)
        CALL    sa_flt
        CALL    co_b
        CALL    to_rp
        ST      #14, *(VX_K)
        ST      #E_SO + 13, *(VX_PS)
        CALL    sa_flt
        CALL    co_c
        CALL    to_rp
        ST      #13, *(VX_K)
        ST      #E_SO + 27, *(VX_PS)
        CALL    sa_flt
        CALL    co_d
        CALL    to_rp
        ST      #120, *(VX_K)
        ST      #E_SO + 40, *(VX_PS)
        CALL    sa_flt
        STM     #E_PAR + 8, AR5         ; the four sub-frames
        ST      #E_SO, *(EX_PD)
        ST      #E_DP, *(EX_PDP)
        ST      #3, *(EX_SF)
fe_sf:
        CALL    ltp_par
        CALL    ltp_ana
        CALL    rpe_enc
        MVDM    *(EX_PDP), AR3          ; dp[i] = GSM_ADD(e[i], dpp[i])
        STM     #E_E + 5, AR2
        STM     #39, AR7
        NOP
fe_dp:
        LD      *AR2+, A
        ADD     *AR3, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR3+
        BANZ    fe_dp, *AR7-
        LD      *(EX_PD), A
        ADD     #40, A
        STL     A, *(EX_PD)
        LD      *(EX_PDP), A
        ADD     #40, A
        STL     A, *(EX_PDP)
        MAR     *+AR5(17)
        LD      *(EX_SF), A
        SUB     #1, A
        STL     A, *(EX_SF)
        BC      fe_sf, AGEQ
        STM     #E_DP0, AR2             ; dp0[0..119] = dp0[160..279]
        STM     #E_DP0 + 160, AR3
        NOP
        RPT     #119
        MVDD    *AR3+, *AR2+
        POPM    AR7
        POPM    AR6
        POPM    AR5
        POPM    ST1
        RET

; sat32 : A <- A saturated to 32 bits (GSM_L_ADD). Uses B.
sat32:
        LD      A, B
        SFTA    B, -15
        SFTA    B, -16
        BC      s32_h, BGT
        ADD     #1, B
        BC      s32_b, BLT
        RET
s32_h:
        LD      #7FFFh, 16, A
        OR      #0FFFFh, A
        RET
s32_b:
        LD      #8000h, 16, A
        RET

; asl_v : A <<= *(VX_SH). Uses AR0.
asl_v:
        BITF    *(VX_SH), #0FFF0h       ; 0..15 : one shift by ASM = n
        BC      al_n, TC
        LD      *(VX_SH), ASM
        NOP
        LD      A, ASM, A
        RET
al_n:
        MVDM    *(VX_SH), AR0
        NOP
        NOP
al_l:
        BANZ    al_1, *AR0-
        RET
al_1:
        SFTA    A, 1
        B       al_l

; norm : gsm_norm(A), A > 0 on 32 bits -> A. Uses B.
norm:
        ST      #0, *(EX_N)
nm_l:
        LD      A, B
        SUB     #4000h, 16, B
        BC      nm_f, BGEQ
        SFTA    A, 1
        LD      *(EX_N), B
        ADD     #1, B
        STL     B, *(EX_N)
        B       nm_l
nm_f:
        LD      *(EX_N), A
        RET

; gdiv : A <- gsm_div(*(EX_NUM), *(EX_DEN)), 0 <= num <= den. Uses B, AR0.
gdiv:
        LD      *(EX_NUM), A
        BC      gd_0, AEQ
        ST      #0, *(EX_T1)
        STM     #14, AR0
gd_l:
        LD      *(EX_T1), 1, B
        STL     B, *(EX_T1)
        SFTA    A, 1
        LD      A, B
        SUB     *(EX_DEN), B
        BC      gd_n, BLT
        LD      B, A
        LD      *(EX_T1), B
        ADD     #1, B
        STL     B, *(EX_T1)
gd_n:
        BANZ    gd_l, *AR0-
        LD      *(EX_T1), A
gd_0:
        RET

; pre : Gsm_Preprocess, E_SIN -> E_SO (state z1, L_z2, mp)
pre:
        STM     #E_SIN, AR2
        STM     #E_SO, AR3
        STM     #159, AR7
pr_l:
        LD      *AR2+, -3, A            ; SO = SASR(s, 3) << 2
        SFTA    A, 2
        STL     A, *(EX_SO)
        SUB     *(E_Z1), A              ; s1 = SO - z1 ; z1 = SO
        STL     A, *(EX_S1)
        LD      *(EX_SO), A
        STL     A, *(E_Z1)
        LD      *(E_LZ2), 16, A         ; msp = SASR(L_z2, 15) (word)
        OR      *(E_LZ2 + 1), A
        SFTA    A, -15
        STL     A, *(EX_MSP)
        LD      *(E_LZ2), 16, A         ; lsp = L_z2 - (msp << 15) (word)
        OR      *(E_LZ2 + 1), A
        SUB     *(EX_MSP), 15, A
        STL     A, *(EX_LSP)
        LD      *(EX_LSP), T            ; L_s2 = (s1 << 15) + GSM_MULT_R(lsp, 32735)
        MPY     #32735, A
        ADD     #4000h, A
        SFTA    A, -15
        ADD     *(EX_S1), 15, A
        LD      *(EX_MSP), T            ; L_z2 = GSM_L_ADD(msp * 32735, L_s2)
        MPY     #32735, B
        ADD     B, A
        CALL    sat32
        STH     A, *(E_LZ2)
        STL     A, *(E_LZ2 + 1)
        ADD     #16384, A               ; L_temp = GSM_L_ADD(L_z2, 16384)
        CALL    sat32
        LD      *(E_MP), T              ; msp = GSM_MULT_R(mp, -28180)
        MPY     #-28180, B
        ADD     #4000h, B
        SFTA    B, -15
        SFTA    A, -15                  ; mp = SASR(L_temp, 15) (word)
        STL     A, *(E_MP)
        LD      *(E_MP), A              ; *so = GSM_ADD(mp, msp)
        ADD     B, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR3+
        BANZ    pr_l, *AR7-
        RET

; ac : Autocorrelation of E_SO (scaled, then rescaled in place as libgsm does) -> E_LACF
ac:
        STM     #E_SO, AR2              ; smax
        STM     #159, AR7
        ST      #0, *(EX_SMAX)
ac_m:
        LD      *AR2+, A
        ABS     A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        LD      A, B
        SUB     *(EX_SMAX), B
        BC      ac_m1, BLEQ
        STL     A, *(EX_SMAX)
ac_m1:
        BANZ    ac_m, *AR7-
        ST      #0, *(EX_SCAL)          ; scalauto = 4 - gsm_norm(smax << 16)
        LD      *(EX_SMAX), 16, A
        BC      ac_c, AEQ
        CALL    norm
        NEG     A
        ADD     #4, A
        STL     A, *(EX_SCAL)
        BC      ac_c, ALEQ
        SUB     #1, A                   ; s = GSM_MULT_R(s, 16384 >> (n - 1))
        STL     A, *(VX_SH)
        LD      #16384, A
        CALL    asr_v
        STL     A, *(EX_FAC)
        STM     #E_SO, AR2
        STM     #159, AR7
        LD      *(EX_FAC), T
ac_f:
        MPY     *AR2, A
        ADD     #4000h, A
        SFTA    A, -15
        STL     A, *AR2+
        BANZ    ac_f, *AR7-
ac_c:
        STM     #E_LACF, AR4            ; L_ACF[k] = 2 sum s[i] s[i - k]
        ST      #0, *(EX_K)
ac_k:
        LD      #E_SO, A
        ADD     *(EX_K), A
        STLM    A, AR2
        STM     #E_SO, AR3
        LD      #159, A
        SUB     *(EX_K), A
        STL     A, *(EX_TMP)
        LD      #0, A
        RPT     *(EX_TMP)
        MAC     *AR2+, *AR3+, A
        SFTA    A, 1
        STH     A, *AR4+
        STL     A, *AR4+
        LD      *(EX_K), B
        ADD     #1, B
        STL     B, *(EX_K)
        SUB     #9, B
        BC      ac_k, BLT
        LD      *(EX_SCAL), A           ; s <<= scalauto (word)
        BC      ac_r, ALEQ
        STL     A, *(VX_SH)
        STM     #E_SO, AR2
        STM     #159, AR7
ac_r1:
        LD      *AR2, A
        CALL    asl_v
        STL     A, *AR2+
        BANZ    ac_r1, *AR7-
ac_r:
        RET

; refl : Reflection_coefficients, E_LACF -> r in E_PAR[0..7]
refl:
        LD      *(E_LACF), 16, A
        OR      *(E_LACF + 1), A
        BC      rf_nz, ANEQ
        STM     #E_PAR, AR2
        RPTZ    A, #7
        STL     A, *AR2+
        RET
rf_nz:
        CALL    norm
        STL     A, *(VX_SH)
        STM     #E_LACF, AR2            ; P[i] = K[i] = ACF[i] = SASR(L_ACF[i] << temp, 16)
        STM     #E_P, AR3
        STM     #E_K, AR4
        STM     #8, AR7
rf_a:
        LD      *AR2+, 16, A
        OR      *AR2+, A
        CALL    asl_v
        SFTA    A, -16
        STL     A, *AR3+
        STL     A, *AR4+
        BANZ    rf_a, *AR7-
        STM     #E_PAR, AR5
        ST      #1, *(EX_I)             ; n
rf_n:
        LD      *(E_P + 1), A           ; temp = GSM_ABS(P[1])
        ABS     A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *(EX_NUM)
        LD      *(E_P), B               ; P[0] < temp : r[n..8] = 0
        STL     B, *(EX_DEN)
        SUB     A, B
        BC      rf_z, BLT
        CALL    gdiv                    ; r = gsm_div(temp, P[0]), - if P[1] > 0
        LD      *(E_P + 1), B
        BC      rf_p, BLEQ
        NEG     A
rf_p:
        STL     A, *AR5+
        STL     A, *(EX_RN)
        LD      *(EX_I), B
        SUB     #8, B
        BC      rf_ret, BEQ
        LD      *(EX_RN), T             ; P[0] = GSM_ADD(P[0], GSM_MULT_R(P[1], r))
        MPY     *(E_P + 1), A
        ADD     #4000h, A
        SFTA    A, -15
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), A
        ADD     *(E_P), A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *(E_P)
        STM     #E_P + 1, AR2
        STM     #E_K + 1, AR3
        LD      #7, A
        SUB     *(EX_I), A
        STLM    A, AR7
        NOP
        NOP
rf_m:
        MPY     *AR3, A                 ; P[m] = GSM_ADD(P[m + 1], GSM_MULT_R(K[m], r))
        ADD     #4000h, A
        SFTA    A, -15
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), A
        ADD     *AR2(1), A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR2
        MPY     *AR2(1), A              ; K[m] = GSM_ADD(K[m], GSM_MULT_R(P[m + 1], r))
        ADD     #4000h, A
        SFTA    A, -15
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), A
        ADD     *AR3, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR3+
        MAR     *AR2+
        BANZ    rf_m, *AR7-
        LD      *(EX_I), A
        ADD     #1, A
        STL     A, *(EX_I)
        B       rf_n
rf_z:
        LD      #0, A
rf_z1:
        STL     A, *AR5+
        NOP
        NOP
        LDM     AR5, B
        SUB     #E_PAR + 8, B
        BC      rf_z1, BLT
rf_ret:
        RET

; to_lar : Transformation_to_Log_Area_Ratios, E_PAR[0..7] in place
to_lar:
        STM     #E_PAR, AR2
        STM     #7, AR7
tl_l:
        LD      *AR2, A
        ABS     A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        LD      A, B
        SUB     #22118, B
        BC      tl_1, BGEQ
        SFTA    A, -1
        B       tl_s
tl_1:
        LD      A, B
        SUB     #31130, B
        BC      tl_2, BGEQ
        SUB     #11059, A
        B       tl_s
tl_2:
        SUB     #26112, A
        SFTA    A, 2
tl_s:
        LD      *AR2, B
        BC      tl_p, BGEQ
        NEG     A
tl_p:
        STL     A, *AR2+
        BANZ    tl_l, *AR7-
        RET

; quant : Quantization_and_coding, E_PAR[0..7] in place -> LARc
quant:
        STM     #E_PAR, AR2
        STM     #VT_LARQ, AR3
        STM     #7, AR7
qu_l:
        LD      *AR3, T                 ; temp = GSM_MULT(A, LAR)
        MPY     *AR2, A
        SFTA    A, -15
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), A            ; GSM_ADD(GSM_ADD(temp, B), 256)
        ADD     *AR3(1), A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        ADD     #256, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        SFTA    A, -9
        LD      A, B                    ; temp > MAC ? MAC - MIC : temp < MIC ? 0 : temp - MIC
        SUB     *AR3(2), B
        BC      qu_h, BGT
        LD      A, B
        SUB     *AR3(3), B
        BC      qu_b, BLT
        LD      B, A
        B       qu_s
qu_h:
        LD      *AR3(2), A
        SUB     *AR3(3), A
        B       qu_s
qu_b:
        LD      #0, A
qu_s:
        STL     A, *AR2+
        MAR     *+AR3(4)
        BANZ    qu_l, *AR7-
        RET

; sa_flt : Short_term_analysis_filtering, rp = D_LARP, u = E_U, *(VX_K) samples at *(VX_PS)
sa_flt:
        MVDM    *(VX_PS), AR4
        LD      *(VX_K), A
        SUB     #1, A
        STLM    A, AR7
        NOP
        NOP
        SSBX    FRCT                    ; 2 a b : GSM_MULT_R(a, b) = high word of 2 a b + 8000h
        SSBX    OVM                     ; 32-bit saturation = GSM_ADD on the high words
sa_k:
        LD      *AR4, 16, A             ; di = sav = *s ; A(15-0) = FFFFh (see sf_k)
        OR      #0FFFFh, A
        STH     A, *(EX_SAV)
        STM     #D_LARP, AR2
        STM     #E_U, AR3
        STM     #7, BRC
        RPTB    sa_fin - 1
        LD      *AR2+, T                ; rpi (never -32768 : LARp_to_rp)
        MPYA    B                       ; sav = GSM_ADD(ui, GSM_MULT_R(rpi, di))
        ADD     #1, 15, B
        ADD     *AR3, 16, B
        MAC     *AR3, A                 ; di = GSM_ADD(di, GSM_MULT_R(rpi, ui)) : FFFFh + 8001h = 8000h
        ADD     #-32767, A              ; of rounding (a saturation on the way gives the same word)
        OR      #0FFFFh, A
        MVKD    EX_SAV, *AR3+           ; u[i] = sav
        STH     B, *(EX_SAV)
sa_fin:
        STH     A, *AR4+                ; *s = di
        BANZ    sa_k, *AR7-
        RSBX    OVM
        RSBX    FRCT
        RET

; ltp_par : Calculation_of_the_LTP_parameters, d = *(EX_PD), dp = *(EX_PDP) -> Nc *AR5, bc *AR5(1)
ltp_par:
        MVDM    *(EX_PD), AR2           ; dmax
        STM     #39, AR7
        ST      #0, *(EX_SMAX)
lp_m:
        LD      *AR2+, A
        ABS     A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        LD      A, B
        SUB     *(EX_SMAX), B
        BC      lp_m1, BLEQ
        STL     A, *(EX_SMAX)
lp_m1:
        BANZ    lp_m, *AR7-
        LD      *(EX_SMAX), 16, A       ; temp = dmax ? gsm_norm(dmax << 16) : 0
        BC      lp_t, AEQ
        CALL    norm
lp_t:
        LD      A, B                    ; scal = temp > 6 ? 0 : 6 - temp
        SUB     #6, B
        BC      lp_s0, BGT
        NEG     A
        ADD     #6, A
        B       lp_s1
lp_s0:
        LD      #0, A
lp_s1:
        STL     A, *(EX_SCAL)
        STL     A, *(VX_SH)
        MVDM    *(EX_PD), AR2           ; wt[k] = SASR(d[k], scal)
        STM     #E_WT, AR3
        STM     #39, AR7
        NOP
lp_w:
        LD      *AR2+, A
        CALL    asr_v
        STL     A, *AR3+
        BANZ    lp_w, *AR7-
        ST      #0, *(EX_LMAX)          ; L_max = 0, Nc = 40
        ST      #0, *(EX_LMAX + 1)
        ST      #40, *(EX_NC)
        ST      #40, *(EX_LAM)
        LD      *(EX_PDP), A            ; dp[-40]
        SUB     #40, A
        STLM    A, AR4
        STM     #40, AR6                ; lambda
        STM     #80, AR7
        LD      #0, B                   ; B = L_max
lp_l:
        MVMM    AR4, AR3                ; L_result = sum wt[k] dp[k - lambda]
        STM     #E_WT, AR2
        RPTZ    A, #39
        MAC     *AR2+, *AR3+, A
        SUB     B, A                    ; L_result > L_max (strictly) : Nc = lambda, L_max = L_result
        BC      lp_n, ALEQ
        ADD     B, A
        LD      A, B
        MVMD    AR6, EX_NC
lp_n:
        MAR     *AR4-
        MAR     *AR6+
        BANZ    lp_l, *AR7-
        STH     B, *(EX_LMAX)
        STL     B, *(EX_LMAX + 1)
        LD      *(EX_NC), A
        STL     A, *AR5
        LD      #6, A                   ; L_max = (L_max << 1) >> (6 - scal)
        SUB     *(EX_SCAL), A
        STL     A, *(VX_SH)
        LD      *(EX_LMAX), 16, A
        OR      *(EX_LMAX + 1), A
        SFTA    A, 1
        CALL    asr_v
        STH     A, *(EX_LMAX)
        STL     A, *(EX_LMAX + 1)
        LD      *(EX_PDP), A            ; L_power = 2 sum SASR(dp[k - Nc], 3)^2
        SUB     *(EX_NC), A
        STLM    A, AR2
        STM     #39, AR7
        LD      #0, B
lp_p:
        LD      *AR2+, -3, A
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), T
        MAC     *(EX_TMP), B
        BANZ    lp_p, *AR7-
        SFTA    B, 1
        STH     B, *(EX_LPOW)
        STL     B, *(EX_LPOW + 1)
        LD      *(EX_LMAX), 16, A       ; L_max <= 0 : bc = 0
        OR      *(EX_LMAX + 1), A
        BC      lp_b0, ALEQ
        SUB     B, A                    ; L_max >= L_power : bc = 3
        BC      lp_b3, AGEQ
        LD      B, A                    ; temp = gsm_norm(L_power)
        CALL    norm
        STL     A, *(VX_SH)
        LD      *(EX_LMAX), 16, A       ; R = SASR(L_max << temp, 16)
        OR      *(EX_LMAX + 1), A
        CALL    asl_v
        SFTA    A, -16
        STL     A, *(EX_R)
        LD      *(EX_LPOW), 16, A       ; S = SASR(L_power << temp, 16)
        OR      *(EX_LPOW + 1), A
        CALL    asl_v
        SFTA    A, -16
        STL     A, *(EX_S)
        STM     #VT_DLB, AR2            ; bc = first of 0..2 with R <= gsm_mult(S, DLB[bc])
        LD      *(EX_S), T
        ST      #0, *(EX_K)
lp_g:
        MPY     *AR2+, A
        SFTA    A, -15
        SUB     *(EX_R), A
        BC      lp_bs, AGEQ
        LD      *(EX_K), A
        ADD     #1, A
        STL     A, *(EX_K)
        SUB     #3, A
        BC      lp_g, ALT
lp_bs:
        LD      *(EX_K), A
        STL     A, *AR5(1)
        RET
lp_b0:
        LD      #0, A
        STL     A, *AR5(1)
        RET
lp_b3:
        LD      #3, A
        STL     A, *AR5(1)
        RET

; ltp_ana : Long_term_analysis_filtering -> dpp at *(EX_PDP), e at E_E + 5
ltp_ana:
        LD      #VT_QLB, A
        ADD     *AR5(1), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, T                 ; bp
        LD      *(EX_PDP), A
        SUB     *AR5, A
        STLM    A, AR2                  ; dp[k - Nc]
        MVDM    *(EX_PD), AR3
        MVDM    *(EX_PDP), AR4
        STM     #E_E + 5, AR6
        STM     #39, AR7
la_k:
        MPY     *AR2+, A                ; dpp[k] = GSM_MULT_R(bp, dp[k - Nc])
        ADD     #4000h, A
        SFTA    A, -15
        STL     A, *AR4+
        STL     A, *(EX_TMP)
        LD      *AR3+, A                ; e[k] = GSM_SUB(d[k], dpp[k])
        SUB     *(EX_TMP), A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR6+
        BANZ    la_k, *AR7-
        RET

; rpe_enc : Gsm_RPE_Encoding, e = E_E + 5 -> Mc, xmaxc, xMc at AR5, e = ep
rpe_enc:
        STM     #E_X, AR4               ; Weighting_filter
        ST      #0, *(EX_K)
        STM     #39, AR7
we_k:
        LD      #E_E, A
        ADD     *(EX_K), A
        STLM    A, AR2
        STM     #VT_H, AR3
        LD      #4096, A
        RPT     #10
        MAC     *AR2+, *AR3+, A
        SFTA    A, -13
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR4+
        LD      *(EX_K), B
        ADD     #1, B
        STL     B, *(EX_K)
        BANZ    we_k, *AR7-
        ST      #0, *(EX_K)             ; RPE_grid_selection
        ST      #0, *(EX_I)
        LD      #-1, A
        STH     A, *(EX_EM)
        STL     A, *(EX_EM + 1)
gs_m:
        LD      #E_X, A
        ADD     *(EX_K), A
        STLM    A, AR2
        STM     #12, AR7
        LD      #0, B
        NOP
gs_i:
        LD      *AR2, -2, A
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), T
        MAC     *(EX_TMP), B
        MAR     *+AR2(3)
        BANZ    gs_i, *AR7-
        LD      *(EX_EM), 16, A
        OR      *(EX_EM + 1), A
        SUB     B, A
        BC      gs_n, AGEQ
        STH     B, *(EX_EM)
        STL     B, *(EX_EM + 1)
        LD      *(EX_K), A
        STL     A, *(EX_I)
gs_n:
        LD      *(EX_K), A
        ADD     #1, A
        STL     A, *(EX_K)
        SUB     #4, A
        BC      gs_m, ALT
        LD      *(EX_I), A
        STL     A, *AR5(2)              ; Mc
        LD      #E_X, A                 ; xM[i] = x[Mc + 3 i]
        ADD     *(EX_I), A
        STLM    A, AR2
        STM     #E_XM, AR3
        STM     #12, AR7
        NOP
gs_x:
        LD      *AR2, A
        STL     A, *AR3+
        MAR     *+AR2(3)
        BANZ    gs_x, *AR7-
        STM     #E_XM, AR2              ; APCM_quantization : xmax
        STM     #12, AR7
        ST      #0, *(EX_XMAX)
aq_m:
        LD      *AR2+, A
        ABS     A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        LD      A, B
        SUB     *(EX_XMAX), B
        BC      aq_m1, BLEQ
        STL     A, *(EX_XMAX)
aq_m1:
        BANZ    aq_m, *AR7-
        ST      #0, *(EX_EXP)           ; exp
        LD      *(EX_XMAX), -9, A
        STM     #5, AR7
aq_e:
        BC      aq_e1, ALEQ
        LD      *(EX_EXP), B
        ADD     #1, B
        STL     B, *(EX_EXP)
        SFTA    A, -1
        BANZ    aq_e, *AR7-
aq_e1:
        LD      *(EX_EXP), A            ; xmaxc = gsm_add(SASR(xmax, exp + 5), exp << 3)
        ADD     #5, A
        STL     A, *(VX_SH)
        LD      *(EX_XMAX), A
        CALL    asr_v
        ADD     *(EX_EXP), 3, A
        SSBX    OVM                     ; sat16 inline : A << 16 saturated at 32 bits, then back
        SFTA    A, 15                   ; (SFTA shifts at most 15)
        SFTA    A, 1
        SFTA    A, -16
        RSBX    OVM
        STL     A, *AR5(3)
        CALL    xm_em
        LD      #6, A                   ; temp1 = 6 - exp, temp2 = NRFAC[mant]
        SUB     *(VX_EXP), A
        STL     A, *(VX_SH)
        LD      #VT_NRFAC, A
        ADD     *(VX_MANT), A
        STLM    A, AR2
        NOP
        NOP
        LD      *AR2, T
        STM     #E_XM, AR2
        LDM     AR5, A
        ADD     #4, A
        STLM    A, AR3
        STM     #12, AR7
        NOP
aq_q:
        LD      *AR2+, A                ; xMc = SASR(GSM_MULT(xM << temp1, temp2), 12) + 4
        CALL    asl_v
        STL     A, *(EX_TMP)
        MPY     *(EX_TMP), A
        SFTA    A, -15
        STL     A, *(EX_TMP)
        LD      *(EX_TMP), -12, A
        ADD     #4, A
        STL     A, *AR3+
        BANZ    aq_q, *AR7-
        CALL    rpe_dec                 ; APCM_inverse_quantization, RPE_grid_positioning
        STM     #D_ERP, AR2
        STM     #E_E + 5, AR3
        NOP
        RPT     #39
        MVDD    *AR2+, *AR3+
        RET

; =============================================================================================
; l1phy speech path : the microphone and the loudspeaker through the voice port, coded here.
;
; it_vsp (IT 20, one sample at 8 kHz) : DRR -> microphone ring, loudspeaker ring -> DXR (0 when
; empty). Interrupts the IDLE loop (the frame work runs in it_trame, interrupts masked).
it_vsp:
        PSHM    ST0
        PSHM    ST1
        PSHM    AL
        PSHM    AH
        PSHM    AG
        PSHM    AR2
        LD      *(V_ULW), A
        AND     #1FFh, A
        ADD     #V_ANU, A
        STLM    A, AR2
        LD      *(V_ULW), A
        ADD     #1, A
        STL     A, *(V_ULW)
        LD      *(VSP_DRR), A
        STL     A, *AR2
        LD      *(V_DLR), A
        SUB     *(V_DLW), A
        BC      iv_vide, AEQ
        LD      *(V_DLR), A
        AND     #1FFh, A
        ADD     #V_AND, A
        STLM    A, AR2
        LD      *(V_DLR), A
        ADD     #1, A
        STL     A, *(V_DLR)
        LD      *AR2, A
        STL     A, *(VSP_DXR)
        B       iv_fin
iv_vide:
        ST      #0, *(VSP_DXR)
iv_fin:
        POPM    AR2
        POPM    AG
        POPM    AH
        POPM    AL
        POPM    ST1
        POPM    ST0
        RETE

; voc_ul : the last 160 microphone samples coded (fr_enc) into TCH_ENC (17 words, TI order :
; d(0..181), 4 zeros, d(182..259)). Out : AR2 = TCH_ENC, for parole_ul. The read point follows
; the ring 160 by 160 ; it is set back 224 behind the writer (64 samples of margin) when it
; falls under 160 or over 416 behind.
voc_ul:
        PSHM    ST1
        PSHM    AR3
        PSHM    AR4
        PSHM    AR7
        SSBX    SXM
        LD      *(V_ULW), A
        SUB     *(V_ULR), A
        AND     #0FFFFh, A
        SUB     #160, A
        BC      vu_rs, ALT
        SUB     #256, A
        BC      vu_ok, ALEQ
vu_rs:
        LD      *(V_ULW), A
        SUB     #224, A
        STL     A, *(V_ULR)
vu_ok:
        LD      *(V_ULR), A
        STL     A, *(VX_IDX)
        STM     #E_SIN, AR4
        STM     #159, AR7
vu_c:
        LD      *(VX_IDX), A
        AND     #1FFh, A
        ADD     #V_ANU, A
        STLM    A, AR3
        LD      *(VX_IDX), A
        ADD     #1, A
        STL     A, *(VX_IDX)
        LD      *AR3, A
        STL     A, *AR4+
        BANZ    vu_c, *AR7-
        LD      *(VX_IDX), A
        STL     A, *(V_ULR)
        CALL    fr_enc
        STM     #TCH_ENC, AR2           ; E_PAR -> d(i) -> TI bits
        RPTZ    A, #16
        STL     A, *AR2+
        STM     #VT_D2P, AR3
        STM     #TCH_ENC, AR4
        ST      #8000h, *(VX_MSK)
        STM     #181, AR7
vu_b1:
        CALL    vu_bit
        BANZ    vu_b1, *AR7-
        CALL    vu_pas                  ; the 4 empty positions 182..185
        CALL    vu_pas
        CALL    vu_pas
        CALL    vu_pas
        STM     #77, AR7
vu_b2:
        CALL    vu_bit
        BANZ    vu_b2, *AR7-
        POPM    AR7
        POPM    AR4
        POPM    AR3
        POPM    ST1
        STM     #TCH_ENC, AR2
        RET
vu_bit:                                 ; *AR4 |= mask if bit b of E_PAR[p], *AR3+ = p * 16 + b
        LD      *AR3, -4, A
        AND     #0FFFh, A
        ADD     #E_PAR, A
        STLM    A, AR2
        LD      *AR3+, A
        AND     #15, A
        STL     A, *(VX_SH)
        LD      *AR2, A
        CALL    asr_v
        AND     #1, A
        BC      vu_pas, AEQ
        LD      *(VX_MSK), A
        OR      *AR4, A
        STL     A, *AR4
vu_pas:                                 ; next TI bit
        LD      *(VX_MSK), A
        AND     #0FFFFh, A
        SFTL    A, -1
        STL     A, *(VX_MSK)
        BC      vp_r, ANEQ
        ST      #8000h, *(VX_MSK)
        MAR     *AR4+
vp_r:
        RET

; voc_dl : the downlink frame of parole_dl (d(0..259) in TCH_D_DL, CRC in V_CRC) decoded
; (fr_dec) into the loudspeaker ring. Bad frame : the previous frame again once, then silence
; (06.11 substitution, simplified). voc_fac : a block stolen by FACCH, a bad frame.
; B_MUTE_VOCODEC_DL : silence.
voc_fac:
        PSHM    ST1
        PSHM    AR0
        PSHM    AR2
        PSHM    AR3
        PSHM    AR4
        PSHM    AR7
        PSHM    T
        SSBX    SXM
        B       vd_bfi
voc_dl:
        PSHM    ST1
        PSHM    AR0
        PSHM    AR2
        PSHM    AR3
        PSHM    AR4
        PSHM    AR7
        PSHM    T
        SSBX    SXM
        LD      *(V_CRC), A
        AND     #0040h, A
        BC      vd_bfi, ANEQ
        ST      #0, *(V_BFI)
        STM     #D_PAR, AR2             ; d(i) -> E_PAR[p] bit b
        RPTZ    A, #75
        STL     A, *AR2+
        STM     #VT_D2P, AR3
        STM     #TCH_D_DL, AR4
        STM     #259, AR7
vd_b:
        LD      *AR3, -4, A
        AND     #0FFFh, A
        ADD     #D_PAR, A
        STLM    A, AR2
        LD      *AR3+, A
        AND     #15, A
        STL     A, *(VX_SH)
        LD      *AR4+, A
        AND     #1, A
        BC      vd_b0, AEQ
        CALL    asl_v
        OR      *AR2, A
        STL     A, *AR2
vd_b0:
        BANZ    vd_b, *AR7-
        B       vd_dec
vd_bfi:
        LD      *(V_BFI), A
        ADD     #1, A
        STL     A, *(V_BFI)
        SUB     #1, A
        BC      vd_sil, ANEQ
vd_dec:
        LD      *(NDB_TCH_MODE), A
        AND     #B_MUTE_DL, A
        BC      vd_sil, ANEQ
        CALL    fr_dec
        B       vd_push
vd_sil:
        STM     #D_S, AR2
        RPTZ    A, #159
        STL     A, *AR2+
vd_push:                                ; D_S -> ring, 32 to 320 samples ahead of the reader
        SSBX    INTM
        LD      *(V_DLW), A
        SUB     *(V_DLR), A
        AND     #0FFFFh, A
        SUB     #320, A
        BC      vd_p1, ALEQ
        LD      *(V_DLW), A             ; too far ahead : keep 64
        SUB     #64, A
        STL     A, *(V_DLR)
vd_p1:
        LD      *(V_DLW), A
        SUB     *(V_DLR), A
        AND     #0FFFFh, A
        SUB     #32, A
        BC      vd_p2, AGEQ
        STM     #D_S, AR3               ; too close : 64 zeros first (start, after a hole)
        STM     #63, AR7
        CALL    vd_zero
vd_p2:
        STM     #D_S, AR3
        STM     #159, AR7
        CALL    vd_mot
        RSBX    INTM
        POPM    T
        POPM    AR7
        POPM    AR4
        POPM    AR3
        POPM    AR2
        POPM    AR0
        POPM    ST1
        RET
vd_zero:
        LD      *(V_DLW), A
        AND     #1FFh, A
        ADD     #V_AND, A
        STLM    A, AR2
        LD      *(V_DLW), A
        ADD     #1, A
        STL     A, *(V_DLW)
        ST      #0, *AR2
        BANZ    vd_zero, *AR7-
        RET
vd_mot:
        LD      *(V_DLW), A
        AND     #1FFh, A
        ADD     #V_AND, A
        STLM    A, AR2
        LD      *(V_DLW), A
        ADD     #1, A
        STL     A, *(V_DLW)
        LD      *AR3+, A
        STL     A, *AR2
        BANZ    vd_mot, *AR7-
        RET


; tables (libgsm table.c), copied to VT_FAC.. by voc_init
tab_voc:
        .word   18431, 20479, 22527, 24575, 26623, 28671, 30719, 32767     ; FAC (4.6)
        .word   3277, 11469, 21299, 32767                                  ; QLB (4.3b)
        .word   0, -32, 13107                   ; LAR 1 : B x 2, MIC, INVA (4.1, 4.2)
        .word   0, -32, 13107
        .word   4096, -16, 13107
        .word   -5120, -16, 13107
        .word   188, -8, 19223
        .word   -3584, -8, 17476
        .word   -682, -4, 31454
        .word   -2288, -4, 29708
        .word   29128, 26215, 23832, 21846, 20165, 18725, 17476, 16384     ; NRFAC (4.5)
        .word   6554, 16384, 26214, 32767                                  ; DLB (4.3a)
        .word   -134, -374, 0, 2054, 5741, 8192, 5741, 2054, 0, -374, -134 ; H (4.4)
        .word   20480, 0, 31, -32               ; LAR 1 : A, B, MAC, MIC (4.1)
        .word   20480, 0, 31, -32
        .word   20480, 2048, 15, -16
        .word   20480, -2560, 15, -16
        .word   13964, 94, 7, -8
        .word   15360, -1792, 7, -8
        .word   8534, -341, 3, -4
        .word   9036, -1144, 3, -4

; tab_d2p : d(i) (05.03 order, TI stream) -> parameter p, bit b : p * 16 + b
; (canonical bit gsm610_bitorder[i], libosmocodec)
tab_d2p:
        .word   5, 181, 453, 725, 997, 4, 21, 36, 3, 20, 35, 52, 134
        .word   406, 678, 950, 180, 452, 724, 996, 19, 67, 83, 133, 405, 677
        .word   949, 132, 404, 676, 948, 131, 403, 675, 947, 130, 402, 674, 946
        .word   179, 451, 723, 995, 2, 51, 98, 129, 401, 673, 945, 66, 82
        .word   145, 417, 689, 961, 128, 400, 672, 944, 161, 433, 705, 977, 1
        .word   18, 34, 114, 50, 65, 97, 144, 416, 688, 960, 178, 450, 722
        .word   994, 194, 210, 226, 242, 258, 274, 290, 306, 322, 338, 354, 370
        .word   386, 466, 482, 498, 514, 530, 546, 562, 578, 594, 610, 626, 642
        .word   658, 738, 754, 770, 786, 802, 818, 834, 850, 866, 882, 898, 914
        .word   930, 1010, 1026, 1042, 1058, 1074, 1090, 1106, 1122, 1138, 1154, 1170, 1186
        .word   1202, 160, 432, 704, 976, 177, 449, 721, 993, 193, 209, 225, 241
        .word   257, 273, 289, 305, 321, 337, 353, 369, 385, 465, 481, 497, 513
        .word   529, 545, 561, 577, 593, 609, 625, 641, 657, 737, 753, 769, 785
        .word   801, 817, 833, 849, 865, 881, 897, 913, 929, 1009, 1025, 1041, 1057
        .word   1073, 1089, 1105, 1121, 1137, 1153, 1169, 1185, 1201, 0, 17, 33, 81
        .word   96, 113, 112, 32, 49, 48, 64, 176, 448, 720, 992, 192, 208
        .word   224, 240, 256, 272, 288, 304, 320, 336, 352, 368, 384, 464, 480
        .word   496, 512, 528, 544, 560, 576, 592, 608, 624, 640, 656, 736, 752
        .word   768, 784, 800, 816, 832, 848, 864, 880, 896, 912, 928, 1008, 1024
        .word   1040, 1056, 1072, 1088, 1104, 1120, 1136, 1152, 1168, 1184, 1200, 16, 80
