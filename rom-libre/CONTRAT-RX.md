# Reception: what the ROM must program and write

Recorded on 2026-12-09 by tracing the PORTW and PORTR of the TI ROM (3606) during the `fb0`,
`sb` and `nb` tests of `dsp_tester`. The registers are those of CAL207, ch. 11 and 12.

## Inputs: RIF and DMA2 (RX channel), DSP side

| Port | Value | PC (TI ROM) | Role |
|---|---|---|---|
| F800 | 6666 | b369 | initialization |
| FA00 | 0380 | b375 | DSP INTH |
| F801 | 01FF | b398 | initialization |
| FC20 | 7002 | b3ba | DMA2_RAD: RHEA address of the RX RIF |
| FC22 | 0002 | b3c0 | DMA2_RDPTH (bytes) |
| 0003 | 3920 / 3922, 3CA0 / 3CA2 | a67b, a681 | RIF SPCR: RRST in two writes (§12.6) |
| FC24 | 099C | a5e8 | DMA2_AAD (bytes in the API): data at DSP 0x0CCE |
| FC26 | FB 00C0, SB 02FC, NB 025C | a5ef | DMA2_ALGTH (bytes): FB 96 words per page, SB 191 complex samples, NB 151 |
| FC28 | FB 04A9; SB and NB 04AD, then 05BE | a5f6, a646 | DMA2_CTRL: ENABLE, MAS, IRQ_MODE, DIRECTION; +ONE_SHOT (bit 2) for SB and NB |
| 0003 | 5922 / 7922 / 5D22 | a626, a634, b59d | SPCR: reception opened |
| 0002 | 0179, 017B | b572, b579 | RIF register 2 |
| F900 | 0 / 2 / 4 | everywhere | API control (calypso_xio.c) |

The end of transfer raises INT10n, vector 30, bit 14 of the IMR. The I/Q samples (16-bit
integers, I then Q) are then at 0x0CCE.

## Outputs (API, DSP data words)

| Word | Address | Written by |
|---|---|---|
| d_fb_det | 0x08F8 | FB: 1 if the FCCH is found |
| a_sync_demod: TOA, PM, ANGLE, SNR | 0x08FA..0x08FD | FB and SB |
| a_sch[5] | R page + 15..19 | SB: a_sch[0] CRC bit, a_sch[3..4] decoded SCH |
| a_cd[15] | NDB | NB (ALLC 24): header, then 23 bytes with the FIRE check |
| a_serv_demod[4], a_pm[3] | R page + 8..14 | NB, PM |

## Planned order of work

1. **FB.** Program DMA2 and the RIF as above. Detect the FCCH tone, a rotation of +π/2 per
   symbol, with the correlation z[n]·conj(z[n−1]). Write d_fb_det, the TOA and the angle.
2. **SB.** Differential demodulation (GMSK ≈ MSK), search for the 64-bit extended training
   sequence, hard-decision Viterbi on the code (78 → 39 bits), 10-bit CRC, then a_sch.
3. **NB.** Demodulation, 2 × 57 bits, deinterleaving over 4 bursts, Viterbi (456 → 228),
   FIRE, then a_cd.

## Status (2026-12-09)

- **FB**: done. The TOA returned follows the TI ROM convention: 18 symbols before the nominal
  position (8755 = 7 × 1250 + 5 on the bench). The firmware derives the SB frame from it by a
  truncated division (`prim_fbsb.c`); with the nominal position it aims one frame too late.
- **SB**: done. `sb` 20/20, `fbsb` (FB0, FB1, SB) passes. Differential demodulation was tried
  first and measured as not enough on the bench's waveform (24 % bit errors with its three-tap
  filter). From that measurement, the free ROM's design choice: estimate the channel on the
  training sequence (4 taps) and equalize with an 8-state Viterbi, then decode the
  convolutional code and check the CRC. This is the textbook GSM receiver, not a description of
  the TI ROM's internals, which were not studied for it.
  - SPCR: 3920h then 5922h. 7922h masks the DMA (bit 13): written before the transfer, the
    window arrives empty.
  - Page: DMA2_CTRL toggles CURRENT_PAGE (bit 4) at the end of the transfer; read back as 1 in
    the IT, the window is in page 0.
  - Cost: 116,061 cycles at most in one frame, against 27,650 for the TI ROM, i.e. 24 % of the
    480,000 budget (`dsp_tester --cycles`, `sb`). The SB variables share one DP page with the
    path metrics and are read by direct addressing; the expected values through AR3.
  - Not measured: ANGLE (0), SNR (4000h), PM (not calibrated). TOA within 2 symbols.
- **NB**: done (downlink tasks 17 to 27, tested with ALLC 24). Window of 151 samples,
  correlation on the 16 central symbols of the training sequence (TSC of `d_ctrl_system`),
  4-tap channel, 8-state Viterbi equalizer per half-burst, 2 × 57 **decided** bits (no soft
  value), deinterleaving, code Viterbi unrolled into butterflies, FIRE, `a_cd` (`[0]` 8000h or
  8040h, `[2]` corrected coded bits, `[3..14]` the 23 bytes).
  - `nb` 8/8, `rx-xcch` 200/200, window offset 0 to 6 samples: 8/8.
  - TOA = channel index + 3: equal to the TI ROM's (start of the burst + 2) for an offset of
    1 to 6; at 0 the free ROM returns 3, the TI ROM 2.
  - Under noise (`rx-bruit`, correct blocks out of 100): 4.9 dB 88 against 98 for TI, 3.0 dB 21
    against 57. This is the price of hard decisions; soft values are still to be done.
  - Cost: 156,489 cycles at most (frame of the 4th burst), budget 480,000.
  - PM not calibrated; ANGLE 0 and SNR 4000h, not measured.
- **Since then**: TCH/F (FACCH/F, SACCH/T, FR speech both ways, stealing flags read), A5/1 and
  A5/2 deciphering and ciphering, and the FR vocoder (`vocodeur.s`) are done; see `rom.s` and
  `tests/COUVERTURE.md`. The other downlink tasks (NP, DDL, ADL...) are untested.

The `fb0`, `sb` and `nb` tests run without noise. `rx-bruit` measures the loss of hard
decisions against the TI ROM, output against output.
