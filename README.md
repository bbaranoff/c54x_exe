# c54x_exe — the Calypso DSP, run as a native process

> **40C3:** this repository is part of the talk *Emulating the Baseband* (40th Chaos Communication Congress, Hamburg). Fahrplan link to come.

`c54x_exe` runs the **original TI mask ROM of the TMS320C54x DSP** found in
Calypso GSM basebands (the chips behind OsmocomBB's Motorola C1xx targets), on
a C54x core emulator, as a plain Linux process. It can run alone, replaying
recorded bursts in milliseconds, or serve as the DSP of a full phone: the
unmodified OsmocomBB layer 1 firmware runs under QEMU and talks to this process
through the real shared API RAM, frame by frame, exactly as the ARM talks to
the DSP on silicon. No radio, no SDR, no license anywhere in the chain.

What works: cell selection, location update, SMS in both directions,
mobile-originated and mobile-terminated voice calls with A5/1, speech audible
both ways. All downlink channel decoding is done by the ROM, and the uplink
SDCCH/SACCH bursts sent to the BTS are the ROM's own coded bursts (bit-exact
with GSM 05.03). The bench's coverage step prints, per signal-processing step,
whether the run did it in the ROM or on the host (`/opt/GSM/tests/modules/99-couverture.sh`).

## The free ROM (`rom-libre/`)

A free ROM for the Calypso DSP, written from the GSM specs and libgsm, interoperable with the
firmware through an interface contract recovered by tracing the TI ROM's I/O, and tested against
its outputs.

- **Written from the specs:** the signal processing follows GSM 05.02 / 05.03 / 06.10, and the
  FR vocoder (`rom-libre/vocodeur.s`) is a bit-exact port of libgsm 1.0.22.
- **Data calls (CSD):** TCH/F9.6 (GSM 05.03 3.3), both ways, with the FACCH/F stealing its bits:
  the 240-bit blocks of a_du_1 / a_dd_0. `dsp_tester` checks it against `gsm0503_tch_fr96_encode`
  (`tx-tch-f96`, `tx-f96-facch`, `rx-tch-f96`, `rx-f96-a5`). 4.8 and 2.4 are not there.
- **TI's firmware (Magnetite) on the free ROM: registers and calls (20 Dec 2026).** Three things
  were missing. The loader takes TI's start sequence (the patch blocks the firmware downloads for
  TI's ROM are acknowledged and not copied, the start is always the ROM's own), and `c54x_exe` no
  longer jumps to TI's loader (`0xb410`) when the ROM is not TI's. And at each frame the ROM gives
  back, in the R page, two words of the W page as TI's does: `d_debug`, the frame stamp TI's L1
  compares with its own count, and `d_task_md`, without which the emulator did not fill the
  powers beyond `a_pm[2]` while the L1 asks 8 per frame to scan the band. 100 stamps that differ
  or 100 powers at zero and the L1 declares the DSP lost and resets it (« L1 recovery »): that was
  the reset every 174 frames, for ever, on « Searching ». Checked on the bench in A5/1: location
  update, a call to an Asterisk echo (52 s), released by the phone, back to idle on the cell. One
  recovery round (two resets) still follows the end of a call; the phone finds the cell again.
  The bench keeps TI's ROM for a Magnetite by default (`DSPCON_ROM_TI`): to try this one,
  `DSPCON_ROM_TI=/opt/GSM/c54x_exe/rom-libre/images`.
- **The interface contract:** port values, output layout and timing conventions, which the ARM
  firmware depends on. It was observed by tracing the inputs and outputs of the TI ROM in the
  emulator (`rom-libre/CONTRAT-RX.md`), and the API layout comes from OsmocomBB's `dsp_api.h`.
- **Tested against TI's outputs, not its instructions:** `dsp_tester` gives the same inputs to both
  ROMs and compares what they write. No TI code is copied or translated.

This is interoperability work, not a strict two-team clean room. The two halves of the project
differ here:

- **The emulator** (the C54x core and the Calypso peripherals) was built entirely against the TI
  ROM: disassembled, traced and run until it behaved as on silicon.
- **The free ROM's source** was not: it is written from the specs and libgsm, and the TI ROM
  only enters as the I/O contract it must honour and the outputs it is tested against.

## Known issues

- The ROM flags some downlink speech frames as bad (BFI): 144 of 3,800 in the verdict run of 8 Nov 2026 (`[a_dd] ... seen=3800 ko=0 bfi=144`); speech is intelligible.
- SACCH/8 downlink often fails its FIRE check.
- The SB window is armed rarely enough that synchronisation takes a few tries.
- Real-time margin in TCH is thin (about 4.2 to 4.6 ms of DSP work per 4.62 ms frame).
- Magnetite (TI firmware): the DSP used to derail on some calls at the start of the TCH (the phone froze, the DSP
  log said `[deraille]`). Fixed on 20 Dec 2026 (`montant.c`, `vocodeur_off`). The ROM initialises its FR speech
  encoder (`1:c052`) once per TCH, on a request raised at the first frame (bit 0 of `[3fbf]`, `0:bcd3`). A frame
  with `B_VOCODER_ON` clear consumes the request without initialising anything (`0:e68d`); a later frame with the
  bit set then runs the encoder (`1:e10f`) on pointers left at 0, which writes over ST0, ST1 and IMR, loads a
  block-repeat count of `0xf407` at `1:e20a` and overwrites the stack. The bridge clears the bit (voice by the
  host) but did it on one API page and after the DSP had read it, so the ROM saw the bit come and go. It is now
  cleared on both pages and again just before the frame interrupt. The real phone never flips the bit, hence no
  derail there. `dsp_tester tx-voc` with `DSP_TESTER_VOC=2` (the bit one frame in two) reproduces it on TI's ROM.
- Magnetite as another phone of the bench (`interface instance N`), under A5: its ASSIGNMENT COMMAND is
  ciphered for the bridge, which codes its TCH. `montant.c` reads it deciphered (`a_cd`) and writes the
  timeslot to `/dev/shm/calypso_tch_firmware` when the firmware posts its first TCH task (seq, tn, tsc;
  tn 0 when it leaves the TCH). Checked on 20 Dec 2026: a call to an Asterisk echo, 84 s, released by the phone.
  - Still open: `tx-voc` with `DSP_TESTER_VOC_MIC=1` (vocoder on all the time, samples on the voice port) derails
    early (around instruction 4.7 M) on TI's ROM (`DSP executing 0x0000 at pc=237f`); not diagnosed, and not a path the bench
    uses (the Magnetite runs with the vocoder off and no voice port).
  - Tools: `[deraille]` and `[ctrl-tch]` in the DSP log; `CALYPSO_C54X_ESPION`, `CALYPSO_C54X_ESPION_MEM` and
    `CALYPSO_C54X_GUET` (qosmo, `c54x_exec.c`) print registers, data words and who changes a data word.
    `CALYPSO_PONT_PAGES=<n>` (`montant.c`) prints, for the n first frames where the ARM posts a page, what it
    asks (tasks, `d_debug`, AFC) and what the two R pages hold (`d_task_md`, `d_debug`, `a_serv_demod`, `a_pm`).
- Magnetite: a short noise in the speaker at the very start of a call; not
  diagnosed.

## Architecture

```
 osmo-bts-trx ── TRXD (UDP 5700-5702) ──▶ pont_dsp.py ── UDP 6702 ──▶ c54x_exe
 + Osmocom core                            (osmo-operator)             │  BSP: bits → GMSK I/Q
                                                                       │  C54x core + TI mask ROM
                                                                       │  API RAM  (/dev/shm/calypso_api_ram)
                                                                       │  lockstep (/tmp/calypso_dsp.sock)
                                                                       ▼
                        osmocon ◀── serial ── qosmo (QEMU, Calypso machine, CALYPSO_DSP_EXTERN=1)
                           │                    └─ OsmocomBB layer1.highram, unmodified
                        mobile (OsmocomBB layer 2/3)
```

- **Downlink**: bursts leave the BTS as bits, the bridge forwards them, the BSP
  turns them into GMSK samples, and the ROM does what it does on a phone: FCCH/SCH
  detection, BCCH, TCH/F decoding, A5.
- **ARM ↔ DSP**: the ROM's API RAM window is memory-mapped and shared with QEMU.
  Both sides advance one TDMA frame at a time over a Unix socket; the per-frame
  sequence mirrors `calypso_tdma_tick()` of the in-QEMU DSP, so any divergence
  is localised (`src/pont.c`).
- **Uplink**: the ARM posts its blocks in the API RAM; `src/montant.c` scans it
  once per frame and publishes RACH, SDCCH, SACCH, FACCH and speech (TI format →
  FR) to `/dev/shm`. **SDCCH and SACCH-on-SDCCH are channel-coded by the ROM**:
  `src/pont.c` (`tx_rom_publier`) picks up each burst the ROM emits in
  `data[0x3f8a]` and publishes the 4 bursts of a block to
  `/dev/shm/calypso_xcch_ul_rom`; the bridge sends them (after checking they
  decode to the block, undoing the ROM's A5 XOR and re-ciphering at the air frame
  number). RACH, FACCH, SACCH on TCH, uplink speech and uplink A5 are still done
  by the bridge. `MONTANT_ROM_UL=0` (here) or `PONT_UL_ROM=0` (bridge) go back to
  host coding.
- Every deliberate departure from silicon behaviour is an environment variable,
  listed at startup (`hacks_actifs()` in `src/pont.c`).

## Packages (.deb, Ubuntu 24.04)

`c54x-exe` in the apt repository of c54x.org (see [osmo-ppa](https://github.com/bbaranoff/osmo-ppa) for the
key and the source line): `c54x_exe`, `dspcon` and the images of the free ROM
(`/opt/GSM/c54x_exe/rom-libre/images`). TI's mask ROM is never in a package: `dspcon --dl-rom-web`
fetches FreeCalypso's dump and converts it into `~/.cache/dspcon/rom`, or by hand:

    curl -fLO https://www.freecalypso.org/pub/GSM/Calypso/dsp-rom-3606-dump.txt
    dspcon --rom dsp-rom-3606-dump.txt        # calypso_dsp.*.bin into ~/.cache/dspcon/rom (or -r DIR)

No Osmocom equivalent (Osmocom has no C54x DSP emulator). The `c54x-exe-norom` package of the
osmo-operator release of April 2026 is obsolete.

## Building

The C54x core, the Calypso peripherals and the DSP glue live in
[qosmo](https://github.com/bbaranoff/qosmo) (`hw/arm/calypso/l1-dsp/`) and are
compiled from there — nothing is copied into this tree, on purpose.

```bash
# needs: qosmo checked out (default /opt/GSM/qosmo), libosmocore + libosmocoding, gcc
make                      # QOSMO=/path/to/qosmo make
./c54x_exe --trames 200   # the ROM alone, no ARM: does it boot, what does it write?
./c54x_exe --help
```

`make` also builds the Harvard shell’s GNU binutils for `tic54x-coff`:
`build-tic54x/gas/as-new` and `build-tic54x/binutils/objdump`. The first build
uses `curl`, `xz` and the host C toolchain to fetch, verify and build the
pinned binutils release. Run `make tic54x-tools` to build just those tools.

### harvard.sh: a shell on the running DSP

With the bench of `osmo-all` running, `./harvard.sh` opens a shell on its live
`c54x_exe --arm`, organised like pySim-shell. It reads the registers and both
memories in the process itself (`/proc/<pid>/mem`), without stopping it. The
bench runs as root, so the shell restarts itself under `sudo`.

```bash
./harvard.sh                         # interactive: help, TAB, history, colours
./harvard.sh dsp                     # one command
./harvard.sh -e 'select P it_trame' -e 'disasm'
./harvard.sh --script trame          # a script of harvard/scripts/
./harvard.sh asm 'LD #0x1234, A'     # the offline side needs no DSP
./demo.sh --lecture                  # the demo that only reads
./harvard.sh rainbow 5               # the DSP forces the steps of the mobile: a rainbow in its log
./harvard.sh rainbow 5 c0ffee40c3   # the same, the absurd blocks filled with another signature
./harvard.sh rainbow random 40       # 40 orders drawn at random, idle or during a call
./harvard.sh rainbow call random 40  # calls 600 first if there is no call: fake SMS, calls, USSD from 1337...
./harvard.sh rainbow list            # all the orders
./demo.sh --asciinema demo.cast      # everything (call, pause, forged LAC), recorded
```

`help` lists the commands by category; those of *Live DSP: control*, `update`,
`patch`, `api_write` and `ombre` change the running bench. The code: `harvard/vif.py`
(the live process), `harvard/shell.py` (registry, help, scripts),
`harvard/commandes/` (one module per command set: a function with
`@commande(name, category, usage)`), `harvard/scripts/*.harvard` (one command per
line, `$1`, `${1:-default}`) and `harvard/coquille.sh` (the offline steps).
It needs `gdb`, python3 and a `c54x_exe` built with debug symbols.

The ROM images (`rom/calypso_dsp.*.bin`) are dumps of the TI mask ROM at their
silicon addresses (`src/main.c`, `ROMS[]`).

## Running a phone

`make install` puts `dspcon` and `c54x_exe` in `/usr/local/bin` (links to this
tree; `make uninstall` removes them). `dspcon` prints its role in yellow at start.

```bash
dspcon                # the DSP on the mask ROM, served to QEMU (qosmocon)
```

`dspcon` and `qosmocon` start in any order and can come and go: when QEMU
connects (`ARM connected`) the firmware reboots with the DSP; when QEMU leaves
the DSP waits for the next one; when the DSP leaves QEMU reboots the firmware
without it (see qosmo's README, « Hot plug »).

```bash
./run.sh              # DSP + QEMU + osmocon + mobile, in order; logs in /tmp/c54x-pont/
PONT=1 ./run.sh       # + the TRX bridge, against a running osmo-bts-trx / core network
./run.sh --status | --logs | --stop
```

Process-by-process launch, expected log lines and checks:
[`LAUNCH.md`](LAUNCH.md). The bridge and the air are in the `interface` repository
(`interface`), the network in the `operator` repository (`operator`);
osmo-operator orchestrates the whole bench.

## Benches and tools

| what | where |
|---|---|
| Replay the ROM alone on a recorded FB/SB acquisition, deterministic, no QEMU | `./c54x_exe --rejouer`, `src/rejouer.c` |
| Replay a recorded dedicated-channel session (TCH) through the ROM | `tools/rejeu_banc.c` |
| C54x instruction-level tests (the bugs they caught are listed in the source) | `tools/isa_test.c`, `tools/isa_tests.txt` |
| Bit-by-bit comparison: what the ROM decodes vs. libosmocoding on the same bursts | `tools/comparer_parole.py` |
| CCH interleaving reference vectors | `tools/cch_ref/` |
| Trace levels of the core, `-v` … `-vvvvvv` | `src/verbosite.c` |
| Several DSPs at once, one process per CPU core: `./c54x_exe --plan FILE [--coeurs N] [--sortie DIR] [--delai S]`, one job per line (`VAR=val … --rejouer …`); `balayage.sh` runs its grid this way (`COEURS=N`); `osmo-operator/start.sh` uses it by default (`--multithreading`) | `src/multi.c` |

## Repository layout

```
src/        main.c (ROM loading, CLI), pont.c (ARM/DSP bridge, per-frame sequence),
            montant.c (uplink from API RAM), cellule.c (synthetic FCCH/SCH/BCCH),
            rejouer.c (replay), verbosite.c (trace levels)
rom/        TI mask ROM dumps
tools/      benches, test vectors, analysis scripts
docs/       carte-memoire.md (DSP memory map), emulating-the-baseband.md,
            CLAIMS-2026-10-04.md (signed claims snapshot)
LAUNCH.md   process-by-process launch guide
MAILBOX.md  ARM <-> DSP API RAM map and who writes what
```

## License

The source files are GPL-2.0-or-later (their `SPDX-License-Identifier` line). `LICENSE` holds
the text of the GPL version 3, one of the versions "or later" allows: the whole can be
distributed under GPL-3.0, each file also under GPL-2.0 if you prefer.

`rom-libre/vocodeur.s` is a port of libgsm 1.0.22 and also carries libgsm's notice
(Jutta Degener and Carsten Bormann, Technische Universitaet Berlin; SPDX `TU-Berlin-2.0`),
which must be kept with it.

## ROM and uplink probes

The DSP ROM is **not** in this repository. `rom/fetch-rom.sh` downloads the FreeCalypso
dump (version 3606), converts it with `tools/dsp_txt2bin.py` into
`calypso_dsp.{DROM,PDROM,PROM0..3}.bin` and checks `rom/SHA256SUMS.3606`
(`--dest DIR` repeatable, `--version 3311` for the D-Sample dump). `calypso_dsp.Registers.bin`
is a register snapshot, not ROM: it stays in the repository.

**Provenance of the DSP ROM.** The TI mask ROM 3606 is the dump published by FreeCalypso
(<https://www.freecalypso.org/pub/GSM/Calypso/dsp-rom-3606-dump.txt>, SHA-256 `e35798f5…`).
A mirror (a revision-pinned gist) serves the same file. `./verif_rom.sh` proves it:
it downloads the original from freecalypso.org and every mirror, prints SHA-256 and SHA-512,
compares each copy byte for byte (`cmp`) and gives a verdict (`--local FILE` checks a copy
of your own, exit code 0 when everything is identical).

Shadow mode in `src/pont.c` (`--arm` mode): `PONT_TX_OMBRE=1` compares each real SDCCH block coded by the ROM with
  `gsm0503_xcch_encode` (`/tmp/tx-sonde/ombre.txt`, `reel.txt`).

Uplink coding (`/opt/GSM/tests/rom-tx/README.md`): the ROM writes the
interleaved block in `0x4280` (4 bursts × 8 words, circular, BK=32); FIRE parity is
computed at PROM0 `0x9013`; at each transmit frame `0x890e-0x891b` copies the current burst
to `data[0x3f8a..0x3f91]` (114 bits + hl/hu, MSB first), advances the pointer
`data[0x3d9b]` and clears word 7 of that burst in `0x4280`; in ciphered mode the A5
keystream (`0x3f9b..`, `calypso_a5.c`) is XORed onto `0x3f8a` itself. The output matches GSM 05.03 on
all 456 bits.

`C54X_BIN=/path/to/c54x_exe ./run.sh` runs another build of the executable.

## Noise injection (downlink)

Off by default. Two ways to degrade what the DSP receives, both driven from the
environment of `run.sh` (and therefore of `osmo-operator/start-native.sh --dsp`):

- `BRUIT_SNR_DB=<dB>` alone: `run.sh` still exports `CALYPSO_BSP_SNR_DB` (and `CALYPSO_BSP_BRUIT_GRAINE`), but
  the C54x core no longer reads them (its AWGN was removed): no effect today. Use `BRUIT_MODE=souple`.
- `BRUIT_MODE=ber|souple|iq|relais`: `run.sh` inserts the UDP proxy
  `/opt/GSM/osmo-operator/operateur/tools/injecteur_bruit.py` (`OPERATEUR_TREE` to point elsewhere; fallback: the `osmo-operator` clone next to this one)
  as step **b**: `c54x_exe` listens on `BRUIT_PORT_DSP` (16702, via `CALYPSO_BSP_PORT`), the proxy
  takes `127.0.0.1:6702`, degrades the bridge's 8-byte-header + 148 hard-bit bursts and forwards
  them; anything the BSP sends back is relayed unchanged to the bridge.
  `ber` flips bits (`BRUIT_BER`, bursty with `BRUIT_RAFALES=<mean length in bits>`), `souple` adds
  AWGN at `BRUIT_SNR_DB` then hard-decides (the stream carries no soft values), `iq` (experimental,
  numpy, refused under `CALYPSO_BSP_STREAM=1`) sends GMSK I/Q + AWGN through the BSP's
  IQ_PASSTHROUGH path, `relais` changes nothing. `BRUIT_PERTE` erases bursts, `BRUIT_TN` restricts
  timeslots, `BRUIT_GRAINE` makes errors reproducible per (fn, tn). In `MODE=grgsm` the proxy sits
  between `pont.py` (`PONT_GSMTAP_PORT=14730`) and QEMU's GSMTAP port 4730 (`ber`/`relais` only).

```sh
BRUIT_MODE=ber BRUIT_BER=0.01 PONT=1 ./run.sh       # 1 % bit errors on every downlink burst
./run.sh --step b                                   # the proxy alone; --status shows its last STATS line
```

Log: `$RUNDIR/bruit.log` (periodic `STATS`, final `BILAN`); `./run.sh --stop` stops it. A rejected
configuration stops `run.sh` before anything is launched.
