# c54x_exe - the Calypso DSP outside QEMU.
#
# The sources come from /opt/GSM/qosmo and are NOT copied here.
QOSMO   ?= /opt/GSM/qosmo
CAL     := $(QOSMO)/hw/arm/calypso
L1DSP   := $(CAL)/l1-dsp
HORS    := $(QOSMO)/contrib/hors-qemu

CC      ?= gcc
CFLAGS  ?= -O3 -march=native -g -Wall -Werror=format -Werror=format-extra-args -Wno-unused-function -Wno-unused-variable \
           -Wno-unused-but-set-variable -Wno-sign-compare
# The interpreter calls across several translation units on every instruction.
# Leave empty if the selected compiler/linker does not support LTO.
C54X_LTO ?= -flto
CPPFLAGS := -D_GNU_SOURCE -I$(HORS)/doublures -I$(L1DSP) -I$(CAL) -I$(QOSMO)/include -I$(QOSMO)
# calypso_bsp.c encodes the RACH/NB bursts: gsm0503_rach_ext_encode
OSMO    := $(shell pkg-config --cflags --libs libosmocoding libosmocore 2>/dev/null)
LDLIBS  := -lpthread -lm $(OSMO)

SRC := src/main.c src/rejouer.c src/pcb-minimal.c src/verbosite.c src/pont.c src/cellule.c src/montant.c src/tsp_tx.c src/multi.c $(HORS)/cales-qemu.c \
       $(L1DSP)/calypso_gmsk.c \
       $(L1DSP)/calypso_c54x.c \
       $(L1DSP)/c54x_exec.c \
       $(L1DSP)/c54x_decode.c \
       $(L1DSP)/c54x_cycles_tab.c \
       $(L1DSP)/c54x_mem.c \
       $(L1DSP)/c54x_irq.c \
       $(L1DSP)/calypso_bsp.c \
       $(L1DSP)/calypso_mailbox.c \
       $(L1DSP)/calypso_fbsb.c \
       $(L1DSP)/calypso_rhea_dma.c \
       $(L1DSP)/calypso_rif.c \
       $(L1DSP)/calypso_a5.c \
       $(L1DSP)/calypso_twl3025.c \
       $(L1DSP)/calypso_vsp.c \
       $(CAL)/calypso_xio.c \
       $(CAL)/calypso_iota.c \
       $(CAL)/calypso_trf6151.c \
       $(CAL)/calypso_debug.c \
       $(CAL)/calypso_invariants.c

all: c54x_exe dspcon tic54x-tools

# GNU binutils for the Harvard shell. Keep the source, archive and build local
# to this checkout; only the first build needs an upstream download.
BINUTILS_VERSION := 2.42
TIC54X_BUILD := build-tic54x
TIC54X_CFLAGS ?= -O2 -g
TIC54X_ARCHIVE := $(TIC54X_BUILD)/binutils-$(BINUTILS_VERSION).tar.xz
TIC54X_URL := https://ftp.gnu.org/gnu/binutils/$(notdir $(TIC54X_ARCHIVE))
# From https://gcc.gnu.org/pub/binutils/releases/sha512.sum
TIC54X_SHA512 := 155f3ba14cd220102f4f29a4f1e5cfee3c48aa03b74603460d05afb73c70d6657a9d87eee6eb88bf13203fe6f31177a5c9addc04384e956e7da8069c8ecd20a6
TIC54X_SOURCE := $(TIC54X_BUILD)/.binutils-$(BINUTILS_VERSION)-extracted
TIC54X_TOOLS := $(TIC54X_BUILD)/binutils/objdump $(TIC54X_BUILD)/gas/as-new

.PHONY: tic54x-tools
tic54x-tools: $(TIC54X_TOOLS)

$(TIC54X_ARCHIVE):
	mkdir -p "$(TIC54X_BUILD)"
	curl --fail --location --retry 3 --output "$@.part" "$(TIC54X_URL)"
	mv "$@.part" "$@"

$(TIC54X_SOURCE): $(TIC54X_ARCHIVE)
	printf '%s  %s\n' "$(TIC54X_SHA512)" "$<" | sha512sum --check -
	tar -xJf "$<" -C "$(TIC54X_BUILD)"
	touch "$@"

$(TIC54X_BUILD)/Makefile: $(TIC54X_SOURCE)
	cd "$(TIC54X_BUILD)" && CFLAGS="$(TIC54X_CFLAGS)" ./binutils-$(BINUTILS_VERSION)/configure \
	    --target=tic54x-coff --disable-nls --disable-werror --disable-ld --disable-gold \
	    --disable-gprof --disable-gprofng --disable-gdb --disable-sim MAKEINFO=true

# Both files come from one recursive, jobserver-aware build (also with make -j).
# Override CFLAGS explicitly: GNU make forwards the emulator's command-line
# flags via MAKEFLAGS, including -Werror=format even with --disable-werror.
$(TIC54X_TOOLS) &: $(TIC54X_BUILD)/Makefile
	$(MAKE) -C "$(TIC54X_BUILD)" all-binutils all-gas MAKEINFO=true CFLAGS="$(TIC54X_CFLAGS)"
	test -x "$(TIC54X_BUILD)/binutils/objdump" && test -x "$(TIC54X_BUILD)/gas/as-new"

# Headers are dependencies too, so that a change to a .h alone
# (calypso_c54x.h, calypso_bsp.h...) rebuilds the binary.
HDR := $(wildcard src/*.h $(L1DSP)/*.h $(CAL)/*.h $(QOSMO)/include/hw/arm/calypso/*.h)

# REBUILT ON EVERY make. The sources come from another repository (qosmo),
# so c54x_exe is rebuilt on each call, as after a make clean, rather than
# trusting "make: Nothing to be done".
# A single cc command, no .o: nothing else to clean.
.PHONY: c54x_exe
c54x_exe: $(SRC) $(HDR)
	$(CC) $(CFLAGS) $(C54X_LTO) $(CPPFLAGS) -o $@ $(SRC) $(LDLIBS)

# dspcon: c54x_exe on the mask-ROM, served to QEMU (qosmocon). See src/dspcon.c.
dspcon: src/dspcon.c
	$(CC) -O2 -g -Wall -o $@ $<

# ISA conformance: the SPRU172C worked examples replayed on the core.
#   make isa_test && ./isa_test tools/isa_tests.txt 2>/dev/null
COEUR := $(filter-out src/%,$(SRC))
# tools/isa_tests.txt carries hand-made errata (# errata SPRU172C): it is NOT rebuilt behind your back
# when isa_examples.py changes. `make isa_regen` writes tools/isa_tests.txt.new, to compare by hand.
isa_regen:
	python3 tools/isa_examples.py > tools/isa_tests.txt.new
	@echo "tools/isa_tests.txt.new : a comparer avec tools/isa_tests.txt (les errata sont dans ce dernier)"
.PHONY: isa_regen

# Off-bench replay of a recorded TCH (tools/rejeu_banc.c): /dev/shm/calypso_rejeu_tch.bin
#   make tools/rejeu_banc && ./tools/rejeu_banc [file] [max ticks]
tools/rejeu_banc: tools/rejeu_banc.c src/tsp_tx.c src/pcb-minimal.c src/verbosite.c $(COEUR) $(HDR)
	$(CC) $(CFLAGS) $(C54X_LTO) $(CPPFLAGS) -Isrc -o $@ tools/rejeu_banc.c src/tsp_tx.c src/pcb-minimal.c src/verbosite.c $(COEUR) $(LDLIBS)

isa_test: tools/isa_test.c src/pcb-minimal.c $(COEUR) tools/isa_tests.txt
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ tools/isa_test.c src/pcb-minimal.c $(COEUR) $(LDLIBS)

# layer1_tester: addresses and functions of the layer1 <-> ROM interface, map
# docs/carte-memoire.md. Does NOT rebuild c54x_exe. The core is linked WITHOUT
# calypso_mailbox.c: tools/layer1_tester.c provides calypso_mbx_evt, the hook
# of every DSP access; fopen/open/socket/sendto are wrapped (nothing is
# written outside the output file, no socket).
#   make layer1_tester && python3 tools/layer1_tester.py [--rejeu FILE] [--md docs/carte-memoire.md]
#   make api_carte [REJEU=FILE]         (alias: regenerates docs/carte-memoire.md)
L1T_COEUR := $(filter-out $(L1DSP)/calypso_mailbox.c,$(COEUR))
L1T_WRAP  := -Wl,--wrap=fopen,--wrap=open,--wrap=socket,--wrap=sendto,--wrap=calypso_a5_portw,--wrap=calypso_a5_portr
REJEU     ?=
tools/layer1_tester: tools/layer1_tester.c src/pcb-minimal.c $(L1T_COEUR) $(HDR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ tools/layer1_tester.c src/pcb-minimal.c $(L1T_COEUR) $(LDLIBS) $(L1T_WRAP)

layer1_tester: tools/layer1_tester

api_carte: tools/layer1_tester
	python3 tools/layer1_tester.py $(if $(REJEU),--rejeu $(REJEU)) --md docs/carte-memoire.md

# DSP function tester (tools/dsp_tester.c): the osmocom-bb ARM and the BTS
# are simulated (tools/dsp_banc_commun.c), one PASS/FAIL/NON-IMPL line per
# DSP task. Does NOT rebuild c54x_exe.
#   make dsp_tester && ./dsp_tester --all
# The API RAM structures and the parameter table are those of the osmocom-bb
# firmware (dsp_api.h, dsp_params.c), read from its tree.
OSMOBB  ?= /opt/GSM/osmocom-bb/src/target/firmware
BANC_CPPFLAGS := -idirafter $(OSMOBB)/include/calypso -idirafter $(OSMOBB)/calypso
BANC    := tools/dsp_banc_commun.c src/pcb-minimal.c src/verbosite.c
dsp_tester: tools/dsp_tester.c $(BANC) tools/dsp_banc_commun.h l1rom/l1-rom.c l1rom/l1-rom.h $(COEUR) $(HDR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -Isrc -Il1rom $(BANC_CPPFLAGS) -o $@ tools/dsp_tester.c l1rom/l1-rom.c $(BANC) $(COEUR) $(LDLIBS) -lgsm

# vocodeur_test: the free ROM's FR codec (rom-libre/vocodeur.s) against libgsm, routine by routine
vocodeur_test: tools/vocodeur_test.c $(BANC) $(COEUR) $(HDR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -Isrc $(BANC_CPPFLAGS) -o $@ tools/vocodeur_test.c $(BANC) $(COEUR) $(LDLIBS) -lgsm

# l1rom/ : free rewrite of the ROM's L1 tasks (written from GSM 05.02/05.03 and the API RAM
# contract, checked against the ROM as a black box by dsp_tester rach-c).
l1rom/test-rach: l1rom/test-rach.c l1rom/l1-rom.c l1rom/l1-rom.h
	$(CC) $(CFLAGS) $(CPPFLAGS) -Il1rom -o $@ l1rom/test-rach.c l1rom/l1-rom.c $(LDLIBS)

clean:
	rm -f c54x_exe dspcon isa_test tools/layer1_tester dsp_tester l1rom/test-rach

# make install: dspcon and c54x_exe as commands, in $(BINDIR) (/usr/local/bin), where the bench takes
# them (run.sh, bench.env: /usr/local/bin then /usr/bin, never this tree). [2026-12-10] Copies, not
# links to this tree: a `make` here no longer changes the bench under its feet. Each file is written
# next to its target then renamed, so a running c54x_exe keeps its old file and the next start gets
# the new one. dspcon finds c54x_exe next to its real file (/proc/self/exe): both go together.
#   make install [BINDIR=...]       make uninstall
PREFIX  ?= /usr/local
BINDIR  ?= $(PREFIX)/bin
install: c54x_exe dspcon
	install -d $(DESTDIR)$(BINDIR)
	for b in c54x_exe dspcon; do \
	  install -m755 $$b $(DESTDIR)$(BINDIR)/.$$b.new && mv -f $(DESTDIR)$(BINDIR)/.$$b.new $(DESTDIR)$(BINDIR)/$$b || exit 1; \
	done

uninstall:
	rm -f $(DESTDIR)$(BINDIR)/dspcon $(DESTDIR)$(BINDIR)/c54x_exe

.PHONY: all clean install uninstall layer1_tester api_carte
