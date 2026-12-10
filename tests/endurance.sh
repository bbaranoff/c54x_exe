#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Copyright (C) 2026 Bastien Baranoff
# Real-time endurance on the running bench (QEMU + c54x_exe through dspcon), machine loaded by
# stress-ng (CPU on every core, disk). Start dspcon just before, so that the [chrono-cumul] counts
# cover the run:  dspcon -r ROM -- --cycles /opt/GSM/c54x_exe/c54x_cycles.bin
# At mid-run the trace reader (dspcon, which reads c54x_exe's stdout) is stopped 10 s (SIGSTOP)
# then resumed: pipe-full case. Nothing is sent over the air; no SDR.
#   tests/endurance.sh [seconds=3600] [log=/tmp/osmo-all/dspcon.log]
DUREE=${1:-3600}
LOG=${2:-/tmp/osmo-all/dspcon.log}
ICI=$(cd "$(dirname "$0")/.." && pwd)
OUT=$ICI/tests/endurance/$(date +%Y%m%d-%H%M)
mkdir -p "$OUT"
DSPCON=$(pgrep -x dspcon | head -1)
EXE=$(pgrep -f "c54x_exe --arm" | head -1)
[ -n "$DSPCON" ] && [ -n "$EXE" ] || { echo "endurance : banc non lance (dspcon/c54x_exe absents)"; exit 2; }
debut=$(stat -c %s "$LOG")
{ echo "debut $(date -Is) duree ${DUREE}s c54x_exe pid $EXE dspcon pid $DSPCON"; uname -r; nproc; cat /sys/devices/system/clocksource/clocksource0/current_clocksource; } > "$OUT/contexte.txt"
stress-ng --cpu "$(nproc)" --hdd 2 --hdd-bytes 1G --timeout "${DUREE}s" --metrics-brief > "$OUT/stress-ng.txt" 2>&1 &
STRESS=$!
sleep $((DUREE / 2))
# pipe-full case: the reader stops for 10 s
echo "tube : SIGSTOP dspcon $(date -Is)" >> "$OUT/contexte.txt"
grep -a "chrono" "$LOG" | tail -2 > "$OUT/avant-tube.txt"
kill -STOP "$DSPCON"
for t in 2 4 6 8 10; do
  sleep 2
  echo "t=${t}s c54x_exe etat=$(awk '{print $3}' /proc/$EXE/stat) wchan=$(cat /proc/$EXE/wchan) cpu_ticks=$(awk '{print $14+$15}' /proc/$EXE/stat)" >> "$OUT/tube.txt"
done
kill -CONT "$DSPCON"
echo "tube : SIGCONT dspcon $(date -Is)" >> "$OUT/contexte.txt"
wait $STRESS
sleep 6
tail -c +"$((debut + 1))" "$LOG" | grep -a -E "\[chrono|\[cycles\]" > "$OUT/chrono.log"
grep -a "chrono-cumul" "$OUT/chrono.log" | tail -1 > "$OUT/bilan-cumul.txt"
echo "fin $(date -Is)" >> "$OUT/contexte.txt"
cat "$OUT/bilan-cumul.txt"; echo "sorties : $OUT"
