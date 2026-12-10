#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Copyright (C) 2026 Bastien Baranoff
"""bilan.py - per-frame cycles of dsp_tester --cycles: max, p99.9, p99, median and frames over the
budget of a 4.615 ms frame, per test and in all, at the given DSP clocks (MHz).
    tests/cycles/bilan.py cycles.csv 78 104"""
import csv, sys
from collections import defaultdict

def pct(v, p):
    return v[min(len(v) - 1, int(len(v) * p))]

def main():
    mhz = [float(x) for x in sys.argv[2:]] or [104.0]
    par = defaultdict(list)
    for r in csv.DictReader(open(sys.argv[1])):
        par[r["test"]].append(int(r["cycles"]))
    tous = sorted(c for v in par.values() for c in v)
    budgets = [(m, int(m * 1e6 * 120 / 26000)) for m in mhz]
    tete = "%-14s %7s %8s %8s %8s %8s" % ("test", "trames", "max", "p99.9", "p99", "mediane")
    tete += "".join("  >%d @%g MHz" % (b, m) for m, b in budgets)
    print(tete)
    for nom in list(par) + ["TOUS"]:
        v = tous if nom == "TOUS" else sorted(par[nom])
        l = "%-14s %7d %8d %8d %8d %8d" % (nom, len(v), v[-1], pct(v, 0.999), pct(v, 0.99), pct(v, 0.5))
        l += "".join("  %*d" % (len(" >%d @%g MHz" % (b, m)), sum(1 for c in v if c > b)) for m, b in budgets)
        print(l)

if __name__ == "__main__":
    main()
