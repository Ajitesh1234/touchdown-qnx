#!/usr/bin/env python3
"""Compare two ablation CSVs row by row (same plant): did a code change alter any outcome?

Usage: python tools/compare_runs.py results/qnx-instrument/results.csv new_run.csv

Rows are matched on (mode, fault, noise_scale, dropout_p, trial). For every matched row the outcome and the restart count
are compared. Timing columns are not compared (they differ a little between runs). Prints a per-cell summary and every
mismatching trial; exit code 1 if any outcome differs. Rows present in only one file are counted, not compared.
Both files must come from QNX runs on the virtual clock; do not compare a host run against a QNX run. Pure standard library."""
import csv, sys
from collections import OrderedDict

KEY = ("mode", "fault", "noise_scale", "dropout_p", "trial")

def load(path):
    rows = OrderedDict()
    for r in csv.DictReader(open(path, newline="")):
        rows.setdefault(tuple(r[k] for k in KEY), r)      # first row of a repeated key, as tools/analyze.py does
    return rows

def main():
    if len(sys.argv) != 3:
        print(__doc__); return 2
    old, new = load(sys.argv[1]), load(sys.argv[2])
    cells = OrderedDict()
    bad = []
    for k, r in new.items():
        cell = k[:4]
        c = cells.setdefault(cell, [0, 0])
        if k not in old:
            continue
        c[0] += 1
        o = old[k]
        if o["outcome"] != r["outcome"] or o["restarts"] != r["restarts"]:
            c[1] += 1
            bad.append((k, o["outcome"], r["outcome"], o["restarts"], r["restarts"]))
    only_new = sum(1 for k in new if k not in old)
    print("%-10s %-8s %-6s %-6s %s" % ("mode", "fault", "noise", "drop", "matched / differing (outcome or restarts)"))
    for (m, f, n, d), (a, b) in cells.items():
        print("%-10s %-8s %-6s %-6s %d / %d" % (m, f, n, d, a, b))
    print("rows only in the new file: %d, only in the old file: %d" % (only_new, sum(1 for k in old if k not in new)))
    for k, oo, no, orr, nr in bad:
        print("DIFF %s: outcome %s -> %s, restarts %s -> %s" % (",".join(k), oo, no, orr, nr))
    print("RESULT: %s" % ("outcomes and restarts identical on all matched rows" if not bad else "%d row(s) differ" % len(bad)))
    return 1 if bad else 0

if __name__ == "__main__":
    sys.exit(main())
