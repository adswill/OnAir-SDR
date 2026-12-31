#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""Join several rounds of the --cpu sweep (test_qa_sweep) of one program: each figure is the smallest of the rounds.

  cpu_min.py OUT.tsv ROUND1.tsv ROUND2.tsv ...

A shared runner changes its speed by half within minutes, so one round of each version compares the machine, not the versions. What another
guest takes only ever adds to a figure, so the smallest is the nearest to the program's own.
"""
import csv, sys

KEYS = ("all", "busiest", "noise_all", "noise_busiest")

def val(r, k):
    try:
        v = float(r[k])
    except (KeyError, ValueError, TypeError):
        return None
    return v if v >= 0 else None

def main():
    out, rounds = sys.argv[1], sys.argv[2:]
    best, order, fields = {}, [], None
    for p in rounds:
        with open(p, newline="") as f:
            rd = csv.DictReader(f, delimiter="\t")
            fields = fields or rd.fieldnames
            for r in rd:
                b = best.get(r["id"])
                if b is None:
                    best[r["id"]] = r
                    order.append(r["id"])
                    continue
                low = {k: min((v for v in (val(b, k), val(r, k)) if v is not None), default=None) for k in KEYS}
                keep = r if (val(r, "all") or 1e9) < (val(b, "all") or 1e9) else b   # names and threads of the quickest round
                keep = dict(keep)
                for k, v in low.items():
                    if v is not None:
                        keep[k] = f"{v:.4f}"
                best[r["id"]] = keep
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fields, delimiter="\t", lineterminator="\n")
        w.writeheader()
        for i in order:
            w.writerow(best[i])

if __name__ == "__main__":
    main()
