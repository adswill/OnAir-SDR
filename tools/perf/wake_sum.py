#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Several rounds of test_qa_sweep --wake with other noise each (QA_SEED) as one: the blocks added up.

    tools/perf/wake_sum.py out.tsv round1.tsv round2.tsv ...

A lock counts when any round had it; a mode's error is kept only when every round had one."""
import csv
import sys


def rows(path):
    with open(path, encoding="utf-8", newline="") as f:
        r = csv.DictReader(f, delimiter="\t", quoting=csv.QUOTE_NONE)
        return r.fieldnames, list(r)


def main():
    out, first, total, errors, n = sys.argv[1], None, {}, {}, len(sys.argv) - 2
    for path in sys.argv[2:]:
        first, rs = rows(path)
        for r in rs:
            key = r[first[0]]
            errors[key] = errors.get(key, 0) + bool(r["err"].strip())
            t = total.setdefault(key, r)
            if t is r:
                continue
            for c in ("blocks_a", "blocks_b", "blocks_c"):
                got = [int(x[c]) for x in (t, r) if int(x[c]) >= 0]
                t[c] = str(sum(got) if got else -1)
            t["locks"] = "".join(c if c in t["locks"] + r["locks"] else "-" for c in "ABC")
            t["err"] = t["err"].strip() or r["err"].strip()
    with open(out, "w", encoding="utf-8", newline="") as f:
        f.write("\t".join(first) + "\n")
        for key, t in total.items():
            if errors[key] < n:
                t["err"] = ""
            f.write("\t".join(t[c] for c in first) + "\n")


if __name__ == "__main__":
    main()
