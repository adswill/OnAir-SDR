#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Writes the table sources of core/src/cmmb2 from the text of GY/T 220.1-2006.

    python3 tools/dev/gen_cmmb2_tables.py GYT-220.1-2006.pdf   (macOS: the text comes from PDFKit)
    python3 tools/dev/gen_cmmb2_tables.py part1.txt            (a dump with a "=====PAGE n" line before every page)

Annex A (transmitter identification sequences), annex C (LDPC codeword bit order), annex D (LDPC parity check
matrix). Nothing is written unless every count and weight below holds.
"""
import os
import re
import subprocess
import sys
import tempfile

SWIFT = r'''
import PDFKit
let d = PDFDocument(url: URL(fileURLWithPath: CommandLine.arguments[1]))!
for i in 0..<d.pageCount { print("=====PAGE \(i+1)"); print(d.page(at: i)!.string ?? "") }
'''
N = 9216
RATES = (("Half", 4608, 6), ("ThreeQuarters", 2304, 12))   # name, parity bits (rows of H), row weight
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def read_text(path):
    if not path.lower().endswith(".pdf"):
        with open(path, encoding="utf-8") as f:
            return f.read()
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "text.swift")
        with open(src, "w") as f:
            f.write(SWIFT)
        return subprocess.run(["swift", src, path], check=True, capture_output=True, text=True).stdout


def body_lines(text):
    """The lines of all pages without the running head and the page number at the foot."""
    out = []
    for page in re.split(r"^=====PAGE \d+$", text, flags=re.M):
        lines = [l.strip() for l in page.split("\n")]
        lines = [l for l in lines if l and not l.startswith("GY/T 220.1")]
        if lines and re.fullmatch(r"\d{1,3}", lines[-1]):
            lines.pop()
        out.extend(lines)
    return out


def find(lines, pattern, start=0):
    for i in range(start, len(lines)):
        if re.match(pattern, lines[i]):
            return i
    sys.exit("heading not found: " + pattern)


def annex_a(lines):
    # a page lists the numbers and the two columns in one of several layouts; each column is always in order
    text = " ".join(lines[find(lines, r"表\s*A1\s*发射机标识序列$"):])
    text = text[:text.index("RS(255,K)")]
    wide = dict(enumerate(int(t, 16) for t in re.findall(r"\b[0-9A-F]{48}\b", text)))
    narrow = dict(enumerate(int(t, 16) for t in re.findall(r"\b[0-9A-F]{10}\b", text)))
    for t in (wide, narrow):
        assert sorted(t) == list(range(256)), "annex A: %d sequences" % len(t)
    # 48 and 10 hex digits hold 191 and 37 bits: the digits above those must be zero
    assert all(v < 1 << 191 for v in wide.values()) and all(v < 1 << 37 for v in narrow.values())
    assert len(set(wide.values())) == 256 and len(set(narrow.values())) == 256
    # neighbours differ by a fixed mask all through the table, so a column read out of order shows up here
    for t in (wide, narrow):
        masks = {t[i] ^ t[i + 1] for i in range(0, 256, 2)}
        assert len(masks) == 1, "annex A: %d different neighbour masks" % len(masks)
    return [wide[i] for i in range(256)], [narrow[i] for i in range(256)]


def annex_c(block, parity):
    values = [int(t) for l in block if re.fullmatch(r"[\d ]+", l) for t in l.split()]
    assert len(values) == N and sorted(values) == list(range(N)), "annex C: %d values" % len(values)
    return values


def annex_d(block, rows, weight):
    # long lines of a column pair may carry other white space and layout characters between the numbers
    tokens = re.findall(r"\d+:?", " ".join(l for l in block if re.match(r"\d", l)))
    h = {}
    for i, t in enumerate(tokens):
        if t.endswith(":"):
            r = int(t[:-1])
            cols = [int(c) for c in tokens[i + 1:i + 1 + weight]]
            assert r not in h and cols == sorted(set(cols)) and cols[-1] < N, "annex D row %d: %s" % (r, cols)
            h[r] = cols
    assert sorted(h) == list(range(rows)), "annex D: %d rows" % len(h)
    count = [0] * N
    for cols in h.values():
        for c in cols:
            count[c] += 1
    assert all(n == 3 for n in count), "annex D: a column does not have weight 3"
    return [h[r] for r in range(rows)]


def parity_rank(h, order):
    """Rank over GF(2) of the columns of H that carry the parity bits; full rank means they can be solved."""
    column = {order[i]: i for i in range(len(h))}
    pivots, rank = {}, 0
    for cols in h:
        v = 0
        for c in cols:
            if c in column:
                v |= 1 << column[c]
        while v:
            top = v.bit_length() - 1
            if top not in pivots:
                pivots[top] = v
                rank += 1
                break
            v ^= pivots[top]
    return rank


def emit(name, what, body):
    path = os.path.join(ROOT, "core", "src", "cmmb2", name)
    with open(path, "w") as f:
        f.write("// SPDX-License-Identifier: GPL-3.0-or-later\n"
                "// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors\n\n"
                "// Generated by tools/dev/gen_cmmb2_tables.py from GY/T 220.1-2006 %s. Do not edit.\n" % what)
        f.write(body)
    print("wrote", path)


def rows_of(values, per_line, fmt="%d"):
    return "".join("    " + ",".join(fmt % v for v in values[i:i + per_line]) + ",\n"
                   for i in range(0, len(values), per_line))


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    lines = body_lines(read_text(sys.argv[1]))
    c1 = find(lines, r"C1\s")
    c2 = find(lines, r"C2\s", c1)
    d0 = find(lines, r"附\s*录\s*D$", c2)
    d1 = find(lines, r"D1\s", d0)
    d2 = find(lines, r"D2\s", d1)
    end = next((i for i in range(d2, len(lines)) if "附 录 E" in lines[i] or "系统净荷数据率" in lines[i]), len(lines))

    wide, narrow = annex_a(lines[:c1])
    orders = [annex_c(lines[c1 + 1:c2], RATES[0][1]), annex_c(lines[c2 + 1:d0], RATES[1][1])]
    blocks = [lines[d1 + 1:d2], lines[d2 + 1:end]]
    matrices = [annex_d(blocks[i], RATES[i][1], RATES[i][2]) for i in range(2)]
    for (name, rows, _), h, order in zip(RATES, matrices, orders):
        rank = parity_rank(h, order)
        print("rate %s: %d rows, rank of the parity columns %d" % (name, rows, rank))
        assert rank == rows, "the parity bits cannot be solved"

    body = '#include "dect2/cmmb2/tables.h"\n\nnamespace dect2::cmmb2::tables {\n'
    for (name, rows, weight), h, order in zip(RATES, matrices, orders):
        body += "\nconst uint16_t kColOrder%s[%d] = {\n%s};\n" % (name, N, rows_of(order, 16))
        body += "\nconst uint16_t kCheckRows%s[%d] = {   // %d rows of %d column numbers\n%s};\n" % (
            name, rows * weight, rows, weight, rows_of([c for r in h for c in r], weight))
    emit("tables_ldpc.cpp", "annexes C and D", body + "\n}  // namespace dect2::cmmb2::tables\n")

    body = '#include "dect2/cmmb2/tables.h"\n\nnamespace dect2::cmmb2::tables {\n'
    for suffix, seqs, size in (("8", wide, 24), ("2", narrow, 5)):
        body += "\nconst uint8_t kTxId%s[256][%d] = {   // right aligned, most significant byte first\n" % (suffix, size)
        body += "".join("    {" + ",".join("0x%02X" % b for b in v.to_bytes(size, "big")) + "},\n" for v in seqs)
        body += "};\n"
    emit("tables_txid.cpp", "annex A", body + "\n}  // namespace dect2::cmmb2::tables\n")


if __name__ == "__main__":
    main()
