#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Fails on a file opened for writing without the incognito check (dect2/common/incognito.h).
Use dect2::SaveStream, dect2::saveFopen or dect2::u8fopen. `--fix` rewrites the raw ones."""
import pathlib, re, sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SKIP = ("core/include/dect2/common/incognito.h", "core/include/dect2/common/u8file.h")
OFSTREAM = re.compile(r"\bstd::ofstream\b(?!\s*[&*>])")
# fopen / _wfopen whose mode argument contains w, a or +, or is not a literal
FOPEN = re.compile(r"(?<![\w.>])(?:std::|::)?(fopen|_wfopen)\((?=(?:[^()]|\((?:[^()]|\((?:[^()]|\([^()]*\))*\))*\))*?,\s*(?!L?\"r[bt]?\")(?:L?\"|[A-Za-z_]))")
INCLUDE = '#include "dect2/common/incognito.h"\n'


def files():
    for top in ("core/src", "core/include", "app"):
        for p in sorted((ROOT / top).rglob("*")):
            rel = p.relative_to(ROOT).as_posix()
            if p.suffix in (".cpp", ".h", ".mm", ".hpp") and rel not in SKIP and "third_party" not in rel:
                yield p, rel


def main():
    fix = "--fix" in sys.argv
    bad = []
    for path, rel in files():
        text = path.read_text(encoding="utf-8", errors="surrogateescape")
        new = OFSTREAM.sub("dect2::SaveStream", text)
        new = FOPEN.sub(lambda m: "dect2::saveFopen(" if m.group(1) == "fopen" else "dect2::saveWfopen(", new)
        if new == text:
            continue
        if not fix:
            for n, (a, b) in enumerate(zip(text.split("\n"), new.split("\n")), 1):
                if a != b:
                    bad.append(f"{rel}:{n}: file written without the incognito check, use dect2::SaveStream / saveFopen: {a.strip()[:100]}")
            continue
        if INCLUDE not in new:
            m = re.search(r"^#include [<\"].*\n", new, re.M)
            new = new[: m.start()] + INCLUDE + new[m.start():]
        path.write_text(new, encoding="utf-8", errors="surrogateescape")
        print("fixed", rel)
    print("\n".join(bad))
    return 1 if bad else 0


sys.exit(main())
