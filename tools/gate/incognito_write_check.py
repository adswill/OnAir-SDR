#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Fails on a file opened for writing, moved or deleted without the incognito check (dect2/common/incognito.h).
Use dect2::SaveStream, saveFopen, u8fopen, saveCopyFile, saveRename, saveRemove. `--fix` rewrites the raw ones."""
import pathlib, re, sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SKIP = ("core/include/dect2/common/incognito.h", "core/include/dect2/common/u8file.h")
OFSTREAM = re.compile(r"\bstd::ofstream\b(?!\s*[&*>])")
# fopen / _wfopen whose mode argument contains w, a or +, or is not a literal
FOPEN = re.compile(r"(?<![\w.>])(?:std::|::)?(fopen|_wfopen)\((?=(?:[^()]|\((?:[^()]|\((?:[^()]|\([^()]*\))*\))*\))*?,\s*(?!L?\"r[bt]?\")(?:L?\"|[A-Za-z_]))")
# copies, links and moves (--fix rewrites the std::filesystem and std::rename spellings)
FSOPS = [(re.compile(r"(?<![\w:])(?:std::filesystem|fs)::copy_file\("), "dect2::saveCopyFile("),
         (re.compile(r"(?<![\w:])(?:std::filesystem|fs)::copy\("), "dect2::saveCopy("),
         (re.compile(r"(?<![\w:])(?:std::filesystem|fs)::create_hard_link\("), "dect2::saveHardLink("),
         (re.compile(r"(?<![\w:])(?:std::filesystem|fs)::rename\("), "dect2::saveRename("),
         (re.compile(r"(?<![\w:])std::rename\("), "dect2::saveRenameC("),
         # deletes (std::remove with one argument is the file one; the algorithm takes three)
         (re.compile(r"(?<![\w:])(?:std::filesystem|fsx?)::remove\("), "dect2::saveRemove("),
         (re.compile(r"(?<![\w:])(?:std::filesystem|fsx?)::remove_all\("), "dect2::saveRemoveAll("),
         (re.compile(r"(?<![\w:])std::remove\((?=(?:[^(),;]|\((?:[^()]|\((?:[^()]|\([^()]*\))*\))*\))*\))"), "dect2::saveRemoveC("),
         (re.compile(r"(?<![\w.>:])(?:::)?unlink\((?!\))"), "dect2::saveRemoveC("),
         (re.compile(r"(?<![\w.>])(?:::)?DeleteFileW\("), "dect2::saveDeleteW(")]
# the throwaway folder is filled from the user's own (and removed, with the stale ones) by the code that makes the rule
FSSKIP = ("core/src/engine/incognito.cpp",)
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
        if rel not in FSSKIP:
            for rx, to in FSOPS:
                new = rx.sub(to, new)
        if "sqlite3_open" in text and "incognito::sqlitePath" not in text and not fix:
            bad.append(f"{rel}: SQLite writes by itself, open dect2::incognito::sqlitePath(path)")
        if new == text:
            continue
        if not fix:
            for n, (a, b) in enumerate(zip(text.split("\n"), new.split("\n")), 1):
                if a != b:
                    bad.append(f"{rel}:{n}: file written or deleted without the incognito check, use dect2::SaveStream / saveFopen / saveRemove: {a.strip()[:100]}")
            continue
        if INCLUDE not in new:
            m = re.search(r"^#include [<\"].*\n", new, re.M)
            new = new[: m.start()] + INCLUDE + new[m.start():]
        path.write_text(new, encoding="utf-8", errors="surrogateescape")
        print("fixed", rel)
    print("\n".join(bad))
    return 1 if bad else 0


sys.exit(main())
