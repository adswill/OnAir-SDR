#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""The Linux packages are built with GCC 12, whose library has no <format>, <print>, <expected> or <generator>. Every other build has them,
so only the release then fails (5.9: a merged pull request used std::format). dect2::str::number() writes a number instead.
Also what every GCC refuses and clang takes: DECT2_AVX2_DISPATCH(static void, ...), whose macro writes a static of its own."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
BAD = re.compile(r"^\s*#\s*include\s*<(?:format|print|expected|generator|flat_map|flat_set|mdspan)>|\bstd::(?:format|print|println|expected|generator)\b|^\s*DECT2_AVX2_DISPATCH\(\s*static\b")
COMMENT = re.compile(r"//.*")


def bad(line):
    return BAD.search(COMMENT.sub("", line)) is not None


def self_test():
    assert bad("#include <format>") and bad('x = std::format("{}", 1);')
    assert not bad("// std::format needs GCC 13") and not bad("std::formatter_like x;") and not bad("#include <cstdio>")
    assert bad("DECT2_AVX2_DISPATCH(static void, run, (int n), (n))") and not bad("DECT2_AVX2_DISPATCH(void, run, (int n), (n))")
    print("old_compiler self-test ok")


def main():
    if "--self-test" in sys.argv:
        return self_test()
    found = 0
    for top in ("core", "app"):
        for p in sorted((ROOT / top).rglob("*")):
            if p.suffix not in (".h", ".cpp", ".inc", ".mm", ".hpp"):
                continue
            for n, line in enumerate(p.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                if bad(line):
                    print(f"{p.relative_to(ROOT)}:{n}: GCC (12 for the packages) does not take this: {line.strip()[:120]}")
                    found += 1
    print(f"old_compiler: {found} found")
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
