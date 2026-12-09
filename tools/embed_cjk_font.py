#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Embed a font file in a C++ source as raw-deflate bytes.

Usage: embed_cjk_font.py <font file> <output .cpp> <symbol>

The output defines cjk::data::<symbol> (the compressed bytes, as string literals of
128 bytes written as \\xNN escapes) and cjk::data::<symbol>Size. CMake calls this for
the bundled Noto fonts (SIL OFL 1.1, credited in THIRD_PARTY.md).
"""
import os
import sys
import zlib

LINE = 128


def deflate_raw(data: bytes) -> bytes:
    packer = zlib.compressobj(9, zlib.DEFLATED, -15)   # window -15: no zlib header or checksum
    return packer.compress(data) + packer.flush()


def main(argv: list) -> int:
    if len(argv) != 4:
        sys.stderr.write(__doc__)
        return 2
    source, target, symbol = argv[1], argv[2], argv[3]
    with open(source, "rb") as f:
        packed = deflate_raw(f.read())
    folder = os.path.dirname(target)
    if folder:
        os.makedirs(folder, exist_ok=True)
    with open(target, "w", encoding="ascii", newline="\n") as out:
        out.write("// Generated from Noto Sans CJK SC (SIL OFL 1.1). Do not edit.\n")
        out.write("#include <cstddef>\n")
        out.write("namespace cjk::data {\n")
        out.write("extern const unsigned char %s[] =\n" % symbol)
        for i in range(0, len(packed), LINE):
            chunk = packed[i:i + LINE]
            out.write('"' + "".join("\\x%02x" % b for b in chunk) + '"\n')
        if not packed:
            out.write('""\n')
        out.write(";\n")
        out.write("extern const size_t %sSize = sizeof(%s) - 1;\n" % (symbol, symbol))
        out.write("}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
