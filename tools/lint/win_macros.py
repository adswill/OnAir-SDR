#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""near and far are macros in the Windows headers, so no variable or function in app/ may have those names: a grouped build puts the
headers in front of every file, and only the Windows build then fails. A file in core/ or tests/ is checked when it or a header it
includes brings the Windows headers in (5.8: a new include did that to two core files that used the names)."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
NAME = re.compile(r"\b(?:near|far)\b\s*(?:[(=,;\[<>.)]|&&|\|\|)")
TEXT = re.compile(r'"(?:[^"\\]|\\.)*"|//.*')


def bad(line):
    return NAME.search(TEXT.sub("", line)) is not None

INCLUDE = re.compile(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]', re.M)
WINDOWS = re.compile(r"(?:^|/)(?:windows|winsock2?|ws2tcpip|winusb|libusb)\.h$", re.I)


class Tree:
    """the project's own includes, followed from a file to a Windows header"""

    def __init__(self, root):
        self.root, self.text, self.memo = root, {}, {}

    def read(self, p):
        if p not in self.text:
            self.text[p] = p.read_text(encoding="utf-8", errors="replace")
        return self.text[p]

    def includes(self, p):
        if p not in self.memo:
            own, win = [], False
            for _, name in INCLUDE.findall(self.read(p)):
                if WINDOWS.search(name):
                    win = True
                for base in (p.parent, self.root / "core/include", self.root / "core/src", self.root / "tests", self.root):
                    q = base / name
                    if q.is_file():
                        own.append(q.resolve())
                        break
            self.memo[p] = own, win
        return self.memo[p]

    def windows_seen(self, p):
        """every own file in the include tree of p when a Windows header is in it, else nothing"""
        seen, todo, win = {p}, [p], False
        while todo:
            own, w = self.includes(todo.pop())
            win = win or w
            for q in own:
                if q not in seen:
                    seen.add(q)
                    todo.append(q)
        return seen if win else set()


def main():
    if "--self-test" in sys.argv:
        ok = bad("bool near(int a);") and bad("if (!near(a, b)) {") and bad("int far = 2;") and not bad('tr("near (far)");') and not bad("x = 1;   // near (0)")
        print("self-test", "passed" if ok else "FAILED")
        return 0 if ok else 1
    files = {p for p in (ROOT / "app").rglob("*") if p.suffix in (".cpp", ".h", ".mm")}
    tree = Tree(ROOT.resolve())
    for d in ("core", "tests"):
        for p in (tree.root / d).rglob("*.cpp"):
            files |= {q for q in tree.windows_seen(p)}
    files = {p.resolve() for p in files if "third_party" not in p.parts and not p.name.endswith("_gen.cpp")}   # generated texts hold no names
    found = [f"{p.relative_to(tree.root)}:{i}: {l.strip()[:120]}" for p in sorted(files) for i, l in enumerate(tree.read(p).splitlines(), 1) if bad(l)]
    print("\n".join(found) if found else "no near / far as a name where the Windows headers are seen")
    return 1 if found else 0


sys.exit(main())
