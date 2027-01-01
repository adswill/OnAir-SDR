#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""Lets ccache share objects that were compiled with a precompiled header (docs/CI-FAST.md).

GCC's .gch and clang's .pch differ from build to build, and ccache hashes the one an object used: with DECT2_PCH on, nothing one machine
compiled was ever found by another. With CCACHE_PCH_EXTSUM=1 ccache hashes the file <header>.sum instead. This writes it right after the
configure: the SHA-256 of everything the header contains (its preprocessed text with all the macros, made by its own compile command), so
a change in any header behind it, in a system header or in a flag still gives another sum.
  tools/ci_pch_sum.py --build-dir build [--targets "dect2 dect2cli"]
A header that cannot be read yet (a file made by a later build step) gets no sum: ccache then hashes the header itself, as before.
"""
import argparse, hashlib, os, re, shlex, subprocess, sys

def split_windows(line):
    """a command line as Windows programs split it: a backslash is one unless it stands before a quote"""
    args, cur, quoted, some, i = [], "", False, False, 0
    while i < len(line):
        c = line[i]
        if c == "\\":
            n = len(line[i:]) - len(line[i:].lstrip("\\"))
            i += n
            if i < len(line) and line[i] == '"':
                cur += "\\" * (n // 2)
                if n % 2:
                    cur += '"'
                    i += 1
            else:
                cur += "\\" * n
            some = True
            continue
        if c == '"':
            quoted, some = not quoted, True
        elif c in " \t" and not quoted:
            if some:
                args.append(cur)
            cur, some = "", False
        else:
            cur, some = cur + c, True
        i += 1
    return args + [cur] if some else args

def preprocess_command(line):
    """the header's own compile command, changed to print its contents"""
    a = split_windows(line) if re.search(r"(?:^|\s)\"?[A-Za-z]:\\\S", line) else shlex.split(line)
    out, skip = [], 0
    for i, t in enumerate(a):
        if skip:
            skip -= 1
            continue
        if t in ("-o", "-MF", "-MT", "-MQ"):
            skip = 1
        elif t in ("-MD", "-MMD", "-c"):
            pass
        elif t == "-Xclang" and i + 1 < len(a) and a[i + 1] == "-emit-pch":
            skip = 1
        else:
            out.append(t)
    return out + ["-E", "-dD"]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True)
    ap.add_argument("--targets", default="dect2", help="the targets whose precompiled headers are wanted")
    ap.add_argument("--need", action="store_true", help="stop when there is no precompiled header: the job would compile everything the slow way")
    a = ap.parse_args()
    r = subprocess.run(["ninja", "-C", a.build_dir, "-t", "commands"] + a.targets.split(), capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("ci_pch_sum: ninja -t commands failed: " + r.stderr.strip()[:400])
    seen = set()
    for line in r.stdout.splitlines():
        m = re.search(r"\s-o\s+(\S*cmake_pch\S*\.(?:gch|pch))(?:\s|$)", line)
        name = m.group(1).replace("\\", "/") if m else ""
        if not m or name in seen:
            continue
        seen.add(name)
        p = subprocess.run(preprocess_command(line), cwd=a.build_dir, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if p.returncode != 0:
            print("ci_pch_sum: no sum for %s: %s" % (name, p.stderr.decode(errors="replace").strip()[-300:]))
            continue
        path = os.path.join(a.build_dir, name) + ".sum"
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(hashlib.sha256(p.stdout).hexdigest() + "\n")
        print("ci_pch_sum: %s (%.1f MB of headers)" % (name, len(p.stdout) / 1e6))
    if not seen:
        msg = "ci_pch_sum: no precompiled headers in " + a.targets
        if a.need:
            sys.exit(msg + " (is CCACHE_PCH_EXTSUM set before the configure?)")
        print(msg)

if __name__ == "__main__":
    main()
