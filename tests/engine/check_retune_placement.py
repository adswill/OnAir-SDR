#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Every engine receiver that takes a centre or dial frequency must get it in Engine::placeReceiver(), which retunes go through."""
import glob, os, re, sys

root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "core")
read = lambda p: open(p, encoding="utf-8").read()
SETTER = r"set(?:Center|Centre|Dial|Tuned)\w*(?:Hz|Mhz|Frequency)"

classes, cur = {}, None
for f in glob.glob(os.path.join(root, "include", "dect2", "**", "*.h"), recursive=True):
    for line in read(f).split("\n"):
        m = re.match(r"(?:class|struct)\s+(\w+)[^;]*$", line)
        if m:
            cur = m.group(1)
        m = re.search(r"\bvoid (" + SETTER + r")\s*\((?:double\s+\w+)\)\s*(\{\s*\})?", line)
        if m and cur and not m.group(2) and not re.search(r"\(double\)", line):   # an empty body ignores the frequency
            classes.setdefault(cur, set()).add(m.group(1))

header = read(os.path.join(root, "include", "dect2", "engine", "engine.h"))
members = {}
for m in re.finditer(r"^\s+(?:std::array<)?((?:\w+::)*\w+)(?:,\s*[\w:]+>)?\s+((?:rx|extra)\w+_)\b", header, re.M):
    t = m.group(1).split("::")[-1]
    if t in classes:
        members[m.group(2)] = classes[t]

place = read(os.path.join(root, "src", "engine", "engine_place.cpp"))
body = place[place.index("void Engine::placeReceiver("):place.index("void Engine::placeReceiverAsPrimary")]
placed = {v for v, _ in re.findall(r"\b((?:rx|extra)\w+_)(?:\[[^\]]*\])?\.(" + SETTER + r")\(", body)}

missing = sorted(set(members) - placed)
if "placedAct_ = activeStd_.load();" not in read(os.path.join(root, "src", "engine", "engine_start.cpp")):
    sys.exit("check_retune_placement: start() must record the receiver it placed, or the first gain change resets it")
if len(members) < 60:
    sys.exit("check_retune_placement: only %d receivers found, the parser no longer matches engine.h" % len(members))
if missing:
    sys.exit("check_retune_placement: not told the frequency on a retune (add a case to Engine::placeReceiver): " + ", ".join(missing))
print("OK: %d receivers take a frequency, all placed on a retune" % len(members))
