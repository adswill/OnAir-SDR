#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""A setting that is read but saved nowhere is forgotten at every start, and one that is saved but read nowhere does nothing.

Every key in quotes that a plat::prefs() getter or setter names must appear in the app at least twice: where it is read and where it is
written (a key from a table or through a helper counts, its name stands there in quotes too). tools/lint/prefs_check.py [--self-test]
"""
import collections, glob, re, sys

# Keys with one place on purpose. Say why.
ALONE = {
    # old names, read once to take the value over
    "wsRegion": "first version of the Wi-SUN region", "hlRegion": "first version of the HaLow region", "hfdlHop": "before hfdlHopMode",
    "genMp3": "before audioRecFmt", "genFlac": "before audioRecFmt", "sondeBurstKm": "before sondePredBurstKm", "airNr": "before the audio control", "airNrStr": "before the audio control",
    "genAfHp": "before the audio control", "genAfLp": "before the audio control", "genAfNotch": "before the audio control",
    # hidden settings without a control: only in the settings file
    "galleryGeoLoop": "docs/GEO-LOOP-3.9.md", "insight.on": "hidden switch", "hfdlLiveUrl": "hidden: another server", "hfdlHintKm": "hidden",
    "digestMinute": "hidden: the time of the daily digest", "recmgr.extra": "hidden: one more folder", "recmgr.gb.extra": "hidden", "recmgr.days.extra": "hidden",
    "simtx.txHost": "hidden: SimTX on another computer",
    # written as "atvAspect" + number
    "atvAspect2": "written with a number", "atvAspect3": "written with a number",
}
KEY = re.compile(r'"([A-Za-z][A-Za-z0-9_.]*)(?:##[^"]*)?"')
READ = re.compile(r'\bget[BIDSF]\(\s*"([A-Za-z0-9_.]+)"')
WRITE = re.compile(r'\bset[BIDSF]\(\s*"([A-Za-z0-9_.]+)"\s*,')


def check(files, alone):
    """files: {name: text}. Returns the error lines."""
    seen = collections.Counter()
    for text in files.values():
        for m in KEY.finditer(text):
            seen[m.group(1)] += 1
    errors = []
    for name, text in sorted(files.items()):
        for pattern, what in ((READ, "is read but never saved: it is forgotten at every start"), (WRITE, "is saved but never read")):
            for m in pattern.finditer(text):
                if seen[m.group(1)] == 1 and m.group(1) not in alone:
                    errors.append(f'{name}:{text.count(chr(10), 0, m.start()) + 1}: the setting "{m.group(1)}" {what}')
    return errors


def self_test():
    get, put = 'd.getI("zoom", 9);', 'plat::prefs().setI("zoom", z);'
    assert len(check({"a": get}, {})) == 1 and "never saved" in check({"a": get}, {})[0]
    assert "never read" in check({"a": put}, {})[0]
    assert not check({"a": get, "b": put}, {}) and not check({"a": get}, {"zoom": ""})
    assert not check({"a": get + ' save("zoom", z);'}, {})
    print("self-test passed")


if "--self-test" in sys.argv:
    self_test()
    sys.exit(0)
texts = {}
for f in glob.glob("app/**/*.cpp", recursive=True) + glob.glob("app/**/*.h", recursive=True) + glob.glob("app/**/*.mm", recursive=True):
    if f.endswith("memory_selftest.cpp"):   # a test: its own made-up keys
        continue
    with open(f, encoding="utf-8", errors="replace") as h:
        texts[f] = h.read()
bad = check(texts, ALONE)
print("\n".join(bad) if bad else f"settings: {len(texts)} files, every key is both read and saved")
sys.exit(1 if bad else 0)
