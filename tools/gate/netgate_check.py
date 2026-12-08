#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Fails when a socket call goes round the incognito gate (core/include/dect2/net/netgate.h). --fix rewrites the plain ones."""
import pathlib, re, sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
GATE = {"core/src/net/netcompat.h", "core/src/net/netgate.cpp"}
# name lookups, datagrams: any use. connect/bind: a call whose arguments are a socket address (member functions of ours are not).
RAW = [(re.compile(r"(?<![\w.>:])(?:::)?getaddrinfo\s*\("), "dect2::netgate::resolve("),
       (re.compile(r"(?<![\w.>:])(?:::)?sendto\s*\("), None),
       (re.compile(r"(?<![\w.>:])(?:::)?connect\s*\((?=[^;{]*(?:sockaddr|ai_addr|sizeof))"), "dect2::netgate::connect("),
       (re.compile(r"(?<![\w.>:])(?:::)?bind\s*\((?=[^;{]*(?:sockaddr|ai_addr|sizeof))"), "dect2::netgate::bind(")]
# libraries that open their own connections: only in files that ask the gate first
OWN = re.compile(r"\b(NSURLSession\s+\w+With|NSURLSession\s+sharedSession|WinHttpConnect\s*\(|curl_easy_init|nw_connection_create|create_context_from_uri\(uri|uhd\(\)\.make\(|SoapySDR::Device::make\(|startUpdatingLocation)")

# another program is outside the gate: a file that starts one must ask netgate (or incognito) first
PROG = re.compile(r"(?<![\w.>:])(?:::)?(?:std::)?(popen|_popen|system|posix_spawnp?|execvp?e?|CreateProcess[AW]?|ShellExecute(?:Ex)?[AW]?)\s*\(\s*[^)\s]")
# only local tools with fixed arguments: on-screen keyboard, clipboard, error box, clock setting (asks for a password itself),
# and the bundled sensor decoder program (pipes only: no connections, no files)
LOCAL = {"app/ui/touch_sheets.cpp", "app/platform/clipimg.cpp", "core/src/time/time_ntp.cpp", "core/src/sensors/sensors_helper.cpp"}
STRING = re.compile(r'R"\w*\(.*?\)\w*"|"(?:[^"\\]|\\.)*"')

bad = []
for top in ("core", "app"):
    for p in sorted((ROOT / top).rglob("*")):
        rel = p.relative_to(ROOT).as_posix()
        if p.suffix not in (".cpp", ".h", ".mm", ".c") or rel in GATE:
            continue
        text = p.read_text(encoding="utf-8", errors="surrogateescape")
        lines = text.split("\n")
        changed = False
        for i, line in enumerate(lines):
            code = line.split("//")[0]
            for rx, new in RAW:
                if rx.search(code):
                    if "--fix" in sys.argv and new:
                        lines[i] = line = rx.sub(new, line); code = line.split("//")[0]; changed = True
                    else:
                        bad.append(f"{rel}:{i + 1}: raw socket call, use dect2::netgate (netcompat.h): {line.strip()[:90]}")
        if OWN.search(text) and "netgate::" not in text:
            bad.append(f"{rel}: makes its own connections without asking dect2::netgate::urlAllowed")
        if rel not in LOCAL and any(PROG.search(STRING.sub('""', l).split("//")[0]) for l in lines) and "netgate::" not in text:
            bad.append(f"{rel}: starts another program without asking dect2::netgate::programAllowed")
        if changed:
            p.write_text("\n".join(lines), encoding="utf-8", errors="surrogateescape")
print("\n".join(bad) if bad else "netgate: every socket call goes through the gate")
sys.exit(1 if bad else 0)
