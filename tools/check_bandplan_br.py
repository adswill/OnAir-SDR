#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Check the Brazil band plan against Anatel's open "Planos Basicos" data.

The plan (id "br" in data/bandplans/builtin.json) is compared with the ZIP
published by the regulator Anatel:
https://www.anatel.gov.br/dadosabertos/paineis_de_dados/radiodifusao/planos_basicos.zip

The ZIP holds one CSV per plan: PBFM.csv (FM, eFM and RTR), PBOM.csv (medium
wave), PBTVD.csv (digital TV), and also PBOT.csv and Contorno_Protegido.csv.
For FM, MW and TV every row's channel number (and its frequency, where there
is one) has to land on a channel of the plan. Rows that do not are printed,
together with the channel range found and the dates of the files in the ZIP.

TV rows give the nominal channel centre, while the ISDB-Tb centres of the
plan sit 1/7 MHz above it, so TV is compared within 200 kHz.

Exit status is 1 on any misfit, missing file, or a CSV without channel or
frequency columns. Two rows of the 2024-11-01 snapshot are typos in Anatel's
own file; they are only reported.

Usage: python3 -I tools/check_bandplan_br.py planos_basicos.zip [--json FILE]
"""

import argparse
import csv
import io
import json
import os
import sys
import zipfile

# (file, channel, frequency in MHz rounded to 3 decimals, municipality)
KNOWN_TYPOS = {
    ("PBFM.csv", 225, 93.1, "Castanhal - PA"):
        "channel 225 is really 92.9 MHz",
    ("PBTVD.csv", 23, 533.0, "Matriz de Camaragibe - AL"):
        "channel 23 is really 527 MHz",
}

CHECKS = [("PBFM.csv", "fm"), ("PBOM.csv", "am"), ("PBTVD.csv", "tv")]

UNITS = {"hz": 1.0, "khz": 1e3, "mhz": 1e6, "ghz": 1e9}


def plan_bands(path, plan_id):
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    templates = data.get("templates", {})
    plan = next((p for p in data["plans"] if p.get("id") == plan_id), None)
    if plan is None:
        sys.exit("plan %r not found in %s" % (plan_id, path))
    bands = []
    for name in plan.get("use", []):
        bands.extend(templates[name]["bands"])
    bands.extend(plan.get("bands", []))
    return bands


def channel_list(bands, service):
    """[(number or None, centre Hz, band name)] for the service."""
    out = []
    for b in bands:
        if b.get("service") != service or not b.get("step_hz"):
            continue
        step = b["step_hz"]
        bw = b.get("bandwidth_hz", 0)
        start, end = b["start_hz"], b["end_hz"]
        centre = b.get("first_centre_hz", start + bw / 2)
        first = b.get("first_channel")
        k = 0
        while centre + k * step + bw / 2 <= end + 5:
            number = first + k if first is not None else None
            out.append((number, centre + k * step, b.get("name", "")))
            k += 1
    return out


def find_column(header, prefixes):
    for prefix in prefixes:
        p = prefix.lower()
        for i, h in enumerate(header):
            if h.strip().lower().startswith(p):
                return i
    return None


def number(text):
    try:
        return float(text.strip().replace(",", "."))
    except ValueError:
        return None


def read_rows(raw):
    text = raw.decode("utf-8-sig")
    rows = list(csv.reader(io.StringIO(text), delimiter=";"))
    if not rows:
        return [], []
    return rows[0], rows[1:]


def find_member(zf, base):
    for info in zf.infolist():
        if info.is_dir():
            continue
        if os.path.basename(info.filename).lower() == base.lower():
            return info
    return None


def check_file(zf, name, service, bands, show):
    """Returns the number of failures for one CSV."""
    info = find_member(zf, name)
    print()
    if info is None:
        print("%s: not in the ZIP" % name)
        return 1
    header, rows = read_rows(zf.read(info))
    c_chan = find_column(header, ["Canal"])
    c_freq = find_column(header, ["Frequência", "Frequencia"])
    c_unit = find_column(header, ["Medida"])
    c_town = find_column(header, ["Município", "Municipio"])
    if (c_chan is None and c_freq is None) or not rows:
        print("%s: no channel or frequency column, or no rows (columns: %s)"
              % (name, ";".join(header)))
        return 1

    channels = channel_list(bands, service)
    by_number = {n: (c, w) for n, c, w in channels if n is not None}
    centres = [c for _, c, _ in channels]
    tol = 200e3 if service == "tv" else 1.0
    print('%s: %d rows; plan "%s" has %d %s channels; columns channel=%s '
          'frequency=%s' % (name, len(rows), PLAN_ID, len(channels), service,
                            header[c_chan] if c_chan is not None else "-",
                            header[c_freq] if c_freq is not None else "-"))

    def cell(row, i):
        return row[i] if i is not None and i < len(row) else ""

    seen = {}
    per_band = {}
    odd, known = [], []
    for row in rows:
        n = number(cell(row, c_chan)) if c_chan is not None else None
        f = number(cell(row, c_freq)) if c_freq is not None else None
        if f is not None:
            unit = cell(row, c_unit).strip().lower() if c_unit is not None \
                else "mhz"
            f *= UNITS.get(unit, 1e6)
        town = cell(row, c_town).strip()
        where = "%s, %s" % (name, town) if town else name
        if n is not None and by_number:
            n = int(n)
            seen[n] = seen.get(n, 0) + 1
            if n not in by_number:
                odd.append("channel %d is not in the plan (%s)" % (n, where))
                continue
            centre, band = by_number[n]
            per_band[band] = per_band.get(band, 0) + 1
            if f is not None and abs(centre - f) > tol:
                msg = ("channel %d listed at %.3f MHz, plan has %.3f MHz (%s)"
                       % (n, f / 1e6, centre / 1e6, where))
                if (name, n, round(f / 1e6, 3), town) in KNOWN_TYPOS:
                    known.append(msg)
                else:
                    odd.append(msg)
        elif f is not None:
            if not any(abs(c - f) <= 1.0 for c in centres):
                odd.append("%.0f kHz is not on the plan raster (%s)"
                           % (f / 1e3, where))

    if seen:
        print("  channels in the file: %d-%d, %d distinct"
              % (min(seen), max(seen), len(seen)))
        for band, count in per_band.items():
            print("    %s: %d rows" % (band, count))
    for msg in known:
        print("  known typo in the file: %s" % msg)
    print("  rows that do not fit: %d" % len(odd))
    for msg in odd[:show]:
        print("    %s" % msg)
    return len(odd)


PLAN_ID = "br"


def main():
    global PLAN_ID
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("zip")
    ap.add_argument("--json", default=os.path.join(
        here, "..", "data", "bandplans", "builtin.json"))
    ap.add_argument("--plan", default="br")
    ap.add_argument("--show", type=int, default=10,
                    help="odd rows printed per file")
    args = ap.parse_args()
    PLAN_ID = args.plan
    bands = plan_bands(args.json, args.plan)

    print(args.zip)
    failures = 0
    with zipfile.ZipFile(args.zip) as zf:
        for info in zf.infolist():
            if info.is_dir():
                continue
            d = info.date_time
            print("  %-28s %10d bytes  dated %04d-%02d-%02d %02d:%02d"
                  % (info.filename, info.file_size, d[0], d[1], d[2],
                     d[3], d[4]))
        for name, service in CHECKS:
            failures += check_file(zf, name, service, bands, args.show)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
