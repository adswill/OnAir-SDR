#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""DRM benchmark: drmtool on the real recordings and on a synthetic sensitivity matrix (docs/DRM-BENCH.md). Called by tools/drm_bench.sh."""
import glob, json, math, os, re, struct, subprocess, sys, tempfile, time, wave, zipfile
from concurrent.futures import ThreadPoolExecutor

REAL = [  # file pattern (after unzipping), sample rate, format
    ("onair_drm_11.695MHz_0.25Msps_*.cs8", 250000, "cs8"),
    ("drmplus_105.096MHz_2Msps.cf32", 2000000, "cf32"),
]
# representative setup per mode: occupancy index, QAM, sample rate (DRM+ needs a wide input)
SYN = {"A": dict(occ=3, qam=64, rate=48000), "B": dict(occ=3, qam=64, rate=48000), "C": dict(occ=3, qam=64, rate=48000),
       "D": dict(occ=3, qam=64, rate=48000), "E": dict(occ=None, qam=16, rate=192000)}
CHANNELS = [0, 3, 5]
SECS = 20
LOW, HIGH = 0, 40   # threshold search range in dB


def parse(out, wavpath=None):
    r = {}
    first = {"fac": None, "sdc": None, "audio": None}
    for ln in out.splitlines():
        m = re.match(r"\s*([\d.]+) s\s+DRM: .*FAC (\d+)/(\d+)\s+SDC (\d+)/(\d+)\s+audio ok (\d+) bad (\d+)", ln)
        if m:
            t = float(m.group(1))
            for k, i in (("fac", 2), ("sdc", 4), ("audio", 6)):
                if first[k] is None and int(m.group(i)) > 0:
                    first[k] = t
        m = re.search(r"FAC (\d+) ok (\d+) bad\s+SDC (\d+) ok (\d+) bad.*audio frames (\d+) ok (\d+) bad", ln)
        if m:
            r.update(fac_ok=int(m.group(1)), fac_bad=int(m.group(2)), sdc_ok=int(m.group(3)), sdc_bad=int(m.group(4)), audio_ok=int(m.group(5)), audio_bad=int(m.group(6)))
        m = re.match(r"state (-?\d+)\s+mode (\S)\s+occupancy (\d+) .*SNR ([-\d.naif]+) dB", ln)
        if m:
            r.update(state=int(m.group(1)), mode=m.group(2), occupancy=int(m.group(3)))
            try: r["snr_db"] = float(m.group(4))
            except ValueError: pass
            m2 = re.search(r"Doppler ([\d.]+) Hz\s+delay spread ([\d.]+) ms(?:\s+fades (\d+))?", ln)
            if m2: r.update(doppler=float(m2.group(1)), dspread=float(m2.group(2)), fades=int(m2.group(3) or 0))
        m = re.match(r"--- ([\d.]+) s of signal, ([\d.]+) s of receiver time", ln)
        if m: r.update(signal_s=float(m.group(1)), cpu_s=float(m.group(2)))
        if ln.startswith("service "): r.setdefault("services", []).append(ln.strip())
        if ln.startswith("audio:"): r["audio_info"] = ln[6:].strip()
    r["first_fac_s"], r["first_sdc_s"], r["first_audio_s"] = first["fac"], first["sdc"], first["audio"]
    r.setdefault("audio_ok", 0); r.setdefault("audio_bad", 0)
    n = r["audio_ok"] + r["audio_bad"]
    r["audio_ok_pct"] = round(100.0 * r["audio_ok"] / n, 1) if n else 0.0
    if wavpath and os.path.exists(wavpath):
        with wave.open(wavpath) as w:
            frames = w.readframes(w.getnframes())
            n = len(frames) // 2
            s = struct.unpack("<%dh" % n, frames[: 2 * n]) if n else ()
            r["wav_s"] = round(w.getnframes() / float(w.getframerate()), 2)
            r["wav_rms"] = round(math.sqrt(sum(v * v for v in s) / n) / 32768.0, 4) if n else 0.0
    else:
        r["wav_s"], r["wav_rms"] = 0.0, 0.0
    return r


def rx(tool, path, rate, fmt, wav=None, verbose=True):
    cmd = [tool, "rx", path, "--rate", str(rate), "--format", fmt]
    if verbose: cmd.append("--verbose")
    if wav: cmd += ["--wav", wav]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=1500)
    r = parse(p.stdout, wav)
    r["exit"] = p.returncode
    return r


def gen(tool, path, mode, rate, snr, channel=0, cfo=0, sro=0):
    c = SYN[mode]
    cmd = [tool, "gen", path, "--secs", str(SECS), "--rate", str(rate), "--mode", mode, "--qam", str(c["qam"]), "--snr", str(snr), "--channel", str(channel), "--cfo", str(cfo), "--sro", str(sro)]
    if c["occ"] is not None: cmd += ["--occ", str(c["occ"])]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    return p.returncode == 0 and os.path.exists(path)


def one(tool, mode, tmp, tag, **kw):
    path = os.path.join(tmp, "%s.cf32" % tag)
    if not gen(tool, path, mode, SYN[mode]["rate"], **kw):
        return None
    try:
        return rx(tool, path, SYN[mode]["rate"], "cf32", verbose=False)
    finally:
        os.remove(path)


def passes(r):
    return r is not None and r["audio_ok"] >= 20 and r["audio_ok_pct"] >= 99.0


def threshold(tool, mode, tmp, channel):
    """Lowest whole dB with at least 99 % of the audio frames good (bisection; the pass/fail curve is taken as monotone)."""
    if mode == "A" and channel == 5:   # the 4 ms delay of channel 5 is longer than the 2.67 ms guard interval of mode A
        return {"threshold_db": None, "note": "n/a (delay > guard)"}
    runs = {}
    def at(s):
        if s not in runs: runs[s] = one(tool, mode, tmp, "t%s_c%d_s%d" % (mode, channel, s), snr=s, channel=channel)
        return runs[s]
    r = at(HIGH)
    if r is None: return {"threshold_db": None, "note": "no test signal"}
    if not passes(r): return {"threshold_db": None, "note": "fails at %d dB (%s%% audio ok; SNR %s Doppler %s Hz fades %s FAC %s/%s)" % (HIGH, r["audio_ok_pct"], r.get("snr_db"), r.get("doppler"), r.get("fades"), r.get("fac_ok"), r.get("fac_bad"))}
    lo, hi = LOW - 1, HIGH   # hi passes; lo fails (or is below the range)
    if passes(at(LOW)): return {"threshold_db": LOW, "note": "passes at %d dB (or lower)" % LOW}
    lo = LOW
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if passes(at(mid)): hi = mid
        else: lo = mid
    return {"threshold_db": hi, "audio_ok_pct_at": runs[hi]["audio_ok_pct"]}


def lock(tool, mode, tmp, tag, **kw):
    r = one(tool, mode, tmp, tag, snr=30, **kw)
    if r is None: return {"lock": None}
    return {"lock": r.get("state", 0) >= 1 and r["fac_ok"] > 0 if "fac_ok" in r else False, "audio_ok_pct": r["audio_ok_pct"], "snr_db": r.get("snr_db")}


def cmd_real(tool, recdir, out):
    for z in glob.glob(os.path.join(recdir, "*.zip")):
        zipfile.ZipFile(z).extractall(recdir)
    res = []
    for pat, rate, fmt in REAL:
        files = glob.glob(os.path.join(recdir, "**", pat), recursive=True)
        if not files:
            res.append({"file": pat, "error": "not found"}); continue
        wavp = os.path.join(recdir, os.path.basename(files[0]) + ".wav")
        t0 = time.time()
        r = rx(tool, files[0], rate, fmt, wav=wavp)
        r.update(file=os.path.basename(files[0]), rate=rate, wall_s=round(time.time() - t0, 1))
        res.append(r)
        print(json.dumps(r))
    json.dump({"real": res}, open(out, "w"), indent=1)


def cmd_synth(tool, mode, out):
    tmp = tempfile.mkdtemp(prefix="drmb")
    jobs = {}
    with ThreadPoolExecutor(max_workers=4) as ex:
        for ch in CHANNELS:
            jobs["thr_ch%d" % ch] = ex.submit(threshold, tool, mode, tmp, ch)
        for name, kw in (("cfo+1000", dict(cfo=1000)), ("cfo-1000", dict(cfo=-1000)), ("sro+100", dict(sro=100)), ("sro-100", dict(sro=-100))):
            jobs[name] = ex.submit(lock, tool, mode, tmp, "l%s_%s" % (mode, name), **kw)
        res = {k: f.result() for k, f in jobs.items()}
    print(json.dumps(res))
    json.dump({"synth": {mode: res}}, open(out, "w"), indent=1)


def load(d):
    out = {"real": [], "synth": {}}
    for f in sorted(glob.glob(os.path.join(d, "**", "*.json"), recursive=True)):
        j = json.load(open(f))
        out["real"] += j.get("real", [])
        out["synth"].update(j.get("synth", {}))
    return out


def fmt(v, d=None, unit=""):
    if v is None: return "-"
    s = ("%g" % v) if not isinstance(v, str) else v
    return s + unit


def delta(a, b):
    if a is None or b is None: return ""
    d = a - b
    return " (%+g)" % d if d else " (=)"


def cmd_report(out, md, specs):
    data = {k: load(v) for k, v in (s.split("=", 1) for s in specs)}
    json.dump(data, open(out, "w"), indent=1)
    new, ref = data["new"], data.get("ref")
    L = ["## DRM benchmark", ""]
    L += ["### Real recordings", "", "| file | first FAC s | first SDC s | first audio s | FAC ok/bad | SDC ok/bad | audio ok/bad | SNR dB | wav s | wav RMS | services | audio |", "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for who, d in (("new", new), ("ref", ref)):
        if d is None: continue
        for r in d["real"]:
            if "error" in r: L.append("| %s %s | %s |" % (who, r["file"], r["error"])); continue
            L.append("| %s %s | %s | %s | %s | %d/%d | %d/%d | %d/%d (%s%%) | %s | %s | %s | %s | %s |" % (who, r["file"], fmt(r["first_fac_s"]), fmt(r["first_sdc_s"]), fmt(r["first_audio_s"]),
                r.get("fac_ok", 0), r.get("fac_bad", 0), r.get("sdc_ok", 0), r.get("sdc_bad", 0), r["audio_ok"], r["audio_bad"], r["audio_ok_pct"], fmt(r.get("snr_db")), r["wav_s"], r["wav_rms"],
                "; ".join(s[:70] for s in r.get("services", [])) or "-", r.get("audio_info", "-")[:80]))
    L += ["", "### Synthetic matrix (threshold SNR in dB: lowest with at least 99 % of the audio frames good; lower is better)", ""]
    L += ["| mode | AWGN (ch 0) | ITU ch 3 | ITU ch 5 | CFO +1 kHz | CFO -1 kHz | SRO +100 ppm | SRO -100 ppm |", "|---|---|---|---|---|---|---|---|"]
    for m in sorted(new["synth"]):
        cells = []
        for k in ("thr_ch0", "thr_ch3", "thr_ch5"):
            a = new["synth"][m].get(k, {}).get("threshold_db")
            c = fmt(a) if a is not None else new["synth"][m].get(k, {}).get("note", "-")
            if ref and m in ref["synth"]: c += delta(a, ref["synth"][m].get(k, {}).get("threshold_db")) + " [ref %s]" % fmt(ref["synth"][m].get(k, {}).get("threshold_db"))
            cells.append(c)
        for k in ("cfo+1000", "cfo-1000", "sro+100", "sro-100"):
            x = new["synth"][m].get(k, {})
            c = ("locks, %s%% audio" % x["audio_ok_pct"]) if x.get("lock") else "NO LOCK"
            if ref and m in ref["synth"]:
                y = ref["synth"][m].get(k, {}); c += " [ref %s]" % (("locks, %s%%" % y["audio_ok_pct"]) if y.get("lock") else "NO LOCK")
            cells.append(c)
        L.append("| %s | %s |" % (m, " | ".join(cells)))
    open(md, "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) >= 4 and a[0] == "real": cmd_real(a[1], a[2], a[3])
    elif len(a) >= 4 and a[0] == "synth": cmd_synth(a[1], a[2], a[3])
    elif len(a) >= 4 and a[0] == "report": cmd_report(a[1], a[2], a[3:])
    else: sys.exit(__doc__)
