// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Live space weather from NOAA SWPC, with a disk cache and climatology
//! fallback. No networking here: the app fetches the JSON and feeds the text
//! to the parsers in this module.
//!
//! A missing field is carried as NaN so [`merge`] can fall back field by field.

use crate::real::solar_cycle::{k_index_climatology, sfi_for, smoothed_ssn_daily};
use crate::spaceweather::{k_to_a, parse_flux_json, parse_kp_json, FlareClass, SpaceWeather};

/// Data older than this is stale (Kp and X-ray).
pub const STALE_SECS: f64 = 3.0 * 3600.0;
/// Cached data older than this is discarded.
pub const CACHE_MAX_SECS: f64 = 6.0 * 3600.0;
/// Nominal flare absorption duration in hours.
const FLARE_HOURS: f64 = 3.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Live,
    Cached,
    Climatology,
}

impl Source {
    fn key(self) -> &'static str {
        match self {
            Source::Live => "live",
            Source::Cached => "cached",
            Source::Climatology => "climatology",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiveWeather {
    pub sfi: f64,
    pub ssn: f64,
    pub k_index: f64,
    pub a_index: f64,
    /// GOES long-band (0.1-0.8 nm) X-ray flux, W/m^2.
    pub xray_flux_wm2: f64,
    /// GOES >=10 MeV proton flux, pfu.
    pub proton_pfu: f64,
    pub fetched_unix: f64,
    pub source: Source,
}

/// Civil year and 1-based day of year for a Unix time.
fn year_and_doy(unix_secs: f64) -> (i32, u32) {
    let days = (unix_secs / 86400.0).floor() as i64;
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy_mar = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy_mar + 2) / 153;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = (yoe + era * 400 + if m <= 2 { 1 } else { 0 }) as i32;
    let leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
    const CUM: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    let d = (doy_mar - ((153 * mp + 2) / 5)) + 1;
    let mut doy = CUM[(m - 1) as usize] + d as u32;
    if leap && m > 2 {
        doy += 1;
    }
    (year, doy)
}

/// Letter and mantissa of a flux, rounded to one decimal ("B", 4.2).
fn class_parts(flux: f64) -> (char, f64) {
    const BANDS: [(char, f64); 5] = [('A', 1e-8), ('B', 1e-7), ('C', 1e-6), ('M', 1e-5), ('X', 1e-4)];
    let mut idx = 0;
    for (i, (_, base)) in BANDS.iter().enumerate().skip(1) {
        if flux >= *base {
            idx = i;
        }
    }
    let m = ((flux / BANDS[idx].1) * 10.0).round() / 10.0;
    if m >= 10.0 && idx < 4 {
        (BANDS[idx + 1].0, 1.0)
    } else {
        (BANDS[idx].0, m)
    }
}

impl LiveWeather {
    /// Climatological estimate for the date of `unix`.
    pub fn climatology(unix: f64) -> LiveWeather {
        let (year, doy) = year_and_doy(unix);
        let k = k_index_climatology(doy, 1);
        LiveWeather {
            sfi: sfi_for(year, doy, 1),
            ssn: smoothed_ssn_daily(year, doy),
            k_index: k,
            a_index: k_to_a(k),
            xray_flux_wm2: 3.0e-7,
            proton_pfu: 0.2,
            fetched_unix: unix,
            source: Source::Climatology,
        }
    }

    /// Flare class from the X-ray flux (C >= 1e-6, M >= 1e-5, X >= 1e-4).
    fn flare(&self) -> Option<FlareClass> {
        let f = self.xray_flux_wm2;
        if !f.is_finite() {
            None
        } else if f >= 1e-4 {
            Some(FlareClass::X)
        } else if f >= 1e-5 {
            Some(FlareClass::M)
        } else if f >= 1e-6 {
            Some(FlareClass::C)
        } else {
            None
        }
    }

    /// Space weather for the propagation model. The flare effect decays
    /// linearly over three hours from the reading time.
    pub fn to_space_weather(&self, now: f64) -> SpaceWeather {
        let age_h = self.age_secs(now).max(0.0) / 3600.0;
        let end = (FLARE_HOURS - age_h).max(0.0);
        let (flare_class, flare_end_hours) = match self.flare() {
            Some(c) if end > 0.0 => (Some(c), end),
            _ => (None, 0.0),
        };
        let k = if self.k_index.is_finite() { self.k_index.clamp(0.0, 9.0) } else { 2.0 };
        SpaceWeather {
            sfi: if self.sfi.is_finite() { self.sfi } else { 120.0 },
            k_index: k,
            a_index: if self.a_index.is_finite() { self.a_index } else { k_to_a(k) },
            flare_class,
            flare_end_hours,
        }
    }

    pub fn age_secs(&self, now: f64) -> f64 {
        now - self.fetched_unix
    }

    pub fn is_stale(&self, now: f64) -> bool {
        self.age_secs(now) > STALE_SECS
    }

    /// Simple `key=value` lines for the on-disk cache.
    pub fn to_text(&self) -> String {
        format!(
            "sfi={}\nssn={}\nk={}\na={}\nxray={}\nproton={}\nfetched={}\nsource={}\n",
            self.sfi,
            self.ssn,
            self.k_index,
            self.a_index,
            self.xray_flux_wm2,
            self.proton_pfu,
            self.fetched_unix,
            self.source.key()
        )
    }

    /// Tolerant inverse of [`LiveWeather::to_text`]: unknown or malformed
    /// lines are ignored, missing numeric fields become NaN. `None` without a
    /// usable `fetched` time.
    pub fn from_text(text: &str) -> Option<LiveWeather> {
        let mut w = LiveWeather {
            sfi: f64::NAN,
            ssn: f64::NAN,
            k_index: f64::NAN,
            a_index: f64::NAN,
            xray_flux_wm2: f64::NAN,
            proton_pfu: f64::NAN,
            fetched_unix: f64::NAN,
            source: Source::Cached,
        };
        for line in text.lines() {
            let Some((k, v)) = line.trim().split_once('=') else { continue };
            let (k, v) = (k.trim().to_ascii_lowercase(), v.trim());
            let num = v.parse::<f64>().unwrap_or(f64::NAN);
            match k.as_str() {
                "sfi" => w.sfi = num,
                "ssn" => w.ssn = num,
                "k" => w.k_index = num,
                "a" => w.a_index = num,
                "xray" => w.xray_flux_wm2 = num,
                "proton" => w.proton_pfu = num,
                "fetched" => w.fetched_unix = num,
                "source" => {
                    w.source = match v.to_ascii_lowercase().as_str() {
                        "live" => Source::Live,
                        "climatology" => Source::Climatology,
                        _ => Source::Cached,
                    }
                }
                _ => {}
            }
        }
        if w.fetched_unix.is_finite() {
            Some(w)
        } else {
            None
        }
    }

    /// Class label for a flux: letter plus one decimal ("B4.2", "X1.5").
    pub fn xray_class_label(flux: f64) -> String {
        if !flux.is_finite() || flux < 0.0 {
            return "--".to_string();
        }
        let (c, m) = class_parts(flux);
        format!("{c}{m:.1}")
    }

    /// One-line summary, e.g. "SFI 142 | K 2 | X-ray B4 | Protons quiet | live, 3 min old".
    pub fn describe(&self, now: f64) -> String {
        let n = |v: f64| if v.is_finite() { format!("{:.0}", v) } else { "?".to_string() };
        let xr = if self.xray_flux_wm2.is_finite() {
            let (c, m) = class_parts(self.xray_flux_wm2);
            format!("{c}{}", m.floor() as u32)
        } else {
            "?".to_string()
        };
        let p = self.proton_pfu;
        let prot = if !p.is_finite() {
            "?"
        } else if p < 10.0 {
            "quiet"
        } else if p < 100.0 {
            "S1"
        } else if p < 1e3 {
            "S2"
        } else if p < 1e4 {
            "S3"
        } else if p < 1e5 {
            "S4"
        } else {
            "S5"
        };
        let age = self.age_secs(now).max(0.0);
        let age_s = if age < 3600.0 {
            format!("{:.0} min old", (age / 60.0).floor())
        } else {
            format!("{:.0} h old", (age / 3600.0).floor())
        };
        let src = match self.source {
            Source::Live => format!("live, {age_s}"),
            Source::Cached => format!("cached, {age_s}"),
            Source::Climatology => "climatology estimate".to_string(),
        };
        format!("SFI {} | K {} | X-ray {} | Protons {} | {}", n(self.sfi), n(self.k_index), xr, prot, src)
    }
}

/// Choose the best data: fresh live, else cached/live younger than six
/// hours, else climatology; fields that are NaN fall through to the next
/// candidate, so a missing proton value never discards good Kp.
pub fn merge(live: Option<LiveWeather>, cached: Option<LiveWeather>, now: f64) -> LiveWeather {
    let mut cands: Vec<LiveWeather> = Vec::new();
    for w in [live, cached].into_iter().flatten() {
        if w.age_secs(now) <= CACHE_MAX_SECS {
            cands.push(w);
        }
    }
    cands.sort_by(|a, b| b.fetched_unix.partial_cmp(&a.fetched_unix).unwrap_or(std::cmp::Ordering::Equal));
    let clim = LiveWeather::climatology(now);
    let Some(first) = cands.first().copied() else { return clim };
    let pick = |f: fn(&LiveWeather) -> f64| -> f64 {
        cands.iter().map(f).find(|v| v.is_finite()).unwrap_or_else(|| f(&clim))
    };
    let fresh_live = live.map_or(false, |l| l.fetched_unix == first.fetched_unix && !l.is_stale(now));
    let k = pick(|w| w.k_index);
    let a_known = cands.iter().map(|w| w.a_index).find(|v| v.is_finite());
    LiveWeather {
        sfi: pick(|w| w.sfi),
        ssn: pick(|w| w.ssn),
        k_index: k,
        a_index: a_known.unwrap_or_else(|| k_to_a(k)),
        xray_flux_wm2: pick(|w| w.xray_flux_wm2),
        proton_pfu: pick(|w| w.proton_pfu),
        fetched_unix: first.fetched_unix,
        source: if fresh_live { Source::Live } else { Source::Cached },
    }
}

// ---------------------------------------------------------------------------
// NOAA JSON helpers (flat arrays of flat objects).

type Obj = Vec<(String, String)>;

/// Split a JSON array of flat objects into (key, value) pairs; string values
/// are returned without their quotes.
fn objects(text: &str) -> Vec<Obj> {
    let b: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        if b[i] != '{' {
            i += 1;
            continue;
        }
        i += 1;
        let mut fields = Vec::new();
        loop {
            while i < b.len() && (b[i].is_whitespace() || b[i] == ',') {
                i += 1;
            }
            if i >= b.len() || b[i] != '"' {
                break;
            }
            let (key, ni) = read_str(&b, i);
            i = ni;
            while i < b.len() && (b[i].is_whitespace() || b[i] == ':') {
                i += 1;
            }
            let val = if i < b.len() && b[i] == '"' {
                let (s, ni) = read_str(&b, i);
                i = ni;
                s
            } else {
                let st = i;
                while i < b.len() && !matches!(b[i], ',' | '}' | ']') {
                    i += 1;
                }
                b[st..i].iter().collect::<String>().trim().to_string()
            };
            fields.push((key, val));
        }
        while i < b.len() && b[i] != '}' {
            i += 1;
        }
        i += 1;
        out.push(fields);
    }
    out
}

fn read_str(b: &[char], mut i: usize) -> (String, usize) {
    i += 1;
    let mut s = String::new();
    while i < b.len() && b[i] != '"' {
        if b[i] == '\\' && i + 1 < b.len() {
            i += 1;
        }
        s.push(b[i]);
        i += 1;
    }
    (s, i + 1)
}

fn field<'a>(o: &'a Obj, names: &[&str]) -> Option<&'a str> {
    o.iter()
        .find(|(k, _)| names.iter().any(|n| k.eq_ignore_ascii_case(n)))
        .map(|(_, v)| v.as_str())
}

fn num(o: &Obj, names: &[&str]) -> Option<f64> {
    field(o, names)?.trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Latest GOES X-ray flux (W/m^2). Flare classes are defined on the long
/// band (0.1-0.8 nm), which is preferred; any band is the fallback.
pub fn parse_xray_json(text: &str) -> Option<f64> {
    let objs = objects(text);
    let best = |long_only: bool| {
        objs.iter().rev().find_map(|o| {
            if long_only && !field(o, &["energy"]).map_or(false, |e| e.contains("0.1-0.8")) {
                return None;
            }
            num(o, &["flux"]).filter(|f| *f > 0.0)
        })
    };
    best(true).or_else(|| best(false))
}

/// Latest >=10 MeV GOES integral proton flux (pfu).
pub fn parse_proton_json(text: &str) -> Option<f64> {
    objects(text).iter().rev().find_map(|o| {
        let e = field(o, &["energy"])?.replace(' ', "");
        if e != ">=10MeV" {
            return None;
        }
        num(o, &["flux"]).filter(|f| *f >= 0.0)
    })
}

/// Latest sunspot number from the SWPC observed solar cycle indices.
pub fn parse_sunspot_json(text: &str) -> Option<f64> {
    objects(text).iter().rev().find_map(|o| {
        num(o, &["ssn", "sunspot_number", "observed_swpc_ssn", "swpc_ssn"]).filter(|v| *v >= 0.0)
    })
}

/// Build a [`LiveWeather`] from the raw NOAA bodies (any may be missing or
/// garbage); `None` when nothing at all was usable.
pub fn from_noaa(
    kp: Option<&str>,
    flux: Option<&str>,
    xray: Option<&str>,
    proton: Option<&str>,
    sunspot: Option<&str>,
    now: f64,
) -> Option<LiveWeather> {
    let k = kp.and_then(parse_kp_json);
    let sfi = flux.and_then(parse_flux_json);
    let x = xray.and_then(parse_xray_json);
    let p = proton.and_then(parse_proton_json);
    let s = sunspot.and_then(parse_sunspot_json);
    if k.is_none() && sfi.is_none() && x.is_none() && p.is_none() && s.is_none() {
        return None;
    }
    let nan = f64::NAN;
    Some(LiveWeather {
        sfi: sfi.unwrap_or(nan),
        ssn: s.unwrap_or(nan),
        k_index: k.unwrap_or(nan),
        a_index: k.map(k_to_a).unwrap_or(nan),
        xray_flux_wm2: x.unwrap_or(nan),
        proton_pfu: p.unwrap_or(nan),
        fetched_unix: now,
        source: Source::Live,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOW: f64 = 1_795_000_000.0;

    const XRAY: &str = r#"[
{"time_tag": "2026-11-23T10:15:00Z", "satellite": 18, "flux": 9.9e-10, "observed_flux": 7.0e-09, "electron_correction": 6.9e-09, "electron_contaminaton": true, "energy": "0.05-0.4nm"},
{"time_tag": "2026-11-23T10:15:00Z", "satellite": 18, "flux": 1.8e-07, "observed_flux": 1.85e-07, "electron_correction": 3.4e-09, "electron_contaminaton": false, "energy": "0.1-0.8nm"},
{"time_tag": "2026-11-23T10:16:00Z", "satellite": 18, "flux": 9.999999717180685e-10, "observed_flux": 7.05e-09, "electron_correction": 6.9e-09, "electron_contaminaton": true, "energy": "0.05-0.4nm"},
{"time_tag": "2026-11-23T10:16:00Z", "satellite": 18, "flux": 4.2e-07, "observed_flux": 4.25e-07, "electron_correction": 3.4e-09, "electron_contaminaton": false, "energy": "0.1-0.8nm"}]"#;

    const PROTON: &str = r#"[
{"time_tag": "2026-11-22T22:25:00Z", "satellite": 18, "flux": 0.2043, "energy": ">=60 MeV"},
{"time_tag": "2026-11-22T22:30:00Z", "satellite": 18, "flux": 19.8, "energy": ">=1 MeV"},
{"time_tag": "2026-11-22T22:30:00Z", "satellite": 18, "flux": 0.2445, "energy": ">=10 MeV"},
{"time_tag": "2026-11-22T22:30:00Z", "satellite": 18, "flux": 0.188, "energy": ">=100 MeV"}]"#;

    const SSN: &str = r#"[{"time-tag":"2026-09","ssn":88.1,"smoothed_ssn":90.0},{"time-tag":"2026-10","ssn":95.5,"smoothed_ssn":91.0}]"#;

    fn lw(age: f64, k: f64, proton: f64, src: Source) -> LiveWeather {
        LiveWeather {
            sfi: 150.0,
            ssn: 100.0,
            k_index: k,
            a_index: 7.0,
            xray_flux_wm2: 2e-7,
            proton_pfu: proton,
            fetched_unix: NOW - age,
            source: src,
        }
    }

    #[test]
    fn xray_labels_and_thresholds() {
        assert_eq!(LiveWeather::xray_class_label(4.2e-7), "B4.2");
        assert_eq!(LiveWeather::xray_class_label(1.5e-4), "X1.5");
        assert_eq!(LiveWeather::xray_class_label(2.0e-5), "M2.0");
        assert_eq!(LiveWeather::xray_class_label(3.1e-6), "C3.1");
        assert_eq!(LiveWeather::xray_class_label(5.0e-8), "A5.0");
        assert_eq!(LiveWeather::xray_class_label(9.99e-7), "C1.0");
        assert_eq!(LiveWeather::xray_class_label(f64::NAN), "--");
    }

    #[test]
    fn flare_classes_map_to_space_weather() {
        let mut w = lw(0.0, 2.0, 0.1, Source::Live);
        for (f, c) in [
            (5e-7, None),
            (2e-6, Some(FlareClass::C)),
            (3e-5, Some(FlareClass::M)),
            (2e-4, Some(FlareClass::X)),
        ] {
            w.xray_flux_wm2 = f;
            assert_eq!(w.to_space_weather(NOW).flare_class, c, "{f}");
        }
        w.xray_flux_wm2 = 2e-4;
        let sw = w.to_space_weather(NOW);
        assert!((sw.flare_end_hours - 3.0).abs() < 1e-9);
        assert!(sw.absorption_factor(true, 40.0) > 3.0);
        // The flare has decayed away after four hours.
        assert_eq!(w.to_space_weather(NOW + 4.0 * 3600.0).flare_class, None);
    }

    #[test]
    fn parsers_on_fixtures() {
        assert_eq!(parse_xray_json(XRAY), Some(4.2e-7));
        assert_eq!(parse_proton_json(PROTON), Some(0.2445));
        assert_eq!(parse_sunspot_json(SSN), Some(95.5));
    }

    #[test]
    fn parsers_on_garbage() {
        for g in ["", "nope", "[]", "{}", "[{\"flux\":", "[1,2,3]", "[{\"energy\":\">=10 MeV\"}]", "\u{0}\u{1}"] {
            assert_eq!(parse_xray_json(g), None, "{g}");
            assert_eq!(parse_proton_json(g), None, "{g}");
            assert_eq!(parse_sunspot_json(g), None, "{g}");
        }
        assert!(from_noaa(Some("x"), None, Some("y"), None, None, NOW).is_none());
    }

    #[test]
    fn xray_falls_back_to_any_band() {
        let t = r#"[{"flux": 3e-6, "energy": "0.05-0.4nm"}]"#;
        assert_eq!(parse_xray_json(t), Some(3e-6));
    }

    #[test]
    fn merge_fresh_live_wins() {
        let m = merge(Some(lw(600.0, 3.0, 0.5, Source::Live)), Some(lw(7200.0, 6.0, 9.0, Source::Cached)), NOW);
        assert_eq!(m.source, Source::Live);
        assert_eq!(m.k_index, 3.0);
    }

    #[test]
    fn merge_stale_live_uses_cache_or_climatology() {
        let m = merge(Some(lw(4.0 * 3600.0, 6.0, 1.0, Source::Live)), Some(lw(3600.0, 3.0, 0.5, Source::Cached)), NOW);
        assert_eq!(m.source, Source::Cached);
        assert_eq!(m.k_index, 3.0);
        let m = merge(None, Some(lw(5.0 * 3600.0, 4.0, 0.5, Source::Cached)), NOW);
        assert_eq!((m.source, m.k_index), (Source::Cached, 4.0));
        let m = merge(None, Some(lw(7.0 * 3600.0, 4.0, 0.5, Source::Cached)), NOW);
        assert_eq!(m.source, Source::Climatology);
        assert_eq!(merge(None, None, NOW).source, Source::Climatology);
        let m = merge(Some(lw(4.0 * 3600.0, 5.0, 0.5, Source::Live)), None, NOW);
        assert_eq!((m.source, m.k_index), (Source::Cached, 5.0));
    }

    #[test]
    fn merge_is_field_wise() {
        let mut live = lw(60.0, 5.0, f64::NAN, Source::Live);
        live.sfi = f64::NAN;
        let cached = lw(3600.0, 1.0, 3.0, Source::Cached);
        let m = merge(Some(live), Some(cached), NOW);
        assert_eq!(m.source, Source::Live);
        assert_eq!(m.k_index, 5.0);
        assert_eq!(m.proton_pfu, 3.0);
        assert_eq!(m.sfi, 150.0);
        let mut live = lw(60.0, 5.0, f64::NAN, Source::Live);
        live.xray_flux_wm2 = f64::NAN;
        let m = merge(Some(live), None, NOW);
        assert_eq!(m.k_index, 5.0);
        assert!(m.proton_pfu.is_finite() && m.xray_flux_wm2.is_finite());
    }

    #[test]
    fn text_round_trip_and_tolerance() {
        let w = lw(100.0, 3.33, 0.25, Source::Live);
        assert_eq!(LiveWeather::from_text(&w.to_text()), Some(w));
        let t = "# cache\n junk \nsfi = 99.5\nk=2\nfetched=1000\nbogus=1\nxray=oops\n";
        let r = LiveWeather::from_text(t).unwrap();
        assert_eq!((r.sfi, r.k_index, r.fetched_unix), (99.5, 2.0, 1000.0));
        assert!(r.xray_flux_wm2.is_nan() && r.proton_pfu.is_nan());
        assert!(LiveWeather::from_text("sfi=1").is_none());
        assert!(LiveWeather::from_text("").is_none());
    }

    #[test]
    fn climatology_is_continuous_and_sane() {
        let a = LiveWeather::climatology(NOW);
        let b = LiveWeather::climatology(NOW + 60.0);
        assert!((a.sfi - b.sfi).abs() < 30.0);
        for d in 0..365 {
            let c = LiveWeather::climatology(NOW + d as f64 * 86400.0);
            assert!((65.0..=300.0).contains(&c.sfi), "{}", c.sfi);
            assert!((0.0..=9.0).contains(&c.k_index));
            assert_eq!(c.source, Source::Climatology);
        }
        let n = LiveWeather::climatology(NOW + 86400.0);
        assert!((a.sfi - n.sfi).abs() < 40.0);
    }

    #[test]
    fn staleness_and_age() {
        let w = lw(2.0 * 3600.0, 2.0, 0.1, Source::Live);
        assert!(!w.is_stale(NOW));
        assert!(w.is_stale(NOW + 2.0 * 3600.0));
        assert_eq!(w.age_secs(NOW), 7200.0);
    }

    #[test]
    fn describe_wording() {
        let mut w = lw(180.0, 2.4, 0.1, Source::Live);
        w.sfi = 142.0;
        w.xray_flux_wm2 = 4.2e-7;
        assert_eq!(w.describe(NOW), "SFI 142 | K 2 | X-ray B4 | Protons quiet | live, 3 min old");
        w.proton_pfu = 50.0;
        w.source = Source::Cached;
        assert!(w.describe(NOW).contains("Protons S1"));
        assert!(w.describe(NOW).ends_with("cached, 3 min old"));
        assert!(LiveWeather::climatology(NOW).describe(NOW).ends_with("climatology estimate"));
    }

    #[test]
    fn from_noaa_builds_partial() {
        let w = from_noaa(None, None, Some(XRAY), Some(PROTON), None, NOW).unwrap();
        assert_eq!(w.xray_flux_wm2, 4.2e-7);
        assert!(w.k_index.is_nan());
        assert_eq!(w.source, Source::Live);
    }
}
