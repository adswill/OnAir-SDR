// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Space weather inputs and their effects on HF propagation.
//!
//! - [`SpaceWeather`]: `sfi`, `k_index` (0..9), `a_index`, optional
//!   [`FlareClass`] and `flare_end_hours` (hours until the flare ends).
//!   `Default` is SFI 120, K 2.
//! - Parsers for public NOAA SWPC JSON products (no network access here; the
//!   caller supplies the text): [`parse_kp_json`] (planetary K index, array of
//!   objects with `Kp`, or the older array-of-arrays with a header row) and
//!   [`parse_flux_json`] (10.7 cm flux, array of objects with `flux`, newest
//!   first, or array-of-arrays). Both return `None` on garbage, never panic.
//! - [`k_to_a`]: standard K to a-index table, linearly interpolated.
//! - [`SpaceWeather::absorption_factor`], [`SpaceWeather::muf_factor`],
//!   [`SpaceWeather::aurora_flutter_hz`]: propagation effects.
//! - [`scenario`]: named presets "quiet", "active", "storm", "flare".

/// Solar flare class (X-ray flux class).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlareClass {
    C,
    M,
    X,
}

/// Current space weather conditions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpaceWeather {
    /// Solar flux index (10.7 cm), sfu.
    pub sfi: f64,
    /// Planetary K index, 0..9.
    pub k_index: f64,
    /// Planetary a index.
    pub a_index: f64,
    /// Flare in progress, if any.
    pub flare_class: Option<FlareClass>,
    /// Hours until the flare ends (0 when none).
    pub flare_end_hours: f64,
}

impl Default for SpaceWeather {
    fn default() -> Self {
        SpaceWeather {
            sfi: 120.0,
            k_index: 2.0,
            a_index: k_to_a(2.0),
            flare_class: None,
            flare_end_hours: 0.0,
        }
    }
}

/// Nominal duration (hours) over which a flare's absorption decays.
const FLARE_DURATION_H: f64 = 3.0;

/// Standard K to a table (K 0..9).
const A_TABLE: [f64; 10] = [0.0, 3.0, 7.0, 15.0, 27.0, 48.0, 80.0, 140.0, 240.0, 400.0];

/// Convert a K index (clamped to 0..9) to an a index by table interpolation.
pub fn k_to_a(k: f64) -> f64 {
    if !k.is_finite() {
        return A_TABLE[0];
    }
    let k = k.clamp(0.0, 9.0);
    let lo = k.floor() as usize;
    if lo >= 9 {
        return A_TABLE[9];
    }
    let frac = k - lo as f64;
    A_TABLE[lo] + (A_TABLE[lo + 1] - A_TABLE[lo]) * frac
}

impl SpaceWeather {
    /// Multiplier on D-layer absorption. Flares act only on the sunlit side:
    /// M scales 1.5..2.0 and X 3.0..6.0, strongest at onset, decaying
    /// to 1.0 as the flare ends. C flares and the night side are unaffected.
    pub fn absorption_factor(&self, day_side: bool, _lat_deg: f64) -> f64 {
        if !day_side || !self.flare_end_hours.is_finite() || self.flare_end_hours <= 0.0 {
            return 1.0;
        }
        let (lo, hi) = match self.flare_class {
            Some(FlareClass::M) => (1.5, 2.0),
            Some(FlareClass::X) => (3.0, 6.0),
            _ => return 1.0,
        };
        let f = (self.flare_end_hours / FLARE_DURATION_H).clamp(0.0, 1.0);
        lo + (hi - lo) * f
    }

    /// Multiplier on MUF. Storms (K >= 5) depress the MUF at high latitudes
    /// (0.85 down to 0.6), mildly at mid latitudes (1.0 down to 0.9), and not
    /// at low latitudes.
    pub fn muf_factor(&self, lat_deg: f64) -> f64 {
        let a = lat_deg.abs();
        let k = self.k_index;
        if !(k >= 5.0) || !(a > 30.0) {
            return 1.0;
        }
        let s = ((k - 5.0) / 4.0).clamp(0.0, 1.0);
        if a > 50.0 {
            0.85 - 0.25 * s
        } else {
            1.0 - 0.1 * s
        }
    }

    /// Extra Doppler spread (Hz) from auroral flutter; 0 for K < 4 or
    /// |lat| < 45, rising to 20 Hz at K 9 and high latitude.
    pub fn aurora_flutter_hz(&self, lat_deg: f64) -> f64 {
        let a = lat_deg.abs();
        let k = self.k_index;
        if !(k >= 4.0) || !(a >= 45.0) {
            return 0.0;
        }
        let kf = ((k - 3.0) / 6.0).clamp(0.0, 1.0);
        let lf = 0.3 + 0.7 * ((a - 45.0) / 20.0).clamp(0.0, 1.0);
        20.0 * kf * lf
    }
}

/// Named presets: "quiet", "active", "storm", "flare".
pub fn scenario(name: &str) -> Option<SpaceWeather> {
    let base = |sfi: f64, k: f64| SpaceWeather {
        sfi,
        k_index: k,
        a_index: k_to_a(k),
        flare_class: None,
        flare_end_hours: 0.0,
    };
    match name.trim().to_ascii_lowercase().as_str() {
        "quiet" => Some(base(90.0, 1.0)),
        "active" => Some(base(150.0, 4.0)),
        "storm" => Some(base(140.0, 7.0)),
        "flare" => Some(SpaceWeather {
            flare_class: Some(FlareClass::X),
            flare_end_hours: 2.0,
            ..base(160.0, 2.0)
        }),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Tiny tolerant JSON scanner (std only).

#[derive(Debug, Clone)]
enum Val {
    Null,
    Num(f64),
    Str(String),
    Arr(Vec<Val>),
    Obj(Vec<(String, Val)>),
}

struct Scan<'a> {
    b: &'a [u8],
    i: usize,
}

const MAX_DEPTH: usize = 16;

impl<'a> Scan<'a> {
    fn ws(&mut self) {
        while let Some(&c) = self.b.get(self.i) {
            if c.is_ascii_whitespace() || c == b',' {
                self.i += 1;
            } else {
                break;
            }
        }
    }

    fn string(&mut self) -> Option<String> {
        // Assumes current byte is the opening quote.
        self.i += 1;
        let mut out: Vec<u8> = Vec::new();
        loop {
            let c = *self.b.get(self.i)?;
            self.i += 1;
            match c {
                b'"' => return Some(String::from_utf8_lossy(&out).into_owned()),
                b'\\' => {
                    let e = *self.b.get(self.i)?;
                    self.i += 1;
                    match e {
                        b'n' => out.push(b'\n'),
                        b't' => out.push(b'\t'),
                        b'r' => out.push(b'\r'),
                        b'u' => {
                            // Skip the 4 hex digits; keep a placeholder.
                            self.i = (self.i + 4).min(self.b.len());
                            out.push(b'?');
                        }
                        other => out.push(other),
                    }
                }
                _ => out.push(c),
            }
        }
    }

    fn value(&mut self, depth: usize) -> Option<Val> {
        if depth > MAX_DEPTH {
            return None;
        }
        self.ws();
        let c = *self.b.get(self.i)?;
        match c {
            b'[' => {
                self.i += 1;
                let mut v = Vec::new();
                loop {
                    self.ws();
                    match *self.b.get(self.i)? {
                        b']' => {
                            self.i += 1;
                            return Some(Val::Arr(v));
                        }
                        _ => v.push(self.value(depth + 1)?),
                    }
                }
            }
            b'{' => {
                self.i += 1;
                let mut v = Vec::new();
                loop {
                    self.ws();
                    match *self.b.get(self.i)? {
                        b'}' => {
                            self.i += 1;
                            return Some(Val::Obj(v));
                        }
                        b'"' => {
                            let k = self.string()?;
                            self.ws();
                            if *self.b.get(self.i)? != b':' {
                                return None;
                            }
                            self.i += 1;
                            v.push((k, self.value(depth + 1)?));
                        }
                        _ => return None,
                    }
                }
            }
            b'"' => self.string().map(Val::Str),
            _ => {
                let start = self.i;
                while let Some(&c) = self.b.get(self.i) {
                    if c.is_ascii_alphanumeric() || matches!(c, b'+' | b'-' | b'.') {
                        self.i += 1;
                    } else {
                        break;
                    }
                }
                let tok = std::str::from_utf8(self.b.get(start..self.i)?).ok()?;
                if tok.is_empty() {
                    return None;
                }
                if tok == "null" {
                    return Some(Val::Null);
                }
                if tok == "true" || tok == "false" {
                    return Some(Val::Null);
                }
                tok.parse::<f64>().ok().map(Val::Num)
            }
        }
    }
}

fn parse_json(text: &str) -> Option<Val> {
    let mut s = Scan { b: text.as_bytes(), i: 0 };
    s.value(0)
}

fn as_num(v: &Val) -> Option<f64> {
    let n = match v {
        Val::Num(n) => *n,
        Val::Str(s) => s.trim().parse::<f64>().ok()?,
        _ => return None,
    };
    if n.is_finite() {
        Some(n)
    } else {
        None
    }
}

/// Find the column index of the first header cell containing one of `names`
/// (case-insensitive), if `row` looks like a header (all strings).
fn header_col(row: &[Val], names: &[&str]) -> Option<usize> {
    row.iter().position(|c| match c {
        Val::Str(s) => {
            let l = s.to_ascii_lowercase();
            names.iter().any(|n| l == *n)
        }
        _ => false,
    })
}

fn obj_field(fields: &[(String, Val)], names: &[&str]) -> Option<f64> {
    fields
        .iter()
        .find(|(k, _)| {
            let l = k.to_ascii_lowercase();
            names.iter().any(|n| l == *n)
        })
        .and_then(|(_, v)| as_num(v))
}

/// Extract one value per row (in file order), tolerant of both shapes.
fn column_values(text: &str, names: &[&str], default_col: usize) -> Option<Vec<f64>> {
    let rows = match parse_json(text)? {
        Val::Arr(r) => r,
        _ => return None,
    };
    let mut col = default_col;
    let mut out = Vec::new();
    for (idx, row) in rows.iter().enumerate() {
        match row {
            Val::Obj(f) => {
                if let Some(x) = obj_field(f, names) {
                    out.push(x);
                }
            }
            Val::Arr(cells) => {
                if idx == 0 {
                    if let Some(c) = header_col(cells, names) {
                        col = c;
                        continue;
                    }
                }
                if let Some(x) = cells.get(col).and_then(as_num) {
                    out.push(x);
                }
            }
            _ => {}
        }
    }
    Some(out)
}

/// Parse NOAA planetary K index JSON; returns the last row's Kp (0..9).
/// Accepts an array of objects (`"Kp"` key) or an array of arrays with a
/// header row. Returns `None` on anything unusable.
pub fn parse_kp_json(text: &str) -> Option<f64> {
    column_values(text, &["kp", "kp_index"], 1)?
        .into_iter()
        .rev()
        .find(|k| (0.0..=9.0).contains(k))
}

/// Parse NOAA 10.7 cm flux JSON; returns the most recent flux. SWPC lists
/// newest first, so the first usable row is returned. Accepts an array of
/// objects (`"flux"` key) or an array of arrays with a header row.
pub fn parse_flux_json(text: &str) -> Option<f64> {
    column_values(text, &["flux", "f107", "observed_flux"], 1)?
        .into_iter()
        .find(|f| *f > 0.0 && *f < 1000.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kp_objects() {
        let t = r#"[{"time_tag":"2026-11-23T03:00:00","Kp":0.33,"a_running":2,"station_count":8},
                    {"time_tag":"2026-11-23T06:00:00","Kp":5.67,"a_running":0,"station_count":8}]"#;
        assert_eq!(parse_kp_json(t), Some(5.67));
    }

    #[test]
    fn kp_arrays() {
        let t = r#"[["time_tag","Kp","a_running","station_count"],
                    ["2026-11-23 00:00:00.000","1.33","5","8"],
                    ["2026-11-23 03:00:00.000","3.00","15","8"]]"#;
        assert_eq!(parse_kp_json(t), Some(3.0));
    }

    #[test]
    fn flux_objects_newest_first() {
        let t = r#"[{"time_tag":"2026-11-22T22:00:00","frequency":2800,"flux":9.300000000000000e+001,"ninety_day_mean":null},
                    {"time_tag":"2026-11-22T20:00:00","frequency":2800,"flux":9.400000000000000e+001}]"#;
        assert_eq!(parse_flux_json(t), Some(93.0));
    }

    #[test]
    fn flux_arrays() {
        let t = r#"[["time_tag","flux"],["2026-11-22 22:00","101.5"],["2026-11-22 20:00","99"]]"#;
        assert_eq!(parse_flux_json(t), Some(101.5));
    }

    #[test]
    fn garbage_is_none() {
        for g in [
            "", "   ", "not json", "{", "[", "[[", "[{\"Kp\":", "\"", "[1,2,3]", "{}", "[]",
            "[{\"Kp\":\"abc\"}]", "[{\"Kp\":99}]", "[\"\\", "\u{0}\u{1}\u{ff}",
        ] {
            assert_eq!(parse_kp_json(g), None, "kp {:?}", g);
            assert_eq!(parse_flux_json(g), None, "flux {:?}", g);
        }
        let deep = "[".repeat(5000);
        assert_eq!(parse_kp_json(&deep), None);
    }

    #[test]
    fn k_to_a_table() {
        let exp = [0.0, 3.0, 7.0, 15.0, 27.0, 48.0, 80.0, 140.0, 240.0, 400.0];
        for (k, a) in exp.iter().enumerate() {
            assert_eq!(k_to_a(k as f64), *a);
        }
        assert_eq!(k_to_a(2.5), 11.0);
        assert_eq!(k_to_a(-1.0), 0.0);
        assert_eq!(k_to_a(12.0), 400.0);
    }

    #[test]
    fn default_values() {
        let d = SpaceWeather::default();
        assert_eq!(d.sfi, 120.0);
        assert_eq!(d.k_index, 2.0);
        assert!(d.flare_class.is_none());
    }

    #[test]
    fn flare_night_side_unaffected() {
        let w = scenario("flare").unwrap();
        assert_eq!(w.absorption_factor(false, 40.0), 1.0);
        assert!(w.absorption_factor(true, 40.0) >= 3.0);
    }

    #[test]
    fn flare_decays_and_classes() {
        let mut w = scenario("flare").unwrap();
        let strong = w.absorption_factor(true, 0.0);
        w.flare_end_hours = 0.5;
        let weak = w.absorption_factor(true, 0.0);
        assert!(strong > weak && weak >= 3.0);
        w.flare_end_hours = 0.0;
        assert_eq!(w.absorption_factor(true, 0.0), 1.0);
        w.flare_end_hours = 3.0;
        w.flare_class = Some(FlareClass::M);
        let m = w.absorption_factor(true, 0.0);
        assert!((1.5..=2.0).contains(&m));
        w.flare_class = Some(FlareClass::X);
        assert!(w.absorption_factor(true, 0.0) > m);
    }

    #[test]
    fn storm_muf_monotonic() {
        let mut prev = 1.0;
        for k in 0..=9 {
            let w = SpaceWeather { k_index: k as f64, ..Default::default() };
            let f = w.muf_factor(65.0);
            assert!(f <= prev + 1e-12);
            prev = f;
            assert_eq!(w.muf_factor(10.0), 1.0);
        }
        let w = SpaceWeather { k_index: 5.0, ..Default::default() };
        assert!((0.6..=0.85).contains(&w.muf_factor(65.0)));
        assert!((0.9..=1.0).contains(&w.muf_factor(40.0)));
        let w9 = SpaceWeather { k_index: 9.0, ..Default::default() };
        assert!((w9.muf_factor(65.0) - 0.6).abs() < 1e-9);
    }

    #[test]
    fn aurora_flutter_behavior() {
        let q = SpaceWeather { k_index: 3.0, ..Default::default() };
        assert_eq!(q.aurora_flutter_hz(70.0), 0.0);
        let mut prev = 0.0;
        for k in 4..=9 {
            let w = SpaceWeather { k_index: k as f64, ..Default::default() };
            let h = w.aurora_flutter_hz(70.0);
            assert!(h >= prev && h <= 20.0);
            prev = h;
            assert_eq!(w.aurora_flutter_hz(30.0), 0.0);
        }
        assert!(prev > 15.0);
    }

    #[test]
    fn presets_exist() {
        for n in ["quiet", "active", "storm", "flare"] {
            assert!(scenario(n).is_some(), "{}", n);
        }
        assert!(scenario("nope").is_none());
        assert!(scenario("storm").unwrap().k_index >= 5.0);
        assert!(scenario("flare").unwrap().flare_class.is_some());
    }
}
