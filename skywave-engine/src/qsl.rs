// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Contact log, ADIF 3 export/import and awards for the simulator.
//!
//! - [`Qso`]: one logged contact (call, own call, UTC seconds, frequency in Hz,
//!   mode, signal reports, grid, distance in km).
//! - [`Log`]: ordered contact log. [`Log::add`] rejects duplicates (same call,
//!   band and mode within 10 minutes) by returning `false`.
//! - [`band_of`]: frequency in Hz to amateur band name, `None` outside bands.
//! - [`to_adif`] / [`from_adif`]: ADIF 3 text for the field subset CALL,
//!   QSO_DATE, TIME_ON, BAND, FREQ, MODE, RST_SENT, RST_RCVD, GRIDSQUARE and
//!   STATION_CALLSIGN. The parser is tolerant of unknown fields and tag case.
//! - [`prefix_continent`]: callsign prefix to continent (EU, NA, SA, AS, AF, OC).
//! - [`Award`] and [`awards`]: the awards a log has earned.

use std::collections::{HashMap, HashSet};

/// One logged contact.
#[derive(Debug, Clone, PartialEq)]
pub struct Qso {
    pub call: String,
    pub my_call: String,
    pub utc_secs: u64,
    pub freq_hz: f64,
    pub mode: String,
    pub rst_sent: String,
    pub rst_rcvd: String,
    pub grid: String,
    pub distance_km: f64,
}

/// Ordered contact log.
#[derive(Debug, Clone, Default)]
pub struct Log {
    entries: Vec<Qso>,
}

impl Log {
    /// Creates an empty log.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a contact. Returns `false` (and drops it) if the same call was
    /// worked on the same band and mode within 10 minutes of an existing entry.
    pub fn add(&mut self, q: Qso) -> bool {
        let dup = self.entries.iter().any(|e| {
            e.call.eq_ignore_ascii_case(&q.call)
                && e.mode.eq_ignore_ascii_case(&q.mode)
                && band_of(e.freq_hz) == band_of(q.freq_hz)
                && e.utc_secs.abs_diff(q.utc_secs) <= 600
        });
        if dup {
            return false;
        }
        self.entries.push(q);
        true
    }

    /// All accepted contacts, in insertion order.
    pub fn entries(&self) -> &[Qso] {
        &self.entries
    }

    /// Number of accepted contacts.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// True when the log has no contacts.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

/// Amateur band name for a frequency in Hz, or `None` outside the bands.
pub fn band_of(freq_hz: f64) -> Option<&'static str> {
    const BANDS: &[(f64, f64, &str)] = &[
        (1_800_000.0, 2_000_000.0, "160m"),
        (3_500_000.0, 4_000_000.0, "80m"),
        (5_300_000.0, 5_400_000.0, "60m"),
        (7_000_000.0, 7_300_000.0, "40m"),
        (10_100_000.0, 10_150_000.0, "30m"),
        (14_000_000.0, 14_350_000.0, "20m"),
        (18_068_000.0, 18_168_000.0, "17m"),
        (21_000_000.0, 21_450_000.0, "15m"),
        (24_890_000.0, 24_990_000.0, "12m"),
        (28_000_000.0, 29_700_000.0, "10m"),
    ];
    BANDS
        .iter()
        .find(|(lo, hi, _)| freq_hz >= *lo && freq_hz <= *hi)
        .map(|(_, _, name)| *name)
}

fn field(name: &str, value: &str) -> String {
    format!("<{}:{}>{}", name, value.len(), value)
}

/// Serialises a log as ADIF 3 text.
pub fn to_adif(log: &Log) -> String {
    let mut out = String::from("OnAir Skywave ADIF export\n");
    out.push_str(&field("ADIF_VER", "3.1.4"));
    out.push(' ');
    out.push_str(&field("PROGRAMID", "OnAir Skywave"));
    out.push_str(" <EOH>\n\n");
    for q in log.entries() {
        let (y, mo, d) = civil_from_days((q.utc_secs / 86_400) as i64);
        let sod = q.utc_secs % 86_400;
        let mut fields: Vec<(&str, String)> = vec![
            ("CALL", q.call.clone()),
            ("QSO_DATE", format!("{:04}{:02}{:02}", y, mo, d)),
            (
                "TIME_ON",
                format!("{:02}{:02}{:02}", sod / 3600, (sod % 3600) / 60, sod % 60),
            ),
        ];
        if let Some(band) = band_of(q.freq_hz) {
            fields.push(("BAND", band.to_string()));
        }
        fields.push(("FREQ", format!("{:.6}", q.freq_hz / 1.0e6)));
        fields.push(("MODE", q.mode.clone()));
        fields.push(("RST_SENT", q.rst_sent.clone()));
        fields.push(("RST_RCVD", q.rst_rcvd.clone()));
        fields.push(("GRIDSQUARE", q.grid.clone()));
        fields.push(("STATION_CALLSIGN", q.my_call.clone()));
        for (name, value) in fields.iter().filter(|(_, v)| !v.is_empty()) {
            out.push_str(&field(name, value));
            out.push(' ');
        }
        out.push_str("<EOR>\n");
    }
    out
}

/// Parses ADIF text (the subset written by [`to_adif`], plus unknown fields,
/// which are ignored). Records without a CALL are skipped.
pub fn from_adif(text: &str) -> Vec<Qso> {
    let mut out = Vec::new();
    for rec in parse_records(text) {
        let get = |k: &str| rec.get(k).map(|s| s.trim().to_string()).unwrap_or_default();
        let call = get("CALL");
        if call.is_empty() {
            continue;
        }
        let utc_secs = parse_utc(&get("QSO_DATE"), &get("TIME_ON"));
        let freq_hz = get("FREQ")
            .parse::<f64>()
            .ok()
            .map(|mhz| (mhz * 1.0e6).round())
            .unwrap_or(0.0);
        out.push(Qso {
            call,
            my_call: get("STATION_CALLSIGN"),
            utc_secs,
            freq_hz,
            mode: get("MODE"),
            rst_sent: get("RST_SENT"),
            rst_rcvd: get("RST_RCVD"),
            grid: get("GRIDSQUARE"),
            distance_km: 0.0,
        });
    }
    out
}

fn find_ci(hay: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || hay.len() < needle.len() {
        return None;
    }
    (0..=hay.len() - needle.len()).find(|&i| hay[i..i + needle.len()].eq_ignore_ascii_case(needle))
}

/// Splits ADIF text into records of upper-cased field name to value.
fn parse_records(text: &str) -> Vec<HashMap<String, String>> {
    let b = text.as_bytes();
    let mut i = find_ci(b, b"<EOH>").map(|p| p + 5).unwrap_or(0);
    let mut records = Vec::new();
    let mut cur: HashMap<String, String> = HashMap::new();
    while i < b.len() {
        if b[i] != b'<' {
            i += 1;
            continue;
        }
        let close = match b[i + 1..].iter().position(|&c| c == b'>') {
            Some(p) => i + 1 + p,
            None => break,
        };
        let inner = String::from_utf8_lossy(&b[i + 1..close]).to_string();
        let mut parts = inner.split(':');
        let name = parts.next().unwrap_or("").trim().to_ascii_uppercase();
        let len: Option<usize> = parts.next().and_then(|s| s.trim().parse().ok());
        i = close + 1;
        match len {
            Some(n) => {
                let end = (i + n).min(b.len());
                cur.insert(name, String::from_utf8_lossy(&b[i..end]).to_string());
                i = end;
            }
            None if name == "EOR" => {
                if !cur.is_empty() {
                    records.push(std::mem::take(&mut cur));
                }
            }
            None => {}
        }
    }
    if !cur.is_empty() {
        records.push(cur);
    }
    records
}

fn num(s: &str, a: usize, b: usize) -> i64 {
    s.get(a..b).and_then(|x| x.parse::<i64>().ok()).unwrap_or(0)
}

fn parse_utc(date: &str, time: &str) -> u64 {
    if date.len() < 8 {
        return 0;
    }
    let days = days_from_civil(num(date, 0, 4), num(date, 4, 6), num(date, 6, 8));
    let secs = days * 86_400 + num(time, 0, 2) * 3600 + num(time, 2, 4) * 60 + num(time, 4, 6);
    secs.max(0) as u64
}

/// Days since 1970-01-01 for a proleptic Gregorian date (Howard Hinnant's algorithm).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = if m > 2 { m - 3 } else { m + 9 };
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// Inverse of [`days_from_civil`]: (year, month, day).
fn civil_from_days(days: i64) -> (i64, i64, i64) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// Continent code for a callsign, by longest matching prefix.
pub fn prefix_continent(call: &str) -> Option<&'static str> {
    const PREFIXES: &[(&str, &str)] = &[
        ("G", "EU"), ("M", "EU"), ("F", "EU"), ("I", "EU"), ("D", "EU"),
        ("EA", "EU"), ("OH", "EU"), ("SM", "EU"), ("ON", "EU"), ("CT", "EU"),
        ("W", "NA"), ("K", "NA"), ("N", "NA"), ("VE", "NA"), ("VA", "NA"),
        ("PY", "SA"), ("LU", "SA"), ("CE", "SA"), ("HK", "SA"), ("YV", "SA"),
        ("JA", "AS"), ("HL", "AS"), ("BY", "AS"), ("VU", "AS"), ("9V", "AS"),
        ("HS", "AS"), ("YB", "AS"), ("DU", "AS"), ("4X", "AS"),
        ("ZS", "AF"), ("5N", "AF"), ("SU", "AF"), ("CN", "AF"), ("ET", "AF"),
        ("VK", "OC"), ("ZL", "OC"), ("FK", "OC"), ("FO", "OC"), ("KH6", "OC"),
        ("P2", "OC"),
    ];
    let c = call.trim().to_ascii_uppercase();
    PREFIXES
        .iter()
        .filter(|(p, _)| c.starts_with(*p))
        .max_by_key(|(p, _)| p.len())
        .map(|(_, cont)| *cont)
}

/// Awards a log can earn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Award {
    /// At least one contact.
    First,
    /// At least ten distinct callsigns worked.
    TenCallsigns,
    /// Contacts on at least five amateur bands.
    FiveBands,
    /// Contacts on all six continents (EU, NA, SA, AS, AF, OC).
    AllContinents,
    /// A contact over 10000 km.
    Dx10000,
}

/// The awards this log has earned, in enum order, each listed once.
pub fn awards(log: &Log) -> Vec<Award> {
    let entries = log.entries();
    let mut out = Vec::new();
    if !entries.is_empty() {
        out.push(Award::First);
    }
    let calls: HashSet<String> = entries
        .iter()
        .map(|q| q.call.to_ascii_uppercase())
        .collect();
    if calls.len() >= 10 {
        out.push(Award::TenCallsigns);
    }
    let bands: HashSet<&'static str> = entries.iter().filter_map(|q| band_of(q.freq_hz)).collect();
    if bands.len() >= 5 {
        out.push(Award::FiveBands);
    }
    let conts: HashSet<&'static str> = entries
        .iter()
        .filter_map(|q| prefix_continent(&q.call))
        .collect();
    if ["EU", "NA", "SA", "AS", "AF", "OC"].iter().all(|c| conts.contains(c)) {
        out.push(Award::AllContinents);
    }
    if entries.iter().any(|q| q.distance_km > 10_000.0) {
        out.push(Award::Dx10000);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk(call: &str, freq_hz: f64, utc_secs: u64, mode: &str) -> Qso {
        Qso {
            call: call.to_string(),
            my_call: "N0CALL".to_string(),
            utc_secs,
            freq_hz,
            mode: mode.to_string(),
            rst_sent: "59".to_string(),
            rst_rcvd: "57".to_string(),
            grid: "JO62QM".to_string(),
            distance_km: 0.0,
        }
    }

    #[test]
    fn adif_field_lengths_are_exact() {
        let mut log = Log::new();
        assert!(log.add(mk("K1ABC", 7_074_000.0, 1_700_000_000, "FT8")));
        let adif = to_adif(&log);
        assert!(adif.contains("<ADIF_VER:5>3.1.4"));
        assert!(adif.contains("<PROGRAMID:13>OnAir Skywave"));
        assert!(adif.contains("<EOH>"));
        assert!(adif.contains("<CALL:5>K1ABC"));
        assert!(adif.contains("<QSO_DATE:8>20231114"));
        assert!(adif.contains("<TIME_ON:6>221320"));
        assert!(adif.contains("<BAND:3>40m"));
        assert!(adif.contains("<FREQ:8>7.074000"));
        assert!(adif.contains("<MODE:3>FT8"));
        assert!(adif.contains("<RST_SENT:2>59"));
        assert!(adif.contains("<RST_RCVD:2>57"));
        assert!(adif.contains("<GRIDSQUARE:6>JO62QM"));
        assert!(adif.contains("<STATION_CALLSIGN:6>N0CALL"));
        assert!(adif.contains("<EOR>"));
    }

    #[test]
    fn adif_round_trip() {
        let mut log = Log::new();
        assert!(log.add(mk("DL1ABC", 14_074_000.0, 1_700_000_000, "FT8")));
        assert!(log.add(mk("W1AW", 7_030_000.0, 1_700_100_000, "CW")));
        let back = from_adif(&to_adif(&log));
        assert_eq!(back.len(), 2);
        for (a, b) in log.entries().iter().zip(back.iter()) {
            assert_eq!(a.call, b.call);
            assert_eq!(a.my_call, b.my_call);
            assert_eq!(a.utc_secs, b.utc_secs);
            assert_eq!(a.freq_hz, b.freq_hz);
            assert_eq!(a.mode, b.mode);
            assert_eq!(a.rst_sent, b.rst_sent);
            assert_eq!(a.rst_rcvd, b.rst_rcvd);
            assert_eq!(a.grid, b.grid);
        }
    }

    #[test]
    fn duplicates_rejected() {
        let mut log = Log::new();
        assert!(log.add(mk("DL1ABC", 7_074_000.0, 1000, "FT8")));
        assert!(!log.add(mk("DL1ABC", 7_074_000.0, 1000 + 600, "FT8")));
        assert!(!log.add(mk("dl1abc", 7_075_000.0, 1000, "FT8")));
        assert!(log.add(mk("DL1ABC", 7_074_000.0, 1000 + 601, "FT8")));
        assert!(log.add(mk("DL1ABC", 14_074_000.0, 1000, "FT8")));
        assert!(log.add(mk("DL1ABC", 7_074_000.0, 1000, "CW")));
        assert_eq!(log.len(), 4);
    }

    #[test]
    fn band_edges() {
        assert_eq!(band_of(7_074_000.0), Some("40m"));
        assert_eq!(band_of(14_200_000.0), Some("20m"));
        assert_eq!(band_of(5_000_000.0), None);
        assert_eq!(band_of(5_300_000.0), Some("60m"));
        assert_eq!(band_of(5_350_000.0), Some("60m"));
        assert_eq!(band_of(5_400_000.0), Some("60m"));
        assert_eq!(band_of(29_700_000.0), Some("10m"));
        assert_eq!(band_of(30_000_000.0), None);
    }

    #[test]
    fn prefix_table() {
        assert_eq!(prefix_continent("DL1ABC"), Some("EU"));
        assert_eq!(prefix_continent("W1AW"), Some("NA"));
        assert_eq!(prefix_continent("DU1XYZ"), Some("AS"));
        assert_eq!(prefix_continent("KH6ABC"), Some("OC"));
        assert_eq!(prefix_continent("ZZ9"), None);
    }

    #[test]
    fn award_first() {
        let mut log = Log::new();
        assert!(awards(&log).is_empty());
        log.add(mk("DL1ABC", 7_074_000.0, 0, "FT8"));
        assert_eq!(awards(&log), vec![Award::First]);
    }

    #[test]
    fn award_ten_callsigns() {
        let mut log = Log::new();
        for i in 0..9 {
            log.add(mk(&format!("K{}AB", i), 7_074_000.0, 0, "FT8"));
        }
        assert!(!awards(&log).contains(&Award::TenCallsigns));
        log.add(mk("K9AB", 7_074_000.0, 0, "FT8"));
        assert!(awards(&log).contains(&Award::TenCallsigns));
    }

    #[test]
    fn award_five_bands() {
        let mut log = Log::new();
        let freqs = [1_900_000.0, 3_600_000.0, 7_074_000.0, 14_074_000.0];
        for (i, f) in freqs.iter().enumerate() {
            log.add(mk(&format!("K{}AB", i), *f, 0, "FT8"));
        }
        assert!(!awards(&log).contains(&Award::FiveBands));
        log.add(mk("K9AB", 21_074_000.0, 0, "FT8"));
        assert!(awards(&log).contains(&Award::FiveBands));
    }

    #[test]
    fn award_all_continents() {
        let calls = ["DL1ABC", "W1AW", "PY2XX", "JA1ZZ", "ZS6XX"];
        let mut log = Log::new();
        for (i, c) in calls.iter().enumerate() {
            log.add(mk(c, 7_074_000.0, i as u64, "FT8"));
        }
        assert!(!awards(&log).contains(&Award::AllContinents));
        log.add(mk("VK2XX", 7_074_000.0, 100, "FT8"));
        assert!(awards(&log).contains(&Award::AllContinents));
    }

    #[test]
    fn award_dx_10000() {
        let mut log = Log::new();
        let mut q = mk("DL1ABC", 7_074_000.0, 0, "FT8");
        q.distance_km = 10_000.0;
        log.add(q.clone());
        assert!(!awards(&log).contains(&Award::Dx10000));
        q.call = "VK2XX".to_string();
        q.distance_km = 10_000.5;
        log.add(q);
        assert!(awards(&log).contains(&Award::Dx10000));
    }
}
