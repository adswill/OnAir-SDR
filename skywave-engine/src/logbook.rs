// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Persistent logbook built on [`crate::qsl`].
//!
//! - [`Logbook`]: stored contacts with validation and duplicate rejection.
//!   [`Logbook::new`] has no clock, so the future-time check is off until
//!   [`Logbook::set_now`] is called.
//! - [`Logbook::load`] / [`Logbook::save`]: ADIF text (via `qsl::to_adif` and
//!   `qsl::from_adif`) plus a `#skywave version=1` header and `#dist` sidecar
//!   lines carrying distance, which ADIF does not hold.
//! - [`AddResult`], [`SortKey`], [`LogStats`]: result and query types.
//! - [`Logbook::search`], [`Logbook::stats`], [`Logbook::needed_bands`],
//!   [`Logbook::export_cabrillo`] (CW, PH and RY lines only),
//!   [`Logbook::import_adif_merge`] (returns added and skipped counts; skipped
//!   covers duplicates and invalid records).

use crate::qsl::{self, band_of, prefix_continent, Log, Qso};
use std::collections::{HashMap, HashSet};

/// HF bands in ascending frequency order.
const HF_BANDS: &[&str] = &[
    "160m", "80m", "60m", "40m", "30m", "20m", "17m", "15m", "12m", "10m",
];

/// Result of [`Logbook::add`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AddResult {
    Added,
    Duplicate,
    Invalid(String),
}

/// Ordering used by [`Logbook::entries_sorted`]. Sorts are stable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SortKey {
    /// UTC time, oldest first.
    Time,
    /// Callsign, alphabetical.
    Call,
    /// HF band, lowest band first.
    Band,
    /// Mode name, alphabetical.
    Mode,
    /// Distance, nearest first.
    Distance,
}

/// Summary figures for a logbook.
#[derive(Debug, Clone, PartialEq)]
pub struct LogStats {
    pub total: u32,
    pub unique_calls: u32,
    /// Count per HF band (HF band order), bands with no contacts omitted.
    pub bands: Vec<(String, u32)>,
    /// Count per mode, most frequent first, then by name.
    pub modes: Vec<(String, u32)>,
    /// Count per continent, most frequent first, then by name.
    pub continents: Vec<(String, u32)>,
    /// Callsign and distance of the longest contact with a known distance.
    pub farthest: Option<(String, f64)>,
    pub first_qso_unix: Option<u64>,
    /// Longest run of consecutive UTC days with at least one contact.
    pub streak_days: u32,
}

/// Persistent contact log.
#[derive(Debug, Clone)]
pub struct Logbook {
    entries: Vec<Qso>,
    now: u64,
}

impl Logbook {
    /// Creates an empty logbook with no clock (future-time check disabled).
    pub fn new() -> Self {
        Self {
            entries: Vec::new(),
            now: u64::MAX,
        }
    }

    /// Sets the UTC unix time used to reject contacts in the future.
    pub fn set_now(&mut self, now_unix: u64) {
        self.now = now_unix;
    }

    /// Parses a logbook from text written by [`Logbook::save`]. Plain ADIF
    /// without the sidecar also loads, with distances set to zero.
    pub fn load(text: &str) -> Logbook {
        let mut dist: HashMap<(u64, i64, String), f64> = HashMap::new();
        for line in text.lines() {
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() == 5 && parts[0] == "#dist" {
                if let (Ok(u), Ok(f), Ok(k)) = (
                    parts[1].parse::<u64>(),
                    parts[2].parse::<i64>(),
                    parts[4].parse::<f64>(),
                ) {
                    dist.insert((u, f, parts[3].to_ascii_uppercase()), k);
                }
            }
        }
        let mut lb = Logbook::new();
        for mut q in qsl::from_adif(text) {
            let key = (q.utc_secs, q.freq_hz.round() as i64, q.call.to_ascii_uppercase());
            if let Some(km) = dist.get(&key) {
                q.distance_km = *km;
            }
            lb.add(q);
        }
        lb
    }

    /// Serialises the logbook as ADIF with a `#skywave` header and distance sidecar.
    pub fn save(&self) -> String {
        let mut out = String::from("#skywave version=1\n");
        for q in &self.entries {
            if q.distance_km > 0.0 {
                out.push_str(&format!(
                    "#dist {} {} {} {}\n",
                    q.utc_secs,
                    q.freq_hz.round() as i64,
                    q.call,
                    q.distance_km
                ));
            }
        }
        out.push_str(&qsl::to_adif(&self.to_log()));
        out
    }

    /// Adds a contact after validation and duplicate checks.
    pub fn add(&mut self, mut q: Qso) -> AddResult {
        q.call = q.call.trim().to_ascii_uppercase();
        q.mode = q.mode.trim().to_ascii_uppercase();
        if let Err(reason) = self.validate(&q) {
            return AddResult::Invalid(reason);
        }
        if self.entries.iter().any(|e| same_contact(e, &q)) {
            return AddResult::Duplicate;
        }
        self.entries.push(q);
        AddResult::Added
    }

    /// Removes the contact at `index` in insertion order.
    pub fn remove(&mut self, index: usize) -> Option<Qso> {
        if index < self.entries.len() {
            Some(self.entries.remove(index))
        } else {
            None
        }
    }

    /// Copies of the contacts sorted by `by` (stable, so ties keep insertion order).
    pub fn entries_sorted(&self, by: SortKey) -> Vec<&Qso> {
        let mut v: Vec<&Qso> = self.entries.iter().collect();
        match by {
            SortKey::Time => v.sort_by_key(|q| q.utc_secs),
            SortKey::Call => v.sort_by(|a, b| a.call.cmp(&b.call)),
            SortKey::Band => v.sort_by_key(|q| band_rank(q)),
            SortKey::Mode => v.sort_by(|a, b| a.mode.cmp(&b.mode)),
            SortKey::Distance => v.sort_by(|a, b| {
                a.distance_km
                    .partial_cmp(&b.distance_km)
                    .unwrap_or(std::cmp::Ordering::Equal)
            }),
        }
        v
    }

    /// Contacts whose callsign contains `text` (case-insensitive; prefixes match too).
    pub fn search(&self, text: &str) -> Vec<&Qso> {
        let needle = text.trim().to_ascii_uppercase();
        self.entries
            .iter()
            .filter(|q| q.call.contains(&needle))
            .collect()
    }

    /// Summary figures for the logbook.
    pub fn stats(&self) -> LogStats {
        let calls: HashSet<&str> = self.entries.iter().map(|q| q.call.as_str()).collect();

        let bands: Vec<(String, u32)> = HF_BANDS
            .iter()
            .filter_map(|b| {
                let n = self
                    .entries
                    .iter()
                    .filter(|q| band_of(q.freq_hz) == Some(*b))
                    .count() as u32;
                (n > 0).then(|| (b.to_string(), n))
            })
            .collect();

        let mut mode_counts: HashMap<String, u32> = HashMap::new();
        let mut cont_counts: HashMap<String, u32> = HashMap::new();
        for q in &self.entries {
            *mode_counts.entry(q.mode.clone()).or_insert(0) += 1;
            if let Some(c) = prefix_continent(&q.call) {
                *cont_counts.entry(c.to_string()).or_insert(0) += 1;
            }
        }

        let mut farthest: Option<(String, f64)> = None;
        for q in &self.entries {
            if q.distance_km > 0.0
                && farthest.as_ref().map_or(true, |(_, d)| q.distance_km > *d)
            {
                farthest = Some((q.call.clone(), q.distance_km));
            }
        }

        LogStats {
            total: self.entries.len() as u32,
            unique_calls: calls.len() as u32,
            bands,
            modes: sorted_counts(mode_counts),
            continents: sorted_counts(cont_counts),
            farthest,
            first_qso_unix: self.entries.iter().map(|q| q.utc_secs).min(),
            streak_days: self.streak(),
        }
    }

    /// HF bands (of the ten in [`band_of`]) with no contacts yet.
    pub fn needed_bands(&self) -> Vec<&'static str> {
        let worked: HashSet<&str> = self
            .entries
            .iter()
            .filter_map(|q| band_of(q.freq_hz))
            .collect();
        HF_BANDS
            .iter()
            .copied()
            .filter(|b| !worked.contains(b))
            .collect()
    }

    /// Cabrillo 3.0 log. Only CW, PH (phone modes) and RY (RTTY) contacts are
    /// written; other modes are left out.
    pub fn export_cabrillo(&self, contest: &str, my_call: &str) -> String {
        let my_call = my_call.trim();
        let mut out = String::new();
        out.push_str("START-OF-LOG: 3.0\n");
        out.push_str("CREATED-BY: OnAir Skywave\n");
        out.push_str(&format!("CONTEST: {}\n", contest.trim()));
        out.push_str(&format!("CALLSIGN: {}\n", my_call));
        let mut serial = 0u32;
        for q in self.entries_sorted(SortKey::Time) {
            let mode = match cabrillo_mode(&q.mode) {
                Some(m) => m,
                None => continue,
            };
            serial += 1;
            let (y, mo, d) = civil_from_days((q.utc_secs / 86_400) as i64);
            let sod = q.utc_secs % 86_400;
            let exch: &str = if q.grid.is_empty() { "-" } else { &q.grid };
            out.push_str(&format!(
                "QSO: {:>5} {} {:04}-{:02}-{:02} {:02}{:02} {:<13} {:<3} {:04} {:<13} {:<3} {}\n",
                (q.freq_hz / 1000.0).round() as u64,
                mode,
                y,
                mo,
                d,
                sod / 3600,
                (sod % 3600) / 60,
                my_call,
                q.rst_sent,
                serial,
                q.call,
                q.rst_rcvd,
                exch
            ));
        }
        out.push_str("END-OF-LOG:\n");
        out
    }

    /// Merges ADIF text into the logbook. Returns `(added, skipped)`, where
    /// skipped counts duplicates and invalid records.
    pub fn import_adif_merge(&mut self, text: &str) -> (usize, usize) {
        let (mut added, mut skipped) = (0usize, 0usize);
        for q in qsl::from_adif(text) {
            match self.add(q) {
                AddResult::Added => added += 1,
                AddResult::Duplicate | AddResult::Invalid(_) => skipped += 1,
            }
        }
        (added, skipped)
    }

    fn validate(&self, q: &Qso) -> Result<(), String> {
        let n = q.call.chars().count();
        if !(3..=10).contains(&n) {
            return Err("call must be 3 to 10 characters".to_string());
        }
        if !(1.8e6..=30.0e6).contains(&q.freq_hz) {
            return Err("frequency outside 1.8 to 30 MHz".to_string());
        }
        if q.utc_secs > self.now {
            return Err("time is in the future".to_string());
        }
        Ok(())
    }

    /// Longest run of consecutive UTC days with a contact.
    fn streak(&self) -> u32 {
        let mut days: Vec<u64> = self.entries.iter().map(|q| q.utc_secs / 86_400).collect();
        days.sort_unstable();
        days.dedup();
        let (mut best, mut run) = (0u32, 0u32);
        let mut prev: Option<u64> = None;
        for d in days {
            run = match prev {
                Some(p) if p + 1 == d => run + 1,
                _ => 1,
            };
            best = best.max(run);
            prev = Some(d);
        }
        best
    }

    fn to_log(&self) -> Log {
        let mut log = Log::new();
        for q in &self.entries {
            log.add(q.clone());
        }
        log
    }
}

impl Default for Logbook {
    fn default() -> Self {
        Self::new()
    }
}

fn same_contact(a: &Qso, b: &Qso) -> bool {
    a.call.eq_ignore_ascii_case(&b.call)
        && a.mode.eq_ignore_ascii_case(&b.mode)
        && band_of(a.freq_hz) == band_of(b.freq_hz)
        && a.utc_secs.abs_diff(b.utc_secs) <= 600
}

fn band_rank(q: &Qso) -> usize {
    band_of(q.freq_hz)
        .and_then(|b| HF_BANDS.iter().position(|x| *x == b))
        .unwrap_or(usize::MAX)
}

fn sorted_counts(m: HashMap<String, u32>) -> Vec<(String, u32)> {
    let mut v: Vec<(String, u32)> = m.into_iter().collect();
    v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    v
}

fn cabrillo_mode(mode: &str) -> Option<&'static str> {
    match mode {
        "CW" => Some("CW"),
        "SSB" | "PHONE" | "USB" | "LSB" | "AM" | "FM" => Some("PH"),
        "RTTY" => Some("RY"),
        _ => None,
    }
}

/// (year, month, day) for a count of days since 1970-01-01.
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

#[cfg(test)]
mod tests {
    use super::*;

    fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
        let y = if m <= 2 { y - 1 } else { y };
        let era = y.div_euclid(400);
        let yoe = y - era * 400;
        let mp = if m > 2 { m - 3 } else { m + 9 };
        let doy = (153 * mp + 2) / 5 + d - 1;
        let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        era * 146_097 + doe - 719_468
    }

    fn unix(y: i64, m: i64, d: i64, h: u64, mi: u64) -> u64 {
        (days_from_civil(y, m, d) as u64) * 86_400 + h * 3_600 + mi * 60
    }

    fn qso(call: &str, freq_hz: f64, mode: &str, t: u64, km: f64, grid: &str) -> Qso {
        Qso {
            call: call.to_string(),
            my_call: "OA0SKY".to_string(),
            utc_secs: t,
            freq_hz,
            mode: mode.to_string(),
            rst_sent: "599".to_string(),
            rst_rcvd: "599".to_string(),
            grid: grid.to_string(),
            distance_km: km,
        }
    }

    /// Six contacts: K1XYZ 40m CW, G3ABC 20m CW, JA1QQ 15m SSB, PY2ZZ 20m SSB,
    /// VK2AB 20m RTTY, G3ABC 80m SSB. Span Oct 31 to Nov 4 (UTC).
    fn fixture() -> Logbook {
        let mut lb = Logbook::new();
        lb.set_now(unix(2026, 11, 23, 0, 0));
        let rows = [
            qso("K1XYZ", 7_030_000.0, "CW", unix(2026, 10, 31, 23, 50), 7000.0, "JN48"),
            qso("G3ABC", 14_074_000.0, "CW", unix(2026, 11, 1, 0, 10), 6000.0, "IO91"),
            qso("JA1QQ", 21_040_000.0, "SSB", unix(2026, 11, 1, 12, 0), 9500.0, "PM95"),
            qso("PY2ZZ", 14_250_000.0, "SSB", unix(2026, 11, 3, 8, 0), 9800.0, "GG66"),
            qso("VK2AB", 14_030_000.0, "RTTY", unix(2026, 11, 4, 9, 0), 15000.0, "QF56"),
            qso("G3ABC", 3_575_000.0, "SSB", unix(2026, 11, 4, 18, 0), 6000.0, "IO91"),
        ];
        for q in rows {
            assert_eq!(lb.add(q), AddResult::Added);
        }
        lb
    }

    fn calls(v: &[&Qso]) -> Vec<String> {
        v.iter().map(|q| q.call.clone()).collect()
    }

    #[test]
    fn add_accepts_rejects_duplicates_and_invalid() {
        let t = unix(2026, 11, 20, 10, 0);
        let mut lb = Logbook::new();
        lb.set_now(unix(2026, 11, 23, 0, 0));
        assert_eq!(lb.add(qso("G3ABC", 14_074_000.0, "CW", t, 0.0, "")), AddResult::Added);
        // Same call, band and mode within 10 minutes.
        assert_eq!(lb.add(qso("g3abc", 14_074_000.0, "cw", t + 300, 0.0, "")), AddResult::Duplicate);
        // Different mode is a new contact.
        assert_eq!(lb.add(qso("G3ABC", 14_074_000.0, "SSB", t + 300, 0.0, "")), AddResult::Added);
        // Exactly 10 minutes later is still a duplicate; 601 s is not.
        assert_eq!(lb.add(qso("G3ABC", 14_074_000.0, "CW", t + 600, 0.0, "")), AddResult::Duplicate);
        assert_eq!(lb.add(qso("G3ABC", 14_074_000.0, "CW", t + 601, 0.0, "")), AddResult::Added);
        assert_eq!(lb.entries.len(), 3);

        assert!(matches!(lb.add(qso("AB", 14_074_000.0, "CW", t, 0.0, "")), AddResult::Invalid(_)));
        assert!(matches!(lb.add(qso("ABCDEFGHIJK", 14_074_000.0, "CW", t, 0.0, "")), AddResult::Invalid(_)));
        assert!(matches!(lb.add(qso("DL1AA", 1_700_000.0, "CW", t, 0.0, "")), AddResult::Invalid(_)));
        assert!(matches!(lb.add(qso("DL1AA", 30_100_000.0, "CW", t, 0.0, "")), AddResult::Invalid(_)));
        assert!(matches!(lb.add(qso("DL1AA", 14_074_000.0, "CW", t + 1, 0.0, "")) , AddResult::Added));
        assert!(matches!(lb.add(qso("DL2AA", 14_074_000.0, "CW", unix(2026, 11, 24, 0, 0), 0.0, "")), AddResult::Invalid(_)));
        assert_eq!(lb.entries.len(), 4);
    }

    #[test]
    fn remove_by_index() {
        let mut lb = fixture();
        let removed = lb.remove(0).expect("index 0 exists");
        assert_eq!(removed.call, "K1XYZ");
        assert_eq!(lb.entries.len(), 5);
        assert!(lb.remove(99).is_none());
    }

    #[test]
    fn sorting_is_stable_per_key() {
        let lb = fixture();
        // Insertion order: K1XYZ, G3ABC(20m), JA1QQ, PY2ZZ, VK2AB, G3ABC(80m).
        assert_eq!(
            calls(&lb.entries_sorted(SortKey::Time)),
            ["K1XYZ", "G3ABC", "JA1QQ", "PY2ZZ", "VK2AB", "G3ABC"]
        );
        let by_call = lb.entries_sorted(SortKey::Call);
        assert_eq!(calls(&by_call), ["G3ABC", "G3ABC", "JA1QQ", "K1XYZ", "PY2ZZ", "VK2AB"]);
        // Tied G3ABC rows keep insertion order: 14.074 MHz before 3.575 MHz.
        assert_eq!(by_call[0].freq_hz, 14_074_000.0);
        assert_eq!(by_call[1].freq_hz, 3_575_000.0);
        assert_eq!(
            calls(&lb.entries_sorted(SortKey::Band)),
            ["G3ABC", "K1XYZ", "G3ABC", "PY2ZZ", "VK2AB", "JA1QQ"]
        );
        assert_eq!(
            calls(&lb.entries_sorted(SortKey::Mode)),
            ["K1XYZ", "G3ABC", "VK2AB", "JA1QQ", "PY2ZZ", "G3ABC"]
        );
        assert_eq!(
            calls(&lb.entries_sorted(SortKey::Distance)),
            ["G3ABC", "G3ABC", "K1XYZ", "JA1QQ", "PY2ZZ", "VK2AB"]
        );
    }

    #[test]
    fn search_matches_prefix_and_substring_case_insensitively() {
        let lb = fixture();
        assert_eq!(calls(&lb.search("g3")), ["G3ABC", "G3ABC"]);
        assert_eq!(calls(&lb.search("ABC")), ["G3ABC", "G3ABC"]);
        assert_eq!(calls(&lb.search("k1xyz")), ["K1XYZ"]);
        assert_eq!(calls(&lb.search("zz")), ["PY2ZZ"]);
        assert!(lb.search("nope").is_empty());
    }

    #[test]
    fn stats_on_six_contacts() {
        let s = fixture().stats();
        assert_eq!(s.total, 6);
        assert_eq!(s.unique_calls, 5);
        assert_eq!(
            s.bands,
            vec![
                ("80m".to_string(), 1),
                ("40m".to_string(), 1),
                ("20m".to_string(), 3),
                ("15m".to_string(), 1),
            ]
        );
        assert_eq!(
            s.modes,
            vec![
                ("SSB".to_string(), 3),
                ("CW".to_string(), 2),
                ("RTTY".to_string(), 1),
            ]
        );
        assert_eq!(
            s.continents,
            vec![
                ("EU".to_string(), 2),
                ("AS".to_string(), 1),
                ("NA".to_string(), 1),
                ("OC".to_string(), 1),
                ("SA".to_string(), 1),
            ]
        );
        assert_eq!(s.farthest, Some(("VK2AB".to_string(), 15000.0)));
        assert_eq!(s.first_qso_unix, Some(unix(2026, 10, 31, 23, 50)));
        // Oct 31, Nov 1 | Nov 3, Nov 4: longest run is 2 days.
        assert_eq!(s.streak_days, 2);
    }

    #[test]
    fn stats_empty_log() {
        let s = Logbook::new().stats();
        assert_eq!(s.total, 0);
        assert_eq!(s.unique_calls, 0);
        assert!(s.bands.is_empty() && s.modes.is_empty() && s.continents.is_empty());
        assert_eq!(s.farthest, None);
        assert_eq!(s.first_qso_unix, None);
        assert_eq!(s.streak_days, 0);
    }

    #[test]
    fn streak_crosses_month_end() {
        let mut lb = Logbook::new();
        lb.set_now(unix(2026, 12, 1, 0, 0));
        let rows = [
            ("W1AA", unix(2026, 10, 30, 12, 0)),
            ("W1BB", unix(2026, 10, 31, 12, 0)),
            ("W1CC", unix(2026, 11, 1, 12, 0)),
            ("W1DD", unix(2026, 11, 2, 9, 0)),
            ("W1DE", unix(2026, 11, 2, 20, 0)),
            ("W1EE", unix(2026, 11, 4, 12, 0)),
        ];
        for (c, t) in rows {
            assert_eq!(lb.add(qso(c, 14_074_000.0, "CW", t, 0.0, "")), AddResult::Added);
        }
        assert_eq!(lb.stats().streak_days, 4);
    }

    #[test]
    fn needed_bands_lists_unworked_hf_bands() {
        assert_eq!(
            fixture().needed_bands(),
            vec!["160m", "60m", "30m", "17m", "12m", "10m"]
        );
        assert_eq!(Logbook::new().needed_bands().len(), 10);
    }

    #[test]
    fn cabrillo_header_and_qso_lines() {
        let text = fixture().export_cabrillo("TEST-CONTEST", "OA0SKY");
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], "START-OF-LOG: 3.0");
        assert_eq!(lines[1], "CREATED-BY: OnAir Skywave");
        assert_eq!(lines[2], "CONTEST: TEST-CONTEST");
        assert_eq!(lines[3], "CALLSIGN: OA0SKY");
        assert_eq!(lines[lines.len() - 1], "END-OF-LOG:");
        let qso_lines: Vec<&&str> = lines.iter().filter(|l| l.starts_with("QSO:")).collect();
        assert_eq!(qso_lines.len(), 6);
        assert_eq!(
            *qso_lines[0],
            format!("QSO:  7030 CW 2026-10-31 2350 {:<13} 599 0001 {:<13} 599 JN48", "OA0SKY", "K1XYZ")
        );
        // RTTY maps to RY, phone modes to PH.
        assert!(text.contains("QSO: 14030 RY 2026-11-04 0900"));
        assert!(text.contains("QSO: 14250 PH 2026-11-03 0800"));
    }

    #[test]
    fn cabrillo_skips_other_modes() {
        let mut lb = Logbook::new();
        lb.set_now(unix(2026, 11, 23, 0, 0));
        lb.add(qso("G3ABC", 14_074_000.0, "FT8", unix(2026, 11, 1, 0, 0), 0.0, ""));
        let text = lb.export_cabrillo("TEST", "OA0SKY");
        assert!(!text.lines().any(|l| l.starts_with("QSO:")));
    }

    #[test]
    fn adif_round_trip_keeps_every_field() {
        let lb = fixture();
        let text = lb.save();
        assert!(text.starts_with("#skywave version=1\n"));
        assert!(text.contains("<EOR>"));
        let back = Logbook::load(&text);
        assert_eq!(back.entries, lb.entries);
        assert_eq!(back.stats().farthest, lb.stats().farthest);
    }

    #[test]
    fn import_merge_counts_added_and_skipped() {
        let mut lb = fixture();
        let mut other = Logbook::new();
        other.set_now(unix(2026, 11, 23, 0, 0));
        other.add(lb.entries[0].clone()); // duplicate of an existing contact
        other.add(qso("DL1AA", 14_074_000.0, "CW", unix(2026, 11, 5, 10, 0), 8000.0, "JO62"));
        other.add(qso("F5ZZ", 7_074_000.0, "SSB", unix(2026, 11, 5, 11, 0), 1000.0, "JN18"));
        let text = other.save();
        // Only two records are new to `lb`; the first is a duplicate.
        assert_eq!(lb.import_adif_merge(&text), (2, 1));
        assert_eq!(lb.entries.len(), 8);
        assert_eq!(lb.import_adif_merge(&text), (0, 3));
        assert_eq!(lb.entries.len(), 8);
    }
}
