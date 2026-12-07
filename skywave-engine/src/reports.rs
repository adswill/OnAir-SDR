// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A reception-report network: stations report who they heard, where, on
//! what frequency and at what signal-to-noise ratio.
//!
//! - [`Report`]: one reception report (tx/rx call and position, frequency,
//!   mode, SNR, UTC seconds).
//! - [`ReportStore`]: bounded in-memory store. `new(max_reports, max_age_secs)`,
//!   `add`, `prune`, `recent`, `filter_band`, `paths_for_map`, `stats`.
//! - [`MapPath`]: a great-circle path for map drawing.
//! - [`Stats`]: count, best DX, mean SNR and active bands of a time window.
//! - [`encode_report`] / [`decode_report`]: compact big-endian wire format.
//!   Layout: three strings (u8 length + UTF-8 bytes: tx call, rx call, mode),
//!   four f32 (tx lat, tx lon, rx lat, rx lon), f64 frequency, f32 SNR,
//!   u64 UTC seconds. `decode_report` never panics and returns `None` for
//!   truncated, oversized or invalid input.
//! - [`grid_square`]: 4-character Maidenhead locator.

use crate::geo::{great_circle_km, LatLon};
use std::collections::{BTreeSet, VecDeque};

/// One reception report.
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub tx_call: String,
    pub rx_call: String,
    pub tx_pos: LatLon,
    pub rx_pos: LatLon,
    pub freq_hz: f64,
    pub mode: String,
    pub snr_db: f64,
    pub utc_secs: u64,
}

/// A path between transmitter and receiver, ready for drawing on a map.
#[derive(Clone, Debug, PartialEq)]
pub struct MapPath {
    pub from: LatLon,
    pub to: LatLon,
    pub snr_db: f64,
    pub age_secs: u64,
    pub distance_km: f64,
}

/// Summary of a time window of reports.
#[derive(Clone, Debug, PartialEq)]
pub struct Stats {
    pub count: usize,
    pub best_dx_km: f64,
    pub mean_snr_db: f64,
    pub bands_active: Vec<String>,
}

fn pos_valid(p: LatLon) -> bool {
    p.lat_deg.is_finite()
        && p.lon_deg.is_finite()
        && (-90.0..=90.0).contains(&p.lat_deg)
        && (-180.0..=180.0).contains(&p.lon_deg)
}

fn report_valid(r: &Report) -> bool {
    pos_valid(r.tx_pos) && pos_valid(r.rx_pos)
}

/// (name, low Hz, high Hz) of the amateur HF bands, in ascending order.
const BANDS: [(&str, f64, f64); 11] = [
    ("160m", 1.8e6, 2.0e6),
    ("80m", 3.5e6, 4.0e6),
    ("60m", 5.2e6, 5.5e6),
    ("40m", 7.0e6, 7.3e6),
    ("30m", 10.1e6, 10.15e6),
    ("20m", 14.0e6, 14.35e6),
    ("17m", 18.068e6, 18.168e6),
    ("15m", 21.0e6, 21.45e6),
    ("12m", 24.89e6, 24.99e6),
    ("10m", 28.0e6, 29.7e6),
    ("6m", 50.0e6, 54.0e6),
];

/// Index into `BANDS`, or `BANDS.len()` for "other".
fn band_index(freq_hz: f64) -> usize {
    BANDS
        .iter()
        .position(|&(_, lo, hi)| freq_hz >= lo && freq_hz <= hi)
        .unwrap_or(BANDS.len())
}

/// Bounded store of reports, oldest first.
pub struct ReportStore {
    reports: VecDeque<Report>,
    max_reports: usize,
    max_age_secs: u64,
}

impl ReportStore {
    pub fn new(max_reports: usize, max_age_secs: u64) -> ReportStore {
        ReportStore {
            reports: VecDeque::new(),
            max_reports,
            max_age_secs,
        }
    }

    pub fn len(&self) -> usize {
        self.reports.len()
    }

    pub fn is_empty(&self) -> bool {
        self.reports.is_empty()
    }

    /// Add a report. Reports with invalid positions are ignored; the oldest
    /// reports are dropped when the store exceeds its capacity.
    pub fn add(&mut self, r: Report) {
        if !report_valid(&r) {
            return;
        }
        self.reports.push_back(r);
        while self.reports.len() > self.max_reports {
            self.reports.pop_front();
        }
    }

    /// Drop every report older than the maximum age.
    pub fn prune(&mut self, now_secs: u64) {
        let max_age = self.max_age_secs;
        self.reports
            .retain(|r| now_secs.saturating_sub(r.utc_secs) <= max_age);
    }

    /// Reports no older than `window_secs`.
    pub fn recent(&self, now: u64, window_secs: u64) -> Vec<&Report> {
        self.reports
            .iter()
            .filter(|r| now.saturating_sub(r.utc_secs) <= window_secs)
            .collect()
    }

    /// Reports whose frequency lies in `[band_lo_hz, band_hi_hz]`.
    pub fn filter_band(&self, band_lo_hz: f64, band_hi_hz: f64) -> Vec<&Report> {
        self.reports
            .iter()
            .filter(|r| r.freq_hz >= band_lo_hz && r.freq_hz <= band_hi_hz)
            .collect()
    }

    /// Map paths for the reports of the last `window_secs`.
    pub fn paths_for_map(&self, now: u64, window_secs: u64) -> Vec<MapPath> {
        self.recent(now, window_secs)
            .into_iter()
            .map(|r| MapPath {
                from: r.tx_pos,
                to: r.rx_pos,
                snr_db: r.snr_db,
                age_secs: now.saturating_sub(r.utc_secs),
                distance_km: great_circle_km(r.tx_pos, r.rx_pos),
            })
            .collect()
    }

    /// Statistics over the reports of the last `window_secs`.
    pub fn stats(&self, now: u64, window_secs: u64) -> Stats {
        let recent = self.recent(now, window_secs);
        let count = recent.len();
        let mut best = 0.0f64;
        let mut sum = 0.0f64;
        let mut bands: BTreeSet<usize> = BTreeSet::new();
        for r in &recent {
            let d = great_circle_km(r.tx_pos, r.rx_pos);
            if d > best {
                best = d;
            }
            sum += r.snr_db;
            bands.insert(band_index(r.freq_hz));
        }
        let mean = if count > 0 { sum / count as f64 } else { 0.0 };
        let bands_active = bands
            .into_iter()
            .map(|i| {
                if i < BANDS.len() {
                    BANDS[i].0.to_string()
                } else {
                    "other".to_string()
                }
            })
            .collect();
        Stats {
            count,
            best_dx_km: best,
            mean_snr_db: mean,
            bands_active,
        }
    }
}

fn put_str(out: &mut Vec<u8>, s: &str) {
    let mut n = s.len().min(255);
    while !s.is_char_boundary(n) {
        n -= 1;
    }
    out.push(n as u8);
    out.extend_from_slice(&s.as_bytes()[..n]);
}

/// Encode a report into the compact big-endian wire format.
pub fn encode_report(r: &Report) -> Vec<u8> {
    let mut out = Vec::with_capacity(64);
    put_str(&mut out, &r.tx_call);
    put_str(&mut out, &r.rx_call);
    put_str(&mut out, &r.mode);
    for v in [
        r.tx_pos.lat_deg,
        r.tx_pos.lon_deg,
        r.rx_pos.lat_deg,
        r.rx_pos.lon_deg,
    ] {
        out.extend_from_slice(&(v as f32).to_be_bytes());
    }
    out.extend_from_slice(&r.freq_hz.to_be_bytes());
    out.extend_from_slice(&(r.snr_db as f32).to_be_bytes());
    out.extend_from_slice(&r.utc_secs.to_be_bytes());
    out
}

struct Cursor<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let end = self.at.checked_add(n)?;
        let s = self.b.get(self.at..end)?;
        self.at = end;
        Some(s)
    }

    fn string(&mut self) -> Option<String> {
        let n = *self.take(1)?.first()? as usize;
        let s = self.take(n)?;
        String::from_utf8(s.to_vec()).ok()
    }

    fn f32(&mut self) -> Option<f32> {
        let s = self.take(4)?;
        Some(f32::from_be_bytes([s[0], s[1], s[2], s[3]]))
    }

    fn f64(&mut self) -> Option<f64> {
        let s = self.take(8)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(s);
        Some(f64::from_be_bytes(a))
    }

    fn u64(&mut self) -> Option<u64> {
        let s = self.take(8)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(s);
        Some(u64::from_be_bytes(a))
    }
}

/// Decode a report; `None` for truncated, trailing or invalid input.
pub fn decode_report(b: &[u8]) -> Option<Report> {
    let mut c = Cursor { b, at: 0 };
    let tx_call = c.string()?;
    let rx_call = c.string()?;
    let mode = c.string()?;
    let tx_pos = LatLon::new(c.f32()? as f64, c.f32()? as f64);
    let rx_pos = LatLon::new(c.f32()? as f64, c.f32()? as f64);
    let freq_hz = c.f64()?;
    let snr_db = c.f32()? as f64;
    let utc_secs = c.u64()?;
    if c.at != b.len() {
        return None;
    }
    let r = Report {
        tx_call,
        rx_call,
        tx_pos,
        rx_pos,
        freq_hz,
        mode,
        snr_db,
        utc_secs,
    };
    if report_valid(&r) {
        Some(r)
    } else {
        None
    }
}

/// 4-character Maidenhead grid square, e.g. (51.5, -0.1) -> "IO91".
pub fn grid_square(pos: LatLon) -> String {
    let lon = (pos.lon_deg + 180.0).clamp(0.0, 360.0);
    let lat = (pos.lat_deg + 90.0).clamp(0.0, 180.0);
    let field_lon = ((lon / 20.0) as usize).min(17);
    let field_lat = ((lat / 10.0) as usize).min(17);
    let sq_lon = (((lon - field_lon as f64 * 20.0) / 2.0) as usize).min(9);
    let sq_lat = ((lat - field_lat as f64 * 10.0) as usize).min(9);
    let mut s = String::with_capacity(4);
    s.push((b'A' + field_lon as u8) as char);
    s.push((b'A' + field_lat as u8) as char);
    s.push((b'0' + sq_lon as u8) as char);
    s.push((b'0' + sq_lat as u8) as char);
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rep(tx: (f64, f64), rx: (f64, f64), freq: f64, snr: f64, t: u64) -> Report {
        Report {
            tx_call: "G4ABC".to_string(),
            rx_call: "W1XYZ".to_string(),
            tx_pos: LatLon::new(tx.0, tx.1),
            rx_pos: LatLon::new(rx.0, rx.1),
            freq_hz: freq,
            mode: "FT8".to_string(),
            snr_db: snr,
            utc_secs: t,
        }
    }

    #[test]
    fn capacity_trims_oldest() {
        let mut s = ReportStore::new(3, 1000);
        for t in 0..5u64 {
            s.add(rep((10.0, 10.0), (20.0, 20.0), 14.074e6, -10.0, t));
        }
        assert_eq!(s.len(), 3);
        let r = s.recent(10, 1000);
        let times: Vec<u64> = r.iter().map(|x| x.utc_secs).collect();
        assert_eq!(times, vec![2, 3, 4]);
    }

    #[test]
    fn prune_removes_old_reports() {
        let mut s = ReportStore::new(10, 100);
        s.add(rep((0.0, 0.0), (1.0, 1.0), 7.04e6, 0.0, 10));
        s.add(rep((0.0, 0.0), (1.0, 1.0), 7.04e6, 0.0, 950));
        s.prune(1000);
        assert_eq!(s.len(), 1);
        assert_eq!(s.recent(1000, 100)[0].utc_secs, 950);
    }

    #[test]
    fn filter_by_band() {
        let mut s = ReportStore::new(10, 1000);
        s.add(rep((0.0, 0.0), (1.0, 1.0), 7.04e6, 0.0, 1));
        s.add(rep((0.0, 0.0), (1.0, 1.0), 14.074e6, 0.0, 2));
        s.add(rep((0.0, 0.0), (1.0, 1.0), 14.1e6, 0.0, 3));
        assert_eq!(s.filter_band(14.0e6, 14.35e6).len(), 2);
        assert_eq!(s.filter_band(7.0e6, 7.3e6).len(), 1);
        assert_eq!(s.filter_band(28.0e6, 29.7e6).len(), 0);
    }

    #[test]
    fn stats_best_dx_is_max_haversine() {
        let mut s = ReportStore::new(10, 1000);
        let a = rep((51.5, -0.1), (40.7, -74.0), 14.074e6, -5.0, 100);
        let b = rep((51.5, -0.1), (-33.9, 151.2), 21.074e6, -15.0, 100);
        let c = rep((51.5, -0.1), (48.1, 11.6), 7.074e6, 5.0, 100);
        let expect = great_circle_km(b.tx_pos, b.rx_pos)
            .max(great_circle_km(a.tx_pos, a.rx_pos))
            .max(great_circle_km(c.tx_pos, c.rx_pos));
        s.add(a);
        s.add(b);
        s.add(c);
        let st = s.stats(110, 100);
        assert_eq!(st.count, 3);
        assert!((st.best_dx_km - expect).abs() < 1e-9);
        assert!((st.mean_snr_db - (-5.0)).abs() < 1e-9);
        assert_eq!(st.bands_active, vec!["40m", "20m", "15m"]);
        let paths = s.paths_for_map(110, 100);
        assert_eq!(paths.len(), 3);
        assert_eq!(paths[0].age_secs, 10);
    }

    #[test]
    fn stats_empty() {
        let s = ReportStore::new(10, 1000);
        let st = s.stats(100, 100);
        assert_eq!(st.count, 0);
        assert_eq!(st.best_dx_km, 0.0);
        assert!(st.bands_active.is_empty());
    }

    #[test]
    fn encode_decode_round_trip() {
        let r = rep((51.5, -0.125), (40.75, -74.0), 14.074e6, -12.5, 1_700_000_000);
        let bytes = encode_report(&r);
        let d = decode_report(&bytes).expect("decodes");
        assert_eq!(d, r);
    }

    #[test]
    fn every_truncated_prefix_is_none() {
        let r = rep((51.5, -0.125), (40.75, -74.0), 14.074e6, -12.5, 1_700_000_000);
        let bytes = encode_report(&r);
        for n in 0..bytes.len() {
            assert!(decode_report(&bytes[..n]).is_none(), "prefix {n}");
        }
        let mut extra = bytes.clone();
        extra.push(0);
        assert!(decode_report(&extra).is_none());
    }

    #[test]
    fn garbage_does_not_panic() {
        assert!(decode_report(&[]).is_none());
        assert!(decode_report(&[255; 40]).is_none());
        assert!(decode_report(&[0xFF, 0xC3, 0x28]).is_none());
    }

    #[test]
    fn grid_squares_known_places() {
        assert_eq!(grid_square(LatLon::new(51.5, -0.1)), "IO91");
        assert_eq!(grid_square(LatLon::new(48.14, 11.58)), "JN58");
        assert_eq!(grid_square(LatLon::new(-33.87, 151.21)), "QF56");
        assert_eq!(grid_square(LatLon::new(90.0, 180.0)), "RR99");
    }

    #[test]
    fn invalid_positions_ignored() {
        let mut s = ReportStore::new(10, 1000);
        s.add(rep((91.0, 0.0), (0.0, 0.0), 7.0e6, 0.0, 1));
        s.add(rep((0.0, 0.0), (0.0, 181.0), 7.0e6, 0.0, 1));
        s.add(rep((f64::NAN, 0.0), (0.0, 0.0), 7.0e6, 0.0, 1));
        assert!(s.is_empty());
        s.add(rep((0.0, 0.0), (1.0, 1.0), 7.0e6, 0.0, 1));
        assert_eq!(s.len(), 1);
    }
}
