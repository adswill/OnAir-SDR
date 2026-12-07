// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Client-side spotting engine (PSK Reporter / WSPRnet style): a listener
//! notices which transmissions it can decode and reports them.
//!
//! - [`Observation`]: one heard transmission (call, position, frequency,
//!   mode, text, SNR in 2500 Hz, optional slot start).
//! - [`Spotter`]: `new(my_call, my_pos, seed)`, `observe(&Observation, now_unix)
//!   -> Option<SpotEvent>`, `to_client_msg(&SpotEvent) -> ClientMsg`,
//!   `stats() -> SpotStats`, `recent(n) -> Vec<&SpotEvent>`.
//! - [`SpotEvent`]: `report`, `decoded_text`, `is_new_call_on_band`.
//! - [`from_server_spot`]: decode the payload of a `ServerMsg::Spot`.
//! - [`skimmer_spots`]: callsigns extracted from decoded CW text.
//!
//! Decoding uses `slots::try_decode` for FT8/WSPR and `hearing::try_copy`
//! for the other modes. De-duplication: same call, band and mode at most once
//! per slot (FT8/WSPR) or per 5 minutes (others). At most 30 spots a minute.

use crate::ai::hearing::{self, Mode};
use crate::geo::{great_circle_km, LatLon};
use crate::protocol::ClientMsg;
use crate::reports::{decode_report, Report};
use crate::rng::Rng;
use crate::slots::{self, SlotMode};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Dedup window for non-slotted modes, in seconds.
const DEDUP_SECS: f64 = 300.0;
/// Maximum spots per rolling minute.
const MAX_SPOTS_PER_MIN: usize = 30;
/// Number of events kept for `recent`.
const HISTORY: usize = 256;

/// A transmission the listener could hear.
#[derive(Debug, Clone)]
pub struct Observation {
    pub call: String,
    pub pos: LatLon,
    pub freq_hz: f64,
    pub mode: Mode,
    pub text: String,
    pub snr_db_2500: f64,
    pub slot_start: Option<f64>,
}

/// A spot ready to be reported.
#[derive(Debug, Clone, PartialEq)]
pub struct SpotEvent {
    pub report: Report,
    pub decoded_text: String,
    pub is_new_call_on_band: bool,
}

/// Aggregate statistics.
#[derive(Debug, Clone, PartialEq)]
pub struct SpotStats {
    pub heard_total: u32,
    pub unique_calls: u32,
    pub best_dx_km: f64,
    pub bands: Vec<(String, u32)>,
}

/// The spotting engine.
pub struct Spotter {
    my_call: String,
    my_pos: LatLon,
    rng: Rng,
    /// (call, band, mode) -> last spot time (or slot start) in seconds.
    last: BTreeMap<(String, String, &'static str), f64>,
    recent_times: VecDeque<f64>,
    history: VecDeque<SpotEvent>,
    heard_total: u32,
    calls: BTreeSet<String>,
    call_bands: BTreeSet<(String, String)>,
    best_dx_km: f64,
    bands: BTreeMap<String, u32>,
}

/// Band label for a frequency, by whole MHz (e.g. "7MHz").
pub fn band_label(freq_hz: f64) -> String {
    format!("{}MHz", (freq_hz / 1e6).floor() as i64)
}

fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Cw => "CW",
        Mode::Ft8 => "FT8",
        Mode::Wspr => "WSPR",
        Mode::Rtty => "RTTY",
        Mode::Psk31 => "PSK31",
        Mode::Ssb => "SSB",
        Mode::Am => "AM",
    }
}

fn mode_code(name: &str) -> u8 {
    use crate::protocol::*;
    match name {
        "CW" => MODE_CW,
        "FT8" => MODE_FT8,
        "WSPR" => MODE_WSPR,
        "RTTY" => MODE_RTTY,
        "PSK31" => MODE_PSK31,
        "SSB" => MODE_USB,
        _ => MODE_AM,
    }
}

fn slot_mode(mode: Mode) -> Option<SlotMode> {
    match mode {
        Mode::Ft8 => Some(SlotMode::Ft8),
        Mode::Wspr => Some(SlotMode::Wspr),
        _ => None,
    }
}

impl Spotter {
    pub fn new(my_call: &str, my_pos: LatLon, seed: u64) -> Spotter {
        Spotter {
            my_call: my_call.to_string(),
            my_pos,
            rng: Rng::new(seed),
            last: BTreeMap::new(),
            recent_times: VecDeque::new(),
            history: VecDeque::new(),
            heard_total: 0,
            calls: BTreeSet::new(),
            call_bands: BTreeSet::new(),
            best_dx_km: 0.0,
            bands: BTreeMap::new(),
        }
    }

    /// Decide whether `tx` was decoded and should be spotted now.
    pub fn observe(&mut self, tx: &Observation, now_unix: f64) -> Option<SpotEvent> {
        let band = band_label(tx.freq_hz);
        let name = mode_name(tx.mode);
        let key = (tx.call.clone(), band.clone(), name);
        let sm = slot_mode(tx.mode);
        // Dedup reference: slot start for slotted modes, else the time.
        let stamp = match sm {
            Some(m) => tx.slot_start.unwrap_or_else(|| slots::slot_start(m, now_unix)),
            None => now_unix,
        };
        if let Some(&prev) = self.last.get(&key) {
            let dup = match sm {
                Some(_) => (stamp - prev).abs() < 1e-6,
                None => now_unix - prev < DEDUP_SECS && now_unix >= prev,
            };
            if dup {
                return None;
            }
        }
        let text = match sm {
            Some(m) => {
                slots::try_decode(m, &tx.text, tx.snr_db_2500, tx.freq_hz, stamp, 0.0, &mut self.rng)?
                    .text
            }
            None => {
                let c = hearing::try_copy(&tx.text, tx.mode, tx.snr_db_2500, &mut self.rng);
                if !c.ok {
                    return None;
                }
                c.text
            }
        };
        while let Some(&t) = self.recent_times.front() {
            if now_unix - t >= 60.0 {
                self.recent_times.pop_front();
            } else {
                break;
            }
        }
        if self.recent_times.len() >= MAX_SPOTS_PER_MIN {
            return None;
        }
        self.recent_times.push_back(now_unix);
        self.last.insert(key, stamp);

        let is_new = self.call_bands.insert((tx.call.clone(), band.clone()));
        self.calls.insert(tx.call.clone());
        self.heard_total += 1;
        *self.bands.entry(band).or_insert(0) += 1;
        let dx = great_circle_km(self.my_pos, tx.pos);
        if dx > self.best_dx_km {
            self.best_dx_km = dx;
        }
        let ev = SpotEvent {
            report: Report {
                tx_call: tx.call.clone(),
                rx_call: self.my_call.clone(),
                tx_pos: tx.pos,
                rx_pos: self.my_pos,
                freq_hz: tx.freq_hz,
                mode: name.to_string(),
                snr_db: tx.snr_db_2500,
                utc_secs: now_unix.max(0.0) as u64,
            },
            decoded_text: text,
            is_new_call_on_band: is_new,
        };
        if self.history.len() >= HISTORY {
            self.history.pop_front();
        }
        self.history.push_back(ev.clone());
        Some(ev)
    }

    /// Wire message for a spot.
    pub fn to_client_msg(&self, ev: &SpotEvent) -> ClientMsg {
        ClientMsg::ReportSpot {
            tx_call: ev.report.tx_call.clone(),
            snr_db: ev.report.snr_db as f32,
            freq_hz: ev.report.freq_hz,
            mode: mode_code(&ev.report.mode),
        }
    }

    pub fn stats(&self) -> SpotStats {
        SpotStats {
            heard_total: self.heard_total,
            unique_calls: self.calls.len() as u32,
            best_dx_km: self.best_dx_km,
            bands: self.bands.iter().map(|(b, n)| (b.clone(), *n)).collect(),
        }
    }

    /// The last `n` spots, newest first.
    pub fn recent(&self, n: usize) -> Vec<&SpotEvent> {
        self.history.iter().rev().take(n).collect()
    }
}

/// Decode the report bytes carried by a `ServerMsg::Spot`.
pub fn from_server_spot(bytes: &[u8]) -> Option<Report> {
    decode_report(bytes)
}

/// CW skimmer: callsigns found in the decoded text of the CW signals in
/// `signals` (non-CW entries are ignored). Deterministic per `seed`.
pub fn skimmer_spots(signals: &[Observation], seed: u64) -> Vec<String> {
    let mut rng = Rng::new(seed);
    let mut out: Vec<String> = Vec::new();
    for s in signals.iter().filter(|s| s.mode == Mode::Cw) {
        let c = hearing::try_copy(&s.text, Mode::Cw, s.snr_db_2500, &mut rng);
        if !c.ok {
            continue;
        }
        for call in crate::ai::qso::extract_calls(&c.text) {
            if !out.contains(&call) {
                out.push(call);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::ServerMsg;
    use crate::reports::encode_report;

    fn obs(call: &str, mode: Mode, snr: f64, lat: f64) -> Observation {
        Observation {
            call: call.to_string(),
            pos: LatLon::new(lat, 10.0),
            freq_hz: 14_074_000.0,
            mode,
            text: format!("CQ {} JO31", call),
            snr_db_2500: snr,
            slot_start: None,
        }
    }

    fn sp() -> Spotter {
        Spotter::new("W1AW", LatLon::new(41.7, -72.7), 7)
    }

    #[test]
    fn strong_ft8_once_per_slot() {
        let mut s = sp();
        let o = obs("DL1ABC", Mode::Ft8, 0.0, 50.0);
        assert!(s.observe(&o, 100.0).is_some());
        assert!(s.observe(&o, 101.0).is_none());
        // next slot (15 s later)
        let ev = s.observe(&o, 116.0).expect("next slot");
        assert!(!ev.is_new_call_on_band);
        assert_eq!(s.stats().heard_total, 2);
    }

    #[test]
    fn weak_never_spotted() {
        let mut s = sp();
        for i in 0..200 {
            let o = obs(&format!("DL{}ABC", i), Mode::Ft8, -45.0, 50.0);
            assert!(s.observe(&o, 100.0 + 15.0 * i as f64).is_none());
        }
        assert_eq!(s.stats().heard_total, 0);
    }

    #[test]
    fn cw_dedup_window() {
        let mut s = sp();
        let o = obs("DL1ABC", Mode::Cw, 40.0, 50.0);
        assert!(s.observe(&o, 1000.0).is_some());
        assert!(s.observe(&o, 1299.0).is_none());
        assert!(s.observe(&o, 1301.0).is_some());
    }

    #[test]
    fn rate_limit_30_per_minute() {
        let mut s = sp();
        let mut n = 0;
        for i in 0..60 {
            let o = obs(&format!("DL{}ABC", i), Mode::Ft8, 0.0, 50.0);
            if s.observe(&o, 500.0 + i as f64 * 0.1).is_some() {
                n += 1;
            }
        }
        assert_eq!(n, 30);
        // After the minute has passed, spots flow again.
        let o = obs("DL99ABC", Mode::Ft8, 0.0, 50.0);
        assert!(s.observe(&o, 570.0).is_some());
    }

    #[test]
    fn stats_best_dx_is_max() {
        let mut s = sp();
        let mut best = 0.0f64;
        for (i, lat) in [10.0, 50.0, -30.0].iter().enumerate() {
            let o = obs(&format!("K{}AAA", i), Mode::Cw, 40.0, *lat);
            s.observe(&o, 1000.0 + i as f64).unwrap();
            best = best.max(great_circle_km(LatLon::new(41.7, -72.7), o.pos));
        }
        let st = s.stats();
        assert_eq!(st.best_dx_km, best);
        assert_eq!(st.unique_calls, 3);
        assert_eq!(st.bands, vec![("14MHz".to_string(), 3)]);
        assert_eq!(s.recent(2).len(), 2);
        assert_eq!(s.recent(2)[0].report.tx_call, "K2AAA");
    }

    #[test]
    fn message_round_trip() {
        let mut s = sp();
        let ev = s.observe(&obs("DL1ABC", Mode::Ft8, 0.0, 50.0), 100.0).unwrap();
        let msg = s.to_client_msg(&ev);
        let dec = ClientMsg::decode(&msg.encode()).unwrap();
        match dec {
            ClientMsg::ReportSpot { tx_call, mode, freq_hz, .. } => {
                assert_eq!(tx_call, "DL1ABC");
                assert_eq!(mode, crate::protocol::MODE_FT8);
                assert_eq!(freq_hz, 14_074_000.0);
            }
            _ => panic!("wrong message"),
        }
        let srv = ServerMsg::Spot { report: encode_report(&ev.report) };
        match ServerMsg::decode(&srv.encode()).unwrap() {
            ServerMsg::Spot { report } => {
                let r = from_server_spot(&report).unwrap();
                assert_eq!(r.tx_call, "DL1ABC");
                assert_eq!(r.rx_call, "W1AW");
                assert_eq!(r.mode, "FT8");
            }
            _ => panic!("wrong message"),
        }
        assert!(from_server_spot(&[1, 2]).is_none());
    }

    #[test]
    fn deterministic_per_seed() {
        let run = |seed| {
            let mut s = Spotter::new("W1AW", LatLon::new(41.7, -72.7), seed);
            (0..100)
                .map(|i| {
                    let o = obs(&format!("DL{}ABC", i), Mode::Ft8, -22.0, 50.0);
                    s.observe(&o, 100.0 + i as f64).is_some()
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(run(5), run(5));
        assert_ne!(run(5), run(6));
    }

    #[test]
    fn skimmer_extracts_calls() {
        let sigs = vec![obs("DL1ABC", Mode::Cw, 40.0, 50.0), obs("K1XYZ", Mode::Ft8, 40.0, 50.0)];
        let calls = skimmer_spots(&sigs, 1);
        assert_eq!(calls, vec!["DL1ABC".to_string()]);
    }
}
