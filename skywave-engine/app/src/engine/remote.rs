// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Other players on the air: their real audio and keying, placed in the band at the level
//! the path model gives for this listener.

use std::collections::{HashMap, HashSet};
use std::time::{Duration, Instant};

use onair_skywave::cplx::C;
use onair_skywave::fading::Profile;
use onair_skywave::geo::LatLon;
use onair_skywave::protocol::SliceItem;
use onair_skywave::stations::{Modulation, Station};
use onair_skywave::txpipe::{mode_from_code, RemoteVoice, TxMode};

use super::iq::add_scaled;

/// Most transmitters mixed in one block (the strongest win).
pub const MAX_MIXED: usize = 32;
/// A transmitter that sends nothing for this long, and has nothing queued, is gone.
pub const SILENCE_TIMEOUT: Duration = Duration::from_secs(2);

/// Received level of one transmitter at this listener.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RemoteLevel {
    pub tx_id: u32,
    pub rx_power_dbw: f64,
    pub fading: Option<Profile>,
}

struct RemoteTx {
    call: String,
    freq_hz: f64,
    power_w: f32,
    pos: LatLon,
    voice: RemoteVoice,
    last_item: Instant,
    /// Received power; `None` until the path model has answered.
    rx_power_dbw: Option<f64>,
    fading: Option<Profile>,
}

/// Counters for finding where a transmission gets lost on its way to the speaker.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RemoteStats {
    /// Start announcements taken (repeats of a known transmission are not counted).
    pub starts: u32,
    /// Audio, key and text items for a known transmitter, and for an unknown one.
    pub items: u32,
    pub orphans: u32,
    /// Transmitters followed now, how many have a level from the path model, and how many
    /// put signal into the last block.
    pub known: u32,
    pub with_level: u32,
    pub sounding: u32,
}

/// Every other player transmitting inside the slices this listener follows.
#[derive(Default)]
pub struct RemotePlayers {
    txs: HashMap<u32, RemoteTx>,
    /// Transmissions that are the listener's own, echoed back by the server.
    own: HashSet<u32>,
    /// Set when the set of transmitters changed and new levels are needed.
    dirty: bool,
    mixed: usize,
    stats: RemoteStats,
    scratch: Vec<C>,
    order: Vec<(u32, f64)>,
}

impl RemotePlayers {
    pub fn new() -> RemotePlayers {
        RemotePlayers::default()
    }

    /// Take items from the server. `own_call` is skipped (case does not matter).
    pub fn feed(&mut self, items: &[SliceItem], own_call: &str, rate_hz: f64, centre_hz: f64, now: Instant) {
        for item in items {
            match item {
                SliceItem::TxStart { tx_id, call, mode, freq_hz, power_w, lat_e4, lon_e4 } => {
                    if !own_call.is_empty() && call.eq_ignore_ascii_case(own_call) {
                        self.own.insert(*tx_id);
                        continue;
                    }
                    let m = mode_from_code(*mode).unwrap_or(TxMode::Usb);
                    // The server repeats the announcement of a running transmission; one we
                    // already follow keeps its audio, level and fading.
                    if let Some(t) = self.txs.get_mut(tx_id) {
                        if t.voice.is_started() && t.voice.mode() == m && t.freq_hz == *freq_hz && t.call == *call {
                            t.last_item = now;
                            continue;
                        }
                    }
                    let mut voice = RemoteVoice::new(m, *freq_hz, rate_hz, centre_hz);
                    voice.feed(item);
                    self.txs.insert(
                        *tx_id,
                        RemoteTx {
                            call: call.clone(),
                            freq_hz: *freq_hz,
                            power_w: *power_w,
                            pos: LatLon::new(f64::from(*lat_e4) / 1e4, f64::from(*lon_e4) / 1e4),
                            voice,
                            last_item: now,
                            rx_power_dbw: None,
                            fading: None,
                        },
                    );
                    self.dirty = true;
                    self.stats.starts += 1;
                }
                SliceItem::Audio { tx_id, .. }
                | SliceItem::Key { tx_id, .. }
                | SliceItem::Text { tx_id, .. }
                | SliceItem::TxStop { tx_id } => {
                    if matches!(item, SliceItem::TxStop { .. }) {
                        self.own.remove(tx_id);
                    }
                    match self.txs.get_mut(tx_id) {
                        Some(t) => {
                            t.voice.feed(item);
                            t.last_item = now;
                            self.stats.items += 1;
                        }
                        None if !self.own.contains(tx_id) => self.stats.orphans += 1,
                        None => {}
                    }
                }
            }
        }
    }

    /// Forget everyone (the link dropped).
    pub fn clear(&mut self) {
        if !self.txs.is_empty() {
            self.dirty = true;
        }
        self.txs.clear();
        self.own.clear();
    }

    /// True once after the set of transmitters changed.
    pub fn take_dirty(&mut self) -> bool {
        std::mem::take(&mut self.dirty)
    }

    /// Each transmitter as a station for the path model, with its id.
    pub fn stations(&self) -> Vec<(u32, Station)> {
        let mut v: Vec<(u32, Station)> = self
            .txs
            .iter()
            .map(|(id, t)| {
                let s = Station {
                    name: t.call.clone(),
                    pos: t.pos,
                    freq_hz: t.freq_hz,
                    power_w: f64::from(t.power_w.max(0.001)),
                    modulation: Modulation::Carrier,
                };
                (*id, s)
            })
            .collect();
        v.sort_by_key(|(id, _)| *id);
        v
    }

    /// Levels from the path model. Unknown ids are ignored.
    pub fn set_levels(&mut self, levels: &[RemoteLevel]) {
        for l in levels {
            if let Some(t) = self.txs.get_mut(&l.tx_id) {
                t.rx_power_dbw = Some(l.rx_power_dbw);
                if t.fading != l.fading {
                    t.fading = l.fading;
                    t.voice.set_fading(l.fading, u64::from(l.tx_id).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
                }
            }
        }
    }

    pub fn retune(&mut self, rate_hz: f64, centre_hz: f64) {
        for t in self.txs.values_mut() {
            t.voice.retune(rate_hz, centre_hz);
        }
    }

    pub fn len(&self) -> usize {
        self.txs.len()
    }

    pub fn stats(&self) -> RemoteStats {
        self.stats
    }

    /// Transmitters mixed into the last block.
    pub fn mixed_count(&self) -> usize {
        self.mixed
    }

    /// Add every transmitter to an I/Q block. `amp_for_dbw` gives the amplitude (counts,
    /// before the stream gain) of a received power, `gain` is the stream gain. Returns the
    /// sum of those amplitudes, for the level control of the next block.
    pub fn mix(&mut self, buf: &mut [u8], amp_for_dbw: impl Fn(f64) -> f64, gain: f64, now: Instant) -> f64 {
        let before = self.txs.len();
        self.txs.retain(|_, t| {
            let quiet = now.saturating_duration_since(t.last_item) > SILENCE_TIMEOUT;
            t.voice.has_pending() || (t.voice.is_active() && !quiet)
        });
        if self.txs.len() != before {
            self.dirty = true;
        }
        self.order.clear();
        for (id, t) in &self.txs {
            if let Some(dbw) = t.rx_power_dbw {
                self.order.push((*id, amp_for_dbw(dbw)));
            }
        }
        self.order.sort_by(|a, b| b.1.total_cmp(&a.1));
        self.order.truncate(MAX_MIXED);
        let n = buf.len() / 2;
        let mut sum = 0.0;
        self.stats.known = self.txs.len() as u32;
        self.stats.with_level = self.order.len() as u32;
        self.stats.sounding = 0;
        for &(id, amp) in &self.order {
            let Some(t) = self.txs.get_mut(&id) else { continue };
            self.scratch.clear();
            t.voice.render(&mut self.scratch, n);
            if amp > 0.0 && t.voice.level_dbfs() > -119.0 {
                add_scaled(buf, &self.scratch, amp * gain);
                self.stats.sounding += 1;
            }
            sum += amp;
        }
        // Transmitters that are not mixed still run, so their audio does not pile up.
        for (id, t) in self.txs.iter_mut() {
            if !self.order.iter().any(|(o, _)| o == id) {
                self.scratch.clear();
                t.voice.render(&mut self.scratch, n);
            }
        }
        self.mixed = self.order.len();
        sum
    }
}

#[cfg(test)]
mod tests {
    use super::super::iq::block_power_dbfs;
    use super::*;
    use onair_skywave::protocol::ClientMsg;
    use onair_skywave::txpipe::Transmitter;

    const RATE: f64 = 2_048_000.0;
    const N: usize = 51_200;

    fn start(id: u32, call: &str, freq_hz: f64) -> SliceItem {
        SliceItem::TxStart { tx_id: id, call: call.into(), mode: TxMode::Usb.code(), freq_hz, power_w: 100.0, lat_e4: 525_200, lon_e4: 134_000 }
    }

    /// `secs` of a 1 kHz tone as audio items for transmitter `id`.
    fn tone(id: u32, secs: f64) -> Vec<SliceItem> {
        let audio: Vec<f32> = (0..(48_000.0 * secs) as usize)
            .map(|i| (0.5 * (std::f64::consts::TAU * 1000.0 * i as f64 / 48_000.0).sin()) as f32)
            .collect();
        let mut tx = Transmitter::new(TxMode::Usb, "T", 3_700_000.0, 100.0, 1);
        let mut out = Vec::new();
        for m in tx.push_audio(&audio) {
            if let ClientMsg::TransmitFrameBatch { frames } = m {
                out.extend(frames.into_iter().map(|(seq, samples)| SliceItem::Audio { tx_id: id, seq, samples }));
            }
        }
        out
    }

    fn silence() -> Vec<u8> {
        vec![127u8; 2 * N]
    }

    /// Mix `blocks` blocks and return the power of the last one.
    fn mix_blocks(r: &mut RemotePlayers, blocks: usize, t: Instant) -> f32 {
        let mut buf = silence();
        for _ in 0..blocks {
            buf = silence();
            r.mix(&mut buf, |_| 30.0, 1.0, t);
        }
        block_power_dbfs(&buf)
    }

    #[test]
    fn audio_from_a_player_reaches_the_block() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        r.feed(&tone(7, 1.0), "DL2TST", RATE, 3_700_000.0, t);
        assert!(r.take_dirty());
        // Silent until the path model has given a level.
        assert!(mix_blocks(&mut r, 1, t) < block_power_dbfs(&silence()) + 1.0);
        r.set_levels(&[RemoteLevel { tx_id: 7, rx_power_dbw: -100.0, fading: None }]);
        assert!(mix_blocks(&mut r, 12, t) > block_power_dbfs(&silence()) + 20.0);
        assert_eq!(r.mixed_count(), 1);
    }

    #[test]
    fn a_repeated_announcement_keeps_the_transmission() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        r.feed(&tone(7, 1.0), "DL2TST", RATE, 3_700_000.0, t);
        r.set_levels(&[RemoteLevel { tx_id: 7, rx_power_dbw: -100.0, fading: None }]);
        r.take_dirty();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        assert!(!r.take_dirty(), "a repeat must not ask for new levels");
        assert!(mix_blocks(&mut r, 12, t) > block_power_dbfs(&silence()) + 20.0);
        // After a stop the same id starts a new transmission.
        r.feed(&[SliceItem::TxStop { tx_id: 7 }, start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        assert!(r.take_dirty());
    }

    #[test]
    fn own_call_is_skipped() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(3, "dl2tst", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        r.feed(&tone(3, 0.2), "DL2TST", RATE, 3_700_000.0, t);
        assert_eq!(r.len(), 0);
    }

    #[test]
    fn silent_transmitter_expires() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        mix_blocks(&mut r, 1, t + Duration::from_secs(1));
        assert_eq!(r.len(), 1);
        mix_blocks(&mut r, 1, t + Duration::from_secs(3));
        assert_eq!(r.len(), 0);
    }

    #[test]
    fn gap_is_filled_and_stream_continues() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        let mut items = tone(7, 1.0);
        items.remove(5); // one frame lost on the way
        r.feed(&items, "DL2TST", RATE, 3_700_000.0, t);
        r.set_levels(&[RemoteLevel { tx_id: 7, rx_power_dbw: -100.0, fading: None }]);
        assert!(mix_blocks(&mut r, 20, t) > block_power_dbfs(&silence()) + 20.0);
    }

    #[test]
    fn retune_keeps_active_transmitters() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        r.feed(&tone(7, 1.0), "DL2TST", RATE, 3_700_000.0, t);
        r.set_levels(&[RemoteLevel { tx_id: 7, rx_power_dbw: -100.0, fading: None }]);
        r.retune(RATE, 3_650_000.0);
        assert_eq!(r.len(), 1);
        assert!(mix_blocks(&mut r, 12, t) > block_power_dbfs(&silence()) + 20.0);
    }

    #[test]
    fn at_most_32_are_mixed() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        let mut levels = Vec::new();
        for id in 0..40u32 {
            r.feed(&[start(id, &format!("DL{id}X"), 3_700_000.0 + f64::from(id) * 3000.0)], "ME", 250_000.0, 3_750_000.0, t);
            levels.push(RemoteLevel { tx_id: id, rx_power_dbw: -100.0 - f64::from(id), fading: None });
        }
        r.set_levels(&levels);
        let mut buf = vec![127u8; 2 * 6250];
        r.mix(&mut buf, |dbw| 10f64.powf((dbw + 130.0) / 20.0), 1.0, t);
        assert_eq!(r.len(), 40);
        assert_eq!(r.mixed_count(), MAX_MIXED);
    }

    #[test]
    fn clear_forgets_everyone() {
        let mut r = RemotePlayers::new();
        let t = Instant::now();
        r.feed(&[start(7, "DL1TST", 3_700_000.0)], "DL2TST", RATE, 3_700_000.0, t);
        r.take_dirty();
        r.clear();
        assert_eq!(r.len(), 0);
        assert!(r.take_dirty());
        assert_eq!(r.stations().len(), 0);
    }
}
