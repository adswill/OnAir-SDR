// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Time slots and a decode model for FT8 and WSPR.
//!
//! - `SlotMode { Ft8, Wspr }` with `slot_secs()`, `tx_start_offset_secs()`,
//!   `tx_duration_secs()` and `min_snr_db()`.
//! - `slot_index`, `slot_start`, `next_slot_start` (strictly after),
//!   `is_transmit_window`, `even_or_odd` (-> `Parity`).
//! - `Scheduler::new(mode)`, `queue(text, base_hz)`, `poll(utc_secs)`
//!   -> `Option<ScheduledTx>`; each queued message is returned once, when its
//!   slot's transmit window opens (within 1 s), never twice for one slot.
//! - `snr_in_2500hz(snr_db_in_2400hz)`: adds 0.18 dB.
//! - `Decode` and `try_decode(...)`: probabilistic decode. The success
//!   probability follows a smoothstep ramp `p = t^2 (3 - 2t)` with
//!   `t = (snr - (min_snr - 2)) / 5` clamped to [0, 1]: 0 at min_snr - 2 dB,
//!   0.5 at min_snr + 0.5 dB, 1 at min_snr + 3 dB. Decoding fails outright if
//!   the receiver clock error exceeds 1.5 s (FT8) or 2 s (WSPR). Reported dt
//!   is the clock error plus the simulator's typical 0.3 s offset.

use std::collections::VecDeque;

/// Digital mode with fixed time slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlotMode {
    Ft8,
    Wspr,
}

/// Whether a slot is even or odd (FT8: slot index parity; WSPR: even minutes
/// are even slots).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parity {
    Even,
    Odd,
}

impl SlotMode {
    /// Slot length in seconds.
    pub fn slot_secs(self) -> f64 {
        match self {
            SlotMode::Ft8 => 15.0,
            SlotMode::Wspr => 120.0,
        }
    }

    /// Seconds after slot start at which transmission begins.
    pub fn tx_start_offset_secs(self) -> f64 {
        match self {
            SlotMode::Ft8 => 0.5,
            SlotMode::Wspr => 1.0,
        }
    }

    /// Transmission duration in seconds.
    pub fn tx_duration_secs(self) -> f64 {
        match self {
            SlotMode::Ft8 => 12.64,
            SlotMode::Wspr => 110.6,
        }
    }

    /// Decode threshold SNR in dB in a 2500 Hz reference bandwidth. These are
    /// the published typical limits (FT8 about -21 dB, WSPR about -29 dB).
    pub fn min_snr_db(self) -> f64 {
        match self {
            SlotMode::Ft8 => -21.0,
            SlotMode::Wspr => -29.0,
        }
    }
}

/// Index of the slot containing `utc_secs` (seconds since the epoch).
pub fn slot_index(mode: SlotMode, utc_secs: f64) -> u64 {
    (utc_secs / mode.slot_secs()).floor().max(0.0) as u64
}

/// Start time of the slot containing `utc_secs`.
pub fn slot_start(mode: SlotMode, utc_secs: f64) -> f64 {
    slot_index(mode, utc_secs) as f64 * mode.slot_secs()
}

/// Start of the first slot strictly after `utc_secs`.
pub fn next_slot_start(mode: SlotMode, utc_secs: f64) -> f64 {
    (slot_index(mode, utc_secs) + 1) as f64 * mode.slot_secs()
}

/// True while the transmission of the current slot is on the air.
pub fn is_transmit_window(mode: SlotMode, utc_secs: f64) -> bool {
    let off = utc_secs - slot_start(mode, utc_secs);
    off >= mode.tx_start_offset_secs() && off < mode.tx_start_offset_secs() + mode.tx_duration_secs()
}

/// Parity of the slot containing `utc_secs`.
pub fn even_or_odd(mode: SlotMode, utc_secs: f64) -> Parity {
    if slot_index(mode, utc_secs) % 2 == 0 {
        Parity::Even
    } else {
        Parity::Odd
    }
}

/// A message released by the scheduler.
#[derive(Debug, Clone, PartialEq)]
pub struct ScheduledTx {
    pub text: String,
    pub base_hz: f64,
    pub slot_start: f64,
}

/// Queues messages and releases one at the start of each transmit window.
#[derive(Debug, Clone)]
pub struct Scheduler {
    mode: SlotMode,
    queue: VecDeque<(String, f64)>,
    last_slot: Option<u64>,
}

impl Scheduler {
    pub fn new(mode: SlotMode) -> Scheduler {
        Scheduler { mode, queue: VecDeque::new(), last_slot: None }
    }

    /// Queue a message for the next available slot.
    pub fn queue(&mut self, text: &str, base_hz: f64) {
        self.queue.push_back((text.to_string(), base_hz));
    }

    /// Returns the next queued message once when the current slot's transmit
    /// window has just opened (within 1 s), at most once per slot.
    pub fn poll(&mut self, utc_secs: f64) -> Option<ScheduledTx> {
        let idx = slot_index(self.mode, utc_secs);
        let start = slot_start(self.mode, utc_secs);
        let since_window = utc_secs - (start + self.mode.tx_start_offset_secs());
        if !(0.0..1.0).contains(&since_window) || self.last_slot == Some(idx) {
            return None;
        }
        let (text, base_hz) = self.queue.pop_front()?;
        self.last_slot = Some(idx);
        Some(ScheduledTx { text, base_hz, slot_start: start })
    }
}

/// Convert an SNR measured in a 2.4 kHz reference bandwidth to the 2500 Hz
/// reference: 10 log10(2500/2400) = +0.18 dB.
pub fn snr_in_2500hz(snr_db_in_2400hz: f64) -> f64 {
    snr_db_in_2400hz + 0.18
}

/// A successful decode.
#[derive(Debug, Clone, PartialEq)]
pub struct Decode {
    pub text: String,
    pub snr_db: f64,
    pub dt_secs: f64,
    pub freq_hz: f64,
}

/// Typical time offset of the simulated transmitter relative to the slot.
const SIM_DT_OFFSET_SECS: f64 = 0.3;

/// Try to decode a message received at `snr_db_2500` (dB in 2500 Hz).
/// See the module docs for the probability ramp and clock-error limits.
pub fn try_decode(
    mode: SlotMode,
    text: &str,
    snr_db_2500: f64,
    base_hz: f64,
    _slot_start: f64,
    rx_clock_error_secs: f64,
    rng: &mut crate::rng::Rng,
) -> Option<Decode> {
    let max_err = match mode {
        SlotMode::Ft8 => 1.5,
        SlotMode::Wspr => 2.0,
    };
    if rx_clock_error_secs.abs() > max_err {
        return None;
    }
    let lo = mode.min_snr_db() - 2.0;
    let t = ((snr_db_2500 - lo) / 5.0).clamp(0.0, 1.0);
    let p = t * t * (3.0 - 2.0 * t);
    if rng.uniform() >= p {
        return None;
    }
    Some(Decode {
        text: text.to_string(),
        snr_db: snr_db_2500,
        dt_secs: rx_clock_error_secs + SIM_DT_OFFSET_SECS,
        freq_hz: base_hz,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    #[test]
    fn slot_boundaries() {
        let m = SlotMode::Ft8;
        assert_eq!(slot_index(m, 0.0), 0);
        assert_eq!(slot_index(m, 14.999), 0);
        assert_eq!(slot_index(m, 15.0), 1);
        assert_eq!(slot_start(m, 29.9), 15.0);
        assert_eq!(slot_start(m, 30.0), 30.0);
        assert_eq!(slot_start(SlotMode::Wspr, 239.9), 120.0);
        assert_eq!(slot_start(SlotMode::Wspr, 240.0), 240.0);
    }

    #[test]
    fn next_slot_strictly_after() {
        assert_eq!(next_slot_start(SlotMode::Ft8, 15.0), 30.0);
        assert_eq!(next_slot_start(SlotMode::Ft8, 14.9), 15.0);
        assert_eq!(next_slot_start(SlotMode::Wspr, 0.0), 120.0);
    }

    #[test]
    fn parity() {
        assert_eq!(even_or_odd(SlotMode::Ft8, 0.0), Parity::Even);
        assert_eq!(even_or_odd(SlotMode::Ft8, 15.0), Parity::Odd);
        assert_eq!(even_or_odd(SlotMode::Ft8, 30.0), Parity::Even);
        assert_eq!(even_or_odd(SlotMode::Wspr, 60.0), Parity::Even);
        assert_eq!(even_or_odd(SlotMode::Wspr, 120.0), Parity::Odd);
        assert_eq!(even_or_odd(SlotMode::Wspr, 240.0), Parity::Even);
    }

    #[test]
    fn transmit_window() {
        let m = SlotMode::Ft8;
        assert!(!is_transmit_window(m, 0.4));
        assert!(is_transmit_window(m, 0.5));
        assert!(is_transmit_window(m, 13.0));
        assert!(!is_transmit_window(m, 13.2));
        assert!(!is_transmit_window(SlotMode::Wspr, 0.9));
        assert!(is_transmit_window(SlotMode::Wspr, 1.0));
        assert!(!is_transmit_window(SlotMode::Wspr, 111.7));
    }

    #[test]
    fn scheduler_once_per_slot_and_right_window() {
        let mut s = Scheduler::new(SlotMode::Ft8);
        s.queue("CQ TEST", 1500.0);
        s.queue("CQ TWO", 1600.0);
        // Before the window opens and after the 1 s grace: nothing.
        assert!(s.poll(30.2).is_none());
        assert!(s.poll(32.0).is_none());
        let tx = s.poll(30.6).expect("window open");
        assert_eq!(tx.text, "CQ TEST");
        assert_eq!(tx.base_hz, 1500.0);
        assert_eq!(tx.slot_start, 30.0);
        // Same slot: never twice.
        assert!(s.poll(30.7).is_none());
        // Next slot releases the second message.
        let tx2 = s.poll(45.5).expect("next slot");
        assert_eq!(tx2.text, "CQ TWO");
        assert!(s.poll(45.9).is_none());
        assert!(s.poll(60.5).is_none());
    }

    fn rate(mode: SlotMode, snr: f64) -> f64 {
        let mut rng = Rng::new(12345);
        let n = 4000;
        let ok = (0..n)
            .filter(|_| try_decode(mode, "X", snr, 1500.0, 0.0, 0.0, &mut rng).is_some())
            .count();
        ok as f64 / n as f64
    }

    #[test]
    fn decode_probability_ramp() {
        for mode in [SlotMode::Ft8, SlotMode::Wspr] {
            let min = mode.min_snr_db();
            assert_eq!(rate(mode, min - 10.0), 0.0);
            assert_eq!(rate(mode, min + 10.0), 1.0);
            assert!((rate(mode, min + 0.5) - 0.5).abs() < 0.05);
        }
    }

    #[test]
    fn clock_error_rejection_and_dt() {
        let mut rng = Rng::new(1);
        assert!(try_decode(SlotMode::Ft8, "X", 0.0, 1000.0, 0.0, 1.6, &mut rng).is_none());
        assert!(try_decode(SlotMode::Ft8, "X", 0.0, 1000.0, 0.0, -1.6, &mut rng).is_none());
        assert!(try_decode(SlotMode::Wspr, "X", 0.0, 1000.0, 0.0, 2.1, &mut rng).is_none());
        let d = try_decode(SlotMode::Wspr, "X", 0.0, 1000.0, 0.0, 1.9, &mut rng).unwrap();
        assert!((d.dt_secs - 2.2).abs() < 1e-12);
        assert_eq!(d.freq_hz, 1000.0);
        assert!((snr_in_2500hz(-10.0) - -9.82).abs() < 1e-12);
    }
}
