// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Receiver side: S-meter, AGC and front-end overload model.
//!
//! API SUMMARY
//! - `dbw_to_dbm(dbw)` / `dbm_to_dbw(dbm)`: power unit conversion (+30 / -30).
//! - `s_units(power_dbm, f_mhz) -> SMeter`: IARU Region 1 convention, S9 = -73 dBm
//!   at 50 ohm below 30 MHz (S9 = -93 dBm at or above 30 MHz), 6 dB per S-unit,
//!   S1 = S9 - 48 dB, readings above S9 reported as "S9+NN dB".
//! - `SMeter { s, over_s9_db }` with `Display` ("S5", "S9+20").
//! - `SMeterFilter::new(update_hz)`, `push(db) -> f64`: fast attack (20 ms),
//!   slow decay (300 ms) ballistics on a dB value.
//! - `Agc::new(sample_rate, attack_ms, release_ms, target_amplitude)`,
//!   `process_gain(level) -> f64`: smooth linear gain, max 60 dB, never NaN.
//! - `FrontEnd { noise_figure_db, ip3_dbm, adc_bits }` (Default: RTL-SDR-like:
//!   NF 6 dB, IIP3 -10 dBm, 8 bits) with `overload_db`, `imd3_dbc`,
//!   `adc_clip_fraction`.

use std::fmt;

/// Convert dBW to dBm.
pub fn dbw_to_dbm(dbw: f64) -> f64 {
    dbw + 30.0
}

/// Convert dBm to dBW.
pub fn dbm_to_dbw(dbm: f64) -> f64 {
    dbm - 30.0
}

/// An S-meter reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SMeter {
    /// S-unit, 0..=9.
    pub s: u8,
    /// dB above S9 (0 when at or below S9).
    pub over_s9_db: f64,
}

impl fmt::Display for SMeter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let over = self.over_s9_db.round();
        if self.s >= 9 && over >= 1.0 {
            write!(f, "S9+{:.0}", over)
        } else {
            write!(f, "S{}", self.s)
        }
    }
}

/// Convert power at the receiver input (50 ohm) to an S-meter reading.
/// S9 = -73 dBm below 30 MHz, -93 dBm from 30 MHz up; 6 dB per S-unit.
pub fn s_units(power_dbm: f64, f_mhz: f64) -> SMeter {
    let s9 = if f_mhz >= 30.0 { -93.0 } else { -73.0 };
    if !power_dbm.is_finite() {
        let s = if power_dbm > 0.0 { 9 } else { 0 };
        return SMeter {
            s,
            over_s9_db: if power_dbm > 0.0 { f64::INFINITY } else { 0.0 },
        };
    }
    let rel = power_dbm - s9;
    if rel > 0.0 {
        SMeter { s: 9, over_s9_db: rel }
    } else {
        let s = (9.0 + rel / 6.0 + 1e-9).floor().clamp(0.0, 9.0);
        SMeter { s: s as u8, over_s9_db: 0.0 }
    }
}

/// Meter ballistics on a dB value: fast attack (20 ms), slow decay (300 ms).
#[derive(Debug, Clone)]
pub struct SMeterFilter {
    attack: f64,
    decay: f64,
    state: Option<f64>,
}

impl SMeterFilter {
    /// `update_hz` is how often `push` is called.
    pub fn new(update_hz: f64) -> Self {
        let hz = if update_hz.is_finite() && update_hz > 0.0 { update_hz } else { 1.0 };
        let dt = 1.0 / hz;
        Self {
            attack: 1.0 - (-dt / 0.020).exp(),
            decay: 1.0 - (-dt / 0.300).exp(),
            state: None,
        }
    }

    /// Feed a new dB reading, get the smoothed one. The first sample initialises the state.
    pub fn push(&mut self, db: f64) -> f64 {
        if !db.is_finite() {
            return self.state.unwrap_or(0.0);
        }
        let next = match self.state {
            None => db,
            Some(s) => {
                let a = if db > s { self.attack } else { self.decay };
                s + a * (db - s)
            }
        };
        self.state = Some(next);
        next
    }
}

/// Automatic gain control producing a smooth linear gain.
#[derive(Debug, Clone)]
pub struct Agc {
    attack_coeff: f64,
    release_coeff: f64,
    target: f64,
    gain: f64,
}

const AGC_MAX_GAIN: f64 = 1000.0; // 60 dB

impl Agc {
    pub fn new(sample_rate: f64, attack_ms: f64, release_ms: f64, target_amplitude: f64) -> Self {
        let coeff = |ms: f64| {
            let n = sample_rate * ms / 1000.0;
            if n.is_finite() && n > 1.0 {
                1.0 - (-1.0 / n).exp()
            } else {
                1.0
            }
        };
        let target = if target_amplitude.is_finite() && target_amplitude > 0.0 {
            target_amplitude
        } else {
            1.0
        };
        Self {
            attack_coeff: coeff(attack_ms),
            release_coeff: coeff(release_ms),
            target,
            gain: 1.0,
        }
    }

    /// Given the current input amplitude estimate, return the linear gain to apply.
    /// Gain falls with the attack time constant and rises with the release one.
    pub fn process_gain(&mut self, level: f64) -> f64 {
        if !level.is_finite() || level < 0.0 {
            return self.gain;
        }
        let desired = (self.target / level.max(1e-12)).min(AGC_MAX_GAIN);
        let c = if desired < self.gain { self.attack_coeff } else { self.release_coeff };
        let g = self.gain + c * (desired - self.gain);
        self.gain = if g.is_finite() { g.clamp(0.0, AGC_MAX_GAIN) } else { 1.0 };
        self.gain
    }
}

/// Simple receiver front-end model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrontEnd {
    pub noise_figure_db: f64,
    /// Input-referred third-order intercept point, dBm.
    pub ip3_dbm: f64,
    pub adc_bits: u8,
}

impl Default for FrontEnd {
    /// RTL-SDR-like receiver.
    fn default() -> Self {
        Self { noise_figure_db: 6.0, ip3_dbm: -10.0, adc_bits: 8 }
    }
}

impl FrontEnd {
    /// How many dB the total input power is above the 1 dB compression point
    /// (P1dB = IIP3 - 9.6 dB); 0 when below it.
    pub fn overload_db(&self, total_input_dbm: f64) -> f64 {
        let p1db = self.ip3_dbm - 9.6;
        (total_input_dbm - p1db).max(0.0)
    }

    /// Third-order intermodulation products relative to each carrier, in dBc, for two
    /// equal tones of `two_tone_dbm` each: IMD3 = 2 * (P - IIP3). Grows 2 dB per dB of input.
    pub fn imd3_dbc(&self, two_tone_dbm: f64) -> f64 {
        2.0 * (two_tone_dbm - self.ip3_dbm)
    }

    /// Fraction of time a sine of peak `amplitude` exceeds `full_scale` (0 when it fits).
    pub fn adc_clip_fraction(amplitude: f64, full_scale: f64) -> f64 {
        let a = amplitude.abs();
        if !a.is_finite() || a <= 0.0 {
            return 0.0;
        }
        if !(full_scale > 0.0) {
            return 1.0;
        }
        if a <= full_scale {
            return 0.0;
        }
        1.0 - (2.0 / std::f64::consts::PI) * (full_scale / a).asin()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        assert_eq!(dbw_to_dbm(-100.0), -70.0);
        assert_eq!(dbm_to_dbw(0.0), -30.0);
    }

    #[test]
    fn s_meter_points() {
        assert_eq!(s_units(-73.0, 7.0).s, 9);
        assert_eq!(s_units(-121.0, 7.0).s, 1);
        assert_eq!(s_units(-97.0, 7.0).s, 5);
        let m = s_units(-53.0, 7.0);
        assert_eq!(m.s, 9);
        assert!((m.over_s9_db - 20.0).abs() < 1e-9);
        assert_eq!(s_units(-200.0, 7.0).s, 0);
    }

    #[test]
    fn s_meter_display() {
        assert_eq!(s_units(-97.0, 7.0).to_string(), "S5");
        assert_eq!(s_units(-53.0, 7.0).to_string(), "S9+20");
        assert_eq!(s_units(-73.0, 7.0).to_string(), "S9");
    }

    #[test]
    fn filter_attack_faster_than_decay() {
        let mut up = SMeterFilter::new(100.0);
        up.push(0.0);
        let rise = up.push(40.0);
        let mut down = SMeterFilter::new(100.0);
        down.push(40.0);
        let fall = 40.0 - down.push(0.0);
        assert!(rise > fall);
    }

    fn run_agc(input: f64) -> f64 {
        let mut agc = Agc::new(8000.0, 10.0, 100.0, 0.1);
        let mut out = 0.0;
        for _ in 0..80_000 {
            let g = agc.process_gain(input);
            assert!(g.is_finite());
            out = input * g;
        }
        out
    }

    #[test]
    fn agc_converges() {
        for &x in &[0.01, 0.5] {
            let out = run_agc(x);
            assert!((out - 0.1).abs() < 0.01, "input {x} gave {out}");
        }
    }

    #[test]
    fn agc_never_nan() {
        let mut agc = Agc::new(8000.0, 10.0, 100.0, 0.1);
        for &x in &[0.0, f64::NAN, f64::INFINITY, 1e-300] {
            assert!(agc.process_gain(x).is_finite());
        }
    }

    #[test]
    fn imd3_two_db_per_db() {
        let fe = FrontEnd::default();
        let d = fe.imd3_dbc(-30.0) - fe.imd3_dbc(-31.0);
        assert!((d - 2.0).abs() < 1e-9);
    }

    #[test]
    fn overload_zero_below_compression() {
        let fe = FrontEnd::default();
        assert_eq!(fe.overload_db(-30.0), 0.0);
        assert!((fe.overload_db(-9.6 - 10.0 + 5.0) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn clip_fraction() {
        assert_eq!(FrontEnd::adc_clip_fraction(0.5, 1.0), 0.0);
        assert_eq!(FrontEnd::adc_clip_fraction(1.0, 1.0), 0.0);
        let f = FrontEnd::adc_clip_fraction(2.0, 1.0);
        assert!(f > 0.0 && f < 1.0);
    }
}
