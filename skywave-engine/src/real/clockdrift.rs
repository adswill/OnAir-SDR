// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Oscillator error and drift for transmitters and receivers.
//!
//! - [`Oscillator::new`]`(ppm_offset, drift_ppm_per_hour, jitter_hz_rms, seed)`
//! - [`Oscillator::freq_error_hz`]`(&mut self, nominal_hz, t_secs)`: constant ppm
//!   offset + linear drift + warm-up exponential + slow thermal wander
//!   (about 0.2 ppm std, 10 minute correlation) + white frequency jitter.
//! - Presets: [`Oscillator::tcxo`], [`Oscillator::crystal`], [`Oscillator::ocxo`],
//!   [`Oscillator::rtl_sdr_dongle`], [`Oscillator::gps_locked`].
//! - [`PpmCorrection`]: `apply(freq_hz)` and `set_ppm`.
//! - [`frequency_offset_between`]: net audible offset (tx error minus rx error).
//! - [`ssb_pitch_error_hz`], [`is_intelligible_ssb`] (<= 100 Hz).
//! - [`ft8_dt_and_drift`]: receiver offset in Hz and drift in Hz per second.
//!
//! Time `t_secs` is seconds since power-on and should be non-decreasing between
//! calls; the thermal wander is an Ornstein-Uhlenbeck process stepped between calls.

use crate::rng::Rng;

const WANDER_STD_PPM: f64 = 0.2;
const WANDER_TAU_S: f64 = 600.0;
const WANDER_CLAMP_SIGMA: f64 = 3.0;

pub struct Oscillator {
    ppm_offset: f64,
    drift_ppm_per_hour: f64,
    jitter_hz_rms: f64,
    warm_amp_ppm: f64,
    warm_tau_s: f64,
    wander_std_ppm: f64,
    wander: f64,
    last_t: f64,
    rng: Rng,
}

impl Oscillator {
    pub fn new(ppm_offset: f64, drift_ppm_per_hour: f64, jitter_hz_rms: f64, seed: u64) -> Oscillator {
        let mut rng = Rng::new(seed);
        let wander = WANDER_STD_PPM * rng.gaussian();
        Oscillator {
            ppm_offset,
            drift_ppm_per_hour,
            jitter_hz_rms,
            warm_amp_ppm: 0.0,
            warm_tau_s: 1200.0,
            wander_std_ppm: WANDER_STD_PPM,
            wander,
            last_t: 0.0,
            rng,
        }
    }

    /// Adds a warm-up term `amp_ppm * (1 - exp(-t / tau_s))`.
    pub fn with_warmup(mut self, amp_ppm: f64, tau_s: f64) -> Oscillator {
        self.warm_amp_ppm = amp_ppm;
        self.warm_tau_s = tau_s.max(1e-3);
        self
    }

    /// Rescales the thermal wander standard deviation (ppm).
    pub fn with_wander_ppm(mut self, std_ppm: f64) -> Oscillator {
        let ratio = if self.wander_std_ppm > 0.0 { std_ppm / self.wander_std_ppm } else { 0.0 };
        self.wander *= ratio;
        self.wander_std_ppm = std_ppm;
        self
    }

    fn uniform_sym(rng: &mut Rng, half_range: f64) -> f64 {
        (2.0 * rng.uniform() - 1.0) * half_range
    }

    /// TCXO: +-0.4 ppm initial, 0.1 ppm/h drift.
    pub fn tcxo(seed: u64) -> Oscillator {
        let mut r = Rng::new(seed ^ 0x7C70_0001);
        let off = Self::uniform_sym(&mut r, 0.4);
        Oscillator::new(off, 0.1, 0.01, seed)
    }

    /// Plain crystal: +-20 ppm, 1 ppm/h warm-up drift decaying with 20 minute time constant.
    pub fn crystal(seed: u64) -> Oscillator {
        let mut r = Rng::new(seed ^ 0xC275_7A10);
        let off = Self::uniform_sym(&mut r, 20.0);
        let tau = 1200.0;
        // Initial slope of 1 ppm/h: amp / tau = 1 ppm/h.
        let amp = 1.0 * tau / 3600.0;
        Oscillator::new(off, 0.0, 0.05, seed).with_warmup(amp, tau)
    }

    /// Oven-controlled crystal: about +-0.01 ppm, tiny drift.
    pub fn ocxo(seed: u64) -> Oscillator {
        let mut r = Rng::new(seed ^ 0x0C0C_0C0C);
        let off = Self::uniform_sym(&mut r, 0.01);
        Oscillator::new(off, 0.001, 0.001, seed).with_wander_ppm(0.002)
    }

    /// Cheap RTL-SDR dongle: +-30 ppm plus 3..10 ppm warm-up in the first minutes.
    pub fn rtl_sdr_dongle(seed: u64) -> Oscillator {
        let mut r = Rng::new(seed ^ 0xD0D6_1E00);
        let off = Self::uniform_sym(&mut r, 30.0);
        let amp = (3.0 + 7.0 * r.uniform()) * if r.uniform() < 0.5 { -1.0 } else { 1.0 };
        Oscillator::new(off, 0.0, 0.1, seed).with_warmup(amp, 300.0)
    }

    /// GPS-disciplined: 0.001 ppm.
    pub fn gps_locked() -> Oscillator {
        Oscillator::new(0.001, 0.0, 0.0001, 0x6B5_6B5).with_wander_ppm(0.0001)
    }

    fn advance(&mut self, t: f64) {
        let dt = t - self.last_t;
        if dt > 0.0 {
            let a = (-dt / WANDER_TAU_S).exp();
            let g = self.rng.gaussian();
            self.wander = a * self.wander + self.wander_std_ppm * (1.0 - a * a).sqrt() * g;
            let lim = WANDER_CLAMP_SIGMA * self.wander_std_ppm;
            self.wander = self.wander.clamp(-lim, lim);
            self.last_t = t;
        }
    }

    /// Deterministic plus wander error in ppm (no jitter).
    fn error_ppm(&mut self, t_secs: f64) -> f64 {
        self.advance(t_secs);
        let warm = self.warm_amp_ppm * (1.0 - (-t_secs.max(0.0) / self.warm_tau_s).exp());
        self.ppm_offset + self.drift_ppm_per_hour * t_secs / 3600.0 + warm + self.wander
    }

    /// Frequency error in Hz at `nominal_hz` and time `t_secs`.
    pub fn freq_error_hz(&mut self, nominal_hz: f64, t_secs: f64) -> f64 {
        let ppm = self.error_ppm(t_secs);
        let jitter = if self.jitter_hz_rms > 0.0 { self.jitter_hz_rms * self.rng.gaussian() } else { 0.0 };
        nominal_hz * ppm * 1e-6 + jitter
    }
}

/// Frequency correction in ppm applied to a measured frequency.
#[derive(Clone, Copy, Debug)]
pub struct PpmCorrection {
    ppm: f64,
}

impl PpmCorrection {
    pub fn new(ppm: f64) -> PpmCorrection {
        PpmCorrection { ppm }
    }

    /// Sets the correction: the oscillator is assumed `ppm` fast.
    pub fn set_ppm(&mut self, ppm: f64) {
        self.ppm = ppm;
    }

    /// Returns the frequency with the assumed ppm error removed.
    pub fn apply(&self, freq_hz: f64) -> f64 {
        freq_hz / (1.0 + self.ppm * 1e-6)
    }
}

/// Net audible offset (Hz) of the received signal: tx error minus rx error.
pub fn frequency_offset_between(tx: &mut Oscillator, rx: &mut Oscillator, f_hz: f64, t: f64) -> f64 {
    tx.freq_error_hz(f_hz, t) - rx.freq_error_hz(f_hz, t)
}

/// SSB pitch shift equals the frequency offset. Speech sounds like
/// "Donald Duck" beyond about 50 Hz.
pub fn ssb_pitch_error_hz(offset_hz: f64) -> f64 {
    offset_hz
}

/// SSB speech remains intelligible up to about 100 Hz of error.
pub fn is_intelligible_ssb(offset_hz: f64) -> bool {
    offset_hz.abs() <= 100.0
}

/// Receiver offset (Hz) at the 20 m FT8 frequency and its deterministic drift (Hz per second).
pub fn ft8_dt_and_drift(rx: &mut Oscillator, t: f64) -> (f64, f64) {
    const F: f64 = 14_074_000.0;
    let offset = rx.freq_error_hz(F, t);
    let tt = t.max(0.0);
    let warm_rate = rx.warm_amp_ppm / rx.warm_tau_s * (-tt / rx.warm_tau_s).exp();
    let ppm_per_s = rx.drift_ppm_per_hour / 3600.0 + warm_rate;
    (offset, ppm_per_s * F * 1e-6)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ten_ppm_at_14mhz_is_140hz() {
        let mut o = Oscillator::new(10.0, 0.0, 0.0, 1).with_wander_ppm(0.0);
        let e = o.freq_error_hz(14e6, 0.0);
        assert!((e - 140.0).abs() < 1e-6, "{}", e);
    }

    #[test]
    fn tcxo_within_1p5_ppm_over_two_hours() {
        for seed in 0..20u64 {
            let mut o = Oscillator::tcxo(seed);
            let mut t = 0.0;
            while t <= 7200.0 {
                let ppm = o.freq_error_hz(10e6, t) / 10.0;
                assert!(ppm.abs() <= 1.5, "seed {} t {} ppm {}", seed, t, ppm);
                t += 10.0;
            }
        }
    }

    #[test]
    fn crystal_warmup_drift_decays() {
        let mut o = Oscillator::crystal(3).with_wander_ppm(0.0);
        let f = 10e6;
        let e = |o: &mut Oscillator, t: f64| o.freq_error_hz(f, t) / 10.0;
        let a0 = e(&mut o, 0.0);
        let a1 = e(&mut o, 1200.0);
        let b0 = e(&mut o, 6000.0);
        let b1 = e(&mut o, 7200.0);
        assert!((a1 - a0).abs() > 3.0 * (b1 - b0).abs());
    }

    #[test]
    fn dongle_initial_and_warmup() {
        let mut changed = 0;
        for seed in 0..100u64 {
            let mut o = Oscillator::rtl_sdr_dongle(seed);
            let f = 100e6;
            let e0 = o.freq_error_hz(f, 0.0) / 100.0;
            assert!(e0.abs() <= 40.0, "seed {} {}", seed, e0);
            let e1 = o.freq_error_hz(f, 600.0) / 100.0;
            if (e1 - e0).abs() > 1.0 {
                changed += 1;
            }
        }
        assert!(changed >= 80, "{}", changed);
    }

    #[test]
    fn deterministic_per_seed() {
        let mut a = Oscillator::rtl_sdr_dongle(42);
        let mut b = Oscillator::rtl_sdr_dongle(42);
        for i in 0..50 {
            let t = i as f64 * 30.0;
            assert_eq!(a.freq_error_hz(7e6, t), b.freq_error_hz(7e6, t));
        }
        let mut c = Oscillator::rtl_sdr_dongle(43);
        assert_ne!(Oscillator::rtl_sdr_dongle(42).freq_error_hz(7e6, 0.0), c.freq_error_hz(7e6, 0.0));
    }

    #[test]
    fn gps_is_essentially_zero() {
        let mut o = Oscillator::gps_locked();
        for i in 0..100 {
            let e = o.freq_error_hz(14e6, i as f64 * 60.0);
            assert!(e.abs() < 0.1, "{}", e);
        }
    }

    #[test]
    fn intelligibility_threshold() {
        assert!(is_intelligible_ssb(100.0));
        assert!(is_intelligible_ssb(-60.0));
        assert!(!is_intelligible_ssb(100.5));
        assert_eq!(ssb_pitch_error_hz(-37.0), -37.0);
    }

    #[test]
    fn ppm_correction_cancels_constant_offset() {
        let mut o = Oscillator::new(12.0, 0.0, 0.0, 5).with_wander_ppm(0.0);
        let f = 14.2e6;
        let measured = f + o.freq_error_hz(f, 0.0);
        let mut c = PpmCorrection::new(0.0);
        c.set_ppm(12.0);
        assert!((c.apply(measured) - f).abs() < 1e-6);
    }

    #[test]
    fn offset_between_and_ft8() {
        let mut tx = Oscillator::new(2.0, 0.0, 0.0, 1).with_wander_ppm(0.0);
        let mut rx = Oscillator::new(-3.0, 0.0, 0.0, 2).with_wander_ppm(0.0);
        let d = frequency_offset_between(&mut tx, &mut rx, 10e6, 0.0);
        assert!((d - 50.0).abs() < 1e-6);
        let (off, drift) = ft8_dt_and_drift(&mut rx, 0.0);
        assert!((off + 3.0 * 14.074).abs() < 1e-6);
        assert!(drift.abs() < 1e-9);
    }
}
