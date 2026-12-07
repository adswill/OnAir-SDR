// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Solar radio bursts and quiet-Sun noise.
//!
//! API SUMMARY
//! - `BurstType`: `TypeI` (noise storm), `TypeII` (shock), `TypeIII` (electron
//!   beams), `TypeIV` (post-flare continuum).
//! - `Burst`: one event with start, duration, peak level above galactic noise
//!   (dB), drift rate (MHz/s, negative = frequency falls) and start frequency.
//! - `bursts_for_day(year, day_of_year, ssn, seed) -> Vec<Burst>`:
//!   deterministic list of events for a day, more at higher sunspot number.
//! - `level_db_at(&[Burst], t_secs_of_day, f_mhz) -> f64`: extra noise in dB
//!   above galactic at that frequency and moment (0 when none).
//! - `sun_noise_db(f_mhz, sfi, sun_altitude_deg) -> f64`: quiet-Sun
//!   contribution, typically below 1 dB for HF antennas.
//! - `flare_class_from_burst(&Burst) -> Option<char>`: 'M' or 'X' for big
//!   Type II / Type IV events, else `None`.
//!
//! Typical public-literature values used: Type III lasts seconds with a fast
//! negative drift (tens of MHz/s near 20 MHz); Type II lasts minutes and
//! drifts about -0.1 MHz/s; Type IV lasts tens of minutes to hours; Type I
//! noise storms last hours at low level. The model is a simplified sketch:
//! at any instant a burst is a narrow Gaussian ridge in frequency.

use crate::rng::Rng;

/// Width (standard deviation, MHz) of the instantaneous frequency ridge.
const RIDGE_WIDTH_MHZ: f64 = 3.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurstType {
    TypeI,
    TypeII,
    TypeIII,
    TypeIV,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Burst {
    pub kind: BurstType,
    pub start_secs: f64,
    pub duration_secs: f64,
    pub peak_db_above_galactic: f64,
    /// Negative: frequency falls with time.
    pub drift_mhz_per_s: f64,
    pub start_freq_mhz: f64,
}

fn range(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    lo + (hi - lo) * rng.uniform()
}

/// Poisson sample (Knuth); fine for the small means used here.
fn poisson(rng: &mut Rng, mean: f64) -> usize {
    if mean <= 0.0 {
        return 0;
    }
    let l = (-mean).exp();
    let mut k = 0usize;
    let mut p = 1.0;
    loop {
        p *= rng.uniform();
        if p <= l || k >= 64 {
            return k;
        }
        k += 1;
    }
}

/// Deterministic list of bursts for a day, sorted by start time. Event rates
/// scale with the smoothed sunspot number `ssn`.
pub fn bursts_for_day(year: i32, day_of_year: u32, ssn: f64, seed: u64) -> Vec<Burst> {
    let mixed = seed
        ^ (year as i64 as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (day_of_year as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let mut rng = Rng::new(mixed);
    let s = (ssn / 100.0).clamp(0.02, 3.0);
    let mut out = Vec::new();

    // Type III: seconds, fast drift ~ -f MHz/s (about -20 MHz/s at 20 MHz).
    for _ in 0..poisson(&mut rng, 6.0 * s) {
        let f0 = range(&mut rng, 15.0, 60.0);
        let drift = -f0 * range(&mut rng, 0.7, 1.3);
        out.push(Burst {
            kind: BurstType::TypeIII,
            start_secs: range(&mut rng, 0.0, 86_400.0),
            duration_secs: range(&mut rng, 2.0, 15.0),
            peak_db_above_galactic: range(&mut rng, 5.0, 25.0),
            drift_mhz_per_s: drift,
            start_freq_mhz: f0,
        });
    }
    // Type II: minutes, drift about -0.1 MHz/s.
    for _ in 0..poisson(&mut rng, 1.2 * s) {
        out.push(Burst {
            kind: BurstType::TypeII,
            start_secs: range(&mut rng, 0.0, 86_400.0),
            duration_secs: range(&mut rng, 300.0, 1_800.0),
            peak_db_above_galactic: range(&mut rng, 5.0, 25.0),
            drift_mhz_per_s: -0.1 * range(&mut rng, 0.5, 1.5),
            start_freq_mhz: range(&mut rng, 20.0, 100.0),
        });
    }
    // Type IV: tens of minutes to hours, very slow drift.
    for _ in 0..poisson(&mut rng, 0.4 * s) {
        out.push(Burst {
            kind: BurstType::TypeIV,
            start_secs: range(&mut rng, 0.0, 86_400.0),
            duration_secs: range(&mut rng, 1_800.0, 10_800.0),
            peak_db_above_galactic: range(&mut rng, 5.0, 25.0),
            drift_mhz_per_s: -0.005 * range(&mut rng, 0.5, 1.5),
            start_freq_mhz: range(&mut rng, 20.0, 150.0),
        });
    }
    // Type I: noise storms of hours, small level, no drift.
    for _ in 0..poisson(&mut rng, 1.0 * s) {
        out.push(Burst {
            kind: BurstType::TypeI,
            start_secs: range(&mut rng, 0.0, 86_400.0),
            duration_secs: range(&mut rng, 3_600.0, 14_400.0),
            peak_db_above_galactic: range(&mut rng, 1.0, 4.0),
            drift_mhz_per_s: 0.0,
            start_freq_mhz: range(&mut rng, 50.0, 200.0),
        });
    }
    out.sort_by(|a, b| a.start_secs.total_cmp(&b.start_secs));
    out
}

/// Extra noise in dB above galactic at `f_mhz` and `t_secs_of_day`.
/// Each burst is a Gaussian ridge (3 MHz sigma) around its drifting
/// frequency with a sine temporal envelope; powers add linearly.
/// Returns 0 when no burst is active at that frequency.
pub fn level_db_at(bursts: &[Burst], t_secs_of_day: f64, f_mhz: f64) -> f64 {
    let mut excess = 0.0;
    for b in bursts {
        let dt = t_secs_of_day - b.start_secs;
        if dt < 0.0 || dt > b.duration_secs || b.duration_secs <= 0.0 {
            continue;
        }
        let fb = b.start_freq_mhz + b.drift_mhz_per_s * dt;
        let z = (f_mhz - fb) / RIDGE_WIDTH_MHZ;
        let ridge = (-0.5 * z * z).exp();
        let env = (std::f64::consts::PI * dt / b.duration_secs).sin().max(0.0);
        let db = b.peak_db_above_galactic.max(0.0) * ridge * env;
        excess += 10f64.powf(db / 10.0) - 1.0;
    }
    if excess <= 0.0 {
        0.0
    } else {
        10.0 * (1.0 + excess).log10()
    }
}

/// Quiet-Sun noise contribution in dB above galactic noise.
///
/// Tiny on HF: typically below 1 dB for HF antennas (below about 30 MHz it is
/// a few hundredths of a dB), increasing with frequency and with the solar
/// flux index `sfi`. Zero when the Sun is at or below the horizon.
/// Empirical sketch: ratio = 2e-3 * (sfi/100) * (f/30)^2 * (alt/90).
pub fn sun_noise_db(f_mhz: f64, sfi: f64, sun_altitude_deg: f64) -> f64 {
    if sun_altitude_deg <= 0.0 || f_mhz <= 0.0 || sfi <= 0.0 {
        return 0.0;
    }
    let ratio = 2.0e-3
        * (sfi / 100.0)
        * (f_mhz / 30.0).powi(2)
        * (sun_altitude_deg.min(90.0) / 90.0);
    10.0 * (1.0 + ratio).log10()
}

/// Map big Type II / Type IV events to a flare class for the space-weather
/// model: 'X' for the strongest, 'M' for strong, otherwise `None`.
pub fn flare_class_from_burst(b: &Burst) -> Option<char> {
    let (x_at, m_at) = match b.kind {
        BurstType::TypeII => (18.0, 10.0),
        BurstType::TypeIV => (14.0, 7.0),
        _ => return None,
    };
    if b.peak_db_above_galactic >= x_at {
        Some('X')
    } else if b.peak_db_above_galactic >= m_at {
        Some('M')
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic() {
        assert_eq!(bursts_for_day(2025, 100, 120.0, 7), bursts_for_day(2025, 100, 120.0, 7));
    }

    #[test]
    fn more_bursts_at_high_ssn() {
        let (mut lo, mut hi) = (0usize, 0usize);
        for seed in 0..200u64 {
            lo += bursts_for_day(2025, 50, 20.0, seed).len();
            hi += bursts_for_day(2025, 50, 150.0, seed).len();
        }
        assert!(hi > lo, "hi {hi} lo {lo}");
    }

    #[test]
    fn type_iii_sweeps_down() {
        let b = Burst {
            kind: BurstType::TypeIII,
            start_secs: 100.0,
            duration_secs: 10.0,
            peak_db_above_galactic: 20.0,
            drift_mhz_per_s: -2.0,
            start_freq_mhz: 30.0,
        };
        let peak_t = |f: f64| {
            let (mut best_t, mut best) = (0.0, -1.0);
            for i in 0..=1000 {
                let t = 100.0 + i as f64 * 0.01;
                let l = level_db_at(&[b], t, f);
                if l > best {
                    best = l;
                    best_t = t;
                }
            }
            best_t
        };
        assert!(peak_t(15.0) > peak_t(25.0));
    }

    #[test]
    fn zero_when_no_bursts() {
        assert_eq!(level_db_at(&[], 1000.0, 20.0), 0.0);
    }

    #[test]
    fn level_bounded() {
        for seed in 0..20u64 {
            let bs = bursts_for_day(2025, 10, 200.0, seed);
            let max = 10.0 * (1.0 + bs.len() as f64 * 10f64.powf(2.5)).log10();
            for i in 0..200 {
                for f in [5.0, 20.0, 50.0, 100.0] {
                    let l = level_db_at(&bs, i as f64 * 432.0, f);
                    assert!(l >= 0.0 && l <= max);
                }
            }
        }
    }

    #[test]
    fn durations_by_type() {
        for seed in 0..100u64 {
            for b in bursts_for_day(2025, 200, 150.0, seed) {
                match b.kind {
                    BurstType::TypeIII => assert!(b.duration_secs < 20.0),
                    BurstType::TypeIV => assert!(b.duration_secs > 600.0),
                    _ => {}
                }
            }
        }
    }

    #[test]
    fn sun_noise_zero_below_horizon() {
        assert_eq!(sun_noise_db(100.0, 150.0, -5.0), 0.0);
        assert_eq!(sun_noise_db(100.0, 150.0, 0.0), 0.0);
        assert!(sun_noise_db(14.0, 150.0, 60.0) < 1.0);
    }
}
