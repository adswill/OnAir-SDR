// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! HF circuit reliability helpers based on public ITU-R P.533 / P.1240
//! concepts (day-to-day variability, FOT, LUF, circuit reliability).
//!
//! - `fot_mhz(muf)`: frequency of optimum traffic, 0.85 * MUF.
//! - `muf_decile_ratios(lat, utc)`: (lower, upper) decile ratios of the
//!   day-to-day MUF relative to its median (approximation, see fn docs).
//! - `probability_open(f, muf_median, lat, utc)`: probability that `f` is
//!   below the instantaneous MUF.
//! - `luf_mhz(snr_req, snr_at_f, lo, hi)`: lowest usable frequency by bisection.
//! - `circuit_reliability(p_open, p_snr_ok)`: product of the two probabilities.
//! - `sample_open(p, rng)`: Bernoulli draw.
//! - `time_correlated_state(doy, utc, seed)`: smooth standard-normal variate.

use crate::rng::Rng;

/// z-score of the 90% point of a standard normal distribution.
const Z90: f64 = 1.281_551_565_5;

/// Frequency of optimum traffic: 0.85 times the MUF (MHz in, MHz out).
pub fn fot_mhz(muf: f64) -> f64 {
    0.85 * muf
}

/// Approximate decile ratios of the day-to-day variability of foF2 (and hence
/// the MUF), as (lower decile / median, upper decile / median).
///
/// Documented approximation of the public P.533 / P.1240 trend: at
/// mid-latitudes by day the lower decile is about 0.85 and the upper about
/// 1.15; at night the spread widens to 0.75 / 1.25. Variability also grows
/// toward high latitude: the ratios blend linearly to 0.75 / 1.25 between
/// 40 and 70 degrees absolute latitude. Local time is approximated by
/// `utc_hours` (no longitude is supplied): day weight peaks at 12 h.
pub fn muf_decile_ratios(lat_deg: f64, utc_hours: f64) -> (f64, f64) {
    let w = 0.5 * (1.0 + (std::f64::consts::TAU * (utc_hours - 12.0) / 24.0).cos());
    let lower = 0.85 - 0.10 * (1.0 - w);
    let upper = 1.15 + 0.10 * (1.0 - w);
    let g = ((lat_deg.abs() - 40.0) / 30.0).clamp(0.0, 1.0);
    (lower + (0.75 - lower) * g, upper + (1.25 - upper) * g)
}

/// Error function, Abramowitz & Stegun 7.1.26 (max abs error about 1.5e-7).
fn erf(x: f64) -> f64 {
    let sign = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let poly = t
        * (0.254_829_592
            + t * (-0.284_496_736 + t * (1.421_413_741 + t * (-1.453_152_027 + t * 1.061_405_429))));
    sign * (1.0 - poly * (-x * x).exp())
}

/// Standard normal CDF.
fn norm_cdf(z: f64) -> f64 {
    0.5 * (1.0 + erf(z / std::f64::consts::SQRT_2))
}

/// Probability that operating frequency `f_mhz` is below the instantaneous MUF.
///
/// The MUF is modelled as normal about `muf_median`, with separate standard
/// deviations below and above the median chosen so its 10% and 90% points
/// are `muf_median * lower` and `muf_median * upper` from
/// [`muf_decile_ratios`]. Returns 0.5 at the median, tending to 1 well
/// below and 0 well above it.
pub fn probability_open(f_mhz: f64, muf_median: f64, lat_deg: f64, utc_hours: f64) -> f64 {
    if muf_median <= 0.0 {
        return 0.0;
    }
    let (lo, hi) = muf_decile_ratios(lat_deg, utc_hours);
    let sigma = if f_mhz <= muf_median {
        (1.0 - lo) * muf_median / Z90
    } else {
        (hi - 1.0) * muf_median / Z90
    };
    1.0 - norm_cdf((f_mhz - muf_median) / sigma)
}

/// Lowest usable frequency: smallest `f` in [`lo`, `hi`] with
/// `snr_at_f(f) >= snr_required_db`, assuming SNR rises with frequency
/// (lower absorption). Bisection to 1 kHz. `None` if even `hi` fails;
/// `Some(lo)` if `lo` already satisfies the requirement.
pub fn luf_mhz(
    snr_required_db: f64,
    snr_at_f: &dyn Fn(f64) -> f64,
    lo: f64,
    hi: f64,
) -> Option<f64> {
    if snr_at_f(hi) < snr_required_db {
        return None;
    }
    if snr_at_f(lo) >= snr_required_db {
        return Some(lo);
    }
    let (mut a, mut b) = (lo, hi);
    while b - a > 1e-3 {
        let m = 0.5 * (a + b);
        if snr_at_f(m) >= snr_required_db {
            b = m;
        } else {
            a = m;
        }
    }
    Some(b)
}

/// Circuit reliability: probability both the path is open (frequency below
/// MUF) and the SNR requirement is met, treated as independent.
pub fn circuit_reliability(p_open: f64, p_snr_ok: f64) -> f64 {
    (p_open * p_snr_ok).clamp(0.0, 1.0)
}

/// Draw a Bernoulli outcome with probability `p`.
pub fn sample_open(p: f64, rng: &mut Rng) -> bool {
    rng.uniform() < p
}

/// Smooth pseudo-random standard-normal-like variate: a sum of 6 seeded
/// sinusoids (periods 3 to 9 hours, amplitude sqrt(2/6) each, so unit
/// variance), with fresh phases and periods for every day of year and seed.
/// Varies slowly (adjacent minutes differ little) and independently day to
/// day; the last two hours of a day cross over into the next day's draw. Used to make the instantaneous MUF wander realistically.
pub fn time_correlated_state(day_of_year: u32, utc_hours: f64, seed: u64) -> f64 {
    const BLEND_FROM_H: f64 = 22.0;
    let today = day_state(day_of_year, utc_hours, seed);
    if utc_hours <= BLEND_FROM_H {
        return today;
    }
    let next = if day_of_year >= 365 { 1 } else { day_of_year + 1 };
    // Cosine and sine weights keep the variance of the two draws at one.
    let a = std::f64::consts::FRAC_PI_2 * ((utc_hours - BLEND_FROM_H) / (24.0 - BLEND_FROM_H)).min(1.0);
    a.cos() * today + a.sin() * day_state(next, utc_hours - 24.0, seed)
}

/// One day's own wander.
fn day_state(day_of_year: u32, utc_hours: f64, seed: u64) -> f64 {
    const K: usize = 6;
    let mixed = seed
        ^ (day_of_year as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ 0xD1B5_4A32_D192_ED03;
    let mut rng = Rng::new(mixed);
    // Discard a few outputs so nearby seeds decorrelate.
    for _ in 0..4 {
        rng.next_u64();
    }
    let amp = (2.0 / K as f64).sqrt();
    let mut sum = 0.0;
    for _ in 0..K {
        let period_h = 3.0 + 6.0 * rng.uniform();
        let phase = std::f64::consts::TAU * rng.uniform();
        sum += amp * (std::f64::consts::TAU * utc_hours / period_h + phase).sin();
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fot_is_85_percent() {
        assert!((fot_mhz(20.0) - 17.0).abs() < 1e-12);
    }

    #[test]
    fn erf_accuracy() {
        let cases = [
            (0.0, 0.0),
            (0.5, 0.520_499_877_8),
            (1.0, 0.842_700_792_9),
            (2.0, 0.995_322_265_0),
            (-1.0, -0.842_700_792_9),
            (3.0, 0.999_977_909_5),
        ];
        for (x, e) in cases {
            assert!((erf(x) - e).abs() < 1e-3, "erf({x})");
        }
    }

    #[test]
    fn decile_ranges() {
        // 35 deg: at or below 40 deg the documented day ratios are 0.85 / 1.15; at
        // 45 deg they have already blended toward 0.75 / 1.25 (l = 0.833 < 0.84).
        let (l, u) = muf_decile_ratios(35.0, 12.0);
        assert!(l > 0.84 && u < 1.16);
        let (l, u) = muf_decile_ratios(45.0, 0.0);
        assert!(l < 0.78 && u > 1.22);
        let (l, u) = muf_decile_ratios(75.0, 12.0);
        assert!((l - 0.75).abs() < 1e-9 && (u - 1.25).abs() < 1e-9);
    }

    #[test]
    fn probability_open_shape() {
        let m = 20.0;
        for &(lat, h) in &[(45.0, 12.0), (45.0, 2.0), (70.0, 6.0)] {
            assert!((probability_open(m, m, lat, h) - 0.5).abs() < 1e-6);
            assert!(probability_open(0.5 * m, m, lat, h) > 0.99);
            assert!(probability_open(1.5 * m, m, lat, h) < 0.01);
            let mut prev = 1.0;
            for i in 1..60 {
                let p = probability_open(i as f64 * 0.5, m, lat, h);
                assert!(p <= prev + 1e-12);
                prev = p;
            }
        }
    }

    #[test]
    fn probability_matches_deciles() {
        let (lo, hi) = muf_decile_ratios(45.0, 12.0);
        let m = 20.0;
        assert!((probability_open(lo * m, m, 45.0, 12.0) - 0.9).abs() < 1e-3);
        assert!((probability_open(hi * m, m, 45.0, 12.0) - 0.1).abs() < 1e-3);
    }

    #[test]
    fn luf_bisection() {
        let snr = |f: f64| 4.0 * f - 20.0;
        let luf = luf_mhz(10.0, &snr, 1.0, 30.0).unwrap();
        assert!((luf - 7.5).abs() < 2e-3);
        assert!(luf_mhz(500.0, &snr, 1.0, 30.0).is_none());
        assert_eq!(luf_mhz(-100.0, &snr, 1.0, 30.0), Some(1.0));
    }

    #[test]
    fn reliability_and_sampling() {
        assert!((circuit_reliability(0.8, 0.5) - 0.4).abs() < 1e-12);
        let mut rng = Rng::new(7);
        let n = 20000;
        let hits = (0..n).filter(|_| sample_open(0.3, &mut rng)).count();
        assert!((hits as f64 / n as f64 - 0.3).abs() < 0.02);
        assert!(!sample_open(0.0, &mut rng));
    }

    #[test]
    fn state_continuity_and_independence() {
        for day in [10u32, 100, 200, 300] {
            for m in 0..(23 * 60) {
                let t = m as f64 / 60.0;
                let d = (time_correlated_state(day, t + 1.0 / 60.0, 5)
                    - time_correlated_state(day, t, 5))
                .abs();
                assert!(d < 0.1, "day {day} minute {m}: {d}");
            }
        }
        let diff: f64 = (0..24)
            .map(|h| {
                (time_correlated_state(10, h as f64, 5) - time_correlated_state(11, h as f64, 5))
                    .abs()
            })
            .sum();
        assert!(diff > 1.0);
    }

    #[test]
    fn state_statistics() {
        let mut v = Vec::new();
        for day in 1..=365u32 {
            for h in 0..24 {
                v.push(time_correlated_state(day, h as f64 + 0.5, 42));
            }
        }
        let n = v.len() as f64;
        let mean = v.iter().sum::<f64>() / n;
        let var = v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n;
        assert!(mean.abs() < 0.25, "mean {mean}");
        assert!((var.sqrt() - 1.0).abs() < 0.25, "std {}", var.sqrt());
    }
}
