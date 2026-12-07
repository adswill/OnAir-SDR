// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Atmospheric (lightning) noise.
//!
//! API SUMMARY
//! - `atmospheric_fam_db(f_mhz, lat_deg, utc_hours, day_of_year) -> f64`:
//!   simplified median atmospheric noise figure Fa in dB above kT0b.
//! - `combine_fam_db(values) -> f64`: power sum of noise figures given in dB.
//! - `Crackle`: impulsive noise source for the synth.
//!   - `Crackle::new(rate_hz, seed)`
//!   - `Crackle::set_level(strength, bursts_per_sec)`
//!   - `Crackle::next() -> f64` (one sample per call)
//!   - `Crackle::bursts_started() -> u64` (diagnostic counter)
//!
//! # Model and its limits
//!
//! This is an APPROXIMATION of the charts in ITU-R Recommendation P.372
//! ("Radio noise"). It is NOT a reproduction of the Recommendation's
//! numerical coefficient tables. It mimics the qualitative behaviour of:
//! the Fa-versus-frequency curves (about 25..30 dB per decade fall-off
//! through HF, here 27.5 dB/decade), the diurnal (4-hour time block) world
//! maps of Fam at 1 MHz (night much noisier than day, notably at low HF),
//! the seasonal maps (summer noisier than winter) and the geographic
//! pattern (tropical thunderstorm regions noisier than temperate ones).
//! Above about 20 MHz atmospheric noise is negligible in reality; the
//! formula keeps falling, and callers should combine it with galactic and
//! man-made noise via [`combine_fam_db`].
//!
//! Longitude is not an input, so `utc_hours` is treated as local solar time.

/// Base Fa at 1 MHz, temperate night, equinox (dB above kT0b).
const FA_1MHZ_NIGHT_DB: f64 = 70.0;
/// Fall-off with frequency in dB per decade.
const SLOPE_DB_PER_DECADE: f64 = 27.5;
/// Night minus day at 3.5 MHz (dB).
const DAY_DROP_3_5_MHZ_DB: f64 = 10.0;
/// Extra noise for tropical latitudes (dB).
const TROPICAL_EXTRA_DB: f64 = 7.5;
/// Seasonal swing amplitude at mid latitudes (dB, +/-).
const SEASON_AMPL_DB: f64 = 4.0;

/// Weight 1.0 in full daytime (local 8..16), 0.0 at night (before 6 or
/// after 18), linear ramps in between.
fn day_weight(local_hours: f64) -> f64 {
    let h = local_hours.rem_euclid(24.0);
    if (8.0..=16.0).contains(&h) {
        1.0
    } else if h > 6.0 && h < 8.0 {
        (h - 6.0) / 2.0
    } else if h > 16.0 && h < 18.0 {
        (18.0 - h) / 2.0
    } else {
        0.0
    }
}

/// Fraction of the daytime reduction that applies at `f_mhz`: 1 up to
/// 3.5 MHz, shrinking (in log frequency) to 0 at 20 MHz and above.
fn day_effect_scale(f_mhz: f64) -> f64 {
    if f_mhz <= 3.5 {
        1.0
    } else if f_mhz >= 20.0 {
        0.0
    } else {
        1.0 - (f_mhz / 3.5).log10() / (20.0_f64 / 3.5).log10()
    }
}

/// Simplified median atmospheric noise figure Fa (dB above kT0b).
///
/// Approximates the shape of ITU-R P.372 atmospheric noise charts (Fam
/// versus frequency, time block and season); see the module docs. `utc_hours`
/// is used as local time (no longitude input). `day_of_year` is 1..=366.
/// Latitude north positive; seasons flip in the southern hemisphere.
pub fn atmospheric_fam_db(f_mhz: f64, lat_deg: f64, utc_hours: f64, day_of_year: u32) -> f64 {
    let f = f_mhz.max(0.01);
    let mut fa = FA_1MHZ_NIGHT_DB - SLOPE_DB_PER_DECADE * f.log10();

    // Daytime reduction: ~10 dB at 3.5 MHz, negligible above 20 MHz.
    let drop = DAY_DROP_3_5_MHZ_DB * day_effect_scale(f) * day_weight(utc_hours);
    fa -= drop;

    // Tropical thunderstorm belt: full bonus below 25 deg, fading to zero by 40 deg.
    let alat = lat_deg.abs();
    let trop = if alat < 25.0 {
        1.0
    } else if alat < 40.0 {
        (40.0 - alat) / 15.0
    } else {
        0.0
    };
    fa += TROPICAL_EXTRA_DB * trop;

    // Seasonal term: northern summer peaks near day 172; flipped in the south.
    let phase = 2.0 * std::f64::consts::PI * (day_of_year as f64 - 172.0) / 365.0;
    let hemi = if lat_deg >= 0.0 { 1.0 } else { -1.0 };
    let lat_scale = (alat / 40.0).min(1.0);
    fa += SEASON_AMPL_DB * hemi * lat_scale * phase.cos();

    fa
}

/// Power sum of noise figures given in dB. Returns `f64::NEG_INFINITY` for an
/// empty slice.
pub fn combine_fam_db(values: &[f64]) -> f64 {
    let sum: f64 = values.iter().map(|v| 10f64.powf(v / 10.0)).sum();
    if sum <= 0.0 {
        f64::NEG_INFINITY
    } else {
        10.0 * sum.log10()
    }
}

/// Impulsive "crackle" source: Poisson-timed short decaying noise bursts.
pub struct Crackle {
    rate_hz: f64,
    rng: crate::rng::Rng,
    strength: f64,
    bursts_per_sec: f64,
    env: f64,
    decay: f64,
    started: u64,
}

impl Crackle {
    /// New source at `rate_hz` samples per second; silent until `set_level`.
    pub fn new(rate_hz: f64, seed: u64) -> Crackle {
        Crackle {
            rate_hz: rate_hz.max(1.0),
            rng: crate::rng::Rng::new(seed),
            strength: 0.0,
            bursts_per_sec: 0.0,
            env: 0.0,
            decay: 0.0,
            started: 0,
        }
    }

    /// `strength` 0..1 (burst amplitude), `bursts_per_sec` mean burst rate.
    pub fn set_level(&mut self, strength: f64, bursts_per_sec: f64) {
        self.strength = strength.clamp(0.0, 1.0);
        self.bursts_per_sec = bursts_per_sec.max(0.0);
    }

    /// Number of bursts begun since construction (diagnostic).
    pub fn bursts_started(&self) -> u64 {
        self.started
    }

    /// Next sample: exactly 0.0 when idle, otherwise a decaying noise burst.
    pub fn next(&mut self) -> f64 {
        if self.strength > 0.0 && self.bursts_per_sec > 0.0 {
            let p = (self.bursts_per_sec / self.rate_hz).min(1.0);
            if self.rng.uniform() < p {
                self.started += 1;
                let amp = self.strength * (0.5 + self.rng.uniform());
                // Time constant 1..4 ms.
                let tau = (1.0 + 3.0 * self.rng.uniform()) * 1e-3;
                self.env += amp;
                self.decay = (-1.0 / (tau * self.rate_hz)).exp();
            }
        }
        if self.env < 1e-6 {
            self.env = 0.0;
            return 0.0;
        }
        let out = self.env * self.rng.gaussian();
        self.env *= self.decay;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monotone_with_frequency() {
        let mut prev = f64::INFINITY;
        for i in 0..60 {
            let f = 1.0 + i as f64 * 0.5;
            let v = atmospheric_fam_db(f, 45.0, 2.0, 100);
            assert!(v <= prev + 1e-9, "not monotone at {f}");
            prev = v;
        }
    }

    #[test]
    fn night_louder_than_day_at_3_5_mhz() {
        let night = atmospheric_fam_db(3.5, 45.0, 0.0, 100);
        let day = atmospheric_fam_db(3.5, 45.0, 12.0, 100);
        assert!((night - day - 10.0).abs() < 0.5);
        let n28 = atmospheric_fam_db(28.0, 45.0, 0.0, 100);
        let d28 = atmospheric_fam_db(28.0, 45.0, 12.0, 100);
        assert!((n28 - d28).abs() < 1e-9);
    }

    #[test]
    fn tropics_louder_than_temperate() {
        let t = atmospheric_fam_db(5.0, 10.0, 1.0, 100);
        let m = atmospheric_fam_db(5.0, 50.0, 1.0, 100);
        assert!(t > m + 4.0);
    }

    #[test]
    fn summer_not_quieter_than_winter() {
        assert!(atmospheric_fam_db(5.0, 50.0, 1.0, 172) >= atmospheric_fam_db(5.0, 50.0, 1.0, 355));
        assert!(atmospheric_fam_db(5.0, -50.0, 1.0, 355) >= atmospheric_fam_db(5.0, -50.0, 1.0, 172));
    }

    #[test]
    fn combine_equal_adds_3db() {
        let c = combine_fam_db(&[40.0, 40.0]);
        assert!((c - 40.0 - 3.0103).abs() < 1e-3);
    }

    #[test]
    fn crackle_burst_rate() {
        let rate = 8000.0;
        let mut c = Crackle::new(rate, 42);
        c.set_level(0.5, 20.0);
        let mut nonzero = 0usize;
        for _ in 0..(rate as usize * 10) {
            if c.next() != 0.0 {
                nonzero += 1;
            }
        }
        let got = c.bursts_started() as f64 / 10.0;
        assert!((got - 20.0).abs() <= 6.0, "rate {got}");
        assert!(nonzero > 0);
        assert!(nonzero < rate as usize * 10 / 2, "mostly silent");
    }

    #[test]
    fn crackle_deterministic() {
        let run = |seed| {
            let mut c = Crackle::new(8000.0, seed);
            c.set_level(0.8, 30.0);
            (0..16000).map(|_| c.next()).collect::<Vec<f64>>()
        };
        assert_eq!(run(7), run(7));
        assert_ne!(run(7), run(8));
    }

    #[test]
    fn crackle_zero_strength_silent() {
        let mut c = Crackle::new(8000.0, 1);
        c.set_level(0.0, 100.0);
        for _ in 0..16000 {
            assert_eq!(c.next(), 0.0);
        }
    }
}
