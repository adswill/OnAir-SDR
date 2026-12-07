// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Polarisation effects on HF skywave signals (public magneto-ionic theory).
//!
//! - [`PolarisationFader`]: slow polarisation fading seen by a LINEAR receive
//!   antenna. `new(rate_hz, seed, rotation_rate_hz)`, then
//!   `gain_db(dt_secs) -> f64` returns the loss in dB (>= 0, 0 = perfectly
//!   matched, capped at 25 dB) relative to matched polarisation.
//! - [`mismatch_loss_db`]: cos-law loss between two linear polarisation
//!   angles (degrees), capped at 30 dB.
//! - [`ox_split_fading`]: amplitude envelope (mean square 1) of the beating
//!   of the ordinary (O) and extraordinary (X) magneto-ionic components.
//! - [`faraday_rotation_turns`]: Faraday rotation in turns for a given
//!   frequency, TEC and parallel field.

use crate::cplx::C;
use crate::rng::Rng;

const LOSS_FLOOR_FADER_DB: f64 = 25.0;
const LOSS_FLOOR_MISMATCH_DB: f64 = 30.0;

fn cos_law_loss_db(angle_rad: f64, floor_db: f64) -> f64 {
    let c = angle_rad.cos().abs();
    if c <= 0.0 {
        return floor_db;
    }
    (-20.0 * c.log10()).clamp(0.0, floor_db)
}

/// Polarisation mismatch loss (dB, >= 0) between a linearly polarised wave
/// and a linear receive antenna: `-20 log10 |cos(dtheta)|`, capped at 30 dB.
pub fn mismatch_loss_db(tx_pol_deg: f64, rx_pol_deg: f64) -> f64 {
    cos_law_loss_db((tx_pol_deg - rx_pol_deg).to_radians(), LOSS_FLOOR_MISMATCH_DB)
}

/// Slow polarisation fading for a linear receive antenna.
///
/// The polarisation angle mismatch follows a mean-reverting (Ornstein-
/// Uhlenbeck) random walk with stationary standard deviation of about 0.7 rad
/// (40 degrees) and correlation time `1 / (2 pi rotation_rate_hz)`. The loss
/// is `-20 log10 |cos(mismatch)|`, capped at 25 dB, giving a mean of a few dB
/// with rare deep fades.
pub struct PolarisationFader {
    rate_hz: f64,
    rotation_rate_hz: f64,
    angle: f64,
    rng: Rng,
}

const ANGLE_SIGMA_RAD: f64 = 0.7;

impl PolarisationFader {
    /// `rate_hz` is the nominal call rate (used when `dt_secs <= 0`),
    /// `rotation_rate_hz` (about 0.01..0.2) sets how fast the angle wanders.
    pub fn new(rate_hz: f64, seed: u64, rotation_rate_hz: f64) -> Self {
        let mut rng = Rng::new(seed);
        let angle = ANGLE_SIGMA_RAD * rng.gaussian();
        PolarisationFader {
            rate_hz,
            rotation_rate_hz: rotation_rate_hz.max(1e-6),
            angle,
            rng,
        }
    }

    /// Advance by `dt_secs` and return the polarisation loss in dB (>= 0).
    pub fn gain_db(&mut self, dt_secs: f64) -> f64 {
        let dt = if dt_secs > 0.0 {
            dt_secs
        } else {
            1.0 / self.rate_hz.max(1e-9)
        };
        let tau = 1.0 / (2.0 * std::f64::consts::PI * self.rotation_rate_hz);
        let a = (-dt / tau).exp();
        let s = ANGLE_SIGMA_RAD * (1.0 - a * a).max(0.0).sqrt();
        self.angle = a * self.angle + s * self.rng.gaussian();
        cos_law_loss_db(self.angle, LOSS_FLOOR_FADER_DB)
    }
}

/// Amplitude envelope of two interfering magneto-ionic (O and X) components.
///
/// Component amplitudes are 1 and `r` (random, 0.2..1.0), with random initial
/// phase and relative phase rotating at `beat_hz`. The envelope is
/// `|1 + r e^{j(2 pi beat t + phi)}| / sqrt(1 + r^2)`, so its mean square is 1
/// over whole beat cycles. Samples are spaced `1 / rate_hz` apart.
pub fn ox_split_fading(rng: &mut Rng, n: usize, beat_hz: f64, rate_hz: f64) -> Vec<f64> {
    let r = 0.2 + 0.8 * rng.uniform();
    let phi = 2.0 * std::f64::consts::PI * rng.uniform();
    let norm = 1.0 / (1.0 + r * r).sqrt();
    (0..n)
        .map(|i| {
            let t = i as f64 / rate_hz;
            let b = C::cis(2.0 * std::f64::consts::PI * beat_hz * t + phi);
            let re = 1.0 + r * b.re;
            let im = r * b.im;
            (re * re + im * im).sqrt() * norm
        })
        .collect()
}

/// Faraday rotation in TURNS (rotation in radians / 2 pi).
///
/// Derivation: for the quasi-longitudinal approximation,
/// `Omega [rad] = e^3 / (8 pi^2 eps0 m_e^2 c) * B_par[T] * N_T[el/m^2] / f^2[Hz]`
/// and the constant evaluates to about 2.365e4 (SI units).
/// With the inputs here: `B_par[T] = b_para_gauss * 1e-4`, `N_T = tec_tecu * 1e16`
/// and `f = f_mhz * 1e6`.
///
/// Example: 14 MHz, 30 TECU, 0.5 G: B = 5e-5 T, N = 3e17 el/m^2,
/// Omega = 2.365e4 * 5e-5 * 3e17 / 1.96e14 ~= 1810 rad ~= 288 turns.
pub fn faraday_rotation_turns(f_mhz: f64, tec_tecu: f64, b_para_gauss: f64) -> f64 {
    let f_hz = f_mhz * 1e6;
    let omega = 2.365e4 * (b_para_gauss * 1e-4) * (tec_tecu * 1e16) / (f_hz * f_hz);
    omega / (2.0 * std::f64::consts::PI)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mismatch_basics() {
        assert!(mismatch_loss_db(30.0, 30.0).abs() < 1e-9);
        assert!((mismatch_loss_db(0.0, 90.0) - 30.0).abs() < 1e-9);
        assert!((mismatch_loss_db(0.0, 60.0) - 6.02).abs() < 0.01);
    }

    #[test]
    fn deep_fades_rare() {
        let mut f = PolarisationFader::new(10.0, 7, 0.05);
        let n = 20000;
        let mut deep = 0;
        let mut sum = 0.0;
        for _ in 0..n {
            let l = f.gain_db(0.1);
            assert!((0.0..=25.0 + 1e-9).contains(&l));
            if l > 15.0 {
                deep += 1;
            }
            sum += l;
        }
        assert!((deep as f64) / (n as f64) < 0.10);
        assert!(sum / (n as f64) < 8.0);
    }

    #[test]
    fn ox_mean_power_one() {
        let mut rng = Rng::new(3);
        let v = ox_split_fading(&mut rng, 20000, 0.2, 10.0);
        let p = v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64;
        assert!((p - 1.0).abs() < 0.15, "p = {p}");
    }

    #[test]
    fn faraday_many_turns_and_inverse_square() {
        let t14 = faraday_rotation_turns(14.0, 30.0, 0.5);
        assert!(t14 > 10.0);
        let t28 = faraday_rotation_turns(28.0, 30.0, 0.5);
        assert!((t14 / t28 - 4.0).abs() < 1e-9);
    }

    #[test]
    fn deterministic_per_seed() {
        let run = |s| {
            let mut f = PolarisationFader::new(10.0, s, 0.05);
            (0..50).map(|_| f.gain_db(0.1)).collect::<Vec<_>>()
        };
        assert_eq!(run(5), run(5));
        assert_ne!(run(5), run(6));
        let mut a = Rng::new(9);
        let mut b = Rng::new(9);
        assert_eq!(
            ox_split_fading(&mut a, 100, 0.1, 10.0),
            ox_split_fading(&mut b, 100, 0.1, 10.0)
        );
    }
}
