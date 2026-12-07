// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! HF fading beyond the two-path Watterson model (src/fading.rs). All
//! models use public textbook statistics only.
//!
//! * [`RicianTap`]: `new(k_db, doppler_spread_hz, &mut Rng)`,
//!   `gain(t_secs) -> C`. Fixed line-of-sight plus Rayleigh scatter, unit
//!   mean power. Models ground wave plus sky wave.
//! * [`SlowQsb`]: `new(sigma_db, correlation_secs, seed)`,
//!   `next_db(dt_secs) -> f64`. Ornstein-Uhlenbeck wander in dB, stationary
//!   standard deviation `sigma_db`, so the amplitude is lognormal.
//! * [`selective_fading_am_distortion`]`(carrier_gain, sideband_gain) -> f64`
//!   AM over-modulation clipping amount 0..1 (nominal depth 0.5), with
//!   [`selective_fading_am_distortion_depth`] taking the depth explicitly,
//!   and [`fade_depth_db`]`(&[power]) -> f64` (10th to 90th percentile).
//! * [`flutter_fader`]`(rate_hz, flutter_hz, depth, seed)`: closure giving
//!   one amplitude factor (mean 1) per call, 5..30 Hz auroral flutter with
//!   jittered period.
//! * [`level_crossing_rate_hz`] and [`mean_fade_duration_secs`]
//!   `(level_rel_rms, doppler_spread_hz)`: Rayleigh LCR and average fade
//!   duration. Convention: f_d = doppler_spread_hz / 2, the rms (Gaussian
//!   sigma) Doppler, matching the Watterson definition. For a Gaussian
//!   Doppler spectrum LCR = sqrt(2 pi) f_d rho exp(-rho^2) and
//!   AFD = (exp(rho^2) - 1) / (rho f_d sqrt(2 pi)), rho = level / rms.

use crate::cplx::C;
use crate::rng::Rng;
use std::f64::consts::TAU;

const OSCILLATORS: usize = 16;

/// Rician fading path: fixed line of sight plus Rayleigh scatter, mean power 1.
pub struct RicianTap {
    los: C,
    scatter_amp: f64,
    freq_hz: [f64; OSCILLATORS],
    phase: [f64; OSCILLATORS],
}

impl RicianTap {
    /// `k_db` is the ratio of line-of-sight to scattered power in dB.
    /// `doppler_spread_hz` is twice the Gaussian sigma of the scatter
    /// spectrum, as in the Watterson model.
    pub fn new(k_db: f64, doppler_spread_hz: f64, rng: &mut Rng) -> RicianTap {
        let k = 10f64.powf(k_db / 10.0);
        let los_phase = TAU * rng.uniform();
        let sigma = doppler_spread_hz / 2.0;
        let mut freq_hz = [0.0; OSCILLATORS];
        let mut phase = [0.0; OSCILLATORS];
        for i in 0..OSCILLATORS {
            freq_hz[i] = sigma * rng.gaussian();
            phase[i] = TAU * rng.uniform();
        }
        RicianTap {
            los: C::cis(los_phase) * (k / (k + 1.0)).sqrt(),
            scatter_amp: (1.0 / (k + 1.0)).sqrt() / (OSCILLATORS as f64).sqrt(),
            freq_hz,
            phase,
        }
    }

    pub fn gain(&self, t_secs: f64) -> C {
        let mut sum = C::ZERO;
        for i in 0..OSCILLATORS {
            sum += C::cis(TAU * self.freq_hz[i] * t_secs + self.phase[i]);
        }
        self.los + sum * self.scatter_amp
    }
}

/// Slow lognormal amplitude wander (QSB) as an Ornstein-Uhlenbeck process in dB.
pub struct SlowQsb {
    sigma_db: f64,
    correlation_secs: f64,
    state_db: f64,
    rng: Rng,
}

impl SlowQsb {
    pub fn new(sigma_db: f64, correlation_secs: f64, seed: u64) -> SlowQsb {
        let mut rng = Rng::new(seed);
        // Start from the stationary distribution.
        let state_db = sigma_db * rng.gaussian();
        SlowQsb {
            sigma_db,
            correlation_secs,
            state_db,
            rng,
        }
    }

    /// Advance by `dt_secs` and return the current deviation in dB. The
    /// exact discretisation keeps the stationary std equal to `sigma_db`
    /// for any step size.
    pub fn next_db(&mut self, dt_secs: f64) -> f64 {
        let a = if self.correlation_secs > 0.0 {
            (-dt_secs.max(0.0) / self.correlation_secs).exp()
        } else {
            0.0
        };
        let noise = self.sigma_db * (1.0 - a * a).sqrt() * self.rng.gaussian();
        self.state_db = a * self.state_db + noise;
        self.state_db
    }
}

/// Nominal modulation depth assumed by [`selective_fading_am_distortion`].
const NOMINAL_DEPTH: f64 = 0.5;

/// AM distortion factor 0..1 for selective fading, assuming a nominal
/// modulation depth of 0.5. See [`selective_fading_am_distortion_depth`].
pub fn selective_fading_am_distortion(carrier_gain: C, sideband_gain: C) -> f64 {
    selective_fading_am_distortion_depth(carrier_gain, sideband_gain, NOMINAL_DEPTH)
}

/// When the carrier fades relative to the sidebands, the envelope detector
/// sees an effective modulation depth m_eff = m |sb| / |c|. Above 1 the
/// envelope 1 + m_eff cos(wt) goes negative and the audio is clipped. The
/// returned clipping amount is 0 for m_eff <= 1 and 1 - 1/m_eff above it,
/// approaching 1 as the carrier vanishes.
pub fn selective_fading_am_distortion_depth(carrier_gain: C, sideband_gain: C, m: f64) -> f64 {
    let c = carrier_gain.norm_sqr().sqrt();
    let sb = sideband_gain.norm_sqr().sqrt();
    if sb <= 0.0 || m <= 0.0 {
        return 0.0;
    }
    if c <= 0.0 {
        return 1.0;
    }
    let m_eff = m * sb / c;
    if m_eff <= 1.0 {
        0.0
    } else {
        (1.0 - 1.0 / m_eff).clamp(0.0, 1.0)
    }
}

/// Spread in dB between the 10th and 90th percentile of the given powers.
pub fn fade_depth_db(samples_power: &[f64]) -> f64 {
    let mut v: Vec<f64> = samples_power
        .iter()
        .copied()
        .filter(|p| p.is_finite() && *p > 0.0)
        .collect();
    if v.len() < 2 {
        return 0.0;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let at = |q: f64| v[((q * (v.len() - 1) as f64).round() as usize).min(v.len() - 1)];
    10.0 * (at(0.9) / at(0.1)).log10()
}

/// Quasi-periodic amplitude flutter (auroral flutter, typically 5..30 Hz).
/// Each call returns the next amplitude factor, sampled at `rate_hz`:
/// 1 + depth cos(phase), mean 1. The period is redrawn each cycle with
/// about 20 percent random jitter. `depth` is clamped to 0..1.
pub fn flutter_fader(
    rate_hz: f64,
    flutter_hz: f64,
    depth: f64,
    seed: u64,
) -> impl FnMut() -> f64 {
    let mut rng = Rng::new(seed);
    let depth = depth.clamp(0.0, 1.0);
    let dt = 1.0 / rate_hz;
    let mut phase = TAU * rng.uniform();
    let mut cycle_hz = flutter_hz;
    move || {
        let out = 1.0 + depth * phase.cos();
        phase += TAU * cycle_hz * dt;
        if phase >= TAU {
            phase -= TAU;
            let jitter = (1.0 + 0.2 * rng.gaussian()).clamp(0.5, 1.5);
            cycle_hz = flutter_hz * jitter;
        }
        out
    }
}

/// Rayleigh level-crossing rate in Hz at `level_rel_rms` (rho = level / rms
/// amplitude). Uses f_d = doppler_spread_hz / 2.
pub fn level_crossing_rate_hz(level_rel_rms: f64, doppler_spread_hz: f64) -> f64 {
    let fd = doppler_spread_hz / 2.0;
    let rho = level_rel_rms;
    TAU.sqrt() * fd * rho * (-rho * rho).exp()
}

/// Mean fade duration in seconds below `level_rel_rms`:
/// (exp(rho^2) - 1) / (rho f_d sqrt(2 pi)), f_d = doppler_spread_hz / 2.
pub fn mean_fade_duration_secs(level_rel_rms: f64, doppler_spread_hz: f64) -> f64 {
    let fd = doppler_spread_hz / 2.0;
    let rho = level_rel_rms;
    if rho <= 0.0 || fd <= 0.0 {
        return f64::INFINITY;
    }
    ((rho * rho).exp() - 1.0) / (rho * fd * TAU.sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn powers_at_t0(k_db: f64) -> Vec<f64> {
        (0..3000u64)
            .map(|s| {
                let mut rng = Rng::new(s);
                RicianTap::new(k_db, 1.0, &mut rng).gain(0.0).norm_sqr()
            })
            .collect()
    }

    #[test]
    fn rician_mean_power_is_one() {
        for k in [-100.0, 0.0, 10.0, 20.0] {
            let p = powers_at_t0(k);
            let mean = p.iter().sum::<f64>() / p.len() as f64;
            assert!((mean - 1.0).abs() < 0.1, "K {k} mean {mean}");
        }
    }

    #[test]
    fn rician_k0_has_rayleigh_like_deep_fades() {
        // K -> -inf is pure Rayleigh: P(power < 0.1) = 1 - exp(-0.1) = 0.095.
        // K = 0 dB has fewer deep fades than Rayleigh but clearly some.
        let ray = powers_at_t0(-100.0);
        let frac = ray.iter().filter(|&&p| p < 0.1).count() as f64 / ray.len() as f64;
        assert!((frac - 0.095).abs() < 0.04, "rayleigh frac {frac}");
        let k0 = powers_at_t0(0.0);
        let f0 = k0.iter().filter(|&&p| p < 0.1).count() as f64 / k0.len() as f64;
        assert!(f0 > 0.005 && f0 < frac, "K0 frac {f0}");
    }

    #[test]
    fn rician_k20_has_no_deep_fades() {
        let p = powers_at_t0(20.0);
        assert_eq!(p.iter().filter(|&&x| x < 0.1).count(), 0);
    }

    #[test]
    fn ou_stationary_std_and_autocorrelation() {
        let mut q = SlowQsb::new(3.0, 20.0, 5);
        let n = 100_000;
        let x: Vec<f64> = (0..n).map(|_| q.next_db(1.0)).collect();
        let mean = x.iter().sum::<f64>() / n as f64;
        let var = x.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n as f64;
        assert!((var.sqrt() - 3.0).abs() < 0.45, "std {}", var.sqrt());
        let ac = |lag: usize| {
            let s: f64 = (0..n - lag)
                .map(|i| (x[i] - mean) * (x[i + lag] - mean))
                .sum();
            s / (n - lag) as f64 / var
        };
        let (r1, r20, r200) = (ac(1), ac(20), ac(200));
        assert!(r1 > 0.9, "r1 {r1}");
        assert!((r20 - (-1.0f64).exp()).abs() < 0.1, "r20 {r20}");
        assert!(r200.abs() < 0.1 && r200 < r20 && r20 < r1, "r200 {r200}");
    }

    #[test]
    fn selective_fading_distortion() {
        let sb = C::new(1.0, 0.0);
        assert_eq!(selective_fading_am_distortion(C::new(1.0, 0.0), sb), 0.0);
        assert_eq!(selective_fading_am_distortion(C::new(0.0, 0.6), sb), 0.0);
        let d = selective_fading_am_distortion(C::new(0.2, 0.0), sb);
        // m_eff = 0.5 / 0.2 = 2.5, clipping 1 - 0.4 = 0.6.
        assert!((d - 0.6).abs() < 1e-12, "d {d}");
        assert_eq!(selective_fading_am_distortion(C::ZERO, sb), 1.0);
    }

    #[test]
    fn fade_depth_of_known_spread() {
        let p: Vec<f64> = (1..=101).map(|i| i as f64).collect();
        // p10 = 11, p90 = 91
        let d = fade_depth_db(&p);
        assert!((d - 10.0 * (91.0f64 / 11.0).log10()).abs() < 0.01, "d {d}");
    }

    #[test]
    fn flutter_mean_is_one() {
        let mut f = flutter_fader(1000.0, 15.0, 0.6, 3);
        let n = 100_000;
        let v: Vec<f64> = (0..n).map(|_| f()).collect();
        let mean = v.iter().sum::<f64>() / n as f64;
        assert!((mean - 1.0).abs() < 0.02, "mean {mean}");
        assert!(v.iter().cloned().fold(f64::MAX, f64::min) < 0.5);
        assert!(v.iter().cloned().fold(0.0, f64::max) > 1.5);
    }

    #[test]
    fn level_crossing_matches_hand_computation() {
        // rho = 1, spread 2 Hz => f_d = 1 Hz.
        // LCR = sqrt(2 pi) e^-1 = 0.92214; AFD = (e - 1) / sqrt(2 pi) = 0.68551.
        let lcr = level_crossing_rate_hz(1.0, 2.0);
        assert!((lcr - 0.92214).abs() < 1e-4, "lcr {lcr}");
        let afd = mean_fade_duration_secs(1.0, 2.0);
        assert!((afd - 0.68551).abs() < 1e-4, "afd {afd}");
    }
}
