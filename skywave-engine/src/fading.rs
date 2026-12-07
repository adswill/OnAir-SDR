// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Watterson-style HF fading: two independent Rayleigh-fading paths with a
//! small delay between them and a Gaussian Doppler spread (the model of
//! Watterson, Juroshek and Bensema, 1970, used in ITU-R F.1487).
//!
//! Each path gain is a sum of sinusoids whose frequencies are drawn from a
//! Gaussian, which gives a Gaussian Doppler spectrum and Rayleigh amplitudes.

use crate::cplx::C;
use crate::rng::Rng;

const OSCILLATORS: usize = 16;
/// The path gains are refreshed every this many samples.
const UPDATE_EVERY: u64 = 64;

/// Delay and Doppler spread of a fading condition.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    pub delay_ms: f64,
    pub doppler_spread_hz: f64,
}

impl Profile {
    /// ITU-R F.1487 "good": 0.5 ms, 0.1 Hz.
    pub const GOOD: Profile = Profile {
        delay_ms: 0.5,
        doppler_spread_hz: 0.1,
    };
    /// ITU-R F.1487 "moderate": 1 ms, 0.5 Hz.
    pub const MODERATE: Profile = Profile {
        delay_ms: 1.0,
        doppler_spread_hz: 0.5,
    };
    /// ITU-R F.1487 "poor": 2 ms, 1 Hz.
    pub const POOR: Profile = Profile {
        delay_ms: 2.0,
        doppler_spread_hz: 1.0,
    };

    pub fn parse(s: &str) -> Option<Option<Profile>> {
        match s.to_ascii_lowercase().as_str() {
            "none" | "off" => Some(None),
            "good" => Some(Some(Profile::GOOD)),
            "moderate" => Some(Some(Profile::MODERATE)),
            "poor" => Some(Some(Profile::POOR)),
            _ => None,
        }
    }
}

/// One Rayleigh-fading path with unit mean power.
pub struct Tap {
    freq_hz: [f64; OSCILLATORS],
    phase: [f64; OSCILLATORS],
}

impl Tap {
    /// `doppler_spread_hz` is twice the standard deviation of the Gaussian
    /// Doppler spectrum, as in the Watterson model.
    pub fn new(doppler_spread_hz: f64, rng: &mut Rng) -> Tap {
        let sigma = doppler_spread_hz / 2.0;
        let mut freq_hz = [0.0; OSCILLATORS];
        let mut phase = [0.0; OSCILLATORS];
        for k in 0..OSCILLATORS {
            freq_hz[k] = sigma * rng.gaussian();
            phase[k] = std::f64::consts::TAU * rng.uniform();
        }
        Tap { freq_hz, phase }
    }

    pub fn gain(&self, t_secs: f64) -> C {
        let mut sum = C::ZERO;
        for k in 0..OSCILLATORS {
            sum += C::cis(std::f64::consts::TAU * self.freq_hz[k] * t_secs + self.phase[k]);
        }
        sum * (1.0 / (OSCILLATORS as f64).sqrt())
    }
}

/// Two-path fading channel applied one sample at a time.
pub struct Watterson {
    taps: [Tap; 2],
    gains: [C; 2],
    history: Vec<C>,
    pos: usize,
    delay_samples: usize,
    rate_hz: f64,
    count: u64,
}

impl Watterson {
    pub fn new(profile: Profile, rate_hz: f64, seed: u64) -> Watterson {
        let mut rng = Rng::new(seed);
        let taps = [
            Tap::new(profile.doppler_spread_hz, &mut rng),
            Tap::new(profile.doppler_spread_hz, &mut rng),
        ];
        let delay_samples = ((profile.delay_ms * 1e-3 * rate_hz).round() as usize).max(1);
        Watterson {
            taps,
            gains: [C::ZERO; 2],
            history: vec![C::ZERO; delay_samples + 1],
            pos: 0,
            delay_samples,
            rate_hz,
            count: 0,
        }
    }

    pub fn delay_samples(&self) -> usize {
        self.delay_samples
    }

    /// Each path carries half the power, so the channel keeps unit mean power.
    pub fn process(&mut self, x: C) -> C {
        if self.count.is_multiple_of(UPDATE_EVERY) {
            let t = self.count as f64 / self.rate_hz;
            let h = std::f64::consts::FRAC_1_SQRT_2;
            self.gains[0] = self.taps[0].gain(t) * h;
            self.gains[1] = self.taps[1].gain(t) * h;
        }
        let len = self.history.len();
        self.history[self.pos] = x;
        let delayed = self.history[(self.pos + 1) % len];
        self.pos = (self.pos + 1) % len;
        self.count += 1;
        x * self.gains[0] + delayed * self.gains[1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rayleigh_mean_power_is_one() {
        let n = 4000;
        let mut sum = 0.0;
        for seed in 0..n {
            let mut rng = Rng::new(seed as u64 + 1000);
            let tap = Tap::new(1.0, &mut rng);
            sum += tap.gain(0.0).norm_sqr();
        }
        let mean = sum / n as f64;
        assert!((mean - 1.0).abs() < 0.08, "mean power {mean}");
    }

    #[test]
    fn rayleigh_deep_fade_probability() {
        // For Rayleigh fading, P(power < 0.1 of mean) = 1 - e^-0.1 = 0.0952.
        let n = 4000;
        let mut deep = 0;
        for seed in 0..n {
            let mut rng = Rng::new(seed as u64 + 50_000);
            let tap = Tap::new(1.0, &mut rng);
            if tap.gain(0.0).norm_sqr() < 0.1 {
                deep += 1;
            }
        }
        let p = deep as f64 / n as f64;
        assert!((p - 0.0952).abs() < 0.025, "p {p}");
    }

    #[test]
    fn zero_doppler_means_no_change_in_time() {
        let mut rng = Rng::new(5);
        let tap = Tap::new(0.0, &mut rng);
        let a = tap.gain(0.0);
        let b = tap.gain(100.0);
        assert!((a.re - b.re).abs() < 1e-9 && (a.im - b.im).abs() < 1e-9);
    }

    #[test]
    fn gain_changes_smoothly() {
        let mut rng = Rng::new(9);
        let tap = Tap::new(1.0, &mut rng);
        let a = tap.gain(1.0);
        let b = tap.gain(1.0 + 1e-4);
        assert!((a.norm_sqr().sqrt() - b.norm_sqr().sqrt()).abs() < 0.01);
    }

    #[test]
    fn second_path_arrives_after_the_delay() {
        let rate = 250_000.0;
        let mut ch = Watterson::new(Profile::GOOD, rate, 3);
        let d = ch.delay_samples();
        assert_eq!(d, 125); // 0.5 ms at 250 kS/s
        let mut out = Vec::new();
        for i in 0..(d + 5) {
            let x = if i == 0 { C::ONE } else { C::ZERO };
            out.push(ch.process(x));
        }
        assert!(out[0].norm_sqr() > 0.0);
        for o in &out[1..d] {
            assert!(o.norm_sqr() < 1e-12);
        }
        assert!(out[d].norm_sqr() > 0.0);
    }

    #[test]
    fn profile_names() {
        assert_eq!(Profile::parse("poor"), Some(Some(Profile::POOR)));
        assert_eq!(Profile::parse("off"), Some(None));
        assert_eq!(Profile::parse("zzz"), None);
    }
}
