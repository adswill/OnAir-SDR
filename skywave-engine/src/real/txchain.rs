// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Transmitter audio chain of a real rig, so that what players send sounds
//! like a real station. All processing is in place on `&mut [f32]`.
//!
//! - [`Compressor`]: `new(rate_hz, threshold_db, ratio, attack_ms,
//!   release_ms, makeup_db)`, `process(&mut [f32])`, `gain_reduction_db()`.
//! - [`Alc`]: `new(rate_hz, ceiling)`, `process`, `overdrive_db()` (how far
//!   the last block pushed past the ceiling, for splatter modelling).
//! - [`MicEq`]: `new(rate_hz)`, `process` (300 Hz high-pass, presence peak
//!   at 2.5 kHz, 2.7 kHz low-pass).
//! - [`HumAndNoise`]: `new(rate_hz, mains_hz, hum_dbfs, noise_dbfs, seed)`,
//!   `process` (adds mains hum with harmonics and room noise).
//! - [`TxChain`]: MicEq -> Compressor -> Alc; `process`, `overdrive_db`,
//!   `TxChain::preset(name, rate_hz)` for "clean", "dx contest",
//!   "overdriven".

use crate::rng::Rng;
use std::f64::consts::PI;

fn db_to_lin(db: f64) -> f64 {
    10f64.powf(db / 20.0)
}

fn time_coef(ms: f64, rate_hz: f64) -> f64 {
    let n = (ms * 1e-3 * rate_hz).max(1e-9);
    (-1.0 / n).exp()
}

/// Feed-forward speech compressor with peak envelope detector and smoothed
/// gain computer.
pub struct Compressor {
    threshold_db: f64,
    ratio: f64,
    makeup_db: f64,
    att: f64,
    rel: f64,
    env_rel: f64,
    env: f64,
    gr_db: f64,
}

impl Compressor {
    pub fn new(
        rate_hz: f64,
        threshold_db: f64,
        ratio: f64,
        attack_ms: f64,
        release_ms: f64,
        makeup_db: f64,
    ) -> Self {
        Compressor {
            threshold_db,
            ratio: ratio.max(1.0),
            makeup_db,
            att: time_coef(attack_ms, rate_hz),
            rel: time_coef(release_ms, rate_hz),
            env_rel: time_coef(release_ms, rate_hz),
            env: 0.0,
            gr_db: 0.0,
        }
    }

    pub fn process(&mut self, x: &mut [f32]) {
        let slope = 1.0 - 1.0 / self.ratio;
        let makeup = db_to_lin(self.makeup_db);
        for s in x.iter_mut() {
            let a = (*s as f64).abs();
            self.env = if a > self.env { a } else { self.env * self.env_rel };
            let lvl_db = 20.0 * (self.env + 1e-12).log10();
            let target = ((lvl_db - self.threshold_db).max(0.0)) * slope;
            let c = if target > self.gr_db { self.att } else { self.rel };
            self.gr_db = c * self.gr_db + (1.0 - c) * target;
            *s = (*s as f64 * db_to_lin(-self.gr_db) * makeup) as f32;
        }
    }

    /// Current gain reduction in dB (positive = reducing).
    pub fn gain_reduction_db(&self) -> f32 {
        self.gr_db as f32
    }
}

/// Automatic level control: fast attack, slow release, holds peaks under
/// the ceiling.
pub struct Alc {
    ceiling: f64,
    att: f64,
    rel: f64,
    env_rel: f64,
    env: f64,
    gain: f64,
    overdrive: f64,
}

impl Alc {
    pub fn new(rate_hz: f64, ceiling: f32) -> Self {
        Alc {
            ceiling: (ceiling as f64).max(1e-6),
            att: time_coef(1.0, rate_hz),
            rel: time_coef(300.0, rate_hz),
            env_rel: time_coef(300.0, rate_hz),
            env: 0.0,
            gain: 1.0,
            overdrive: 0.0,
        }
    }

    pub fn process(&mut self, x: &mut [f32]) {
        let mut peak = 0.0f64;
        for s in x.iter_mut() {
            let a = (*s as f64).abs();
            if a > peak {
                peak = a;
            }
            self.env = if a > self.env { a } else { self.env * self.env_rel };
            let target = if self.env > self.ceiling { self.ceiling / self.env } else { 1.0 };
            let c = if target < self.gain { self.att } else { self.rel };
            self.gain = c * self.gain + (1.0 - c) * target;
            *s = (*s as f64 * self.gain) as f32;
        }
        self.overdrive = if peak > self.ceiling {
            20.0 * (peak / self.ceiling).log10()
        } else {
            0.0
        };
    }

    /// How many dB the last processed block's input peak exceeded the
    /// ceiling (0 when below).
    pub fn overdrive_db(&self) -> f32 {
        self.overdrive as f32
    }
}

#[derive(Clone, Copy)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Biquad {
    fn from_coefs(b0: f64, b1: f64, b2: f64, a0: f64, a1: f64, a2: f64) -> Self {
        Biquad {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    fn params(rate: f64, f0: f64, q: f64) -> (f64, f64, f64) {
        let f = f0.min(rate * 0.45);
        let w = 2.0 * PI * f / rate;
        (w.cos(), w.sin(), w.sin() / (2.0 * q))
    }

    fn highpass(rate: f64, f0: f64, q: f64) -> Self {
        let (c, _s, al) = Self::params(rate, f0, q);
        Self::from_coefs(
            (1.0 + c) / 2.0,
            -(1.0 + c),
            (1.0 + c) / 2.0,
            1.0 + al,
            -2.0 * c,
            1.0 - al,
        )
    }

    fn lowpass(rate: f64, f0: f64, q: f64) -> Self {
        let (c, _s, al) = Self::params(rate, f0, q);
        Self::from_coefs(
            (1.0 - c) / 2.0,
            1.0 - c,
            (1.0 - c) / 2.0,
            1.0 + al,
            -2.0 * c,
            1.0 - al,
        )
    }

    fn peaking(rate: f64, f0: f64, q: f64, gain_db: f64) -> Self {
        let (c, _s, al) = Self::params(rate, f0, q);
        let a = 10f64.powf(gain_db / 40.0);
        Self::from_coefs(
            1.0 + al * a,
            -2.0 * c,
            1.0 - al * a,
            1.0 + al / a,
            -2.0 * c,
            1.0 - al / a,
        )
    }

    #[inline]
    fn tick(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Microphone equalisation: 300 Hz high-pass, +3 dB presence peak at
/// 2.5 kHz, 2.7 kHz low-pass.
pub struct MicEq {
    stages: [Biquad; 3],
}

impl MicEq {
    pub fn new(rate_hz: f64) -> Self {
        MicEq {
            stages: [
                Biquad::highpass(rate_hz, 300.0, std::f64::consts::FRAC_1_SQRT_2),
                Biquad::peaking(rate_hz, 2500.0, 1.0, 3.0),
                Biquad::lowpass(rate_hz, 2700.0, std::f64::consts::FRAC_1_SQRT_2),
            ],
        }
    }

    pub fn process(&mut self, x: &mut [f32]) {
        for s in x.iter_mut() {
            let mut v = *s as f64;
            for st in self.stages.iter_mut() {
                v = st.tick(v);
            }
            *s = v as f32;
        }
    }
}

const HUM_HARMONICS: [(f64, f64); 4] = [(1.0, 1.0), (2.0, 0.5), (3.0, 0.3), (5.0, 0.15)];

/// Adds mains hum (with harmonics) and room noise.
pub struct HumAndNoise {
    rate: f64,
    mains: f64,
    hum_scale: f64,
    noise_rms: f64,
    phase: f64,
    rng: Rng,
}

impl HumAndNoise {
    /// `hum_dbfs` / `noise_dbfs` are RMS levels; at or below -150 dBFS a
    /// component is off.
    pub fn new(rate_hz: f64, mains_hz: f64, hum_dbfs: f64, noise_dbfs: f64, seed: u64) -> Self {
        let wsq: f64 = HUM_HARMONICS.iter().map(|&(_, w)| w * w).sum();
        let hum_scale = if hum_dbfs <= -150.0 {
            0.0
        } else {
            db_to_lin(hum_dbfs) / (wsq / 2.0).sqrt()
        };
        let noise_rms = if noise_dbfs <= -150.0 { 0.0 } else { db_to_lin(noise_dbfs) };
        HumAndNoise {
            rate: rate_hz,
            mains: mains_hz,
            hum_scale,
            noise_rms,
            phase: 0.0,
            rng: Rng::new(seed),
        }
    }

    pub fn process(&mut self, x: &mut [f32]) {
        let dphi = 2.0 * PI * self.mains / self.rate;
        for s in x.iter_mut() {
            let mut v = 0.0;
            if self.hum_scale > 0.0 {
                for &(h, w) in HUM_HARMONICS.iter() {
                    v += w * (self.phase * h).sin();
                }
                v *= self.hum_scale;
            }
            if self.noise_rms > 0.0 {
                v += self.noise_rms * self.rng.gaussian();
            }
            self.phase += dphi;
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            *s += v as f32;
        }
    }
}

/// MicEq -> Compressor -> Alc.
pub struct TxChain {
    eq: MicEq,
    comp: Compressor,
    alc: Alc,
}

impl TxChain {
    pub fn process(&mut self, audio: &mut [f32]) {
        self.eq.process(audio);
        self.comp.process(audio);
        self.alc.process(audio);
    }

    pub fn overdrive_db(&self) -> f32 {
        self.alc.overdrive_db()
    }

    /// Presets: "clean", "dx contest" (heavy compression), "overdriven".
    pub fn preset(name: &str, rate_hz: f64) -> Option<TxChain> {
        let (comp, ceiling) = match name.trim().to_lowercase().as_str() {
            "clean" => (Compressor::new(rate_hz, -18.0, 2.0, 5.0, 200.0, 3.0), 0.9),
            "dx contest" => (Compressor::new(rate_hz, -30.0, 8.0, 2.0, 100.0, 12.0), 0.9),
            "overdriven" => (Compressor::new(rate_hz, -20.0, 4.0, 2.0, 100.0, 26.0), 0.5),
            _ => return None,
        };
        Some(TxChain {
            eq: MicEq::new(rate_hz),
            comp,
            alc: Alc::new(rate_hz, ceiling),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 8000.0;

    fn sine(f: f64, amp: f64, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (amp * (2.0 * PI * f * i as f64 / RATE).sin()) as f32)
            .collect()
    }

    fn peak(x: &[f32]) -> f64 {
        x.iter().fold(0.0f64, |m, &v| m.max((v as f64).abs()))
    }

    fn rms(x: &[f32]) -> f64 {
        (x.iter().map(|&v| (v as f64) * (v as f64)).sum::<f64>() / x.len() as f64).sqrt()
    }

    #[test]
    fn compressor_ratio_4() {
        let mut c = Compressor::new(RATE, -20.0, 4.0, 5.0, 100.0, 0.0);
        let mut x = sine(1000.0, 0.5, 16000);
        c.process(&mut x);
        let out_db = 20.0 * peak(&x[12000..]).log10();
        let in_db = 20.0 * 0.5f64.log10();
        let expected = (1.0 - 0.25) * (in_db + 20.0);
        let got = in_db - out_db;
        assert!((got - expected).abs() < 1.5, "got {got} expected {expected}");
        assert!(c.gain_reduction_db() > 8.0);
    }

    #[test]
    fn alc_holds_ceiling() {
        let mut a = Alc::new(RATE, 0.5);
        let mut x = sine(700.0, 0.5 * 3.9811, 16000);
        a.process(&mut x);
        let skip = (0.02 * RATE) as usize;
        assert!(peak(&x[skip..]) <= 0.5 * 1.05, "peak {}", peak(&x[skip..]));
    }

    #[test]
    fn overdrive_reporting() {
        let mut a = Alc::new(RATE, 0.5);
        let mut x = sine(700.0, 0.5 * 3.9811, 4000);
        a.process(&mut x);
        assert!((a.overdrive_db() - 12.0).abs() < 0.5, "{}", a.overdrive_db());
        let mut b = Alc::new(RATE, 0.5);
        let mut q = sine(700.0, 0.05, 4000);
        b.process(&mut q);
        assert_eq!(b.overdrive_db(), 0.0);
    }

    #[test]
    fn mic_eq_response() {
        let mut eq = MicEq::new(RATE);
        let mut lo = sine(50.0, 0.5, 16000);
        eq.process(&mut lo);
        let att = 20.0 * (0.5 / 2f64.sqrt() / rms(&lo[8000..])).log10();
        assert!(att > 20.0, "50 Hz attenuation {att}");
        let mut eq = MicEq::new(RATE);
        let mut mid = sine(1000.0, 0.5, 16000);
        eq.process(&mut mid);
        let g = 20.0 * (rms(&mid[8000..]) / (0.5 / 2f64.sqrt())).log10();
        assert!(g.abs() < 3.0, "1 kHz gain {g}");
    }

    #[test]
    fn hum_level() {
        let mut h = HumAndNoise::new(RATE, 50.0, -30.0, -200.0, 1);
        let mut x = vec![0.0f32; RATE as usize];
        h.process(&mut x);
        let db = 20.0 * rms(&x).log10();
        assert!((db + 30.0).abs() < 1.5, "hum {db}");
        let mut h = HumAndNoise::new(RATE, 60.0, -200.0, -40.0, 2);
        let mut y = vec![0.0f32; RATE as usize];
        h.process(&mut y);
        let db = 20.0 * rms(&y).log10();
        assert!((db + 40.0).abs() < 1.5, "noise {db}");
    }

    #[test]
    fn presets_exist() {
        for n in ["clean", "dx contest", "overdriven"] {
            assert!(TxChain::preset(n, RATE).is_some(), "{n}");
        }
        assert!(TxChain::preset("nope", RATE).is_none());
    }

    #[test]
    fn chain_overdrive() {
        let mut c = TxChain::preset("overdriven", RATE).unwrap();
        let mut x = sine(1000.0, 0.8, 8000);
        c.process(&mut x);
        assert!(c.overdrive_db() > 0.0);
    }
}
