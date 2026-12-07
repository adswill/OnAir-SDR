// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Synthetic local noise (QRN) that a real HF listener hears from nearby
//! electrical equipment. Everything is rendered at complex baseband around a
//! receiver centre frequency and ADDED into the caller's buffer.
//!
//! - `Source`: five kinds of local noise:
//!   - `PowerLineBuzz { mains_hz }`: arcing on power lines, a train of broadband
//!     noise bursts repeating at twice the mains frequency (100/120 Hz).
//!   - `SwitchModeBirdies { base_hz, spacing_hz }`: a comb of carriers at
//!     `base + k * spacing` (spacing typically 10..100 kHz), drifting slowly.
//!     Only carriers whose frequency lies inside the receive window appear.
//!   - `IgnitionPops { rate_hz }`: short pulses at a steady rate (ignition,
//!     electric fence).
//!   - `MotorSparking { bursts_per_s }`: random (Poisson) noise bursts of a few
//!     milliseconds from brush motors and switches.
//!   - `LedHash { low_hz, high_hz }`: wideband hash from LED drivers / PLC
//!     modems that raises the noise floor inside an absolute frequency band.
//! - `LocalNoise::new(rate_hz, centre_hz, seed)`, `add(src, level)`, `clear()`,
//!   `render(&mut [C])` (adds into the buffer; deterministic per seed),
//!   `events_emitted()` (pulse/burst counter).
//! - `typical_environment(name)`: presets "apartment", "rural", "quiet", "city".
//! - `is_in_band(freq_hz, centre_hz, rate_hz)`: whether a frequency falls in the
//!   complex-baseband window.

use crate::cplx::C;
use crate::rng::Rng;

use std::f64::consts::PI;

/// A kind of local noise source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Source {
    PowerLineBuzz { mains_hz: f64 },
    SwitchModeBirdies { base_hz: f64, spacing_hz: f64 },
    IgnitionPops { rate_hz: f64 },
    MotorSparking { bursts_per_s: f64 },
    LedHash { low_hz: f64, high_hz: f64 },
}

/// True when `freq_hz` falls inside the window of width `rate_hz` around `centre_hz`.
pub fn is_in_band(freq_hz: f64, centre_hz: f64, rate_hz: f64) -> bool {
    (freq_hz - centre_hz).abs() < rate_hz / 2.0
}

/// Maximum birdie carriers synthesised at once.
const MAX_CARRIERS: i64 = 64;
/// Slow drift of birdie carriers: peak deviation (Hz) and period (s).
const DRIFT_HZ: f64 = 5.0;
const DRIFT_PERIOD_S: f64 = 30.0;

struct State {
    rng: Rng,
    /// Samples until the next event.
    next: f64,
    /// Samples remaining in the current burst.
    remaining: u32,
    /// Length of the current burst in samples.
    burst_len: u32,
    /// Per-burst amplitude factor.
    burst_amp: f64,
    /// Low-pass state for LedHash.
    lp: C,
    /// NCO phase for LedHash.
    phase: f64,
    events: u64,
}

impl State {
    fn new(seed: u64) -> State {
        State {
            rng: Rng::new(seed),
            next: 0.0,
            remaining: 0,
            burst_len: 1,
            burst_amp: 1.0,
            lp: C::new(0.0, 0.0),
            phase: 0.0,
            events: 0,
        }
    }
}

/// A set of local noise sources rendered into baseband.
pub struct LocalNoise {
    rate_hz: f64,
    centre_hz: f64,
    seed: u64,
    t: u64,
    sources: Vec<(Source, f64, State)>,
    added: u64,
}

fn cgauss(rng: &mut Rng) -> C {
    let (a, b) = rng.gaussian_pair();
    C::new(a * std::f64::consts::FRAC_1_SQRT_2, b * std::f64::consts::FRAC_1_SQRT_2)
}

impl LocalNoise {
    pub fn new(rate_hz: f64, centre_hz: f64, seed: u64) -> LocalNoise {
        LocalNoise { rate_hz, centre_hz, seed, t: 0, sources: Vec::new(), added: 0 }
    }

    pub fn add(&mut self, src: Source, level_amplitude: f64) {
        let id = self.added;
        self.added += 1;
        let s = self.seed ^ id.wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut st = State::new(s);
        // Randomise the starting phase of event trains a little but deterministically.
        st.next = match src {
            Source::PowerLineBuzz { mains_hz } => self.rate_hz / (2.0 * mains_hz.max(1e-6)) * 0.5,
            Source::IgnitionPops { rate_hz } => self.rate_hz / rate_hz.max(1e-9) * 0.5,
            Source::MotorSparking { bursts_per_s } => {
                -((1.0 - st.rng.uniform()).max(1e-12)).ln() * self.rate_hz / bursts_per_s.max(1e-9)
            }
            _ => 0.0,
        };
        self.sources.push((src, level_amplitude, st));
    }

    pub fn clear(&mut self) {
        self.sources.clear();
    }

    /// Total number of pulses/bursts started so far by buzz, ignition and motor sources.
    pub fn events_emitted(&self) -> u64 {
        self.sources.iter().map(|(_, _, s)| s.events).sum()
    }

    /// Add the noise into `out` (does not overwrite existing content).
    pub fn render(&mut self, out: &mut [C]) {
        let rate = self.rate_hz;
        let centre = self.centre_hz;
        let t0 = self.t;
        for (src, level, st) in self.sources.iter_mut() {
            let level = *level;
            match *src {
                Source::PowerLineBuzz { mains_hz } => {
                    let period = rate / (2.0 * mains_hz.max(1e-6));
                    let blen = ((0.3 * period).round() as u32).max(1);
                    for o in out.iter_mut() {
                        if st.next <= 0.0 {
                            st.burst_len = blen;
                            st.remaining = blen;
                            st.burst_amp = 0.7 + 0.6 * st.rng.uniform();
                            st.next += period;
                            st.events += 1;
                        }
                        st.next -= 1.0;
                        if st.remaining > 0 {
                            let env = st.remaining as f64 / st.burst_len as f64;
                            st.remaining -= 1;
                            *o += cgauss(&mut st.rng) * (level * st.burst_amp * env);
                        }
                    }
                }
                Source::IgnitionPops { rate_hz } => {
                    let period = rate / rate_hz.max(1e-9);
                    let plen = ((rate * 50e-6) as u32).max(2);
                    for o in out.iter_mut() {
                        if st.next <= 0.0 {
                            st.burst_len = plen;
                            st.remaining = plen;
                            st.next += period;
                            st.events += 1;
                        }
                        st.next -= 1.0;
                        if st.remaining > 0 {
                            let k = (st.burst_len - st.remaining) as f64;
                            st.remaining -= 1;
                            let env = (-k * 2.0 / st.burst_len as f64).exp();
                            *o += cgauss(&mut st.rng) * (level * 2.0 * env);
                        }
                    }
                }
                Source::MotorSparking { bursts_per_s } => {
                    let mean_gap = rate / bursts_per_s.max(1e-9);
                    for o in out.iter_mut() {
                        if st.next <= 0.0 {
                            let dur = (0.001 + 0.004 * st.rng.uniform()) * rate;
                            st.burst_len = (dur as u32).max(1);
                            st.remaining = st.burst_len;
                            st.burst_amp = 0.5 + st.rng.uniform();
                            st.next += -((1.0 - st.rng.uniform()).max(1e-12)).ln() * mean_gap;
                            st.events += 1;
                        }
                        st.next -= 1.0;
                        if st.remaining > 0 {
                            st.remaining -= 1;
                            *o += cgauss(&mut st.rng) * (level * st.burst_amp);
                        }
                    }
                }
                Source::SwitchModeBirdies { base_hz, spacing_hz } => {
                    if spacing_hz <= 0.0 {
                        continue;
                    }
                    let lo = centre - rate / 2.0;
                    let hi = centre + rate / 2.0;
                    let kmin = (((lo - base_hz) / spacing_hz).ceil() as i64).max(0);
                    let kmax = ((hi - base_hz) / spacing_hz).floor() as i64;
                    if kmax < kmin {
                        continue;
                    }
                    let kmax = kmax.min(kmin + MAX_CARRIERS - 1);
                    let w = 2.0 * PI / DRIFT_PERIOD_S;
                    for k in kmin..=kmax {
                        let f = base_hz + k as f64 * spacing_hz;
                        if !is_in_band(f, centre, rate) {
                            continue;
                        }
                        let off = f - centre;
                        // Slight per-carrier phase offset and drift sign.
                        let ph0 = (k as f64) * 0.7;
                        let sgn = if k % 2 == 0 { 1.0 } else { -1.0 };
                        for (i, o) in out.iter_mut().enumerate() {
                            let ts = (t0 + i as u64) as f64 / rate;
                            let drift = sgn * 2.0 * PI * DRIFT_HZ / w * (1.0 - (w * ts).cos());
                            let phase = 2.0 * PI * off * ts + drift + ph0;
                            *o += C::cis(phase) * level;
                        }
                    }
                }
                Source::LedHash { low_hz, high_hz } => {
                    let a = low_hz.max(centre - rate / 2.0);
                    let b = high_hz.min(centre + rate / 2.0);
                    if b <= a {
                        continue;
                    }
                    let bw = b - a;
                    let mid_off = (a + b) / 2.0 - centre;
                    let dphi = 2.0 * PI * mid_off / rate;
                    let wide = bw >= rate * 0.99;
                    let alpha = (2.0 * PI * (bw / 2.0) / rate).min(1.0);
                    // One-pole low-pass on unit-variance complex noise: gain correction.
                    let gain = if wide { 1.0 } else { ((2.0 - alpha) / alpha).sqrt() };
                    // Scale with occupied fraction so a narrow band carries proportional power
                    // is not needed: level is the in-band amplitude.
                    for o in out.iter_mut() {
                        let n = cgauss(&mut st.rng);
                        let v = if wide {
                            n
                        } else {
                            st.lp = st.lp + (n + st.lp * -1.0) * alpha;
                            st.lp * gain
                        };
                        st.phase += dphi;
                        if st.phase > PI {
                            st.phase -= 2.0 * PI;
                        } else if st.phase < -PI {
                            st.phase += 2.0 * PI;
                        }
                        *o += v * C::cis(st.phase) * level;
                    }
                }
            }
        }
        self.t = t0 + out.len() as u64;
    }
}

/// Preset noise environments as (source, amplitude) pairs. Unknown names give none.
pub fn typical_environment(name: &str) -> Vec<(Source, f64)> {
    match name {
        "apartment" => vec![
            (Source::SwitchModeBirdies { base_hz: 100_000.0, spacing_hz: 45_000.0 }, 0.05),
            (Source::LedHash { low_hz: 1_800_000.0, high_hz: 10_000_000.0 }, 0.03),
            (Source::PowerLineBuzz { mains_hz: 50.0 }, 0.04),
        ],
        "rural" => vec![(Source::IgnitionPops { rate_hz: 1.0 }, 0.05)],
        "quiet" => Vec::new(),
        "city" => vec![
            (Source::PowerLineBuzz { mains_hz: 50.0 }, 0.02),
            (Source::SwitchModeBirdies { base_hz: 100_000.0, spacing_hz: 30_000.0 }, 0.02),
            (Source::IgnitionPops { rate_hz: 25.0 }, 0.02),
            (Source::MotorSparking { bursts_per_s: 3.0 }, 0.03),
            (Source::LedHash { low_hz: 1_800_000.0, high_hz: 30_000_000.0 }, 0.02),
        ],
        _ => Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn zeros(n: usize) -> Vec<C> {
        vec![C::new(0.0, 0.0); n]
    }

    /// Normalised single-bin DFT energy at `off_hz`.
    fn goertzel(x: &[C], off_hz: f64, rate: f64) -> f64 {
        let mut acc = C::new(0.0, 0.0);
        for (n, v) in x.iter().enumerate() {
            acc += *v * C::cis(-2.0 * PI * off_hz * n as f64 / rate);
        }
        acc.norm_sqr() / (x.len() as f64 * x.len() as f64)
    }

    #[test]
    fn buzz_period_by_autocorrelation() {
        let rate = 10_000.0;
        let mut ln = LocalNoise::new(rate, 7.0e6, 11);
        ln.add(Source::PowerLineBuzz { mains_hz: 50.0 }, 1.0);
        let mut x = zeros(20_000);
        ln.render(&mut x);
        let p: Vec<f64> = x.iter().map(|v| v.norm_sqr()).collect();
        let mean = p.iter().sum::<f64>() / p.len() as f64;
        let e: Vec<f64> = p.iter().map(|v| v - mean).collect();
        let r = |lag: usize| -> f64 { (0..e.len() - lag).map(|i| e[i] * e[i + lag]).sum() };
        let mut best = 60;
        let mut bv = f64::MIN;
        for lag in 60..=150 {
            let v = r(lag);
            if v > bv {
                bv = v;
                best = lag;
            }
        }
        assert_eq!(best, 100, "expected 1/100 s = 100 samples at 10 kHz");
    }

    #[test]
    fn birdies_only_in_window() {
        let rate = 48_000.0;
        let centre = 10.0e6;
        let mut ln = LocalNoise::new(rate, centre, 5);
        ln.add(Source::SwitchModeBirdies { base_hz: centre - 30_000.0, spacing_hz: 10_000.0 }, 1.0);
        let mut x = zeros(4800);
        ln.render(&mut x);
        assert!(goertzel(&x, 10_000.0, rate) > 0.5);
        assert!(goertzel(&x, -20_000.0, rate) > 0.5);
        assert!(goertzel(&x, 0.0, rate) > 0.5);
        assert!(goertzel(&x, 5_000.0, rate) < 1e-3);
        // -30 kHz is outside the window; it would alias to +18 kHz.
        assert!(goertzel(&x, 18_000.0, rate) < 1e-3);

        // Entirely outside the window: nothing is added.
        let mut ln2 = LocalNoise::new(rate, 10.05e6, 5);
        ln2.add(Source::SwitchModeBirdies { base_hz: 10.0e6, spacing_hz: 100_000.0 }, 1.0);
        let mut y = zeros(4800);
        ln2.render(&mut y);
        assert!(y.iter().all(|v| v.re == 0.0 && v.im == 0.0));
    }

    #[test]
    fn ignition_pulse_count() {
        let rate = 20_000.0;
        let mut ln = LocalNoise::new(rate, 5.0e6, 3);
        ln.add(Source::IgnitionPops { rate_hz: 50.0 }, 0.5);
        for _ in 0..200 {
            let mut x = zeros(1000);
            ln.render(&mut x);
        }
        let n = ln.events_emitted() as f64;
        assert!((n - 500.0).abs() <= 25.0, "got {} pulses", n);
    }

    #[test]
    fn no_sources_adds_nothing() {
        let mut ln = LocalNoise::new(8000.0, 5.0e6, 1);
        let mut x = vec![C::new(0.25, -0.5); 100];
        ln.render(&mut x);
        assert!(x.iter().all(|v| v.re == 0.25 && v.im == -0.5));
        ln.add(Source::IgnitionPops { rate_hz: 10.0 }, 1.0);
        ln.clear();
        ln.render(&mut x);
        assert!(x.iter().all(|v| v.re == 0.25 && v.im == -0.5));
    }

    #[test]
    fn deterministic_per_seed() {
        let make = |seed| {
            let mut ln = LocalNoise::new(16_000.0, 4.0e6, seed);
            for (s, l) in typical_environment("city") {
                ln.add(s, l);
            }
            let mut x = zeros(3000);
            ln.render(&mut x);
            x
        };
        let (a, b, c) = (make(9), make(9), make(10));
        assert!(a.iter().zip(&b).all(|(p, q)| p.re == q.re && p.im == q.im));
        assert!(a.iter().zip(&c).any(|(p, q)| p.re != q.re || p.im != q.im));
    }

    #[test]
    fn presets_exist() {
        assert_eq!(typical_environment("apartment").len(), 3);
        assert!(!typical_environment("rural").is_empty());
        assert!(typical_environment("quiet").is_empty());
        assert_eq!(typical_environment("city").len(), 5);
        assert!(is_in_band(10.01e6, 10.0e6, 48_000.0));
        assert!(!is_in_band(10.03e6, 10.0e6, 48_000.0));
    }

    #[test]
    fn led_hash_raises_floor_in_band_only() {
        let rate = 48_000.0;
        let mut ln = LocalNoise::new(rate, 5.0e6, 2);
        ln.add(Source::LedHash { low_hz: 4.0e6, high_hz: 6.0e6 }, 0.1);
        let mut x = zeros(2000);
        ln.render(&mut x);
        assert!(x.iter().map(|v| v.norm_sqr()).sum::<f64>() > 1.0);
        let mut ln2 = LocalNoise::new(rate, 20.0e6, 2);
        ln2.add(Source::LedHash { low_hz: 4.0e6, high_hz: 6.0e6 }, 0.1);
        let mut y = zeros(2000);
        ln2.render(&mut y);
        assert!(y.iter().all(|v| v.re == 0.0 && v.im == 0.0));
    }
}
