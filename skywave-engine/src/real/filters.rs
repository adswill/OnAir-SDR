// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Receiver filtering, as in a real HF set. Textbook DSP only.
//!
//! - `design_lowpass_fir(cutoff_hz, rate_hz, taps)`: Kaiser-windowed sinc, odd
//!   length (even `taps` is bumped by one), unity DC gain.
//! - `design_bandpass_fir(lo_hz, hi_hz, rate_hz, taps)`: Kaiser-windowed ideal
//!   bandpass, odd length, unity gain at the band centre.
//! - `Fir::new(taps)` / `Fir::process(&mut self, x: &[f32], out: &mut Vec<f32>)`:
//!   streaming real FIR. `process` clears `out` and fills it with `x.len()`
//!   samples. State carries across calls, so chunking does not change results.
//! - `CFir::new(taps)` / `CFir::process(&mut self, x: &[C], out: &mut Vec<C>)`:
//!   the same for complex samples with real taps.
//! - `IfFilter::{Wide, Medium, Narrow, Cw, Custom(f64)}` with `width_hz()`
//!   (6000, 2400, 500, 250 Hz).
//! - `Passband { shift_hz, width_hz }`: passband tuning; `edges()` and
//!   `design_real(rate_hz, taps)`.
//! - `Notch::new(centre_hz, q, rate_hz)` biquad notch, `process(&mut self, x, out)`.
//! - `NoiseBlanker::new(threshold)`, `process(&mut self, x, out)`: clips
//!   impulses above `threshold` times the running mean absolute level, with a
//!   hold of 3 samples.
//! - `NoiseReduction::new(taps, mu)`, `process(&mut self, x, out)`: normalised
//!   LMS adaptive line enhancer.
//! - `group_delay_samples(taps)`: delay of the linear-phase FIR designs.

use crate::cplx::C;
use std::f64::consts::PI;

const BLANK_HOLD: u32 = 3;
const KAISER_BETA: f64 = 8.0;

/// Zeroth-order modified Bessel function of the first kind (power series).
fn bessel_i0(x: f64) -> f64 {
    let q = x * x / 4.0;
    let mut term = 1.0;
    let mut sum = 1.0;
    let mut k = 1.0;
    while term > 1e-14 * sum {
        term *= q / (k * k);
        sum += term;
        k += 1.0;
        if k > 500.0 {
            break;
        }
    }
    sum
}

fn odd_taps(taps: usize) -> usize {
    let t = taps.max(3);
    if t % 2 == 0 {
        t + 1
    } else {
        t
    }
}

fn kaiser(n: usize, len: usize) -> f64 {
    let m = (len - 1) as f64 / 2.0;
    let r = (n as f64 - m) / m;
    let arg = (1.0 - r * r).max(0.0).sqrt();
    bessel_i0(KAISER_BETA * arg) / bessel_i0(KAISER_BETA)
}

/// Ideal lowpass impulse response sample, `fc_norm` in cycles per sample.
fn ideal_lowpass(fc_norm: f64, offset: f64) -> f64 {
    if offset == 0.0 {
        2.0 * fc_norm
    } else {
        let x = 2.0 * PI * fc_norm * offset;
        x.sin() / (PI * offset)
    }
}

/// Group delay in samples of the linear-phase designs in this module.
pub fn group_delay_samples(taps: usize) -> f64 {
    (odd_taps(taps) - 1) as f64 / 2.0
}

/// Kaiser-windowed sinc lowpass with unity DC gain and odd length.
pub fn design_lowpass_fir(cutoff_hz: f64, rate_hz: f64, taps: usize) -> Vec<f64> {
    let len = odd_taps(taps);
    let m = (len - 1) as f64 / 2.0;
    let fc = cutoff_hz / rate_hz;
    let mut h: Vec<f64> = (0..len)
        .map(|n| ideal_lowpass(fc, n as f64 - m) * kaiser(n, len))
        .collect();
    let sum: f64 = h.iter().sum();
    if sum.abs() > 1e-300 {
        for v in h.iter_mut() {
            *v /= sum;
        }
    }
    h
}

/// Kaiser-windowed bandpass with unity gain at the band centre and odd length.
pub fn design_bandpass_fir(lo_hz: f64, hi_hz: f64, rate_hz: f64, taps: usize) -> Vec<f64> {
    let len = odd_taps(taps);
    let m = (len - 1) as f64 / 2.0;
    let (flo, fhi) = (lo_hz / rate_hz, hi_hz / rate_hz);
    let mut h: Vec<f64> = (0..len)
        .map(|n| {
            let o = n as f64 - m;
            (ideal_lowpass(fhi, o) - ideal_lowpass(flo, o)) * kaiser(n, len)
        })
        .collect();
    let w0 = 2.0 * PI * 0.5 * (flo + fhi);
    let (mut re, mut im) = (0.0, 0.0);
    for (n, v) in h.iter().enumerate() {
        re += v * (w0 * n as f64).cos();
        im -= v * (w0 * n as f64).sin();
    }
    let g = (re * re + im * im).sqrt();
    if g > 1e-300 {
        for v in h.iter_mut() {
            *v /= g;
        }
    }
    h
}

/// Streaming real FIR filter.
#[derive(Clone, Debug)]
pub struct Fir {
    h: Vec<f64>,
    hist: Vec<f32>,
}

impl Fir {
    pub fn new(taps: Vec<f64>) -> Fir {
        let taps = if taps.is_empty() { vec![1.0] } else { taps };
        let hist = vec![0.0; taps.len() - 1];
        Fir { h: taps, hist }
    }

    pub fn taps(&self) -> &[f64] {
        &self.h
    }

    pub fn reset(&mut self) {
        for v in self.hist.iter_mut() {
            *v = 0.0;
        }
    }

    pub fn process(&mut self, x: &[f32], out: &mut Vec<f32>) {
        out.clear();
        let n = self.h.len();
        let mut buf: Vec<f32> = Vec::with_capacity(self.hist.len() + x.len());
        buf.extend_from_slice(&self.hist);
        buf.extend_from_slice(x);
        for i in 0..x.len() {
            let mut acc = 0.0f64;
            for k in 0..n {
                acc += self.h[k] * buf[i + n - 1 - k] as f64;
            }
            out.push(acc as f32);
        }
        let keep = n - 1;
        self.hist = buf[buf.len() - keep..].to_vec();
    }
}

/// Streaming FIR with real taps on complex samples.
#[derive(Clone, Debug)]
pub struct CFir {
    h: Vec<f64>,
    hist: Vec<C>,
}

impl CFir {
    pub fn new(taps: Vec<f64>) -> CFir {
        let taps = if taps.is_empty() { vec![1.0] } else { taps };
        let hist = vec![C::ZERO; taps.len() - 1];
        CFir { h: taps, hist }
    }

    pub fn reset(&mut self) {
        for v in self.hist.iter_mut() {
            *v = C::ZERO;
        }
    }

    pub fn process(&mut self, x: &[C], out: &mut Vec<C>) {
        out.clear();
        let n = self.h.len();
        let mut buf: Vec<C> = Vec::with_capacity(self.hist.len() + x.len());
        buf.extend_from_slice(&self.hist);
        buf.extend_from_slice(x);
        for i in 0..x.len() {
            let mut acc = C::ZERO;
            for k in 0..n {
                acc += buf[i + n - 1 - k] * self.h[k];
            }
            out.push(acc);
        }
        let keep = n - 1;
        self.hist = buf[buf.len() - keep..].to_vec();
    }
}

/// Selectable IF bandwidth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IfFilter {
    Wide,
    Medium,
    Narrow,
    Cw,
    Custom(f64),
}

impl IfFilter {
    pub fn width_hz(&self) -> f64 {
        match *self {
            IfFilter::Wide => 6000.0,
            IfFilter::Medium => 2400.0,
            IfFilter::Narrow => 500.0,
            IfFilter::Cw => 250.0,
            IfFilter::Custom(w) => w,
        }
    }
}

/// Passband tuning: centre offset and width of the IF passband.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Passband {
    pub shift_hz: f64,
    pub width_hz: f64,
}

impl Passband {
    /// Lower and upper edge in Hz: shift +/- width/2.
    pub fn edges(&self) -> (f64, f64) {
        (
            self.shift_hz - self.width_hz / 2.0,
            self.shift_hz + self.width_hz / 2.0,
        )
    }

    /// Real bandpass taps for this passband, edges clamped to (0, Nyquist).
    pub fn design_real(&self, rate_hz: f64, taps: usize) -> Vec<f64> {
        let (lo, hi) = self.edges();
        let nyq = rate_hz / 2.0;
        let lo = lo.max(1.0);
        let hi = hi.min(nyq - 1.0).max(lo + 1.0);
        design_bandpass_fir(lo, hi, rate_hz, taps)
    }
}

/// Biquad notch filter (RBJ cookbook form).
#[derive(Clone, Debug)]
pub struct Notch {
    b0: f64,
    b1: f64,
    a1: f64,
    a2: f64,
    x1: f64,
    x2: f64,
    y1: f64,
    y2: f64,
}

impl Notch {
    pub fn new(centre_hz: f64, q: f64, rate_hz: f64) -> Notch {
        let w0 = 2.0 * PI * centre_hz / rate_hz;
        let alpha = w0.sin() / (2.0 * q);
        let a0 = 1.0 + alpha;
        Notch {
            b0: 1.0 / a0,
            b1: -2.0 * w0.cos() / a0,
            a1: -2.0 * w0.cos() / a0,
            a2: (1.0 - alpha) / a0,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    pub fn process(&mut self, x: &[f32], out: &mut Vec<f32>) {
        out.clear();
        for &s in x {
            let xn = s as f64;
            let y = self.b0 * xn + self.b1 * self.x1 + self.b0 * self.x2
                - self.a1 * self.y1
                - self.a2 * self.y2;
            self.x2 = self.x1;
            self.x1 = xn;
            self.y2 = self.y1;
            self.y1 = y;
            out.push(y as f32);
        }
    }
}

/// Impulse noise blanker.
#[derive(Clone, Debug)]
pub struct NoiseBlanker {
    threshold: f32,
    mean_abs: f32,
    count: u32,
    hold: u32,
    last_good: f32,
}

impl NoiseBlanker {
    pub fn new(threshold: f32) -> NoiseBlanker {
        NoiseBlanker {
            threshold,
            mean_abs: 0.0,
            count: 0,
            hold: 0,
            last_good: 0.0,
        }
    }

    pub fn process(&mut self, x: &[f32], out: &mut Vec<f32>) {
        out.clear();
        for &s in x {
            let a = s.abs();
            let impulse = self.mean_abs > 1e-12 && a > self.threshold * self.mean_abs;
            if impulse {
                self.hold = BLANK_HOLD;
                out.push(self.last_good);
            } else if self.hold > 0 {
                self.hold -= 1;
                out.push(self.last_good);
            } else {
                self.count = self.count.saturating_add(1);
                let alpha = 1.0 / self.count.min(1000) as f32;
                self.mean_abs += (a - self.mean_abs) * alpha;
                self.last_good = s;
                out.push(s);
            }
        }
    }
}

/// Adaptive line enhancer (normalised LMS predictor). Tonal components are
/// predictable from the past, broadband noise is not, so the prediction keeps
/// the tone and drops part of the noise.
#[derive(Clone, Debug)]
pub struct NoiseReduction {
    w: Vec<f32>,
    hist: Vec<f32>,
    mu: f32,
    delay: usize,
}

impl NoiseReduction {
    pub fn new(taps: usize, mu: f32) -> NoiseReduction {
        let taps = taps.max(1);
        let delay = 1;
        NoiseReduction {
            w: vec![0.0; taps],
            hist: vec![0.0; taps + delay],
            mu,
            delay,
        }
    }

    pub fn process(&mut self, x: &[f32], out: &mut Vec<f32>) {
        out.clear();
        let taps = self.w.len();
        let off = self.delay - 1;
        for &s in x {
            let mut y = 0.0f32;
            let mut energy = 1e-6f32;
            for k in 0..taps {
                let u = self.hist[off + k];
                y += self.w[k] * u;
                energy += u * u;
            }
            let e = s - y;
            let g = self.mu * e / energy;
            for k in 0..taps {
                self.w[k] += g * self.hist[off + k];
            }
            let n = self.hist.len();
            self.hist.copy_within(0..n - 1, 1);
            self.hist[0] = s;
            out.push(y);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gain_at(h: &[f64], f_hz: f64, rate: f64) -> f64 {
        let w = 2.0 * PI * f_hz / rate;
        let (mut re, mut im) = (0.0, 0.0);
        for (n, v) in h.iter().enumerate() {
            re += v * (w * n as f64).cos();
            im -= v * (w * n as f64).sin();
        }
        (re * re + im * im).sqrt()
    }

    fn db(g: f64) -> f64 {
        20.0 * g.max(1e-300).log10()
    }

    fn power(x: &[f32]) -> f64 {
        x.iter().map(|&v| (v as f64) * (v as f64)).sum::<f64>() / x.len() as f64
    }

    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
        }
    }

    fn sine(n: usize, f: f64, rate: f64) -> Vec<f32> {
        (0..n)
            .map(|i| (2.0 * PI * f * i as f64 / rate).sin() as f32)
            .collect()
    }

    #[test]
    fn lowpass_dc_and_stopband() {
        let h = design_lowpass_fir(500.0, 8000.0, 127);
        assert_eq!(h.len() % 2, 1);
        assert!((gain_at(&h, 0.0, 8000.0) - 1.0).abs() < 1e-9);
        let att = db(gain_at(&h, 1000.0, 8000.0));
        assert!(att < -40.0, "attenuation {att} dB");
    }

    #[test]
    fn bandpass_centre_and_rejection() {
        let rate = 8000.0;
        let h = design_bandpass_fir(1000.0, 1500.0, rate, 255);
        let gc = db(gain_at(&h, 1250.0, rate));
        assert!(gc.abs() < 1.0, "centre gain {gc} dB");
        assert!(db(gain_at(&h, 200.0, rate)) < -40.0);
        assert!(db(gain_at(&h, 3000.0, rate)) < -40.0);
    }

    #[test]
    fn notch_removes_tone_keeps_neighbour() {
        let rate = 8000.0;
        let n = 8000;
        let mut notch = Notch::new(1000.0, 10.0, rate);
        let x = sine(n, 1000.0, rate);
        let mut y = Vec::new();
        notch.process(&x, &mut y);
        let red = 10.0 * (power(&x[n / 2..]) / power(&y[n / 2..]).max(1e-30)).log10();
        assert!(red > 30.0, "reduction {red} dB");

        let mut notch = Notch::new(1000.0, 10.0, rate);
        let x = sine(n, 1200.0, rate);
        notch.process(&x, &mut y);
        let d = 10.0 * (power(&y[n / 2..]) / power(&x[n / 2..])).log10();
        assert!(d.abs() < 1.0, "neighbour change {d} dB");
    }

    #[test]
    fn blanker_removes_spikes_keeps_sine() {
        let mut rng = Lcg(12345);
        let mut x: Vec<f32> = (0..5000).map(|_| rng.next() as f32).collect();
        let mut i = 600;
        while i < x.len() {
            x[i] = 20.0;
            i += 500;
        }
        let mut nb = NoiseBlanker::new(5.0);
        let mut y = Vec::new();
        nb.process(&x, &mut y);
        assert_eq!(y.len(), x.len());
        assert!(y.iter().all(|v| v.abs() <= 1.0001));

        let s = sine(4000, 300.0, 8000.0);
        let mut nb = NoiseBlanker::new(4.0);
        nb.process(&s, &mut y);
        let d = 10.0 * (power(&y) / power(&s)).log10();
        assert!(d.abs() < 0.5, "sine change {d} dB");
    }

    #[test]
    fn ale_improves_snr() {
        let rate = 8000.0;
        let n = 30000;
        let s = sine(n, 400.0, rate);
        let mut rng = Lcg(777);
        let x: Vec<f32> = s.iter().map(|&v| v + rng.next() as f32).collect();
        let mut nr = NoiseReduction::new(32, 0.02);
        let mut y = Vec::new();
        nr.process(&x, &mut y);
        let tail = n - 8000;
        let sig = power(&s[tail..]);
        let noise_in: Vec<f32> = (tail..n).map(|i| x[i] - s[i]).collect();
        let noise_out: Vec<f32> = (tail..n).map(|i| y[i] - s[i]).collect();
        let snr_in = 10.0 * (sig / power(&noise_in)).log10();
        let snr_out = 10.0 * (sig / power(&noise_out)).log10();
        assert!(snr_out - snr_in > 3.0, "in {snr_in} out {snr_out}");
    }

    #[test]
    fn cfir_matches_fir_on_real_input() {
        let h = design_lowpass_fir(1000.0, 8000.0, 31);
        let x = sine(500, 300.0, 8000.0);
        let xc: Vec<C> = x.iter().map(|&v| C::new(v as f64, 0.0)).collect();
        let mut f = Fir::new(h.clone());
        let mut cf = CFir::new(h);
        let mut y = Vec::new();
        let mut yc = Vec::new();
        f.process(&x, &mut y);
        cf.process(&xc, &mut yc);
        for (a, b) in y.iter().zip(yc.iter()) {
            assert!((*a as f64 - b.re).abs() < 1e-5);
            assert!(b.im.abs() < 1e-12);
        }
    }

    #[test]
    fn streaming_equals_one_shot() {
        let h = design_bandpass_fir(500.0, 1500.0, 8000.0, 63);
        let mut rng = Lcg(99);
        let x: Vec<f32> = (0..1000).map(|_| rng.next() as f32).collect();
        let mut one = Fir::new(h.clone());
        let mut full = Vec::new();
        one.process(&x, &mut full);

        let mut st = Fir::new(h);
        let mut joined: Vec<f32> = Vec::new();
        let mut tmp = Vec::new();
        let mut pos = 0;
        for &c in [7usize, 13, 1, 50, 200, 3].iter().cycle() {
            if pos >= x.len() {
                break;
            }
            let end = (pos + c).min(x.len());
            st.process(&x[pos..end], &mut tmp);
            joined.extend_from_slice(&tmp);
            pos = end;
        }
        assert_eq!(joined.len(), full.len());
        for (a, b) in joined.iter().zip(full.iter()) {
            assert!((a - b).abs() < 1e-6);
        }
    }

    #[test]
    fn misc_api() {
        assert_eq!(IfFilter::Medium.width_hz(), 2400.0);
        assert_eq!(IfFilter::Custom(123.0).width_hz(), 123.0);
        assert_eq!(group_delay_samples(101), 50.0);
        let pb = Passband {
            shift_hz: 1000.0,
            width_hz: 500.0,
        };
        assert_eq!(pb.edges(), (750.0, 1250.0));
    }
}
