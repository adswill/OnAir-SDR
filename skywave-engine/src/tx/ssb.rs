// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Single-sideband (SSB) modulator, filter method.
//!
//! Mono audio is brought up to the output rate (linear interpolation when
//! `audio_rate < sample_rate`), band-limited to 300..2700 Hz with a windowed
//! FIR bandpass, and turned into an analytic signal with an odd-length
//! windowed Hilbert FIR. The result is complex baseband whose spectrum sits at
//! +300..+2700 Hz (USB) or -2700..-300 Hz (LSB) around 0 Hz. There is no
//! carrier.
//!
//! Latency: the bandpass delays by `(N_bp - 1) / 2` samples and the Hilbert
//! stage by `(N_h - 1) / 2` samples, both at the output rate. The real path is
//! delayed by the Hilbert delay so I and Q stay aligned. The stream is
//! therefore delayed overall; the output has exactly as many samples as the
//! upsampled input (no flush at the end).

use crate::cplx::C;

/// Which sideband to transmit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sideband {
    Upper,
    Lower,
}

const F_LOW: f64 = 300.0;
const F_HIGH: f64 = 2700.0;

fn odd_len(n: f64) -> usize {
    let n = n.round().max(3.0) as usize;
    if n % 2 == 0 {
        n + 1
    } else {
        n
    }
}

/// Ideal lowpass impulse response 2*fc*sinc(2*fc*m), fc in cycles per sample.
fn sinc_lp(m: f64, fc: f64) -> f64 {
    let x = 2.0 * fc * m;
    if x.abs() < 1e-12 {
        2.0 * fc
    } else {
        2.0 * fc * (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x)
    }
}

/// SSB modulator with streaming state.
pub struct SsbMod {
    sideband: Sideband,
    /// audio samples per output sample
    ratio_in_per_out: f64,
    bp: Vec<f64>,
    hil: Vec<f64>,
    hil_delay: usize,
    // upsampler state
    prev: f64,
    in_count: u64,
    out_count: u64,
    // filter histories (oldest first)
    up_hist: Vec<f64>,
    bp_hist: Vec<f64>,
}

impl SsbMod {
    pub fn new(sample_rate_hz: f64, audio_rate_hz: f64, sideband: Sideband) -> SsbMod {
        let fs = sample_rate_hz;
        let n_bp = odd_len(fs / 40.0);
        let n_h = odd_len(fs / 150.0);
        let pi = std::f64::consts::PI;

        // Blackman-windowed ideal bandpass, normalised to unity gain at band centre.
        let m_bp = (n_bp - 1) / 2;
        let mut bp: Vec<f64> = (0..n_bp)
            .map(|k| {
                let m = k as f64 - m_bp as f64;
                let w = 0.42 - 0.5 * (2.0 * pi * k as f64 / (n_bp - 1) as f64).cos()
                    + 0.08 * (4.0 * pi * k as f64 / (n_bp - 1) as f64).cos();
                (sinc_lp(m, F_HIGH / fs) - sinc_lp(m, F_LOW / fs)) * w
            })
            .collect();
        let fc = 0.5 * (F_LOW + F_HIGH);
        let (mut re, mut im) = (0.0, 0.0);
        for (k, h) in bp.iter().enumerate() {
            let a = 2.0 * pi * fc / fs * (k as f64 - m_bp as f64);
            re += h * a.cos();
            im += h * a.sin();
        }
        let gain = (re * re + im * im).sqrt().max(1e-12);
        for h in bp.iter_mut() {
            *h /= gain;
        }

        // Hamming-windowed Hilbert: 2/(pi n) on odd n, zero on even n.
        let m_h = (n_h - 1) / 2;
        let hil: Vec<f64> = (0..n_h)
            .map(|k| {
                let n = k as i64 - m_h as i64;
                if n % 2 == 0 {
                    0.0
                } else {
                    let w = 0.54 - 0.46 * (2.0 * pi * k as f64 / (n_h - 1) as f64).cos();
                    w * 2.0 / (pi * n as f64)
                }
            })
            .collect();

        SsbMod {
            sideband,
            ratio_in_per_out: audio_rate_hz / fs,
            up_hist: vec![0.0; n_bp - 1],
            bp_hist: vec![0.0; n_h - 1],
            bp,
            hil,
            hil_delay: m_h,
            prev: 0.0,
            in_count: 0,
            out_count: 0,
        }
    }

    /// Modulate `audio` and append the complex baseband samples to `out`.
    /// Output length is `audio.len() * sample_rate / audio_rate`. Peak
    /// magnitude is limited to 1.0.
    pub fn process(&mut self, audio: &[f32], out: &mut Vec<C>) {
        let n_bp = self.bp.len();
        let n_h = self.hil.len();
        for &s in audio {
            let s = (s as f64).clamp(-1.0, 1.0);
            let i = self.in_count as f64;
            let limit = (i + 1.0) * (1.0 - 1e-12);
            loop {
                let x = self.out_count as f64 * self.ratio_in_per_out;
                if x >= limit {
                    break;
                }
                let t = (x - i).clamp(0.0, 1.0);
                let u = self.prev + (s - self.prev) * t;
                self.out_count += 1;

                self.up_hist.push(u);
                let l = self.up_hist.len();
                let y: f64 = self
                    .bp
                    .iter()
                    .zip(self.up_hist[l - n_bp..].iter().rev())
                    .map(|(h, x)| h * x)
                    .sum();
                self.bp_hist.push(y);
                let l2 = self.bp_hist.len();
                let q: f64 = self
                    .hil
                    .iter()
                    .zip(self.bp_hist[l2 - n_h..].iter().rev())
                    .map(|(h, x)| h * x)
                    .sum();
                let re = self.bp_hist[l2 - 1 - self.hil_delay];
                let im = match self.sideband {
                    Sideband::Upper => q,
                    Sideband::Lower => -q,
                };
                let mag = (re * re + im * im).sqrt();
                let g = if mag > 1.0 { 1.0 / mag } else { 1.0 };
                out.push(C::new(re * g, im * g));

                // keep the histories bounded
                if self.up_hist.len() > n_bp + 8192 {
                    let cut = self.up_hist.len() - (n_bp - 1);
                    self.up_hist.drain(..cut);
                }
                if self.bp_hist.len() > n_h + 8192 {
                    let cut = self.bp_hist.len() - (n_h - 1);
                    self.bp_hist.drain(..cut);
                }
            }
            self.prev = s;
            self.in_count += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 48_000.0;

    fn tone(f: f64, n: usize, rate: f64) -> Vec<f32> {
        (0..n)
            .map(|i| (2.0 * std::f64::consts::PI * f * i as f64 / rate).sin() as f32)
            .collect()
    }

    /// Power of a single DFT bin at frequency `f` (Hz, may be negative).
    fn dft_power(x: &[C], f: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (n, z) in x.iter().enumerate() {
            let a = -2.0 * std::f64::consts::PI * f * n as f64 / FS;
            let (s, c) = a.sin_cos();
            re += z.re * c - z.im * s;
            im += z.re * s + z.im * c;
        }
        (re * re + im * im) / (x.len() as f64).powi(2)
    }

    fn run(f: f64, sb: Sideband) -> Vec<C> {
        let mut m = SsbMod::new(FS, FS, sb);
        let mut out = Vec::new();
        m.process(&tone(f, 12_000, FS), &mut out);
        out[3000..9000].to_vec() // 6000 samples: whole cycles for 1 kHz
    }

    fn db(a: f64, b: f64) -> f64 {
        10.0 * (a / b).log10()
    }

    #[test]
    fn usb_sits_at_plus_1khz() {
        let y = run(1000.0, Sideband::Upper);
        let (p, n) = (dft_power(&y, 1000.0), dft_power(&y, -1000.0));
        assert!(p > 0.01, "p = {p}");
        assert!(db(p, n) > 30.0, "suppression {} dB", db(p, n));
    }

    #[test]
    fn lsb_sits_at_minus_1khz() {
        let y = run(1000.0, Sideband::Lower);
        let (p, n) = (dft_power(&y, -1000.0), dft_power(&y, 1000.0));
        assert!(p > 0.01, "p = {p}");
        assert!(db(p, n) > 30.0, "suppression {} dB", db(p, n));
    }

    #[test]
    fn out_of_band_tones_attenuated() {
        let rms = |y: &[C]| y.iter().map(|z| z.norm_sqr()).sum::<f64>() / y.len() as f64;
        let r1 = rms(&run(1000.0, Sideband::Upper));
        let r100 = rms(&run(100.0, Sideband::Upper));
        let r5k = rms(&run(5000.0, Sideband::Upper));
        assert!(db(r1, r100) > 20.0, "100 Hz only {} dB down", db(r1, r100));
        assert!(db(r1, r5k) > 20.0, "5 kHz only {} dB down", db(r1, r5k));
    }

    #[test]
    fn silence_gives_zeros_and_length_matches() {
        let mut m = SsbMod::new(FS, FS, Sideband::Upper);
        let mut out = Vec::new();
        m.process(&vec![0.0f32; 1000], &mut out);
        assert_eq!(out.len(), 1000);
        assert!(out.iter().all(|z| z.re == 0.0 && z.im == 0.0));
    }

    #[test]
    fn upsampling_length_and_peak() {
        let mut m = SsbMod::new(FS, 8000.0, Sideband::Upper);
        let mut out = Vec::new();
        m.process(&tone(1000.0, 4000, 8000.0), &mut out);
        m.process(&tone(1000.0, 4000, 8000.0), &mut out);
        assert_eq!(out.len(), 8000 * 6);
        let peak = out.iter().map(|z| z.norm_sqr().sqrt()).fold(0.0, f64::max);
        assert!(peak <= 1.0 + 1e-12, "peak {peak}");
        assert!(peak > 0.5, "peak {peak}");
        let tail = &out[out.len() - 12_000..out.len() - 6_000];
        assert!(dft_power(tail, 1000.0) > 100.0 * dft_power(tail, -1000.0));
    }
}
