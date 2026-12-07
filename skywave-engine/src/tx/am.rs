// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Full-carrier amplitude modulation at 0 Hz: `out = 1.0 * (1 + depth * audio)`.
//!
//! Chain: linear-interpolation upsample from the audio rate to the sample rate,
//! a 6th-order Butterworth low-pass (three cascaded biquads, run at the output
//! rate) at the audio bandwidth, a clip to +-1, then the modulation. Linear
//! interpolation is used instead of a windowed sinc because the low-pass that
//! follows removes the interpolation images anyway, and it keeps the block
//! boundaries trivial (one remembered sample). The clip comes last so that
//! filter overshoot can never push the envelope below zero.

use crate::cplx::C;

/// One direct-form-II-transposed biquad section.
#[derive(Clone, Copy, Debug, Default)]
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
    /// Low-pass section with the given cutoff and Q (RBJ cookbook).
    fn lowpass(fs: f64, fc: f64, q: f64) -> Biquad {
        let w0 = 2.0 * std::f64::consts::PI * fc / fs;
        let (s, c) = w0.sin_cos();
        let alpha = s / (2.0 * q);
        let a0 = 1.0 + alpha;
        Biquad {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - alpha) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    fn tick(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// AM modulator: mono audio at `audio_rate_hz` in, complex baseband at `sample_rate_hz` out.
pub struct AmMod {
    depth: f64,
    /// Input samples advanced per output sample.
    step: f64,
    /// Position of the next output between `prev` (0.0) and the next input (1.0).
    pos: f64,
    prev: f64,
    lp: [Biquad; 3],
}

impl AmMod {
    pub fn new(
        sample_rate_hz: f64,
        audio_rate_hz: f64,
        depth: f64,
        audio_bandwidth_hz: f64,
    ) -> AmMod {
        // Keep the cutoff safely below Nyquist of the output rate.
        let fc = audio_bandwidth_hz.clamp(1.0, sample_rate_hz * 0.45);
        // Butterworth 6th order: section Qs.
        let qs = [0.517_638_09, std::f64::consts::FRAC_1_SQRT_2, 1.931_851_65];
        AmMod {
            depth: depth.clamp(0.0, 1.0),
            step: audio_rate_hz / sample_rate_hz,
            pos: 0.0,
            prev: 0.0,
            lp: [
                Biquad::lowpass(sample_rate_hz, fc, qs[0]),
                Biquad::lowpass(sample_rate_hz, fc, qs[1]),
                Biquad::lowpass(sample_rate_hz, fc, qs[2]),
            ],
        }
    }

    /// Set the modulation depth, clamped to 0..=1.
    pub fn set_depth(&mut self, d: f64) {
        self.depth = d.clamp(0.0, 1.0);
    }

    /// Modulate a block of audio (-1..1); appends complex samples to `out`.
    pub fn process(&mut self, audio: &[f32], out: &mut Vec<C>) {
        let ratio = 1.0 / self.step;
        out.reserve((audio.len() as f64 * ratio) as usize + 2);
        for &a in audio {
            let x = f64::from(a);
            while self.pos < 1.0 {
                let u = self.prev + (x - self.prev) * self.pos;
                let mut y = u;
                for bq in self.lp.iter_mut() {
                    y = bq.tick(y);
                }
                let y = y.clamp(-1.0, 1.0);
                out.push(C::new(1.0 + self.depth * y, 0.0));
                self.pos += self.step;
            }
            self.pos -= 1.0;
            self.prev = x;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 192_000.0;
    const FA: f64 = 48_000.0;

    fn sine(f: f64, n: usize, amp: f32) -> Vec<f32> {
        (0..n)
            .map(|i| amp * (2.0 * std::f64::consts::PI * f * i as f64 / FA).sin() as f32)
            .collect()
    }

    fn run(depth: f64, audio: &[f32]) -> Vec<C> {
        let mut m = AmMod::new(FS, FA, depth, 5000.0);
        let mut out = Vec::new();
        m.process(audio, &mut out);
        out
    }

    fn ac_rms(v: &[C]) -> f64 {
        let s = &v[v.len() / 2..];
        let mean = s.iter().map(|c| c.re).sum::<f64>() / s.len() as f64;
        (s.iter().map(|c| (c.re - mean).powi(2)).sum::<f64>() / s.len() as f64).sqrt()
    }

    #[test]
    fn silence_is_constant_unit_amplitude() {
        let out = run(0.8, &vec![0.0; 4800]);
        assert!(out.iter().all(|c| (c.re - 1.0).abs() < 1e-12 && c.im == 0.0));
    }

    #[test]
    fn full_scale_tone_envelope() {
        let out = run(0.8, &sine(1000.0, 48_000, 1.0));
        let s = &out[out.len() / 2..];
        let max = s.iter().map(|c| c.re).fold(f64::MIN, f64::max);
        let min = s.iter().map(|c| c.re).fold(f64::MAX, f64::min);
        assert!((max - 1.8).abs() < 0.09, "max {max}");
        assert!((min - 0.2).abs() < 0.09, "min {min}");
    }

    #[test]
    fn depth_is_clamped() {
        let a = sine(1000.0, 4800, 1.0);
        let hi = run(5.0, &a);
        assert!(hi.iter().all(|c| c.re >= -1e-9 && c.re <= 2.0 + 1e-9));
        let lo = run(-1.0, &a);
        assert!(lo.iter().all(|c| (c.re - 1.0).abs() < 1e-12));
        let mut m = AmMod::new(FS, FA, 0.5, 5000.0);
        m.set_depth(3.0);
        let mut out = Vec::new();
        m.process(&a, &mut out);
        assert!(out.iter().all(|c| c.re >= -1e-9 && c.re <= 2.0 + 1e-9));
    }

    #[test]
    fn overdriven_audio_never_goes_negative() {
        let out = run(1.0, &sine(1000.0, 4800, 4.0));
        assert!(out.iter().all(|c| c.re >= -1e-9));
    }

    #[test]
    fn lowpass_attenuates_10khz() {
        let r1 = ac_rms(&run(1.0, &sine(1000.0, 48_000, 0.5)));
        let r10 = ac_rms(&run(1.0, &sine(10_000.0, 48_000, 0.5)));
        let db = 20.0 * (r10 / r1).log10();
        assert!(db < -20.0, "10 kHz only {db} dB");
    }

    #[test]
    fn output_length_matches_rate_ratio() {
        for n in [1usize, 7, 480, 4801] {
            let out = run(0.5, &vec![0.1; n]);
            let want = n as f64 * FS / FA;
            assert!((out.len() as f64 - want).abs() <= 1.0, "n={n} got {}", out.len());
        }
        // Same total when split across blocks.
        let mut m = AmMod::new(FS, FA, 0.5, 5000.0);
        let mut out = Vec::new();
        for _ in 0..10 {
            m.process(&[0.1; 333], &mut out);
        }
        assert!((out.len() as f64 - 3330.0 * 4.0).abs() <= 1.0);
    }

    #[test]
    fn imaginary_part_is_zero() {
        let out = run(0.9, &sine(700.0, 4800, 0.9));
        assert!(out.iter().all(|c| c.im == 0.0));
    }
}
