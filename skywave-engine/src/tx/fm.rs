// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Narrow-band and broadcast (stereo) FM modulators producing constant-envelope
//! complex baseband.
//!
//! The audio is (optionally) pre-emphasised at the audio rate, upsampled to the
//! output rate by linear interpolation, turned into a baseband signal (plain
//! audio for NFM, a stereo multiplex with a 19 kHz pilot for WFM) and then
//! integrated into a phase that is wrapped in `f64`.

use crate::cplx::C;
use std::f64::consts::PI;

const TWO_PI: f64 = 2.0 * PI;
const PILOT_HZ: f64 = 19_000.0;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Mode {
    Nfm,
    WfmStereo,
}

/// FM modulator (NFM or broadcast stereo WFM).
pub struct FmMod {
    mode: Mode,
    fs: f64,
    audio_rate: f64,
    deviation_hz: f64,
    preemph_us: f64,
    /// Previous audio-rate sample (after pre-emphasis) per channel, for interpolation.
    prev_l: f64,
    prev_r: f64,
    /// Previous raw audio-rate sample per channel, for pre-emphasis.
    raw_l: f64,
    raw_r: f64,
    /// Interpolation position between `prev` (0) and the next input (1).
    frac: f64,
    /// Output samples per input sample step, as a fraction advance (audio_rate / fs).
    step: f64,
    pilot_phase: f64,
    phase: f64,
}

impl FmMod {
    /// Narrow-band FM; `deviation_hz` is typically 2500.
    pub fn nfm(sample_rate_hz: f64, audio_rate_hz: f64, deviation_hz: f64) -> FmMod {
        FmMod::new(Mode::Nfm, sample_rate_hz, audio_rate_hz, deviation_hz, 0.0)
    }

    /// Broadcast stereo FM: 75 kHz deviation, 50 us pre-emphasis, 9% pilot.
    pub fn wfm_stereo(sample_rate_hz: f64, audio_rate_hz: f64) -> FmMod {
        FmMod::new(Mode::WfmStereo, sample_rate_hz, audio_rate_hz, 75_000.0, 50.0)
    }

    fn new(mode: Mode, fs: f64, audio_rate: f64, dev: f64, preemph_us: f64) -> FmMod {
        FmMod {
            mode,
            fs,
            audio_rate,
            deviation_hz: dev,
            preemph_us,
            prev_l: 0.0,
            prev_r: 0.0,
            raw_l: 0.0,
            raw_r: 0.0,
            frac: 0.0,
            step: audio_rate / fs,
            pilot_phase: 0.0,
            phase: 0.0,
        }
    }

    /// Pre-emphasis time constant in microseconds (50 or 75; 0 disables). WFM only.
    pub fn set_preemphasis_us(&mut self, us: f64) {
        self.preemph_us = us.max(0.0);
    }

    pub fn process_mono(&mut self, audio: &[f32], out: &mut Vec<C>) {
        self.run(audio, audio, out);
    }

    /// For NFM the two channels are averaged to mono.
    pub fn process_stereo(&mut self, left: &[f32], right: &[f32], out: &mut Vec<C>) {
        let n = left.len().min(right.len());
        self.run(&left[..n], &right[..n], out);
    }

    fn run(&mut self, left: &[f32], right: &[f32], out: &mut Vec<C>) {
        let wfm = self.mode == Mode::WfmStereo;
        // H(s) = 1 + s*tau, discretised as a first difference at the audio rate.
        let k = if wfm { self.preemph_us * 1e-6 * self.audio_rate } else { 0.0 };
        let per_in = (self.fs / self.audio_rate).ceil() as usize + 1;
        out.reserve(left.len() * per_in);
        let dphi_pilot = TWO_PI * PILOT_HZ / self.fs;
        let dphi_dev = TWO_PI * self.deviation_hz / self.fs;
        for i in 0..left.len() {
            let l = left[i] as f64;
            let r = right[i] as f64;
            let (nl, nr) = if wfm {
                let lp = (l + k * (l - self.raw_l)).clamp(-1.0, 1.0);
                let rp = (r + k * (r - self.raw_r)).clamp(-1.0, 1.0);
                self.raw_l = l;
                self.raw_r = r;
                (lp, rp)
            } else {
                let m = (0.5 * (l + r)).clamp(-1.0, 1.0);
                (m, m)
            };
            // Emit every output sample that falls between the previous and this input.
            while self.frac < 1.0 - 1e-9 {
                let f = self.frac;
                let sl = self.prev_l + (nl - self.prev_l) * f;
                let sr = self.prev_r + (nr - self.prev_r) * f;
                let mpx = if wfm {
                    let s1 = self.pilot_phase.sin();
                    let c1 = self.pilot_phase.cos();
                    let s2 = 2.0 * s1 * c1; // sin of the 38 kHz subcarrier phase
                    let v = 0.45 * (sl + sr) + 0.45 * (sl - sr) * s2 + 0.09 * s1;
                    self.pilot_phase += dphi_pilot;
                    if self.pilot_phase >= TWO_PI {
                        self.pilot_phase -= TWO_PI;
                    }
                    v
                } else {
                    sl
                };
                self.phase += dphi_dev * mpx;
                if self.phase > PI {
                    self.phase -= TWO_PI * ((self.phase + PI) / TWO_PI).floor();
                } else if self.phase < -PI {
                    self.phase += TWO_PI * ((PI - self.phase) / TWO_PI).floor();
                }
                out.push(C::cis(self.phase));
                self.frac += self.step;
            }
            self.frac -= 1.0;
            self.prev_l = nl;
            self.prev_r = nr;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(n: usize, rate: f64, hz: f64, amp: f32) -> Vec<f32> {
        (0..n)
            .map(|i| amp * (TWO_PI * hz * i as f64 / rate).sin() as f32)
            .collect()
    }

    /// Instantaneous frequency (Hz) from the phase difference of consecutive samples.
    fn inst_freq(x: &[C], fs: f64) -> Vec<f64> {
        (1..x.len())
            .map(|i| {
                let a = x[i - 1];
                let b = x[i];
                let re = b.re * a.re + b.im * a.im;
                let im = b.im * a.re - b.re * a.im;
                im.atan2(re) * fs / TWO_PI
            })
            .collect()
    }

    /// Amplitude of the DFT bin at `hz`.
    fn dft_amp(x: &[f64], fs: f64, hz: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in x.iter().enumerate() {
            let p = TWO_PI * hz * i as f64 / fs;
            re += v * p.cos();
            im -= v * p.sin();
        }
        2.0 * (re * re + im * im).sqrt() / x.len() as f64
    }

    #[test]
    fn constant_envelope() {
        let mut m = FmMod::wfm_stereo(240_000.0, 48_000.0);
        let a = tone(4800, 48_000.0, 1000.0, 0.8);
        let b = tone(4800, 48_000.0, 440.0, 0.6);
        let mut out = Vec::new();
        m.process_stereo(&a, &b, &mut out);
        for c in &out {
            assert!((c.norm_sqr().sqrt() - 1.0).abs() < 1e-9);
        }
        let mut n = FmMod::nfm(96_000.0, 48_000.0, 2500.0);
        let mut out = Vec::new();
        n.process_mono(&a, &mut out);
        for c in &out {
            assert!((c.norm_sqr().sqrt() - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn nfm_peak_deviation() {
        let mut m = FmMod::nfm(192_000.0, 48_000.0, 2500.0);
        let a = tone(4800, 48_000.0, 1000.0, 1.0);
        let mut out = Vec::new();
        m.process_mono(&a, &mut out);
        let f = inst_freq(&out, 192_000.0);
        let peak = f.iter().fold(0.0f64, |p, v| p.max(v.abs()));
        assert!((peak - 2500.0).abs() < 0.03 * 2500.0, "peak {peak}");
        let top = f.iter().cloned().fold(f64::MIN, f64::max);
        let bot = f.iter().cloned().fold(f64::MAX, f64::min);
        assert!(top > 2425.0 && bot < -2425.0);
    }

    #[test]
    fn wfm_mono_deviation_bounded() {
        let mut m = FmMod::wfm_stereo(240_000.0, 48_000.0);
        let a = tone(9600, 48_000.0, 1000.0, 1.0);
        let mut out = Vec::new();
        m.process_mono(&a, &mut out);
        let f = inst_freq(&out, 240_000.0);
        let peak = f.iter().fold(0.0f64, |p, v| p.max(v.abs()));
        assert!(peak <= 75_000.0 * 1.02, "peak {peak}");
        assert!(peak > 60_000.0, "peak {peak}");
    }

    #[test]
    fn wfm_left_only_has_pilot() {
        let fs = 240_000.0;
        let mut m = FmMod::wfm_stereo(fs, 48_000.0);
        let l = tone(4800, 48_000.0, 1000.0, 0.5);
        let r = vec![0.0f32; 4800];
        let mut out = Vec::new();
        m.process_stereo(&l, &r, &mut out);
        let f = inst_freq(&out, fs);
        let seg = &f[2400..2400 + 2400]; // whole number of cycles at 19 kHz
        let p = dft_amp(seg, fs, 19_000.0);
        let lo = dft_amp(seg, fs, 17_000.0);
        let hi = dft_amp(seg, fs, 21_000.0);
        let db = |a: f64, b: f64| 20.0 * (a / b.max(1e-12)).log10();
        assert!(db(p, lo) > 10.0 && db(p, hi) > 10.0, "{p} {lo} {hi}");
        assert!((p - 6750.0).abs() < 0.05 * 6750.0, "pilot {p}");
    }

    #[test]
    fn silence() {
        let z = vec![0.0f32; 4800];
        let mut n = FmMod::nfm(192_000.0, 48_000.0, 2500.0);
        let mut out = Vec::new();
        n.process_mono(&z, &mut out);
        let f = inst_freq(&out, 192_000.0);
        assert!(f.iter().all(|v| v.abs() < 1e-3));

        let fs = 240_000.0;
        let mut w = FmMod::wfm_stereo(fs, 48_000.0);
        let mut out = Vec::new();
        w.process_mono(&z, &mut out);
        let f = inst_freq(&out, fs);
        let seg = &f[2400..4800];
        let p = dft_amp(seg, fs, 19_000.0);
        assert!((p - 6750.0).abs() < 0.03 * 6750.0, "pilot {p}");
        let mean: f64 = seg.iter().sum::<f64>() / seg.len() as f64;
        assert!(mean.abs() < 50.0, "mean {mean}");
    }

    #[test]
    fn output_length() {
        let a = vec![0.1f32; 480];
        let mut m = FmMod::wfm_stereo(240_000.0, 48_000.0);
        let mut out = Vec::new();
        m.process_mono(&a, &mut out);
        assert_eq!(out.len(), 2400);
        m.process_mono(&a, &mut out);
        assert_eq!(out.len(), 4800);
        let mut n = FmMod::nfm(96_000.0, 48_000.0, 2500.0);
        let mut out = Vec::new();
        n.process_stereo(&a, &a, &mut out);
        assert_eq!(out.len(), 960);
    }
}
