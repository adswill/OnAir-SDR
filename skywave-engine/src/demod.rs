// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Built-in receiver: demodulates a complex baseband IQ window to audio so
//! players can listen without a separate SDR program.
//!
//! # API SUMMARY
//!
//! * [`Mode`]: `Am`, `Usb`, `Lsb`, `Nfm`, `Wfm`, `Cw`.
//! * [`Demod::new`]`(mode, iq_rate_hz, audio_rate_hz)` builds a receiver.
//! * [`Demod::set_offset_hz`] tunes within the IQ window (the wanted signal sits
//!   at `offset` Hz relative to the window centre; a phase-accumulator complex
//!   mixer moves it to zero).
//! * [`Demod::set_cw_pitch_hz`] sets the CW beat-note pitch (default 700 Hz).
//! * [`Demod::process_u8`] takes interleaved unsigned 8-bit I/Q as streamed by
//!   rtl_tcp (`(v - 127.5) / 127.5`); [`Demod::process`] takes [`C`] samples.
//!   Both append audio in `-1.0..=1.0` to `out` and keep all state between calls.
//!
//! Chain: mix to baseband, channel low-pass FIR with decimation (AM 10 kHz,
//! SSB 3 kHz wide, NFM 12.5 kHz, WFM 200 kHz, CW 500 Hz wide), demodulate,
//! then linear-interpolation resampling to the audio rate. AM, SSB and CW end
//! in a simple AGC so quiet signals are audible; FM outputs are scaled by
//! deviation (NFM 5 kHz = full scale, WFM 75 kHz = full scale) and left alone.

use crate::cplx::C;
use crate::rxsettings::{Sam, SamSide};
use std::f64::consts::{PI, TAU};

/// Demodulation mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Am,
    Usb,
    Lsb,
    Nfm,
    Wfm,
    Cw,
}

/// Offset used to centre the SSB passband (0..3 kHz) on DC while filtering.
const SSB_SHIFT_HZ: f64 = 1500.0;
/// Peak level the AGC steers towards.
const AGC_TARGET: f64 = 0.5;
/// Peak estimates below this are not amplified further (limits max gain).
const AGC_FLOOR: f64 = 1e-4;

/// Windowed-sinc low-pass FIR with built-in decimation over complex samples.
struct Decimator {
    taps: Vec<f64>,
    /// Doubled ring buffer so the newest `taps.len()` samples are contiguous.
    buf: Vec<C>,
    write: usize,
    decim: usize,
    count: usize,
}

impl Decimator {
    /// `cutoff_hz` is the -6 dB point, `transition_hz` the approximate width
    /// of the transition band.
    fn new(iq_rate: f64, cutoff_hz: f64, transition_hz: f64, decim: usize) -> Self {
        let n = ((3.3 * iq_rate / transition_hz).ceil() as usize).clamp(15, 4001) | 1;
        let fc = cutoff_hz / iq_rate;
        let mid = (n - 1) as f64 / 2.0;
        let mut taps: Vec<f64> = (0..n)
            .map(|k| {
                let x = k as f64 - mid;
                let arg = 2.0 * fc * x;
                let sinc = if arg == 0.0 {
                    1.0
                } else {
                    (PI * arg).sin() / (PI * arg)
                };
                let window = 0.54 - 0.46 * (TAU * k as f64 / (n - 1) as f64).cos();
                sinc * window
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        for t in &mut taps {
            *t /= sum;
        }
        Decimator {
            buf: vec![C::ZERO; 2 * n],
            taps,
            write: 0,
            decim,
            count: 0,
        }
    }

    /// Push one sample; returns a filtered sample every `decim` inputs.
    fn push(&mut self, x: C) -> Option<C> {
        let n = self.taps.len();
        self.buf[self.write] = x;
        self.buf[self.write + n] = x;
        self.write = (self.write + 1) % n;
        self.count += 1;
        if self.count < self.decim {
            return None;
        }
        self.count = 0;
        // Taps are symmetric, so the oldest-to-newest order does not matter.
        let window = &self.buf[self.write..self.write + n];
        let mut acc = C::ZERO;
        for (t, s) in self.taps.iter().zip(window) {
            acc += *s * *t;
        }
        Some(acc)
    }
}

/// Peak-following AGC: instant attack, slow release.
struct Agc {
    level: f64,
    decay: f64,
}

impl Agc {
    fn new(rate: f64) -> Self {
        Agc {
            level: 0.0,
            decay: (-1.0 / rate).exp(), // 1 s release
        }
    }

    fn apply(&mut self, x: f64) -> f64 {
        self.level = (self.level * self.decay).max(x.abs());
        x * AGC_TARGET / self.level.max(AGC_FLOOR)
    }
}

/// Catmull-Rom (cubic) resampler that keeps its phase across calls. Linear
/// interpolation leaves spectral images only 5-25 dB down (a 700 Hz CW note
/// at a 2 kHz rate has a 1.3 kHz ghost 5 dB below it); cubic gives about 40 dB.
/// It needs one sample of look-ahead, so the output is one input sample late.
struct Resampler {
    step: f64,
    pos: f64,
    h: [f32; 3],
}

impl Resampler {
    fn new(in_rate: f64, out_rate: f64) -> Self {
        Resampler {
            step: in_rate / out_rate,
            pos: 0.0,
            h: [0.0; 3],
        }
    }

    fn push(&mut self, x: f32, out: &mut Vec<f32>) {
        let [p0, p1, p2] = self.h;
        while self.pos < 1.0 {
            let t = self.pos as f32;
            let v = 0.5
                * (2.0 * p1
                    + (p2 - p0) * t
                    + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - x) * t * t
                    + (3.0 * (p1 - p2) + x - p0) * t * t * t);
            out.push(v.clamp(-1.0, 1.0));
            self.pos += self.step;
        }
        self.pos -= 1.0;
        self.h = [p1, p2, x];
    }
}

/// Complex-baseband to audio receiver.
pub struct Demod {
    mode: Mode,
    iq_rate: f64,
    offset_hz: f64,
    cw_pitch_hz: f64,
    cw_reverse: bool,
    sam: Option<Sam>,
    mix_phase: f64,
    mix_inc: f64,
    chan: Decimator,
    /// Sample rate after decimation.
    rate: f64,
    /// Post-decimation beat oscillator (SSB shift back, CW pitch).
    bfo_phase: f64,
    bfo_inc: f64,
    prev: C,
    dc: f64,
    dc_n: u32,
    /// Decimated samples still to discard while the channel filter fills.
    settle: usize,
    dc_alpha: f64,
    deemph: f64,
    deemph_alpha: f64,
    agc: Agc,
    resamp: Resampler,
}

impl Demod {
    /// Build a receiver. Both rates must be positive.
    pub fn new(mode: Mode, iq_rate_hz: f64, audio_rate_hz: f64) -> Self {
        assert!(iq_rate_hz > 0.0 && audio_rate_hz > 0.0, "rates must be positive");
        let (target, pass) = match mode {
            Mode::Am => (10_000.0, 4_500.0),
            Mode::Usb | Mode::Lsb => (6_000.0, SSB_SHIFT_HZ),
            Mode::Nfm => (12_500.0, 5_000.0),
            Mode::Wfm => (200_000.0, 100_000.0),
            Mode::Cw => (2_000.0, 250.0),
        };
        let decim = ((iq_rate_hz / target).round() as usize).max(1);
        let rate = iq_rate_hz / decim as f64;
        let pass = pass.min(0.4 * rate);
        // (-6 dB point, transition width). SSB: 0..3 kHz with the stop band
        // from about 3.8 kHz; CW: about 600 Hz wide at -6 dB. Everything else
        // only needs anti-aliasing, so its cut-off is the decimated Nyquist.
        let (cutoff, transition) = match mode {
            Mode::Usb | Mode::Lsb => (1_900.0, 800.0),
            Mode::Cw => (300.0, 300.0),
            _ => (0.5 * rate, rate - 2.0 * pass),
        };
        let chan = Decimator::new(iq_rate_hz, cutoff, transition, decim);
        let mut d = Demod {
            mode,
            iq_rate: iq_rate_hz,
            offset_hz: 0.0,
            cw_pitch_hz: 700.0,
            cw_reverse: false,
            sam: None,
            mix_phase: 0.0,
            mix_inc: 0.0,
            chan,
            rate,
            bfo_phase: 0.0,
            bfo_inc: 0.0,
            prev: C::ZERO,
            dc: 0.0,
            dc_n: 0,
            settle: 0,
            dc_alpha: 1.0 - (-1.0 / (rate * 0.1)).exp(),
            deemph: 0.0,
            deemph_alpha: 1.0 - (-1.0 / (rate * 75e-6)).exp(),
            agc: Agc::new(rate),
            resamp: Resampler::new(rate, audio_rate_hz),
        };
        d.settle = d.chan.taps.len() / decim + 2;
        d.retune();
        d
    }

    /// Tune to `offset` Hz relative to the IQ window centre.
    pub fn set_offset_hz(&mut self, offset: f64) {
        self.offset_hz = offset;
        self.retune();
    }

    /// Set the CW beat-note pitch in Hz (clamped to a usable range).
    pub fn set_cw_pitch_hz(&mut self, pitch: f64) {
        self.cw_pitch_hz = pitch;
        self.retune();
    }

    /// Reverse the CW beat (other sideband: the note moves the opposite way off zero beat).
    pub fn set_cw_reverse(&mut self, rev: bool) {
        self.cw_reverse = rev;
        self.retune();
    }

    /// Use the synchronous AM detector (AM mode only) with the given sideband; `None` = envelope.
    pub fn set_sam(&mut self, side: Option<SamSide>) {
        self.sam = match (self.mode, side) {
            (Mode::Am, Some(s)) => Some(Sam::new(self.rate, s, 4_500.0)),
            _ => None,
        };
    }

    fn retune(&mut self) {
        let shift = match self.mode {
            Mode::Usb => SSB_SHIFT_HZ,
            Mode::Lsb => -SSB_SHIFT_HZ,
            _ => 0.0,
        };
        self.mix_inc = -TAU * (self.offset_hz + shift) / self.iq_rate;
        let bfo_hz = match self.mode {
            Mode::Usb => SSB_SHIFT_HZ,
            Mode::Lsb => -SSB_SHIFT_HZ,
            Mode::Cw => {
                let p = self.cw_pitch_hz.clamp(50.0, 0.45 * self.rate);
                if self.cw_reverse { -p } else { p }
            }
            _ => 0.0,
        };
        self.bfo_inc = TAU * bfo_hz / self.rate;
    }

    /// Process interleaved unsigned 8-bit I/Q (rtl_tcp format), appending audio.
    pub fn process_u8(&mut self, iq: &[u8], out: &mut Vec<f32>) {
        out.reserve(iq.len() / 2);
        for pair in iq.chunks_exact(2) {
            let s = C::new((pair[0] as f64 - 127.5) / 127.5, (pair[1] as f64 - 127.5) / 127.5);
            self.step(s, out);
        }
    }

    /// Process complex samples, appending audio.
    pub fn process(&mut self, iq: &[C], out: &mut Vec<f32>) {
        out.reserve(iq.len());
        for &s in iq {
            self.step(s, out);
        }
    }

    fn mix(&mut self, x: C) -> C {
        let r = x * C::cis(self.mix_phase);
        self.mix_phase = (self.mix_phase + self.mix_inc + PI).rem_euclid(TAU) - PI;
        r
    }

    fn step(&mut self, s: C, out: &mut Vec<f32>) {
        let m = self.mix(s);
        if let Some(b) = self.chan.push(m) {
            // The channel filter's start-up ramp (zero to the input's DC level)
            // is not signal; the AGC would blast it out as audio for any mode
            // when the IQ has a DC offset (as real RTL-SDR input does). Stay
            // silent until the filter is full, in every mode.
            if self.settle > 0 {
                self.settle -= 1;
                self.prev = b;
                self.resamp.push(0.0, out);
                return;
            }
            let a = self.demod_sample(b);
            self.resamp.push(a.clamp(-1.0, 1.0) as f32, out);
        }
    }

    fn demod_sample(&mut self, b: C) -> f64 {
        match self.mode {
            Mode::Am => {
                let env = match self.sam.as_mut() {
                    Some(sam) => sam.process(b),
                    None => b.norm_sqr().sqrt(),
                };
                // Running mean at start, then a slow one-pole carrier tracker.
                self.dc_n = self.dc_n.saturating_add(1);
                let alpha = self.dc_alpha.max(1.0 / self.dc_n as f64);
                self.dc += (env - self.dc) * alpha;
                self.agc.apply(env - self.dc)
            }
            Mode::Usb | Mode::Lsb | Mode::Cw => {
                let r = b * C::cis(self.bfo_phase);
                self.bfo_phase = (self.bfo_phase + self.bfo_inc + PI).rem_euclid(TAU) - PI;
                self.agc.apply(r.re)
            }
            Mode::Nfm | Mode::Wfm => {
                let p = b * C::new(self.prev.re, -self.prev.im);
                self.prev = b;
                let dphi = p.im.atan2(p.re);
                let max_dev = if self.mode == Mode::Nfm { 5_000.0 } else { 75_000.0 };
                let y = dphi * self.rate / (TAU * max_dev);
                if self.mode == Mode::Wfm {
                    self.deemph += (y - self.deemph) * self.deemph_alpha;
                    self.deemph
                } else {
                    y
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const IQ: f64 = 250_000.0;
    const AUDIO: f64 = 48_000.0;

    /// Amplitude of the `f` Hz component of `x` (skipping the first fifth).
    fn tone_amp(x: &[f32], f: f64) -> f64 {
        let x = &x[x.len() / 5..];
        let (mut c, mut s) = (0.0, 0.0);
        for (n, &v) in x.iter().enumerate() {
            let t = TAU * f * n as f64 / AUDIO;
            c += v as f64 * t.cos();
            s += v as f64 * t.sin();
        }
        2.0 * (c * c + s * s).sqrt() / x.len() as f64
    }

    fn run(d: &mut Demod, iq: &[C]) -> Vec<f32> {
        let mut out = Vec::new();
        d.process(iq, &mut out);
        out
    }

    fn am_signal(carrier_hz: f64, n: usize) -> Vec<C> {
        (0..n)
            .map(|i| {
                let t = i as f64 / IQ;
                let env = 1.0 + 0.3 * (TAU * 1000.0 * t).cos();
                C::cis(TAU * carrier_hz * t) * env
            })
            .collect()
    }

    #[test]
    fn am_tone_is_recovered() {
        let mut d = Demod::new(Mode::Am, IQ, AUDIO);
        let out = run(&mut d, &am_signal(0.0, 250_000));
        let e1 = tone_amp(&out, 1000.0).powi(2);
        let e2 = tone_amp(&out, 2000.0).powi(2);
        assert!(e1 > 10.0 * e2, "e1={e1} e2={e2}");
        assert!(e1 > 1e-3);
    }

    #[test]
    fn am_through_u8_path() {
        let iq = am_signal(0.0, 250_000);
        let bytes: Vec<u8> = iq
            .iter()
            .flat_map(|s| {
                let q = |v: f64| (v * 0.5 * 127.5 + 127.5).round().clamp(0.0, 255.0) as u8;
                [q(s.re), q(s.im)]
            })
            .collect();
        let mut d = Demod::new(Mode::Am, IQ, AUDIO);
        let mut out = Vec::new();
        d.process_u8(&bytes, &mut out);
        let e1 = tone_amp(&out, 1000.0).powi(2);
        let e2 = tone_amp(&out, 2000.0).powi(2);
        assert!(e1 > 10.0 * e2, "e1={e1} e2={e2}");
    }

    #[test]
    fn nfm_deviation_maps_to_amplitude() {
        // 2.5 kHz deviation, 1 kHz tone: modulation index 2.5.
        let iq: Vec<C> = (0..250_000)
            .map(|i| {
                let t = i as f64 / IQ;
                C::cis(2.5 * (TAU * 1000.0 * t).sin())
            })
            .collect();
        let mut d = Demod::new(Mode::Nfm, IQ, AUDIO);
        let out = run(&mut d, &iq);
        let a = tone_amp(&out, 1000.0);
        assert!((a - 0.5).abs() < 0.05, "amplitude {a}");
    }

    #[test]
    fn usb_and_lsb_recover_tone() {
        for (mode, sign) in [(Mode::Usb, 1.0), (Mode::Lsb, -1.0)] {
            let iq: Vec<C> = (0..250_000)
                .map(|i| C::cis(sign * TAU * 1000.0 * i as f64 / IQ))
                .collect();
            let mut d = Demod::new(mode, IQ, AUDIO);
            let out = run(&mut d, &iq);
            let e1 = tone_amp(&out, 1000.0).powi(2);
            let e2 = tone_amp(&out, 2000.0).powi(2);
            assert!(e1 > 10.0 * e2, "{mode:?}: e1={e1} e2={e2}");
            assert!(e1 > 1e-3, "{mode:?}: e1={e1}");
        }
    }

    #[test]
    fn offset_moves_carrier_to_zero() {
        let mut d = Demod::new(Mode::Am, IQ, AUDIO);
        d.set_offset_hz(20_000.0);
        for i in 0..5000 {
            let x = C::cis(TAU * 20_000.0 * i as f64 / IQ);
            let m = d.mix(x);
            assert!((m.re - 1.0).abs() < 1e-6 && m.im.abs() < 1e-6, "i={i} {m:?}");
        }
    }

    #[test]
    fn offset_tuning_demodulates_off_centre_am() {
        let mut d = Demod::new(Mode::Am, IQ, AUDIO);
        d.set_offset_hz(20_000.0);
        let out = run(&mut d, &am_signal(20_000.0, 250_000));
        let e1 = tone_amp(&out, 1000.0).powi(2);
        let e2 = tone_amp(&out, 2000.0).powi(2);
        assert!(e1 > 10.0 * e2, "e1={e1} e2={e2}");
    }

    #[test]
    fn silence_gives_near_silence() {
        for mode in [Mode::Am, Mode::Usb, Mode::Lsb, Mode::Nfm, Mode::Wfm, Mode::Cw] {
            let mut d = Demod::new(mode, IQ, AUDIO);
            let out = run(&mut d, &vec![C::ZERO; 50_000]);
            assert!(!out.is_empty());
            assert!(out.iter().all(|v| v.abs() < 1e-3), "{mode:?}");
        }
    }

    #[test]
    fn output_count_follows_rate_ratio() {
        for mode in [Mode::Am, Mode::Usb, Mode::Lsb, Mode::Nfm, Mode::Wfm, Mode::Cw] {
            let mut d = Demod::new(mode, IQ, AUDIO);
            let n = 100_000usize;
            let mut out = Vec::new();
            // Feed in odd-sized chunks to check state carries over.
            let iq = vec![C::new(0.1, 0.05); n];
            for chunk in iq.chunks(7_777) {
                d.process(chunk, &mut out);
            }
            // The channel decimator only emits whole decimated samples, so a
            // trailing partial group (up to decim - 1 inputs, e.g. 100000 % 42
            // for SSB) produces no output: that is up to decim * AUDIO / IQ
            // (about 8) audio samples, not a bug. Count whole groups.
            let decim = (IQ / d.rate).round() as usize;
            let expect = (n / decim) as f64 * AUDIO / d.rate;
            assert!(
                (out.len() as f64 - expect).abs() <= 2.0,
                "{mode:?}: got {} expected {expect}",
                out.len()
            );
        }
    }

    #[test]
    fn cw_filter_rejects_a_neighbour_one_khz_away() {
        let mut d = Demod::new(Mode::Cw, IQ, AUDIO);
        d.set_cw_pitch_hz(600.0);
        d.set_offset_hz(0.0);
        let near: Vec<C> = (0..500_000).map(|i| C::cis(TAU * 100.0 * i as f64 / IQ)).collect();
        let far: Vec<C> = (0..500_000).map(|i| C::cis(TAU * 1100.0 * i as f64 / IQ)).collect();
        let mut dn = Demod::new(Mode::Cw, IQ, AUDIO);
        dn.set_cw_pitch_hz(600.0);
        let on = run(&mut dn, &near);
        let of = run(&mut d, &far);
        let e_far = tone_amp(&of, 1700.0).powi(2) + tone_amp(&of, 500.0).powi(2);
        let e_near = tone_amp(&on, 700.0).powi(2);
        assert!(e_near > 10.0 * e_far, "near={e_near} far={e_far}");
    }

    #[test]
    fn cw_carrier_becomes_pitch_tone() {
        let mut d = Demod::new(Mode::Cw, IQ, AUDIO);
        d.set_cw_pitch_hz(600.0);
        let iq: Vec<C> = (0..500_000)
            .map(|i| C::cis(TAU * 100.0 * i as f64 / IQ))
            .collect();
        d.set_offset_hz(100.0);
        let out = run(&mut d, &iq);
        let e600 = tone_amp(&out, 600.0).powi(2);
        let e1200 = tone_amp(&out, 1200.0).powi(2);
        assert!(e600 > 10.0 * e1200, "e600={e600} e1200={e1200}");
        assert!(e600 > 1e-3);
    }
}
