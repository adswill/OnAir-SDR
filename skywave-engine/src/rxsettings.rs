// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Receiver controls and the DSP behind them.
//!
//! # API SUMMARY
//!
//! * [`RxSettings`]: plain data the UI edits and the engine applies (AGC, RF gain,
//!   volume, passband width and shift, notch, noise blanker, noise reduction, SAM,
//!   CW reverse and pitch, RIT). `sanitized()` clamps every field.
//!   `tuned_offset_hz(base)` adds RIT; `apply_to_demod(&mut Demod)` pushes the
//!   demodulator-side fields (SAM, CW pitch/reverse).
//! * [`RxProcessor`]: the audio-rate post-demod chain (RF gain, noise blanker,
//!   passband filter, notch, noise reduction, AGC, volume).
//!   `process(&settings, mode, &mut [f32])` works in place and rebuilds stages when
//!   settings change.
//! * Building blocks, each usable alone: [`Agc`], [`BiquadNotch`], [`AutoNotch`],
//!   [`NoiseBlanker`], [`SpectralNr`], [`BandpassFir`], [`Sam`], and the pure
//!   helpers [`db_to_lin`], [`volume_taper`], [`passband_edges`], [`width_range`],
//!   [`default_width`], [`design_bandpass`].

use crate::cplx::C;
use crate::demod::{Demod, Mode};
use std::f64::consts::{PI, TAU};

// ------------------------------------------------------------ settings

/// AGC speed preset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AgcMode {
    Off,
    Fast,
    Medium,
    Slow,
}

impl AgcMode {
    pub const ALL: [AgcMode; 4] = [AgcMode::Off, AgcMode::Fast, AgcMode::Medium, AgcMode::Slow];

    pub fn name(self) -> &'static str {
        match self {
            AgcMode::Off => "Off",
            AgcMode::Fast => "Fast",
            AgcMode::Medium => "Med",
            AgcMode::Slow => "Slow",
        }
    }

    /// (attack ms, decay ms, default hang ms).
    pub fn times_ms(self) -> (f64, f64, f64) {
        match self {
            AgcMode::Off => (1.0, 1.0, 0.0),
            AgcMode::Fast => (2.0, 150.0, 0.0),
            AgcMode::Medium => (5.0, 400.0, 100.0),
            AgcMode::Slow => (10.0, 1000.0, 1000.0),
        }
    }
}

/// Which sideband(s) the synchronous AM detector uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SamSide {
    Both,
    Upper,
    Lower,
}

/// Everything the receiver panel controls. Defaults give the old behaviour
/// (medium AGC, no filters, unity gain).
#[derive(Clone, Debug, PartialEq)]
pub struct RxSettings {
    pub agc: AgcMode,
    /// Hang time in ms; `None` uses the mode's default.
    pub agc_hang_ms: Option<f64>,
    /// AGC threshold in dBFS: below this the gain stops rising.
    pub agc_threshold_db: f64,
    /// RF gain, -20..=+40 dB.
    pub rf_gain_db: f64,
    /// AF volume, 0..=100 %.
    pub volume_pct: f64,
    /// Passband width in Hz; `None` uses the mode default.
    pub bandwidth_hz: Option<f64>,
    /// Passband (IF) shift in Hz, moves both edges.
    pub shift_hz: f64,
    /// Manual notch frequency in Hz (audio), `None` = off.
    pub notch_hz: Option<f64>,
    pub auto_notch: bool,
    pub noise_blanker: bool,
    /// Noise blanker threshold as a multiple of the average magnitude.
    pub nb_threshold: f64,
    pub noise_reduction: bool,
    /// Noise reduction depth 0..=1.
    pub nr_strength: f64,
    pub sam: bool,
    pub sam_side: SamSide,
    pub cw_reverse: bool,
    pub cw_pitch_hz: f64,
    /// Receiver incremental tuning, -9999..=9999 Hz.
    pub rit_hz: f64,
    pub rit_on: bool,
}

impl Default for RxSettings {
    fn default() -> Self {
        RxSettings {
            agc: AgcMode::Medium,
            agc_hang_ms: None,
            agc_threshold_db: -60.0,
            rf_gain_db: 0.0,
            volume_pct: 70.0,
            bandwidth_hz: None,
            shift_hz: 0.0,
            notch_hz: None,
            auto_notch: false,
            noise_blanker: false,
            nb_threshold: 8.0,
            noise_reduction: false,
            nr_strength: 0.5,
            sam: false,
            sam_side: SamSide::Both,
            cw_reverse: false,
            cw_pitch_hz: 700.0,
            rit_hz: 0.0,
            rit_on: false,
        }
    }
}

fn fin(x: f64, lo: f64, hi: f64, dflt: f64) -> f64 {
    if x.is_finite() { x.clamp(lo, hi) } else { dflt }
}

impl RxSettings {
    /// Clamp every field to its legal range (NaN falls back to the default).
    pub fn sanitized(mut self, mode: Mode) -> Self {
        let d = RxSettings::default();
        self.agc_hang_ms = self.agc_hang_ms.map(|h| fin(h, 0.0, 5000.0, 0.0));
        self.agc_threshold_db = fin(self.agc_threshold_db, -100.0, 0.0, d.agc_threshold_db);
        self.rf_gain_db = fin(self.rf_gain_db, -20.0, 40.0, 0.0);
        self.volume_pct = fin(self.volume_pct, 0.0, 100.0, d.volume_pct);
        let (lo, hi) = width_range(mode);
        self.bandwidth_hz = self.bandwidth_hz.map(|w| fin(w, lo, hi, default_width(mode)));
        self.shift_hz = fin(self.shift_hz, -2000.0, 2000.0, 0.0);
        self.notch_hz = self.notch_hz.map(|n| fin(n, 100.0, 6000.0, 1000.0));
        self.nb_threshold = fin(self.nb_threshold, 2.0, 30.0, d.nb_threshold);
        self.nr_strength = fin(self.nr_strength, 0.0, 1.0, d.nr_strength);
        self.cw_pitch_hz = fin(self.cw_pitch_hz, 300.0, 1200.0, 700.0);
        self.rit_hz = fin(self.rit_hz, -9999.0, 9999.0, 0.0);
        self
    }

    /// Effective width in Hz for `mode`.
    pub fn width_hz(&self, mode: Mode) -> f64 {
        self.bandwidth_hz.unwrap_or_else(|| default_width(mode))
    }

    /// Tuned offset in Hz: `base` plus RIT when it is on.
    pub fn tuned_offset_hz(&self, base: f64) -> f64 {
        if self.rit_on { base + self.rit_hz } else { base }
    }

    /// Push the demodulator-side fields (SAM, CW pitch and reverse).
    pub fn apply_to_demod(&self, d: &mut Demod) {
        d.set_cw_pitch_hz(self.cw_pitch_hz);
        d.set_cw_reverse(self.cw_reverse);
        d.set_sam(if self.sam { Some(self.sam_side) } else { None });
    }
}

// ------------------------------------------------------------ pure helpers

/// dB to linear amplitude ratio.
pub fn db_to_lin(db: f64) -> f64 {
    10f64.powf(db / 20.0)
}

/// Volume percent to amplitude (square-law taper, 0 % = silence).
pub fn volume_taper(pct: f64) -> f64 {
    let v = fin(pct, 0.0, 100.0, 0.0) / 100.0;
    v * v
}

/// Legal passband widths (Hz) for `mode`.
pub fn width_range(mode: Mode) -> (f64, f64) {
    match mode {
        Mode::Cw => (50.0, 1000.0),
        Mode::Usb | Mode::Lsb => (500.0, 4000.0),
        Mode::Am => (2000.0, 9000.0),
        Mode::Nfm => (3000.0, 12_000.0),
        Mode::Wfm => (15_000.0, 15_000.0),
    }
}

/// Default passband width (Hz) for `mode`.
pub fn default_width(mode: Mode) -> f64 {
    match mode {
        Mode::Cw => 500.0,
        Mode::Usb | Mode::Lsb => 2400.0,
        Mode::Am => 6000.0,
        Mode::Nfm => 8000.0,
        Mode::Wfm => 15_000.0,
    }
}

/// Audio-domain passband edges (lo, hi) in Hz for a width and IF shift.
/// SSB sits above 300 Hz; AM/FM are symmetric about 0 and use only the upper
/// half after demodulation (lo = 0); CW centres on `pitch`.
pub fn passband_edges(mode: Mode, width: f64, shift: f64, pitch: f64) -> (f64, f64) {
    let (lo, hi) = match mode {
        Mode::Usb | Mode::Lsb => (300.0, 300.0 + width),
        Mode::Cw => (pitch - width / 2.0, pitch + width / 2.0),
        _ => (0.0, width / 2.0),
    };
    let lo = (lo + shift).max(0.0);
    let hi = (hi + shift).max(lo + 20.0);
    (lo, hi)
}

/// Windowed-sinc band-pass taps (odd length, Blackman window).
pub fn design_bandpass(lo_hz: f64, hi_hz: f64, rate: f64, taps: usize) -> Vec<f32> {
    let n = taps.max(3) | 1;
    let nyq = 0.5 * rate;
    let hi = hi_hz.clamp(1.0, nyq * 0.98);
    let lo = lo_hz.clamp(0.0, hi - 1.0);
    let m = (n - 1) as f64 / 2.0;
    let sinc = |fc: f64, x: f64| {
        if x == 0.0 { 2.0 * fc / rate } else { (TAU * fc / rate * x).sin() / (PI * x) }
    };
    (0..n)
        .map(|i| {
            let x = i as f64 - m;
            let w = 0.42 - 0.5 * (TAU * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (2.0 * TAU * i as f64 / (n - 1) as f64).cos();
            ((sinc(hi, x) - if lo > 0.0 { sinc(lo, x) } else { 0.0 }) * w) as f32
        })
        .collect()
}

// ------------------------------------------------------------ AGC

/// Log-domain AGC with attack, hang, decay and a threshold. Output amplitude
/// is steered to `TARGET`; below the threshold the gain stops rising.
#[derive(Clone, Debug)]
pub struct Agc {
    mode: AgcMode,
    attack: f64,
    decay: f64,
    hang_samples: usize,
    hang_left: usize,
    threshold: f64,
    level: f64,
}

impl Agc {
    pub const TARGET: f64 = 0.3;
    const MAX_GAIN: f64 = 3000.0;

    pub fn new(rate: f64, mode: AgcMode, hang_ms: Option<f64>, threshold_db: f64) -> Self {
        let (a_ms, d_ms, h_ms) = mode.times_ms();
        let coeff = |ms: f64| 1.0 - (-1.0 / (rate * ms / 1000.0).max(1.0)).exp();
        Agc {
            mode,
            attack: coeff(a_ms),
            decay: coeff(d_ms),
            hang_samples: (rate * hang_ms.unwrap_or(h_ms) / 1000.0).max(0.0) as usize,
            hang_left: 0,
            threshold: db_to_lin(threshold_db.clamp(-100.0, 0.0)),
            level: 0.0,
        }
    }

    /// Current linear gain applied to the signal.
    pub fn gain(&self) -> f64 {
        (Self::TARGET / self.level.max(self.threshold).max(1e-9)).min(Self::MAX_GAIN)
    }

    pub fn process_sample(&mut self, x: f32) -> f32 {
        if self.mode == AgcMode::Off || !x.is_finite() {
            return if x.is_finite() { x } else { 0.0 };
        }
        let a = (x as f64).abs();
        if a > self.level {
            self.level += self.attack * (a - self.level);
            self.hang_left = self.hang_samples;
        } else if self.hang_left > 0 {
            self.hang_left -= 1;
        } else {
            self.level += self.decay * (a - self.level);
        }
        (x as f64 * self.gain()).clamp(-1.0, 1.0) as f32
    }

    pub fn process(&mut self, buf: &mut [f32]) {
        for s in buf {
            *s = self.process_sample(*s);
        }
    }
}

// ------------------------------------------------------------ filters

/// Second-order IIR notch (manual).
#[derive(Clone, Debug)]
pub struct BiquadNotch {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl BiquadNotch {
    pub fn new(freq_hz: f64, q: f64, rate: f64) -> Self {
        let w = TAU * (freq_hz / rate).clamp(1e-4, 0.49);
        let alpha = w.sin() / (2.0 * q.max(0.5));
        let a0 = 1.0 + alpha;
        BiquadNotch {
            b: [1.0 / a0, -2.0 * w.cos() / a0, 1.0 / a0],
            a: [-2.0 * w.cos() / a0, (1.0 - alpha) / a0],
            z: [0.0; 2],
        }
    }

    pub fn process_sample(&mut self, x: f32) -> f32 {
        let x = x as f64;
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y as f32
    }

    pub fn process(&mut self, buf: &mut [f32]) {
        for s in buf {
            *s = self.process_sample(*s);
        }
    }
}

/// Auto notch: normalised-LMS adaptive line enhancer. The predictable
/// (tonal) part of the signal is estimated from a delayed copy and subtracted.
#[derive(Clone, Debug)]
pub struct AutoNotch {
    w: Vec<f64>,
    hist: Vec<f64>,
    pos: usize,
    delay: usize,
    mu: f64,
}

impl AutoNotch {
    pub fn new(taps: usize, delay: usize, mu: f64) -> Self {
        let taps = taps.max(4);
        let delay = delay.max(1);
        AutoNotch {
            w: vec![0.0; taps],
            hist: vec![0.0; taps + delay + 1],
            pos: 0,
            delay,
            mu: mu.clamp(1e-4, 0.5),
        }
    }

    pub fn process_sample(&mut self, x: f32) -> f32 {
        let x = if x.is_finite() { x as f64 } else { 0.0 };
        let n = self.hist.len();
        self.hist[self.pos] = x;
        // Reference taps start `delay` samples back.
        let mut y = 0.0;
        let mut energy = 1e-9;
        for k in 0..self.w.len() {
            let r = self.hist[(self.pos + n - self.delay - k) % n];
            y += self.w[k] * r;
            energy += r * r;
        }
        let e = x - y;
        let g = self.mu * e / energy;
        for k in 0..self.w.len() {
            let r = self.hist[(self.pos + n - self.delay - k) % n];
            self.w[k] += g * r;
        }
        self.pos = (self.pos + 1) % n;
        e as f32
    }

    pub fn process(&mut self, buf: &mut [f32]) {
        for s in buf {
            *s = self.process_sample(*s);
        }
    }
}

/// Impulse noise blanker: a sample far above the running average magnitude is
/// replaced by the last good sample, and the blank is held a few samples.
#[derive(Clone, Debug)]
pub struct NoiseBlanker {
    threshold: f64,
    avg: f64,
    alpha: f64,
    hold: usize,
    hold_left: usize,
    last: f32,
}

impl NoiseBlanker {
    pub fn new(rate: f64, threshold: f64) -> Self {
        NoiseBlanker {
            threshold: threshold.clamp(2.0, 30.0),
            avg: 0.0,
            alpha: 1.0 - (-1.0 / (rate * 0.02).max(1.0)).exp(),
            hold: ((rate * 0.0005) as usize).max(1),
            hold_left: 0,
            last: 0.0,
        }
    }

    pub fn process_sample(&mut self, x: f32) -> f32 {
        let a = if x.is_finite() { (x as f64).abs() } else { 0.0 };
        if self.avg > 1e-6 && a > self.threshold * self.avg {
            self.hold_left = self.hold;
        }
        if self.hold_left > 0 {
            self.hold_left -= 1;
            // Keep tracking while blanking, with the sample clipped to the
            // threshold so an impulse barely moves the average. Without this
            // the average froze at its tiny start-up value (the second
            // sample of any signal already exceeds threshold times it) and
            // the blanker latched on, replacing the whole signal.
            let clipped = a.min(self.threshold * self.avg);
            self.avg += self.alpha * (clipped - self.avg);
            return self.last;
        }
        self.avg += self.alpha * (a - self.avg);
        self.last = if x.is_finite() { x } else { 0.0 };
        self.last
    }

    pub fn process(&mut self, buf: &mut [f32]) {
        for s in buf {
            *s = self.process_sample(*s);
        }
    }
}

/// FIR band-pass over audio with state kept between calls.
#[derive(Clone, Debug)]
pub struct BandpassFir {
    taps: Vec<f32>,
    hist: Vec<f32>,
    pos: usize,
}

impl BandpassFir {
    pub fn new(lo_hz: f64, hi_hz: f64, rate: f64, taps: usize) -> Self {
        let t = design_bandpass(lo_hz, hi_hz, rate, taps);
        BandpassFir { hist: vec![0.0; t.len()], taps: t, pos: 0 }
    }

    pub fn process(&mut self, buf: &mut [f32]) {
        let n = self.taps.len();
        for s in buf {
            self.hist[self.pos] = *s;
            let mut acc = 0.0f32;
            for (k, t) in self.taps.iter().enumerate() {
                acc += t * self.hist[(self.pos + n - k) % n];
            }
            self.pos = (self.pos + 1) % n;
            *s = acc;
        }
    }
}

// ------------------------------------------------------------ spectral NR

fn fft(re: &mut [f64], im: &mut [f64], inverse: bool) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = TAU / len as f64 * if inverse { 1.0 } else { -1.0 };
        let (wr, wi) = (ang.cos(), ang.sin());
        for start in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0, 0.0);
            for k in 0..len / 2 {
                let (a, b) = (start + k, start + k + len / 2);
                let (tr, ti) = (re[b] * cr - im[b] * ci, re[b] * ci + im[b] * cr);
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let nr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = nr;
            }
        }
        len <<= 1;
    }
    if inverse {
        for i in 0..n {
            re[i] /= n as f64;
            im[i] /= n as f64;
        }
    }
}

/// Simple spectral-subtraction noise reduction: 256-point Hann frames at 50 %
/// overlap, a per-bin noise floor tracked with a slow-rising minimum follower,
/// and a gain of `1 - strength * floor / mag` (clamped to 0.1..=1).
/// Adds 128 samples of latency.
pub struct SpectralNr {
    strength: f64,
    win: Vec<f64>,
    noise: Vec<f64>,
    inbuf: Vec<f64>,
    tail: Vec<f64>,
    out: std::collections::VecDeque<f32>,
}

impl SpectralNr {
    pub const N: usize = 256;
    const HOP: usize = Self::N / 2;

    pub fn new(strength: f64) -> Self {
        let n = Self::N;
        SpectralNr {
            strength: strength.clamp(0.0, 1.0),
            win: (0..n).map(|i| 0.5 - 0.5 * (TAU * i as f64 / n as f64).cos()).collect(),
            noise: vec![0.0; n / 2 + 1],
            inbuf: Vec::new(),
            tail: vec![0.0; Self::HOP],
            out: std::iter::repeat(0.0).take(Self::HOP).collect(),
        }
    }

    /// Process `buf` in place (output is delayed by `HOP` samples).
    pub fn process(&mut self, buf: &mut [f32]) {
        self.inbuf.extend(buf.iter().map(|&v| if v.is_finite() { v as f64 } else { 0.0 }));
        let n = Self::N;
        while self.inbuf.len() >= n {
            let mut re: Vec<f64> = self.inbuf[..n].iter().zip(&self.win).map(|(a, w)| a * w).collect();
            let mut im = vec![0.0; n];
            fft(&mut re, &mut im, false);
            let mags: Vec<f64> = (0..=n / 2).map(|k| (re[k] * re[k] + im[k] * im[k]).sqrt()).collect();
            // Noise floor: follow downwards fast, upwards slowly.
            for (nz, &mag) in self.noise.iter_mut().zip(&mags) {
                *nz = if mag < *nz || *nz == 0.0 { mag } else { *nz * 1.01 + 1e-12 };
            }
            // A steady tone never dips, so its own bin's floor climbs to the
            // tone level and the tone would be subtracted away. Cap each bin's
            // floor at twice the median floor across all bins (the broadband
            // noise level): narrowband signals are then never "noise". The
            // minimum follower also underestimates the mean noise magnitude
            // by 3 to 4 times, hence the factor 4 in the gain.
            let mut sorted = self.noise.clone();
            sorted.sort_by(|a, b| a.total_cmp(b));
            let cap = 2.0 * sorted[sorted.len() / 2];
            for k in 0..=n / 2 {
                let mag = mags[k];
                let floor = self.noise[k].min(cap);
                let g = (1.0 - self.strength * 4.0 * floor / mag.max(1e-12)).clamp(0.1, 1.0);
                re[k] *= g;
                im[k] *= g;
                if k > 0 && k < n / 2 {
                    re[n - k] = re[k];
                    im[n - k] = -im[k];
                }
            }
            fft(&mut re, &mut im, true);
            for i in 0..Self::HOP {
                // Hann at 50 % overlap sums to 1, so no extra window is needed here.
                self.out.push_back((self.tail[i] + re[i]) as f32);
                self.tail[i] = re[i + Self::HOP];
            }
            self.inbuf.drain(..Self::HOP);
        }
        for s in buf.iter_mut() {
            *s = self.out.pop_front().unwrap_or(0.0);
        }
    }
}

// ------------------------------------------------------------ SAM

/// Synchronous AM detector: a PLL locks to the carrier of the complex
/// baseband, the signal is multiplied by the conjugate of the recovered
/// carrier and the real part is the audio. With `Upper` or `Lower`, one
/// sideband is isolated with a complex FIR first (synchronous single
/// sideband, rejects an interferer on the other side).
pub struct Sam {
    side: SamSide,
    phase: f64,
    freq: f64,
    alpha: f64,
    beta: f64,
    max_freq: f64,
    taps: Vec<C>,
    hist: Vec<C>,
    pos: usize,
    lock: f64,
}

impl Sam {
    /// `rate` is the baseband rate, `bw` the audio bandwidth for sideband select.
    pub fn new(rate: f64, side: SamSide, bw: f64) -> Self {
        // Second-order loop, ~25 Hz natural frequency, damping 0.7.
        let wn = TAU * 25.0 / rate;
        let zeta = 0.7;
        let taps = if side == SamSide::Both {
            Vec::new()
        } else {
            // Pass one-sided [-50 Hz, bw].
            let n = 129;
            let sign = if side == SamSide::Upper { 1.0 } else { -1.0 };
            let centre = (bw - 50.0) / 2.0;
            let half = (bw + 50.0) / 2.0;
            let m = (n - 1) as f64 / 2.0;
            (0..n)
                .map(|i| {
                    let x = i as f64 - m;
                    let w = 0.42 - 0.5 * (TAU * i as f64 / (n - 1) as f64).cos()
                        + 0.08 * (2.0 * TAU * i as f64 / (n - 1) as f64).cos();
                    let lp = if x == 0.0 {
                        2.0 * half / rate
                    } else {
                        (TAU * half / rate * x).sin() / (PI * x)
                    };
                    C::cis(sign * TAU * centre / rate * x) * (lp * w)
                })
                .collect()
        };
        Sam {
            side,
            phase: 0.0,
            freq: 0.0,
            alpha: 2.0 * zeta * wn,
            beta: wn * wn,
            max_freq: TAU * 300.0 / rate,
            hist: vec![C::ZERO; taps.len().max(1)],
            taps,
            pos: 0,
            lock: 0.0,
        }
    }

    pub fn side(&self) -> SamSide {
        self.side
    }

    /// 0..1 smoothed carrier-lock indicator.
    pub fn lock(&self) -> f64 {
        self.lock
    }

    /// Detect one complex baseband sample.
    pub fn process(&mut self, b: C) -> f64 {
        let b = if b.re.is_finite() && b.im.is_finite() { b } else { C::ZERO };
        let z = b * C::cis(-self.phase);
        // Phase detector, amplitude-normalised.
        let mag = z.norm_sqr().sqrt().max(1e-9);
        let err = z.im / mag;
        self.freq = (self.freq + self.beta * err).clamp(-self.max_freq, self.max_freq);
        self.phase = (self.phase + self.freq + self.alpha * err + PI).rem_euclid(TAU) - PI;
        self.lock += 0.001 * ((z.re / mag).max(0.0) - self.lock);
        if self.taps.is_empty() {
            return z.re;
        }
        let n = self.taps.len();
        self.hist[self.pos] = z;
        let mut acc = C::ZERO;
        for (k, t) in self.taps.iter().enumerate() {
            acc += self.hist[(self.pos + n - k) % n] * *t;
        }
        self.pos = (self.pos + 1) % n;
        acc.re
    }
}

// ------------------------------------------------------------ chain

/// The audio-rate post-demodulator chain driven by [`RxSettings`].
pub struct RxProcessor {
    rate: f64,
    mode: Mode,
    applied: Option<RxSettings>,
    nb: Option<NoiseBlanker>,
    bp: Option<BandpassFir>,
    notch: Option<BiquadNotch>,
    auto_notch: Option<AutoNotch>,
    nr: Option<SpectralNr>,
    agc: Agc,
}

impl RxProcessor {
    pub fn new(rate: f64) -> Self {
        RxProcessor {
            rate,
            mode: Mode::Am,
            applied: None,
            nb: None,
            bp: None,
            notch: None,
            auto_notch: None,
            nr: None,
            agc: Agc::new(rate, AgcMode::Medium, None, -60.0),
        }
    }

    fn rebuild(&mut self, s: &RxSettings, mode: Mode) {
        let old = self.applied.take();
        let mode_changed = self.mode != mode;
        if mode_changed
            || old.as_ref().map_or(true, |o| o.noise_blanker != s.noise_blanker || o.nb_threshold != s.nb_threshold)
        {
            self.nb = s.noise_blanker.then(|| NoiseBlanker::new(self.rate, s.nb_threshold));
        }
        let bp_key = |x: &RxSettings| (x.width_hz(mode).to_bits(), x.shift_hz.to_bits(), x.cw_pitch_hz.to_bits());
        if mode_changed || old.as_ref().map_or(true, |o| bp_key(o) != bp_key(s)) {
            let (lo, hi) = passband_edges(mode, s.width_hz(mode), s.shift_hz, s.cw_pitch_hz);
            self.bp = Some(BandpassFir::new(lo, hi, self.rate, 129));
        }
        if old.as_ref().map_or(true, |o| o.notch_hz != s.notch_hz) {
            self.notch = s.notch_hz.map(|f| BiquadNotch::new(f, 20.0, self.rate));
        }
        if old.as_ref().map_or(true, |o| o.auto_notch != s.auto_notch) {
            self.auto_notch = s.auto_notch.then(|| AutoNotch::new(32, 16, 0.005));
        }
        if old.as_ref().map_or(true, |o| o.noise_reduction != s.noise_reduction || o.nr_strength != s.nr_strength) {
            self.nr = s.noise_reduction.then(|| SpectralNr::new(s.nr_strength));
        }
        if old.as_ref().map_or(true, |o| {
            o.agc != s.agc || o.agc_hang_ms != s.agc_hang_ms || o.agc_threshold_db != s.agc_threshold_db
        }) {
            self.agc = Agc::new(self.rate, s.agc, s.agc_hang_ms, s.agc_threshold_db);
        }
        self.mode = mode;
        self.applied = Some(s.clone());
    }

    /// Run the chain in place over `buf` (audio at the rate given to `new`).
    pub fn process(&mut self, settings: &RxSettings, mode: Mode, buf: &mut [f32]) {
        let s = settings.clone().sanitized(mode);
        if self.applied.as_ref() != Some(&s) || self.mode != mode {
            self.rebuild(&s, mode);
        }
        let g = db_to_lin(s.rf_gain_db) as f32;
        for v in buf.iter_mut() {
            *v *= g;
        }
        if let Some(n) = self.nb.as_mut() {
            n.process(buf);
        }
        if let Some(b) = self.bp.as_mut() {
            b.process(buf);
        }
        if let Some(n) = self.notch.as_mut() {
            n.process(buf);
        }
        if let Some(n) = self.auto_notch.as_mut() {
            n.process(buf);
        }
        if let Some(n) = self.nr.as_mut() {
            n.process(buf);
        }
        self.agc.process(buf);
        let vol = volume_taper(s.volume_pct) as f32;
        for v in buf.iter_mut() {
            *v *= vol;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const R: f64 = 8000.0;

    fn tone(f: f64, n: usize, amp: f64) -> Vec<f32> {
        (0..n).map(|i| (amp * (TAU * f * i as f64 / R).sin()) as f32).collect()
    }

    fn rms(x: &[f32]) -> f64 {
        let x = &x[x.len() / 2..];
        (x.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
    }

    #[test]
    fn db_and_volume() {
        assert!((db_to_lin(20.0) - 10.0).abs() < 1e-9);
        assert_eq!(volume_taper(0.0), 0.0);
        assert!((volume_taper(100.0) - 1.0).abs() < 1e-12);
        assert!((volume_taper(50.0) - 0.25).abs() < 1e-12);
        assert_eq!(volume_taper(f64::NAN), 0.0);
    }

    #[test]
    fn sanitize_clamps() {
        let s = RxSettings { rf_gain_db: 99.0, volume_pct: -5.0, rit_hz: f64::NAN, bandwidth_hz: Some(1.0), ..Default::default() }
            .sanitized(Mode::Usb);
        assert_eq!(s.rf_gain_db, 40.0);
        assert_eq!(s.volume_pct, 0.0);
        assert_eq!(s.rit_hz, 0.0);
        assert_eq!(s.bandwidth_hz, Some(500.0));
    }

    #[test]
    fn rit_offsets_only_when_on() {
        let mut s = RxSettings { rit_hz: 150.0, ..Default::default() };
        assert_eq!(s.tuned_offset_hz(1000.0), 1000.0);
        s.rit_on = true;
        assert_eq!(s.tuned_offset_hz(1000.0), 1150.0);
    }

    #[test]
    fn passband_edges_shift_and_width() {
        assert_eq!(passband_edges(Mode::Usb, 2400.0, 0.0, 700.0), (300.0, 2700.0));
        assert_eq!(passband_edges(Mode::Usb, 2400.0, 100.0, 700.0), (400.0, 2800.0));
        let (lo, hi) = passband_edges(Mode::Cw, 500.0, 0.0, 700.0);
        assert!((lo - 450.0).abs() < 1e-9 && (hi - 950.0).abs() < 1e-9);
        let (lo, _) = passband_edges(Mode::Usb, 2400.0, -1000.0, 700.0);
        assert_eq!(lo, 0.0);
    }

    #[test]
    fn bandpass_passes_inside_stops_outside() {
        let mut f = BandpassFir::new(500.0, 1500.0, R, 129);
        let mut a = tone(1000.0, 4000, 0.5);
        f.process(&mut a);
        let mut f = BandpassFir::new(500.0, 1500.0, R, 129);
        let mut b = tone(3000.0, 4000, 0.5);
        f.process(&mut b);
        assert!(rms(&a) > 0.3, "in-band {}", rms(&a));
        assert!(rms(&b) < 0.01, "out-of-band {}", rms(&b));
    }

    #[test]
    fn agc_off_is_transparent_and_fast_levels() {
        let mut off = Agc::new(R, AgcMode::Off, None, -60.0);
        let mut x = tone(500.0, 100, 0.1);
        let y = x.clone();
        off.process(&mut x);
        assert_eq!(x, y);
        for &amp in &[0.002, 0.05] {
            let mut agc = Agc::new(R, AgcMode::Fast, None, -80.0);
            let mut x = tone(500.0, 16000, amp);
            agc.process(&mut x);
            let peak = x[12000..].iter().fold(0.0f32, |m, v| m.max(v.abs()));
            assert!(peak > 0.2 && peak < 0.45, "amp {amp} peak {peak}");
        }
    }

    #[test]
    fn agc_threshold_stops_gain_rise() {
        // Input at -60 dBFS (0.001) with threshold -40 dBFS: gain capped at TARGET/0.01.
        let mut agc = Agc::new(R, AgcMode::Fast, None, -40.0);
        let mut x = tone(500.0, 16000, 0.001);
        agc.process(&mut x);
        let peak = x[12000..].iter().fold(0.0f32, |m, v| m.max(v.abs()));
        assert!(peak < 0.05, "peak {peak}");
    }

    #[test]
    fn agc_hang_delays_recovery() {
        let run = |hang: f64| {
            let mut agc = Agc::new(R, AgcMode::Fast, Some(hang), -100.0);
            let mut loud = tone(500.0, 4000, 0.8);
            agc.process(&mut loud);
            let g0 = agc.gain();
            let mut quiet = vec![0.0f32; 400]; // 50 ms of silence
            agc.process(&mut quiet);
            agc.gain() / g0
        };
        assert!(run(500.0) < run(0.0));
    }

    #[test]
    fn biquad_notch_kills_tone_keeps_neighbour() {
        let mut n = BiquadNotch::new(1000.0, 20.0, R);
        let mut a = tone(1000.0, 8000, 0.5);
        n.process(&mut a);
        let mut n = BiquadNotch::new(1000.0, 20.0, R);
        let mut b = tone(1500.0, 8000, 0.5);
        n.process(&mut b);
        assert!(rms(&a) < 0.01);
        assert!(rms(&b) > 0.3);
    }

    #[test]
    fn auto_notch_removes_steady_tone_not_noise_burst_energy_overall() {
        let mut rng = 12345u64;
        let mut noise = || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((rng >> 33) as f64 / (1u64 << 31) as f64 - 0.5) as f32 * 0.1
        };
        let n = 40000;
        let mut x: Vec<f32> = tone(1000.0, n, 0.5).into_iter().map(|v| v + noise()).collect();
        let before = rms(&x);
        AutoNotch::new(32, 16, 0.01).process(&mut x);
        assert!(rms(&x) < 0.3 * before, "{} -> {}", before, rms(&x));
    }

    #[test]
    fn noise_blanker_clips_impulse() {
        let mut x = tone(500.0, 4000, 0.1);
        x[3000] = 5.0;
        NoiseBlanker::new(R, 8.0).process(&mut x);
        assert!(x.iter().all(|v| v.abs() < 1.0));
        let mut y = tone(500.0, 4000, 0.1);
        NoiseBlanker::new(R, 8.0).process(&mut y);
        assert!(rms(&y) > 0.06);
    }

    #[test]
    fn fft_roundtrip() {
        let mut re: Vec<f64> = (0..64).map(|i| (i as f64 * 0.3).sin()).collect();
        let orig = re.clone();
        let mut im = vec![0.0; 64];
        fft(&mut re, &mut im, false);
        fft(&mut re, &mut im, true);
        for (a, b) in re.iter().zip(&orig) {
            assert!((a - b).abs() < 1e-9);
        }
    }

    #[test]
    fn spectral_nr_reduces_noise_floor() {
        let mut rng = 99u64;
        let mut x: Vec<f32> = (0..16000)
            .map(|_| {
                rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                ((rng >> 33) as f64 / (1u64 << 31) as f64 - 0.5) as f32 * 0.2
            })
            .collect();
        let before = rms(&x);
        SpectralNr::new(1.0).process(&mut x);
        assert!(rms(&x) < 0.7 * before, "{} -> {}", before, rms(&x));
    }

    #[test]
    fn spectral_nr_keeps_strong_tone() {
        let mut x = tone(1000.0, 16000, 0.5);
        SpectralNr::new(0.5).process(&mut x);
        assert!(rms(&x) > 0.25);
    }

    /// AM with carrier at DC (complex baseband), tone `f` Hz, depth 0.5.
    fn am_baseband(f: f64, n: usize, rate: f64) -> Vec<C> {
        (0..n)
            .map(|i| C::new(1.0 + 0.5 * (TAU * f * i as f64 / rate).cos(), 0.0))
            .collect()
    }

    #[test]
    fn sam_recovers_tone_with_carrier_offset() {
        let rate = 10_000.0;
        let n = 40_000;
        // Carrier 30 Hz off and with phase, PLL must pull in.
        let x: Vec<C> = am_baseband(800.0, n, rate)
            .into_iter()
            .enumerate()
            .map(|(i, s)| s * C::cis(TAU * 30.0 * i as f64 / rate + 1.0))
            .collect();
        let mut sam = Sam::new(rate, SamSide::Both, 4000.0);
        let y: Vec<f64> = x.iter().map(|&s| sam.process(s)).collect();
        let tail = &y[n / 2..];
        let (mut c, mut s_) = (0.0, 0.0);
        for (i, v) in tail.iter().enumerate() {
            let t = TAU * 800.0 * (i + n / 2) as f64 / rate;
            c += v * t.cos();
            s_ += v * t.sin();
        }
        let amp = 2.0 * (c * c + s_ * s_).sqrt() / tail.len() as f64;
        assert!((amp - 0.5).abs() < 0.1, "tone amplitude {amp}");
        assert!(sam.lock() > 0.5);
    }

    #[test]
    fn sam_upper_rejects_lower_interferer() {
        let rate = 10_000.0;
        let n = 40_000;
        // Carrier + upper tone at +800, lower-side interferer at -1500.
        let x: Vec<C> = (0..n)
            .map(|i| {
                let t = i as f64 / rate;
                C::new(1.0, 0.0) + C::cis(TAU * 800.0 * t) * 0.2 + C::cis(-TAU * 1500.0 * t) * 0.4
            })
            .collect();
        let mut sam = Sam::new(rate, SamSide::Upper, 3000.0);
        let y: Vec<f64> = x.iter().map(|&s| sam.process(s)).collect();
        let amp_at = |f: f64| {
            let tail = &y[n / 2..];
            let (mut c, mut s_) = (0.0, 0.0);
            for (i, v) in tail.iter().enumerate() {
                let t = TAU * f * (i + n / 2) as f64 / rate;
                c += v * t.cos();
                s_ += v * t.sin();
            }
            2.0 * (c * c + s_ * s_).sqrt() / tail.len() as f64
        };
        assert!(amp_at(800.0) > 5.0 * amp_at(1500.0), "{} vs {}", amp_at(800.0), amp_at(1500.0));
    }

    #[test]
    fn processor_applies_gain_volume_and_is_stable() {
        let mut p = RxProcessor::new(R);
        let s = RxSettings { agc: AgcMode::Off, volume_pct: 100.0, rf_gain_db: 6.0, ..Default::default() };
        let mut x = tone(1000.0, 4000, 0.1);
        p.process(&s, Mode::Usb, &mut x);
        // Passband 300..2700 passes 1 kHz; +6 dB is ~x2.
        assert!((rms(&x) / (0.1 / 2f64.sqrt()) - 2.0).abs() < 0.2, "{}", rms(&x));
        let s2 = RxSettings { volume_pct: 0.0, ..s.clone() };
        let mut y = tone(1000.0, 4000, 0.1);
        p.process(&s2, Mode::Usb, &mut y);
        assert!(y.iter().all(|v| *v == 0.0));
    }

    #[test]
    fn processor_all_stages_on_stays_finite() {
        let mut p = RxProcessor::new(R);
        let s = RxSettings {
            noise_blanker: true,
            noise_reduction: true,
            auto_notch: true,
            notch_hz: Some(1200.0),
            ..Default::default()
        };
        let mut x = tone(900.0, 8000, 0.3);
        p.process(&s, Mode::Lsb, &mut x);
        assert!(x.iter().all(|v| v.is_finite() && v.abs() <= 1.0));
    }
}
