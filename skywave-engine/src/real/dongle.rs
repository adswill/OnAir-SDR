// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! RTL2832U / R820T style dongle front-end: turns an ideal complex baseband
//! stream (full scale = 1.0 per I and Q component) into what an RTL-SDR
//! look-alike would deliver over rtl_tcp.
//!
//! * [`DongleModel`] - static imperfections: DC offset (in 8-bit ADC counts),
//!   IQ gain/phase imbalance, ADC bits, noise figure, tuner gain table,
//!   direct-sampling flag, band-edge roll-off. `Default` is an RTL-SDR v3 like
//!   unit, [`direct_sampling_v3`] is its HF Q-branch mode.
//! * [`Frontend`] - `new(model, rate_hz, seed)`, `set_gain_db` (snaps to the
//!   nearest R820T step, [`R820T_GAIN_STEPS_DB`]), `process` (in place),
//!   `to_u8` (rtl_tcp bytes), `gain_db`, `group_delay_samples`.
//! * [`image_rejection_db`], [`quantisation_snr_db`], [`overload_headroom_db`],
//!   [`soft_limit`], [`alias_frequency_hz`] - closed-form helpers.
//!
//! # Signal chain in `process`
//! 1. Input-referred thermal noise (sigma = `10^((NF - 130)/20)` of full scale
//!    per component; a modelling choice, negligible next to 8-bit quantisation
//!    unless NF is made large).
//! 2. Tuner gain (nearest R820T step; none in direct sampling).
//! 3. IQ imbalance: I unchanged, `Q' = g (Q cos(phi) + I sin(phi))`.
//! 4. Anti-alias / band-edge roll-off: linear-phase FIR (see below).
//! 5. DC offsets (counts / 127.5), added after the filter as the spike is
//!    generated in the ADC/baseband, so it is not filtered or amplified.
//! 6. Soft overload: per component, linear up to 80 % of full scale, then
//!    `0.8 + 0.2 tanh((|x| - 0.8) / 0.2)` (smooth, slope 1 at the knee, 1.0
//!    asymptote).
//! 7. ADC: `adc_bits` quantisation, mid-rise levels `(code - h)/h` with
//!    `h = (2^bits - 1)/2` (so 8 bits maps exactly onto `to_u8`), with light
//!    rectangular dither of +-0.15 LSB from the seeded [`Rng`].
//!
//! # Image rejection
//! A complex tone `e^{jwt}` through the imbalance becomes
//! `K1 e^{jwt} + K2 e^{-jwt}` with `K1 = (1 + g e^{j phi})/2` and
//! `K2 = (1 - g e^{-j phi})/2`, so the image sits at the mirror frequency and
//! `IRR = |K1|^2 / |K2|^2 = (1 + g^2 + 2 g cos phi) / (1 + g^2 - 2 g cos phi)`
//! with `g = 10^(gain_db/20)`. For the default 0.3 dB / 2 degrees this is
//! about 32 dB (not 40+); the image power is dominated by the phase term.
//!
//! # Roll-off method
//! Target magnitude `H(f) = 10^(-A (f/0.45)^2 / 20)` with `f` in cycles per
//! sample (|f| <= 0.5) and `A = edge_rolloff_db_at_edge`, so `A` dB down at
//! +-0.45 fs and about `1.23 A` dB at the Nyquist edge, exactly 0 dB at DC.
//! The 33-tap (2*16+1) symmetric FIR is the numerically integrated inverse
//! transform of `H`, Hann windowed and normalised to unity DC gain. It is
//! linear phase with a fixed delay of 16 samples (the output of the first
//! `process` call starts with filter warm-up from zero history; state is kept
//! across calls so block boundaries are seamless). With `A = 0` the filter
//! is a single unit tap (no delay).
//!
//! # Direct sampling (HF Q-branch)
//! The tuner is bypassed and the ADC samples the antenna directly at 28.8 MHz.
//! Only the real part of the input is used; it appears on Q while I carries
//! just the idle level (the I ADC is unused). There is no gain table, no IQ
//! imbalance (only one branch) and the noise is the ADC alone
//! (`noise_figure_db` is very low); `adc_bits = 12` represents the effective
//! resolution after the 28.8 MS/s to output-rate decimation processing gain
//! (about 10 log10(28.8/2.4) = 10.8 dB, roughly 1.8 extra bits, plus
//! averaging, quoted as "12-bit-like"). Because there is no tuner/IF filter,
//! anything above 14.4 MHz (the Nyquist of the 28.8 MHz ADC) aliases
//! undiminished: a signal at `f` shows up at `|28.8 MHz - f|` folded into
//! 0..14.4 MHz, so strong 15-30 MHz broadcast and CB/10 m signals appear as
//! strong images inside the HF band. [`alias_frequency_hz`] gives the fold.

use crate::cplx::C;
use crate::rng::Rng;

/// R820T tuner gain table in dB (as exposed by rtl_tcp).
pub static R820T_GAIN_STEPS_DB: [f64; 29] = [
    0.0, 0.9, 1.4, 2.7, 3.7, 7.7, 8.7, 12.5, 14.4, 15.7, 16.6, 19.7, 20.7, 22.9, 25.4, 28.0, 29.7,
    32.8, 33.8, 36.4, 37.2, 38.6, 40.2, 42.1, 43.4, 43.9, 44.5, 48.0, 49.6,
];

/// ADC sample rate in direct-sampling mode.
pub const DIRECT_SAMPLING_ADC_RATE_HZ: f64 = 28.8e6;

/// Maximum sample rate the RTL2832U delivers reliably.
pub const MAX_RATE_HZ: f64 = 3.2e6;

/// Level (fraction of full scale) above which the front-end compresses.
pub const OVERLOAD_KNEE: f64 = 0.8;

const DITHER_LSB: f64 = 0.3;
const FIR_HALF: usize = 16;
const COUNT_PER_FS: f64 = 127.5;

/// Static imperfections of one dongle.
#[derive(Clone, Debug, PartialEq)]
pub struct DongleModel {
    /// DC offset on I in 8-bit counts (1 count = 1/127.5 of full scale).
    pub dc_offset_i: f64,
    /// DC offset on Q in 8-bit counts.
    pub dc_offset_q: f64,
    /// Q-versus-I gain imbalance in dB.
    pub iq_gain_imbalance_db: f64,
    /// Quadrature phase error in degrees.
    pub iq_phase_error_deg: f64,
    /// ADC resolution in bits (clamped to 1..=16).
    pub adc_bits: u8,
    /// Noise figure in dB, sets the input-referred noise floor.
    pub noise_figure_db: f64,
    /// Selectable tuner gains in dB; empty means no gain control.
    pub gain_steps_db: &'static [f64],
    /// HF direct-sampling mode (Q branch, no tuner).
    pub direct_sampling: bool,
    /// Anti-alias roll-off in dB at +-0.45 fs.
    pub edge_rolloff_db_at_edge: f64,
}

impl Default for DongleModel {
    /// RTL-SDR v3 like: ~1.5 count DC, 0.3 dB / 2 deg imbalance, 8 bits,
    /// tuner on, 3 dB down at +-0.45 fs.
    fn default() -> Self {
        DongleModel {
            dc_offset_i: 1.5,
            dc_offset_q: 1.5,
            iq_gain_imbalance_db: 0.3,
            iq_phase_error_deg: 2.0,
            adc_bits: 8,
            noise_figure_db: 5.0,
            gain_steps_db: &R820T_GAIN_STEPS_DB,
            direct_sampling: false,
            edge_rolloff_db_at_edge: 3.0,
        }
    }
}

/// RTL-SDR v3 in HF direct-sampling (Q branch) mode. See the module docs:
/// no gain steps, no IQ imbalance, ADC-only noise, 12-bit-like effective
/// resolution, and strong aliasing of 14.4..28.8 MHz energy (a 28.8 MHz
/// alias image of everything above Nyquist) because there is no tuner filter.
pub fn direct_sampling_v3() -> DongleModel {
    DongleModel {
        dc_offset_i: 0.0,
        dc_offset_q: 1.5,
        iq_gain_imbalance_db: 0.0,
        iq_phase_error_deg: 0.0,
        adc_bits: 12,
        noise_figure_db: -20.0,
        gain_steps_db: &[],
        direct_sampling: true,
        edge_rolloff_db_at_edge: 3.0,
    }
}

/// Frequency at which a real input at `f_hz` appears when sampled at 28.8 MHz
/// (folded into 0..14.4 MHz).
pub fn alias_frequency_hz(f_hz: f64) -> f64 {
    let f = f_hz.abs().rem_euclid(DIRECT_SAMPLING_ADC_RATE_HZ);
    if f > DIRECT_SAMPLING_ADC_RATE_HZ / 2.0 {
        DIRECT_SAMPLING_ADC_RATE_HZ - f
    } else {
        f
    }
}

/// Image rejection ratio in dB:
/// `10 log10((1 + g^2 + 2 g cos phi) / (1 + g^2 - 2 g cos phi))`,
/// `g = 10^(gain_db/20)`. Infinite for a perfect pair.
pub fn image_rejection_db(gain_db: f64, phase_deg: f64) -> f64 {
    let g = 10f64.powf(gain_db / 20.0);
    let c = phase_deg.to_radians().cos();
    let num = 1.0 + g * g + 2.0 * g * c;
    let den = 1.0 + g * g - 2.0 * g * c;
    10.0 * (num / den).log10()
}

/// Ideal quantisation SNR of a full-scale sine, `6.02 N + 1.76` dB.
pub fn quantisation_snr_db(bits: u8) -> f64 {
    6.02 * bits as f64 + 1.76
}

/// Margin in dB between `level_dbfs` and the compression knee (80 % of full
/// scale = -1.94 dBFS). Negative means the front-end is overloaded.
pub fn overload_headroom_db(level_dbfs: f64) -> f64 {
    20.0 * OVERLOAD_KNEE.log10() - level_dbfs
}

/// Soft overload characteristic for one I or Q component (full scale 1.0).
pub fn soft_limit(x: f64) -> f64 {
    let a = x.abs();
    if a <= OVERLOAD_KNEE {
        x
    } else {
        let room = 1.0 - OVERLOAD_KNEE;
        x.signum() * (OVERLOAD_KNEE + room * ((a - OVERLOAD_KNEE) / room).tanh())
    }
}

fn design_rolloff_taps(edge_db: f64) -> Vec<f64> {
    if edge_db.abs() < 1e-9 {
        return vec![1.0];
    }
    let m = FIR_HALF as i64;
    let steps = 2048usize;
    let mut taps = Vec::with_capacity(2 * FIR_HALF + 1);
    for n in -m..=m {
        let mut acc = 0.0;
        for j in 0..steps {
            let f = -0.5 + (j as f64 + 0.5) / steps as f64;
            let h = 10f64.powf(-edge_db * (f / 0.45) * (f / 0.45) / 20.0);
            acc += h * (std::f64::consts::TAU * f * n as f64).cos();
        }
        let w = 0.5 + 0.5 * (std::f64::consts::PI * n as f64 / (m as f64 + 1.0)).cos();
        taps.push(acc / steps as f64 * w);
    }
    let sum: f64 = taps.iter().sum();
    for t in taps.iter_mut() {
        *t /= sum;
    }
    taps
}

/// The dongle front-end (stateful: filter history, RNG, gain setting).
pub struct Frontend {
    model: DongleModel,
    rate_hz: f64,
    gain_db: f64,
    taps: Vec<f64>,
    hist: Vec<C>,
    rng: Rng,
    /// Separate stream for ADC dither so the noise stream consumption does
    /// not depend on how the input is split into blocks.
    dither_rng: Rng,
}

impl Frontend {
    /// New front-end at `rate_hz` (informational; capped at 3.2 MS/s by the
    /// hardware) with a deterministic noise/dither stream from `seed`.
    pub fn new(model: DongleModel, rate_hz: f64, seed: u64) -> Frontend {
        let mut model = model;
        model.adc_bits = model.adc_bits.clamp(1, 16);
        let taps = design_rolloff_taps(model.edge_rolloff_db_at_edge);
        let hist = vec![C::ZERO; taps.len() - 1];
        Frontend {
            model,
            rate_hz: rate_hz.min(MAX_RATE_HZ),
            gain_db: 0.0,
            taps,
            hist,
            rng: Rng::new(seed),
            dither_rng: Rng::new(seed ^ 0xD17E_4D17_E4D1_7E4D),
        }
    }

    /// Sample rate in Hz after the 3.2 MS/s cap.
    pub fn rate_hz(&self) -> f64 {
        self.rate_hz
    }

    /// Currently selected tuner gain in dB.
    pub fn gain_db(&self) -> f64 {
        self.gain_db
    }

    /// Fixed filter delay in samples.
    pub fn group_delay_samples(&self) -> usize {
        (self.taps.len() - 1) / 2
    }

    /// Select the nearest tuner gain step (ties go to the lower step). No-op
    /// when the model has no gain table (direct sampling).
    pub fn set_gain_db(&mut self, db: f64) {
        let steps = self.model.gain_steps_db;
        if steps.is_empty() {
            return;
        }
        let mut best = steps[0];
        for &s in steps.iter() {
            if (s - db).abs() < (best - db).abs() {
                best = s;
            }
        }
        self.gain_db = best;
    }

    /// Run the whole chain in place on a block of complex samples.
    pub fn process(&mut self, iq: &mut [C]) {
        let n = iq.len();
        if n == 0 {
            return;
        }
        let sigma = 10f64.powf((self.model.noise_figure_db - 130.0) / 20.0);
        let gain_lin = 10f64.powf(self.gain_db / 20.0);
        let g_q = 10f64.powf(self.model.iq_gain_imbalance_db / 20.0);
        let phi = self.model.iq_phase_error_deg.to_radians();
        let (sp, cp) = phi.sin_cos();
        let direct = self.model.direct_sampling;

        // Stage 1..3: noise, gain, imbalance (history prepended for the FIR).
        let mut ext: Vec<C> = Vec::with_capacity(self.hist.len() + n);
        ext.extend_from_slice(&self.hist);
        for s in iq.iter() {
            let (na, nb) = self.rng.gaussian_pair();
            let re = (s.re + sigma * na) * gain_lin;
            let im = (s.im + sigma * nb) * gain_lin;
            if direct {
                ext.push(C::new(0.0, re));
            } else {
                ext.push(C::new(re, g_q * (im * cp + re * sp)));
            }
        }

        // Stage 4..7 per output sample.
        let l = self.taps.len();
        let bits = self.model.adc_bits as u32;
        let levels = (1u64 << bits) as f64;
        let half = (levels - 1.0) / 2.0;
        let dc_i = self.model.dc_offset_i / COUNT_PER_FS;
        let dc_q = self.model.dc_offset_q / COUNT_PER_FS;
        for k in 0..n {
            let cur = l - 1 + k;
            let (mut re, mut im) = (0.0, 0.0);
            if l == 1 {
                re = ext[cur].re;
                im = ext[cur].im;
            } else {
                for (t, &h) in self.taps.iter().enumerate() {
                    let e = ext[cur - t];
                    re += h * e.re;
                    im += h * e.im;
                }
            }
            re = soft_limit(re + dc_i);
            im = soft_limit(im + dc_q);
            let di = (self.dither_rng.uniform() - 0.5) * DITHER_LSB;
            let dq = (self.dither_rng.uniform() - 0.5) * DITHER_LSB;
            iq[k] = C::new(quantise(re, half, levels, di), quantise(im, half, levels, dq));
        }

        let start = ext.len() - (l - 1);
        self.hist = ext[start..].to_vec();
    }

    /// rtl_tcp byte conversion: interleaved I, Q as `127.5 + 127.5 x`,
    /// rounded and clipped to 0..=255. Writes `min(iq.len(), out.len() / 2)`
    /// pairs.
    pub fn to_u8(&self, iq: &[C], out: &mut [u8]) {
        for (s, o) in iq.iter().zip(out.chunks_exact_mut(2)) {
            o[0] = byte(s.re);
            o[1] = byte(s.im);
        }
    }
}

fn quantise(x: f64, half: f64, levels: f64, dither: f64) -> f64 {
    let code = (half + half * x + 0.5 + dither).floor().clamp(0.0, levels - 1.0);
    (code - half) / half
}

fn byte(x: f64) -> u8 {
    (127.5 + 127.5 * x + 0.5).floor().clamp(0.0, 255.0) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clean() -> DongleModel {
        DongleModel {
            dc_offset_i: 0.0,
            dc_offset_q: 0.0,
            iq_gain_imbalance_db: 0.0,
            iq_phase_error_deg: 0.0,
            adc_bits: 8,
            noise_figure_db: 5.0,
            gain_steps_db: &R820T_GAIN_STEPS_DB,
            direct_sampling: false,
            edge_rolloff_db_at_edge: 0.0,
        }
    }

    fn tone(n: usize, f: f64, amp: f64) -> Vec<C> {
        (0..n)
            .map(|i| C::cis(std::f64::consts::TAU * f * i as f64) * amp)
            .collect()
    }

    fn dft_bin(x: &[C], k: usize) -> C {
        let n = x.len();
        let mut acc = C::ZERO;
        for (i, s) in x.iter().enumerate() {
            let ph = -std::f64::consts::TAU * ((k * i) % n) as f64 / n as f64;
            acc += *s * C::cis(ph);
        }
        acc
    }

    #[test]
    fn image_rejection_matches_formula() {
        let r = image_rejection_db(0.3, 2.0);
        let g = 10f64.powf(0.3 / 20.0);
        let c = 2f64.to_radians().cos();
        let expect = 10.0 * ((1.0 + g * g + 2.0 * g * c) / (1.0 + g * g - 2.0 * g * c)).log10();
        assert!((r - expect).abs() < 1.0, "{r} vs {expect}");
        assert!((r - 32.2).abs() < 0.5, "{r}");
        assert!(image_rejection_db(0.0, 0.0).is_infinite());
        assert!(image_rejection_db(0.1, 1.0) > image_rejection_db(0.3, 2.0));
    }

    #[test]
    fn tone_image_at_mirror_frequency() {
        let mut m = DongleModel::default();
        m.dc_offset_i = 0.0;
        m.dc_offset_q = 0.0;
        m.edge_rolloff_db_at_edge = 0.0;
        // A high noise figure supplies thermal noise that acts as dither so the
        // quantisation error of the periodic tone is white, not harmonic.
        m.noise_figure_db = 90.0;
        let mut fe = Frontend::new(m, 2.4e6, 5);
        let n = 1024;
        let mut x = tone(n, 0.125, 0.5);
        fe.process(&mut x);
        let main = dft_bin(&x, n / 8).norm_sqr().sqrt();
        let image = dft_bin(&x, n - n / 8).norm_sqr().sqrt();
        let measured = 20.0 * (image / main).log10();
        let predicted = -image_rejection_db(0.3, 2.0);
        assert!((measured - predicted).abs() < 1.0, "{measured} vs {predicted}");
    }

    #[test]
    fn dc_offset_at_bin_zero() {
        let mut m = clean();
        m.dc_offset_i = 1.5;
        m.dc_offset_q = -1.5;
        let mut fe = Frontend::new(m, 2.4e6, 1);
        let n = 256;
        let mut x = vec![C::ZERO; n];
        fe.process(&mut x);
        let d = dft_bin(&x, 0);
        let want = n as f64 * 1.5 / 127.5;
        assert!((d.re - want).abs() < 0.05 * want, "{} vs {want}", d.re);
        assert!((d.im + want).abs() < 0.05 * want, "{} vs -{want}", d.im);
        // Any other bin is empty for a constant output.
        assert!(dft_bin(&x, 17).norm_sqr().sqrt() < 1e-6);
    }

    #[test]
    fn quantisation_snr_near_theory() {
        let mut fe = Frontend::new(clean(), 2.4e6, 9);
        let n = 8192;
        let input = tone(n, 0.0371, 0.8);
        let mut out = input.clone();
        fe.process(&mut out);
        let sig: f64 = input.iter().map(|c| c.norm_sqr()).sum();
        let err: f64 = input
            .iter()
            .zip(out.iter())
            .map(|(a, b)| C::new(a.re - b.re, a.im - b.im).norm_sqr())
            .sum();
        let snr = 10.0 * (sig / err).log10();
        assert!((snr - quantisation_snr_db(8)).abs() < 3.0, "snr {snr}");
    }

    #[test]
    fn gain_snaps_to_nearest() {
        let mut fe = Frontend::new(DongleModel::default(), 2.4e6, 1);
        for (ask, want) in [
            (0.5, 0.9),
            (2.0, 1.4),
            (-5.0, 0.0),
            (47.0, 48.0),
            (100.0, 49.6),
            (20.7, 20.7),
        ] {
            fe.set_gain_db(ask);
            assert_eq!(fe.gain_db(), want, "ask {ask}");
        }
        let mut fd = Frontend::new(direct_sampling_v3(), 2.4e6, 1);
        fd.set_gain_db(30.0);
        assert_eq!(fd.gain_db(), 0.0);
    }

    #[test]
    fn gain_scales_signal() {
        let mut fe = Frontend::new(clean(), 2.4e6, 3);
        fe.set_gain_db(20.7);
        let mut x = vec![C::new(0.05, 0.0); 16];
        fe.process(&mut x);
        let want = 0.05 * 10f64.powf(20.7 / 20.0);
        for s in &x {
            assert!((s.re - want).abs() < 0.01, "{} vs {want}", s.re);
        }
    }

    #[test]
    fn soft_limit_compresses_peaks_only() {
        for &x in &[0.0, 0.01, 0.1, 0.5, 0.79, -0.3, -0.8] {
            assert!((soft_limit(x) - x).abs() <= 0.02 * x.abs().max(1e-12), "{x}");
        }
        for &x in &[0.9, 1.0, 1.5, 3.0, 20.0] {
            let y = soft_limit(x);
            assert!(y < x && y > OVERLOAD_KNEE && y <= 1.0, "{x} -> {y}");
            assert_eq!(soft_limit(-x), -y);
        }
        assert!(soft_limit(2.0) > soft_limit(1.0));
        let mut fe = Frontend::new(clean(), 2.4e6, 2);
        let mut x = vec![C::new(2.0, -2.0); 8];
        fe.process(&mut x);
        assert!(x.iter().all(|s| s.re <= 1.0 && s.im >= -1.0 && s.re > 0.9));
    }

    #[test]
    fn headroom_and_snr_helpers() {
        assert!((quantisation_snr_db(8) - 49.92).abs() < 0.01);
        assert!((overload_headroom_db(-20.0) - 18.06).abs() < 0.01);
        assert!(overload_headroom_db(-1.0) < 0.0);
    }

    #[test]
    fn rolloff_at_band_edge() {
        let mut m = clean();
        m.edge_rolloff_db_at_edge = 3.0;
        let level = |f: f64| {
            let mut fe = Frontend::new(m.clone(), 2.4e6, 4);
            let mut x = tone(1024, f, 0.5);
            fe.process(&mut x);
            let p: f64 = x[64..].iter().map(|c| c.norm_sqr()).sum::<f64>() / (x.len() - 64) as f64;
            10.0 * (p / 0.25).log10()
        };
        let edge = level(0.45);
        assert!((edge + 3.0).abs() < 1.0, "edge {edge}");
        assert!(level(0.05).abs() < 0.5);
        assert!(Frontend::new(m, 2.4e6, 4).group_delay_samples() == FIR_HALF);
    }

    #[test]
    fn to_u8_clamps() {
        let fe = Frontend::new(clean(), 2.4e6, 1);
        let iq = [
            C::new(0.0, 1.0),
            C::new(-1.0, 2.0),
            C::new(-5.0, 0.5),
            C::new(1.0, -0.99),
        ];
        let mut out = [0u8; 8];
        fe.to_u8(&iq, &mut out);
        assert_eq!(out, [128, 255, 0, 255, 0, 191, 255, 1]);
    }

    #[test]
    fn quantised_output_round_trips_through_bytes() {
        let mut fe = Frontend::new(clean(), 2.4e6, 6);
        let mut x = tone(64, 0.0371, 0.6);
        fe.process(&mut x);
        let mut out = vec![0u8; 128];
        fe.to_u8(&x, &mut out);
        for (s, o) in x.iter().zip(out.chunks(2)) {
            assert!(((o[0] as f64 - 127.5) / 127.5 - s.re).abs() < 1e-9);
            assert!(((o[1] as f64 - 127.5) / 127.5 - s.im).abs() < 1e-9);
        }
    }

    #[test]
    fn deterministic_with_seed() {
        let input = tone(1000, 0.0371, 0.6);
        let run = |seed: u64| {
            let mut fe = Frontend::new(DongleModel::default(), 2.4e6, seed);
            fe.set_gain_db(20.7);
            let mut x = input.clone();
            fe.process(&mut x[..400]);
            fe.process(&mut x[400..]);
            x
        };
        assert_eq!(run(42), run(42));
        assert_ne!(run(42), run(43));
    }

    #[test]
    fn block_boundaries_are_seamless() {
        let input = tone(300, 0.2, 0.3);
        let m = DongleModel::default();
        let mut a = input.clone();
        Frontend::new(m.clone(), 2.4e6, 8).process(&mut a);
        let mut b = input.clone();
        let mut fe = Frontend::new(m, 2.4e6, 8);
        fe.process(&mut b[..100]);
        fe.process(&mut b[100..]);
        // Noise and dither come from separate streams, each consumed once per
        // sample, so block splits cannot change the output.
        assert_eq!(a, b);
    }

    #[test]
    fn direct_sampling_uses_q_branch() {
        let mut fe = Frontend::new(direct_sampling_v3(), 2.4e6, 7);
        let mut x = vec![C::new(0.3, 0.9); 64];
        fe.process(&mut x);
        // Skip the filter warm-up.
        for s in &x[40..] {
            assert!(s.re.abs() < 0.005, "I {}", s.re);
            assert!((s.im - 0.3).abs() < 0.02, "Q {}", s.im);
        }
    }

    #[test]
    fn alias_folding() {
        assert!((alias_frequency_hz(5e6) - 5e6).abs() < 1.0);
        assert!((alias_frequency_hz(20e6) - 8.8e6).abs() < 1.0);
        assert!(alias_frequency_hz(28.8e6) < 1.0);
        assert!((alias_frequency_hz(30e6) - 1.2e6).abs() < 1.0);
    }
}
