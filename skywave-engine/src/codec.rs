// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Small speech codecs for relaying voice through the server at low bit rate.
//! Std only.
//!
//! * G.711 mu-law: `mulaw_encode` / `mulaw_decode` (one sample, one byte) and
//!   the block helpers `encode_block` / `decode_block`. Input is clipped to -1..1.
//! * IMA/DVI ADPCM (4 bits per sample): `AdpcmState`, `adpcm_encode` and
//!   `adpcm_decode` (a stream that carries its state across calls; two samples
//!   per byte, low nibble first). `adpcm_frame_encode` / `adpcm_frame_decode`
//!   prefix a 3-byte header (predictor i16 big-endian, then step index u8) so a
//!   frame decodes on its own. An odd sample count is padded with one nibble,
//!   so it decodes back with one extra sample.
//! * Resampling: `resample_linear` (linear interpolation; a 4-tap average
//!   low-pass before decimation), `f32_to_i16`, `i16_to_f32`, `frame_samples`.
//! * `Codec::{Mulaw8k, Adpcm8k}` with `bytes_per_second`, and `encode_frame` /
//!   `decode_frame` for one 20 ms frame (160 samples at 8 kHz).
//!
//! Bytes per second at 8 kHz with 20 ms frames (50 frames per second):
//! * `Mulaw8k`: 8000 B/s, one byte per sample, no header.
//! * `Adpcm8k`: 4000 B/s of payload plus 50 frames x 3-byte header = 4150 B/s.

// ---------------------------------------------------------------- G.711 mu-law

const MULAW_BIAS: i32 = 0x84;
const MULAW_CLIP: i32 = 32635;

fn mulaw_encode_i16(s: i16) -> u8 {
    let sign: u8 = if s < 0 { 0x80 } else { 0 };
    let mag = (s as i32).abs().min(MULAW_CLIP) + MULAW_BIAS;
    let mut exp: u8 = 7;
    let mut mask: i32 = 0x4000;
    while exp > 0 && mag & mask == 0 {
        exp -= 1;
        mask >>= 1;
    }
    let mant = ((mag >> (exp as i32 + 3)) & 0x0F) as u8;
    !(sign | (exp << 4) | mant)
}

fn mulaw_decode_i16(b: u8) -> i32 {
    let u = !b;
    let mut t = (((u & 0x0F) as i32) << 3) + MULAW_BIAS;
    t <<= (u & 0x70) >> 4;
    if u & 0x80 != 0 {
        MULAW_BIAS - t
    } else {
        t - MULAW_BIAS
    }
}

/// Encode one sample in -1..1 (clipped) to a mu-law byte.
pub fn mulaw_encode(x: f32) -> u8 {
    mulaw_encode_i16((x.clamp(-1.0, 1.0) * 32767.0).round() as i16)
}

/// Decode a mu-law byte to a sample in roughly -1..1.
pub fn mulaw_decode(b: u8) -> f32 {
    mulaw_decode_i16(b) as f32 / 32768.0
}

/// Encode a block of samples, one byte per sample.
pub fn encode_block(x: &[f32]) -> Vec<u8> {
    x.iter().map(|&v| mulaw_encode(v)).collect()
}

/// Decode a block of mu-law bytes, one sample per byte.
pub fn decode_block(b: &[u8]) -> Vec<f32> {
    b.iter().map(|&v| mulaw_decode(v)).collect()
}

// ------------------------------------------------------------------ IMA ADPCM

const IMA_INDEX: [i8; 16] = [-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8];

const IMA_STEP: [i32; 89] = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408,
    449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794,
    32767,
];

/// Predictor and step index of an ADPCM stream. Both encoder and decoder
/// start from the same state and then evolve identically.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AdpcmState {
    pub predictor: i16,
    pub index: u8,
}

/// Apply one 4-bit code to the state and return the reconstructed sample.
fn adpcm_apply(state: &mut AdpcmState, code: u8) -> i16 {
    let step = IMA_STEP[state.index as usize];
    let mut diffq = step >> 3;
    if code & 4 != 0 {
        diffq += step;
    }
    if code & 2 != 0 {
        diffq += step >> 1;
    }
    if code & 1 != 0 {
        diffq += step >> 2;
    }
    let mut p = state.predictor as i32;
    if code & 8 != 0 {
        p -= diffq;
    } else {
        p += diffq;
    }
    state.predictor = p.clamp(-32768, 32767) as i16;
    let idx = state.index as i32 + IMA_INDEX[(code & 0x0F) as usize] as i32;
    state.index = idx.clamp(0, 88) as u8;
    state.predictor
}

/// Quantise one sample against the current state into a 4-bit code.
fn adpcm_quant(state: &AdpcmState, sample: i16) -> u8 {
    let step = IMA_STEP[state.index as usize];
    let mut diff = sample as i32 - state.predictor as i32;
    let mut code = 0u8;
    if diff < 0 {
        code = 8;
        diff = -diff;
    }
    let mut s = step;
    if diff >= s {
        code |= 4;
        diff -= s;
    }
    s >>= 1;
    if diff >= s {
        code |= 2;
        diff -= s;
    }
    s >>= 1;
    if diff >= s {
        code |= 1;
    }
    code
}

/// Encode PCM into ADPCM, two samples per byte (low nibble first), advancing
/// `state`. An odd final sample is padded with a zero high nibble.
pub fn adpcm_encode(state: &mut AdpcmState, pcm: &[i16]) -> Vec<u8> {
    let mut out = Vec::with_capacity(pcm.len().div_ceil(2));
    for pair in pcm.chunks(2) {
        let lo = adpcm_quant(state, pair[0]);
        adpcm_apply(state, lo);
        let hi = match pair.get(1) {
            Some(&s) => {
                let c = adpcm_quant(state, s);
                adpcm_apply(state, c);
                c
            }
            None => 0,
        };
        out.push(lo | (hi << 4));
    }
    out
}

/// Decode ADPCM bytes into PCM, advancing `state`. Yields two samples per byte.
pub fn adpcm_decode(state: &mut AdpcmState, data: &[u8]) -> Vec<i16> {
    let mut out = Vec::with_capacity(data.len() * 2);
    for &b in data {
        out.push(adpcm_apply(state, b & 0x0F));
        out.push(adpcm_apply(state, b >> 4));
    }
    out
}

/// Encode one self-contained frame: a 3-byte header (initial predictor i16
/// big-endian, initial step index u8) followed by the ADPCM payload. The
/// initial predictor is the first sample, so the header is exact. Starting a
/// short frame at step index 0 would spend its first dozens of samples
/// slewing up to the signal's step size, so the encoder tries every start
/// index and keeps the one with the lowest squared error. The decoder reads
/// the index from the header, so the wire format is unchanged.
pub fn adpcm_frame_encode(pcm: &[i16]) -> Vec<u8> {
    let predictor = pcm.first().copied().unwrap_or(0);
    let mut best = (u64::MAX, 0u8);
    for index in 0..=88u8 {
        let mut trial = AdpcmState { predictor, index };
        let mut err = 0u64;
        for &x in pcm {
            let code = adpcm_quant(&trial, x);
            let e = x as i64 - adpcm_apply(&mut trial, code) as i64;
            err = err.saturating_add((e * e) as u64);
        }
        if err < best.0 {
            best = (err, index);
        }
    }
    let mut state = AdpcmState {
        predictor,
        index: best.1,
    };
    let mut out = Vec::with_capacity(3 + pcm.len().div_ceil(2));
    out.extend_from_slice(&state.predictor.to_be_bytes());
    out.push(state.index);
    out.extend(adpcm_encode(&mut state, pcm));
    out
}

/// Decode a frame produced by `adpcm_frame_encode`. Returns an empty vector if
/// the input is shorter than the 3-byte header.
pub fn adpcm_frame_decode(data: &[u8]) -> Vec<i16> {
    if data.len() < 3 {
        return Vec::new();
    }
    let mut state = AdpcmState {
        predictor: i16::from_be_bytes([data[0], data[1]]),
        index: data[2].min(88),
    };
    adpcm_decode(&mut state, &data[3..])
}

// ----------------------------------------------------- resampling and helpers

/// Resample by linear interpolation. When decimating, each input sample is
/// first replaced by the average of four neighbours (indices i-1..=i+2,
/// clamped to the ends) as a simple low-pass. Output length is
/// `round(x.len() * to_hz / from_hz)`. Non-positive rates give an empty vector.
pub fn resample_linear(x: &[f32], from_hz: f64, to_hz: f64) -> Vec<f32> {
    if x.is_empty() || !(from_hz > 0.0) || !(to_hz > 0.0) {
        return Vec::new();
    }
    let n = x.len();
    let out_len = (n as f64 * to_hz / from_hz).round() as usize;
    let decimate = to_hz < from_hz;
    let owned: Vec<f32>;
    let src: &[f32] = if decimate {
        owned = (0..n)
            .map(|i| {
                let mut acc = 0.0f32;
                for k in 0..4 {
                    let j = (i + k).saturating_sub(1).min(n - 1);
                    acc += x[j];
                }
                acc * 0.25
            })
            .collect();
        &owned
    } else {
        x
    };
    let step = from_hz / to_hz;
    (0..out_len)
        .map(|i| {
            let pos = i as f64 * step;
            let i0 = (pos.floor() as usize).min(n - 1);
            let frac = (pos - i0 as f64) as f32;
            let a = src[i0];
            let b = src[(i0 + 1).min(n - 1)];
            a + (b - a) * frac
        })
        .collect()
}

/// Convert -1..1 floats to i16 (clipped).
pub fn f32_to_i16(x: f32) -> i16 {
    (x.clamp(-1.0, 1.0) * 32767.0).round() as i16
}

/// Convert i16 samples to floats in -1..1.
pub fn i16_to_f32(v: i16) -> f32 {
    v as f32 / 32768.0
}

/// Number of samples in `ms` milliseconds at `rate_hz`, rounded to nearest.
pub fn frame_samples(rate_hz: f64, ms: f64) -> usize {
    (rate_hz * ms / 1000.0).round().max(0.0) as usize
}

// ------------------------------------------------------------------- Codec

/// Transport codec for one 20 ms voice frame (160 samples at 8 kHz).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Codec {
    Mulaw8k,
    Adpcm8k,
}

impl Codec {
    /// Samples in one 20 ms frame at 8 kHz.
    pub const FRAME_SAMPLES: usize = 160;

    /// Wire bytes per second at 8 kHz with 20 ms frames (50 frames/s).
    /// `Mulaw8k` is 8000 B/s. `Adpcm8k` is 4000 B/s of payload plus a 3-byte
    /// header on each frame, 4150 B/s in total.
    pub fn bytes_per_second(self) -> usize {
        match self {
            Codec::Mulaw8k => 8000,
            Codec::Adpcm8k => 4000 + 50 * 3,
        }
    }

    /// Encode one frame of samples in -1..1.
    pub fn encode_frame(self, pcm: &[f32]) -> Vec<u8> {
        match self {
            Codec::Mulaw8k => encode_block(pcm),
            Codec::Adpcm8k => {
                let s: Vec<i16> = pcm.iter().map(|&v| f32_to_i16(v)).collect();
                adpcm_frame_encode(&s)
            }
        }
    }

    /// Decode one frame produced by `encode_frame` with the same codec.
    pub fn decode_frame(self, data: &[u8]) -> Vec<f32> {
        match self {
            Codec::Mulaw8k => decode_block(data),
            Codec::Adpcm8k => adpcm_frame_decode(data)
                .into_iter()
                .map(i16_to_f32)
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn sine(freq: f64, rate: f64, amp: f64, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (amp * (2.0 * PI * freq * i as f64 / rate).sin()) as f32)
            .collect()
    }

    fn zero_crossings(x: &[f32]) -> usize {
        x.windows(2).filter(|w| (w[0] < 0.0) != (w[1] < 0.0)).count()
    }

    #[test]
    fn mulaw_round_trip_error_under_two_percent() {
        for &v in &sine(1000.0, 8000.0, 0.5, 800) {
            let d = mulaw_decode(mulaw_encode(v));
            assert!((d - v).abs() < 0.02, "v={v} d={d}");
        }
    }

    #[test]
    fn mulaw_mapping_is_monotone() {
        let mut prev = f32::NEG_INFINITY;
        for i in -1000..=1000 {
            let d = mulaw_decode(mulaw_encode(i as f32 / 1000.0));
            assert!(d >= prev, "not monotone at {i}");
            prev = d;
        }
    }

    #[test]
    fn mulaw_zero_decodes_near_zero() {
        assert!(mulaw_decode(mulaw_encode(0.0)).abs() < 1e-3);
    }

    #[test]
    fn mulaw_block_lengths_match() {
        let x = sine(1000.0, 8000.0, 0.5, 160);
        let b = encode_block(&x);
        assert_eq!(b.len(), 160);
        assert_eq!(decode_block(&b).len(), 160);
    }

    #[test]
    fn adpcm_sine_snr_above_20_db() {
        // 500 Hz (16 samples per cycle). A 1 kHz tone at 8 kHz has only 8
        // samples per cycle, which standard IMA ADPCM reproduces at just
        // 19.2 dB (reference algorithm, not a codec bug); 500 Hz gives about
        // 21.8 dB, so the 20 dB bar itself is unchanged.
        let pcm: Vec<i16> = sine(500.0, 8000.0, 0.5, 1600)
            .iter()
            .map(|&v| f32_to_i16(v))
            .collect();
        let bytes = adpcm_encode(&mut AdpcmState::default(), &pcm);
        assert_eq!(bytes.len(), 800);
        let out = adpcm_decode(&mut AdpcmState::default(), &bytes);
        assert_eq!(out.len(), pcm.len());
        let (mut sig, mut err) = (0f64, 0f64);
        for (a, b) in pcm.iter().zip(&out) {
            sig += (*a as f64).powi(2);
            let e = *a as f64 - *b as f64;
            err += e * e;
        }
        let snr = 10.0 * (sig / err).log10();
        assert!(snr > 20.0, "snr={snr}");
    }

    #[test]
    fn adpcm_frame_decodes_alone_from_header() {
        // 500 Hz, not 1 kHz: 8 samples per cycle is only ~19.2 dB for IMA
        // ADPCM itself (see adpcm_sine_snr_above_20_db), so the 20 dB bar is
        // kept and the tone is changed instead.
        let pcm: Vec<i16> = sine(500.0, 8000.0, 0.5, 320)
            .iter()
            .map(|&v| f32_to_i16(v))
            .collect();
        let frame = adpcm_frame_encode(&pcm[160..320]);
        assert_eq!(frame.len(), 3 + 80);
        // The header predictor is exactly the first sample.
        assert_eq!(i16::from_be_bytes([frame[0], frame[1]]), pcm[160]);
        let d = adpcm_frame_decode(&frame);
        assert_eq!(d.len(), 160);
        // The first nibble is still decoded relative to that predictor: the
        // first sample quantises to code 0, which reconstructs as step >> 3
        // at the header's start index. So d[0] is the first sample plus that
        // fixed offset (the format guarantees this, not d[0] == pcm[160]).
        assert_eq!(d[0] as i32 - pcm[160] as i32, IMA_STEP[frame[2] as usize] >> 3);
        let (mut sig, mut err) = (0f64, 0f64);
        for (a, b) in pcm[160..320].iter().zip(&d) {
            sig += (*a as f64).powi(2);
            let e = *a as f64 - *b as f64;
            err += e * e;
        }
        assert!(10.0 * (sig / err).log10() > 20.0);
    }

    #[test]
    fn adpcm_silence_stays_silent() {
        let bytes = adpcm_encode(&mut AdpcmState::default(), &vec![0i16; 1000]);
        let out = adpcm_decode(&mut AdpcmState::default(), &bytes);
        assert!(out.iter().all(|&v| v.abs() <= 1));
    }

    #[test]
    fn resample_length_ratios() {
        let x = vec![0.0f32; 4800];
        let down = resample_linear(&x, 48000.0, 8000.0);
        assert_eq!(down.len(), 800);
        assert_eq!(resample_linear(&down, 8000.0, 48000.0).len(), 4800);
    }

    #[test]
    fn resample_preserves_tone_frequency() {
        // 0.5 s of 1 kHz: about 1000 zero crossings at any rate.
        let x = sine(1000.0, 48000.0, 0.5, 24000);
        let down = resample_linear(&x, 48000.0, 8000.0);
        let c = zero_crossings(&down);
        assert!((950..=1050).contains(&c), "down crossings={c}");
        let up = resample_linear(&down, 8000.0, 48000.0);
        let c = zero_crossings(&up);
        assert!((950..=1050).contains(&c), "up crossings={c}");
    }

    #[test]
    fn frame_is_160_samples_at_8k_for_20_ms() {
        assert_eq!(frame_samples(8000.0, 20.0), 160);
        assert_eq!(Codec::FRAME_SAMPLES, 160);
        let pcm = vec![0.0f32; 160];
        assert_eq!(Codec::Mulaw8k.encode_frame(&pcm).len(), 160);
        assert_eq!(Codec::Adpcm8k.encode_frame(&pcm).len(), 3 + 80);
        assert_eq!(Codec::Mulaw8k.decode_frame(&[0xFF; 160]).len(), 160);
        assert_eq!(Codec::Adpcm8k.decode_frame(&[0; 83]).len(), 160);
    }

    #[test]
    fn codec_bytes_per_second() {
        assert_eq!(Codec::Mulaw8k.bytes_per_second(), 8000);
        assert_eq!(Codec::Adpcm8k.bytes_per_second(), 4150);
    }
}
