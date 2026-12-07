// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! SSTV transmitter: Martin M1 and Scottie S1 (320x256 colour).
//!
//! API SUMMARY
//! - `SstvMode { MartinM1, ScottieS1 }`
//! - `Image { width, height, rgb }` (RGB, 3 bytes per pixel, row-major)
//! - `test_pattern() -> Image` colour bars plus grey gradient, 320x256
//! - `vis_tones(mode) -> Vec<(Hz, ms)>` calibration header and VIS code
//! - `encode_tones(&Image, mode) -> Vec<(Hz, ms)>` full header plus image lines
//!   (input of any size is resampled to 320x256 by nearest neighbour)
//! - `synthesize(&tones, fs, centre_offset_hz, &mut Vec<C>)` continuous-phase
//!   FM to complex baseband. The instantaneous frequency is
//!   `centre_offset_hz + tone_hz`, i.e. audio-frequency-shift-keyed SSB style:
//!   a USB receiver tuned at the carrier (baseband 0 Hz) hears the tone at
//!   its audio frequency, with `centre_offset_hz` normally 0.
//!
//! Timing (public specifications, e.g. Martin/Scottie descriptions by
//! Dayton "SSTV modes" / JL Barber N7CXI "Proposal for SSTV Mode Specifications"):
//! - Martin M1: per line sync 1200 Hz 4.862 ms, porch 1500 Hz 0.572 ms, then
//!   G, B, R each 146.432 ms (320 px) followed by a 0.572 ms 1500 Hz separator.
//!   Line = 446.446 ms, 256 lines = 114.3 s. VIS 44.
//! - Scottie S1: per line separator 1500 Hz 1.5 ms, G 138.24 ms, separator
//!   1.5 ms, B 138.24 ms, sync 1200 Hz 9 ms, porch 1500 Hz 1.5 ms, R 138.24 ms.
//!   Line = 428.23 ms, 256 lines = 109.6 s. VIS 60. (The real first line also
//!   has a leading 9 ms sync; omitted here so there is exactly one sync per
//!   line.)
//! Pixel tones map 0..255 to 1500..2300 Hz.

use crate::cplx::C;

pub const WIDTH: usize = 320;
pub const HEIGHT: usize = 256;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SstvMode {
    MartinM1,
    ScottieS1,
}

#[derive(Clone, Debug)]
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

const SYNC_HZ: f64 = 1200.0;
const PORCH_HZ: f64 = 1500.0;

/// Colour bars (top 3/4) over a horizontal grey gradient (bottom 1/4).
pub fn test_pattern() -> Image {
    let bars: [[u8; 3]; 8] = [
        [255, 255, 255],
        [255, 255, 0],
        [0, 255, 255],
        [0, 255, 0],
        [255, 0, 255],
        [255, 0, 0],
        [0, 0, 255],
        [0, 0, 0],
    ];
    let mut rgb = Vec::with_capacity(WIDTH * HEIGHT * 3);
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            if y < HEIGHT * 3 / 4 {
                rgb.extend_from_slice(&bars[x * 8 / WIDTH]);
            } else {
                let g = (x * 255 / (WIDTH - 1)) as u8;
                rgb.extend_from_slice(&[g, g, g]);
            }
        }
    }
    Image { width: WIDTH, height: HEIGHT, rgb }
}

fn vis_code(mode: SstvMode) -> u8 {
    match mode {
        SstvMode::MartinM1 => 44,
        SstvMode::ScottieS1 => 60,
    }
}

/// Leader, break, leader, VIS start bit, 7 data bits LSB first, even parity, stop bit.
pub fn vis_tones(mode: SstvMode) -> Vec<(f64, f64)> {
    let code = vis_code(mode);
    let mut t = vec![(1900.0, 300.0), (1200.0, 10.0), (1900.0, 300.0), (1200.0, 30.0)];
    let mut ones = 0;
    for i in 0..7 {
        let b = (code >> i) & 1;
        ones += b as u32;
        t.push((if b == 1 { 1100.0 } else { 1300.0 }, 30.0));
    }
    t.push((if ones % 2 == 1 { 1100.0 } else { 1300.0 }, 30.0));
    t.push((1200.0, 30.0));
    t
}

/// Nearest-neighbour resample to 320x256.
fn resample(img: &Image) -> Image {
    if img.width == WIDTH && img.height == HEIGHT && img.rgb.len() == WIDTH * HEIGHT * 3 {
        return img.clone();
    }
    let mut rgb = Vec::with_capacity(WIDTH * HEIGHT * 3);
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            let sx = (x * img.width / WIDTH).min(img.width.saturating_sub(1));
            let sy = (y * img.height / HEIGHT).min(img.height.saturating_sub(1));
            let i = (sy * img.width + sx) * 3;
            if i + 2 < img.rgb.len() {
                rgb.extend_from_slice(&img.rgb[i..i + 3]);
            } else {
                rgb.extend_from_slice(&[0, 0, 0]);
            }
        }
    }
    Image { width: WIDTH, height: HEIGHT, rgb }
}

fn push_channel(t: &mut Vec<(f64, f64)>, img: &Image, y: usize, ch: usize, total_ms: f64) {
    let px_ms = total_ms / WIDTH as f64;
    for x in 0..WIDTH {
        let v = img.rgb[(y * WIDTH + x) * 3 + ch] as f64;
        t.push((1500.0 + v * 800.0 / 255.0, px_ms));
    }
}

/// Full tone list: VIS header followed by 256 lines.
pub fn encode_tones(img: &Image, mode: SstvMode) -> Vec<(f64, f64)> {
    let img = resample(img);
    let mut t = vis_tones(mode);
    // channel indices into rgb: G=1, B=2, R=0
    for y in 0..HEIGHT {
        match mode {
            SstvMode::MartinM1 => {
                t.push((SYNC_HZ, 4.862));
                t.push((PORCH_HZ, 0.572));
                for ch in [1usize, 2, 0] {
                    push_channel(&mut t, &img, y, ch, 146.432);
                    t.push((PORCH_HZ, 0.572));
                }
            }
            SstvMode::ScottieS1 => {
                t.push((PORCH_HZ, 1.5));
                push_channel(&mut t, &img, y, 1, 138.24);
                t.push((PORCH_HZ, 1.5));
                push_channel(&mut t, &img, y, 2, 138.24);
                t.push((SYNC_HZ, 9.0));
                t.push((PORCH_HZ, 1.5));
                push_channel(&mut t, &img, y, 0, 138.24);
            }
        }
    }
    t
}

/// Continuous-phase FM to complex baseband. Frequency = `centre_offset_hz + tone_hz`.
/// Tone boundaries are rounded on the cumulative time axis so timing does not drift.
pub fn synthesize(tones: &[(f64, f64)], sample_rate_hz: f64, centre_offset_hz: f64, out: &mut Vec<C>) {
    let mut phase = 0.0f64;
    let mut t_end = 0.0f64;
    let mut n_done: usize = 0;
    for &(hz, ms) in tones {
        t_end += ms * 1e-3 * sample_rate_hz;
        let n_end = t_end.round() as usize;
        let w = 2.0 * std::f64::consts::PI * (centre_offset_hz + hz) / sample_rate_hz;
        while n_done < n_end {
            out.push(C::cis(phase));
            phase += w;
            if phase > std::f64::consts::PI {
                phase -= 2.0 * std::f64::consts::PI;
            } else if phase < -std::f64::consts::PI {
                phase += 2.0 * std::f64::consts::PI;
            }
            n_done += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(mode: SstvMode) -> Vec<u8> {
        // tones after leader/break/leader/start: 7 data + parity
        vis_tones(mode)[4..12].iter().map(|&(f, _)| if f == 1100.0 { 1 } else { 0 }).collect()
    }

    #[test]
    fn vis_m1() {
        // 44 = 0b0101100, LSB first 0,0,1,1,0,1,0; three ones -> parity 1
        assert_eq!(bits(SstvMode::MartinM1), vec![0, 0, 1, 1, 0, 1, 0, 1]);
        let v = vis_tones(SstvMode::MartinM1);
        assert_eq!(v[0], (1900.0, 300.0));
        assert_eq!(v[1], (1200.0, 10.0));
        assert_eq!(v[3], (1200.0, 30.0));
        assert_eq!(v.last().unwrap().0, 1200.0);
    }

    #[test]
    fn vis_s1() {
        // 60 = 0b0111100, LSB first 0,0,1,1,1,1,0; four ones -> parity 0
        assert_eq!(bits(SstvMode::ScottieS1), vec![0, 0, 1, 1, 1, 1, 0, 0]);
    }

    fn total_s(mode: SstvMode) -> f64 {
        encode_tones(&test_pattern(), mode).iter().map(|t| t.1).sum::<f64>() / 1000.0
    }

    #[test]
    fn durations() {
        let m = total_s(SstvMode::MartinM1);
        let s = total_s(SstvMode::ScottieS1);
        assert!((m - 114.0).abs() / 114.0 < 0.03, "{}", m);
        assert!((s - 110.0).abs() / 110.0 < 0.03, "{}", s);
    }

    #[test]
    fn pixel_range_and_extremes() {
        let mut img = test_pattern();
        for (i, b) in img.rgb.iter_mut().enumerate() {
            *b = if i < 3 * 160 { 0 } else { 255 };
        }
        let t = encode_tones(&img, SstvMode::MartinM1);
        let header = vis_tones(SstvMode::MartinM1).len();
        // first line: sync, porch, then 320 G pixels
        let g = &t[header + 2..header + 2 + 320];
        assert!((g[0].0 - 1500.0).abs() < 1e-9);
        assert!((g[319].0 - 2300.0).abs() < 1e-9);
        for &(f, _) in &t[header..] {
            if f != 1200.0 {
                assert!((1500.0..=2300.0).contains(&f));
            }
        }
    }

    #[test]
    fn sync_count() {
        for m in [SstvMode::MartinM1, SstvMode::ScottieS1] {
            let t = encode_tones(&test_pattern(), m);
            let h = vis_tones(m).len();
            assert_eq!(t[h..].iter().filter(|x| x.0 == 1200.0).count(), 256);
        }
    }

    #[test]
    fn continuous_phase() {
        let fs = 12000.0;
        let tones = [(1500.0, 5.0), (2300.0, 5.0), (1200.0, 5.0)];
        let mut out = Vec::new();
        synthesize(&tones, fs, 0.0, &mut out);
        // 3 tones of 5 ms at 12 kHz is 3 * 60 samples (540 was a miscount).
        assert_eq!(out.len(), 180);
        let max_step = 2.0 * std::f64::consts::PI * 2300.0 / fs + 1e-6;
        for w in out.windows(2) {
            let re = w[1].re * w[0].re + w[1].im * w[0].im;
            let im = w[1].im * w[0].re - w[1].re * w[0].im;
            let d = im.atan2(re);
            assert!(d > 0.0 && d <= max_step, "phase jump {}", d);
        }
    }

    #[test]
    fn resample_input() {
        let img = Image { width: 2, height: 2, rgb: vec![255, 0, 0, 0, 255, 0, 0, 0, 255, 9, 9, 9] };
        let t = encode_tones(&img, SstvMode::ScottieS1);
        assert!(!t.is_empty());
    }
}
