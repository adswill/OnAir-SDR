// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! RTTY (ITA2 / Baudot) transmitter.
//!
//! API SUMMARY
//! - `ita2_encode(text) -> Vec<u8>`: 5-bit ITA2 codes (US variant). LTRS/FIGS shift codes
//!   are inserted only when the shift state changes; the state starts as LTRS and is not
//!   emitted at the start. Letters are case-insensitive, CR and LF are supported, unknown
//!   characters are skipped.
//! - `frame_bits(codes, stop_bits) -> Vec<(bool, u8)>`: async framing. Each element is
//!   `(level, half_bits)`: `true` = mark, `false` = space, and the duration in half-bit
//!   units (so a 1.5-bit stop is `(true, 3)`). Start = `(false, 2)`, 5 data bits LSB
//!   first = `(b, 2)` each, stop = `(true, round(stop_bits * 2))`. 7.5 bits per char
//!   means 15 half-bits.
//! - `RttyMod::new(sample_rate_hz, baud, shift_hz, centre_offset_hz)` and
//!   `modulate_text(&mut self, text, out)`: continuous-phase FSK, mark = centre + shift/2,
//!   space = centre - shift/2, preceded by 0.5 s of idle mark and an initial LTRS.

use crate::cplx::C;

const LTRS: u8 = 0x1F;
const FIGS: u8 = 0x1B;

/// (letters char, figures char) for codes 0..32; '\0' = no printable.
const TABLE: [(char, char); 32] = [
    ('\0', '\0'), ('E', '3'), ('\n', '\n'), ('A', '-'),
    (' ', ' '), ('S', '\''), ('I', '8'), ('U', '7'),
    ('\r', '\r'), ('D', '$'), ('R', '4'), ('J', '\u{7}'),
    ('N', ','), ('F', '!'), ('C', ':'), ('K', '('),
    ('T', '5'), ('Z', '"'), ('L', ')'), ('W', '2'),
    ('H', '#'), ('Y', '6'), ('P', '0'), ('Q', '1'),
    ('O', '9'), ('B', '?'), ('G', '&'), ('\0', '\0'),
    ('M', '.'), ('X', '/'), ('V', ';'), ('\0', '\0'),
];

/// Encode text to ITA2 5-bit codes with shift handling.
pub fn ita2_encode(text: &str) -> Vec<u8> {
    let mut out = Vec::new();
    let mut figs = false;
    for ch in text.chars() {
        let c = ch.to_ascii_uppercase();
        let mut found: Option<(u8, bool, bool)> = None; // code, in_letters, in_figures
        for (i, &(l, f)) in TABLE.iter().enumerate() {
            if i == FIGS as usize || i == LTRS as usize || i == 0 {
                continue;
            }
            let in_l = l == c;
            let in_f = f == c;
            if in_l || in_f {
                found = Some((i as u8, in_l, in_f));
                break;
            }
        }
        let Some((code, in_l, in_f)) = found else { continue };
        // Space, CR, LF exist in both shifts: no shift change needed.
        if in_l && in_f {
            out.push(code);
            continue;
        }
        if in_f && !figs {
            out.push(FIGS);
            figs = true;
        } else if in_l && figs {
            out.push(LTRS);
            figs = false;
        }
        out.push(code);
    }
    out
}

/// Frame codes into `(level, half_bit_count)` runs: start, 5 data bits LSB first, stop.
pub fn frame_bits(codes: &[u8], stop_bits: f64) -> Vec<(bool, u8)> {
    let stop_half = (stop_bits * 2.0).round().clamp(1.0, 255.0) as u8;
    let mut v = Vec::with_capacity(codes.len() * 7);
    for &c in codes {
        v.push((false, 2));
        for b in 0..5 {
            v.push(((c >> b) & 1 == 1, 2));
        }
        v.push((true, stop_half));
    }
    v
}

/// Continuous-phase FSK RTTY modulator.
pub struct RttyMod {
    fs: f64,
    baud: f64,
    shift: f64,
    centre: f64,
    phase: f64,
    /// Fractional sample position carried between symbols.
    frac: f64,
}

impl RttyMod {
    pub fn new(sample_rate_hz: f64, baud: f64, shift_hz: f64, centre_offset_hz: f64) -> Self {
        RttyMod { fs: sample_rate_hz, baud, shift: shift_hz, centre: centre_offset_hz, phase: 0.0, frac: 0.0 }
    }

    /// Emit `half_bits` half-bit periods of one tone, keeping the bit clock exact.
    fn emit(&mut self, mark: bool, half_bits: f64, out: &mut Vec<C>) {
        let f = if mark { self.centre + self.shift / 2.0 } else { self.centre - self.shift / 2.0 };
        let w = 2.0 * std::f64::consts::PI * f / self.fs;
        let want = half_bits * 0.5 * self.fs / self.baud + self.frac;
        let n = want.floor();
        self.frac = want - n;
        for _ in 0..(n as usize) {
            self.phase += w;
            if self.phase > std::f64::consts::PI {
                self.phase -= 2.0 * std::f64::consts::PI;
            }
            out.push(C::cis(self.phase));
        }
    }

    pub fn modulate_text(&mut self, text: &str, out: &mut Vec<C>) {
        self.emit(true, self.baud, out); // 0.5 s idle mark
        let mut codes = vec![LTRS];
        codes.extend(ita2_encode(text));
        for (level, hb) in frame_bits(&codes, 1.5) {
            self.emit(level, hb as f64, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_codes() {
        assert_eq!(ita2_encode("RY"), vec![0x0A, 0x15]);
        assert_eq!(ita2_encode("A"), vec![0x03]);
        assert_eq!(ita2_encode("B"), vec![0x19]);
        assert_eq!(ita2_encode("1"), vec![FIGS, 0x17]);
    }

    #[test]
    fn shifts_only_on_change() {
        assert_eq!(ita2_encode("A1 2B"), vec![0x03, FIGS, 0x17, 0x04, 0x13, LTRS, 0x19]);
        assert_eq!(ita2_encode("a\u{e9}b"), vec![0x03, 0x19]); // unknown skipped
        assert_eq!(ita2_encode("A\r\nB"), vec![0x03, 0x08, 0x02, 0x19]);
    }

    #[test]
    fn frame_length() {
        let f = frame_bits(&ita2_encode("RY"), 1.5);
        let half: u32 = f.iter().map(|&(_, h)| h as u32).sum();
        assert_eq!(half, 2 * 15);
        assert_eq!(f[0], (false, 2));
        assert_eq!(f[6], (true, 3));
    }

    fn inst_freq(s: &[C], fs: f64) -> Vec<f64> {
        s.windows(2)
            .map(|w| {
                let re = w[1].re * w[0].re + w[1].im * w[0].im;
                let im = w[1].im * w[0].re - w[1].re * w[0].im;
                im.atan2(re) * fs / (2.0 * std::f64::consts::PI)
            })
            .collect()
    }

    #[test]
    fn tones_continuity_and_timing() {
        let fs = 8000.0;
        let mut m = RttyMod::new(fs, 45.45, 170.0, 1500.0);
        let mut out = Vec::new();
        m.modulate_text("RY", &mut out);
        // constant envelope and no phase jumps
        for s in &out {
            assert!((s.norm_sqr() - 1.0).abs() < 1e-9);
        }
        let f = inst_freq(&out, fs);
        for &x in &f {
            assert!((x - 1585.0).abs() < 1.0 || (x - 1415.0).abs() < 1.0, "freq {x}");
        }
        // idle is mark at centre + shift/2 within 2%
        assert!((f[100] - 1585.0).abs() < 0.02 * 1585.0);
        // first space run is the LTRS start bit: 1 bit long
        let start = f.iter().position(|&x| x < 1500.0).unwrap();
        let len = f[start..].iter().take_while(|&&x| x < 1500.0).count();
        let spb = fs / 45.45;
        assert!((len as f64 - spb).abs() <= 1.0, "len {len} vs {spb}");
        assert!((f[start + 1] - 1415.0).abs() < 0.02 * 1415.0);
        // idle length 0.5 s
        assert!((start as f64 - 0.5 * fs).abs() <= 2.0);
    }
}
