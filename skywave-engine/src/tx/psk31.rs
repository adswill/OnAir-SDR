// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! - `varicode(c) -> Option<&'static str>`: G3PLX PSK31 varicode for printable
//!   ASCII (32..=126), as a string of '0'/'1'.
//! - `text_to_bits(text) -> Vec<bool>`: idle preamble (32 zeros), each
//!   character's code followed by `00`, then a postamble (16 ones).
//!   Characters without a varicode are skipped.
//! - `Psk31Mod::new(sample_rate_hz, centre_offset_hz, qpsk)`: BPSK31 modulator
//!   (31.25 baud, differential phase). QPSK is not implemented: the `qpsk`
//!   flag is accepted and ignored (BPSK is always produced).
//! - `Psk31Mod::modulate_text(&mut self, text, out)`: appends complex baseband
//!   samples. Bit 0 = phase reversal with a raised-cosine amplitude dip to zero
//!   at the symbol boundary; bit 1 = no phase change, constant amplitude.
//!   Amplitude never exceeds 1.0.

use crate::cplx::C;

/// BPSK31 symbol rate in baud.
pub const BAUD: f64 = 31.25;

const PREAMBLE_BITS: usize = 32;
const POSTAMBLE_BITS: usize = 16;

/// Varicode for ASCII 32..=126 (index = code point - 32).
const TABLE: [&str; 95] = [
    "1",          // ' '
    "111111111",  // !
    "101011111",  // "
    "111110101",  // #
    "111011011",  // $
    "1011010101", // %
    "1010111011", // &
    "101111111",  // '
    "11111011",   // (
    "11110111",   // )
    "101101111",  // *
    "111011111",  // +
    "1110101",    // ,
    "110101",     // -
    "1010111",    // .
    "110101111",  // /
    "10110111",   // 0
    "10111101",   // 1
    "11101101",   // 2
    "11111111",   // 3
    "101110111",  // 4
    "101011011",  // 5
    "101101011",  // 6
    "110101101",  // 7
    "110101011",  // 8
    "110110111",  // 9
    "11110101",   // :
    "110111101",  // ;
    "111101101",  // <
    "1010101",    // =
    "111010111",  // >
    "1010101111", // ?
    "1010111101", // @
    "1111101",    // A
    "11101011",   // B
    "10101101",   // C
    "10110101",   // D
    "1110111",    // E
    "11011011",   // F
    "11111101",   // G
    "101010101",  // H
    "1111111",    // I
    "111111101",  // J
    "101111101",  // K
    "11010111",   // L
    "10111011",   // M
    "11011101",   // N
    "10101011",   // O
    "11010101",   // P
    "111011101",  // Q
    "10101111",   // R
    "1101111",    // S
    "1101101",    // T
    "101010111",  // U
    "110110101",  // V
    "101011101",  // W
    "101110101",  // X
    "101111011",  // Y
    "1010101101", // Z
    "111110111",  // [
    "111101111",  // \
    "111111011",  // ]
    "1010111111", // ^
    "101101101",  // _
    "1011011111", // `
    "1011",       // a
    "1011111",    // b
    "101111",     // c
    "101101",     // d
    "11",         // e
    "111101",     // f
    "1011011",    // g
    "101011",     // h
    "1101",       // i
    "111101011",  // j
    "10111111",   // k
    "11011",      // l
    "111011",     // m
    "1111",       // n
    "111",        // o
    "111111",     // p
    "110111111",  // q
    "10101",      // r
    "10111",      // s
    "101",        // t
    "110111",     // u
    "1111011",    // v
    "1101011",    // w
    "11011111",   // x
    "1011101",    // y
    "111010101",  // z
    "1010110111", // {
    "110111011",  // |
    "1010110101", // }
    "1011010111", // ~
];

/// PSK31 varicode for a printable ASCII character, or `None` if undefined.
pub fn varicode(c: char) -> Option<&'static str> {
    let u = c as u32;
    if (32..=126).contains(&u) {
        Some(TABLE[(u - 32) as usize])
    } else {
        None
    }
}

/// Convert text to the transmitted bit stream (true = 1).
pub fn text_to_bits(text: &str) -> Vec<bool> {
    let mut bits = Vec::new();
    bits.extend(std::iter::repeat(false).take(PREAMBLE_BITS));
    for ch in text.chars() {
        if let Some(code) = varicode(ch) {
            bits.extend(code.bytes().map(|b| b == b'1'));
            bits.push(false);
            bits.push(false);
        }
    }
    bits.extend(std::iter::repeat(true).take(POSTAMBLE_BITS));
    bits
}

/// Amplitude envelope for sample `n` of a symbol of `len` samples. A reversal
/// symbol starts at zero amplitude and rises along a raised cosine to 1.0 at
/// mid-symbol; a non-reversal symbol is constant 1.0.
pub fn symbol_envelope(n: usize, len: usize, reversal: bool) -> f64 {
    if !reversal {
        return 1.0;
    }
    let half = len / 2;
    if n >= half {
        1.0
    } else {
        0.5 * (1.0 - (std::f64::consts::PI * n as f64 / half as f64).cos())
    }
}

/// BPSK31 modulator producing complex baseband samples.
pub struct Psk31Mod {
    sample_rate: f64,
    omega: f64,
    carrier_phase: f64,
    /// Current differential phase sign (+1.0 or -1.0).
    sign: f64,
    sym_len: usize,
}

impl Psk31Mod {
    /// `qpsk` is accepted for API compatibility but ignored: BPSK only.
    pub fn new(sample_rate_hz: f64, centre_offset_hz: f64, qpsk: bool) -> Self {
        let _ = qpsk;
        Psk31Mod {
            sample_rate: sample_rate_hz,
            omega: 2.0 * std::f64::consts::PI * centre_offset_hz / sample_rate_hz,
            carrier_phase: 0.0,
            sign: 1.0,
            sym_len: (sample_rate_hz / BAUD).round().max(2.0) as usize,
        }
    }

    /// Samples per symbol.
    pub fn symbol_len(&self) -> usize {
        self.sym_len
    }

    /// Modulate text (with preamble and postamble), appending to `out`.
    pub fn modulate_text(&mut self, text: &str, out: &mut Vec<C>) {
        let _ = self.sample_rate;
        for bit in text_to_bits(text) {
            let reversal = !bit;
            if reversal {
                self.sign = -self.sign;
            }
            for n in 0..self.sym_len {
                let env = symbol_envelope(n, self.sym_len, reversal);
                out.push(C::cis(self.carrier_phase) * (env * self.sign));
                self.carrier_phase += self.omega;
            }
            self.carrier_phase = self.carrier_phase.rem_euclid(2.0 * std::f64::consts::PI);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_codes() {
        assert_eq!(varicode('e'), Some("11"));
        assert_eq!(varicode(' '), Some("1"));
        assert_eq!(varicode('a'), Some("1011"));
        assert_eq!(varicode('E'), Some("1110111"));
        assert_eq!(varicode('\n'), None);
    }

    #[test]
    fn codes_valid_and_unique() {
        let mut seen = std::collections::HashSet::new();
        for u in 32u8..=126 {
            let c = varicode(u as char).unwrap();
            assert!(!c.contains("00"), "{} has 00", u as char);
            assert!(c.starts_with('1') && c.ends_with('1'));
            assert!(c.bytes().all(|b| b == b'0' || b == b'1'));
            assert!(seen.insert(c), "duplicate code {}", c);
        }
        // Prefix-free once the "00" separator is appended.
        let all: Vec<String> = (32u8..=126)
            .map(|u| format!("{}00", varicode(u as char).unwrap()))
            .collect();
        for (i, a) in all.iter().enumerate() {
            for (j, b) in all.iter().enumerate() {
                if i != j {
                    assert!(!b.starts_with(a.as_str()), "{} prefix of {}", a, b);
                }
            }
        }
    }

    #[test]
    fn bits_for_e() {
        let bits = text_to_bits("e");
        assert!(bits[..PREAMBLE_BITS].iter().all(|&b| !b));
        assert_eq!(
            &bits[PREAMBLE_BITS..PREAMBLE_BITS + 4],
            &[true, true, false, false]
        );
        assert!(bits[PREAMBLE_BITS + 4..].iter().all(|&b| b));
        assert_eq!(bits.len(), PREAMBLE_BITS + 4 + POSTAMBLE_BITS);
    }

    #[test]
    fn symbol_length_and_envelope() {
        let mut m = Psk31Mod::new(8000.0, 0.0, false);
        assert_eq!(m.symbol_len(), 256);
        let mut out = Vec::new();
        m.modulate_text("e", &mut out);
        assert_eq!(out.len(), (PREAMBLE_BITS + 4 + POSTAMBLE_BITS) * 256);
        assert!(out.iter().all(|s| s.norm_sqr().sqrt() <= 1.0 + 1e-9));
        // Reversal boundary at symbol 0 and mid-symbol.
        assert!(out[0].norm_sqr().sqrt() < 1e-9);
        assert!((out[128].norm_sqr().sqrt() - 1.0).abs() < 1e-9);
        // 'e' = two ones: constant amplitude 1.0 across both symbols.
        for s in &out[PREAMBLE_BITS * 256..(PREAMBLE_BITS + 2) * 256] {
            assert!((s.norm_sqr().sqrt() - 1.0).abs() < 1e-9);
        }
        // Next symbol is a reversal: dips to ~0 at the boundary.
        assert!(out[(PREAMBLE_BITS + 2) * 256].norm_sqr().sqrt() < 1e-9);
    }

    #[test]
    fn phase_flips_on_zero_only() {
        let mut m = Psk31Mod::new(8000.0, 0.0, false);
        let mut out = Vec::new();
        m.modulate_text("e", &mut out);
        // Mid-symbol sign across consecutive preamble zeros alternates.
        assert!(out[128].re * out[256 + 128].re < 0.0);
        // Across the two '1' symbols the sign is unchanged.
        let a = out[PREAMBLE_BITS * 256 + 128].re;
        let b = out[(PREAMBLE_BITS + 1) * 256 + 128].re;
        assert!(a * b > 0.0);
    }
}
