// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! WSPR transmit encoder (type 1 messages: callsign, 4-character grid, power).
//!
//! Pipeline: pack call/grid/power into 50 bits, append 31 zero tail bits,
//! convolutional encode (K=32, rate 1/2, 162 coded bits), bit-reversal
//! interleave, merge with the 162-bit pseudo-random sync vector
//! (`tone = sync + 2 * data`), then continuous-phase 4-FSK at
//! 12000/8192 = 1.46484375 baud with the same tone spacing, so the frame is
//! 162 * 8192 / 12000 = 110.592 s long.
//!
//! Scheduling is not handled here: a WSPR slot is 2 minutes and the
//! transmission starts one second into an even UTC minute. Slot timing lives
//! elsewhere; this module only produces the samples.
//!
//! Third-party notices (read, re-implemented, credited; carried over from the
//! OnAir C++ implementation, hfdig_ftx_int.h / hfdig_wspr.cpp / hfdig_ftx_tables.cpp):
//!   WSJT-X (K1JT et al., GPL-3): lib/ft8/genft8.f90, lib/ft4/genft4.f90, lib/ft8/encode174_91.f90, lib/ft8/ldpc_174_91_c_generator.f90,
//!     lib/crc14.cpp, lib/77bit/packjt77.f90, lib/wsprd/wsprd.c, wsprd_utils.c, wsprsim_utils.c, lib/ft4_decode.f90.
//!   JTEncode (Etherkit, GPL-3): the WSPR sync vector, polynomials and interleaver, a cross-check.
//!   The WSPR sync vector is WSJT-X's wsprd.c / wsprsim_utils.c, checked against JTEncode.
//!   Re-implemented from the descriptions of WSJT-X's wsprsim_utils.c / wsprd_utils.c / fano.c and JTEncode, which agree on every table used here.

use crate::cplx::C;

/// Convolutional code polynomials (K = 32, rate 1/2).
const POLY1: u32 = 0xF2D0_5351;
const POLY2: u32 = 0xE461_3C47;

/// The 162-bit WSPR pseudo-random sync vector.
pub const SYNC: [u8; 162] = [
    1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0,
    0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0,
    0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0,
    0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 1,
    0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0,
    0, 0,
];

/// Symbol rate and tone spacing in Hz (12000 / 8192).
pub const TONE_SPACING_HZ: f64 = 12000.0 / 8192.0;
/// Seconds per symbol (8192 / 12000).
pub const SYMBOL_SECONDS: f64 = 8192.0 / 12000.0;

fn code(c: u8) -> Option<u32> {
    match c {
        b'0'..=b'9' => Some((c - b'0') as u32),
        b'A'..=b'Z' => Some((c - b'A') as u32 + 10),
        b' ' => Some(36),
        _ => None,
    }
}

fn uncode(v: u32) -> char {
    if v < 10 {
        (b'0' + v as u8) as char
    } else if v < 36 {
        (b'A' + (v - 10) as u8) as char
    } else {
        ' '
    }
}

/// Callsign (up to 6 characters, digit in the 2nd or 3rd place) -> 28 bits.
fn pack_call(call: &str) -> Result<u32, String> {
    let c = call.as_bytes();
    if c.is_empty() || c.len() > 6 {
        return Err(format!("callsign '{call}' must be 1..6 characters"));
    }
    let mut s: Vec<u8> = Vec::with_capacity(6);
    if c.len() > 2 && c[2].is_ascii_digit() {
        s.extend_from_slice(c);
    } else if c.len() > 1 && c[1].is_ascii_digit() && c.len() <= 5 {
        s.push(b' ');
        s.extend_from_slice(c);
    } else {
        return Err(format!(
            "callsign '{call}' needs a digit in the 2nd or 3rd place"
        ));
    }
    while s.len() < 6 {
        s.push(b' ');
    }
    let bad = || format!("callsign '{call}' has characters WSPR cannot carry");
    let c0 = code(s[0]).ok_or_else(bad)?;
    let c1 = code(s[1]).ok_or_else(bad)?;
    let c2 = code(s[2]).ok_or_else(bad)?;
    if c1 == 36 || c2 > 9 {
        return Err(bad());
    }
    let mut n = c0;
    n = n * 36 + c1;
    n = n * 10 + c2;
    for &ch in &s[3..6] {
        let v = code(ch).ok_or_else(bad)?;
        if v < 10 {
            return Err(bad()); // letters or space only
        }
        n = n * 27 + (v - 10);
    }
    Ok(n)
}

fn unpack_call(mut n: u32) -> Option<String> {
    if n >= 262_177_560 {
        return None;
    }
    let mut c = ['\0'; 6];
    c[5] = uncode(n % 27 + 10);
    n /= 27;
    c[4] = uncode(n % 27 + 10);
    n /= 27;
    c[3] = uncode(n % 27 + 10);
    n /= 27;
    c[2] = uncode(n % 10);
    n /= 10;
    c[1] = uncode(n % 36);
    n /= 36;
    c[0] = uncode(n);
    let s: String = c.iter().collect::<String>().trim().to_string();
    if s.is_empty() {
        None
    } else {
        Some(s)
    }
}

/// A valid WSPR power level: 0..=60 dBm ending in 0, 3 or 7.
pub fn valid_power(p: u8) -> bool {
    p <= 60 && matches!(p % 10, 0 | 3 | 7)
}

/// Pack callsign, 4-character Maidenhead grid and power (dBm) into the 50
/// payload bits. Bytes 0..7 carry the 50 bits MSB first (the low 6 bits of
/// byte 6 are zero); bytes 7..11 are zero and cover the 31 tail bits.
pub fn pack_message(call: &str, grid: &str, power_dbm: u8) -> Result<[u8; 11], String> {
    if !valid_power(power_dbm) {
        return Err(format!(
            "power {power_dbm} dBm is not a valid WSPR level (0..60, ending in 0, 3 or 7)"
        ));
    }
    let call = call.trim().to_ascii_uppercase();
    let grid = grid.trim().to_ascii_uppercase();
    let g = grid.as_bytes();
    if g.len() != 4
        || !(b'A'..=b'R').contains(&g[0])
        || !(b'A'..=b'R').contains(&g[1])
        || !g[2].is_ascii_digit()
        || !g[3].is_ascii_digit()
    {
        return Err(format!("grid '{grid}' must look like FN42"));
    }
    let n = pack_call(&call)?;
    let m = ((179 - 10 * (g[0] - b'A') as u32 - (g[2] - b'0') as u32) * 180
        + 10 * (g[1] - b'A') as u32
        + (g[3] - b'0') as u32)
        * 128
        + power_dbm as u32
        + 64;
    let mut d = [0u8; 11];
    d[0] = (n >> 20) as u8;
    d[1] = (n >> 12) as u8;
    d[2] = (n >> 4) as u8;
    d[3] = (((n & 15) << 4) | ((m >> 18) & 15)) as u8;
    d[4] = (m >> 10) as u8;
    d[5] = (m >> 2) as u8;
    d[6] = ((m & 3) << 6) as u8;
    Ok(d)
}

/// Inverse of [`pack_message`]: `(callsign, grid, power_dbm)`.
pub fn unpack_message(packed: &[u8; 11]) -> Result<(String, String, u8), String> {
    let d = packed;
    let n1 = ((d[0] as u32) << 20) | ((d[1] as u32) << 12) | ((d[2] as u32) << 4) | ((d[3] as u32) >> 4);
    let n2 = (((d[3] & 15) as u32) << 18) | ((d[4] as u32) << 10) | ((d[5] as u32) << 2) | ((d[6] as u32) >> 6);
    let call = unpack_call(n1).ok_or("invalid callsign field")?;
    let power = (n2 & 127) as i32 - 64;
    let ng = n2 >> 7;
    if !(0..=62).contains(&power) || !valid_power(power as u8) {
        return Err("not a type 1 message".into());
    }
    if ng >= 32400 {
        return Err("invalid grid field".into());
    }
    let q = 179 - (ng / 180) as i32;
    let (a, c) = (q / 10, q % 10);
    let (b, dd) = ((ng % 180) / 10, ng % 10);
    if !(0..=17).contains(&a) || b > 17 {
        return Err("invalid grid field".into());
    }
    let grid = format!(
        "{}{}{}{}",
        (b'A' + a as u8) as char,
        (b'A' + b as u8) as char,
        c,
        dd
    );
    Ok((call, grid, power as u8))
}

/// Convolutional encode the 50 payload bits plus 31 zero tail bits into 162
/// coded bits.
fn conv_encode(packed: &[u8; 11]) -> [u8; 162] {
    let mut out = [0u8; 162];
    let mut reg: u32 = 0;
    for i in 0..81 {
        let bit = if i < 50 {
            (packed[i / 8] >> (7 - i % 8)) & 1
        } else {
            0
        };
        reg = (reg << 1) | bit as u32;
        out[2 * i] = ((reg & POLY1).count_ones() & 1) as u8;
        out[2 * i + 1] = ((reg & POLY2).count_ones() & 1) as u8;
    }
    out
}

/// Bit-reversal interleaver.
fn interleave(input: &[u8; 162]) -> [u8; 162] {
    let mut out = [0u8; 162];
    let mut p = 0;
    for j in 0..256u32 {
        if p >= 162 {
            break;
        }
        let r = (j as u8).reverse_bits() as usize;
        if r < 162 {
            out[r] = input[p];
            p += 1;
        }
    }
    out
}

/// Encode the packed payload into 162 tones (0..=3): `sync + 2 * data`.
pub fn encode_symbols(packed: &[u8; 11]) -> [u8; 162] {
    let coded = conv_encode(packed);
    let ch = interleave(&coded);
    let mut tones = [0u8; 162];
    for i in 0..162 {
        tones[i] = SYNC[i] + 2 * ch[i];
    }
    tones
}

/// Per-sample instantaneous phase of the continuous-phase 4-FSK signal.
fn phases(tones: &[u8; 162], base_hz: f64, sample_rate_hz: f64) -> Vec<f64> {
    let sps = SYMBOL_SECONDS * sample_rate_hz;
    let total = (162.0 * sps).round() as usize;
    let mut out = Vec::with_capacity(total);
    let mut phase = 0.0f64;
    let mut idx = 0usize;
    for (k, &t) in tones.iter().enumerate() {
        let end = if k == 161 { total } else { ((k + 1) as f64 * sps).round() as usize };
        let w = 2.0 * std::f64::consts::PI * (base_hz + t.min(3) as f64 * TONE_SPACING_HZ) / sample_rate_hz;
        while idx < end {
            out.push(phase);
            phase += w;
            idx += 1;
        }
        phase %= 2.0 * std::f64::consts::PI;
    }
    out
}

/// Continuous-phase 4-FSK audio, about 110.6 s long, amplitude 1.0.
/// Tone 0 sits at `base_hz`, tone 3 at `base_hz + 3 * 1.4648 Hz`.
pub fn synthesize_audio(tones: &[u8; 162], base_hz: f64, sample_rate_hz: f64) -> Vec<f32> {
    phases(tones, base_hz, sample_rate_hz)
        .into_iter()
        .map(|p| p.sin() as f32)
        .collect()
}

/// Complex baseband version of the same signal (`e^(j*phase)`), with tone 0 at
/// `base_hz` relative to the baseband centre.
pub fn encode_to_baseband(
    call: &str,
    grid: &str,
    power_dbm: u8,
    base_hz: f64,
    sample_rate_hz: f64,
) -> Result<Vec<C>, String> {
    let packed = pack_message(call, grid, power_dbm)?;
    let tones = encode_symbols(&packed);
    Ok(phases(&tones, base_hz, sample_rate_hz)
        .into_iter()
        .map(C::cis)
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_levels() {
        for p in 0..=60u8 {
            let ok = matches!(p % 10, 0 | 3 | 7);
            assert_eq!(pack_message("K1ABC", "FN42", p).is_ok(), ok, "power {p}");
        }
        assert!(pack_message("K1ABC", "FN42", 63).is_err());
        assert!(pack_message("K1ABC", "FN42", 70).is_err());
    }

    #[test]
    fn callsign_rules() {
        assert!(pack_message("KAB", "FN42", 33).is_err()); // no digit in 2nd/3rd
        assert!(pack_message("3DA0XYZ", "FN42", 33).is_err()); // too long
        assert!(pack_message("", "FN42", 33).is_err());
        assert!(pack_message("K1AB1", "FN42", 33).is_err()); // digit in suffix
        assert!(pack_message("K1ABC", "ZZ42", 33).is_err()); // bad grid
        assert!(pack_message("K1ABC", "FN4", 33).is_err());
        assert!(pack_message("K1ABC", "FN42", 33).is_ok()); // digit 2nd
        assert!(pack_message("DL1ABC", "JO62", 37).is_ok()); // digit 3rd
        assert!(pack_message("k1abc", "fn42", 33).is_ok()); // case-insensitive
    }

    #[test]
    fn known_pack() {
        // K1ABC: n1 = ((36*36+20)*10+1)*27^3 + 29 = 259_047_992
        // FN42 33: m = ((179-50-4)*180 + 130 + 2)*128 + 33 + 64 = 2_896_993
        let d = pack_message("K1ABC", "FN42", 33).unwrap();
        let n1 = ((d[0] as u32) << 20) | ((d[1] as u32) << 12) | ((d[2] as u32) << 4) | ((d[3] as u32) >> 4);
        let n2 = (((d[3] & 15) as u32) << 18) | ((d[4] as u32) << 10) | ((d[5] as u32) << 2) | ((d[6] as u32) >> 6);
        assert_eq!(n1, 259_047_992);
        assert_eq!(n2, 2_896_993);
        assert_eq!(d[6] & 0x3F, 0);
        assert_eq!(&d[7..], &[0, 0, 0, 0]);
    }

    #[test]
    fn pack_unpack_roundtrip() {
        for (c, g, p) in [
            ("K1ABC", "FN42", 33u8),
            ("DL1ABC", "JO62", 37),
            ("G4XYZ", "IO91", 0),
            ("W1AW", "FN31", 60),
            ("K1", "AA00", 3),
            ("VK2ABC", "QF56", 23),
        ] {
            let d = pack_message(c, g, p).unwrap();
            let (c2, g2, p2) = unpack_message(&d).unwrap();
            assert_eq!((c2.as_str(), g2.as_str(), p2), (c, g, p));
        }
    }

    #[test]
    fn sync_vector_published_values() {
        assert_eq!(SYNC.len(), 162);
        assert_eq!(
            &SYNC[..18],
            &[1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0]
        );
        assert_eq!(SYNC.iter().map(|&b| b as u32).sum::<u32>(), 63);
        assert!(SYNC.iter().all(|&b| b <= 1));
    }

    #[test]
    fn symbols_in_range_and_sync_matches() {
        let d = pack_message("K1ABC", "FN42", 33).unwrap();
        let t = encode_symbols(&d);
        assert_eq!(t.len(), 162);
        for (i, &s) in t.iter().enumerate() {
            assert!(s <= 3);
            assert_eq!(s & 1, SYNC[i], "sync mismatch at {i}");
        }
        // not all data bits equal
        assert!(t.iter().any(|&s| s >= 2) && t.iter().any(|&s| s < 2));
    }

    #[test]
    fn interleaver_is_a_permutation() {
        let mut input = [0u8; 162];
        for (i, v) in input.iter_mut().enumerate() {
            *v = (i % 2) as u8;
        }
        let out = interleave(&input);
        assert_eq!(
            out.iter().map(|&b| b as u32).sum::<u32>(),
            input.iter().map(|&b| b as u32).sum::<u32>()
        );
        // first position maps to bit-reversal index 0
        assert_eq!(out[0], input[0]);
        assert_eq!(out[128], input[1]); // rev8(1) = 128
    }

    #[test]
    fn audio_length() {
        let d = pack_message("K1ABC", "FN42", 33).unwrap();
        let t = encode_symbols(&d);
        let a = synthesize_audio(&t, 1500.0, 12000.0);
        assert_eq!(a.len(), 162 * 8192);
        let secs = a.len() as f64 / 12000.0;
        assert!((secs - 110.592).abs() < 0.01);
        let b = encode_to_baseband("K1ABC", "FN42", 33, 100.0, 8000.0).unwrap();
        assert!((b.len() as f64 - 110.592 * 8000.0).abs() < 2.0);
        assert!(encode_to_baseband("K1ABC", "FN42", 5, 100.0, 8000.0).is_err());
    }

    fn goertzel(x: &[f32], f: f64, fs: f64) -> f64 {
        let w = 2.0 * std::f64::consts::PI * f / fs;
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (n, &v) in x.iter().enumerate() {
            let p = w * n as f64;
            re += v as f64 * p.cos();
            im += v as f64 * p.sin();
        }
        re * re + im * im
    }

    #[test]
    fn spectrum_near_base() {
        let fs = 3000.0;
        let base = 700.0;
        let d = pack_message("K1ABC", "FN42", 33).unwrap();
        let t = encode_symbols(&d);
        let a = synthesize_audio(&t, base, fs);
        let in_band = [0.0, 1.4648, 2.9297, 4.3945]
            .iter()
            .map(|o| goertzel(&a, base + o, fs))
            .fold(0.0f64, f64::max);
        let mut out_band = 0.0f64;
        for f in [450.0, 550.0, 620.0, 650.0, 760.0, 800.0, 900.0, 1100.0] {
            out_band = out_band.max(goertzel(&a, f, fs));
        }
        assert!(
            in_band > 100.0 * out_band,
            "in-band {in_band} out-of-band {out_band}"
        );
    }
}
