// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors
//
// Third-party notices (the tables and message layout below are ported from the
// owner's own GPL-3.0-or-later C++ hfdig module, whose header states):
//
// Sources (read, re-implemented, credited):
//   WSJT-X (K1JT et al., GPL-3): lib/ft8/genft8.f90, lib/ft4/genft4.f90, lib/ft8/encode174_91.f90, lib/ft8/ldpc_174_91_c_generator.f90,
//     lib/crc14.cpp, lib/77bit/packjt77.f90, lib/wsprd/wsprd.c, wsprd_utils.c, wsprsim_utils.c, lib/ft4_decode.f90.
//   WSJT-X Improved 3.1.0 (DG2YCB, GPL-3): FT2 = the FT4 frame at 288 samples per symbol (12 kHz), 3.75 s periods
//     (lib/decoder.f90, widgets/mainwindow.cpp, read on sources.debian.org).
//   ft8_lib (K. Goba, MIT): ft8/constants.c, ft8/message.c: the same tables, an independent cross-check.
//   JTEncode (Etherkit, GPL-3): the WSPR sync vector, polynomials and interleaver, a cross-check.
//
// The (174,91) LDPC generator, the Costas array, the Gray map and the message
// constants are ft8_lib's ft8/constants.c and ft8/message.c (MIT licence,
// Copyright (c) K. Goba), checked against WSJT-X (GPL-3.0-or-later).

//! FT8 transmit encoder: message packing, CRC-14, LDPC(174,91), Gray mapping,
//! Costas sync arrays and 8-GFSK audio / complex baseband synthesis.
//!
//! Supported messages are the standard ones only (no free text, telemetry,
//! hashed or non-standard calls): `CQ CALL GRID`, `CALL1 CALL2 GRID`,
//! `CALL1 CALL2 -12`, `CALL1 CALL2 R-12`, `CALL1 CALL2 RRR|RR73|73`.
//!
//! An FT8 transmission is 12.64 s long (79 symbols of 160 ms) inside a 15 s
//! slot starting at UTC seconds 0, 15, 30, 45 (the signal starts about 0.5 s
//! into the slot). Slot scheduling lives elsewhere; this module only produces
//! the waveform.

use crate::cplx::C;

const NTOKENS: u32 = 2_063_592;
const MAX22: u32 = 4_194_304;
const MAXGRID4: u32 = 32_400;

const COSTAS: [u8; 7] = [3, 1, 4, 0, 6, 5, 2];
const GRAY: [u8; 8] = [0, 1, 3, 2, 5, 6, 4, 7];

/// Symbols per transmission.
pub const NUM_SYMBOLS: usize = 79;
/// Symbol duration in seconds (6.25 baud).
pub const SYMBOL_SECONDS: f64 = 0.16;
/// Tone spacing in Hz (equal to the baud rate).
pub const TONE_SPACING_HZ: f64 = 6.25;
/// Gaussian pulse bandwidth-time product.
const BT: f64 = 2.0;

/// LDPC parity rows: each is 91 message+CRC bits, MSB first.
const LDPC_GEN: [[u8; 12]; 83] = [
    [0x83, 0x29, 0xce, 0x11, 0xbf, 0x31, 0xea, 0xf5, 0x09, 0xf2, 0x7f, 0xc0],
    [0x76, 0x1c, 0x26, 0x4e, 0x25, 0xc2, 0x59, 0x33, 0x54, 0x93, 0x13, 0x20],
    [0xdc, 0x26, 0x59, 0x02, 0xfb, 0x27, 0x7c, 0x64, 0x10, 0xa1, 0xbd, 0xc0],
    [0x1b, 0x3f, 0x41, 0x78, 0x58, 0xcd, 0x2d, 0xd3, 0x3e, 0xc7, 0xf6, 0x20],
    [0x09, 0xfd, 0xa4, 0xfe, 0xe0, 0x41, 0x95, 0xfd, 0x03, 0x47, 0x83, 0xa0],
    [0x07, 0x7c, 0xcc, 0xc1, 0x1b, 0x88, 0x73, 0xed, 0x5c, 0x3d, 0x48, 0xa0],
    [0x29, 0xb6, 0x2a, 0xfe, 0x3c, 0xa0, 0x36, 0xf4, 0xfe, 0x1a, 0x9d, 0xa0],
    [0x60, 0x54, 0xfa, 0xf5, 0xf3, 0x5d, 0x96, 0xd3, 0xb0, 0xc8, 0xc3, 0xe0],
    [0xe2, 0x07, 0x98, 0xe4, 0x31, 0x0e, 0xed, 0x27, 0x88, 0x4a, 0xe9, 0x00],
    [0x77, 0x5c, 0x9c, 0x08, 0xe8, 0x0e, 0x26, 0xdd, 0xae, 0x56, 0x31, 0x80],
    [0xb0, 0xb8, 0x11, 0x02, 0x8c, 0x2b, 0xf9, 0x97, 0x21, 0x34, 0x87, 0xc0],
    [0x18, 0xa0, 0xc9, 0x23, 0x1f, 0xc6, 0x0a, 0xdf, 0x5c, 0x5e, 0xa3, 0x20],
    [0x76, 0x47, 0x1e, 0x83, 0x02, 0xa0, 0x72, 0x1e, 0x01, 0xb1, 0x2b, 0x80],
    [0xff, 0xbc, 0xcb, 0x80, 0xca, 0x83, 0x41, 0xfa, 0xfb, 0x47, 0xb2, 0xe0],
    [0x66, 0xa7, 0x2a, 0x15, 0x8f, 0x93, 0x25, 0xa2, 0xbf, 0x67, 0x17, 0x00],
    [0xc4, 0x24, 0x36, 0x89, 0xfe, 0x85, 0xb1, 0xc5, 0x13, 0x63, 0xa1, 0x80],
    [0x0d, 0xff, 0x73, 0x94, 0x14, 0xd1, 0xa1, 0xb3, 0x4b, 0x1c, 0x27, 0x00],
    [0x15, 0xb4, 0x88, 0x30, 0x63, 0x6c, 0x8b, 0x99, 0x89, 0x49, 0x72, 0xe0],
    [0x29, 0xa8, 0x9c, 0x0d, 0x3d, 0xe8, 0x1d, 0x66, 0x54, 0x89, 0xb0, 0xe0],
    [0x4f, 0x12, 0x6f, 0x37, 0xfa, 0x51, 0xcb, 0xe6, 0x1b, 0xd6, 0xb9, 0x40],
    [0x99, 0xc4, 0x72, 0x39, 0xd0, 0xd9, 0x7d, 0x3c, 0x84, 0xe0, 0x94, 0x00],
    [0x19, 0x19, 0xb7, 0x51, 0x19, 0x76, 0x56, 0x21, 0xbb, 0x4f, 0x1e, 0x80],
    [0x09, 0xdb, 0x12, 0xd7, 0x31, 0xfa, 0xee, 0x0b, 0x86, 0xdf, 0x6b, 0x80],
    [0x48, 0x8f, 0xc3, 0x3d, 0xf4, 0x3f, 0xbd, 0xee, 0xa4, 0xea, 0xfb, 0x40],
    [0x82, 0x74, 0x23, 0xee, 0x40, 0xb6, 0x75, 0xf7, 0x56, 0xeb, 0x5f, 0xe0],
    [0xab, 0xe1, 0x97, 0xc4, 0x84, 0xcb, 0x74, 0x75, 0x71, 0x44, 0xa9, 0xa0],
    [0x2b, 0x50, 0x0e, 0x4b, 0xc0, 0xec, 0x5a, 0x6d, 0x2b, 0xdb, 0xdd, 0x00],
    [0xc4, 0x74, 0xaa, 0x53, 0xd7, 0x02, 0x18, 0x76, 0x16, 0x69, 0x36, 0x00],
    [0x8e, 0xba, 0x1a, 0x13, 0xdb, 0x33, 0x90, 0xbd, 0x67, 0x18, 0xce, 0xc0],
    [0x75, 0x38, 0x44, 0x67, 0x3a, 0x27, 0x78, 0x2c, 0xc4, 0x20, 0x12, 0xe0],
    [0x06, 0xff, 0x83, 0xa1, 0x45, 0xc3, 0x70, 0x35, 0xa5, 0xc1, 0x26, 0x80],
    [0x3b, 0x37, 0x41, 0x78, 0x58, 0xcc, 0x2d, 0xd3, 0x3e, 0xc3, 0xf6, 0x20],
    [0x9a, 0x4a, 0x5a, 0x28, 0xee, 0x17, 0xca, 0x9c, 0x32, 0x48, 0x42, 0xc0],
    [0xbc, 0x29, 0xf4, 0x65, 0x30, 0x9c, 0x97, 0x7e, 0x89, 0x61, 0x0a, 0x40],
    [0x26, 0x63, 0xae, 0x6d, 0xdf, 0x8b, 0x5c, 0xe2, 0xbb, 0x29, 0x48, 0x80],
    [0x46, 0xf2, 0x31, 0xef, 0xe4, 0x57, 0x03, 0x4c, 0x18, 0x14, 0x41, 0x80],
    [0x3f, 0xb2, 0xce, 0x85, 0xab, 0xe9, 0xb0, 0xc7, 0x2e, 0x06, 0xfb, 0xe0],
    [0xde, 0x87, 0x48, 0x1f, 0x28, 0x2c, 0x15, 0x39, 0x71, 0xa0, 0xa2, 0xe0],
    [0xfc, 0xd7, 0xcc, 0xf2, 0x3c, 0x69, 0xfa, 0x99, 0xbb, 0xa1, 0x41, 0x20],
    [0xf0, 0x26, 0x14, 0x47, 0xe9, 0x49, 0x0c, 0xa8, 0xe4, 0x74, 0xce, 0xc0],
    [0x44, 0x10, 0x11, 0x58, 0x18, 0x19, 0x6f, 0x95, 0xcd, 0xd7, 0x01, 0x20],
    [0x08, 0x8f, 0xc3, 0x1d, 0xf4, 0xbf, 0xbd, 0xe2, 0xa4, 0xea, 0xfb, 0x40],
    [0xb8, 0xfe, 0xf1, 0xb6, 0x30, 0x77, 0x29, 0xfb, 0x0a, 0x07, 0x8c, 0x00],
    [0x5a, 0xfe, 0xa7, 0xac, 0xcc, 0xb7, 0x7b, 0xbc, 0x9d, 0x99, 0xa9, 0x00],
    [0x49, 0xa7, 0x01, 0x6a, 0xc6, 0x53, 0xf6, 0x5e, 0xcd, 0xc9, 0x07, 0x60],
    [0x19, 0x44, 0xd0, 0x85, 0xbe, 0x4e, 0x7d, 0xa8, 0xd6, 0xcc, 0x7d, 0x00],
    [0x25, 0x1f, 0x62, 0xad, 0xc4, 0x03, 0x2f, 0x0e, 0xe7, 0x14, 0x00, 0x20],
    [0x56, 0x47, 0x1f, 0x87, 0x02, 0xa0, 0x72, 0x1e, 0x00, 0xb1, 0x2b, 0x80],
    [0x2b, 0x8e, 0x49, 0x23, 0xf2, 0xdd, 0x51, 0xe2, 0xd5, 0x37, 0xfa, 0x00],
    [0x6b, 0x55, 0x0a, 0x40, 0xa6, 0x6f, 0x47, 0x55, 0xde, 0x95, 0xc2, 0x60],
    [0xa1, 0x8a, 0xd2, 0x8d, 0x4e, 0x27, 0xfe, 0x92, 0xa4, 0xf6, 0xc8, 0x40],
    [0x10, 0xc2, 0xe5, 0x86, 0x38, 0x8c, 0xb8, 0x2a, 0x3d, 0x80, 0x75, 0x80],
    [0xef, 0x34, 0xa4, 0x18, 0x17, 0xee, 0x02, 0x13, 0x3d, 0xb2, 0xeb, 0x00],
    [0x7e, 0x9c, 0x0c, 0x54, 0x32, 0x5a, 0x9c, 0x15, 0x83, 0x6e, 0x00, 0x00],
    [0x36, 0x93, 0xe5, 0x72, 0xd1, 0xfd, 0xe4, 0xcd, 0xf0, 0x79, 0xe8, 0x60],
    [0xbf, 0xb2, 0xce, 0xc5, 0xab, 0xe1, 0xb0, 0xc7, 0x2e, 0x07, 0xfb, 0xe0],
    [0x7e, 0xe1, 0x82, 0x30, 0xc5, 0x83, 0xcc, 0xcc, 0x57, 0xd4, 0xb0, 0x80],
    [0xa0, 0x66, 0xcb, 0x2f, 0xed, 0xaf, 0xc9, 0xf5, 0x26, 0x64, 0x12, 0x60],
    [0xbb, 0x23, 0x72, 0x5a, 0xbc, 0x47, 0xcc, 0x5f, 0x4c, 0xc4, 0xcd, 0x20],
    [0xde, 0xd9, 0xdb, 0xa3, 0xbe, 0xe4, 0x0c, 0x59, 0xb5, 0x60, 0x9b, 0x40],
    [0xd9, 0xa7, 0x01, 0x6a, 0xc6, 0x53, 0xe6, 0xde, 0xcd, 0xc9, 0x03, 0x60],
    [0x9a, 0xd4, 0x6a, 0xed, 0x5f, 0x70, 0x7f, 0x28, 0x0a, 0xb5, 0xfc, 0x40],
    [0xe5, 0x92, 0x1c, 0x77, 0x82, 0x25, 0x87, 0x31, 0x6d, 0x7d, 0x3c, 0x20],
    [0x4f, 0x14, 0xda, 0x82, 0x42, 0xa8, 0xb8, 0x6d, 0xca, 0x73, 0x35, 0x20],
    [0x8b, 0x8b, 0x50, 0x7a, 0xd4, 0x67, 0xd4, 0x44, 0x1d, 0xf7, 0x70, 0xe0],
    [0x22, 0x83, 0x1c, 0x9c, 0xf1, 0x16, 0x94, 0x67, 0xad, 0x04, 0xb6, 0x80],
    [0x21, 0x3b, 0x83, 0x8f, 0xe2, 0xae, 0x54, 0xc3, 0x8e, 0xe7, 0x18, 0x00],
    [0x5d, 0x92, 0x6b, 0x6d, 0xd7, 0x1f, 0x08, 0x51, 0x81, 0xa4, 0xe1, 0x20],
    [0x66, 0xab, 0x79, 0xd4, 0xb2, 0x9e, 0xe6, 0xe6, 0x95, 0x09, 0xe5, 0x60],
    [0x95, 0x81, 0x48, 0x68, 0x2d, 0x74, 0x8a, 0x38, 0xdd, 0x68, 0xba, 0xa0],
    [0xb8, 0xce, 0x02, 0x0c, 0xf0, 0x69, 0xc3, 0x2a, 0x72, 0x3a, 0xb1, 0x40],
    [0xf4, 0x33, 0x1d, 0x6d, 0x46, 0x16, 0x07, 0xe9, 0x57, 0x52, 0x74, 0x60],
    [0x6d, 0xa2, 0x3b, 0xa4, 0x24, 0xb9, 0x59, 0x61, 0x33, 0xcf, 0x9c, 0x80],
    [0xa6, 0x36, 0xbc, 0xbc, 0x7b, 0x30, 0xc5, 0xfb, 0xea, 0xe6, 0x7f, 0xe0],
    [0x5c, 0xb0, 0xd8, 0x6a, 0x07, 0xdf, 0x65, 0x4a, 0x90, 0x89, 0xa2, 0x00],
    [0xf1, 0x1f, 0x10, 0x68, 0x48, 0x78, 0x0f, 0xc9, 0xec, 0xdd, 0x80, 0xa0],
    [0x1f, 0xbb, 0x53, 0x64, 0xfb, 0x8d, 0x2c, 0x9d, 0x73, 0x0d, 0x5b, 0xa0],
    [0xfc, 0xb8, 0x6b, 0xc7, 0x0a, 0x50, 0xc9, 0xd0, 0x2a, 0x5d, 0x03, 0x40],
    [0xa5, 0x34, 0x43, 0x30, 0x29, 0xea, 0xc1, 0x5f, 0x32, 0x2e, 0x34, 0xc0],
    [0xc9, 0x89, 0xd9, 0xc7, 0xc3, 0xd3, 0xb8, 0xc5, 0x5d, 0x75, 0x13, 0x00],
    [0x7b, 0xb3, 0x8b, 0x2f, 0x01, 0x86, 0xd4, 0x66, 0x43, 0xae, 0x96, 0x20],
    [0x26, 0x44, 0xeb, 0xad, 0xeb, 0x44, 0xb9, 0x46, 0x7d, 0x1f, 0x42, 0xc0],
    [0x60, 0x8c, 0xc8, 0x57, 0x59, 0x4b, 0xfb, 0xb5, 0x5d, 0x69, 0x60, 0x00],
];

const A1: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const A2: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const A3: &[u8] = b"0123456789";
const A4: &[u8] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ";

fn idx(alpha: &[u8], c: u8) -> Option<u32> {
    alpha.iter().position(|&a| a == c).map(|p| p as u32)
}

fn is_letters(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_uppercase())
}

fn is_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

fn is_grid4(g: &str) -> bool {
    let b = g.as_bytes();
    b.len() == 4
        && (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit()
}

/// Standard call (no suffix) to its 28-bit number without offsets.
fn pack_basecall(call: &str) -> Option<u32> {
    let c = call.as_bytes();
    let len = c.len();
    if len < 3 {
        return None;
    }
    let mut c6: Vec<u8> = Vec::with_capacity(6);
    if call.starts_with("3DA0") && len > 4 && len <= 7 {
        c6.extend_from_slice(b"3D0");
        c6.extend_from_slice(&c[4..]);
    } else if call.starts_with("3X") && len > 2 && c[2].is_ascii_alphabetic() && len <= 7 {
        c6.push(b'Q');
        c6.extend_from_slice(&c[2..]);
    } else if c[2].is_ascii_digit() && len <= 6 {
        c6.extend_from_slice(c);
    } else if c[1].is_ascii_digit() && len <= 5 {
        c6.push(b' ');
        c6.extend_from_slice(c);
    } else {
        return None;
    }
    while c6.len() < 6 {
        c6.push(b' ');
    }
    if c6.len() > 6 {
        return None;
    }
    let i0 = idx(A1, c6[0])?;
    let i1 = idx(A2, c6[1])?;
    let i2 = idx(A3, c6[2])?;
    let i3 = idx(A4, c6[3])?;
    let i4 = idx(A4, c6[4])?;
    let i5 = idx(A4, c6[5])?;
    // The letters after the digit must be a run without spaces inside.
    for k in 3..5 {
        if c6[k] == b' ' && c6[k + 1] != b' ' {
            return None;
        }
    }
    Some((((i0 * 36 + i1) * 10 + i2) * 27 + i3) * 27 * 27 + i4 * 27 + i5)
}

fn pack28(t: &str) -> Option<u32> {
    match t {
        "DE" => Some(0),
        "QRZ" => Some(1),
        "CQ" => Some(2),
        _ => pack_basecall(t).map(|n| NTOKENS + MAX22 + n),
    }
}

fn strip_suffix(c: &str) -> (&str, u32) {
    if c.len() > 2 && c.ends_with("/R") {
        (&c[..c.len() - 2], 1)
    } else if c.len() > 2 && c.ends_with("/P") {
        (&c[..c.len() - 2], 2)
    } else {
        (c, 0)
    }
}

/// Grid / report field to (g15, R bit).
fn pack_grid(t: &[&str]) -> Option<(u32, u32)> {
    match t.len() {
        0 => return Some((MAXGRID4 + 1, 0)),
        1 | 2 => {}
        _ => return None,
    }
    let mut ir = 0;
    let a = if t.len() == 2 {
        if t[0] != "R" || !is_grid4(t[1]) {
            return None;
        }
        ir = 1;
        t[1]
    } else {
        t[0]
    };
    match a {
        "RRR" => return Some((MAXGRID4 + 2, ir)),
        "RR73" => return Some((MAXGRID4 + 3, ir)),
        "73" => return Some((MAXGRID4 + 4, ir)),
        _ => {}
    }
    if is_grid4(a) {
        let b = a.as_bytes();
        let g = (((b[0] - b'A') as u32 * 18 + (b[1] - b'A') as u32) * 10 + (b[2] - b'0') as u32)
            * 10
            + (b[3] - b'0') as u32;
        return Some((g, ir));
    }
    let mut r = a;
    if r.len() >= 2 && r.starts_with('R') && (r.as_bytes()[1] == b'+' || r.as_bytes()[1] == b'-') {
        ir = 1;
        r = &r[1..];
    }
    if (2..=3).contains(&r.len())
        && (r.starts_with('+') || r.starts_with('-'))
        && is_digits(&r[1..])
    {
        let mut dd: i32 = r[1..].parse().ok()?;
        if r.starts_with('-') {
            dd = -dd;
        }
        if !(-50..=49).contains(&dd) {
            return None;
        }
        let mut irpt = 35 + dd;
        if irpt < 5 {
            irpt += 101;
        }
        return Some((MAXGRID4 + irpt as u32, ir));
    }
    None
}

fn put_bits(b: &mut [u8; 77], pos: usize, n: usize, v: u64) {
    for i in 0..n {
        b[pos + i] = ((v >> (n - 1 - i)) & 1) as u8;
    }
}

fn get_bits(b: &[u8; 77], pos: usize, n: usize) -> u64 {
    let mut v = 0u64;
    for i in 0..n {
        v = (v << 1) | (b[pos + i] & 1) as u64;
    }
    v
}

const UNSUPPORTED: &str = "unsupported FT8 message: only standard messages are supported \
(CQ CALL GRID, CALL1 CALL2 GRID, CALL1 CALL2 -12 / R-12, CALL1 CALL2 RRR / RR73 / 73); \
no free text, telemetry, hashed or non-standard calls";

fn pack77_bits(text: &str) -> Result<[u8; 77], String> {
    let up = text.to_ascii_uppercase();
    let t: Vec<&str> = up.split_whitespace().collect();
    if t.len() < 2 {
        return Err(UNSUPPORTED.to_string());
    }
    let (ca, sa) = if t[0] == "CQ" { ("CQ", 0) } else { strip_suffix(t[0]) };
    let (cb, sb) = strip_suffix(t[1]);
    if (sa == 1 && sb == 2) || (sa == 2 && sb == 1) {
        return Err(UNSUPPORTED.to_string());
    }
    let na = pack28(ca).ok_or_else(|| UNSUPPORTED.to_string())?;
    let nb = pack28(cb).ok_or_else(|| UNSUPPORTED.to_string())?;
    if nb < NTOKENS {
        return Err(UNSUPPORTED.to_string());
    }
    let (g, ir) = pack_grid(&t[2..]).ok_or_else(|| UNSUPPORTED.to_string())?;
    if na <= 2 && ir != 0 {
        return Err(UNSUPPORTED.to_string());
    }
    let i3 = if sa == 2 || sb == 2 { 2 } else { 1 };
    let mut b = [0u8; 77];
    put_bits(&mut b, 0, 28, na as u64);
    b[28] = (sa != 0) as u8;
    put_bits(&mut b, 29, 28, nb as u64);
    b[57] = (sb != 0) as u8;
    b[58] = ir as u8;
    put_bits(&mut b, 59, 15, g as u64);
    put_bits(&mut b, 74, 3, i3);
    Ok(b)
}

/// Packs a standard message into 77 bits, MSB first, in bytes 0..=9 (the last
/// 3 bits of byte 9 are zero padding).
pub fn pack_message(text: &str) -> Result<[u8; 10], String> {
    let b = pack77_bits(text)?;
    let mut out = [0u8; 10];
    for (i, &bit) in b.iter().enumerate() {
        out[i / 8] |= bit << (7 - i % 8);
    }
    Ok(out)
}

fn unpack_bits(packed: &[u8; 10]) -> [u8; 77] {
    let mut b = [0u8; 77];
    for (i, v) in b.iter_mut().enumerate() {
        *v = (packed[i / 8] >> (7 - i % 8)) & 1;
    }
    b
}

fn unpack28(n: u32, suffix: bool, i3: u64) -> Result<String, String> {
    if n < NTOKENS {
        return match n {
            0 => Ok("DE".into()),
            1 => Ok("QRZ".into()),
            2 => Ok("CQ".into()),
            _ => Err(UNSUPPORTED.to_string()),
        };
    }
    let mut n = n - NTOKENS;
    if n < MAX22 {
        return Err("hashed callsigns are not supported".to_string());
    }
    n -= MAX22;
    let mut c = [b' '; 6];
    c[5] = A4[(n % 27) as usize];
    n /= 27;
    c[4] = A4[(n % 27) as usize];
    n /= 27;
    c[3] = A4[(n % 27) as usize];
    n /= 27;
    c[2] = A3[(n % 10) as usize];
    n /= 10;
    c[1] = A2[(n % 36) as usize];
    n /= 36;
    if n >= 37 {
        return Err("invalid callsign field".to_string());
    }
    c[0] = A1[n as usize];
    let mut s = String::from_utf8_lossy(&c).trim().to_string();
    if s.len() >= 4 && s.starts_with("3D0") {
        s = format!("3DA0{}", &s[3..]);
    } else if s.len() >= 2 && s.starts_with('Q') && s.as_bytes()[1].is_ascii_alphabetic() {
        s = format!("3X{}", &s[1..]);
    }
    if s.is_empty() || s.contains(' ') {
        return Err("invalid callsign field".to_string());
    }
    if suffix {
        s.push_str(if i3 == 1 { "/R" } else { "/P" });
    }
    Ok(s)
}

/// Unpacks a standard message packed by [`pack_message`].
pub fn unpack_message(packed: &[u8; 10]) -> Result<String, String> {
    let b = unpack_bits(packed);
    let i3 = get_bits(&b, 74, 3);
    if i3 != 1 && i3 != 2 {
        return Err(UNSUPPORTED.to_string());
    }
    let na = get_bits(&b, 0, 28) as u32;
    let sa = b[28] != 0;
    let nb = get_bits(&b, 29, 28) as u32;
    let sb = b[57] != 0;
    let ir = b[58] != 0;
    let g = get_bits(&b, 59, 15) as u32;
    let a = unpack28(na, sa, i3)?;
    let c = unpack28(nb, sb, i3)?;
    let mut out = format!("{a} {c}");
    if g < MAXGRID4 {
        let g4 = [
            b'A' + (g / 1800) as u8,
            b'A' + ((g / 100) % 18) as u8,
            b'0' + ((g / 10) % 10) as u8,
            b'0' + (g % 10) as u8,
        ];
        if ir {
            out.push_str(" R");
        }
        out.push(' ');
        out.push_str(std::str::from_utf8(&g4).unwrap_or("????"));
    } else {
        let irpt = (g - MAXGRID4) as i32;
        match irpt {
            1 => {}
            2 => out.push_str(" RRR"),
            3 => out.push_str(" RR73"),
            4 => out.push_str(" 73"),
            _ => {
                let mut dd = irpt - 35;
                if dd > 49 {
                    dd -= 101;
                }
                out.push_str(&format!(" {}{:+03}", if ir { "R" } else { "" }, dd));
            }
        }
    }
    Ok(out)
}

/// CRC-14 (polynomial 0x2757) of 77 message bits (one bit per byte), as
/// WSJT-X: the message followed by zero bits, shifted through a 14-bit
/// register.
fn crc14(bits77: &[u8; 77]) -> u16 {
    let mut r: u32 = 0;
    for i in 0..96 {
        let inb = if i < 77 { (bits77[i] & 1) as u32 } else { 0 };
        let top = (r >> 13) & 1;
        r = ((r << 1) | inb) & 0x3FFF;
        if top != 0 {
            r ^= 0x2757;
        }
    }
    r as u16
}

/// 77 message bits to the 174-bit LDPC codeword (message, CRC-14, 83 parity).
fn encode174(bits77: &[u8; 77]) -> [u8; 174] {
    let mut cw = [0u8; 174];
    for i in 0..77 {
        cw[i] = bits77[i] & 1;
    }
    let c = crc14(bits77);
    for i in 0..14 {
        cw[77 + i] = ((c >> (13 - i)) & 1) as u8;
    }
    for (r, row) in LDPC_GEN.iter().enumerate() {
        let mut s = 0u8;
        for j in 0..91 {
            if (row[j / 8] >> (7 - j % 8)) & 1 != 0 {
                s ^= cw[j];
            }
        }
        cw[91 + r] = s;
    }
    cw
}

/// 77 packed bits to the 79 FT8 channel symbols (tones 0..=7): Costas arrays
/// at symbols 0..7, 36..43 and 72..79, 58 Gray-mapped data symbols between.
pub fn encode_symbols(packed: &[u8; 10]) -> [u8; 79] {
    let cw = encode174(&unpack_bits(packed));
    let mut t = [0u8; 79];
    for k in 0..7 {
        t[k] = COSTAS[k];
        t[36 + k] = COSTAS[k];
        t[72 + k] = COSTAS[k];
    }
    for j in 0..58 {
        let v = (cw[3 * j] * 4 + cw[3 * j + 1] * 2 + cw[3 * j + 2]) as usize;
        let pos = if j < 29 { 7 + j } else { 43 + j - 29 };
        t[pos] = GRAY[v];
    }
    t
}

/// Per-sample envelope and phase of the 8-GFSK signal. The Gaussian pulse
/// (BT 2.0) is applied to the tone deviation; the first and last symbols are
/// extended so the pulse tails are complete; the first and last 1/8 symbol
/// ramp with a raised cosine.
fn gfsk_track(tones: &[u8; 79], base_hz: f64, rate: f64) -> Vec<(f64, f64)> {
    let n = (NUM_SYMBOLS as f64 * SYMBOL_SECONDS * rate).round() as usize;
    let sym_samples = SYMBOL_SECONDS * rate;
    let pi = std::f64::consts::PI;
    let c = pi * (2.0 / std::f64::consts::LN_2).sqrt();
    let pulse = |x: f64| 0.5 * (erf(c * BT * (x + 0.5)) - erf(c * BT * (x - 0.5)));
    let ext = |k: i64| -> f64 { tones[k.clamp(0, NUM_SYMBOLS as i64 - 1) as usize] as f64 };
    let total = NUM_SYMBOLS as f64;
    let ramp = 1.0 / 8.0;
    let mut out = Vec::with_capacity(n);
    let mut ph = 0.0f64;
    for i in 0..n {
        let u = i as f64 / sym_samples;
        let k0 = u.floor() as i64;
        let mut dev = 0.0;
        for k in (k0 - 2)..=(k0 + 2) {
            dev += ext(k) * pulse(u - k as f64 - 0.5);
        }
        let env = if u < ramp {
            0.5 * (1.0 - (pi * u / ramp).cos())
        } else if u > total - ramp {
            0.5 * (1.0 - (pi * (total - u) / ramp).cos())
        } else {
            1.0
        };
        out.push((env, ph));
        ph += 2.0 * pi * (base_hz + TONE_SPACING_HZ * dev) / rate;
        if ph > 1e4 {
            ph %= 2.0 * pi;
        }
    }
    out
}

/// Error function, Abramowitz and Stegun 7.1.26 (max error about 1.5e-7,
/// ample for a pulse shape; std has no erf).
fn erf(x: f64) -> f64 {
    let s = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.3275911 * x);
    let y = 1.0
        - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t
            + 0.254829592)
            * t
            * (-x * x).exp();
    s * y
}

/// Real audio of one transmission (12.64 s at `sample_rate_hz`), tone 0 at
/// `base_hz`, tone k at `base_hz + 6.25 k` Hz; peak amplitude at most 1.0.
pub fn synthesize_audio(tones: &[u8; 79], base_hz: f64, sample_rate_hz: f64) -> Vec<f32> {
    gfsk_track(tones, base_hz, sample_rate_hz)
        .into_iter()
        .map(|(env, ph)| (env * ph.cos()) as f32)
        .collect()
}

/// Complex baseband of one transmission, the carrier of tone 0 at `base_hz`
/// (an offset from the centre of the baseband).
pub fn encode_to_baseband(text: &str, base_hz: f64, sample_rate_hz: f64) -> Result<Vec<C>, String> {
    let packed = pack_message(text)?;
    let tones = encode_symbols(&packed);
    Ok(gfsk_track(&tones, base_hz, sample_rate_hz)
        .into_iter()
        .map(|(env, ph)| C::new(env * ph.cos(), env * ph.sin()))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The codeword bits (1-origin, 0 = unused) of each parity check.
    const LDPC_NM: [[u8; 7]; 83] = [
        [4, 31, 59, 91, 92, 96, 153],
        [5, 32, 60, 93, 115, 146, 0],
        [6, 24, 61, 94, 122, 151, 0],
        [7, 33, 62, 95, 96, 143, 0],
        [8, 25, 63, 83, 93, 96, 148],
        [6, 32, 64, 97, 126, 138, 0],
        [5, 34, 65, 78, 98, 107, 154],
        [9, 35, 66, 99, 139, 146, 0],
        [10, 36, 67, 100, 107, 126, 0],
        [11, 37, 67, 87, 101, 139, 158],
        [12, 38, 68, 102, 105, 155, 0],
        [13, 39, 69, 103, 149, 162, 0],
        [8, 40, 70, 82, 104, 114, 145],
        [14, 41, 71, 88, 102, 123, 156],
        [15, 42, 59, 106, 123, 159, 0],
        [1, 33, 72, 106, 107, 157, 0],
        [16, 43, 73, 108, 141, 160, 0],
        [17, 37, 74, 81, 109, 131, 154],
        [11, 44, 75, 110, 121, 166, 0],
        [45, 55, 64, 111, 130, 161, 173],
        [8, 46, 71, 112, 119, 166, 0],
        [18, 36, 76, 89, 113, 114, 143],
        [19, 38, 77, 104, 116, 163, 0],
        [20, 47, 70, 92, 138, 165, 0],
        [2, 48, 74, 113, 128, 160, 0],
        [21, 45, 78, 83, 117, 121, 151],
        [22, 47, 58, 118, 127, 164, 0],
        [16, 39, 62, 112, 134, 158, 0],
        [23, 43, 79, 120, 131, 145, 0],
        [19, 35, 59, 73, 110, 125, 161],
        [20, 36, 63, 94, 136, 161, 0],
        [14, 31, 79, 98, 132, 164, 0],
        [3, 44, 80, 124, 127, 169, 0],
        [19, 46, 81, 117, 135, 167, 0],
        [7, 49, 58, 90, 100, 105, 168],
        [12, 50, 61, 118, 119, 144, 0],
        [13, 51, 64, 114, 118, 157, 0],
        [24, 52, 76, 129, 148, 149, 0],
        [25, 53, 69, 90, 101, 130, 156],
        [20, 46, 65, 80, 120, 140, 170],
        [21, 54, 77, 100, 140, 171, 0],
        [35, 82, 133, 142, 171, 174, 0],
        [14, 30, 83, 113, 125, 170, 0],
        [4, 29, 68, 120, 134, 173, 0],
        [1, 4, 52, 57, 86, 136, 152],
        [26, 51, 56, 91, 122, 137, 168],
        [52, 84, 110, 115, 145, 168, 0],
        [7, 50, 81, 99, 132, 173, 0],
        [23, 55, 67, 95, 172, 174, 0],
        [26, 41, 77, 109, 141, 148, 0],
        [2, 27, 41, 61, 62, 115, 133],
        [27, 40, 56, 124, 125, 126, 0],
        [18, 49, 55, 124, 141, 167, 0],
        [6, 33, 85, 108, 116, 156, 0],
        [28, 48, 70, 85, 105, 129, 158],
        [9, 54, 63, 131, 147, 155, 0],
        [22, 53, 68, 109, 121, 174, 0],
        [3, 13, 48, 78, 95, 123, 0],
        [31, 69, 133, 150, 155, 169, 0],
        [12, 43, 66, 89, 97, 135, 159],
        [5, 39, 75, 102, 136, 167, 0],
        [2, 54, 86, 101, 135, 164, 0],
        [15, 56, 87, 108, 119, 171, 0],
        [10, 44, 82, 91, 111, 144, 149],
        [23, 34, 71, 94, 127, 153, 0],
        [11, 49, 88, 92, 142, 157, 0],
        [29, 34, 87, 97, 147, 162, 0],
        [30, 50, 60, 86, 137, 142, 162],
        [10, 53, 66, 84, 112, 128, 165],
        [22, 57, 85, 93, 140, 159, 0],
        [28, 32, 72, 103, 132, 166, 0],
        [28, 29, 84, 88, 117, 143, 150],
        [1, 26, 45, 80, 128, 147, 0],
        [17, 27, 89, 103, 116, 153, 0],
        [51, 57, 98, 163, 165, 172, 0],
        [21, 37, 73, 138, 152, 169, 0],
        [16, 47, 76, 130, 137, 154, 0],
        [3, 24, 30, 72, 104, 139, 0],
        [9, 40, 90, 106, 134, 151, 0],
        [15, 58, 60, 74, 111, 150, 163],
        [18, 42, 79, 144, 146, 152, 0],
        [25, 38, 65, 99, 122, 160, 0],
        [17, 42, 75, 129, 170, 172, 0],
    ];

    fn inv_gray(t: u8) -> u8 {
        GRAY.iter().position(|&g| g == t).unwrap() as u8
    }

    fn codeword_from_tones(t: &[u8; 79]) -> [u8; 174] {
        let mut cw = [0u8; 174];
        for j in 0..58 {
            let pos = if j < 29 { 7 + j } else { 43 + j - 29 };
            let v = inv_gray(t[pos]);
            cw[3 * j] = (v >> 2) & 1;
            cw[3 * j + 1] = (v >> 1) & 1;
            cw[3 * j + 2] = v & 1;
        }
        cw
    }

    #[test]
    fn costas_positions() {
        let p = pack_message("CQ K1ABC FN42").unwrap();
        let t = encode_symbols(&p);
        let want = [3u8, 1, 4, 0, 6, 5, 2];
        for base in [0usize, 36, 72] {
            assert_eq!(&t[base..base + 7], &want);
        }
    }

    #[test]
    fn symbols_in_range() {
        for m in ["CQ K1ABC FN42", "K1ABC W9XYZ -12", "W9XYZ K1ABC RR73"] {
            let t = encode_symbols(&pack_message(m).unwrap());
            assert!(t.iter().all(|&s| s < 8));
        }
    }

    #[test]
    fn crc14_hand_checked() {
        assert_eq!(crc14(&[0u8; 77]), 0);
        // Only the last message bit set: WSJT-X runs the CRC over the 77
        // bits plus 5 pad bits plus 14 augmentation bits, so the last bit is
        // followed by 19 zeros and the register is x^19 mod (x^14 + 0x2757).
        // By hand (each step shifts left and xors 0x6757 when bit 14 is set):
        // x^14 = 0x2757, x^15 = 0x29F9, x^16 = 0x34A5, x^17 = 0x0E1D,
        // x^18 = 0x1C3A, x^19 = 0x3874. (An earlier version of this test
        // had an arithmetic slip at x^15 and expected 0x259B.)
        let mut b = [0u8; 77];
        b[76] = 1;
        assert_eq!(crc14(&b), 0x3874);
    }

    #[test]
    fn codeword_satisfies_parity_checks() {
        for m in ["CQ K1ABC FN42", "K1ABC W9XYZ R-09", "CQ DL1ABC JO62"] {
            let packed = pack_message(m).unwrap();
            let cw = codeword_from_tones(&encode_symbols(&packed));
            assert_eq!(&cw[..77], &unpack_bits(&packed)[..]);
            for row in LDPC_NM.iter() {
                let mut s = 0u8;
                for &i in row.iter() {
                    if i != 0 {
                        s ^= cw[i as usize - 1];
                    }
                }
                assert_eq!(s, 0, "parity check failed for {m}");
            }
        }
    }

    #[test]
    fn pack_is_deterministic_and_roundtrips() {
        assert_eq!(pack_message("CQ K1ABC FN42"), pack_message("cq k1abc fn42"));
        for m in [
            "CQ K1ABC FN42",
            "K1ABC W9XYZ EN37",
            "K1ABC W9XYZ -12",
            "W9XYZ K1ABC R-09",
            "K1ABC W9XYZ +05",
            "K1ABC W9XYZ RRR",
            "K1ABC W9XYZ RR73",
            "K1ABC W9XYZ 73",
            "K1ABC/R W9XYZ RR73",
            "DL1ABC G4ABC/P JO62",
            "CQ 3DA0XY KG33",
        ] {
            let p = pack_message(m).unwrap();
            assert_eq!(unpack_message(&p).unwrap(), m, "round trip of {m}");
            assert_eq!(p[9] & 0x07, 0, "padding bits are zero");
        }
    }

    #[test]
    fn rejects_unsupported() {
        for m in ["HELLO WORLD", "CQ", "K1ABC", "K1ABC W9XYZ FN99X", "K1ABC/R W9XYZ/P 73"] {
            assert!(pack_message(m).is_err(), "{m}");
        }
        assert!(pack_message("CQ K1ABC").is_ok());
        let e = pack_message("TNX FOR QSO 73").unwrap_err();
        assert!(e.contains("standard"));
    }

    #[test]
    fn audio_length_and_amplitude() {
        let t = encode_symbols(&pack_message("CQ K1ABC FN42").unwrap());
        let a = synthesize_audio(&t, 1000.0, 12000.0);
        assert_eq!(a.len(), (12.64f64 * 12000.0).round() as usize);
        let peak = a.iter().fold(0f32, |m, v| m.max(v.abs()));
        assert!(peak <= 1.0 && peak > 0.9);
    }

    #[test]
    fn spectrum_is_in_band() {
        let rate = 12000.0;
        let base = 1000.0;
        let t = encode_symbols(&pack_message("CQ K1ABC FN42").unwrap());
        let a = synthesize_audio(&t, base, rate);
        let power = |f: f64| -> f64 {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            let w = 2.0 * std::f64::consts::PI * f / rate;
            for (n, &v) in a.iter().enumerate() {
                re += v as f64 * (w * n as f64).cos();
                im += v as f64 * (w * n as f64).sin();
            }
            re * re + im * im
        };
        let inband: f64 = (0..=9).map(|i| power(base + 5.0 * i as f64)).sum::<f64>() / 10.0;
        let outband: f64 = (0..10).map(|i| power(base + 120.0 + 25.0 * i as f64)).sum::<f64>() / 10.0;
        assert!(inband > 100.0 * outband, "in {inband} out {outband}");
    }

    #[test]
    fn baseband_matches_audio_shape() {
        let c = encode_to_baseband("CQ K1ABC FN42", 100.0, 12000.0).unwrap();
        assert_eq!(c.len(), (12.64f64 * 12000.0).round() as usize);
        assert!(c.iter().all(|z| z.norm_sqr() <= 1.0 + 1e-9));
        assert!(encode_to_baseband("not a message", 100.0, 12000.0).is_err());
    }
}
