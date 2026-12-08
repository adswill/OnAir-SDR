// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fitipower FC0013, a zero-IF tuner with a fixed 6 MHz filter.

use crate::link::{Link, Res, ERR_IO};
use crate::transfer::UsbTransfer;

pub const ADDR: u8 = 0xc6;

/// Gains offered, tenths of a dB.
pub const GAINS: [i32; 23] = [-99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67, 68, 70, 71, 179, 181, 182, 184, 186, 188, 191, 197];

/// Registers 0x01 to 0x15 at start.
const INIT: [u8; 21] =
    [0x09, 0x16, 0x00, 0x00, 0x17, 0x02, 0x2a, 0xff, 0x6e, 0xb8, 0x82, 0xfe, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x01];

const GAIN_CODES: [(i32, u8); 24] = [
    (-99, 0x02), (-73, 0x03), (-65, 0x05), (-63, 0x04), (-63, 0x00), (-60, 0x07), (-58, 0x01), (-54, 0x06), (58, 0x0f), (61, 0x0e),
    (63, 0x0d), (65, 0x0c), (67, 0x0b), (68, 0x0a), (70, 0x09), (71, 0x08), (179, 0x17), (181, 0x16), (182, 0x15), (184, 0x14),
    (186, 0x13), (188, 0x12), (191, 0x11), (197, 0x10),
];

/// Output multiplier and the base values of registers 5 and 6.
pub fn divider(freq: u32) -> (u8, u8, u8) {
    const ROWS: [(u32, u8, u8, u8); 10] = [
        (37_084_000, 96, 0x82, 0x00), (55_625_000, 64, 0x02, 0x02), (74_167_000, 48, 0x42, 0x00), (111_250_000, 32, 0x82, 0x02),
        (148_334_000, 24, 0x22, 0x00), (222_500_000, 16, 0x42, 0x02), (296_667_000, 12, 0x12, 0x00), (445_000_000, 8, 0x22, 0x02),
        (593_334_000, 6, 0x0a, 0x00), (950_000_000, 4, 0x12, 0x02),
    ];
    ROWS.iter().find(|r| freq < r.0).map_or((2, 0x0a, 0x02), |r| (r.1, r.2, r.3))
}

/// The VHF tracking filter bits of register 0x1d.
pub fn vhf_track_bits(freq: u32) -> u8 {
    const UP_TO: [(u32, u8); 6] =
        [(177_500_000, 0x1c), (184_500_000, 0x18), (191_500_000, 0x14), (198_500_000, 0x10), (205_500_000, 0x0c), (219_500_000, 0x08)];
    match UP_TO.iter().find(|r| freq <= r.0) {
        Some(r) => r.1,
        None if freq < 300_000_000 => 0x04,
        None => 0x1c,
    }
}

pub fn gain_code(gain: i32) -> u8 {
    GAIN_CODES.iter().find(|e| e.0 >= gain).unwrap_or(&GAIN_CODES[GAIN_CODES.len() - 1]).1
}

fn modify<T: UsbTransfer>(l: &mut Link<T>, reg: u8, mask: u8, value: u8) -> Res {
    let old = l.i2c_get(ADDR, reg)?;
    l.i2c_set(ADDR, reg, (old & !mask) | (value & mask))
}

pub fn init<T: UsbTransfer>(l: &mut Link<T>) -> Res {
    (1u8..).zip(INIT).try_for_each(|(reg, v)| l.i2c_set(ADDR, reg, v))
}

pub fn tune<T: UsbTransfer>(l: &mut Link<T>, freq: u32, xtal: u32) -> Res {
    modify(l, 0x1d, 0x1c, vhf_track_bits(freq))?;
    let vhf = freq < 300_000_000;
    modify(l, 0x07, 0x10, if vhf { 0x10 } else { 0x00 })?;
    modify(l, 0x14, 0xe0, if vhf { 0x00 } else { 0x40 })?;

    let (m, mut r5, mut r6) = divider(freq);
    let vco = u64::from(freq) * u64::from(m);
    let high_vco = vco >= 3_060_000_000;
    if high_vco {
        r6 |= 0x08;
    }
    let half = u64::from(xtal / 2);
    if half < 1000 {
        return Err(ERR_IO);
    }
    let x = (vco + half / 2) / half;
    let (mut p, mut a) = (x / 8, x % 8);
    if a < 2 {
        a += 8;
        p = p.checked_sub(1).ok_or(ERR_IO)?;
    }
    let (r1, r2) = if p > 31 { (a + 8 * (p - 31), 31) } else { (a, p) };
    if r1 > 15 || r2 < 11 {
        return Err(ERR_IO);
    }
    let mut q = (vco % half) / 1000 * 32768 / (half / 1000);
    if q >= 16384 {
        q += 32768;
    }
    let [q_high, q_low] = (q as u16).to_be_bytes();
    r6 = (r6 | 0x20) & !0xc0 | 0x80;
    r5 |= 0x07;
    for (reg, v) in (1u8..).zip([r1 as u8, r2 as u8, q_high, q_low, r5, r6]) {
        l.i2c_set(ADDR, reg, v)?;
    }
    modify(l, 0x11, 0x04, if m == 64 { 0x04 } else { 0x00 })?;

    // VCO calibration, then the other VCO range if the reading sits at the end of the selected one
    for v in [0x80, 0x00, 0x00] {
        l.i2c_set(ADDR, 0x0e, v)?;
    }
    let reading = l.i2c_get(ADDR, 0x0e)? & 0x3f;
    let switch = if high_vco { reading > 0x3c } else { reading < 0x02 };
    if switch {
        r6 ^= 0x08;
        for (reg, v) in [(0x06, r6), (0x0e, 0x80), (0x0e, 0x00)] {
            l.i2c_set(ADDR, reg, v)?;
        }
    }
    Ok(())
}

pub fn set_manual<T: UsbTransfer>(l: &mut Link<T>, manual: bool) -> Res {
    modify(l, 0x0d, 0x08, if manual { 0x08 } else { 0x00 })?;
    l.i2c_set(ADDR, 0x13, 0x0a)
}

pub fn set_gain<T: UsbTransfer>(l: &mut Link<T>, gain: i32) -> Res {
    modify(l, 0x14, 0x1f, gain_code(gain))
}
