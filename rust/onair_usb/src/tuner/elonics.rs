// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Elonics E4000, a zero-IF tuner.

use crate::link::{Link, Res, ERR_INVALID, ERR_IO};
use crate::transfer::UsbTransfer;

pub const ADDR: u8 = 0xc8;

/// Overall gains offered, tenths of a dB.
pub const GAINS: [i32; 14] = [-10, 15, 40, 65, 90, 115, 140, 165, 190, 215, 240, 290, 340, 420];

const INIT_WRITES: [(u8, u8); 15] = [
    (0x00, 0x07), (0x05, 0x00), (0x06, 0x00), (0x7a, 0x96), (0x7e, 0x01), (0x7f, 0xfe), (0x82, 0x00), (0x86, 0x50), (0x87, 0x20),
    (0x88, 0x01), (0x9f, 0x7f), (0xa0, 0x07), (0x1d, 0x10), (0x1e, 0x04), (0x1f, 0x1a),
];

/// (below Hz, band divider byte, output multiplier)
const DIVIDERS: [(u32, u8, u64); 10] = [
    (72_400_000, 0x0f, 48), (81_200_000, 0x0e, 40), (108_300_000, 0x0d, 32), (162_500_000, 0x0c, 24), (216_600_000, 0x0b, 16),
    (325_000_000, 0x0a, 12), (350_000_000, 0x09, 8), (432_000_000, 0x03, 8), (667_000_000, 0x02, 6), (1_200_000_000, 0x01, 4),
];

const UHF_MHZ: [u32; 16] = [360, 380, 405, 425, 450, 475, 505, 540, 575, 615, 670, 720, 760, 840, 890, 970];
const L_MHZ: [u32; 16] = [1300, 1320, 1360, 1410, 1445, 1460, 1490, 1530, 1560, 1590, 1640, 1660, 1680, 1700, 1720, 1750];

const MIXER_KHZ: [u32; 16] = [27000, 27000, 27000, 27000, 27000, 27000, 27000, 27000, 4600, 4200, 3800, 3400, 3300, 2700, 2300, 1900];
const RC_KHZ: [u32; 16] = [21400, 21000, 17600, 14700, 12400, 10600, 9000, 7700, 6400, 5300, 4400, 3400, 2600, 1800, 1200, 1000];
const CHANNEL_KHZ: [u32; 32] = [
    5500, 5300, 5000, 4800, 4600, 4400, 4300, 4100, 3900, 3800, 3700, 3600, 3400, 3300, 3200, 3100, 3000, 2950, 2900, 2800, 2750,
    2700, 2600, 2550, 2500, 2450, 2400, 2300, 2280, 2240, 2200, 2150,
];

/// LNA gain in tenths of a dB and its register code.
const LNA: [(i32, u8); 13] =
    [(-50, 0), (-25, 1), (0, 4), (25, 5), (50, 6), (75, 7), (100, 8), (125, 9), (150, 10), (175, 11), (200, 12), (250, 13), (300, 14)];

/// IF stages 1 to 6: register, lowest bit, field mask, gain in tenths of a dB by code.
const IF_STAGES: [(u8, u8, u8, &[i32]); 6] = [
    (0x16, 0, 0x01, &[-30, 60]),
    (0x16, 1, 0x06, &[0, 30, 60, 90]),
    (0x16, 3, 0x18, &[0, 30, 60, 90]),
    (0x16, 5, 0x60, &[0, 10, 20, 20]),
    (0x17, 0, 0x07, &[30, 60, 90, 120, 150]),
    (0x17, 3, 0x38, &[30, 60, 90, 120, 150]),
];

/// Read-modify-write of a field; nothing is written when it already holds the value.
fn field<T: UsbTransfer>(l: &mut Link<T>, reg: u8, mask: u8, value: u8) -> Res {
    let old = l.i2c_get(ADDR, reg)?;
    if old & mask == value & mask {
        return Ok(());
    }
    l.i2c_set(ADDR, reg, (old & !mask) | (value & mask))
}

/// Index of the entry nearest to `x`, the first one on a tie.
pub fn nearest(table: &[u32], x: u32) -> u8 {
    table.iter().enumerate().min_by_key(|(_, &v)| v.abs_diff(x)).map_or(0, |(i, _)| i as u8)
}

pub fn init<T: UsbTransfer>(l: &mut Link<T>) -> Res {
    // the first access after power up may go unacknowledged
    let _ = l.i2c_get(ADDR, 0x00);
    for (reg, v) in INIT_WRITES {
        l.i2c_set(ADDR, reg, v)?;
    }
    field(l, 0x1a, 0x0f, 0)?;
    field(l, 0x20, 0x01, 0)?;
    set_manual(l, false)?;
    for (i, gain) in [60, 0, 0, 0, 90, 90].into_iter().enumerate() {
        set_if_gain(l, i as i32 + 1, gain)?;
    }
    field(l, 0x11, 0xf0, nearest(&MIXER_KHZ, 1900) << 4)?;
    field(l, 0x11, 0x0f, nearest(&RC_KHZ, 1000))?;
    field(l, 0x12, 0x1f, nearest(&CHANNEL_KHZ, 2150))?;
    field(l, 0x12, 0x20, 0)?;
    for reg in [0x2d, 0x70, 0x71] {
        field(l, reg, 0x03, 0)?;
    }
    Ok(())
}

pub fn standby<T: UsbTransfer>(l: &mut Link<T>) -> Res {
    field(l, 0x00, 0x02, 0)
}

pub fn tune<T: UsbTransfer>(l: &mut Link<T>, freq: u32, xtal: u32) -> Res {
    if !(16_000_000..=30_000_000).contains(&xtal) {
        return Err(ERR_INVALID);
    }
    let (_, divider, r) = DIVIDERS.iter().copied().find(|d| freq < d.0).unwrap_or((u32::MAX, 0x00, 2));
    let (vco, osc) = (u64::from(freq) * r, u64::from(xtal));
    let z = u8::try_from(vco / osc).map_err(|_| ERR_INVALID)?;
    let x = ((vco % osc) * 65536 / osc) as u16;
    let achieved = ((osc * u64::from(z) + osc * u64::from(x) / 65536) / r) as u32;

    let [x_low, x_high] = x.to_le_bytes();
    for (reg, v) in [(0x0d, divider), (0x09, z), (0x0a, x_low), (0x0b, x_high)] {
        l.i2c_set(ADDR, reg, v)?;
    }
    let (band, bias): (u8, u8) = match achieved {
        f if f < 140_000_000 => (0, 3),
        f if f < 350_000_000 => (1, 3),
        f if f < 1_135_000_000 => (2, 3),
        _ => (3, 0),
    };
    l.i2c_set(ADDR, 0x78, bias)?;
    // the band takes effect only when the field is cleared before it is set
    field(l, 0x07, 0x06, 0)?;
    field(l, 0x07, 0x06, band << 1)?;
    let mhz_table = match band {
        2 => Some(&UHF_MHZ),
        3 => Some(&L_MHZ),
        _ => None,
    };
    let rf_filter = mhz_table.map_or(0, |t| nearest(&t.map(|m| m * 1_000_000), achieved));
    field(l, 0x10, 0x0f, rf_filter)?;
    if l.i2c_get(ADDR, 0x07)? & 1 == 0 {
        return Err(ERR_IO);
    }
    Ok(())
}

pub fn set_width<T: UsbTransfer>(l: &mut Link<T>, width: u32) -> Res {
    let khz = width / 1000;
    field(l, 0x11, 0xf0, nearest(&MIXER_KHZ, khz) << 4)?;
    field(l, 0x11, 0x0f, nearest(&RC_KHZ, khz))?;
    field(l, 0x12, 0x1f, nearest(&CHANNEL_KHZ, khz))
}

pub fn set_manual<T: UsbTransfer>(l: &mut Link<T>, manual: bool) -> Res {
    field(l, 0x1a, 0x0f, if manual { 0 } else { 9 })?;
    field(l, 0x20, 0x01, u8::from(!manual))?;
    if !manual {
        field(l, 0x24, 0x07, 0)?;
    }
    Ok(())
}

pub fn set_gain<T: UsbTransfer>(l: &mut Link<T>, total: i32) -> Res {
    let high_mixer = total > 340;
    let lna = total.saturating_sub(if high_mixer { 120 } else { 40 }).min(300);
    let code = LNA.iter().find(|e| e.0 == lna).ok_or(ERR_INVALID)?.1;
    field(l, 0x15, 0x01, u8::from(high_mixer))?;
    field(l, 0x14, 0x0f, code)
}

pub fn set_if_gain<T: UsbTransfer>(l: &mut Link<T>, stage: i32, gain: i32) -> Res {
    let index = usize::try_from(stage).ok().and_then(|s| s.checked_sub(1));
    let &(reg, shift, mask, table) = index.and_then(|i| IF_STAGES.get(i)).ok_or(ERR_INVALID)?;
    let code = table.iter().position(|&g| g == gain).ok_or(ERR_INVALID)?;
    field(l, reg, mask, (code as u8) << shift)
}
