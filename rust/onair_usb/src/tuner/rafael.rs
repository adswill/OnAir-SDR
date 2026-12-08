// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rafael Micro R820T / R820T2 / R828D: a low-IF tuner whose registers 0x05 and up are shadowed here.

use crate::link::{Link, Res, ERR_IO};
use crate::transfer::UsbTransfer;

pub const ADDR_R820T: u8 = 0x34;
pub const ADDR_R828D: u8 = 0x74;
/// IF after initialisation.
pub const DEFAULT_IF_HZ: u32 = 3_570_000;
const UPCONVERT_HZ: u32 = 28_800_000;

const FIRST_REG: u8 = 0x05;
const INIT_REGS: [u8; 30] = [
    0x83, 0x30, 0x75, 0xc0, 0x40, 0xd6, 0x6c, 0xf5, 0x63, 0x75, 0x68, 0x6c, 0x83, 0x80, 0x00, //
    0x0f, 0x00, 0xc0, 0x30, 0x48, 0xcc, 0x60, 0x00, 0x54, 0xae, 0x4a, 0xc0, 0x00, 0x00, 0x00,
];

type Op = (u8, u8, u8); // register, mask, value

const SYSTEM_SETUP: [Op; 17] = [
    (0x1d, 0xc7, 0xc5), (0x1c, 0xf8, 0x20), (0x0d, 0xff, 0x53), (0x0e, 0xff, 0x75), (0x05, 0x60, 0x00), (0x06, 0x08, 0x00),
    (0x11, 0x38, 0x38), (0x17, 0x30, 0x20), (0x0a, 0x60, 0x40), (0x1d, 0x38, 0x00), (0x1c, 0x04, 0x00), (0x06, 0x40, 0x00),
    (0x1a, 0x30, 0x30), (0x1d, 0x38, 0x18), (0x1c, 0x04, 0x04), (0x1e, 0x1f, 0x0e), (0x1a, 0x30, 0x20),
];

const STANDBY: [(u8, u8); 11] =
    [(0x06, 0xb1), (0x05, 0xa0), (0x07, 0x3a), (0x08, 0x40), (0x09, 0xc0), (0x0a, 0x36), (0x0c, 0x35), (0x0f, 0x68), (0x11, 0x03), (0x17, 0xf4), (0x19, 0x0c)];

/// Tracking filter rows: start in MHz, open drain, RF mux, tracking capacitors.
const TRACKING: [(u16, u8, u8, u8); 21] = [
    (0, 0x08, 0x02, 0xdf), (50, 0x08, 0x02, 0xbe), (55, 0x08, 0x02, 0x8b), (60, 0x08, 0x02, 0x7b), (65, 0x08, 0x02, 0x69),
    (70, 0x08, 0x02, 0x58), (75, 0x00, 0x02, 0x44), (80, 0x00, 0x02, 0x44), (90, 0x00, 0x02, 0x34), (100, 0x00, 0x02, 0x34),
    (110, 0x00, 0x02, 0x24), (120, 0x00, 0x02, 0x24), (140, 0x00, 0x02, 0x14), (180, 0x00, 0x02, 0x13), (220, 0x00, 0x02, 0x13),
    (250, 0x00, 0x02, 0x11), (280, 0x00, 0x02, 0x00), (310, 0x00, 0x41, 0x00), (450, 0x00, 0x41, 0x00), (588, 0x00, 0x40, 0x00),
    (650, 0x00, 0x40, 0x00),
];

/// Overall gains offered, tenths of a dB.
pub const GAINS: [i32; 29] =
    [0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496];
const LNA_STEPS: [i32; 16] = [0, 9, 13, 40, 38, 13, 31, 22, 26, 31, 26, 14, 19, 5, 35, 13];
const MIXER_STEPS: [i32; 16] = [0, 5, 10, 10, 19, 9, 10, 25, 17, 10, 8, 16, 13, 6, 3, -8];

/// Low-pass corner frequencies of the narrow filter, index 0 upward.
const LOW_PASS_HZ: [u32; 10] = [1_700_000, 1_600_000, 1_550_000, 1_450_000, 1_200_000, 900_000, 700_000, 550_000, 450_000, 350_000];

/// What surrounds the tuner on the board, from the USB strings.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Board {
    Plain,
    BlogV4,
    BlogV4Lite,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Input {
    Hf,
    Vhf,
    Uhf,
    /// the single input switch of other R828D boards: 0x60 or 0x00
    Cable(u8),
}

/// Filter registers and the IF that go with a channel width.
pub fn filter_for(width: u32) -> (u8, u8, u32) {
    if width > 7_000_000 {
        return (0x10, 0x0b, 4_570_000);
    }
    if width > 6_000_000 {
        return (0x10, 0x2a, 4_570_000);
    }
    if width > 2_430_000 {
        return (0x10, 0x6b, DEFAULT_IF_HZ);
    }
    let (mut left, mut b, mut if_hz, mut real) = (width, 0x80u8, 2_300_000u32, 0u32);
    for (above, step, skip) in [(2_050_000, 380_000, 0x20), (1_700_000, 350_000, 0x40)] {
        if left > above {
            left -= step;
            if_hz += step;
            real += step;
        } else {
            b |= skip;
        }
    }
    let i = LOW_PASS_HZ.iter().rposition(|&f| f >= left).unwrap_or(0);
    b |= 15 - i as u8;
    real += LOW_PASS_HZ[i];
    (0x00, b, if_hz - real / 2)
}

/// Output divider M for a local oscillator, so that the VCO runs between 1.77 and 3.54 GHz.
fn vco_multiplier(lo: u64) -> Option<u64> {
    let khz = (lo + 500) / 1000;
    let in_range = [2u64, 4, 8, 16, 32, 64].into_iter().find(|m| (1_770_000..3_540_000).contains(&(khz * m)));
    // the bottom of the tuning range (24 MHz plus the IF) falls just under the VCO range: run it low and let the lock bit judge
    in_range.or_else(|| (khz * 64 < 1_770_000).then_some(64))
}

pub struct Rafael {
    addr: u8,
    board: Board,
    shadow: [u8; INIT_REGS.len()],
    input: Option<Input>,
    ready: bool,
    pub if_hz: u32,
}

impl Rafael {
    pub fn new(addr: u8, board: Board) -> Self {
        Rafael { addr, board, shadow: INIT_REGS, input: None, ready: false, if_hz: DEFAULT_IF_HZ }
    }

    /// Replaces the masked bits of one register.
    fn set<T: UsbTransfer>(&mut self, l: &mut Link<T>, reg: u8, mask: u8, value: u8) -> Res {
        let s = &mut self.shadow[usize::from(reg - FIRST_REG)];
        *s = (*s & !mask) | (value & mask);
        l.i2c_write(self.addr, &[reg, *s])
    }

    fn apply<T: UsbTransfer>(&mut self, l: &mut Link<T>, ops: &[Op]) -> Res {
        ops.iter().try_for_each(|&(r, m, v)| self.set(l, r, m, v))
    }

    /// Reads from register 0; the chip sends every byte bit reversed.
    fn status<T: UsbTransfer, const N: usize>(&self, l: &mut Link<T>) -> Res<[u8; N]> {
        l.i2c_write(self.addr, &[0])?;
        let mut b = [0u8; N];
        l.i2c_read(self.addr, &mut b)?;
        Ok(b.map(u8::reverse_bits))
    }

    pub fn init<T: UsbTransfer>(&mut self, l: &mut Link<T>, xtal: u32) -> Res {
        self.shadow = INIT_REGS;
        self.input = None;
        self.if_hz = DEFAULT_IF_HZ;
        for (i, chunk) in INIT_REGS.chunks(7).enumerate() {
            let mut msg = [0u8; 8];
            msg[0] = FIRST_REG + 7 * i as u8;
            msg[1..=chunk.len()].copy_from_slice(chunk);
            l.i2c_write(self.addr, &msg[..=chunk.len()])?;
        }
        self.apply(l, &[(0x0c, 0x0f, 0x00), (0x13, 0x3f, 0x31), (0x1d, 0x38, 0x00)])?;
        self.calibrate_filter(l, xtal)?;
        self.apply(l, &SYSTEM_SETUP)?;
        self.ready = true;
        Ok(())
    }

    fn calibrate_filter<T: UsbTransfer>(&mut self, l: &mut Link<T>, xtal: u32) -> Res {
        let mut code = 0;
        for _ in 0..2 {
            self.apply(l, &[(0x0b, 0x60, 0x60), (0x0f, 0x04, 0x04), (0x10, 0x03, 0x00)])?;
            if !self.pll(l, 56_000_000, xtal)? {
                return Ok(());
            }
            self.apply(l, &[(0x0b, 0x10, 0x10), (0x0b, 0x10, 0x00), (0x0f, 0x04, 0x00)])?;
            code = self.status::<T, 5>(l)?[4] & 0x0f;
            if code != 0 && code != 15 {
                break;
            }
        }
        if code == 15 {
            code = 0;
        }
        self.apply(
            l,
            &[
                (0x0a, 0x1f, 0x10 | code), (0x0b, 0xef, 0x6b), (0x07, 0x80, 0x00), (0x06, 0x30, 0x30), (0x1e, 0x60, 0x60),
                (0x05, 0x80, 0x80), (0x1f, 0x80, 0x00), (0x0f, 0x80, 0x00), (0x19, 0x60, 0x60),
            ],
        )
    }

    pub fn standby<T: UsbTransfer>(&mut self, l: &mut Link<T>) -> Res {
        if !self.ready {
            return Ok(());
        }
        for (reg, v) in STANDBY {
            self.set(l, reg, 0xff, v)?;
        }
        self.ready = false;
        Ok(())
    }

    /// Programs the synthesiser; `Ok(false)` means it did not lock.
    fn pll<T: UsbTransfer>(&mut self, l: &mut Link<T>, lo: u64, xtal: u32) -> Res<bool> {
        let (Some(m), true) = (vco_multiplier(lo), xtal >= 1_000_000) else { return Err(ERR_IO) };
        self.apply(l, &[(0x10, 0x10, 0x00), (0x1a, 0x0c, 0x00), (0x12, 0xff, 0x06)])?;
        let fine = (self.status::<T, 5>(l)?[4] >> 4) & 3;
        let level: u8 = if self.addr == ADDR_R828D || self.board == Board::BlogV4Lite { 1 } else { 2 };
        let mut d = m.trailing_zeros() as u8 - 1;
        if fine > level {
            d = d.saturating_sub(1);
        } else if fine < level {
            d += 1;
        }
        self.set(l, 0x10, 0xe0, d << 5)?;

        let step = 2 * u64::from(xtal);
        let n = lo * m / step;
        if n < 13 || n > u64::from(128 / level - 1) {
            return Err(ERR_IO);
        }
        let n8 = n as u8 - 13;
        self.set(l, 0x14, 0xff, (n8 / 4).wrapping_add((n8 % 4) << 6))?;

        let mut rest = (lo * m - step * n) / 1000;
        self.set(l, 0x12, 0x08, if rest == 0 { 0x08 } else { 0x00 })?;
        let step_khz = step / 1000;
        let mut sdm = 0u16;
        for k in 1..16 {
            if rest <= 1 {
                break;
            }
            let part = step_khz >> k;
            if rest > part {
                sdm |= 1 << (16 - k);
                rest -= part;
            }
        }
        let [hi, low] = sdm.to_be_bytes();
        self.set(l, 0x16, 0xff, hi)?;
        self.set(l, 0x15, 0xff, low)?;

        let mut locked = self.status::<T, 3>(l)?[2] & 0x40 != 0;
        if !locked {
            self.set(l, 0x12, 0xff, 0x06)?;
            locked = self.status::<T, 3>(l)?[2] & 0x40 != 0;
        }
        if locked {
            self.set(l, 0x1a, 0x08, 0x08)?;
        }
        Ok(locked)
    }

    /// Tunes to `rf` Hz. A synthesiser that does not lock is not an error, but the input switches are then left alone.
    pub fn tune<T: UsbTransfer>(&mut self, l: &mut Link<T>, rf: u32, xtal: u32) -> Res {
        let upconverted = self.board != Board::Plain && rf < UPCONVERT_HZ;
        let lo = u64::from(rf) + u64::from(if upconverted { UPCONVERT_HZ } else { 0 }) + u64::from(self.if_hz);
        let mhz = lo / 1_000_000;
        let (_, drain, mux, caps) = TRACKING.iter().rev().find(|r| u64::from(r.0) <= mhz).copied().unwrap_or(TRACKING[0]);
        self.apply(l, &[(0x17, 0x08, drain), (0x1a, 0xc3, mux), (0x1b, 0xff, caps), (0x10, 0x0b, 0x00), (0x08, 0x3f, 0x00), (0x09, 0x3f, 0x00)])?;
        self.set(l, 0x0c, 0x9f, 0x08)?;
        if self.pll(l, lo, xtal)? {
            self.switch_inputs(l, rf)?;
        }
        Ok(())
    }

    fn switch_inputs<T: UsbTransfer>(&mut self, l: &mut Link<T>, rf: u32) -> Res {
        let hf = rf <= UPCONVERT_HZ;
        let want = match self.board {
            Board::BlogV4 => {
                let notched = rf <= 2_200_000 || (85_000_000..=112_000_000).contains(&rf) || (172_000_000..=242_000_000).contains(&rf);
                self.set(l, 0x17, 0x08, if notched { 0x00 } else { 0x08 })?;
                if hf {
                    Input::Hf
                } else if rf < 250_000_000 {
                    Input::Vhf
                } else {
                    Input::Uhf
                }
            }
            Board::BlogV4Lite => {
                if hf {
                    Input::Hf
                } else {
                    Input::Uhf
                }
            }
            Board::Plain if self.addr == ADDR_R828D => Input::Cable(if rf <= 345_000_000 { 0x60 } else { 0x00 }),
            Board::Plain => return Ok(()),
        };
        if want == Input::Hf {
            self.apply(l, &[(0x1a, 0xc3, 0x40), (0x1b, 0xff, 0x00)])?;
        }
        // initialisation leaves the cable switch at 0
        let unchanged = self.input == Some(want) || (self.input.is_none() && want == Input::Cable(0));
        if unchanged {
            return Ok(());
        }
        if let Input::Cable(v) = want {
            self.set(l, 0x05, 0x60, v)?;
        } else {
            let cable_in = match self.board {
                Board::BlogV4 => {
                    self.set(l, 0x06, 0x08, if want == Input::Hf { 0x08 } else { 0x00 })?;
                    want == Input::Vhf
                }
                _ => want == Input::Hf,
            };
            l.gpio_make_output(5)?;
            l.gpio_set(5, want != Input::Hf)?;
            self.set(l, 0x05, 0x40, if cable_in { 0x40 } else { 0x00 })?;
            self.set(l, 0x05, 0x20, if want == Input::Uhf { 0x00 } else { 0x20 })?;
        }
        self.input = Some(want);
        Ok(())
    }

    /// Selects the IF filter for a channel width; the caller moves the demodulator to `if_hz` and retunes.
    pub fn set_width<T: UsbTransfer>(&mut self, l: &mut Link<T>, width: u32) -> Res {
        let (a, b, if_hz) = filter_for(width);
        self.apply(l, &[(0x0a, 0x10, a), (0x0b, 0xef, b)])?;
        self.if_hz = if_hz;
        Ok(())
    }

    /// Manual gain: LNA and mixer steps are raised in turn until their sum reaches `gain`.
    pub fn set_gain<T: UsbTransfer>(&mut self, l: &mut Link<T>, gain: i32) -> Res {
        self.apply(l, &[(0x05, 0x10, 0x10), (0x07, 0x10, 0x00)])?;
        self.status::<T, 4>(l)?;
        self.set(l, 0x0c, 0x9f, 0x08)?;
        let (mut sum, mut lna, mut mixer) = (0, 0usize, 0usize);
        for _ in 0..15 {
            if sum >= gain {
                break;
            }
            lna += 1;
            sum += LNA_STEPS[lna];
            if sum >= gain {
                break;
            }
            mixer += 1;
            sum += MIXER_STEPS[mixer];
        }
        self.apply(l, &[(0x05, 0x0f, lna as u8), (0x07, 0x0f, mixer as u8)])
    }

    pub fn set_automatic_gain<T: UsbTransfer>(&mut self, l: &mut Link<T>) -> Res {
        self.apply(l, &[(0x05, 0x10, 0x00), (0x07, 0x10, 0x10), (0x0c, 0x9f, 0x0b)])
    }
}
