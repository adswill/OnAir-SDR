// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One opened RTL2832U dongle: start-up, tuner detection, sample rate, tuning, antenna power, EEPROM and the sample endpoint.
//! Methods return 0 (or a count) on success and a negative libusb style code on failure.

use crate::link::{Block, Link, Res, ERR_INVALID};
use crate::transfer::{UsbString, UsbTransfer, BULK_ENDPOINT, BULK_TIMEOUT_MS};
use crate::tuner::rafael::{Board, Rafael, ADDR_R820T, ADDR_R828D, DEFAULT_IF_HZ};
use crate::tuner::{Front, E4000_ADDR, FC0013_ADDR};

const XTAL_HZ: u32 = 28_800_000;
const R828D_XTAL_HZ: u32 = 16_000_000;
const EEPROM_ADDR: u8 = 0xa0;
const EEPROM_SIZE: usize = 256;
const AUTO_DIRECT_BELOW_HZ: u32 = 24_000_000;
const NOT_SUPPORTED: i32 = -95;
const UNCHANGED: i32 = -2;
const BLOG: &[u8] = b"RTLSDRBlog";

/// The resampler's anti-alias filter: eight 8 bit values, then eight 12 bit values.
const FIR: [i16; 16] = [-54, -36, -41, -40, -32, -14, 14, 53, 101, 156, 215, 273, 327, 372, 404, 421];

/// Tuner type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tuner {
    Unknown,
    E4000,
    Fc0013,
    R820T,
    R828D,
}

impl Tuner {
    /// The number used on the C side.
    pub fn code(self) -> i32 {
        match self {
            Tuner::Unknown => 0,
            Tuner::E4000 => 1,
            Tuner::Fc0013 => 3,
            Tuner::R820T => 5,
            Tuner::R828D => 6,
        }
    }
}

/// The filter coefficients as the 20 bytes the chip takes.
pub(crate) fn fir_bytes() -> [u8; 20] {
    let mut out = [0u8; 20];
    for i in 0..8 {
        out[i] = FIR[i] as u8;
    }
    for i in 0..4 {
        let (a, b) = (FIR[8 + 2 * i] as u16, FIR[9 + 2 * i] as u16);
        out[8 + 3 * i] = (a >> 4) as u8;
        out[9 + 3 * i] = ((a << 4) as u8 & 0xf0) | ((b >> 8) as u8 & 0x0f);
        out[10 + 3 * i] = b as u8;
    }
    out
}

fn corrected(nominal: u32, ppm: i32) -> u32 {
    (i64::from(nominal) * (1_000_000 + i64::from(ppm)) / 1_000_000).clamp(0, i64::from(u32::MAX)) as u32
}

/// The resampler ratio for `rate` and the rate it really gives.
pub(crate) fn resampler(xtal: u32, rate: u32) -> Option<(u32, u32)> {
    if !matches!(rate, 225_001..=300_000 | 900_001..=3_200_000) {
        return None;
    }
    let scaled = u64::from(xtal) << 22;
    let ratio = (scaled / u64::from(rate)) as u32 & 0x0fff_fffc;
    let effective = ratio | ((ratio & 0x0800_0000) << 1);
    Some((ratio, (scaled / u64::from(effective.max(1))) as u32))
}

fn status(r: Res) -> i32 {
    r.err().unwrap_or(0)
}

#[derive(Clone, Copy)]
struct UsbText {
    bytes: [u8; 256],
    len: usize,
}

impl UsbText {
    fn read<T: UsbTransfer>(usb: &mut T, which: UsbString) -> Self {
        let mut bytes = [0u8; 256];
        let n = usb.string_descriptor(which, &mut bytes).clamp(0, 255) as usize;
        let len = bytes[..n].iter().position(|&b| b == 0).unwrap_or(n);
        UsbText { bytes, len }
    }

    fn get(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// An open dongle.
pub struct RtlSdr<T: UsbTransfer> {
    link: Link<T>,
    kind: Tuner,
    front: Front,
    vendor: UsbText,
    product: UsbText,
    rtl_xtal: u32,
    tuner_xtal: u32,
    ppm: i32,
    freq: u32,
    rate: u32,
    width: u32,
    gain: i32,
    offset: u32,
    /// the direct sampling mode the caller asked for, and the one in effect (they differ below 24 MHz on an R820T)
    direct_wanted: u8,
    direct: u8,
    bias_forced: bool,
}

impl<T: UsbTransfer> RtlSdr<T> {
    /// Starts the dongle; interface 0 must be claimed. Fails (handing the transport back) only for a tuner that is recognised but not driven.
    pub fn open(usb: T) -> Result<Self, (i32, T)> {
        let mut link = Link::new(usb);
        if link.reg_write(Block::Usb, 0x2000, 0x09).is_err() {
            link.usb.reset_device();
        }
        // a failure here shows up again at the first setting, where the caller can see it
        let _ = baseband_init(&mut link);
        let vendor = UsbText::read(&mut link.usb, UsbString::Manufacturer);
        let product = UsbText::read(&mut link.usb, UsbString::Product);
        let _ = link.repeater(true);
        let kind = match probe(&mut link) {
            Ok(kind) => kind,
            Err(e) => {
                let _ = link.repeater(false);
                return Err((e, link.usb));
            }
        };
        let board = match (vendor.get(), product.get()) {
            (BLOG, b"Blog V4") => Board::BlogV4,
            (BLOG, b"Blog V4L") => Board::BlogV4Lite,
            _ => Board::Plain,
        };
        let front = match kind {
            Tuner::Unknown => Front::Absent,
            Tuner::E4000 => Front::Elonics,
            Tuner::Fc0013 => Front::Fitipower,
            Tuner::R820T => Front::Rafael(Rafael::new(ADDR_R820T, board)),
            Tuner::R828D => Front::Rafael(Rafael::new(ADDR_R828D, board)),
        };
        let tuner_xtal = if kind == Tuner::R828D && board != Board::BlogV4 { R828D_XTAL_HZ } else { XTAL_HZ };
        let mut d = RtlSdr {
            link,
            kind,
            front,
            vendor,
            product,
            rtl_xtal: XTAL_HZ,
            tuner_xtal,
            ppm: 0,
            freq: 0,
            rate: 0,
            width: 0,
            gain: 0,
            offset: 0,
            direct_wanted: 0,
            direct: 0,
            bias_forced: false,
        };
        if d.is_low_if() {
            let _ = d.low_if_path();
        }
        let mut eeprom = [0u8; EEPROM_SIZE];
        if d.read_eeprom_inner(&mut eeprom, 0).is_ok() && eeprom[7] & 0x02 == 0 {
            d.bias_forced = true;
            let _ = d.drive_pin(0, true);
        }
        let xtal = d.tuner_xtal;
        let _ = d.front.init(&mut d.link, xtal);
        let _ = d.link.repeater(false);
        if d.kind == Tuner::Unknown {
            d.direct_wanted = 1;
            let _ = d.enter_direct(1);
        }
        Ok(d)
    }

    /// Powers the radio down and gives the transport back.
    pub fn close(mut self) -> T {
        if !self.link.gone {
            let front = &mut self.front;
            let _ = self.link.behind_repeater(|l| front.standby(l));
            let _ = self.link.reg_write(Block::Sys, 0x3000, 0x20);
        }
        self.link.usb
    }

    /// The transport, for the platform layer and tests.
    pub fn transport(&mut self) -> &mut T {
        &mut self.link.usb
    }

    fn is_low_if(&self) -> bool {
        matches!(self.front, Front::Rafael(_))
    }

    /// One ADC, the tuner's IF taken down by the demodulator, spectrum inverted.
    fn low_if_path(&mut self) -> Res {
        self.link.demod(1, 0xb1, 0x1a)?;
        self.link.demod(0, 0x08, 0x4d)?;
        self.set_demod_if(DEFAULT_IF_HZ)?;
        self.link.demod(1, 0x15, 0x01)
    }

    fn set_demod_if(&mut self, hz: u32) -> Res {
        let xtal = corrected(self.rtl_xtal, self.ppm).max(1);
        let word = -((i64::from(hz) << 22) / i64::from(xtal));
        let [_, high, mid, low] = (word as u32).to_be_bytes();
        self.link.demod(1, 0x19, high & 0x3f)?;
        self.link.demod(1, 0x1a, mid)?;
        self.link.demod(1, 0x1b, low)
    }

    fn write_clock_correction(&mut self) -> Res {
        let word = (-i64::from(self.ppm) * (1 << 24) / 1_000_000) as u16;
        let [high, low] = word.to_be_bytes();
        self.link.demod(1, 0x3f, low)?;
        self.link.demod(1, 0x3e, high & 0x3f)
    }

    fn soft_reset(&mut self) -> Res {
        self.link.demod(1, 0x01, 0x14)?;
        self.link.demod(1, 0x01, 0x10)
    }

    fn enter_direct(&mut self, mode: u8) -> Res {
        let front = &mut self.front;
        self.link.behind_repeater(|l| front.standby(l))?;
        self.link.demod(1, 0xb1, 0x1a)?;
        self.link.demod(1, 0x15, 0x00)?;
        self.link.demod(0, 0x08, 0x4d)?;
        self.link.demod(0, 0x06, if mode == 2 { 0x90 } else { 0x80 })?;
        self.direct = mode;
        Ok(())
    }

    fn leave_direct(&mut self) -> Res {
        let xtal = corrected(self.tuner_xtal, self.ppm);
        let front = &mut self.front;
        self.link.behind_repeater(|l| front.init(l, xtal))?;
        if self.is_low_if() {
            self.set_demod_if(DEFAULT_IF_HZ)?;
            self.link.demod(1, 0x15, 0x01)?;
        } else {
            self.set_demod_if(0)?;
            self.link.demod(0, 0x08, 0xcd)?;
            self.link.demod(1, 0xb1, 0x1b)?;
        }
        self.link.demod(0, 0x06, 0x80)?;
        self.direct = 0;
        // initialisation put the filter back to its default
        self.apply_width()
    }

    /// Switches direct sampling as the wanted mode and the frequency ask for.
    fn follow_direct_rule(&mut self) -> Res {
        let automatic = self.direct_wanted == 0 && self.kind == Tuner::R820T && self.product.get() != b"Blog V4L" && self.freq != 0;
        let target = match self.direct_wanted {
            0 if automatic && self.freq < AUTO_DIRECT_BELOW_HZ => 2,
            m => m,
        };
        if target == self.direct {
            Ok(())
        } else if target == 0 {
            self.leave_direct()
        } else {
            self.enter_direct(target)
        }
    }

    /// Brings every stage to the current frequency.
    fn retune(&mut self) -> Res {
        self.follow_direct_rule()?;
        if self.direct != 0 {
            return self.set_demod_if(self.freq);
        }
        let rf = if self.freq > self.offset { self.freq - self.offset } else { self.freq };
        let xtal = corrected(self.tuner_xtal, self.ppm);
        let front = &mut self.front;
        self.link.behind_repeater(|l| front.tune(l, rf, xtal))
    }

    /// Tunes to `freq` Hz.
    pub fn set_center_freq(&mut self, freq: u32) -> i32 {
        self.freq = freq;
        let r = self.retune();
        if r.is_err() {
            self.freq = 0;
        }
        status(r)
    }

    /// The channel filter follows the caller's bandwidth, the offset tuning span or the sample rate. In direct sampling the tuner sleeps.
    fn apply_width(&mut self) -> Res {
        let width = match (self.offset, self.width) {
            (0, 0) => self.rate,
            (0, w) => w,
            (o, _) => 2 * o,
        };
        if width == 0 || self.direct != 0 {
            return Ok(());
        }
        let front = &mut self.front;
        self.link.behind_repeater(|l| front.set_width(l, width))?;
        let if_hz = match &self.front {
            Front::Rafael(r) => r.if_hz,
            _ => return Ok(()),
        };
        self.set_demod_if(if_hz)?;
        // the IF moved, so the oscillator has to; with no frequency yet there is nothing to move
        if self.freq != 0 {
            self.retune()?;
        }
        Ok(())
    }

    /// Sample rate in Hz: 225001 to 300000 or 900001 to 3200000.
    pub fn set_sample_rate(&mut self, rate: u32) -> i32 {
        status(self.try_set_rate(rate))
    }

    fn try_set_rate(&mut self, rate: u32) -> Res {
        let (ratio, actual) = resampler(self.rtl_xtal, rate).ok_or(ERR_INVALID)?;
        self.rate = actual;
        self.apply_width()?;
        self.link.demod16(1, 0x9f, (ratio >> 16) as u16)?;
        self.link.demod16(1, 0xa1, ratio as u16)?;
        self.write_clock_correction()?;
        self.soft_reset()?;
        if self.offset != 0 {
            self.try_set_offset(true)?;
        }
        Ok(())
    }

    /// Crystal error in ppm; -2 when it is already set.
    pub fn set_freq_correction(&mut self, ppm: i32) -> i32 {
        if ppm == self.ppm {
            return UNCHANGED;
        }
        self.ppm = ppm;
        let r = self.write_clock_correction().and_then(|()| if self.freq != 0 { self.retune() } else { Ok(()) });
        status(r)
    }

    /// Crystal frequencies. 0 keeps the RTL2832U crystal; a tuner value of 0 means "the same as the RTL2832U".
    pub fn set_xtal_freq(&mut self, rtl: u32, tuner: u32) -> i32 {
        if rtl != 0 && rtl.abs_diff(XTAL_HZ) > 1000 {
            return ERR_INVALID;
        }
        if rtl != 0 {
            self.rtl_xtal = rtl;
        }
        self.tuner_xtal = if tuner == 0 { self.rtl_xtal } else { tuner };
        let mut r = if self.rate != 0 { self.try_set_rate(self.rate) } else { Ok(()) };
        if r.is_ok() && self.freq != 0 {
            r = self.retune();
        }
        status(r)
    }

    /// Tuner channel width in Hz, 0 = follow the sample rate.
    pub fn set_tuner_bandwidth(&mut self, width: u32) -> i32 {
        self.width = width;
        status(self.apply_width())
    }

    /// 0 automatic, anything else manual.
    pub fn set_tuner_gain_mode(&mut self, manual: i32) -> i32 {
        let front = &mut self.front;
        status(self.link.behind_repeater(|l| front.set_gain_mode(l, manual != 0)))
    }

    /// Manual gain in tenths of a dB.
    pub fn set_tuner_gain(&mut self, gain: i32) -> i32 {
        let front = &mut self.front;
        let r = self.link.behind_repeater(|l| front.set_gain(l, gain));
        self.gain = if r.is_ok() { gain } else { 0 };
        status(r)
    }

    /// One IF stage of an E4000 (stage 1 to 6, tenths of a dB); other tuners accept and ignore it.
    pub fn set_tuner_if_gain(&mut self, stage: i32, gain: i32) -> i32 {
        let front = &mut self.front;
        status(self.link.behind_repeater(|l| front.set_if_gain(l, stage, gain)))
    }

    /// The demodulator's digital AGC.
    pub fn set_agc_mode(&mut self, on: bool) -> i32 {
        status(self.link.demod(0, 0x19, if on { 0x25 } else { 0x05 }))
    }

    /// Replaces the samples with a counter, to look for lost data.
    pub fn set_testmode(&mut self, on: bool) -> i32 {
        status(self.link.demod(0, 0x19, if on { 0x03 } else { 0x05 }))
    }

    /// 0 off, 1 the I input, 2 the Q input.
    pub fn set_direct_sampling(&mut self, mode: i32) -> i32 {
        if !(0..=2).contains(&mode) {
            return ERR_INVALID;
        }
        self.direct_wanted = mode as u8;
        let r = if self.freq != 0 { self.retune() } else { self.follow_direct_rule() };
        status(r)
    }

    /// Tunes beside the wanted frequency to move the DC spike away (zero-IF tuners). On the low-IF tuners the call switches the antenna
    /// power instead and returns -2.
    pub fn set_offset_tuning(&mut self, on: bool) -> i32 {
        if self.is_low_if() {
            self.set_bias_tee(on);
            return UNCHANGED;
        }
        if self.direct != 0 {
            return -3;
        }
        status(self.try_set_offset(on))
    }

    fn try_set_offset(&mut self, on: bool) -> Res {
        self.offset = if on { self.rate / 2 * 170 / 100 } else { 0 };
        self.set_demod_if(self.offset)?;
        // `apply_width` neither moves the IF nor retunes for these tuners
        self.apply_width()?;
        if self.freq > self.offset {
            self.retune()?;
        }
        Ok(())
    }

    fn drive_pin(&mut self, pin: u8, high: bool) -> Res {
        self.link.gpio_make_output(pin)?;
        self.link.gpio_set(pin, high)
    }

    /// Antenna power (GPIO 0).
    pub fn set_bias_tee(&mut self, on: bool) -> i32 {
        self.set_bias_tee_gpio(0, on)
    }

    /// Antenna power on a chosen pin. A board whose EEPROM forces it keeps GPIO 0 on.
    pub fn set_bias_tee_gpio(&mut self, pin: u8, on: bool) -> i32 {
        if pin > 7 {
            return ERR_INVALID;
        }
        status(self.drive_pin(pin, on || (pin == 0 && self.bias_forced)))
    }

    /// Empties the sample FIFO; call before streaming.
    pub fn reset_buffer(&mut self) -> i32 {
        let r = self.link.reg_write16(Block::Usb, 0x2148, 0x1002);
        status(r.and_then(|()| self.link.reg_write16(Block::Usb, 0x2148, 0x0000)))
    }

    /// One bulk read of unsigned 8 bit I/Q pairs: the byte count or a negative error.
    pub fn read_sync(&mut self, buf: &mut [u8]) -> i32 {
        self.link.usb.bulk_read(BULK_ENDPOINT, buf, BULK_TIMEOUT_MS)
    }

    fn read_eeprom_inner(&mut self, out: &mut [u8], offset: u8) -> Res {
        self.link.i2c_write(EEPROM_ADDR, &[offset])?;
        // the EEPROM advances its own pointer
        out.chunks_mut(1).try_for_each(|byte| self.link.i2c_read(EEPROM_ADDR, byte))
    }

    /// Reads from the EEPROM: the byte count, or -2 for a range past its end.
    pub fn read_eeprom(&mut self, out: &mut [u8], offset: u8) -> i32 {
        if usize::from(offset) + out.len() > EEPROM_SIZE {
            return -2;
        }
        self.read_eeprom_inner(out, offset).map_or_else(|e| e, |()| out.len() as i32)
    }

    /// Writes the bytes that differ: 0, or -2 for a range past the end.
    pub fn write_eeprom(&mut self, data: &[u8], offset: u8) -> i32 {
        if usize::from(offset) + data.len() > EEPROM_SIZE {
            return -2;
        }
        for (i, &v) in data.iter().enumerate() {
            let at = offset.wrapping_add(i as u8);
            let mut old = [0u8];
            let r = self.read_eeprom_inner(&mut old, at).and_then(|()| {
                if old[0] == v {
                    return Ok(());
                }
                self.link.i2c_write(EEPROM_ADDR, &[at, v])?;
                self.link.usb.delay_ms(5);
                Ok(())
            });
            if r.is_err() {
                return status(r);
            }
        }
        0
    }

    /// The tuner found at open.
    pub fn get_tuner_type(&self) -> Tuner {
        self.kind
    }

    /// Number of gains; also copies as many as fit into `out`.
    pub fn get_tuner_gains(&self, out: Option<&mut [i32]>) -> i32 {
        let gains = self.front.gains();
        if let Some(out) = out {
            out.iter_mut().zip(gains).for_each(|(o, &g)| *o = g);
        }
        gains.len() as i32
    }

    /// The frequency last set, 0 after a failed tune.
    pub fn get_center_freq(&self) -> u32 {
        self.freq
    }

    /// The sample rate in effect.
    pub fn get_sample_rate(&self) -> u32 {
        self.rate
    }

    /// The ppm correction in effect.
    pub fn get_freq_correction(&self) -> i32 {
        self.ppm
    }

    /// The direct sampling mode in effect.
    pub fn get_direct_sampling(&self) -> i32 {
        i32::from(self.direct)
    }

    /// Whether offset tuning is on.
    pub fn get_offset_tuning(&self) -> i32 {
        i32::from(self.offset != 0)
    }

    /// The manual gain last set.
    pub fn get_tuner_gain(&self) -> i32 {
        self.gain
    }

    /// Manufacturer and product strings read at open.
    pub fn usb_strings(&self) -> (&[u8], &[u8]) {
        (self.vendor.get(), self.product.get())
    }

    /// Whether both strings are exactly these.
    pub fn check_dongle_model(&self, vendor: &str, product: &str) -> bool {
        self.vendor.get() == vendor.as_bytes() && self.product.get() == product.as_bytes()
    }
}

fn baseband_init<T: UsbTransfer>(l: &mut Link<T>) -> Res {
    l.reg_write(Block::Usb, 0x2000, 0x09)?;
    l.reg_write16(Block::Usb, 0x2158, 0x0002)?;
    l.reg_write16(Block::Usb, 0x2148, 0x1002)?;
    l.reg_write(Block::Sys, 0x300b, 0x22)?;
    l.reg_write(Block::Sys, 0x3000, 0xe8)?;
    l.demod(1, 0x01, 0x14)?;
    l.demod(1, 0x01, 0x10)?;
    l.demod(1, 0x15, 0x00)?;
    l.demod16(1, 0x16, 0x0000)?;
    for reg in 0x16..=0x1b {
        l.demod(1, reg, 0x00)?;
    }
    for (reg, v) in (0x1c..).zip(fir_bytes()) {
        l.demod(1, reg, v)?;
    }
    for (page, reg, v) in [
        (0, 0x19, 0x05), (1, 0x93, 0xf0), (1, 0x94, 0x0f), (1, 0x11, 0x00), (1, 0x04, 0x00), (0, 0x61, 0x60), (0, 0x06, 0x80),
        (1, 0xb1, 0x1b), (0, 0x0d, 0x83),
    ] {
        l.demod(page, reg, v)?;
    }
    Ok(())
}

/// Looks for the tuners in turn; the repeater is open. A dongle with none is `Tuner::Unknown`.
fn probe<T: UsbTransfer>(l: &mut Link<T>) -> Res<Tuner> {
    for (addr, reg, id, kind) in [
        (E4000_ADDR, 0x02, 0x40, Tuner::E4000),
        (FC0013_ADDR, 0x00, 0xa3, Tuner::Fc0013),
        (ADDR_R820T, 0x00, 0x69, Tuner::R820T),
        (ADDR_R828D, 0x00, 0x69, Tuner::R828D),
    ] {
        if l.i2c_get(addr, reg) == Ok(id) {
            return Ok(kind);
        }
    }
    // the two parts that are only recognised need a reset pulse on GPIO 4 first
    let _ = l.gpio_make_output(4).and_then(|()| l.gpio_set(4, true)).and_then(|()| l.gpio_set(4, false));
    if matches!(l.i2c_get(0xac, 0x01), Ok(v) if v & 0x7f == 0x56) {
        return Err(NOT_SUPPORTED);
    }
    if l.i2c_get(FC0013_ADDR, 0x00) == Ok(0xa1) {
        let _ = l.gpio_make_output(6);
        return Err(NOT_SUPPORTED);
    }
    Ok(Tuner::Unknown)
}

