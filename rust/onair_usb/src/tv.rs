// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The RTL2832U as a television receiver: its own DVB-T demodulator does the decoding and the bulk endpoint carries the transport stream
//! instead of samples, so the computer has no signal processing to do.
//!
//! A demodulator that is powered up afresh is a DVB-T receiver for 8 MHz channels: filters, loops, error correction and the packet output are all
//! at usable values. So the way in is a power cycle and then only what the board needs: the converters on, the tuner's intermediate frequency,
//! its mirrored spectrum, the channel width. The values were found by measuring an RTL-SDR Blog V4 on the air. The way out is `close()`.

use crate::rtl::{RtlSdr, Tuner};
use crate::transfer::UsbTransfer;

const SYS_BLOCK: u8 = 2;
const DEMOD_POWER: u16 = 0x3000;
/// The chip's receiver states: the error correction runs, and packets are in step.
const STAGE_LOCKED: u8 = 11;

/// What the chip reports about the channel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct TvStatus {
    /// Receiver state 0..15, 11 = decoding.
    pub stage: u8,
    /// 1 while decoding.
    pub locked: u8,
    /// 0 QPSK, 1 16QAM, 2 64QAM.
    pub constellation: u8,
    /// 0 none, 1..3 alpha 1, 2, 4.
    pub hierarchy: u8,
    /// 0..4: 1/2, 2/3, 3/4, 5/6, 7/8 (high priority stream).
    pub code_rate: u8,
    /// 0..3: 1/32, 1/16, 1/8, 1/4.
    pub guard: u8,
    /// 0 2K, 1 8K.
    pub fft: u8,
    /// Not used.
    pub reserved: u8,
    /// Mean square error of the constellation in the chip's own unit (less is better), 0 = not measured.
    pub error: u32,
}

/// The six bytes at 1:9d that set the channel width: the carrier spacing correction (20 bits), the resampling ratio (26 bits), two spare bits.
pub(crate) fn channel_width_bytes(clock_hz: u32, bandwidth_hz: u32) -> [u8; 6] {
    // a DVB-T channel of B Hz has 8/7 B samples a second; the chip runs at its crystal
    let clock7 = clock_hz as u64 * 7;
    let rate7 = bandwidth_hz as u64 * 8;
    let ratio = ((clock7 << 22) / rate7) & 0x3ff_ffff;
    let spacing = ((rate7 << 20) / clock7).wrapping_neg() & 0xf_ffff;
    let w = (spacing << 28) | (ratio << 2);
    [(w >> 40) as u8, (w >> 32) as u8, (w >> 24) as u8, (w >> 16) as u8, (w >> 8) as u8, w as u8]
}

impl<T: UsbTransfer> RtlSdr<T> {
    /// Turns the stick into a DVB-T receiver on `freq` with a channel of `bandwidth_hz` (5 to 8 MHz). 0, or a negative error: -95 for a tuner
    /// this has not been worked out for, -22 for a width the chip cannot do.
    pub fn tv_start(&mut self, freq: u32, bandwidth_hz: u32) -> i32 {
        if !matches!(self.get_tuner_type(), Tuner::R820T | Tuner::R828D) {
            return -95;
        }
        if !(5_000_000..=8_000_000).contains(&bandwidth_hz) {
            return -22;
        }
        for (power, settle_ms) in [(0x00, 20), (0x80, 5), (0xe8, 20)] {
            let r = self.write_reg(SYS_BLOCK, DEMOD_POWER, power, 1);
            if r < 0 {
                return r;
            }
            self.transport().delay_ms(settle_ms);
        }
        let mut r = self.demod_write_reg(0, 0x08, 0xcd, 1); // both converters on
        r |= self.demod_write_reg(1, 0xb1, 0x1e, 1); // the tuner delivers an intermediate frequency, not baseband
        r |= self.demod_write_reg(1, 0x15, 0x07, 1); // the tuner mirrors the spectrum
        let (clock, _) = self.get_xtal_freq();
        for (i, b) in channel_width_bytes(clock, bandwidth_hz).iter().enumerate() {
            r |= self.demod_write_reg(1, 0x9d + i as u16, *b as u16, 1);
        }
        if r < 0 {
            return r;
        }
        self.tv_tune(freq, bandwidth_hz)
    }

    /// Another channel while in TV mode.
    pub fn tv_tune(&mut self, freq: u32, bandwidth_hz: u32) -> i32 {
        // the frequency first: the width tunes again to the frequency last set, which is 0 Hz on a fresh stick, and an R820T answers that by
        // leaving for its shortwave input, taking the TV settings with it
        let mut r = self.set_center_freq(freq);
        if r == 0 {
            r = self.set_tuner_bandwidth(bandwidth_hz);
        }
        if r == 0 {
            r = self.set_tuner_gain_mode(0);
        }
        if r < 0 {
            return r;
        }
        // the last amplifier follows the chip's own level control
        self.set_i2c_repeater(true);
        let r = self.r82_write_reg_mask(0x0c, 0x10, 0x10);
        self.set_i2c_repeater(false);
        if r < 0 {
            return r;
        }
        // start over on the new signal, and throw away what is left of the old one
        self.demod_write_reg(1, 0x01, 0x14, 1);
        self.demod_write_reg(1, 0x01, 0x10, 1);
        self.reset_buffer()
    }

    /// How the reception is doing: five short control transfers, so once or twice a second is plenty.
    pub fn tv_status(&mut self) -> TvStatus {
        let state = self.demod_read_reg(3, 0x51, 1) as u8;
        let mut s = TvStatus { stage: (state >> 3) & 15, ..TvStatus::default() };
        s.locked = u8::from(s.stage == STAGE_LOCKED);
        if s.stage < STAGE_LOCKED - 1 {
            return s;
        }
        let modulation = self.demod_read_reg(3, 0x3c, 1) as u8;
        s.constellation = (modulation >> 2) & 3;
        s.hierarchy = (modulation >> 4) & 7;
        s.code_rate = (self.demod_read_reg(3, 0x3d, 1) as u8 >> 3) & 7;
        s.fft = (state >> 2) & 1;
        s.guard = state & 3;
        s.error = ((self.demod_read_reg(4, 0x0c, 1) as u8 as u32) << 8) | self.demod_read_reg(4, 0x0d, 1) as u8 as u32;
        s
    }
}
