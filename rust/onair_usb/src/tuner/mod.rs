// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tuner on the board, whichever it is. Every method expects the I2C repeater to be open.

mod elonics;
pub mod fitipower;
pub mod rafael;

use crate::link::{Link, Res};
use crate::transfer::UsbTransfer;
pub use elonics::ADDR as E4000_ADDR;
pub use fitipower::ADDR as FC0013_ADDR;

pub enum Front {
    Absent,
    Rafael(rafael::Rafael),
    Elonics,
    Fitipower,
}

impl Front {
    pub fn gains(&self) -> &'static [i32] {
        match self {
            Front::Absent => &[0],
            Front::Rafael(_) => &rafael::GAINS,
            Front::Elonics => &elonics::GAINS,
            Front::Fitipower => &fitipower::GAINS,
        }
    }

    pub fn init<T: UsbTransfer>(&mut self, l: &mut Link<T>, xtal: u32) -> Res {
        match self {
            Front::Absent => Ok(()),
            Front::Rafael(r) => r.init(l, xtal),
            Front::Elonics => elonics::init(l),
            Front::Fitipower => fitipower::init(l),
        }
    }

    pub fn standby<T: UsbTransfer>(&mut self, l: &mut Link<T>) -> Res {
        match self {
            Front::Rafael(r) => r.standby(l),
            Front::Elonics => elonics::standby(l),
            Front::Absent | Front::Fitipower => Ok(()),
        }
    }

    pub fn tune<T: UsbTransfer>(&mut self, l: &mut Link<T>, freq: u32, xtal: u32) -> Res {
        match self {
            Front::Absent => Err(crate::link::ERR_IO),
            Front::Rafael(r) => r.tune(l, freq, xtal),
            Front::Elonics => elonics::tune(l, freq, xtal),
            Front::Fitipower => fitipower::tune(l, freq, xtal),
        }
    }

    /// Sets the channel filter. The Rafael parts also move their IF, which the caller has to follow.
    pub fn set_width<T: UsbTransfer>(&mut self, l: &mut Link<T>, width: u32) -> Res {
        match self {
            Front::Rafael(r) => r.set_width(l, width),
            Front::Elonics => elonics::set_width(l, width),
            Front::Absent | Front::Fitipower => Ok(()),
        }
    }

    pub fn set_gain_mode<T: UsbTransfer>(&mut self, l: &mut Link<T>, manual: bool) -> Res {
        match self {
            Front::Absent => Ok(()),
            Front::Rafael(r) if manual => r.set_gain(l, 0),
            Front::Rafael(r) => r.set_automatic_gain(l),
            Front::Elonics => elonics::set_manual(l, manual),
            Front::Fitipower => fitipower::set_manual(l, manual),
        }
    }

    pub fn set_gain<T: UsbTransfer>(&mut self, l: &mut Link<T>, gain: i32) -> Res {
        match self {
            Front::Absent => Ok(()),
            Front::Rafael(r) => r.set_gain(l, gain),
            Front::Elonics => elonics::set_gain(l, gain),
            Front::Fitipower => fitipower::set_gain(l, gain),
        }
    }

    /// Only the E4000 has settable IF stages.
    pub fn set_if_gain<T: UsbTransfer>(&mut self, l: &mut Link<T>, stage: i32, gain: i32) -> Res {
        match self {
            Front::Elonics => elonics::set_if_gain(l, stage, gain),
            _ => Ok(()),
        }
    }
}
