// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The one thing the server tells a listener about each transmitter it can
//! hear. Everything the bridge needs to make samples, nothing more.

use crate::stations::Modulation;

/// One heard transmitter, as seen by one listener at one moment.
#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    /// Stable id of the transmitter on the server.
    pub station_id: u32,
    pub name: String,
    pub freq_hz: f64,
    /// Signal power at the listener's antenna in dBW (after all path loss).
    pub rx_power_dbw: f32,
    /// Seed so the listener's fading is repeatable per transmitter.
    pub fade_seed: u64,
    pub modulation: Modulation,
}

/// A heard transmitter plus the extra facts the realistic synth needs.
/// The wire format still sends only `Link`; the bridge computes the rest locally
/// or the server sends it in a later protocol message.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkEx {
    pub link: Link,
    pub fading: crate::fading::Profile,
    /// Extra noise (dB) the listener hears on top of the base noise at this frequency.
    pub extra_noise_db: f64,
    pub usable: bool,
}
