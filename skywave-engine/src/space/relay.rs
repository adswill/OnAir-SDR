// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Transponder relay: a transmission inside the uplink passband of an
//! overhead linear satellite is retransmitted on the downlink (inverted or
//! not), Doppler shifted on both legs, and heard by every station inside the
//! satellite footprint.
//!
//! API SUMMARY
//! - [`Relayed`]: what a listener hears (downlink frequency, SNR, elevations).
//! - [`relay`]: one uplink transmission -> one listener, `None` when the
//!   satellite is not a linear transponder, the frequency is out of the
//!   passband, either station is below the horizon or the uplink is too weak.
//! - [`relay_to_all`]: the same for many listeners ("anyone in footprint").
//! - [`uplink_for_downlink`]: uplink a station must use to land on a downlink.

use super::sat_catalog::{Payload, Sat};
use super::satellite::{doppler_hz, look_angles};
use super::transponder::{map_up_to_down, Linear};
use super::uplink::{downlink_snr_db, end_to_end_snr_db, uplink_budget};
use crate::antenna::Antenna;

/// Satellite receiver noise temperature, K.
const SAT_NOISE_K: f64 = 600.0;
/// Bandwidth the SNR is computed in (SSB channel), Hz.
const BW_HZ: f64 = 2500.0;
/// Minimum uplink SNR for the transponder to carry the signal, dB.
const MIN_UP_SNR_DB: f64 = 3.0;

/// A relayed signal as received by one listener.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Relayed {
    /// Frequency the listener should tune to, Doppler included.
    pub down_hz: f64,
    /// End-to-end SNR in 2500 Hz at the listener, dB.
    pub snr_db: f64,
    pub tx_elevation_deg: f64,
    pub rx_elevation_deg: f64,
}

fn linear(sat: &Sat) -> Option<&Linear> {
    match &sat.payload {
        Payload::Linear(l) => Some(l),
        _ => None,
    }
}

/// Relay one transmission to one listener. `tx_hz` is the frequency the
/// player's transmitter is actually on (Doppler pre-correction included);
/// positions are (lat, lon) degrees. `rx_noise_dbw` is the listener's noise
/// power in the SNR bandwidth.
#[allow(clippy::too_many_arguments)]
pub fn relay(
    sat: &Sat,
    tx_hz: f64,
    tx_pos: (f64, f64),
    tx_power_w: f64,
    tx_ant: &Antenna,
    rx_pos: (f64, f64),
    rx_noise_dbw: f64,
    unix: f64,
) -> Option<Relayed> {
    let t = linear(sat)?;
    let o = &sat.orbit;
    let (tx_el, _, _) = look_angles(o, unix, tx_pos.0, tx_pos.1);
    let (rx_el, _, _) = look_angles(o, unix, rx_pos.0, rx_pos.1);
    if tx_el < 0.0 || rx_el < 0.0 {
        return None;
    }
    // The satellite hears the transmission shifted by the uplink Doppler,
    // which is the downlink Doppler at the transmitter scaled by frequency.
    let down_nom = 0.5 * (t.down_lo_hz + t.down_hi_hz);
    let up_shift = doppler_hz(o, unix, tx_pos.0, tx_pos.1) * (tx_hz / down_nom);
    let at_sat = tx_hz + up_shift;
    let mapped = map_up_to_down(t, at_sat)?;
    let ub = uplink_budget(o, tx_pos, unix, tx_hz / 1e6, tx_power_w, tx_ant, SAT_NOISE_K, BW_HZ, MIN_UP_SNR_DB)?;
    if ub.margin_db < 0.0 {
        return None;
    }
    let dn = downlink_snr_db(o, rx_pos, unix, mapped / 1e6, t.eirp_dbw, rx_noise_dbw)?;
    let down_shift = doppler_hz(o, unix, rx_pos.0, rx_pos.1) * (mapped / down_nom);
    Some(Relayed {
        down_hz: mapped + down_shift,
        snr_db: end_to_end_snr_db(ub.snr_db, dn),
        tx_elevation_deg: tx_el,
        rx_elevation_deg: rx_el,
    })
}

/// Relay to every listener in the footprint; entries are (index into
/// `listeners`, what that listener hears).
#[allow(clippy::too_many_arguments)]
pub fn relay_to_all(
    sat: &Sat,
    tx_hz: f64,
    tx_pos: (f64, f64),
    tx_power_w: f64,
    tx_ant: &Antenna,
    listeners: &[((f64, f64), f64)],
    unix: f64,
) -> Vec<(usize, Relayed)> {
    listeners
        .iter()
        .enumerate()
        .filter_map(|(i, (pos, noise))| {
            relay(sat, tx_hz, tx_pos, tx_power_w, tx_ant, *pos, *noise, unix).map(|r| (i, r))
        })
        .collect()
}

/// Uplink frequency that lands on `down_hz` (nominal, Doppler ignored).
pub fn uplink_for_downlink(t: &Linear, down_hz: f64) -> Option<f64> {
    if !(down_hz >= t.down_lo_hz && down_hz <= t.down_hi_hz) {
        return None;
    }
    let off = down_hz - t.down_lo_hz;
    Some(if t.inverting { t.up_hi_hz - off } else { t.up_lo_hz + off })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space::sat_catalog::catalog;

    fn lin(inverting: bool) -> Linear {
        Linear {
            name: "t",
            up_lo_hz: 21_100_000.0,
            up_hi_hz: 21_200_000.0,
            down_lo_hz: 28_300_000.0,
            down_hi_hz: 28_400_000.0,
            inverting,
            eirp_dbw: 10.0,
        }
    }

    #[test]
    fn uplink_for_downlink_inverts_map() {
        for inv in [false, true] {
            let t = lin(inv);
            let up = uplink_for_downlink(&t, 28_350_000.0).unwrap();
            let back = map_up_to_down(&t, up).unwrap();
            assert!((back - 28_350_000.0).abs() < 1e-6);
        }
        assert!(uplink_for_downlink(&lin(false), 29_000_000.0).is_none());
    }

    #[test]
    fn inverting_flips_sideband_direction() {
        let a = map_up_to_down(&lin(true), 21_110_000.0).unwrap();
        let b = map_up_to_down(&lin(true), 21_120_000.0).unwrap();
        assert!(b < a);
        let c = map_up_to_down(&lin(false), 21_110_000.0).unwrap();
        let d = map_up_to_down(&lin(false), 21_120_000.0).unwrap();
        assert!(d > c);
    }

    #[test]
    fn out_of_passband_or_non_linear_is_not_relayed() {
        let ant = Antenna::default();
        for sat in catalog() {
            // Far outside any passband.
            assert!(relay(&sat, 7_100_000.0, (50.0, 8.0), 100.0, &ant, (50.0, 8.0), -150.0, 1.79e9).is_none());
        }
    }

    #[test]
    fn relayed_signal_lands_in_downlink_band_when_overhead() {
        let ant = Antenna::default();
        // Search a day for a moment a linear satellite is above the horizon
        // for two nearby stations; then the relay must land on the downlink.
        let mut found = false;
        'outer: for sat in catalog() {
            let t = match linear(&sat) { Some(t) => *t, None => continue };
            let mid = 0.5 * (t.up_lo_hz + t.up_hi_hz);
            let mut u = 1.79e9;
            while u < 1.79e9 + 86400.0 {
                let (el, _, _) = look_angles(&sat.orbit, u, 50.0, 8.0);
                if el > 20.0 {
                    if let Some(r) = relay(&sat, mid, (50.0, 8.0), 100.0, &ant, (51.0, 9.0), -150.0, u) {
                        assert!((r.down_hz - (t.down_lo_hz + t.down_hi_hz) * 0.5).abs() < 200_000.0);
                        assert!(r.rx_elevation_deg >= 0.0);
                        found = true;
                        break 'outer;
                    }
                }
                u += 30.0;
            }
        }
        assert!(found, "no relay opportunity found in a day");
    }
}
