// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Amateur-satellite transponder models.
//!
//! API SUMMARY
//! - [`Linear`]: linear transponder description (uplink/downlink passbands, inverting flag, EIRP).
//! - [`map_up_to_down`]: translate an uplink frequency to the downlink (None outside passband).
//! - [`passband_hz`]: width of the passband.
//! - [`shared_power_dbw`]: downlink power share of one user, proportional to uplink power, minus 1 dB.
//! - [`alc_suppression_db`]: suppression of weak users by a stronger one (0 dB within 3 dB, then 1 dB/dB).
//! - [`two_leg_doppler_hz`]: Doppler on the uplink (at the satellite) and downlink (at the receiver).
//! - [`total_link_loss_db`]: sum of uplink loss, downlink loss, minus satellite gain.
//! - [`FmRepeater`], [`fm_capture`], [`repeater_accepts`]: fixed-pair FM repeater model.
//!
//! Satellites here use HF-style frequencies: uplink in the 15 m band (about
//! 21 MHz), downlink in the 10 m band (28-29.7 MHz).

/// Speed of light in km/s.
const C_KM_S: f64 = 299_792.458;

/// Linear (SSB/CW) transponder translating a whole band.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Linear {
    pub name: &'static str,
    pub up_lo_hz: f64,
    pub up_hi_hz: f64,
    pub down_lo_hz: f64,
    pub down_hi_hz: f64,
    pub inverting: bool,
    pub eirp_dbw: f64,
}

/// Map an uplink frequency to the downlink frequency.
///
/// Non-inverting: the low end of the uplink maps to the low end of the
/// downlink. Inverting: the low end of the uplink maps to the high end of
/// the downlink. Returns `None` outside the uplink passband.
pub fn map_up_to_down(t: &Linear, up_hz: f64) -> Option<f64> {
    if !(up_hz >= t.up_lo_hz && up_hz <= t.up_hi_hz) {
        return None;
    }
    let off = up_hz - t.up_lo_hz;
    Some(if t.inverting {
        t.down_hi_hz - off
    } else {
        t.down_lo_hz + off
    })
}

/// Passband width in Hz (uplink side).
pub fn passband_hz(t: &Linear) -> f64 {
    t.up_hi_hz - t.up_lo_hz
}

/// Loss in the transponder's output stage when sharing power, in dB.
const SHARE_LOSS_DB: f64 = 1.0;

/// Downlink power (dBW) available to user `me_index`.
///
/// The limiter divides the total EIRP in proportion to received uplink power:
/// in linear terms each user gets `total * p_i / sum(p)`, so the strongest
/// signal captures most of the transponder. A fixed 1 dB loss is then
/// subtracted. `level_dbw` holds each user's received uplink level in dBW.
pub fn shared_power_dbw(total_eirp_dbw: f64, level_dbw: &[f64], me_index: usize) -> f64 {
    let lin = |db: f64| 10f64.powf(db / 10.0);
    let sum: f64 = level_dbw.iter().map(|&l| lin(l)).sum();
    let mine = lin(level_dbw[me_index]);
    10.0 * (lin(total_eirp_dbw) * mine / sum).log10() - SHARE_LOSS_DB
}

/// Satellite AGC/ALC suppression in dB (a non-negative attenuation).
///
/// A user within 3 dB of the strongest signal is not suppressed (0 dB).
/// Beyond that, the suppression grows by 1 dB per dB of difference:
/// `max(0, strongest - mine - 3)`.
pub fn alc_suppression_db(my_up_dbw: f64, strongest_up_dbw: f64) -> f64 {
    (strongest_up_dbw - my_up_dbw - 3.0).max(0.0)
}

/// Doppler shifts on both legs of a transponder, in Hz.
///
/// Sign convention: a range rate is positive when the path is lengthening
/// (receding) and negative when shortening (approaching). Each shift is
/// `f * (-v / c)`, so approaching raises the received frequency.
/// `range_rate_to_tx_km_s` is the range rate between the transmitter and the
/// satellite; `range_rate_to_rx_km_s` that between the satellite and the
/// receiver. Returns (uplink shift as seen at the satellite, downlink shift
/// as seen at the receiver).
pub fn two_leg_doppler_hz(
    up_hz: f64,
    down_hz: f64,
    range_rate_to_tx_km_s: f64,
    range_rate_to_rx_km_s: f64,
) -> (f64, f64) {
    (
        up_hz * (-range_rate_to_tx_km_s / C_KM_S),
        down_hz * (-range_rate_to_rx_km_s / C_KM_S),
    )
}

/// Total end-to-end loss in dB: uplink loss + downlink loss - satellite gain.
pub fn total_link_loss_db(up_loss_db: f64, down_loss_db: f64, sat_gain_db: f64) -> f64 {
    up_loss_db + down_loss_db - sat_gain_db
}

/// FM repeater satellite with a fixed uplink/downlink pair.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FmRepeater {
    pub name: &'static str,
    pub up_hz: f64,
    pub down_hz: f64,
    pub ctcss_hz: Option<f64>,
    pub eirp_dbw: f64,
}

/// FM capture effect: the strongest signal wins if it exceeds the other by
/// at least 6 dB.
pub fn fm_capture(strongest_db: f64, other_db: f64) -> bool {
    strongest_db - other_db >= 6.0
}

/// Does the repeater accept this transmission?
///
/// The uplink must be within 3 kHz of the input frequency and, if the
/// repeater requires a CTCSS tone, the tone must be within 1 Hz of it.
pub fn repeater_accepts(r: &FmRepeater, up_hz: f64, tone_hz: Option<f64>) -> bool {
    if (up_hz - r.up_hz).abs() > 3000.0 {
        return false;
    }
    match r.ctcss_hz {
        None => true,
        Some(req) => matches!(tone_hz, Some(t) if (t - req).abs() <= 1.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lin(inv: bool) -> Linear {
        Linear {
            name: "T",
            up_lo_hz: 21_100_000.0,
            up_hi_hz: 21_150_000.0,
            down_lo_hz: 28_100_000.0,
            down_hi_hz: 28_150_000.0,
            inverting: inv,
            eirp_dbw: 10.0,
        }
    }

    #[test]
    fn mapping_edges() {
        let t = lin(true);
        assert_eq!(map_up_to_down(&t, t.up_lo_hz), Some(t.down_hi_hz));
        assert_eq!(map_up_to_down(&t, t.up_hi_hz), Some(t.down_lo_hz));
        let t = lin(false);
        assert_eq!(map_up_to_down(&t, t.up_lo_hz), Some(t.down_lo_hz));
        assert_eq!(map_up_to_down(&t, t.up_hi_hz), Some(t.down_hi_hz));
        assert_eq!(map_up_to_down(&t, 21_000_000.0), None);
        assert_eq!(map_up_to_down(&t, 21_200_000.0), None);
        assert_eq!(passband_hz(&t), 50_000.0);
    }

    #[test]
    fn power_share_sums_to_total_minus_1db() {
        let levels = [-150.0, -153.0, -160.0];
        let total = 12.0;
        let sum: f64 = (0..3)
            .map(|i| 10f64.powf(shared_power_dbw(total, &levels, i) / 10.0))
            .sum();
        let expect = 10f64.powf((total - 1.0) / 10.0);
        assert!((sum - expect).abs() / expect < 1e-9);
        // Strongest gets the biggest share.
        assert!(shared_power_dbw(total, &levels, 0) > shared_power_dbw(total, &levels, 2));
        // A lone user gets total - 1 dB.
        assert!((shared_power_dbw(total, &[-150.0], 0) - (total - 1.0)).abs() < 1e-9);
    }

    #[test]
    fn alc_thresholds() {
        assert_eq!(alc_suppression_db(-100.0, -100.0), 0.0);
        assert_eq!(alc_suppression_db(-103.0, -100.0), 0.0);
        assert!((alc_suppression_db(-110.0, -100.0) - 7.0).abs() < 1e-12);
        assert_eq!(alc_suppression_db(-95.0, -100.0), 0.0);
    }

    #[test]
    fn doppler_signs_and_magnitude() {
        // Approaching (negative range rate) raises frequency.
        let (u, d) = two_leg_doppler_hz(21.0e6, 28.0e6, -5.0, -5.0);
        assert!(u > 0.0 && d > 0.0);
        let (u, d) = two_leg_doppler_hz(21.0e6, 28.0e6, 5.0, 5.0);
        assert!(u < 0.0 && d < 0.0);
        // 21e6 * 5 / 299792.458 = 350.2 Hz.
        assert!((u.abs() - 350.2).abs() < 0.5);
        assert!((d.abs() - 28.0e6 * 5.0 / 299_792.458).abs() < 1e-6);
    }

    #[test]
    fn total_loss_sum() {
        assert_eq!(total_link_loss_db(140.0, 150.0, 20.0), 270.0);
    }

    #[test]
    fn repeater_gate_and_capture() {
        let r = FmRepeater {
            name: "R",
            up_hz: 21_250_000.0,
            down_hz: 29_500_000.0,
            ctcss_hz: Some(67.0),
            eirp_dbw: 5.0,
        };
        assert!(repeater_accepts(&r, 21_251_000.0, Some(67.0)));
        assert!(repeater_accepts(&r, 21_250_000.0, Some(67.9)));
        assert!(!repeater_accepts(&r, 21_250_000.0, Some(71.9)));
        assert!(!repeater_accepts(&r, 21_250_000.0, None));
        assert!(!repeater_accepts(&r, 21_254_000.0, Some(67.0)));
        let open = FmRepeater { ctcss_hz: None, ..r };
        assert!(repeater_accepts(&open, 21_250_000.0, None));
        assert!(fm_capture(-100.0, -106.0));
        assert!(!fm_capture(-100.0, -105.0));
    }
}
