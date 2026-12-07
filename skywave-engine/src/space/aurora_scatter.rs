// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//! Auroral backscatter (mostly 28..144 MHz, occasionally 10 m).
//! - `is_possible(k, gmlat_tx, gmlat_rx, f_mhz)`: K >= 4, both stations poleward of 45 deg geomagnetic, 20..150 MHz.
//! - `extra_loss_db(f_mhz, k, dist_km)`: 30..60 dB over normal, lower with K and lower f.
//! - `doppler_spread_hz(f_mhz, k)`: the "buzzy" spread, 200..1000 Hz at 144 MHz, linear in f.
//! - `pointing_az_deg_north()`: beams point roughly north.
//! - `distortion_description(spread_hz)`: text label for the sound.
//!
//! Geomagnetic latitudes come from `crate::real::geomag::geomag_lat_deg`.

#[allow(unused_imports)]
use crate::real::geomag::*;

/// True when auroral backscatter is plausible.
pub fn is_possible(k_index: f64, geomag_lat_tx: f64, geomag_lat_rx: f64, f_mhz: f64) -> bool {
    k_index >= 4.0
        && geomag_lat_tx.abs() >= 45.0
        && geomag_lat_rx.abs() >= 45.0
        && (20.0..=150.0).contains(&f_mhz)
}

/// Extra loss over the normal path, clamped to 30..60 dB. Better (lower) with high K and lower frequency.
pub fn extra_loss_db(f_mhz: f64, k_index: f64, dist_km: f64) -> f64 {
    let base = 45.0 + 15.0 * (f_mhz / 150.0) - 3.0 * (k_index - 4.0);
    let dist_pen = 0.002 * (dist_km - 1000.0).abs();
    (base + dist_pen).clamp(30.0, 60.0)
}

/// Doppler spread in Hz: 200..1000 Hz at 144 MHz, scaling linearly with frequency and rising with K.
pub fn doppler_spread_hz(f_mhz: f64, k_index: f64) -> f64 {
    let k_frac = ((k_index - 4.0) / 5.0).clamp(0.0, 1.0);
    (f_mhz / 144.0) * (200.0 + 800.0 * k_frac)
}

/// Aurora scatter beams point roughly north (azimuth 0 degrees), toward the auroral oval.
pub fn pointing_az_deg_north() -> f64 {
    0.0
}

/// Human description of the signal distortion for a given spread.
pub fn distortion_description(spread_hz: f64) -> &'static str {
    if spread_hz < 100.0 {
        "slightly rough"
    } else if spread_hz < 300.0 {
        "raspy, hoarse"
    } else if spread_hz < 600.0 {
        "buzzy, whooshing"
    } else {
        "harsh buzz, speech barely readable"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thresholds() {
        assert!(is_possible(5.0, 60.0, 55.0, 144.0));
        assert!(!is_possible(3.0, 60.0, 55.0, 144.0));
        assert!(!is_possible(5.0, 40.0, 55.0, 144.0));
        assert!(!is_possible(5.0, 60.0, 55.0, 10.0));
        assert!(!is_possible(5.0, 60.0, 55.0, 200.0));
    }

    #[test]
    fn loss_range_and_trends() {
        for k in 4..=9 {
            let l = extra_loss_db(144.0, k as f64, 1000.0);
            assert!((30.0..=60.0).contains(&l));
        }
        assert!(extra_loss_db(144.0, 8.0, 1000.0) < extra_loss_db(144.0, 4.0, 1000.0));
        assert!(extra_loss_db(50.0, 5.0, 1000.0) < extra_loss_db(144.0, 5.0, 1000.0));
    }

    #[test]
    fn doppler_monotonic() {
        assert!((doppler_spread_hz(144.0, 4.0) - 200.0).abs() < 1e-9);
        assert!((doppler_spread_hz(144.0, 9.0) - 1000.0).abs() < 1e-9);
        assert!(doppler_spread_hz(144.0, 7.0) > doppler_spread_hz(144.0, 5.0));
        assert!(doppler_spread_hz(144.0, 6.0) > doppler_spread_hz(50.0, 6.0));
    }

    #[test]
    fn pointing_and_description() {
        assert_eq!(pointing_az_deg_north(), 0.0);
        assert_ne!(distortion_description(50.0), distortion_description(900.0));
    }
}
