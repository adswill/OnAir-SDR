// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Grey-line enhancement: HF signals along the day/night terminator enjoy
//! lower D-layer absorption at the day end while the night end keeps a
//! usable F layer, giving a few dB of extra signal.
//!
//! - `terminator_proximity(cos_zenith) -> f64`: 1.0 at the terminator, smoothly 0 beyond about +-0.17.
//! - `greyline_bonus_db(cz_tx, cz_rx, f_mhz, path_cz_mid) -> f64`: bonus in 0..=8 dB.
//! - `is_greyline(cz) -> bool`: true when |cos zenith| < 0.1.

use std::f64::consts::PI;

/// Half-width of the terminator zone in cos(zenith) (about 10 degrees).
const TERMINATOR_HALF_WIDTH: f64 = 0.17;
/// Maximum grey-line bonus in dB.
const MAX_BONUS_DB: f64 = 8.0;
/// Grey-line enhancement applies only below this frequency (MHz).
const MAX_GREYLINE_MHZ: f64 = 15.0;

/// 1.0 at the terminator (cos_zenith 0), falling smoothly (raised cosine)
/// to 0 at |cos_zenith| >= 0.17.
pub fn terminator_proximity(cos_zenith: f64) -> f64 {
    let a = cos_zenith.abs();
    if !a.is_finite() || a >= TERMINATOR_HALF_WIDTH {
        return 0.0;
    }
    0.5 * (1.0 + (PI * a / TERMINATOR_HALF_WIDTH).cos())
}

/// True when the point is within the grey-line band, |cos zenith| < 0.1.
pub fn is_greyline(cz: f64) -> bool {
    cz.abs() < 0.1
}

/// Grey-line bonus in dB, 0..=8 (an approximation, not measured data).
///
/// bonus = 8 dB * prox(tx) * prox(rx) * prox(path midpoint)
///
/// The product is large only when BOTH ends are near the terminator, and the
/// midpoint term scales it by how closely the path runs along the terminator.
/// Zero at or above 15 MHz. Symmetric in tx/rx and never negative.
pub fn greyline_bonus_db(cz_tx: f64, cz_rx: f64, f_mhz: f64, path_cz_mid: f64) -> f64 {
    if !(f_mhz < MAX_GREYLINE_MHZ) {
        return 0.0;
    }
    let b = MAX_BONUS_DB
        * terminator_proximity(cz_tx)
        * terminator_proximity(cz_rx)
        * terminator_proximity(path_cz_mid);
    b.clamp(0.0, MAX_BONUS_DB)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proximity_values() {
        assert!((terminator_proximity(0.0) - 1.0).abs() < 1e-12);
        let p = terminator_proximity(0.1);
        assert!(p > 0.0 && p < 1.0);
        assert!((terminator_proximity(-0.1) - p).abs() < 1e-12);
        assert_eq!(terminator_proximity(0.5), 0.0);
        assert_eq!(terminator_proximity(-0.5), 0.0);
    }

    #[test]
    fn greyline_flag() {
        assert!(is_greyline(0.0));
        assert!(is_greyline(0.09));
        assert!(!is_greyline(0.1));
        assert!(!is_greyline(-0.5));
    }

    #[test]
    fn bonus_rules() {
        let b = greyline_bonus_db(0.0, 0.0, 7.0, 0.0);
        assert!((b - 8.0).abs() < 1e-12);
        assert_eq!(greyline_bonus_db(0.0, 0.0, 15.0, 0.0), 0.0);
        assert_eq!(greyline_bonus_db(0.0, 0.0, 21.0, 0.0), 0.0);
        assert_eq!(greyline_bonus_db(0.5, 0.0, 7.0, 0.0), 0.0);
        assert_eq!(greyline_bonus_db(0.0, -0.9, 7.0, 0.0), 0.0);
    }

    #[test]
    fn bonus_symmetric_and_bounded() {
        let a = greyline_bonus_db(0.03, -0.08, 10.0, 0.05);
        let b = greyline_bonus_db(-0.08, 0.03, 10.0, 0.05);
        assert!((a - b).abs() < 1e-12);
        assert!(a >= 0.0 && a <= 8.0);
    }
}
