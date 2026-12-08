// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! D-layer (non-deviative) absorption.
//!
//! API SUMMARY
//! - `absorption_index(cos_zenith, ssn, foe, lat_deg, day_of_year) -> f64`
//!   absorption index I (dimensionless, about 1 at mid-latitude noon, 0.05
//!   at night).
//! - `hop_absorption_db(f_mhz, fh_mhz, i_index, sec_phi_d) -> f64`
//!   dB per hop = 677.2 * I * sec / ((f + fH)^1.98 + 10.2).
//! - `night_residual_db(f_mhz) -> f64` small E-region night loss per hop,
//!   0.5 dB at 3.5 MHz, scaling as 1/f^2.
//! - `total_path_absorption_db(hops, f_mhz, fh_mhz, i_index, sec_phi_d) -> f64`
//!   hops * (hop absorption + night residual).
//! - `absorption_distribution_db(median_db, decile_ratio) -> (lower, upper)`
//!   decile values of the absorption.
//!
//! Sources (public science, clean-room): ITU-R P.533 (P.533-13, section
//! 5.2.2, eqs 20-23) was read as text. What was confirmed from it: the
//! absorption is a product of a frequency term using the vertical-incidence
//! equivalent frequency and the longitudinal gyrofrequency fL = fH sin(dip),
//! a solar-zenith factor F(chi) = cos^p(0.881 chi) with a floor of 0.02,
//! chi capped at 102 degrees, the sec(i) obliquity factor, and an R12
//! dependence. Equation 20 itself is an embedded equation object that could
//! not be read as text, and the figures (AT noon factor vs latitude and
//! month, layer penetration factor vs fv/foE, exponent p vs dip) are images.
//! So the following were NOT confirmed from the source and come from the
//! task statement / older CCIR-style practice: the 677.2, 1.98 and 10.2
//! constants, the (1 + 0.0037 SSN) sunspot factor, the fixed exponent 1.3
//! (P.533 uses a dip-dependent p from a figure), and the size of the winter
//! anomaly (+25 % here). The latitude noon factor `noon_lat_factor` is a
//! plain engineering approximation of the shape of the AT-noon figure, not
//! digitised numbers. The foE argument is accepted but unused because the
//! penetration factor figure was not available.

use std::f64::consts::PI;

/// Residual absorption index at night.
const NIGHT_INDEX: f64 = 0.05;
/// Winter anomaly enhancement at mid latitudes (fraction); unconfirmed size.
const WINTER_ENHANCEMENT: f64 = 0.25;

/// Approximate noon latitude factor: 1 at the equator, about 0.65 at 45 deg.
/// Engineering approximation, not read from the P.533 figure.
fn noon_lat_factor(lat_deg: f64) -> f64 {
    let c = lat_deg.to_radians().cos();
    0.3 + 0.7 * c * c
}

/// Winter anomaly multiplier (1.0 .. 1.0 + WINTER_ENHANCEMENT).
fn winter_factor(lat_deg: f64, day_of_year: u32) -> f64 {
    let alat = lat_deg.abs();
    // Weight: 0 below 20 deg, 1 from 30 to 60 deg, falling to 0 at 75 deg.
    let w = if alat < 20.0 || alat > 75.0 {
        0.0
    } else if alat < 30.0 {
        (alat - 20.0) / 10.0
    } else if alat <= 60.0 {
        1.0
    } else {
        (75.0 - alat) / 15.0
    };
    // Northern winter peaks near day 355 (21 Dec); southern near day 172.
    let peak = if lat_deg >= 0.0 { 355.0 } else { 172.0 };
    let s = (2.0 * PI * (day_of_year as f64 - peak) / 365.0).cos();
    1.0 + WINTER_ENHANCEMENT * w * s.max(0.0)
}

/// Absorption index I.
pub fn absorption_index(cos_zenith: f64, ssn: f64, foe: f64, lat_deg: f64, day_of_year: u32) -> f64 {
    let _ = foe; // penetration factor figure unavailable; see module docs
    let cz = if cos_zenith.is_finite() { cos_zenith.clamp(-1.0, 1.0) } else { -1.0 };
    // The solar term runs on to a zenith angle of 102 degrees, where it meets the
    // night value, so there is no step at the horizon.
    let chi = cz.acos().min(102.0_f64.to_radians());
    let ssn = if ssn.is_finite() { ssn.max(0.0) } else { 0.0 };
    let f_chi = (0.881 * chi).cos().max(0.0).powf(1.3).max(0.02);
    let i = (1.0 + 0.0037 * ssn) * f_chi * noon_lat_factor(lat_deg) * winter_factor(lat_deg, day_of_year);
    i.max(NIGHT_INDEX)
}

/// Absorption in dB for one hop.
pub fn hop_absorption_db(f_mhz: f64, fh_mhz: f64, i_index: f64, sec_phi_d: f64) -> f64 {
    let f = f_mhz.max(0.1);
    let fh = fh_mhz.max(0.0);
    677.2 * i_index.max(0.0) * sec_phi_d.max(1.0) / ((f + fh).powf(1.98) + 10.2)
}

/// Small night-time E-region absorption per hop: 0.5 dB at 3.5 MHz, 1/f^2.
pub fn night_residual_db(f_mhz: f64) -> f64 {
    let f = f_mhz.max(0.1);
    0.5 * (3.5 / f).powi(2)
}

/// Total absorption over `hops` hops (linear in hops).
pub fn total_path_absorption_db(hops: u32, f_mhz: f64, fh_mhz: f64, i_index: f64, sec_phi_d: f64) -> f64 {
    hops as f64 * (hop_absorption_db(f_mhz, fh_mhz, i_index, sec_phi_d) + night_residual_db(f_mhz))
}

/// (lower decile, upper decile) of absorption given the median and the
/// ratio of upper decile to median (values below 1 are treated as 1).
pub fn absorption_distribution_db(median_db: f64, decile_ratio: f64) -> (f64, f64) {
    let r = if decile_ratio.is_finite() { decile_ratio.max(1.0) } else { 1.0 };
    let m = median_db.max(0.0);
    (m / r, m * r)
}

#[cfg(test)]
mod tests {
    use super::*;

    const JUNE: u32 = 172;
    const DEC: u32 = 355;

    #[test]
    fn night_gives_residual_only() {
        let i = absorption_index(-0.5, 100.0, 1.0, 45.0, JUNE);
        assert_eq!(i, NIGHT_INDEX);
        let h = hop_absorption_db(7.0, 1.0, i, 1.5);
        assert!(h < 1.0, "{h}");
        assert!((night_residual_db(3.5) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn noon_7mhz_window() {
        // I = 1.37 * 1 * (0.3 + 0.7 * 0.5) = 0.8905 in June at 45 deg.
        // dB = 677.2 * 0.8905 * 1.5 / (8^1.98 + 10.2) = 904.6 / 71.6 = 12.6
        let i = absorption_index(1.0, 100.0, 1.0, 45.0, JUNE);
        assert!((i - 0.8905).abs() < 0.01, "{i}");
        let db = hop_absorption_db(7.0, 1.0, i, 1.5);
        assert!(db > 10.0 && db < 15.0, "{db}");
    }

    #[test]
    fn falls_with_frequency_steeper_than_1_over_f() {
        let i = 1.0;
        let a = hop_absorption_db(3.5, 1.0, i, 1.5);
        let b = hop_absorption_db(7.0, 1.0, i, 1.5);
        let c = hop_absorption_db(14.0, 1.0, i, 1.5);
        assert!(a > b && b > c);
        assert!(a / b > 2.0, "{}", a / b);
    }

    #[test]
    fn grows_with_ssn() {
        let lo = absorption_index(0.8, 10.0, 1.0, 45.0, JUNE);
        let hi = absorption_index(0.8, 150.0, 1.0, 45.0, JUNE);
        assert!(hi > lo);
    }

    #[test]
    fn winter_exceeds_summer() {
        let w = absorption_index(1.0, 100.0, 1.0, 45.0, DEC);
        let s = absorption_index(1.0, 100.0, 1.0, 45.0, JUNE);
        assert!(w > s * 1.2 && w < s * 1.3, "{w} {s}");
    }

    #[test]
    fn two_hops_is_twice_one_hop() {
        let one = total_path_absorption_db(1, 7.0, 1.0, 0.9, 1.5);
        let two = total_path_absorption_db(2, 7.0, 1.0, 0.9, 1.5);
        assert!((two - 2.0 * one).abs() < 1e-9);
    }

    #[test]
    fn outputs_finite_and_distribution_ordered() {
        for &cz in &[-1.0, 0.0, 0.3, 1.0, f64::NAN] {
            for &lat in &[-80.0, 0.0, 45.0, 90.0] {
                let i = absorption_index(cz, 100.0, 2.0, lat, 100);
                assert!(i.is_finite() && i >= NIGHT_INDEX);
                assert!(hop_absorption_db(3.0, 1.0, i, 2.0).is_finite());
            }
        }
        let (lo, hi) = absorption_distribution_db(10.0, 1.5);
        assert!(lo < 10.0 && hi > 10.0 && lo.is_finite() && hi.is_finite());
    }
}
