// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Level 0 ionosphere: a very simple F2 layer.
//!
//! This is our own small approximation, not IRI. It follows the right shape
//! (more sun and more solar flux give a higher critical frequency) so that the
//! band opens and closes through the day. Level 2 will replace it with a real
//! model.

use crate::geo::EARTH_RADIUS_KM;

/// Height of the F2 layer used for reflection, km.
pub const F2_HEIGHT_KM: f64 = 300.0;
/// Height used for D-layer absorption, km.
pub const D_HEIGHT_KM: f64 = 100.0;
/// Longest single F2 hop, km.
pub const MAX_HOP_KM: f64 = 4000.0;

/// Smoothed sunspot number from 10.7 cm solar flux, using the common
/// Covington-style fit SFI = 63.7 + 0.728 SSN (linear part). Approximate.
pub fn sfi_to_ssn(sfi: f64) -> f64 {
    ((sfi - 63.7) / 0.728).max(0.0)
}

/// F2 critical frequency in MHz for a solar flux and the cosine of the solar
/// zenith angle at the middle of the path.
///
/// Noon value is 5 MHz at SFI 70 and rises 0.05 MHz per SFI point. At night it
/// falls to 45 percent of that. A smooth step joins the two around sunrise/sunset.
pub fn fof2_mhz(sfi: f64, cos_zenith: f64) -> f64 {
    let day = 5.0 + 0.05 * (sfi.max(60.0) - 70.0);
    let night = 0.45 * day;
    let w = ((cos_zenith + 0.1) / 0.4).clamp(0.0, 1.0);
    let w = w * w * (3.0 - 2.0 * w); // smoothstep
    night + (day - night) * w
}

/// Angle (radians) between the ray and the vertical where it meets a layer at
/// `height_km`, for a hop covering `hop_km` of ground. Curved Earth geometry:
/// tan(phi) = R sin(theta) / ((R + h) - R cos(theta)), theta = hop / (2R).
pub fn incidence_angle(hop_km: f64, height_km: f64) -> f64 {
    let r = EARTH_RADIUS_KM;
    let theta = hop_km / (2.0 * r);
    (r * theta.sin()).atan2((r + height_km) - r * theta.cos())
}

/// sec(phi): how much higher than the critical frequency a hop can go
/// (the "MUF factor"), for a layer at `height_km`.
pub fn secant_phi(hop_km: f64, height_km: f64) -> f64 {
    1.0 / incidence_angle(hop_km, height_km).cos()
}

/// Length in km of one leg (ground to layer) of a hop.
pub fn leg_length_km(hop_km: f64, height_km: f64) -> f64 {
    let r = EARTH_RADIUS_KM;
    let theta = hop_km / (2.0 * r);
    let rh = r + height_km;
    (r * r + rh * rh - 2.0 * r * rh * theta.cos()).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ssn_from_flux() {
        assert_eq!(sfi_to_ssn(63.7), 0.0);
        assert_eq!(sfi_to_ssn(50.0), 0.0);
        assert!((sfi_to_ssn(150.0) - 118.5).abs() < 0.1);
    }

    #[test]
    fn muf_factor_for_3000_km_f2_hop() {
        // M(3000)F2 for a 300 km layer on a curved Earth: about 3.28
        // (published typical values are between 3.0 and 3.6).
        let m = secant_phi(3000.0, F2_HEIGHT_KM);
        assert!((3.25..3.31).contains(&m), "{m}");
    }

    #[test]
    fn muf_factor_is_one_for_zero_distance() {
        let m = secant_phi(1.0, F2_HEIGHT_KM);
        assert!((m - 1.0).abs() < 1e-3, "{m}");
    }

    #[test]
    fn short_hop_matches_flat_earth_secant_law() {
        // Flat Earth: tan(phi) = (d/2)/h. For 600 km and h = 300 km: sec = sqrt(2).
        let m = secant_phi(600.0, F2_HEIGHT_KM);
        assert!((m / 2f64.sqrt() - 1.0).abs() < 0.03, "{m}");
    }

    #[test]
    fn muf_factor_grows_with_distance() {
        let mut last = 0.0;
        for d in [200.0, 600.0, 1500.0, 3000.0, 4000.0] {
            let m = secant_phi(d, F2_HEIGHT_KM);
            assert!(m > last);
            last = m;
        }
    }

    #[test]
    fn leg_length_is_at_least_the_height() {
        assert!((leg_length_km(0.0, F2_HEIGHT_KM) - 300.0).abs() < 1e-6);
        assert!(leg_length_km(3000.0, F2_HEIGHT_KM) > 1500.0);
    }

    #[test]
    fn fof2_is_higher_by_day_and_with_more_flux() {
        let noon = fof2_mhz(150.0, 1.0);
        let night = fof2_mhz(150.0, -0.5);
        assert!(noon > 2.0 * night);
        assert!(fof2_mhz(200.0, 1.0) > fof2_mhz(70.0, 1.0));
        assert!((fof2_mhz(70.0, 1.0) - 5.0).abs() < 1e-9);
    }
}
