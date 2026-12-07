// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Long-path propagation helpers: the signal travels the far way around the
//! Earth (the great circle the long way round).

use crate::geo::{midpoint, LatLon, EARTH_RADIUS_KM};
use std::f64::consts::PI;

/// Length of the long path for a given short-path length (km).
pub fn long_path_km(short_km: f64) -> f64 {
    2.0 * PI * EARTH_RADIUS_KM - short_km
}

/// Initial great-circle bearing of the short path from `from` to `to`, degrees 0..360.
pub fn short_path_bearing_deg(from: LatLon, to: LatLon) -> f64 {
    let p1 = from.lat_deg.to_radians();
    let p2 = to.lat_deg.to_radians();
    let dl = (to.lon_deg - from.lon_deg).to_radians();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    y.atan2(x).to_degrees().rem_euclid(360.0)
}

/// Initial bearing of the long path: short-path bearing plus 180, normalized 0..360.
pub fn long_path_bearing_deg(from: LatLon, to: LatLon) -> f64 {
    (short_path_bearing_deg(from, to) + 180.0).rem_euclid(360.0)
}

/// Midpoint of the long path: the antipode of the short-path midpoint.
pub fn long_path_midpoint(a: LatLon, b: LatLon) -> LatLon {
    let m = midpoint(a, b);
    let lon = (m.lon_deg + 360.0).rem_euclid(360.0) - 180.0;
    LatLon::new(-m.lat_deg, lon)
}

/// Extra loss (dB) of a long path: 0 below 10000 km, then about 3 dB per
/// additional 1000 km. A rough approximation; scatter and focusing are ignored.
pub fn long_path_loss_extra_db(long_km: f64) -> f64 {
    if long_km <= 10000.0 {
        0.0
    } else {
        3.0 * (long_km - 10000.0) / 1000.0
    }
}

/// True only when the long path is the shorter one. long < short exactly when
/// short > pi*R = 20015.09 km; the threshold is set to 20015.0 km. The
/// frequency is unused (reserved for future frequency-dependent preference).
pub fn prefer_long_path(short_km: f64, _f_mhz: f64) -> bool {
    short_km > 20015.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo::great_circle_km;

    #[test]
    fn long_path_length() {
        // 2*pi*6371 - 5570 = 34460.2 km
        assert!((long_path_km(5570.0) - 34460.17).abs() < 0.1);
        let a = LatLon::new(51.5, -0.1);
        let b = LatLon::new(40.7, -74.0);
        let s = great_circle_km(a, b);
        assert!((s + long_path_km(s) - 2.0 * PI * EARTH_RADIUS_KM).abs() < 1e-9);
    }

    #[test]
    fn bearings() {
        let lon = LatLon::new(51.5, -0.1);
        let ny = LatLon::new(40.7, -74.0);
        let s = short_path_bearing_deg(lon, ny);
        assert!((s - 288.0).abs() < 2.0, "short bearing {}", s);
        let l = long_path_bearing_deg(lon, ny);
        assert!(((l - s).rem_euclid(360.0) - 180.0).abs() < 1e-9);
        assert!((0.0..360.0).contains(&l));
    }

    #[test]
    fn antipode_midpoint() {
        let m = long_path_midpoint(LatLon::new(0.0, 0.0), LatLon::new(0.0, 90.0));
        assert!(m.lat_deg.abs() < 1e-9);
        assert!((m.lon_deg + 135.0).abs() < 1e-9, "lon {}", m.lon_deg);
    }

    #[test]
    fn extra_loss() {
        assert_eq!(long_path_loss_extra_db(9000.0), 0.0);
        assert_eq!(long_path_loss_extra_db(10000.0), 0.0);
        assert!((long_path_loss_extra_db(13000.0) - 9.0).abs() < 1e-9);
    }

    #[test]
    fn preference() {
        assert!(!prefer_long_path(10000.0, 14.0));
        assert!(!prefer_long_path(20015.0, 14.0));
        assert!(prefer_long_path(20016.0, 14.0));
        assert!(long_path_km(20016.0) < 20016.0);
    }
}
