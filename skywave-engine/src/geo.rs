// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Places on the Earth and the distance between them.

/// Mean Earth radius in km (the usual value used for great-circle maths).
pub const EARTH_RADIUS_KM: f64 = 6371.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LatLon {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

impl LatLon {
    pub fn new(lat_deg: f64, lon_deg: f64) -> LatLon {
        LatLon { lat_deg, lon_deg }
    }
}

/// Angle at the Earth's centre between two places, in radians (haversine).
pub fn central_angle(a: LatLon, b: LatLon) -> f64 {
    let p1 = a.lat_deg.to_radians();
    let p2 = b.lat_deg.to_radians();
    let dp = p2 - p1;
    let dl = (b.lon_deg - a.lon_deg).to_radians();
    let h = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * h.sqrt().atan2((1.0 - h).max(0.0).sqrt())
}

/// Great-circle ground distance in km.
pub fn great_circle_km(a: LatLon, b: LatLon) -> f64 {
    EARTH_RADIUS_KM * central_angle(a, b)
}

/// Point halfway along the great circle between two places.
pub fn midpoint(a: LatLon, b: LatLon) -> LatLon {
    let p1 = a.lat_deg.to_radians();
    let p2 = b.lat_deg.to_radians();
    let dl = (b.lon_deg - a.lon_deg).to_radians();
    let bx = p2.cos() * dl.cos();
    let by = p2.cos() * dl.sin();
    let pm = (p1.sin() + p2.sin()).atan2(((p1.cos() + bx).powi(2) + by.powi(2)).sqrt());
    let lm = a.lon_deg.to_radians() + by.atan2(p1.cos() + bx);
    let mut lon = lm.to_degrees();
    while lon > 180.0 {
        lon -= 360.0;
    }
    while lon < -180.0 {
        lon += 360.0;
    }
    LatLon::new(pm.to_degrees(), lon)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quarter_meridian_is_exact() {
        // Equator to pole is a quarter of the circumference: pi/2 * R.
        let d = great_circle_km(LatLon::new(0.0, 0.0), LatLon::new(90.0, 0.0));
        let expect = std::f64::consts::FRAC_PI_2 * EARTH_RADIUS_KM;
        assert!((d - expect).abs() < 1e-6, "{d} vs {expect}");
        assert!((d - 10007.54).abs() < 0.01);
    }

    #[test]
    fn one_degree_of_longitude_on_equator() {
        let d = great_circle_km(LatLon::new(0.0, 0.0), LatLon::new(0.0, 1.0));
        assert!((d - 111.195).abs() < 0.01, "{d}");
    }

    #[test]
    fn london_to_new_york_is_about_5570_km() {
        // Widely published great-circle distance, about 5570 km.
        let d = great_circle_km(LatLon::new(51.5074, -0.1278), LatLon::new(40.7128, -74.0060));
        assert!((d - 5570.0).abs() < 15.0, "{d}");
    }

    #[test]
    fn distance_is_zero_to_itself_and_symmetric() {
        let a = LatLon::new(10.0, 20.0);
        let b = LatLon::new(-33.0, 151.0);
        assert!(great_circle_km(a, a) < 1e-9);
        assert!((great_circle_km(a, b) - great_circle_km(b, a)).abs() < 1e-9);
    }

    #[test]
    fn midpoint_on_equator() {
        let m = midpoint(LatLon::new(0.0, 0.0), LatLon::new(0.0, 90.0));
        assert!(m.lat_deg.abs() < 1e-9);
        assert!((m.lon_deg - 45.0).abs() < 1e-9);
    }
}
