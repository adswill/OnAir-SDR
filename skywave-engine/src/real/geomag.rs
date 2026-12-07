// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Centred-dipole geomagnetic coordinates (public-science approximation).
//!
//! - `POLE_LAT_DEG`, `POLE_LON_DEG`: geomagnetic north pole used by the model.
//! - `geomag_lat_deg(lat, lon)`: geomagnetic latitude, degrees.
//! - `geomag_lon_deg(lat, lon)`: geomagnetic longitude, degrees in (-180, 180].
//! - `magnetic_dip_deg(lat_m)`: dip angle from `tan I = 2 tan(lat_m)`.
//! - `magnetic_local_time_hours(lat, lon, utc_hours)`: approximate MLT, 0..24.
//! - `gyro_freq_mhz(lat_m)`: electron gyrofrequency at the surface, MHz.
//!
//! All angles are degrees. Geomagnetic longitude is measured from the
//! geomagnetic meridian that contains the geographic north pole.

/// Approximate 2025 geomagnetic north pole latitude (degrees). The pole drifts
/// by several tenths of a degree per year, so this is only an approximation.
pub const POLE_LAT_DEG: f64 = 80.7;
/// Approximate 2025 geomagnetic north pole longitude (degrees east). Drifts.
pub const POLE_LON_DEG: f64 = -72.7;

/// Equatorial surface field strength of the dipole, gauss.
const B0_GAUSS: f64 = 0.31;
/// Electron gyrofrequency per gauss, MHz.
const GYRO_MHZ_PER_GAUSS: f64 = 2.8;

fn unit_vec(lat_deg: f64, lon_deg: f64) -> [f64; 3] {
    let (la, lo) = (lat_deg.to_radians(), lon_deg.to_radians());
    [la.cos() * lo.cos(), la.cos() * lo.sin(), la.sin()]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Geomagnetic latitude in degrees:
/// `sin(phi_m) = sin(phi) sin(phi_p) + cos(phi) cos(phi_p) cos(lambda - lambda_p)`.
pub fn geomag_lat_deg(lat: f64, lon: f64) -> f64 {
    let (phi, pp) = (lat.to_radians(), POLE_LAT_DEG.to_radians());
    let dl = (lon - POLE_LON_DEG).to_radians();
    let s = phi.sin() * pp.sin() + phi.cos() * pp.cos() * dl.cos();
    s.clamp(-1.0, 1.0).asin().to_degrees()
}

/// Geomagnetic longitude in degrees, in (-180, 180]. Zero is the geomagnetic
/// meridian through the geographic north pole.
pub fn geomag_lon_deg(lat: f64, lon: f64) -> f64 {
    let p = unit_vec(POLE_LAT_DEG, POLE_LON_DEG);
    let north = [0.0, 0.0, 1.0];
    let d = dot(north, p);
    let xr = [north[0] - d * p[0], north[1] - d * p[1], north[2] - d * p[2]];
    let n = dot(xr, xr).sqrt();
    let x = [xr[0] / n, xr[1] / n, xr[2] / n];
    let y = cross(p, x);
    let v = unit_vec(lat, lon);
    dot(v, y).atan2(dot(v, x)).to_degrees()
}

/// Magnetic dip angle in degrees from `tan I = 2 tan(lat_m)`.
pub fn magnetic_dip_deg(lat_m: f64) -> f64 {
    let l = lat_m.to_radians();
    (2.0 * l.sin()).atan2(l.cos()).to_degrees()
}

/// Approximate magnetic local time in hours (0..24).
///
/// Approximation: the Sun is taken on the geographic equator at the subsolar
/// longitude `-15 * (utc_hours - 12)` degrees (no declination, no equation of
/// time). MLT is 12 plus the geomagnetic-longitude difference between the
/// point and the Sun, divided by 15 deg/hour.
pub fn magnetic_local_time_hours(lat: f64, lon: f64, utc_hours: f64) -> f64 {
    let sun_lon = -15.0 * (utc_hours - 12.0);
    let m = geomag_lon_deg(lat, lon);
    let ms = geomag_lon_deg(0.0, sun_lon);
    (12.0 + (m - ms) / 15.0).rem_euclid(24.0)
}

/// Surface electron gyrofrequency in MHz at geomagnetic latitude `lat_m`:
/// `B = B0 sqrt(1 + 3 sin^2(lat_m))`, `fH = 2.8 MHz/G * B`, with B0 = 0.31 G.
pub fn gyro_freq_mhz(lat_m: f64) -> f64 {
    let s = lat_m.to_radians().sin();
    GYRO_MHZ_PER_GAUSS * B0_GAUSS * (1.0 + 3.0 * s * s).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geographic_pole_matches_formula() {
        // sin(phi_m) = sin(90) sin(phi_p) => phi_m = phi_p.
        assert!((geomag_lat_deg(90.0, 0.0) - POLE_LAT_DEG).abs() < 0.01);
    }

    #[test]
    fn pole_itself_is_90() {
        assert!((geomag_lat_deg(POLE_LAT_DEG, POLE_LON_DEG) - 90.0).abs() < 1e-6);
    }

    #[test]
    fn london_and_sydney() {
        let l = geomag_lat_deg(51.5, -0.1);
        assert!(l > 50.0 && l < 56.0, "london {l}");
        // Pure centred dipole with this pole gives about -40 deg.
        let s = geomag_lat_deg(-33.9, 151.2);
        assert!(s > -46.0 && s < -36.0, "sydney {s}");
    }

    #[test]
    fn equator_crossing() {
        let lon = POLE_LON_DEG + 90.0;
        assert!(geomag_lat_deg(0.0, lon).abs() < 1e-9);
    }

    #[test]
    fn dip_limits() {
        assert!(magnetic_dip_deg(0.0).abs() < 1e-9);
        assert!((magnetic_dip_deg(90.0) - 90.0).abs() < 1e-6);
    }

    #[test]
    fn gyro_limits() {
        assert!((gyro_freq_mhz(0.0) - 0.87).abs() < 0.02);
        assert!((gyro_freq_mhz(90.0) - 1.74).abs() < 0.03);
    }

    #[test]
    fn mlt_in_range_and_advances() {
        let a = magnetic_local_time_hours(51.5, -0.1, 6.0);
        let b = magnetic_local_time_hours(51.5, -0.1, 7.0);
        assert!((0.0..24.0).contains(&a));
        let d = (b - a).rem_euclid(24.0);
        // The Sun moves uniformly in geographic longitude, but geomagnetic
        // longitude of an equatorial point is not linear in it because the
        // dipole axis is tilted ~11 deg: dlon_m/dlon runs between cos(tilt)
        // and 1/cos(tilt), i.e. 0.98..1.02 h per hour, so exact 1.0 is wrong.
        assert!((d - 1.0).abs() < 0.03, "{d}");
    }
}
