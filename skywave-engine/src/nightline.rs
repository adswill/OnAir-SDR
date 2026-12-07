// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//! - `subsolar_point(t) -> LatLon`: the place where the Sun is overhead at time `t`.
//! - `terminator_polyline(t, points) -> Vec<LatLon>`: the day/night boundary, one point per
//!   longitude step, ordered west to east (-180 to 180).
//! - `is_day(pos, t) -> bool`: true when the Sun is above the horizon at `pos`.
//! - `night_fraction_of_grid(t, lat_steps, lon_steps) -> f64`: share of the globe in night,
//!   weighted by area (cell centres, weight = cos latitude).
//!
//! Built on `solar::declination_deg` and `solar::cos_zenith`, so it uses the same approximations.

use crate::geo::LatLon;
use crate::solar::{cos_zenith, declination_deg, SimTime};

/// Wrap a longitude into -180..180 (180 maps to -180).
fn wrap_lon(lon: f64) -> f64 {
    (lon + 180.0).rem_euclid(360.0) - 180.0
}

/// Point on Earth directly under the Sun.
pub fn subsolar_point(t: SimTime) -> LatLon {
    LatLon::new(
        declination_deg(t.day_of_year),
        wrap_lon(-15.0 * (t.utc_hours - 12.0)),
    )
}

/// Day/night boundary (zenith angle 90 degrees), one point per longitude step, west to east.
///
/// For each longitude, tan(lat) = -cos(H) / tan(dec). The atan2 form below uses a
/// non-negative denominator, so it stays well defined when the declination is near zero
/// (the latitude then tends to +/-90 instead of dividing by zero).
pub fn terminator_polyline(t: SimTime, points: usize) -> Vec<LatLon> {
    let dec = declination_deg(t.day_of_year).to_radians();
    let sin_dec = dec.sin();
    let cos_dec = dec.cos();
    let sign = if sin_dec < 0.0 { -1.0 } else { 1.0 };
    let denom = (points.max(2) - 1) as f64;
    (0..points)
        .map(|i| {
            let lon = -180.0 + 360.0 * i as f64 / denom;
            let h = (15.0 * (t.utc_hours - 12.0) + lon).to_radians();
            let y = -h.cos() * cos_dec * sign;
            let x = sin_dec.abs();
            LatLon::new(y.atan2(x).to_degrees(), lon)
        })
        .collect()
}

/// True when the Sun is above the horizon at `pos`.
pub fn is_day(pos: LatLon, t: SimTime) -> bool {
    cos_zenith(pos, t) > 0.0
}

/// Area-weighted fraction of a `lat_steps` x `lon_steps` grid of cell centres that is in night.
pub fn night_fraction_of_grid(t: SimTime, lat_steps: usize, lon_steps: usize) -> f64 {
    if lat_steps == 0 || lon_steps == 0 {
        return 0.0;
    }
    let mut night = 0.0;
    let mut total = 0.0;
    for i in 0..lat_steps {
        let lat = -90.0 + 180.0 * (i as f64 + 0.5) / lat_steps as f64;
        let w = lat.to_radians().cos();
        for j in 0..lon_steps {
            let lon = -180.0 + 360.0 * (j as f64 + 0.5) / lon_steps as f64;
            total += w;
            if !is_day(LatLon::new(lat, lon), t) {
                night += w;
            }
        }
    }
    night / total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn subsolar_longitude_follows_utc() {
        assert!(subsolar_point(SimTime::new(172, 12.0)).lon_deg.abs() < 1e-9);
        assert!((subsolar_point(SimTime::new(172, 0.0)).lon_deg.abs() - 180.0).abs() < 1e-9);
        assert!((subsolar_point(SimTime::new(172, 6.0)).lon_deg - 90.0).abs() < 1e-9);
    }

    #[test]
    fn subsolar_latitude_at_june_solstice() {
        let p = subsolar_point(SimTime::new(172, 12.0));
        assert!((p.lat_deg - 23.4).abs() < 0.1, "{}", p.lat_deg);
    }

    #[test]
    fn terminator_points_have_zenith_near_90() {
        for &(day, hr) in &[(172u32, 3.0), (355, 17.5), (80, 12.0)] {
            let t = SimTime::new(day, hr);
            let pts = terminator_polyline(t, 360);
            assert_eq!(pts.len(), 360);
            for w in pts.windows(2) {
                assert!(w[0].lon_deg <= w[1].lon_deg, "not west to east");
            }
            for p in &pts {
                let c = cos_zenith(*p, t);
                assert!(c.abs() < 0.02, "day {day} hr {hr}: {c} at {p:?}");
            }
        }
    }

    #[test]
    fn terminator_is_meridian_pair_at_equinox() {
        let t = SimTime::new(80, 12.0);
        let pts = terminator_polyline(t, 361); // 1 degree steps
        let closest_to_equator = |west: bool| {
            pts.iter()
                .filter(|p| if west { p.lon_deg < 0.0 } else { p.lon_deg > 0.0 })
                .min_by(|a, b| a.lat_deg.abs().partial_cmp(&b.lat_deg.abs()).unwrap())
                .unwrap()
                .lon_deg
        };
        let w = closest_to_equator(true);
        let e = closest_to_equator(false);
        assert!(((e - w).abs() - 180.0).abs() < 1.5, "{w} and {e}");
    }

    #[test]
    fn night_is_about_half_at_equinox() {
        let f = night_fraction_of_grid(SimTime::new(80, 12.0), 90, 180);
        assert!((0.45..0.55).contains(&f), "{f}");
    }

    #[test]
    fn is_day_agrees_with_subsolar_point() {
        let t = SimTime::new(172, 9.25);
        let s = subsolar_point(t);
        assert!(is_day(s, t));
        let anti = LatLon::new(-s.lat_deg, wrap_lon(s.lon_deg + 180.0));
        assert!(!is_day(anti, t));
    }
}
