// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Where lightning is, and how it raises the noise at a receiver.
//!
//! API SUMMARY
//! - `Centre { lat_deg, lon_deg, radius_km, strength }`: one thunderstorm region.
//! - `centres(day_of_year, utc_hours) -> Vec<Centre>`: the three global
//!   chimneys (Central America/N. South America, Central Africa, Maritime
//!   Continent) plus smaller regional storms. `strength` already includes the
//!   local-time-of-day activity (peak 16:00 local at the centre's longitude).
//! - `noise_excess_db(rx_lat, rx_lon, f_mhz, day_of_year, utc_hours) -> f64`:
//!   extra atmospheric noise in dB, 0..25.
//! - `local_storm_probability(rx_lat, day_of_year, local_hours) -> f64`:
//!   chance of nearby thunderstorm crackle, 0..1.
//! - `crackle_params(excess_db) -> (strength 0..1, bursts_per_sec)`: arguments
//!   for `atmos::Crackle::set_level`.

use crate::geo::{great_circle_km, LatLon};

/// One thunderstorm region.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Centre {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub radius_km: f64,
    /// Relative strength including the time-of-day activity (about 0..1).
    pub strength: f64,
}

/// Sun-following seasonal factor, -1 (southern summer) .. +1 (northern summer).
fn season(day_of_year: u32) -> f64 {
    (2.0 * std::f64::consts::PI * (day_of_year as f64 - 80.0) / 365.0).sin()
}

/// Wrap an hour difference into -12..12.
fn wrap_hours(h: f64) -> f64 {
    let mut x = h % 24.0;
    if x > 12.0 {
        x -= 24.0;
    } else if x < -12.0 {
        x += 24.0;
    }
    x
}

/// Local clock hour (0..24) at a longitude.
fn local_hour(utc_hours: f64, lon_deg: f64) -> f64 {
    (utc_hours + lon_deg / 15.0).rem_euclid(24.0)
}

/// Storm activity 0.15..1, peaking at 16:00 local.
fn activity(local_hours: f64) -> f64 {
    let d = wrap_hours(local_hours - 16.0);
    0.15 + 0.85 * (-0.5 * (d / 3.0).powi(2)).exp()
}

/// The active thunderstorm regions for a day and UTC time.
pub fn centres(day_of_year: u32, utc_hours: f64) -> Vec<Centre> {
    let s = season(day_of_year);
    let n = s.max(0.0); // northern summer weight
    // (lat at equinox, lon, radius, base strength, seasonal shift)
    let main: [(f64, f64, f64, f64, f64); 3] = [
        (2.0, 20.0, 1500.0, 1.0, 10.0),   // Central Africa
        (5.0, -65.0, 1500.0, 0.8, 10.0),  // Central America / N. South America
        (-2.0, 110.0, 1500.0, 0.9, 10.0), // Maritime Continent / SE Asia
    ];
    let mut v: Vec<Centre> = main
        .iter()
        .map(|&(lat, lon, r, str_, shift)| Centre {
            lat_deg: lat + shift * s,
            lon_deg: lon,
            radius_km: r,
            strength: str_ * activity(local_hour(utc_hours, lon)),
        })
        .collect();
    // Mediterranean, northern summer.
    v.push(Centre {
        lat_deg: 40.0,
        lon_deg: 15.0,
        radius_km: 1000.0,
        strength: 0.25 * n * activity(local_hour(utc_hours, 15.0)),
    });
    // US Midwest, May-August.
    let midwest = if (121..=243).contains(&day_of_year) { 0.3 } else { 0.0 };
    v.push(Centre {
        lat_deg: 38.0,
        lon_deg: -95.0,
        radius_km: 1000.0,
        strength: midwest * activity(local_hour(utc_hours, -95.0)),
    });
    v
}

/// Extra atmospheric noise (dB, 0..25) at a receiver from distant lightning.
pub fn noise_excess_db(
    rx_lat: f64,
    rx_lon: f64,
    f_mhz: f64,
    day_of_year: u32,
    utc_hours: f64,
) -> f64 {
    let rx = LatLon::new(rx_lat, rx_lon);
    let f = f_mhz.max(0.1);
    let fscale = (f / 3.5).powi(-2);
    let mut sum = 0.0;
    for c in centres(day_of_year, utc_hours) {
        let d = great_circle_km(rx, LatLon::new(c.lat_deg, c.lon_deg));
        sum += c.strength / (1.0 + (d / 2000.0).powi(2));
    }
    let lh = local_hour(utc_hours, rx_lon);
    let night = if !(6.0..18.0).contains(&lh) { 1.5 } else { 1.0 };
    let power = sum * fscale * night;
    let db = 10.0 * (1.0 + 30.0 * power).log10();
    if db.is_finite() {
        db.clamp(0.0, 25.0)
    } else {
        0.0
    }
}

/// Probability of a nearby thunderstorm (summer afternoons), 0..1.
pub fn local_storm_probability(rx_lat: f64, day_of_year: u32, local_hours: f64) -> f64 {
    let a = rx_lat.abs();
    let lat_factor = if a <= 40.0 {
        1.0
    } else {
        (1.0 - (a - 40.0) / 30.0).clamp(0.0, 1.0)
    };
    // Tropics are active all year; elsewhere only in the hemisphere's summer.
    let hemi = if rx_lat >= 0.0 { season(day_of_year) } else { -season(day_of_year) };
    let seasonal = if a < 15.0 {
        1.0
    } else {
        (0.1 + 0.9 * hemi).clamp(0.0, 1.0)
    };
    let d = wrap_hours(local_hours.rem_euclid(24.0) - 16.0);
    let afternoon = (-0.5 * (d / 2.5).powi(2)).exp();
    (0.02 + 0.5 * lat_factor * seasonal * afternoon).clamp(0.0, 1.0)
}

/// Map excess noise to `Crackle::set_level` arguments:
/// (strength 0..1, bursts per second).
pub fn crackle_params(excess_db: f64) -> (f64, f64) {
    let x = if excess_db.is_finite() { (excess_db / 25.0).clamp(0.0, 1.0) } else { 0.0 };
    (0.7 * x, 1.0 + 30.0 * x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn africa_strength(day: u32, utc: f64) -> f64 {
        centres(day, utc)[0].strength
    }

    #[test]
    fn africa_peaks_at_16_local() {
        let peak = africa_strength(100, 14.67);
        for h in [0.0, 4.0, 8.0, 20.0] {
            assert!(peak > africa_strength(100, h));
        }
        assert!(peak > 0.95);
    }

    #[test]
    fn excess_day_vs_night_near_africa() {
        let a = noise_excess_db(10.0, 20.0, 5.0, 100, 15.0);
        let b = noise_excess_db(10.0, 20.0, 5.0, 100, 3.0);
        assert!(a > b, "{a} {b}");
    }

    #[test]
    fn excess_falls_with_frequency() {
        let lo = noise_excess_db(10.0, 20.0, 3.5, 100, 15.0);
        let hi = noise_excess_db(10.0, 20.0, 14.0, 100, 15.0);
        assert!(lo > hi, "{lo} {hi}");
    }

    #[test]
    fn excess_falls_with_distance() {
        let near = noise_excess_db(5.0, 20.0, 3.5, 100, 15.0);
        let far = noise_excess_db(55.0, 20.0, 3.5, 100, 15.0);
        assert!(near > far, "{near} {far}");
    }

    #[test]
    fn seasonal_shift_sign() {
        let jun = centres(172, 12.0)[0].lat_deg;
        let dec = centres(355, 12.0)[0].lat_deg;
        assert!(jun > dec + 10.0);
    }

    #[test]
    fn outputs_in_range() {
        for day in [1u32, 100, 172, 300] {
            for h in 0..24 {
                for &f in &[1.8, 3.5, 7.0, 14.0, 28.0] {
                    for &(la, lo) in &[(0.0, 0.0), (52.0, 5.0), (-33.0, 151.0), (89.0, 179.0)] {
                        let e = noise_excess_db(la, lo, f, day, h as f64);
                        assert!(e.is_finite() && (0.0..=25.0).contains(&e));
                        let p = local_storm_probability(la, day, h as f64);
                        assert!(p.is_finite() && (0.0..=1.0).contains(&p));
                        let (s, b) = crackle_params(e);
                        assert!((0.0..=1.0).contains(&s) && b >= 0.0 && b.is_finite());
                    }
                }
            }
        }
    }

    #[test]
    fn local_storm_summer_afternoon() {
        let sum = local_storm_probability(45.0, 190, 16.0);
        let win = local_storm_probability(45.0, 10, 16.0);
        let night = local_storm_probability(45.0, 190, 3.0);
        assert!(sum > win && sum > night);
    }
}
