// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Simulated clock and where the Sun is.

use crate::geo::LatLon;

/// Simulated moment: day of year (1..=365) and UTC hour (0..24).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimTime {
    pub day_of_year: u32,
    pub utc_hours: f64,
}

impl SimTime {
    pub fn new(day_of_year: u32, utc_hours: f64) -> SimTime {
        SimTime {
            day_of_year,
            utc_hours,
        }
    }

    /// From seconds since 1970-01-01 00:00 UTC.
    pub fn from_unix_secs(secs: f64) -> SimTime {
        let mut days = (secs / 86400.0).floor() as i64;
        let hours = (secs - (days as f64) * 86400.0) / 3600.0;
        let mut year = 1970;
        loop {
            let leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
            let len = if leap { 366 } else { 365 };
            if days >= len {
                days -= len;
                year += 1;
            } else {
                break;
            }
        }
        SimTime::new((days + 1).min(365) as u32, hours)
    }

    /// This time plus some seconds (the year wraps after day 365).
    pub fn advanced(self, secs: f64) -> SimTime {
        let total = self.utc_hours + secs / 3600.0;
        let days = (total / 24.0).floor();
        let hours = total - days * 24.0;
        let day = (self.day_of_year as i64 - 1 + days as i64).rem_euclid(365) + 1;
        SimTime::new(day as u32, hours)
    }
}

/// Sun declination in degrees (simple cosine approximation, good to about 1 degree).
pub fn declination_deg(day_of_year: u32) -> f64 {
    -23.44 * (std::f64::consts::TAU * (day_of_year as f64 + 10.0) / 365.0).cos()
}

/// Cosine of the solar zenith angle at a place. Positive = Sun above the horizon,
/// 1 = Sun overhead. (The equation of time, up to about 16 minutes, is ignored.)
pub fn cos_zenith(pos: LatLon, t: SimTime) -> f64 {
    let lat = pos.lat_deg.to_radians();
    let dec = declination_deg(t.day_of_year).to_radians();
    let hour_angle = (15.0 * (t.utc_hours - 12.0) + pos.lon_deg).to_radians();
    lat.sin() * dec.sin() + lat.cos() * dec.cos() * hour_angle.cos()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn declination_at_solstices_and_equinox() {
        // June solstice (day 172): about +23.44 degrees.
        assert!((declination_deg(172) - 23.44).abs() < 0.1);
        // December solstice (day 355): about -23.44 degrees.
        assert!((declination_deg(355) + 23.44).abs() < 0.1);
        // March equinox (day 80): near zero.
        assert!(declination_deg(80).abs() < 1.0);
    }

    #[test]
    fn sun_overhead_at_noon_on_equator_at_equinox() {
        let c = cos_zenith(LatLon::new(0.0, 0.0), SimTime::new(80, 12.0));
        assert!(c > 0.999, "{c}");
    }

    #[test]
    fn sun_below_horizon_at_midnight() {
        let c = cos_zenith(LatLon::new(0.0, 0.0), SimTime::new(80, 0.0));
        assert!(c < -0.9, "{c}");
    }

    #[test]
    fn longitude_shifts_local_noon() {
        // At lon 90E the Sun is overhead at 06:00 UTC.
        let c = cos_zenith(LatLon::new(0.0, 90.0), SimTime::new(80, 6.0));
        assert!(c > 0.999, "{c}");
    }

    #[test]
    fn unix_zero_is_1_jan() {
        let t = SimTime::from_unix_secs(0.0);
        assert_eq!(t.day_of_year, 1);
        assert!(t.utc_hours.abs() < 1e-9);
    }

    #[test]
    fn unix_time_maps_to_march_first() {
        // 1970-03-01 06:00 UTC = 59 days + 6 h; Jan 31 + Feb 28 = 59, so day 60.
        let t = SimTime::from_unix_secs(59.0 * 86400.0 + 6.0 * 3600.0);
        assert_eq!(t.day_of_year, 60);
        assert!((t.utc_hours - 6.0).abs() < 1e-9);
    }

    #[test]
    fn advancing_rolls_over_midnight_and_year() {
        let t = SimTime::new(10, 23.0).advanced(2.0 * 3600.0);
        assert_eq!(t.day_of_year, 11);
        assert!((t.utc_hours - 1.0).abs() < 1e-9);
        let y = SimTime::new(365, 23.5).advanced(3600.0);
        assert_eq!(y.day_of_year, 1);
        assert!((y.utc_hours - 0.5).abs() < 1e-9);
    }
}
