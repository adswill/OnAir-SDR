// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A compact, open approximation of F2 and E layer behaviour (the real
//! International Reference Ionosphere is far larger; this is clean-room, built
//! only from publicly described trends).
//!
//! - `fof2_mhz(lat, lon, day_of_year, utc_hours, sfi) -> f64`: F2 critical frequency.
//! - `foe_mhz(cos_zenith, sfi) -> f64`: E layer critical frequency.
//! - `hmf2_km(utc_hours, sfi, cos_zenith) -> f64`: F2 peak height, 250..350 km.
//! - `Layer { fof2, foe, hmf2 }` and `layers(lat, lon, doy, utc, sfi) -> Layer`.
//!
//! Modelled trends: solar-cycle scaling with SFI, a night floor of roughly 40%
//! of the daytime value, a small pre-sunrise minimum, equinox enhancement
//! (about +10%), the mid-latitude winter anomaly (noon foF2 higher in winter),
//! and the equatorial anomaly (crests near +-15 degrees; geographic latitude
//! stands in for magnetic latitude).

use crate::geo::LatLon;
use crate::solar::{cos_zenith, declination_deg, SimTime};

/// Critical frequencies and peak height at one place and time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    /// F2 layer critical frequency, MHz.
    pub fof2: f64,
    /// E layer critical frequency, MHz.
    pub foe: f64,
    /// F2 layer peak height, km.
    pub hmf2: f64,
}

fn gauss(x: f64, centre: f64, width: f64) -> f64 {
    let z = (x - centre) / width;
    (-z * z).exp()
}

/// 0 at night, 1 in full daylight, smooth in between (twilight).
fn day_weight(cos_chi: f64) -> f64 {
    let x = ((cos_chi + 0.05) / 0.35).clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// F2 critical frequency in MHz.
pub fn fof2_mhz(lat_deg: f64, lon_deg: f64, day_of_year: u32, utc_hours: f64, sfi: f64) -> f64 {
    let sfi = sfi.clamp(50.0, 300.0);
    let t = SimTime::new(day_of_year, utc_hours);
    let cos_chi = cos_zenith(LatLon::new(lat_deg, lon_deg), t);
    let w = day_weight(cos_chi);
    let decl = declination_deg(day_of_year);
    let abs_lat = lat_deg.abs();

    // Solar-cycle scaling: noon foF2 grows roughly linearly with SFI.
    let base = 2.6 + 0.055 * sfi;

    // Day/night: night floor about 42% of day, slight extra rise with Sun height.
    let diurnal = 0.42 + 0.58 * w * (0.88 + 0.12 * cos_chi.max(0.0));

    // Pre-sunrise minimum near 05 local time.
    let local = (utc_hours + lon_deg / 15.0).rem_euclid(24.0);
    let pre_dawn = 1.0 - 0.08 * gauss(local, 5.0, 1.3) * (1.0 - w);

    // Latitude: gentle decline toward the poles, equatorial anomaly crests near
    // +-15 degrees with a trough on the equator, stronger by day.
    let lat_decline = 1.0 - 0.35 * (abs_lat / 90.0).powi(2);
    let crest = gauss(abs_lat, 15.0, 9.0);
    let trough = gauss(lat_deg, 0.0, 4.0);
    let equatorial = 1.0 + (0.22 * crest - 0.06 * trough) * (0.3 + 0.7 * w);

    // Equinox enhancement (about +10% at the equinoxes).
    let equinox = 1.0 + 0.10 * (1.0 - (decl / 23.44).powi(2)).max(0.0);

    // Winter anomaly: mid-latitude daytime foF2 higher in winter.
    let winter = if lat_deg >= 0.0 { -decl } else { decl } / 23.44; // +1 in local winter
    let mid_lat = gauss(abs_lat, 45.0, 20.0);
    let anomaly = 1.0 + 0.08 * winter * mid_lat * (0.4 + 0.6 * w);

    (base * diurnal * pre_dawn * lat_decline * equatorial * equinox * anomaly).max(1.0)
}

/// Cosine of the zenith angle within which the E layer is in twilight.
const E_TWILIGHT: f64 = 0.2;

/// E layer critical frequency in MHz (classic form), floored at 0.4 MHz at night.
/// The classic fourth-root law rises infinitely fast at the horizon, so through
/// twilight the frequency moves evenly (in ratio) between the two.
pub fn foe_mhz(cos_zenith: f64, sfi: f64) -> f64 {
    if cos_zenith <= -E_TWILIGHT {
        return 0.4;
    }
    let sfi = sfi.clamp(50.0, 300.0);
    let day = |c: f64| (0.9 * ((180.0 + 1.44 * sfi) * c).powf(0.25)).max(0.4);
    if cos_zenith >= E_TWILIGHT {
        return day(cos_zenith);
    }
    let t = (cos_zenith + E_TWILIGHT) / (2.0 * E_TWILIGHT);
    0.4 * (day(E_TWILIGHT) / 0.4).powf(t)
}

/// F2 peak height in km, 250..350, higher at night.
pub fn hmf2_km(_utc_hours: f64, sfi: f64, cos_zenith: f64) -> f64 {
    let w = day_weight(cos_zenith);
    let sfi = sfi.clamp(50.0, 300.0);
    let h = 265.0 + 55.0 * (1.0 - w) + 0.1 * (sfi - 100.0);
    h.clamp(250.0, 350.0)
}

/// All layer parameters at a place and time.
pub fn layers(lat: f64, lon: f64, doy: u32, utc: f64, sfi: f64) -> Layer {
    let cz = cos_zenith(LatLon::new(lat, lon), SimTime::new(doy, utc));
    Layer {
        fof2: fof2_mhz(lat, lon, doy, utc, sfi),
        foe: foe_mhz(cz, sfi),
        hmf2: hmf2_km(utc, sfi, cz),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Longitude 0: local solar noon is 12 UTC, midnight is 0 UTC.

    #[test]
    fn noon_greater_than_night() {
        let noon = fof2_mhz(40.0, 0.0, 100, 12.0, 100.0);
        let night = fof2_mhz(40.0, 0.0, 100, 0.0, 100.0);
        assert!(noon > night);
        assert!(night >= 0.35 * noon);
    }

    #[test]
    fn high_sfi_greater_than_low() {
        let hi = fof2_mhz(30.0, 0.0, 100, 12.0, 200.0);
        let lo = fof2_mhz(30.0, 0.0, 100, 12.0, 70.0);
        assert!(hi > lo);
    }

    #[test]
    fn winter_anomaly_at_45n() {
        let winter = fof2_mhz(45.0, 0.0, 355, 12.0, 120.0);
        let summer = fof2_mhz(45.0, 0.0, 172, 12.0, 120.0);
        assert!(winter > summer);
    }

    #[test]
    fn equinox_beats_solstice_at_equator() {
        let eq = fof2_mhz(0.0, 0.0, 80, 12.0, 120.0);
        let sol = fof2_mhz(0.0, 0.0, 172, 12.0, 120.0);
        assert!(eq > sol);
    }

    #[test]
    fn foe_noon_reference() {
        let v = foe_mhz(1.0, 100.0);
        assert!((v - 3.82).abs() < 0.02, "{v}");
    }

    #[test]
    fn foe_night_floor() {
        assert!((foe_mhz(-0.5, 150.0) - 0.4).abs() < 1e-12);
        assert!(foe_mhz(0.001, 100.0) >= 0.4);
    }

    #[test]
    fn hmf2_night_higher_than_day() {
        assert!(hmf2_km(0.0, 100.0, -0.5) > hmf2_km(12.0, 100.0, 0.9));
    }

    #[test]
    fn all_outputs_finite_and_positive() {
        for lat in (-90..=90).step_by(15) {
            for lon in (-180..=180).step_by(60) {
                for doy in [1u32, 80, 172, 266, 355] {
                    for utc in [0.0, 5.0, 12.0, 18.5, 23.9] {
                        for sfi in [60.0, 100.0, 200.0, 250.0] {
                            let l = layers(lat as f64, lon as f64, doy, utc, sfi);
                            assert!(l.fof2.is_finite() && l.fof2 > 0.0);
                            assert!(l.foe.is_finite() && l.foe > 0.0);
                            assert!(l.hmf2.is_finite() && (250.0..=350.0).contains(&l.hmf2));
                        }
                    }
                }
            }
        }
    }
}
