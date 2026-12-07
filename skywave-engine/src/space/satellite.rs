// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Simplified low Earth orbit amateur satellites with a 10 m (29 MHz) style
//! downlink, so HF players can hear them. Circular Keplerian orbits, a
//! spherical Earth and uniform Earth rotation; no perturbations, no TLEs.
//!
//! - `Orbit`: name, altitude, inclination, RAAN, initial argument of latitude,
//!   epoch (Unix seconds), downlink frequency (MHz) and EIRP (W).
//! - `orbital_period_secs(alt_km)`: Kepler period of a circular orbit.
//! - `position(&Orbit, unix)`: `(lat deg, lon deg, alt km)` subsatellite point.
//! - `look_angles(&Orbit, unix, lat, lon)`: `(elevation deg, azimuth deg, range km)`.
//! - `doppler_hz(&Orbit, unix, lat, lon)`: Doppler shift of the downlink in Hz
//!   (positive while approaching).
//! - `path_loss_db(range_km, f_mhz)`: free-space path loss in dB.
//! - `next_pass(&Orbit, from_unix, lat, lon, min_el_deg)`:
//!   `Option<(aos, max-elevation time, los)>` in Unix seconds, searched in 10 s
//!   steps over up to 2 days.
//! - `default_satellites()`: three invented satellites (SKYSAT-1..3).
//!
//! Simplification: Earth-fixed longitude is measured so that the inertial and
//! Earth-fixed frames coincide at `epoch_unix`.

/// Earth gravitational parameter, km^3/s^2.
const MU_KM3_S2: f64 = 398_600.4418;
/// Earth equatorial radius, km.
const EARTH_RADIUS_KM: f64 = 6378.137;
/// Earth rotation rate, rad/s.
const EARTH_ROT_RAD_S: f64 = 7.292_115_9e-5;
/// Speed of light, km/s.
const C_KM_S: f64 = 299_792.458;

/// A circular low Earth orbit with a downlink transmitter.
#[derive(Debug, Clone, PartialEq)]
pub struct Orbit {
    pub name: &'static str,
    pub altitude_km: f64,
    pub inclination_deg: f64,
    pub raan_deg: f64,
    /// Argument of latitude at `epoch_unix`, degrees.
    pub phase0_deg: f64,
    pub epoch_unix: f64,
    pub downlink_mhz: f64,
    pub eirp_w: f64,
}

/// Orbital period of a circular orbit at the given altitude, seconds.
pub fn orbital_period_secs(alt_km: f64) -> f64 {
    let a = EARTH_RADIUS_KM + alt_km;
    2.0 * std::f64::consts::PI * (a * a * a / MU_KM3_S2).sqrt()
}

/// Satellite position in the Earth-fixed frame, km.
fn sat_ecef(o: &Orbit, unix: f64) -> [f64; 3] {
    let a = EARTH_RADIUS_KM + o.altitude_km;
    let dt = unix - o.epoch_unix;
    let n = (MU_KM3_S2 / (a * a * a)).sqrt();
    let u = o.phase0_deg.to_radians() + n * dt;
    let inc = o.inclination_deg.to_radians();
    let raan = o.raan_deg.to_radians();
    let (su, cu) = u.sin_cos();
    let (si, ci) = inc.sin_cos();
    let (sr, cr) = raan.sin_cos();
    // Inertial coordinates.
    let x = a * (cr * cu - sr * su * ci);
    let y = a * (sr * cu + cr * su * ci);
    let z = a * su * si;
    // Rotate into the Earth-fixed frame.
    let theta = EARTH_ROT_RAD_S * dt;
    let (st, ct) = theta.sin_cos();
    [ct * x + st * y, -st * x + ct * y, z]
}

fn wrap_lon_deg(mut lon: f64) -> f64 {
    lon %= 360.0;
    if lon >= 180.0 {
        lon -= 360.0;
    } else if lon < -180.0 {
        lon += 360.0;
    }
    lon
}

/// Subsatellite point: (latitude deg, longitude deg, altitude km).
pub fn position(o: &Orbit, unix: f64) -> (f64, f64, f64) {
    let p = sat_ecef(o, unix);
    let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
    let lat = (p[2] / r).asin().to_degrees();
    let lon = wrap_lon_deg(p[1].atan2(p[0]).to_degrees());
    (lat, lon, o.altitude_km)
}

fn station_ecef(lat: f64, lon: f64) -> [f64; 3] {
    let (sla, cla) = lat.to_radians().sin_cos();
    let (slo, clo) = lon.to_radians().sin_cos();
    [
        EARTH_RADIUS_KM * cla * clo,
        EARTH_RADIUS_KM * cla * slo,
        EARTH_RADIUS_KM * sla,
    ]
}

/// Elevation (deg), azimuth (deg, from north, clockwise) and range (km) of
/// the satellite as seen from a station at `lat`, `lon` (degrees).
pub fn look_angles(o: &Orbit, unix: f64, lat: f64, lon: f64) -> (f64, f64, f64) {
    let s = sat_ecef(o, unix);
    let g = station_ecef(lat, lon);
    let d = [s[0] - g[0], s[1] - g[1], s[2] - g[2]];
    let range = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();

    let (sla, cla) = lat.to_radians().sin_cos();
    let (slo, clo) = lon.to_radians().sin_cos();
    let up = [cla * clo, cla * slo, sla];
    let east = [-slo, clo, 0.0];
    let north = [-sla * clo, -sla * slo, cla];
    let dot = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

    let sin_el = (dot(&d, &up) / range).clamp(-1.0, 1.0);
    let el = sin_el.asin().to_degrees();
    let mut az = dot(&d, &east).atan2(dot(&d, &north)).to_degrees();
    if az < 0.0 {
        az += 360.0;
    }
    (el, az, range)
}

/// Doppler shift of the downlink in Hz (positive while approaching).
pub fn doppler_hz(o: &Orbit, unix: f64, lat: f64, lon: f64) -> f64 {
    let r1 = look_angles(o, unix - 0.5, lat, lon).2;
    let r2 = look_angles(o, unix + 0.5, lat, lon).2;
    let range_rate = r2 - r1; // km over 1 s = km/s
    -(o.downlink_mhz * 1.0e6) * range_rate / C_KM_S
}

/// Free-space path loss in dB.
pub fn path_loss_db(range_km: f64, f_mhz: f64) -> f64 {
    32.45 + 20.0 * range_km.log10() + 20.0 * f_mhz.log10()
}

/// Next pass above `min_el_deg`: (AOS, max-elevation time, LOS) in Unix
/// seconds. Searches in 10 s steps over up to 2 days.
pub fn next_pass(
    o: &Orbit,
    from_unix: f64,
    lat: f64,
    lon: f64,
    min_el_deg: f64,
) -> Option<(f64, f64, f64)> {
    const STEP: f64 = 10.0;
    const WINDOW: f64 = 2.0 * 86_400.0;
    let steps = (WINDOW / STEP) as usize;

    let mut aos: Option<f64> = None;
    let mut max_el = f64::NEG_INFINITY;
    let mut max_t = from_unix;
    let mut last_t = from_unix;

    for i in 0..=steps {
        let t = from_unix + i as f64 * STEP;
        let el = look_angles(o, t, lat, lon).0;
        match aos {
            None => {
                if el >= min_el_deg {
                    aos = Some(t);
                    max_el = el;
                    max_t = t;
                }
            }
            Some(start) => {
                if el >= min_el_deg {
                    if el > max_el {
                        max_el = el;
                        max_t = t;
                    }
                } else {
                    return Some((start, max_t, t));
                }
            }
        }
        last_t = t;
    }
    aos.map(|start| (start, max_t, last_t))
}

/// Three invented satellites with 10 m downlinks.
pub fn default_satellites() -> Vec<Orbit> {
    let epoch = 1_767_225_600.0; // 2026-01-01T00:00:00Z
    vec![
        Orbit {
            name: "SKYSAT-1",
            altitude_km: 600.0,
            inclination_deg: 98.0,
            raan_deg: 40.0,
            phase0_deg: 0.0,
            epoch_unix: epoch,
            downlink_mhz: 29.45,
            eirp_w: 2.0,
        },
        Orbit {
            name: "SKYSAT-2",
            altitude_km: 800.0,
            inclination_deg: 64.5,
            raan_deg: 150.0,
            phase0_deg: 90.0,
            epoch_unix: epoch,
            downlink_mhz: 29.5,
            eirp_w: 2.0,
        },
        Orbit {
            name: "SKYSAT-3",
            altitude_km: 1400.0,
            inclination_deg: 0.0,
            raan_deg: 0.0,
            phase0_deg: 200.0,
            epoch_unix: epoch,
            downlink_mhz: 29.4,
            eirp_w: 2.0,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn polar() -> Orbit {
        default_satellites().remove(0)
    }

    fn mid() -> Orbit {
        default_satellites().remove(1)
    }

    fn equatorial() -> Orbit {
        default_satellites().remove(2)
    }

    #[test]
    fn period_at_400_km() {
        let p = orbital_period_secs(400.0);
        assert!((5550.0..5560.0).contains(&p), "period {p}");
    }

    #[test]
    fn altitude_is_constant() {
        let o = polar();
        for i in 0..200 {
            let t = o.epoch_unix + i as f64 * 37.0;
            let (_, _, alt) = position(&o, t);
            assert!((alt - o.altitude_km).abs() < 1e-9);
            let p = sat_ecef(&o, t);
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((r - EARTH_RADIUS_KM - o.altitude_km).abs() < 1e-6);
        }
    }

    #[test]
    fn equatorial_stays_at_latitude_zero() {
        let o = equatorial();
        for i in 0..200 {
            let (lat, _, _) = position(&o, o.epoch_unix + i as f64 * 61.0);
            assert!(lat.abs() < 1e-9, "lat {lat}");
        }
    }

    #[test]
    fn inclined_orbit_reaches_extreme_latitude() {
        let o = polar();
        let period = orbital_period_secs(o.altitude_km);
        let mut max_lat = f64::NEG_INFINITY;
        let mut t = o.epoch_unix;
        while t < o.epoch_unix + period {
            max_lat = max_lat.max(position(&o, t).0);
            t += 5.0;
        }
        assert!((max_lat - 82.0).abs() < 0.2, "max lat {max_lat}");
    }

    #[test]
    fn ground_track_drifts_west_per_orbit() {
        for o in default_satellites() {
            let period = orbital_period_secs(o.altitude_km);
            let (_, lon0, _) = position(&o, o.epoch_unix);
            let (_, lon1, _) = position(&o, o.epoch_unix + period);
            let diff = wrap_lon_deg(lon1 - lon0);
            let expected = -period * 360.0 / 86_164.0;
            assert!((diff - expected).abs() < 0.05, "{}: {diff} vs {expected}", o.name);
        }
    }

    #[test]
    fn overhead_is_ninety_degrees() {
        let o = mid();
        let t = o.epoch_unix + 1234.0;
        let (lat, lon, alt) = position(&o, t);
        let (el, _az, range) = look_angles(&o, t, lat, lon);
        assert!(el > 89.99, "el {el}");
        assert!((range - alt).abs() < 1e-6, "range {range}");
    }

    #[test]
    fn doppler_sign_through_a_pass() {
        let o = polar();
        let (lat, lon) = (45.0, 10.0);
        let (aos, tca, los) = next_pass(&o, o.epoch_unix, lat, lon, 0.0).expect("pass");
        let approach = doppler_hz(&o, aos + 30.0, lat, lon);
        let recede = doppler_hz(&o, los - 30.0, lat, lon);
        let closest = doppler_hz(&o, tca, lat, lon);
        assert!(approach > 0.0, "approach {approach}");
        assert!(recede < 0.0, "recede {recede}");
        assert!(closest.abs() < 150.0, "closest {closest}");
        assert!(closest.abs() < approach.abs());
    }

    #[test]
    fn next_pass_found_for_polar_satellite() {
        let o = polar();
        let (aos, tmax, los) =
            next_pass(&o, o.epoch_unix, 45.0, 10.0, 5.0).expect("pass within 2 days");
        assert!(aos >= o.epoch_unix);
        assert!(aos <= o.epoch_unix + 2.0 * 86_400.0);
        assert!(los > aos);
        assert!(tmax >= aos && tmax <= los);
        let el_max = look_angles(&o, tmax, 45.0, 10.0).0;
        assert!(el_max >= 5.0);
    }

    #[test]
    fn pass_at_800_km_is_shorter_than_20_minutes() {
        let o = mid();
        let mut from = o.epoch_unix;
        for _ in 0..5 {
            if let Some((aos, _tmax, los)) = next_pass(&o, from, 50.0, 8.0, 0.0) {
                assert!(los > aos);
                assert!(los - aos < 1200.0, "duration {}", los - aos);
                from = los + 60.0;
            } else {
                break;
            }
        }
    }

    #[test]
    fn free_space_path_loss() {
        let l = path_loss_db(1000.0, 100.0);
        assert!((l - 132.45).abs() < 1e-9, "loss {l}");
        let l2 = path_loss_db(2000.0, 100.0);
        assert!((l2 - l - 20.0 * 2f64.log10()).abs() < 1e-9);
    }
}
