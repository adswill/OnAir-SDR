// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! What happens between a player's transmitter and a receive site: HF by the existing path
//! model; above 30 MHz line of sight, sporadic E and tropospheric scatter; the two satellites and the ground repeaters.

use std::sync::OnceLock;

use onair_skywave::antenna::Antenna;
use onair_skywave::fading::Profile;
use onair_skywave::geo::{great_circle_km, LatLon};
use onair_skywave::path_model::{compute, Endpoint, Env};
use onair_skywave::solar::SimTime;
use onair_skywave::space::satellite::{doppler_hz, look_angles, path_loss_db, Orbit};
use onair_skywave::spaceweather::SpaceWeather;
use onair_skywave::sporadic_e::{best_es_path, clouds_for};

use crate::repeaters::{self, Repeater};
use crate::sites::{Site, RX_HEIGHT_M};

pub const GEO_UP: (f64, f64) = (2_400.0e6, 2_400.5e6);
/// The wideband (television) window of the same satellite.
pub const GEO_TV_UP: (f64, f64) = (2_401.5e6, 2_409.5e6);
pub const GEO_SHIFT_HZ: f64 = 8_089.5e6;
pub const LEO_UP_HZ: f64 = 145.990e6;
pub const LEO_DOWN_HZ: f64 = 437.800e6;
/// Half width of the FM repeater's input.
const LEO_UP_HALF_HZ: f64 = 10.0e3;
const C_KM_S: f64 = 299_792.458;
/// Longitude of the geostationary relay, degrees east.
pub const GEO_LON: f64 = 25.9;
/// How far ahead the next pass is looked for, and in what steps, seconds.
const PASS_SEARCH_SECS: f64 = 48.0 * 3600.0;
const PASS_STEP_SECS: f64 = 15.0;

/// Elevation of the geostationary relay seen from `pos`, degrees; negative below the horizon.
pub fn geo_elevation_deg(pos: LatLon) -> f64 {
    let cos = pos.lat_deg.to_radians().cos() * (pos.lon_deg - GEO_LON).to_radians().cos();
    // Earth radius over the radius of the orbit.
    (cos - 6378.0 / 42_164.0).atan2((1.0 - cos * cos).max(0.0).sqrt()).to_degrees()
}

/// The time the low orbit is computed for. `SKYWAVE_LEO_OFFSET_SECS` moves it, for tests.
pub fn leo_time(unix: f64) -> f64 {
    static OFFSET: OnceLock<f64> = OnceLock::new();
    unix + *OFFSET.get_or_init(|| std::env::var("SKYWAVE_LEO_OFFSET_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0))
}

/// The next time (or the running one) that the low orbit is up for both ends: start and end.
pub fn leo_pass(a: LatLon, b: LatLon, unix: f64) -> Option<(f64, f64)> {
    let both = |t: f64| [a, b].iter().all(|p| look_angles(&LEO, leo_time(t), p.lat_deg, p.lon_deg).0 > 0.0);
    let steps = (PASS_SEARCH_SECS / PASS_STEP_SECS) as u32;
    let start = (0..steps).map(|i| unix + f64::from(i) * PASS_STEP_SECS).find(|&t| both(t))?;
    let end = (1..steps).map(|i| start + f64::from(i) * PASS_STEP_SECS).find(|&t| !both(t))?;
    Some((start, end))
}

/// The low-orbit FM repeater.
pub const LEO: Orbit = Orbit {
    name: "Skywave LEO FM",
    altitude_km: 650.0,
    inclination_deg: 65.0,
    raan_deg: 40.0,
    phase0_deg: 0.0,
    epoch_unix: 1_790_000_000.0,
    downlink_mhz: 437.8,
    eirp_w: 5.0,
};

/// Where and how a player transmits.
#[derive(Clone, Copy, Debug)]
pub struct Source {
    pub freq_hz: f64,
    pub power_w: f64,
    pub pos: LatLon,
    pub antenna: Antenna,
    pub height_m: f64,
}

/// What the receive site gets.
#[derive(Clone, Copy, Debug)]
pub struct Path {
    /// Frequency it is heard on (a satellite moves it).
    pub freq_hz: f64,
    pub rx_dbw: f64,
    pub delay_s: f64,
    pub shift_hz: f64,
    pub fading: Option<Profile>,
}

/// Largest bandwidth and power allowed at a frequency.
pub fn limits(freq_hz: f64) -> (f64, f64) {
    if freq_hz < 30e6 {
        (500e3, 1500.0)
    } else if freq_hz < 300e6 {
        (5e6, 1000.0)
    } else if freq_hz < 3e9 {
        (10e6, 500.0)
    } else {
        (10e6, 50.0)
    }
}

/// Whether a transmit frequency goes up to the geostationary satellite.
pub fn via_geo(freq_hz: f64) -> bool {
    [GEO_UP, GEO_TV_UP].iter().any(|w| freq_hz >= w.0 && freq_hz <= w.1)
}

/// Why a satellite input does not take a signal this wide.
pub fn uplink_refusal(freq_hz: f64, bandwidth_hz: f64) -> Option<&'static str> {
    if freq_hz >= GEO_UP.0 && freq_hz <= GEO_UP.1 && bandwidth_hz > 500e3 {
        Some("The narrowband satellite uplink takes at most 500 kHz.")
    } else if (freq_hz - LEO_UP_HZ).abs() <= LEO_UP_HALF_HZ && bandwidth_hz > 25e3 {
        Some("The low-orbit FM repeater takes at most 25 kHz.")
    } else {
        None
    }
}

/// Distance to the radio horizon between two antennas, km (4/3 earth).
pub fn horizon_km(h1_m: f64, h2_m: f64) -> f64 {
    4.12 * (h1_m.max(1.0).sqrt() + h2_m.max(1.0).sqrt())
}

fn dbw(power_w: f64, loss_db: f64) -> f64 {
    (10.0 * power_w.max(1e-3).log10() - loss_db).max(-300.0)
}

/// Level of a repeater's output at a place in its range, dBW.
pub fn repeater_dbw(r: &Repeater, pos: LatLon) -> f64 {
    dbw(repeaters::POWER_W, path_loss_db(great_circle_km(r.pos(), pos).max(0.1), r.downlink_hz / 1e6))
}

/// The usable path from `src` to `site`, or `None` when nothing arrives.
pub fn path(src: &Source, site: &Site, space: &SpaceWeather, unix: f64) -> Option<Path> {
    let rx_pos = LatLon::new(site.lat, site.lon);
    let km = great_circle_km(src.pos, rx_pos);
    let f_mhz = src.freq_hz / 1e6;
    if via_geo(src.freq_hz) {
        // Flat transponder: level follows the uplink power, a quarter second away.
        let seen = geo_elevation_deg(src.pos) > 0.0 && geo_elevation_deg(rx_pos) > 0.0;
        return seen.then(|| Path {
            freq_hz: src.freq_hz + GEO_SHIFT_HZ,
            rx_dbw: -130.0 + 10.0 * (src.power_w.max(1e-3) / 10.0).log10(),
            delay_s: 0.25,
            shift_hz: 0.0,
            fading: None,
        });
    }
    if (src.freq_hz - LEO_UP_HZ).abs() <= LEO_UP_HALF_HZ {
        let unix = leo_time(unix);
        let (up_el, _, up_km) = look_angles(&LEO, unix, src.pos.lat_deg, src.pos.lon_deg);
        let (el, _, down_km) = look_angles(&LEO, unix, site.lat, site.lon);
        if up_el <= 0.0 || el <= 0.0 {
            return None;
        }
        // FM repeater: its own power on the way down, if the uplink opens it.
        if dbw(src.power_w, path_loss_db(up_km, f_mhz)) < -160.0 {
            return None;
        }
        return Some(Path {
            freq_hz: LEO_DOWN_HZ + (src.freq_hz - LEO_UP_HZ),
            rx_dbw: dbw(LEO.eirp_w, path_loss_db(down_km, LEO.downlink_mhz)),
            delay_s: (up_km + down_km) / C_KM_S,
            shift_hz: doppler_hz(&LEO, unix, site.lat, site.lon),
            fading: None,
        });
    }
    if let Some(r) = repeaters::find(src.freq_hz, src.pos, rx_pos) {
        // FM repeater: its own power on the way out.
        return Some(Path {
            freq_hz: r.downlink_hz + (src.freq_hz - r.uplink_hz),
            rx_dbw: repeater_dbw(r, rx_pos),
            delay_s: (great_circle_km(src.pos, r.pos()) + great_circle_km(r.pos(), rx_pos)) / C_KM_S,
            shift_hz: 0.0,
            fading: None,
        });
    }
    let t = SimTime::from_unix_secs(unix);
    let delay_s = km / C_KM_S;
    if src.freq_hz < 30e6 {
        let tx = Endpoint { pos: src.pos, power_w: src.power_w, antenna: src.antenna, site: None };
        let rx = Endpoint { pos: rx_pos, power_w: 0.0, antenna: Antenna::default(), site: None };
        let env = Env { time: t, sfi: space.sfi, k_index: space.k_index, space: *space, seed: 1, unix_secs: unix };
        let out = compute(&tx, &rx, f_mhz, &env);
        if !out.usable {
            return None;
        }
        return Some(Path { freq_hz: src.freq_hz, rx_dbw: dbw(src.power_w, out.loss_db), delay_s, shift_hz: 0.0, fading: Some(out.fading) });
    }
    let free = path_loss_db(km.max(0.1), f_mhz);
    let horizon = horizon_km(src.height_m, RX_HEIGHT_M);
    let (mut loss, mut fading) = if km <= horizon {
        (free, Profile { doppler_spread_hz: 0.1, delay_ms: 0.001 })
    } else {
        // Over the horizon: diffraction and tropospheric scatter.
        (free + 20.0 + 0.15 * (km - horizon), Profile { doppler_spread_hz: 1.0, delay_ms: 0.005 })
    };
    let clouds = clouds_for(t.day_of_year, unix / 3600.0, 1);
    if let Some(es) = best_es_path(src.pos, rx_pos, &clouds) {
        let es_loss = free + 12.0;
        if f_mhz <= es.muf_mhz && es_loss < loss {
            loss = es_loss;
            fading = Profile { doppler_spread_hz: 2.0, delay_ms: 0.1 };
        }
    }
    (loss < 220.0).then(|| Path { freq_hz: src.freq_hz, rx_dbw: dbw(src.power_w, loss), delay_s, shift_hz: 0.0, fading: Some(fading) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sites::find;

    fn src(freq_hz: f64, lat: f64, lon: f64) -> Source {
        Source { freq_hz, power_w: 100.0, pos: LatLon::new(lat, lon), antenna: Antenna::default(), height_m: 10.0 }
    }

    #[test]
    fn uhf_is_line_of_sight_and_fades_out_far_away() {
        let (s, w, site) = (SpaceWeather::default(), 1_795_000_000.0, find("europe"));
        let near = path(&src(433.0e6, 52.3, 6.9), site, &s, w).unwrap();
        let far = path(&src(433.0e6, 56.0, 12.0), site, &s, w);
        assert!(far.is_none_or(|f| f.rx_dbw < near.rx_dbw - 50.0));
        assert!(horizon_km(10.0, 20.0) > 25.0 && horizon_km(10.0, 20.0) < 40.0);
    }

    #[test]
    fn geo_relay_moves_the_signal_inside_its_footprint_only() {
        let (s, w) = (SpaceWeather::default(), 1_795_000_000.0);
        let p = path(&src(2_400.25e6, 52.0, 5.0), find("africa"), &s, w).unwrap();
        assert_eq!(p.freq_hz, 10_489.75e6);
        assert!(path(&src(2_400.25e6, 52.0, 5.0), find("namerica"), &s, w).is_none());
        // Nor can a station that does not see the relay get up to it.
        assert!(path(&src(2_400.25e6, 40.0, -105.0), find("europe"), &s, w).is_none());
        let tv = path(&src(2_405.0e6, 52.0, 5.0), find("africa"), &s, w).unwrap();
        assert_eq!((tv.freq_hz, tv.delay_s), (10_494.5e6, 0.25));
        assert!(geo_elevation_deg(LatLon::new(0.0, GEO_LON)) > 89.0);
        assert!((geo_elevation_deg(LatLon::new(52.22, 6.89)) - 28.0).abs() < 3.0);
    }

    #[test]
    fn leo_repeats_only_during_a_pass() {
        let (s, site) = (SpaceWeather::default(), find("europe"));
        let times: Vec<f64> = (0..2880).map(|i| 1_795_000_000.0 + 60.0 * f64::from(i)).collect();
        let heard: Vec<Path> = times.iter().filter_map(|&t| path(&src(LEO_UP_HZ, site.lat, site.lon), site, &s, t)).collect();
        assert!(!heard.is_empty() && heard.len() < 600, "{}", heard.len());
        assert!((heard[0].freq_hz - LEO_DOWN_HZ).abs() < 1.0);
    }

    #[test]
    fn the_pass_is_up_for_both_ends() {
        let (s, site) = (SpaceWeather::default(), find("europe"));
        let here = LatLon::new(site.lat, site.lon);
        let (start, end) = leo_pass(here, here, 1_795_000_000.0).unwrap();
        assert!(end > start && end - start < 1200.0);
        assert!(path(&src(LEO_UP_HZ, site.lat, site.lon), site, &s, start).is_some());
        assert!(path(&src(LEO_UP_HZ, site.lat, site.lon), site, &s, end).is_none());
        // Antipodes never see it at once.
        assert!(leo_pass(here, LatLon::new(-site.lat, site.lon - 180.0), 1_795_000_000.0).is_none());
    }

    #[test]
    fn limits_follow_the_table() {
        assert_eq!(limits(7e6), (500e3, 1500.0));
        assert_eq!(limits(145e6), (5e6, 1000.0));
        assert_eq!(limits(433e6), (10e6, 500.0));
        assert_eq!(limits(10e9), (10e6, 50.0));
    }
}
