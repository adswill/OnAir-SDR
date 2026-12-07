// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//! The operator's own site: terrain horizon plus local clutter.
//! - `Site { pos, ground_elev_m, antenna_height_m, clutter, horizon_deg: [f32; 36] }`, one horizon value per 10 degrees of azimuth.
//! - `Clutter { OpenField, Suburban, Urban, Forest, Mountain, Coastal }`.
//! - `build(pos, antenna_height_m, clutter) -> Site` fills the horizon from the terrain model (30 km search).
//! - `horizon_at(site, az_deg)` interpolates the horizon linearly, wrapping at 360.
//! - `takeoff_loss_db(site, az_deg, takeoff_deg)` terrain obstruction plus clutter blocking.
//! - `clutter_noise_boost_db(clutter)` man-made noise offset relative to the residential figure of ITU-R P.372.
//! - `best_azimuth_for(site, takeoff_deg)` azimuth with the least loss.
//! - `describe(site)` plain-words summary; `clutter_from_name(name)` parses a clutter name.

use crate::geo::LatLon;
use crate::real::terrain;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Clutter {
    OpenField,
    Suburban,
    Urban,
    Forest,
    Mountain,
    Coastal,
}

#[derive(Clone, Debug)]
pub struct Site {
    pub pos: LatLon,
    pub ground_elev_m: f64,
    pub antenna_height_m: f64,
    pub clutter: Clutter,
    /// Horizon elevation angle in degrees, every 10 degrees of azimuth starting at north.
    pub horizon_deg: [f32; 36],
}

/// Build a site, sampling the terrain horizon (out to 30 km) in 36 directions.
pub fn build(pos: LatLon, antenna_height_m: f64, clutter: Clutter) -> Site {
    let mut horizon_deg = [0.0f32; 36];
    for (i, h) in horizon_deg.iter_mut().enumerate() {
        *h = terrain::horizon_elevation_deg(pos, i as f64 * 10.0, 30.0, antenna_height_m) as f32;
    }
    Site {
        pos,
        ground_elev_m: terrain::elevation_m(pos.lat_deg, pos.lon_deg),
        antenna_height_m,
        clutter,
        horizon_deg,
    }
}

/// Horizon elevation in degrees toward an azimuth, interpolated linearly and wrapping at 360.
pub fn horizon_at(site: &Site, az_deg: f64) -> f64 {
    let az = az_deg.rem_euclid(360.0);
    let pos = az / 10.0;
    let i = (pos.floor() as usize).min(35);
    let frac = pos - i as f64;
    let a = site.horizon_deg[i] as f64;
    let b = site.horizon_deg[(i + 1) % 36] as f64;
    a + (b - a) * frac
}

/// Extra blocking from clutter near the antenna, in dB.
fn clutter_loss_db(c: Clutter, takeoff_deg: f64) -> f64 {
    let t = takeoff_deg.max(0.0);
    match c {
        Clutter::Urban if t < 10.0 => 3.0 * (10.0 - t) / 10.0,
        Clutter::Forest if t < 15.0 => 1.0 + 3.0 * (15.0 - t) / 15.0,
        _ => 0.0,
    }
}

/// Loss in dB for a signal arriving from an azimuth at a takeoff angle: terrain horizon plus clutter.
/// Mountain sites add nothing beyond the terrain term.
pub fn takeoff_loss_db(site: &Site, az_deg: f64, takeoff_deg: f64) -> f64 {
    terrain::obstruction_loss_db(horizon_at(site, az_deg), takeoff_deg)
        + clutter_loss_db(site.clutter, takeoff_deg)
}

/// Man-made noise offset in dB relative to the residential figure of ITU-R P.372
/// (so Suburban +3 and Urban +8 sit above the quiet open-field baseline of 0 used here; Mountain is slightly quieter).
pub fn clutter_noise_boost_db(c: Clutter) -> f64 {
    match c {
        Clutter::OpenField => 0.0,
        Clutter::Suburban => 3.0,
        Clutter::Urban => 8.0,
        Clutter::Forest => 0.0,
        Clutter::Mountain => -1.0,
        Clutter::Coastal => 0.0,
    }
}

/// Azimuth (multiple of 10 degrees) with the least loss at the given takeoff angle.
pub fn best_azimuth_for(site: &Site, takeoff_deg: f64) -> f64 {
    let mut best_az = 0.0;
    let mut best_loss = f64::INFINITY;
    for i in 0..36 {
        let az = i as f64 * 10.0;
        let loss = takeoff_loss_db(site, az, takeoff_deg);
        if loss < best_loss {
            best_loss = loss;
            best_az = az;
        }
    }
    best_az
}

/// Lower-case clutter word.
pub fn clutter_name(c: Clutter) -> &'static str {
    match c {
        Clutter::OpenField => "open field",
        Clutter::Suburban => "suburban",
        Clutter::Urban => "urban",
        Clutter::Forest => "forest",
        Clutter::Mountain => "mountain",
        Clutter::Coastal => "coastal",
    }
}

/// Parse a clutter name, ignoring case, spaces, dashes and underscores.
pub fn clutter_from_name(name: &str) -> Option<Clutter> {
    let key: String = name
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect();
    match key.as_str() {
        "openfield" | "open" | "field" => Some(Clutter::OpenField),
        "suburban" | "suburbs" => Some(Clutter::Suburban),
        "urban" | "city" => Some(Clutter::Urban),
        "forest" | "woods" => Some(Clutter::Forest),
        "mountain" | "mountains" => Some(Clutter::Mountain),
        "coastal" | "coast" => Some(Clutter::Coastal),
        _ => None,
    }
}

fn compass(az_deg: f64) -> &'static str {
    const NAMES: [&str; 8] = [
        "north", "northeast", "east", "southeast", "south", "southwest", "west", "northwest",
    ];
    let idx = ((az_deg.rem_euclid(360.0) + 22.5) / 45.0).floor() as usize % 8;
    NAMES[idx]
}

/// Plain-words description, e.g. "Mountain site (1200 m), open to the west, blocked by 6 degrees to the north".
pub fn describe(site: &Site) -> String {
    let mut lo = 0;
    let mut hi = 0;
    for i in 1..36 {
        if site.horizon_deg[i] < site.horizon_deg[lo] {
            lo = i;
        }
        if site.horizon_deg[i] > site.horizon_deg[hi] {
            hi = i;
        }
    }
    let mut name = clutter_name(site.clutter).to_string();
    if let Some(first) = name.get_mut(0..1) {
        first.make_ascii_uppercase();
    }
    let lead = if site.ground_elev_m > 500.0 {
        format!("{} hilltop site ({:.0} m)", name, site.ground_elev_m)
    } else {
        format!("{} site", name)
    };
    let max_h = site.horizon_deg[hi] as f64;
    if max_h < 1.0 {
        format!("{}, open in every direction", lead)
    } else {
        format!(
            "{}, open to the {}, blocked by {:.0} degrees to the {}",
            lead,
            compass(lo as f64 * 10.0),
            max_h,
            compass(hi as f64 * 10.0)
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(clutter: Clutter, h: f32) -> Site {
        Site {
            pos: LatLon::new(50.0, 10.0),
            ground_elev_m: 100.0,
            antenna_height_m: 10.0,
            clutter,
            horizon_deg: [h; 36],
        }
    }

    fn ramp() -> Site {
        let mut s = flat(Clutter::OpenField, 0.0);
        for i in 0..36 {
            s.horizon_deg[i] = i as f32 * 0.25;
        }
        s
    }

    #[test]
    fn horizon_array_length() {
        let s = build(LatLon::new(48.0, 11.0), 10.0, Clutter::Suburban);
        assert_eq!(s.horizon_deg.len(), 36);
    }

    #[test]
    fn interpolation_continuous_and_wraps() {
        let s = ramp();
        assert!((horizon_at(&s, 0.0) - 0.0).abs() < 1e-9);
        assert!((horizon_at(&s, 15.0) - 0.375).abs() < 1e-9);
        // Wrap: 355 lies between index 35 (8.75) and index 0 (0.0).
        let a = horizon_at(&s, 355.0);
        assert!((a - 4.375).abs() < 1e-9);
        let b = horizon_at(&s, 5.0);
        assert!((b - 0.125).abs() < 1e-9);
        // No jump across 360.
        let before = horizon_at(&s, 359.999);
        let after = horizon_at(&s, 360.0);
        assert!((before - after).abs() < 0.01);
        assert!((horizon_at(&s, -5.0) - horizon_at(&s, 355.0)).abs() < 1e-9);
    }

    #[test]
    fn clutter_boost_ordering() {
        assert!(clutter_noise_boost_db(Clutter::Urban) > clutter_noise_boost_db(Clutter::Suburban));
        assert!(clutter_noise_boost_db(Clutter::Suburban) > clutter_noise_boost_db(Clutter::OpenField));
        assert!(clutter_noise_boost_db(Clutter::OpenField) > clutter_noise_boost_db(Clutter::Mountain));
        assert_eq!(clutter_noise_boost_db(Clutter::Forest), 0.0);
        assert_eq!(clutter_noise_boost_db(Clutter::Coastal), 0.0);
    }

    #[test]
    fn open_field_no_loss_at_15_when_horizon_below() {
        let s = flat(Clutter::OpenField, 2.0);
        assert!(takeoff_loss_db(&s, 123.0, 15.0).abs() < 1e-9);
    }

    #[test]
    fn loss_increases_as_takeoff_decreases() {
        let s = flat(Clutter::Urban, 0.0);
        let mut prev = takeoff_loss_db(&s, 90.0, 20.0);
        for t in [12.0, 8.0, 5.0, 2.0, 0.0] {
            let l = takeoff_loss_db(&s, 90.0, t);
            // Urban clutter only blocks below 10 deg take-off, so at 12 deg
            // (flat horizon) the loss is still exactly zero: non-decreasing
            // there, strictly increasing once inside the clutter onset.
            if t >= 10.0 {
                assert!(l >= prev, "loss {} at {} below {}", l, t, prev);
            } else {
                assert!(l > prev, "loss {} at {} not above {}", l, t, prev);
            }
            prev = l;
        }
        // takeoff_loss_db is terrain plus clutter. Even on a flat (0 deg)
        // horizon a ray at 0 deg take-off has zero clearance, so the terrain
        // knife-edge term contributes obstruction_loss_db(0, 0) (~5.2 dB);
        // the Urban clutter term itself is capped at 3 dB.
        let terrain_at_zero = terrain::obstruction_loss_db(0.0, 0.0);
        assert!(prev <= terrain_at_zero + 3.0 + 1e-9);
        let f = flat(Clutter::Forest, 0.0);
        assert!(takeoff_loss_db(&f, 0.0, 14.0) >= 1.0);
        assert!(takeoff_loss_db(&f, 0.0, 0.0) <= terrain_at_zero + 4.0 + 1e-9);
        assert!(takeoff_loss_db(&f, 0.0, 3.0) > takeoff_loss_db(&f, 0.0, 10.0));
    }

    #[test]
    fn best_azimuth_has_minimum_loss() {
        let mut s = flat(Clutter::Suburban, 8.0);
        s.horizon_deg[27] = 0.0;
        let takeoff = 5.0;
        let best = best_azimuth_for(&s, takeoff);
        let min = (0..36)
            .map(|i| takeoff_loss_db(&s, i as f64 * 10.0, takeoff))
            .fold(f64::INFINITY, f64::min);
        assert!((takeoff_loss_db(&s, best, takeoff) - min).abs() < 1e-12);
    }

    #[test]
    fn describe_contains_clutter_word() {
        for c in [
            Clutter::OpenField,
            Clutter::Suburban,
            Clutter::Urban,
            Clutter::Forest,
            Clutter::Mountain,
            Clutter::Coastal,
        ] {
            let mut s = flat(c, 0.0);
            s.horizon_deg[0] = 6.0;
            let d = describe(&s).to_lowercase();
            assert!(d.contains(clutter_name(c)), "{}", d);
        }
        let mut s = flat(Clutter::Forest, 0.0);
        s.horizon_deg[0] = 6.0;
        assert!(describe(&s).contains("north"));
    }

    #[test]
    fn clutter_name_round_trip() {
        for c in [
            Clutter::OpenField,
            Clutter::Suburban,
            Clutter::Urban,
            Clutter::Forest,
            Clutter::Mountain,
            Clutter::Coastal,
        ] {
            assert_eq!(clutter_from_name(clutter_name(c)), Some(c));
        }
        assert_eq!(clutter_from_name("Open_Field"), Some(Clutter::OpenField));
        assert_eq!(clutter_from_name("swamp"), None);
    }
}
