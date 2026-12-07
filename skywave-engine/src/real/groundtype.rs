// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Coarse world map of ground type for ground-wave and ground-reflection loss.
//!
//! This is a coarse approximation at about 500 km resolution: land is a union
//! of rough continent boxes minus a few rough sea exclusions, and the desert,
//! rainforest and wet-region classes are boxes too. Nothing here is a real
//! coastline or soil survey.
//!
//! - `ground_at(lat, lon) -> Ground`: class of the point (Sea, WetLand, Land, DryLand).
//! - `is_ice(lat, lon) -> bool`: land above 66 degrees and Greenland (ice is DryLand).
//! - `conductivity_s_per_m(g)` and `permittivity(g)`: taken from `Ground::constants`
//!   in `crate::groundwave`, so the two modules share one set of numbers.
//! - `description(g) -> &'static str`: short human-readable name.
//! - `path_mix(a, b, samples) -> [f64; 4]`: fraction of the great-circle path over
//!   Sea, WetLand, Land, DryLand (in that order). Points are (lat_deg, lon_deg).
//! - `dominant_ground(a, b) -> Ground`: class with the largest fraction on the path.

use crate::groundwave::Ground;

/// Box as (lat_min, lat_max, lon_min, lon_max), degrees, lon in -180..180.
type Bx = (f64, f64, f64, f64);

/// Rough continent and island boxes. A point is land if it lies in one of them
/// and not in `EXCLUDE`.
const LAND: &[Bx] = &[
    (15.0, 72.0, -170.0, -52.0),  // North America
    (66.0, 83.0, -120.0, -60.0),  // Arctic Canada
    (7.0, 18.0, -92.0, -77.0),    // Central America
    (-56.0, 12.0, -81.0, -34.0),  // South America
    (60.0, 83.0, -73.0, -22.0),   // Greenland
    (63.0, 66.0, -24.0, -13.0),   // Iceland
    (36.0, 71.0, -10.0, 40.0),    // Europe
    (-35.0, 37.0, -17.0, 51.0),   // Africa
    (12.0, 30.0, 34.0, 60.0),     // Arabia
    (35.0, 78.0, 26.0, 180.0),    // Northern Asia
    (5.0, 35.0, 67.0, 92.0),      // India
    (5.0, 28.0, 92.0, 108.0),     // Mainland South East Asia
    (-6.0, 6.0, 95.0, 106.0),     // Sumatra
    (-4.0, 7.0, 109.0, 119.0),    // Borneo
    (-10.0, 0.0, 131.0, 150.0),   // New Guinea
    (5.0, 19.0, 117.0, 126.0),    // Philippines
    (31.0, 45.0, 129.0, 146.0),   // Japan
    (-26.0, -12.0, 43.0, 50.0),   // Madagascar
    (-39.0, -11.0, 113.0, 153.0), // Australia
    (-47.0, -34.0, 166.0, 179.0), // New Zealand
    (-90.0, -66.0, -180.0, 180.0), // Antarctica (ice shelf and continent)
];

/// Sea areas inside the land boxes above (rough).
const EXCLUDE: &[Bx] = &[
    (18.0, 30.0, -97.0, -84.0),   // Gulf of Mexico
    (36.0, 45.0, -65.0, -50.0),   // Western North Atlantic east of the US and Canada coasts
    (51.0, 63.0, -95.0, -77.0),   // Hudson Bay
    (33.0, 36.0, 10.0, 30.0),     // Mediterranean (south part)
    (41.0, 46.0, 28.0, 41.0),     // Black Sea
    (37.0, 47.0, 47.0, 54.0),     // Caspian Sea
    (55.0, 60.0, 13.0, 28.0),     // Baltic Sea
    (14.0, 28.0, 35.0, 43.0),     // Red Sea
    (24.0, 30.0, 48.0, 57.0),     // Persian Gulf
    (10.0, 20.0, 86.0, 92.0),     // Bay of Bengal (east part)
];

/// Deserts: Sahara, Arabian, Gobi, Australian interior, Kalahari, Atacama, Sonoran.
const DESERT: &[Bx] = &[
    (15.0, 30.0, -15.0, 35.0),    // Sahara
    (15.0, 30.0, 35.0, 55.0),     // Arabian
    (38.0, 46.0, 90.0, 115.0),    // Gobi
    (-30.0, -20.0, 120.0, 140.0), // Australian interior
    (-28.0, -18.0, 18.0, 26.0),   // Kalahari
    (-30.0, -18.0, -71.0, -68.0), // Atacama
    (25.0, 33.0, -115.0, -108.0), // Sonoran
];

/// Wet ground: tropical rainforest belts and temperate wet regions.
const WET: &[Bx] = &[
    (-10.0, 5.0, -75.0, -50.0),   // Amazon
    (-5.0, 5.0, 10.0, 30.0),      // Congo
    (-6.0, 6.0, 95.0, 106.0),     // Sumatra
    (-4.0, 7.0, 109.0, 119.0),    // Borneo
    (-10.0, 0.0, 131.0, 150.0),   // New Guinea
    (47.0, 60.0, -5.0, 15.0),     // North-west Europe
    (35.0, 50.0, -90.0, -67.0),   // Eastern North America
];

/// Greenland, used for the ice test.
const GREENLAND: Bx = (60.0, 83.0, -73.0, -22.0);

fn in_box(lat: f64, lon: f64, b: Bx) -> bool {
    lat >= b.0 && lat <= b.1 && lon >= b.2 && lon <= b.3
}

fn norm_lon(lon: f64) -> f64 {
    (lon + 540.0).rem_euclid(360.0) - 180.0
}

fn is_land(lat: f64, lon: f64) -> bool {
    LAND.iter().any(|&b| in_box(lat, lon, b)) && !EXCLUDE.iter().any(|&b| in_box(lat, lon, b))
}

/// True for land ice: land poleward of 66 degrees, and Greenland.
pub fn is_ice(lat_deg: f64, lon_deg: f64) -> bool {
    let lon = norm_lon(lon_deg);
    is_land(lat_deg, lon) && (lat_deg.abs() > 66.0 || in_box(lat_deg, lon, GREENLAND))
}

/// Coarse ground class at a point (about 500 km resolution).
pub fn ground_at(lat_deg: f64, lon_deg: f64) -> Ground {
    let lon = norm_lon(lon_deg);
    if !is_land(lat_deg, lon) {
        return Ground::Sea;
    }
    if is_ice(lat_deg, lon) || DESERT.iter().any(|&b| in_box(lat_deg, lon, b)) {
        return Ground::DryLand;
    }
    if WET.iter().any(|&b| in_box(lat_deg, lon, b)) {
        return Ground::WetLand;
    }
    Ground::Land
}

/// Conductivity in S/m, the same value `Ground::constants` gives.
pub fn conductivity_s_per_m(g: Ground) -> f64 {
    g.constants().0
}

/// Relative permittivity, the same value `Ground::constants` gives.
pub fn permittivity(g: Ground) -> f64 {
    g.constants().1
}

/// Short human-readable name of the ground class.
pub fn description(g: Ground) -> &'static str {
    match g {
        Ground::Sea => "sea water (high conductivity)",
        Ground::WetLand => "wet ground (rainforest or temperate wet soil)",
        Ground::Land => "average land",
        Ground::DryLand => "dry ground, desert or ice",
    }
}

fn idx(g: Ground) -> usize {
    match g {
        Ground::Sea => 0,
        Ground::WetLand => 1,
        Ground::Land => 2,
        Ground::DryLand => 3,
    }
}

fn to_unit(p: (f64, f64)) -> [f64; 3] {
    let (la, lo) = (p.0.to_radians(), p.1.to_radians());
    [la.cos() * lo.cos(), la.cos() * lo.sin(), la.sin()]
}

/// Fraction of the great-circle path from `a` to `b` over Sea, WetLand, Land,
/// DryLand (in that order). Points are (lat_deg, lon_deg). `samples` points are
/// taken at the midpoints of equal steps along the path (at least 1). Fractions
/// sum to 1. For coincident or antipodal ends the path is taken to be the single
/// point `a`.
pub fn path_mix(a: (f64, f64), b: (f64, f64), samples: usize) -> [f64; 4] {
    let n = samples.max(1);
    let va = to_unit(a);
    let vb = to_unit(b);
    let dot = (va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2]).clamp(-1.0, 1.0);
    let omega = dot.acos();
    let sin_o = omega.sin();
    let mut counts = [0usize; 4];
    for i in 0..n {
        let t = (i as f64 + 0.5) / n as f64;
        let (lat, lon) = if sin_o.abs() < 1e-12 {
            a
        } else {
            let wa = ((1.0 - t) * omega).sin() / sin_o;
            let wb = (t * omega).sin() / sin_o;
            let x = wa * va[0] + wb * vb[0];
            let y = wa * va[1] + wb * vb[1];
            let z = wa * va[2] + wb * vb[2];
            (z.clamp(-1.0, 1.0).asin().to_degrees(), y.atan2(x).to_degrees())
        };
        counts[idx(ground_at(lat, lon))] += 1;
    }
    let mut out = [0.0; 4];
    for k in 0..4 {
        out[k] = counts[k] as f64 / n as f64;
    }
    out
}

const DOMINANT_SAMPLES: usize = 64;

/// Ground class covering the largest share of the path from `a` to `b`.
/// Ties go to the earlier class in the order Sea, WetLand, Land, DryLand.
pub fn dominant_ground(a: (f64, f64), b: (f64, f64)) -> Ground {
    let mix = path_mix(a, b, DOMINANT_SAMPLES);
    let mut best = 0;
    for k in 1..4 {
        if mix[k] > mix[best] {
            best = k;
        }
    }
    [Ground::Sea, Ground::WetLand, Ground::Land, Ground::DryLand][best]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mid_ocean_is_sea() {
        assert_eq!(ground_at(30.0, -40.0), Ground::Sea);
        assert_eq!(ground_at(0.0, -150.0), Ground::Sea);
    }

    #[test]
    fn sahara_is_dry() {
        assert_eq!(ground_at(23.0, 10.0), Ground::DryLand);
    }

    #[test]
    fn amazon_is_wet() {
        assert_eq!(ground_at(-3.0, -60.0), Ground::WetLand);
    }

    #[test]
    fn germany_is_wet_or_land() {
        let g = ground_at(51.0, 10.0);
        assert!(g == Ground::WetLand || g == Ground::Land);
    }

    #[test]
    fn antarctica_is_ice() {
        assert!(is_ice(-80.0, 0.0));
    }

    #[test]
    fn path_mix_sums_to_one() {
        let m = path_mix((51.0, 10.0), (-3.0, -60.0), 100);
        let sum: f64 = m.iter().sum();
        assert!((sum - 1.0).abs() < 1e-12);
    }

    #[test]
    fn north_atlantic_path_is_mostly_sea() {
        let m = path_mix((40.0, -45.0), (45.0, -15.0), 200);
        assert!(m[0] > 0.8, "sea fraction was {}", m[0]);
    }

    #[test]
    fn dominant_ground_over_sahara() {
        assert_eq!(dominant_ground((23.0, 0.0), (23.0, 20.0)), Ground::DryLand);
    }

    #[test]
    fn deterministic() {
        assert_eq!(ground_at(12.3, 45.6), ground_at(12.3, 45.6));
        assert_eq!(path_mix((1.0, 2.0), (30.0, 80.0), 50), path_mix((1.0, 2.0), (30.0, 80.0), 50));
    }
}
