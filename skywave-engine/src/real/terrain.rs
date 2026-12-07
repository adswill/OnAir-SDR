// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Coarse terrain model: ground elevation, take-off horizon and obstruction loss.
//!
//! API SUMMARY
//! - `elevation_m(lat_deg, lon_deg) -> f64` metres above sea level on land
//!   (at least 1 m), a negative depth proxy (about -3500 m) over the ocean.
//! - `is_land(lat_deg, lon_deg) -> bool` coarse land mask from about 28 rough
//!   continent and island polygons (resolution about 300 km).
//! - `profile(a, b, n) -> Vec<(km_along, elevation_m)>` `n` evenly spaced
//!   samples along the great circle from `a` to `b`, both ends included.
//! - `horizon_elevation_deg(pos, az_deg, max_km, antenna_height_m) -> f64`
//!   elevation angle of the terrain horizon seen from an antenna, using a
//!   4/3 effective Earth radius. Negative when the horizon is below level.
//! - `takeoff_blocked(pos, az_deg, takeoff_deg, antenna_height_m) -> bool`
//!   true when the take-off angle is below the terrain horizon.
//! - `obstruction_loss_db(horizon_deg, takeoff_deg) -> f64` 0 to 20 dB.
//! - `ground_level_class(elev_m) -> &'static str` a short label.
//!
//! IMPORTANT: this is an APPROXIMATION, not survey data. We cannot ship a
//! global elevation dataset, so the heights are built from (1) a table of
//! about 65 major mountain systems and plateaus, each a ridge axis with a
//! cosine cross-section (public geography, rounded to the degree), (2) a
//! coarse land mask of rough continent outlines, and (3) deterministic
//! fractal hills (three octaves of value noise, up to 250 m on land and
//! stronger in mountain areas). Real peaks, valleys and coasts will differ by
//! hundreds of metres and tens of kilometres; the Caspian Sea, Gulf of
//! Bothnia and other inland waters are treated as land, and the ocean is a
//! flat depth proxy with no bathymetry. It is good enough to tell a Himalayan
//! valley station from a Dutch polder, not to plan a real antenna site.
//!
//! Method notes
//! - Ridge cross-section: with `u = distance_to_axis / half_width` and
//!   `s = 0.5 (1 + cos(pi u))` the baseline is
//!   `base * min(1, 1.6 s) + (peak - base) * s^2`, which is continuous and
//!   reaches zero at the edge. `base == peak` gives a flat-topped plateau.
//!   Overlapping systems combine with `max`.
//! - Distances to the ridge axis use a local flat map (longitude scaled by the
//!   cosine of latitude), in degrees of latitude.
//! - Horizon angle: `max over d of atan((h(d) - h0 - d^2 / (2 k R)) / d)` with
//!   `k = 4/3`; sea level counts as 0 m, so the sea surface is never "below"
//!   the antenna by more than the antenna height.
//! - Obstruction loss: with clearance `c = takeoff - horizon` in degrees, the
//!   loss is 0 for `c >= 1`, 20 dB for `c <= -2`, and in between
//!   `20 * smoothstep((1 - c) / 3)`. A smoothstep is used as a cheap stand-in
//!   for a knife-edge diffraction curve: flat at both ends, monotone, bounded.

use crate::geo::{great_circle_km, LatLon, EARTH_RADIUS_KM};
use crate::rng::Rng;

/// Effective Earth radius factor for the radio horizon.
const K_FACTOR: f64 = 4.0 / 3.0;
/// Typical lowland height added under every land point, metres.
const LAND_FLOOR_M: f64 = 40.0;
/// Depth proxy of the open ocean, metres (negative).
const OCEAN_DEPTH_M: f64 = -3500.0;

/// One mountain system or plateau: a ridge axis with a cosine cross-section.
#[derive(Clone, Copy, Debug)]
pub struct Range {
    pub name: &'static str,
    pub lat0: f64,
    pub lon0: f64,
    pub lat1: f64,
    pub lon1: f64,
    /// Half width of the system, in degrees (latitude-equivalent).
    pub half_width_deg: f64,
    /// Crest height on the axis, metres.
    pub peak_m: f64,
    /// Broad uplift (shoulder) height on the axis, metres; equal to
    /// `peak_m` for a plateau.
    pub base_m: f64,
}

const fn r(
    name: &'static str,
    lat0: f64,
    lon0: f64,
    lat1: f64,
    lon1: f64,
    half_width_deg: f64,
    peak_m: f64,
    base_m: f64,
) -> Range {
    Range { name, lat0, lon0, lat1, lon1, half_width_deg, peak_m, base_m }
}

/// Major mountain systems and plateaus (rounded public geography).
pub const RANGES: &[Range] = &[
    r("Himalaya west", 34.5, 74.5, 30.6, 79.8, 2.0, 6500.0, 3800.0),
    r("Himalaya central", 30.6, 79.8, 27.9, 88.0, 2.4, 7600.0, 4600.0),
    r("Himalaya east", 27.9, 88.0, 28.5, 96.0, 2.2, 6000.0, 3500.0),
    r("Karakoram", 36.0, 74.5, 35.8, 78.5, 1.6, 7500.0, 4200.0),
    r("Tibetan Plateau", 32.0, 80.0, 32.0, 92.5, 5.0, 4800.0, 4800.0),
    r("Kunlun", 36.0, 80.0, 35.5, 95.0, 2.0, 6000.0, 4500.0),
    r("Hengduan", 30.0, 100.0, 27.0, 99.0, 2.0, 5500.0, 3500.0),
    r("Hindu Kush", 35.0, 66.5, 36.5, 71.5, 1.8, 5500.0, 3000.0),
    r("Pamir", 38.5, 72.5, 38.5, 75.5, 2.0, 6500.0, 4500.0),
    r("Tian Shan", 41.5, 72.0, 42.5, 82.0, 2.5, 5500.0, 3000.0),
    r("Altai", 48.5, 87.0, 50.0, 90.5, 2.2, 3500.0, 1800.0),
    r("Mongolian Plateau", 46.0, 100.0, 44.0, 110.0, 4.0, 1500.0, 1500.0),
    r("Yunnan-Guizhou Plateau", 26.0, 102.0, 26.0, 106.0, 3.0, 2000.0, 2000.0),
    r("Deccan Plateau", 18.0, 76.0, 14.0, 78.0, 4.0, 700.0, 700.0),
    r("Urals", 51.0, 58.5, 68.0, 65.0, 1.5, 1500.0, 600.0),
    r("Caucasus", 43.8, 40.0, 41.8, 48.5, 1.4, 5000.0, 2200.0),
    r("Alborz", 36.5, 50.0, 36.0, 56.0, 1.0, 4500.0, 1800.0),
    r("Zagros", 36.0, 45.5, 28.0, 54.5, 2.2, 3500.0, 1500.0),
    r("Anatolian Plateau", 39.5, 32.0, 39.5, 40.0, 2.2, 1500.0, 1500.0),
    r("Taurus", 37.0, 30.5, 37.5, 37.0, 1.0, 3000.0, 1200.0),
    r("Hijaz and Asir", 24.0, 38.5, 17.0, 42.5, 1.5, 2500.0, 1200.0),
    r("Alps west", 44.2, 6.9, 45.9, 7.1, 1.5, 3800.0, 1800.0),
    r("Alps central", 45.9, 7.1, 46.5, 10.5, 1.5, 3800.0, 1800.0),
    r("Alps east", 46.5, 10.5, 47.3, 14.5, 1.5, 3300.0, 1500.0),
    r("Pyrenees", 42.8, -1.8, 42.5, 3.0, 0.9, 3000.0, 1200.0),
    r("Apennines", 44.3, 9.5, 39.0, 16.2, 0.8, 2500.0, 900.0),
    r("Dinaric Alps", 45.5, 14.5, 41.0, 20.5, 1.0, 2300.0, 900.0),
    r("Balkan and Rila", 42.2, 23.5, 42.7, 25.5, 0.8, 2700.0, 1000.0),
    r("Carpathians north", 49.3, 19.5, 47.8, 25.0, 1.3, 2400.0, 800.0),
    r("Carpathians south", 45.6, 23.5, 45.5, 26.0, 0.8, 2400.0, 900.0),
    r("Scandinavian Mountains", 59.5, 7.0, 68.5, 17.0, 2.0, 2000.0, 900.0),
    r("Scottish Highlands", 57.0, -5.5, 56.5, -4.0, 1.0, 1300.0, 500.0),
    r("High Atlas", 31.2, -8.0, 31.5, -3.0, 1.2, 4000.0, 1800.0),
    r("Tell and Saharan Atlas", 34.5, -1.5, 35.5, 7.5, 1.2, 2200.0, 900.0),
    r("Ethiopian Highlands", 9.5, 37.0, 12.0, 39.5, 3.0, 4000.0, 2000.0),
    r("East African Rift highlands", 3.0, 35.5, -9.0, 34.5, 2.5, 3000.0, 1400.0),
    r("Kenya and Kilimanjaro", 0.0, 37.3, -3.1, 37.4, 0.9, 5000.0, 1800.0),
    r("Southern African Plateau", -22.0, 24.0, -26.0, 28.0, 5.0, 1100.0, 1100.0),
    r("Drakensberg", -28.5, 29.5, -31.0, 28.3, 1.2, 3400.0, 1600.0),
    r("Canadian Rockies", 54.0, -120.0, 49.0, -114.5, 1.8, 3500.0, 1500.0),
    r("US Rockies", 49.0, -114.5, 36.5, -106.0, 2.8, 4000.0, 2000.0),
    r("Sierra Nevada", 39.0, -120.5, 36.0, -118.3, 0.9, 4000.0, 1500.0),
    r("Cascades", 49.0, -121.5, 42.0, -122.0, 1.0, 3200.0, 1200.0),
    r("Alaska Range", 62.8, -152.5, 62.0, -143.5, 1.3, 5500.0, 2000.0),
    r("Appalachians", 45.0, -71.0, 34.5, -83.5, 2.0, 1800.0, 800.0),
    r("Sierra Madre Occidental", 30.0, -108.5, 21.5, -104.5, 2.0, 3000.0, 1800.0),
    r("Sierra Madre Oriental", 27.0, -101.0, 20.0, -98.5, 1.3, 3000.0, 1500.0),
    r("Trans-Mexican Volcanic Belt", 19.0, -104.0, 19.0, -97.0, 1.0, 4500.0, 2200.0),
    r("Northern Andes", 8.0, -72.5, 1.0, -77.7, 1.6, 5000.0, 2500.0),
    r("Peruvian Andes", -1.0, -78.5, -14.0, -72.5, 1.5, 6000.0, 3500.0),
    r("Bolivian Andes", -15.0, -70.5, -22.0, -68.5, 2.2, 6000.0, 4000.0),
    r("Altiplano", -15.5, -70.0, -22.0, -67.5, 2.5, 4600.0, 4600.0),
    r("Chile-Argentina Andes", -23.0, -68.0, -33.5, -70.0, 1.2, 6500.0, 3500.0),
    r("Patagonian Andes", -34.0, -70.2, -52.0, -72.5, 1.0, 3500.0, 1600.0),
    r("Brazilian Highlands", -12.0, -47.0, -22.0, -43.0, 5.0, 1500.0, 900.0),
    r("Guiana Highlands", 5.5, -61.0, 4.0, -63.0, 2.5, 2500.0, 1000.0),
    r("Great Dividing Range", -16.0, 145.3, -37.0, 148.5, 2.0, 1600.0, 800.0),
    r("Japanese Alps", 35.5, 137.5, 37.5, 138.5, 0.7, 3000.0, 1200.0),
    r("Southern Alps NZ", -42.0, 172.5, -45.0, 168.5, 0.8, 3700.0, 1400.0),
    r("Barisan Mountains", 5.5, 95.5, -5.5, 104.5, 0.9, 3500.0, 1200.0),
    r("New Guinea Highlands", -4.0, 137.5, -6.5, 147.5, 1.2, 4800.0, 2000.0),
    r("Greenland ice cap", 66.0, -40.0, 76.0, -40.0, 6.0, 3000.0, 3000.0),
    r("East Antarctic plateau", -80.0, 60.0, -80.0, 130.0, 14.0, 3200.0, 3200.0),
    r("South Pole plateau", -89.0, 0.0, -89.0, 0.0, 10.0, 2800.0, 2800.0),
];

/// A rough land outline: `(lat, lon)` vertices in degrees, implicitly closed.
struct Poly {
    #[allow(dead_code)]
    name: &'static str,
    pts: &'static [(f64, f64)],
}

/// Coarse continent and major island outlines (resolution about 300 km).
const POLYGONS: &[Poly] = &[
    Poly { name: "North America", pts: &[
        (66.0, -168.0), (71.0, -156.0), (70.0, -141.0), (69.0, -125.0), (68.0, -110.0),
        (68.0, -97.0), (64.0, -90.0), (60.0, -94.0), (57.0, -92.0), (55.0, -82.0),
        (52.0, -79.0), (55.0, -77.0), (59.0, -78.0), (62.0, -74.0), (60.0, -69.0),
        (58.0, -62.0), (53.0, -56.0), (50.0, -60.0), (48.0, -65.0), (45.5, -61.0),
        (44.0, -65.5), (43.0, -70.0), (41.0, -72.0), (39.0, -74.0), (35.0, -75.5),
        (31.0, -81.0), (27.0, -80.0), (25.2, -80.5), (26.0, -82.5), (29.0, -83.0),
        (30.0, -86.0), (30.0, -89.0), (29.0, -90.0), (28.8, -95.0), (26.0, -97.2),
        (22.0, -97.5), (19.0, -96.0), (18.5, -93.0), (20.5, -90.5), (21.5, -87.0),
        (18.0, -88.0), (16.0, -88.5), (15.8, -84.0), (12.0, -83.5), (9.0, -82.0),
        (8.5, -77.0), (7.3, -80.5), (8.5, -83.0), (10.0, -85.7), (13.0, -87.5),
        (14.0, -92.0), (16.0, -95.0), (16.5, -99.0), (18.0, -103.0), (20.0, -105.7),
        (23.5, -106.0), (26.0, -109.5), (28.5, -112.0), (31.5, -114.7), (32.5, -117.0),
        (34.5, -120.5), (37.0, -122.5), (40.0, -124.3), (46.0, -124.0), (48.5, -124.7),
        (50.0, -127.5), (54.0, -130.5), (58.0, -136.0), (60.0, -144.0), (59.5, -150.0),
        (57.0, -155.0), (55.0, -162.0), (58.0, -157.0), (60.0, -165.0), (63.0, -165.0),
    ] },
    Poly { name: "Greenland", pts: &[
        (83.0, -35.0), (83.0, -60.0), (77.0, -72.0), (70.0, -54.0), (65.0, -53.0),
        (60.0, -45.0), (63.0, -40.0), (68.0, -31.0), (72.0, -22.0), (76.0, -18.0),
        (81.0, -12.0), (83.0, -30.0),
    ] },
    Poly { name: "Canadian Arctic Archipelago", pts: &[
        (69.0, -118.0), (71.0, -125.0), (74.0, -124.0), (77.0, -116.0), (80.0, -97.0),
        (83.0, -75.0), (82.0, -63.0), (78.0, -72.0), (76.0, -80.0), (74.0, -92.0),
        (72.0, -98.0), (70.0, -102.0), (69.0, -108.0),
    ] },
    Poly { name: "Baffin Island", pts: &[
        (62.5, -65.0), (66.0, -61.5), (70.0, -67.0), (73.5, -79.5), (73.5, -90.0),
        (70.0, -87.5), (69.5, -81.0), (64.0, -78.0), (62.5, -70.0),
    ] },
    Poly { name: "Newfoundland", pts: &[
        (47.5, -59.3), (47.6, -52.7), (49.5, -53.5), (51.5, -55.8), (50.0, -58.0),
    ] },
    Poly { name: "Cuba", pts: &[
        (22.0, -84.9), (23.1, -82.3), (23.0, -80.0), (21.0, -76.0), (20.0, -74.2),
        (19.9, -77.5), (21.5, -81.0),
    ] },
    Poly { name: "Hispaniola", pts: &[
        (19.9, -73.5), (19.8, -69.0), (18.3, -68.5), (17.9, -71.5), (18.5, -74.4),
    ] },
    Poly { name: "South America", pts: &[
        (12.0, -71.5), (10.7, -62.0), (8.0, -60.0), (5.0, -52.0), (0.0, -50.0),
        (-3.0, -42.0), (-5.0, -35.0), (-8.0, -34.8), (-13.0, -38.5), (-19.0, -39.5),
        (-23.0, -41.5), (-25.0, -47.0), (-29.0, -49.5), (-34.0, -53.5), (-35.0, -57.0),
        (-38.5, -57.5), (-41.0, -62.5), (-46.0, -67.5), (-50.0, -69.0), (-52.5, -68.5),
        (-54.5, -66.0), (-55.5, -69.0), (-53.0, -74.0), (-47.0, -75.5), (-42.0, -74.0),
        (-37.0, -73.5), (-30.0, -71.5), (-23.0, -70.3), (-18.0, -70.5), (-14.0, -76.5),
        (-6.0, -81.0), (-4.0, -81.0), (-2.0, -80.3), (1.0, -79.5), (4.0, -77.5),
        (8.0, -77.3), (9.0, -76.0), (11.0, -74.5),
    ] },
    Poly { name: "Europe", pts: &[
        (36.0, -5.5), (36.7, -9.0), (43.5, -9.3), (43.4, -1.8), (46.0, -1.2),
        (47.5, -2.8), (48.6, -4.6), (48.8, -1.6), (49.7, -1.2), (51.0, 1.6),
        (51.5, 3.8), (53.4, 5.0), (53.6, 8.6), (55.5, 8.2), (57.5, 10.0),
        (55.0, 12.0), (54.4, 10.2), (54.3, 13.0), (54.6, 18.5), (55.5, 21.0),
        (57.0, 21.0), (57.5, 24.0), (59.4, 24.5), (59.8, 29.0), (60.0, 32.0),
        (46.5, 32.0), (46.0, 30.5), (45.2, 29.7), (44.0, 28.7), (42.0, 28.0),
        (41.2, 28.0), (40.8, 26.0), (40.2, 26.4), (40.8, 24.0), (40.0, 23.7),
        (38.2, 24.0), (36.5, 23.0), (37.8, 21.2), (39.5, 20.0), (41.5, 19.4),
        (42.5, 18.5), (45.0, 14.2), (45.7, 13.6), (45.0, 12.4), (44.4, 8.7),
        (43.7, 7.4), (43.2, 3.2), (42.0, 3.2), (40.5, 0.8), (38.7, 0.0),
        (37.2, -1.8), (36.7, -4.5),
    ] },
    Poly { name: "Italy", pts: &[
        (46.0, 7.0), (44.4, 8.7), (43.5, 10.3), (41.2, 12.8), (40.0, 15.5),
        (38.0, 15.7), (37.9, 16.1), (39.7, 17.1), (40.4, 18.4), (41.9, 16.0),
        (42.3, 14.2), (43.6, 13.5), (44.5, 12.3), (45.5, 12.4), (46.0, 13.0),
    ] },
    Poly { name: "Fennoscandia", pts: &[
        (55.3, 13.0), (58.0, 11.2), (58.0, 7.0), (59.0, 5.5), (61.0, 4.8),
        (63.5, 8.0), (66.0, 12.0), (69.5, 17.0), (71.0, 25.5), (71.0, 28.5),
        (70.0, 31.5), (69.2, 32.0), (66.0, 32.0), (60.5, 30.0), (60.0, 25.0),
        (59.8, 22.5), (59.0, 18.5), (58.0, 16.5), (57.0, 16.5), (56.0, 15.5),
        (55.3, 14.0),
    ] },
    Poly { name: "Great Britain", pts: &[
        (50.0, -5.5), (50.7, -1.5), (51.1, 1.4), (52.8, 1.7), (53.5, 0.2),
        (55.5, -1.5), (57.5, -2.0), (58.6, -3.0), (58.6, -5.0), (57.0, -6.0),
        (55.5, -5.8), (54.8, -5.0), (53.4, -4.6), (52.0, -5.0), (51.2, -4.7),
    ] },
    Poly { name: "Ireland", pts: &[
        (51.5, -9.8), (52.2, -6.3), (54.0, -6.1), (55.2, -6.5), (55.2, -8.0),
        (54.2, -10.0), (52.2, -10.4),
    ] },
    Poly { name: "Iceland", pts: &[
        (63.4, -20.0), (63.8, -15.0), (64.8, -13.6), (66.5, -15.5), (66.4, -18.5),
        (65.5, -24.0), (64.0, -22.7),
    ] },
    Poly { name: "Africa", pts: &[
        (35.8, -5.5), (35.8, -1.0), (36.9, 3.0), (37.0, 10.0), (33.0, 11.5),
        (32.5, 15.0), (30.3, 19.5), (32.8, 22.0), (31.2, 25.0), (31.3, 30.0),
        (31.2, 32.3), (30.0, 32.6), (27.5, 33.8), (23.5, 35.6), (19.0, 37.2),
        (15.5, 39.5), (12.0, 43.2), (11.5, 51.2), (2.0, 45.5), (-1.5, 41.5),
        (-4.5, 39.3), (-10.5, 40.5), (-15.0, 40.7), (-20.0, 35.0), (-25.0, 35.0),
        (-26.0, 32.9), (-30.0, 31.0), (-34.0, 26.5), (-34.8, 20.0), (-34.0, 18.4),
        (-30.0, 17.0), (-25.0, 14.5), (-17.5, 11.8), (-12.0, 13.5), (-6.0, 12.0),
        (-1.0, 9.0), (4.0, 9.5), (4.5, 7.0), (5.0, 3.0), (6.3, -1.0),
        (5.0, -8.0), (6.7, -11.5), (9.5, -13.5), (12.5, -16.7), (14.7, -17.5),
        (21.0, -17.0), (24.0, -15.0), (27.5, -13.0), (30.0, -9.8), (33.5, -7.5),
    ] },
    Poly { name: "Madagascar", pts: &[
        (-12.0, 49.3), (-16.0, 50.2), (-20.0, 49.0), (-25.0, 47.0), (-25.5, 45.0),
        (-22.0, 43.3), (-17.0, 44.0), (-15.5, 46.5), (-12.5, 48.5),
    ] },
    Poly { name: "Arabia", pts: &[
        (29.5, 34.9), (27.0, 35.5), (24.0, 37.5), (21.0, 39.3), (17.0, 41.8),
        (13.0, 43.2), (12.7, 45.0), (14.0, 49.0), (16.0, 52.5), (19.0, 57.0),
        (22.5, 59.8), (24.3, 56.5), (24.0, 54.0), (25.0, 51.5), (26.0, 50.2),
        (28.5, 48.8), (30.0, 48.6), (30.0, 35.0),
    ] },
    Poly { name: "Asia", pts: &[
        (41.1, 29.0), (40.2, 26.4), (38.5, 26.4), (36.7, 27.5), (36.2, 30.0),
        (36.5, 32.8), (36.2, 35.8), (34.0, 35.8), (31.2, 34.3), (30.0, 35.0),
        (30.0, 48.5), (27.8, 51.5), (26.6, 56.2), (25.3, 57.5), (25.3, 61.5),
        (25.0, 66.5), (23.0, 68.5), (22.3, 69.0), (20.8, 70.5), (20.0, 72.8),
        (15.5, 73.8), (12.0, 75.0), (8.2, 77.2), (8.3, 77.6), (10.0, 79.3),
        (13.3, 80.3), (16.0, 82.3), (19.0, 85.0), (21.5, 87.0), (21.8, 89.0),
        (22.0, 91.5), (20.0, 93.0), (16.5, 94.3), (16.5, 97.5), (13.0, 98.5),
        (9.5, 98.5), (7.0, 100.0), (4.0, 100.6), (1.3, 103.5), (2.5, 104.3),
        (6.0, 102.2), (8.5, 104.8), (10.3, 107.0), (13.0, 109.3), (16.0, 108.5),
        (19.0, 105.8), (21.0, 107.3), (21.4, 110.4), (22.4, 114.0), (23.2, 116.8),
        (25.0, 119.5), (28.0, 121.5), (30.5, 122.5), (32.0, 121.0), (34.5, 119.5),
        (37.0, 122.5), (37.8, 119.0), (39.0, 117.8), (40.0, 121.0), (39.0, 121.7),
        (39.8, 124.3), (38.0, 125.0), (35.0, 126.3), (34.6, 127.5), (35.0, 129.2),
        (38.0, 128.5), (40.0, 129.7), (42.5, 131.0), (46.0, 138.0), (49.0, 140.5),
        (53.0, 141.2), (54.0, 137.0), (59.0, 143.0), (59.5, 150.0), (59.5, 154.0),
        (57.0, 156.0), (51.0, 156.5), (52.5, 159.5), (56.0, 163.0), (58.5, 163.0),
        (60.5, 166.0), (62.5, 170.0), (64.5, 173.5), (66.0, 178.5), (67.5, 180.0),
        (69.5, 180.0), (70.5, 170.0), (70.0, 160.0), (72.0, 150.0), (73.5, 128.0),
        (76.0, 113.0), (77.0, 104.0), (73.5, 87.0), (72.5, 80.0), (68.5, 73.0),
        (71.0, 66.0), (69.0, 60.0), (68.5, 45.0), (68.0, 40.0), (69.0, 33.0),
        (66.0, 32.0), (60.0, 32.0), (46.5, 32.0), (46.0, 34.0), (45.2, 36.8),
        (44.3, 38.5), (43.0, 40.0), (42.0, 41.5), (41.0, 41.0), (41.2, 37.0),
        (41.8, 35.0), (42.0, 33.0), (41.2, 31.0),
    ] },
    Poly { name: "Japan", pts: &[
        (31.2, 130.7), (34.0, 131.0), (35.5, 135.5), (37.0, 137.0), (39.5, 139.8),
        (41.5, 140.3), (43.5, 140.5), (45.4, 141.9), (43.2, 145.5), (42.0, 143.2),
        (41.5, 141.4), (39.5, 142.0), (36.5, 141.0), (35.2, 140.5), (34.9, 139.8),
        (34.5, 137.0), (33.5, 135.8), (33.8, 134.5), (32.7, 132.2), (31.5, 131.3),
    ] },
    Poly { name: "Luzon", pts: &[
        (18.5, 120.4), (18.4, 122.3), (14.0, 124.0), (13.0, 123.5), (13.7, 120.7),
        (16.2, 119.8),
    ] },
    Poly { name: "Sumatra", pts: &[
        (5.6, 95.3), (5.0, 97.5), (2.0, 100.5), (0.5, 103.5), (-2.0, 104.8),
        (-4.0, 106.0), (-5.9, 105.8), (-5.5, 104.5), (-3.0, 102.0), (0.0, 98.8),
        (3.0, 96.0),
    ] },
    Poly { name: "Borneo", pts: &[
        (1.5, 109.0), (4.5, 115.0), (7.0, 117.0), (4.5, 118.3), (1.0, 119.0),
        (-1.0, 116.8), (-3.5, 116.2), (-4.0, 114.5), (-3.3, 111.5), (-1.5, 109.5),
        (0.5, 109.0),
    ] },
    Poly { name: "Java", pts: &[
        (-6.0, 105.8), (-6.0, 108.5), (-6.8, 111.0), (-6.8, 114.5), (-8.7, 114.4),
        (-8.5, 110.0), (-7.8, 106.5),
    ] },
    Poly { name: "New Guinea", pts: &[
        (-0.8, 132.5), (-0.5, 134.2), (-2.6, 138.0), (-2.6, 141.0), (-5.5, 147.5),
        (-8.0, 148.2), (-10.6, 150.7), (-9.0, 147.0), (-8.0, 143.5), (-8.3, 139.0),
        (-5.0, 138.0), (-4.0, 135.0), (-3.0, 133.0),
    ] },
    Poly { name: "Australia", pts: &[
        (-10.7, 142.5), (-15.0, 145.2), (-19.0, 147.0), (-23.5, 151.0), (-26.0, 153.2),
        (-31.0, 153.0), (-34.0, 151.2), (-37.5, 150.0), (-39.0, 146.3), (-38.3, 144.5),
        (-38.0, 141.0), (-35.5, 138.5), (-34.0, 135.0), (-32.0, 133.0), (-32.0, 128.0),
        (-34.0, 123.5), (-35.0, 118.0), (-34.5, 115.0), (-31.8, 115.7), (-26.0, 113.3),
        (-22.0, 114.0), (-20.0, 119.0), (-17.5, 122.0), (-14.0, 126.0), (-12.0, 131.0),
        (-12.0, 136.5), (-15.0, 135.7), (-17.5, 139.5), (-16.0, 141.4), (-12.6, 141.9),
    ] },
    Poly { name: "New Zealand North", pts: &[
        (-34.5, 173.0), (-36.8, 175.5), (-37.7, 178.5), (-39.5, 177.2), (-41.6, 175.0),
        (-39.5, 173.8), (-38.0, 174.7), (-36.5, 174.4),
    ] },
    Poly { name: "New Zealand South", pts: &[
        (-40.6, 172.5), (-41.2, 174.2), (-43.5, 172.8), (-46.5, 169.5), (-46.6, 167.5),
        (-44.0, 168.0), (-42.0, 171.5),
    ] },
    Poly { name: "Antarctica", pts: &[
        (-90.0, -180.0), (-90.0, 180.0), (-74.0, 180.0), (-67.0, 140.0), (-66.0, 100.0),
        (-67.0, 60.0), (-69.0, 30.0), (-70.0, 0.0), (-72.0, -20.0), (-75.0, -40.0),
        (-65.0, -60.0), (-65.0, -64.0), (-72.0, -75.0), (-75.0, -100.0), (-74.0, -130.0),
        (-78.0, -160.0), (-78.0, -180.0),
    ] },
];

/// Fold an angle difference into [-180, 180).
fn wrap_deg(d: f64) -> f64 {
    (d + 540.0).rem_euclid(360.0) - 180.0
}

fn point_in_poly(lat: f64, lon: f64, pts: &[(f64, f64)]) -> bool {
    let n = pts.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (yi, xi) = pts[i];
        let (yj, xj) = pts[j];
        if (yi > lat) != (yj > lat) && lon < (xj - xi) * (lat - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Coarse land mask (resolution about 300 km, from rough outlines).
pub fn is_land(lat_deg: f64, lon_deg: f64) -> bool {
    let lon = wrap_deg(lon_deg);
    POLYGONS.iter().any(|p| point_in_poly(lat_deg, lon, p.pts))
}

/// Distance in degrees (latitude-equivalent) from a point to a ridge axis.
fn axis_distance_deg(rg: &Range, lat: f64, lon: f64) -> f64 {
    let c = lat.to_radians().cos().max(0.05);
    let bx = wrap_deg(rg.lon1 - rg.lon0) * c;
    let by = rg.lat1 - rg.lat0;
    let px = wrap_deg(lon - rg.lon0) * c;
    let py = lat - rg.lat0;
    let len2 = bx * bx + by * by;
    let t = if len2 < 1e-12 { 0.0 } else { ((px * bx + py * by) / len2).clamp(0.0, 1.0) };
    let dx = px - t * bx;
    let dy = py - t * by;
    (dx * dx + dy * dy).sqrt()
}

/// Smooth baseline elevation from the ridge table (0 away from every range).
fn baseline_m(lat: f64, lon: f64) -> f64 {
    let mut best = 0.0_f64;
    for rg in RANGES {
        let d = axis_distance_deg(rg, lat, lon);
        if d >= rg.half_width_deg {
            continue;
        }
        let u = d / rg.half_width_deg;
        let s = 0.5 * (1.0 + (std::f64::consts::PI * u).cos());
        let v = rg.base_m * (1.6 * s).min(1.0) + (rg.peak_m - rg.base_m) * s * s;
        if v > best {
            best = v;
        }
    }
    best
}

/// Deterministic lattice value in [0, 1).
fn lattice(ix: i64, iy: i64, octave: u64) -> f64 {
    let seed = (ix as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (iy as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F)
        ^ octave.wrapping_mul(0x1656_67B1_9E37_79F9);
    Rng::new(seed).uniform()
}

/// Smooth value noise in [0, 1] at lattice coordinates (x, y).
fn value_noise(x: f64, y: f64, octave: u64) -> f64 {
    let x0 = x.floor();
    let y0 = y.floor();
    let fx = x - x0;
    let fy = y - y0;
    let ux = fx * fx * (3.0 - 2.0 * fx);
    let uy = fy * fy * (3.0 - 2.0 * fy);
    let ix = x0 as i64;
    let iy = y0 as i64;
    let a = lattice(ix, iy, octave);
    let b = lattice(ix + 1, iy, octave);
    let c = lattice(ix, iy + 1, octave);
    let d = lattice(ix + 1, iy + 1, octave);
    let top = a + (b - a) * ux;
    let bottom = c + (d - c) * ux;
    top + (bottom - top) * uy
}

/// Fractal hill noise in [-1, 1]: three octaves with cells of 0.5, 0.2 and
/// 0.08 degrees and weights 1, 0.5, 0.25.
fn fbm(lat: f64, lon: f64) -> f64 {
    let cells = [2.0, 5.0, 12.5];
    let weights = [1.0, 0.5, 0.25];
    let mut sum = 0.0;
    for k in 0..3 {
        sum += weights[k] * value_noise(lon * cells[k], lat * cells[k], k as u64 + 1);
    }
    2.0 * sum / 1.75 - 1.0
}

/// Ground elevation in metres. Land is at least 1 m; the ocean returns a
/// negative depth proxy. An approximation, not survey data (see module docs).
pub fn elevation_m(lat_deg: f64, lon_deg: f64) -> f64 {
    let lon = wrap_deg(lon_deg);
    let base = baseline_m(lat_deg, lon);
    let noise = fbm(lat_deg, lon);
    if is_land(lat_deg, lon) || base > 300.0 {
        let amp = 50.0 + 200.0 * (base / 2500.0).min(1.0);
        (LAND_FLOOR_M + base + amp * noise).max(1.0)
    } else {
        OCEAN_DEPTH_M + 800.0 * noise
    }
}

/// Point reached from `pos` after `d_km` along the initial bearing `az_deg`.
fn destination(pos: LatLon, az_deg: f64, d_km: f64) -> LatLon {
    let phi1 = pos.lat_deg.to_radians();
    let lam1 = pos.lon_deg.to_radians();
    let th = az_deg.to_radians();
    let delta = d_km / EARTH_RADIUS_KM;
    let sin_phi2 = (phi1.sin() * delta.cos() + phi1.cos() * delta.sin() * th.cos()).clamp(-1.0, 1.0);
    let phi2 = sin_phi2.asin();
    let lam2 = lam1
        + (th.sin() * delta.sin() * phi1.cos()).atan2(delta.cos() - phi1.sin() * sin_phi2);
    LatLon::new(phi2.to_degrees(), wrap_deg(lam2.to_degrees()))
}

fn unit_vector(p: LatLon) -> [f64; 3] {
    let la = p.lat_deg.to_radians();
    let lo = p.lon_deg.to_radians();
    [la.cos() * lo.cos(), la.cos() * lo.sin(), la.sin()]
}

/// `n` evenly spaced `(km along, elevation m)` samples on the great circle
/// from `a` to `b`, both ends included. `n == 0` gives an empty vector and
/// `n == 1` just the point `a`.
pub fn profile(a: LatLon, b: LatLon, n: usize) -> Vec<(f64, f64)> {
    if n == 0 {
        return Vec::new();
    }
    if n == 1 {
        return vec![(0.0, elevation_m(a.lat_deg, a.lon_deg))];
    }
    let total_km = great_circle_km(a, b);
    let va = unit_vector(a);
    let vb = unit_vector(b);
    let dot = (va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2]).clamp(-1.0, 1.0);
    let omega = dot.acos();
    let sin_omega = omega.sin();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let f = i as f64 / (n - 1) as f64;
        let p = if sin_omega.abs() < 1e-9 {
            a
        } else {
            let wa = ((1.0 - f) * omega).sin() / sin_omega;
            let wb = (f * omega).sin() / sin_omega;
            let x = wa * va[0] + wb * vb[0];
            let y = wa * va[1] + wb * vb[1];
            let z = wa * va[2] + wb * vb[2];
            LatLon::new(z.clamp(-1.0, 1.0).asin().to_degrees(), y.atan2(x).to_degrees())
        };
        out.push((f * total_km, elevation_m(p.lat_deg, p.lon_deg)));
    }
    out
}

/// Elevation angle of the terrain horizon in degrees, looking along `az_deg`
/// out to `max_km`, for an antenna `antenna_height_m` above the local ground.
/// Uses `atan((h(d) - h0 - d^2/(2 k R)) / d)` with `k = 4/3`; sea level counts
/// as 0 m. The result can be negative (horizon below level). Returns 0.0 if
/// `max_km <= 0`.
pub fn horizon_elevation_deg(pos: LatLon, az_deg: f64, max_km: f64, antenna_height_m: f64) -> f64 {
    if max_km <= 0.0 {
        return 0.0;
    }
    let h0 = elevation_m(pos.lat_deg, pos.lon_deg).max(0.0) + antenna_height_m;
    let step = (max_km / 500.0).max(0.5);
    let r_m = EARTH_RADIUS_KM * 1000.0;
    let mut best = f64::NEG_INFINITY;
    let mut d_km = step.min(max_km);
    loop {
        let p = destination(pos, az_deg, d_km);
        let h = elevation_m(p.lat_deg, p.lon_deg).max(0.0);
        let d_m = d_km * 1000.0;
        let drop = d_m * d_m / (2.0 * K_FACTOR * r_m);
        let ang = ((h - h0 - drop) / d_m).atan();
        if ang > best {
            best = ang;
        }
        if d_km >= max_km {
            break;
        }
        d_km = (d_km + step).min(max_km);
    }
    best.to_degrees()
}

/// True when `takeoff_deg` is below the terrain horizon (looking out to
/// 100 km) along `az_deg`.
pub fn takeoff_blocked(pos: LatLon, az_deg: f64, takeoff_deg: f64, antenna_height_m: f64) -> bool {
    takeoff_deg < horizon_elevation_deg(pos, az_deg, 100.0, antenna_height_m)
}

/// Terrain obstruction loss in dB for a ray leaving at `takeoff_deg` over a
/// horizon at `horizon_deg`. With clearance `c = takeoff - horizon` the loss
/// is 0 dB for `c >= 1` degree, 20 dB for `c <= -2` degrees, and
/// `20 * smoothstep((1 - c) / 3)` between: a smooth knife-edge style curve,
/// monotone and bounded.
pub fn obstruction_loss_db(horizon_deg: f64, takeoff_deg: f64) -> f64 {
    let c = takeoff_deg - horizon_deg;
    let t = ((1.0 - c) / 3.0).clamp(0.0, 1.0);
    20.0 * t * t * (3.0 - 2.0 * t)
}

/// Short label for a ground height in metres.
pub fn ground_level_class(elev_m: f64) -> &'static str {
    if elev_m <= 0.0 {
        "sea"
    } else if elev_m < 200.0 {
        "lowland"
    } else if elev_m < 600.0 {
        "hills"
    } else if elev_m < 1500.0 {
        "highland"
    } else if elev_m < 3000.0 {
        "mountain"
    } else {
        "high mountain"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn everest_region_is_high() {
        assert!(elevation_m(28.0, 86.9) > 4000.0);
    }

    #[test]
    fn tibetan_plateau_interior_is_high() {
        assert!(elevation_m(33.0, 88.0) > 3500.0);
    }

    #[test]
    fn central_pacific_is_ocean() {
        assert!(!is_land(0.0, -150.0));
        assert!(elevation_m(0.0, -150.0) < 0.0);
    }

    #[test]
    fn sahara_is_low() {
        let h = elevation_m(27.0, 25.0);
        assert!(h > 0.0 && h < 800.0, "h = {h}");
    }

    #[test]
    fn alps_are_high() {
        assert!(elevation_m(46.5, 10.0) > 2000.0);
    }

    #[test]
    fn netherlands_is_low() {
        assert!(elevation_m(52.4, 5.0) < 100.0);
    }

    #[test]
    fn land_mask_spot_checks() {
        assert!(is_land(50.0, 10.0));
        assert!(is_land(-25.0, 134.0));
        assert!(is_land(60.0, 90.0));
        assert!(!is_land(30.0, -40.0));
    }

    #[test]
    fn deterministic() {
        for &(la, lo) in &[(46.5, 10.0), (-12.3, 45.6), (0.0, -150.0), (70.1, 20.2)] {
            assert_eq!(elevation_m(la, lo), elevation_m(la, lo));
        }
    }

    #[test]
    fn adjacent_points_are_continuous() {
        let mut total = 0.0;
        for i in 0..500 {
            let lon = 8.0 + i as f64 * 0.01;
            let a = elevation_m(46.0, lon);
            let b = elevation_m(46.0, lon + 0.01);
            total += (a - b).abs();
        }
        assert!(total / 500.0 < 200.0, "mean step = {}", total / 500.0);
    }

    #[test]
    fn profile_endpoints_and_length() {
        let a = LatLon::new(50.0, 8.0);
        let b = LatLon::new(44.0, 8.0);
        let p = profile(a, b, 11);
        assert_eq!(p.len(), 11);
        assert_eq!(p[0].0, 0.0);
        assert!((p[10].0 - great_circle_km(a, b)).abs() < 1e-6);
        assert!((p[0].1 - elevation_m(50.0, 8.0)).abs() < 1e-6);
        assert!(profile(a, b, 0).is_empty());
        assert_eq!(profile(a, b, 1).len(), 1);
    }

    #[test]
    fn horizon_is_positive_toward_the_alps() {
        let pos = LatLon::new(47.0, 8.0);
        let south = horizon_elevation_deg(pos, 180.0, 200.0, 10.0);
        let north = horizon_elevation_deg(pos, 0.0, 200.0, 10.0);
        assert!(south > 0.3, "south = {south}");
        assert!(south > north, "south = {south}, north = {north}");
    }

    #[test]
    fn sea_level_station_has_negative_horizon() {
        let pos = LatLon::new(0.0, -140.0);
        let h = horizon_elevation_deg(pos, 90.0, 100.0, 10.0);
        assert!(h < 0.0 && h > -1.0, "h = {h}");
    }

    #[test]
    fn takeoff_blocked_follows_horizon() {
        let pos = LatLon::new(47.0, 8.0);
        let hz = horizon_elevation_deg(pos, 180.0, 100.0, 10.0);
        assert!(takeoff_blocked(pos, 180.0, hz - 1.0, 10.0));
        assert!(!takeoff_blocked(pos, 180.0, hz + 1.0, 10.0));
    }

    #[test]
    fn obstruction_loss_is_monotone_and_bounded() {
        assert_eq!(obstruction_loss_db(0.0, 1.0), 0.0);
        assert_eq!(obstruction_loss_db(0.0, 5.0), 0.0);
        assert!((obstruction_loss_db(0.0, -2.0) - 20.0).abs() < 1e-9);
        assert!((obstruction_loss_db(0.0, -9.0) - 20.0).abs() < 1e-9);
        let mut prev = f64::INFINITY;
        for i in 0..=120 {
            let takeoff = -6.0 + i as f64 * 0.1;
            let l = obstruction_loss_db(0.0, takeoff);
            assert!((0.0..=20.0).contains(&l));
            assert!(l <= prev + 1e-12, "not monotone at {takeoff}");
            prev = l;
        }
        assert!(obstruction_loss_db(3.0, 0.0) > obstruction_loss_db(1.0, 0.0));
    }

    #[test]
    fn ground_classes() {
        assert_eq!(ground_level_class(-100.0), "sea");
        assert_eq!(ground_level_class(50.0), "lowland");
        assert_eq!(ground_level_class(4500.0), "high mountain");
    }
}
