// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Sporadic-E (Es) openings: thin, dense patches of ionisation in the E region
//! (about 110 km) that come and go over hours and can reflect VHF-low signals
//! (10 to 70 MHz) over 800 to 2300 km per hop.
//!
//! This is our own small statistical model built from public knowledge: Es is
//! mostly a summer mid-latitude daytime/evening effect (peak around May to
//! August), with a smaller winter bump around December and January. Cloud
//! counts, lifetimes, sizes and foEs values are plausible, not measured.
//!
//! API SUMMARY
//! - `struct EsCloud { lat_deg, lon_deg, radius_km, foes_mhz, start_hours, end_hours }`
//! - `struct EsPath { muf_mhz, hops, loss_extra_db, cloud_index }`
//! - `fn clouds_for(day_of_year, sim_hours_since_epoch, seed) -> Vec<EsCloud>`
//!   deterministic list of clouds active at the given time (epoch = 00:00 UTC)
//! - `fn es_hop_muf_mhz(foes_mhz, hop_km) -> f64` foEs times sec(phi) at 110 km
//! - `fn best_es_path(tx, rx, clouds) -> Option<EsPath>` best Es path, if any
//! - `const ES_HEIGHT_KM` height of the Es layer used (110 km)

use crate::geo::{great_circle_km, LatLon};
use crate::ionosphere::secant_phi;

/// Height of the Es layer, km.
pub const ES_HEIGHT_KM: f64 = 110.0;

const MIN_HOP_KM: f64 = 800.0;
const MAX_HOP_KM: f64 = 2300.0;
const LOSS_PER_HOP_DB: f64 = 10.0;
/// Candidate cloud births tried per hour slot.
const CANDIDATES_PER_SLOT: u64 = 4;
/// Longest cloud life, hours (so we look this far back for births).
const MAX_LIFE_H: f64 = 4.0;
/// Hard cap on simultaneous clouds returned.
const MAX_CLOUDS: usize = 6;

/// One patch of sporadic-E ionisation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EsCloud {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub radius_km: f64,
    /// Critical frequency of the cloud, MHz.
    pub foes_mhz: f64,
    /// Birth time, hours since the simulation epoch.
    pub start_hours: f64,
    /// End time, hours since the simulation epoch.
    pub end_hours: f64,
}

/// A usable Es path between two places.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EsPath {
    /// Highest frequency the path supports, MHz.
    pub muf_mhz: f64,
    pub hops: u32,
    /// Loss on top of free space, dB.
    pub loss_extra_db: f64,
    /// Index into the clouds slice that was used.
    pub cloud_index: usize,
}

/// splitmix64 step.
fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Small deterministic generator.
struct Gen(u64);

impl Gen {
    fn new(seed: u64, slot: i64, k: u64) -> Gen {
        let a = mix(seed ^ 0x5EED_E5E5_E5E5_E5E5);
        let b = mix(a ^ (slot as u64).wrapping_mul(0xD6E8_FEB8_6659_FD93));
        Gen(mix(b ^ k.wrapping_mul(0xA076_1D64_78BD_642F)))
    }
    /// Uniform in [0, 1).
    fn next(&mut self) -> f64 {
        self.0 = mix(self.0);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal (Box-Muller).
    fn normal(&mut self) -> f64 {
        let u1 = self.next().max(1e-12);
        let u2 = self.next();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

/// Circular distance between two day numbers (period 365).
fn day_dist(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(365.0);
    d.min(365.0 - d)
}

/// Season factor 0..1: main summer peak near day 180, small winter bump.
fn season(day_of_year: u32) -> f64 {
    let d = day_of_year as f64;
    let summer = (-(day_dist(d, 180.0).powi(2)) / (2.0 * 32.0 * 32.0)).exp();
    let winter = 0.08 * (-(day_dist(d, 358.0).powi(2)) / (2.0 * 15.0 * 15.0)).exp();
    (0.03 + 0.97 * summer + winter).min(1.0)
}

/// Local-time factor 0.15..1: morning and evening humps.
fn local_factor(local_hour: f64) -> f64 {
    let dh = |a: f64, b: f64| {
        let d = (a - b).rem_euclid(24.0);
        d.min(24.0 - d)
    };
    let morning = (-(dh(local_hour, 10.5).powi(2)) / (2.0 * 2.5 * 2.5)).exp();
    let evening = 0.8 * (-(dh(local_hour, 19.0).powi(2)) / (2.0 * 2.0 * 2.0)).exp();
    0.15 + 0.85 * morning.max(evening)
}

/// Es clouds active at `sim_hours_since_epoch` (epoch is 00:00 UTC of
/// `day_of_year`). Deterministic for a given `seed`; the same cloud keeps the
/// same parameters whatever time you ask at. Only clouds with
/// `start_hours <= t < end_hours` are returned, at most six: a cloud born while
/// six others are alive never shows, so none appears part-way through its life.
pub fn clouds_for(day_of_year: u32, sim_hours_since_epoch: f64, seed: u64) -> Vec<EsCloud> {
    let t = sim_hours_since_epoch;
    let season = season(day_of_year);
    let last_slot = t.floor() as i64;
    // Twice the longest life: enough to see what was alive when a live cloud was born.
    let first_slot = (t - 2.0 * MAX_LIFE_H).floor() as i64;
    let mut out = Vec::new();
    for slot in first_slot..=last_slot {
        for k in 0..CANDIDATES_PER_SLOT {
            let mut g = Gen::new(seed, slot, k);
            let birth_roll = g.next();
            let start = slot as f64 + g.next();
            let lon = -180.0 + 360.0 * g.next();
            let lat_abs = 25.0 + 35.0 * g.next();
            let lat = if g.next() < 0.75 { lat_abs } else { -lat_abs };
            let life_h = 0.5 + 3.5 * g.next().powf(1.5);
            let radius = 50.0 + 250.0 * g.next();
            let foes = (3.0 + (1.2 + 0.6 * g.normal()).exp()).clamp(3.0, 25.0);
            let local_hour = (start + lon / 15.0).rem_euclid(24.0);
            let p = 0.85 * season * local_factor(local_hour);
            if birth_roll >= p {
                continue;
            }
            let end = start + life_h;
            if start <= t {
                out.push(EsCloud {
                    lat_deg: lat,
                    lon_deg: lon,
                    radius_km: radius,
                    foes_mhz: foes,
                    start_hours: start,
                    end_hours: end,
                });
            }
        }
    }
    out.sort_by(|a, b| a.start_hours.total_cmp(&b.start_hours));
    let admitted = |c: &EsCloud| {
        let older = out.iter().filter(|o| o.start_hours < c.start_hours && o.end_hours > c.start_hours);
        older.count() < MAX_CLOUDS
    };
    out.iter().copied().filter(|c| t < c.end_hours && admitted(c)).collect()
}

/// Highest frequency (MHz) a single Es hop of `hop_km` supports: foEs times
/// sec(phi) with the layer at 110 km (same curved-earth law as F2 hops).
pub fn es_hop_muf_mhz(foes_mhz: f64, hop_km: f64) -> f64 {
    foes_mhz * secant_phi(hop_km, ES_HEIGHT_KM)
}

/// Point a fraction `f` (0..1) of the way along the great circle a -> b.
fn along(a: LatLon, b: LatLon, f: f64) -> LatLon {
    let v = |p: LatLon| {
        let (la, lo) = (p.lat_deg.to_radians(), p.lon_deg.to_radians());
        [la.cos() * lo.cos(), la.cos() * lo.sin(), la.sin()]
    };
    let (va, vb) = (v(a), v(b));
    let dot = (va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2]).clamp(-1.0, 1.0);
    let omega = dot.acos();
    if omega < 1e-9 {
        return a;
    }
    let s = omega.sin();
    let (wa, wb) = (((1.0 - f) * omega).sin() / s, (f * omega).sin() / s);
    let x = [
        wa * va[0] + wb * vb[0],
        wa * va[1] + wb * vb[1],
        wa * va[2] + wb * vb[2],
    ];
    LatLon::new(
        x[2].clamp(-1.0, 1.0).asin().to_degrees(),
        x[1].atan2(x[0]).to_degrees(),
    )
}

/// Best Es path from `tx` to `rx` through one of `clouds`, or `None`.
///
/// Tries 1 and 2 hops (each hop 800..2300 km). A cloud qualifies when it
/// covers a reflection point: the path midpoint for 1 hop, or either quarter
/// point for 2 hops. The cloud giving the highest MUF wins. Extra loss is
/// 10 dB per hop.
pub fn best_es_path(tx: LatLon, rx: LatLon, clouds: &[EsCloud]) -> Option<EsPath> {
    let d = great_circle_km(tx, rx);
    if d <= 0.0 || d > 2.0 * MAX_HOP_KM + 1.0 {
        return None;
    }
    let mut best: Option<EsPath> = None;
    for hops in 1u32..=2 {
        let hop_km = d / hops as f64;
        if !(MIN_HOP_KM..=MAX_HOP_KM).contains(&hop_km) {
            continue;
        }
        let points: Vec<LatLon> = (0..hops)
            .map(|i| along(tx, rx, (2 * i + 1) as f64 / (2 * hops) as f64))
            .collect();
        for (idx, c) in clouds.iter().enumerate() {
            let cp = LatLon::new(c.lat_deg, c.lon_deg);
            if !points.iter().any(|p| great_circle_km(*p, cp) <= c.radius_km) {
                continue;
            }
            let muf = es_hop_muf_mhz(c.foes_mhz, hop_km);
            let better = match best {
                None => true,
                Some(b) => muf > b.muf_mhz,
            };
            if better {
                best = Some(EsPath {
                    muf_mhz: muf,
                    hops,
                    loss_extra_db: LOSS_PER_HOP_DB * hops as f64,
                    cloud_index: idx,
                });
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn total(day: u32, seeds: u64) -> usize {
        let mut n = 0;
        for s in 0..seeds {
            for h in [10.0, 14.0, 19.0] {
                n += clouds_for(day, day as f64 * 24.0 + h, s).len();
            }
        }
        n
    }

    #[test]
    fn season_shape() {
        let summer = total(180, 200);
        let winter = total(30, 200);
        assert!(summer > winter * 3, "summer {} winter {}", summer, winter);
        assert!(summer > 0);
    }

    #[test]
    fn counts_bounded() {
        for s in 0..50 {
            let c = clouds_for(180, 180.0 * 24.0 + 12.0, s);
            assert!(c.len() <= 6);
            for x in &c {
                assert!((3.0..=25.0).contains(&x.foes_mhz));
                assert!((50.0..=300.0).contains(&x.radius_km));
                let life = x.end_hours - x.start_hours;
                assert!((0.5..=4.0).contains(&life));
            }
        }
    }

    #[test]
    fn hop_muf_matches_secant() {
        let m = es_hop_muf_mhz(5.0, 1500.0);
        let expect = 5.0 * secant_phi(1500.0, 110.0);
        assert!((m - expect).abs() < 1e-9);
        assert!(m > 20.0 && m < 30.0, "muf {}", m);
    }

    #[test]
    fn no_path_without_nearby_cloud() {
        let tx = LatLon::new(50.0, 0.0);
        let rx = LatLon::new(50.0, 20.0);
        assert!(best_es_path(tx, rx, &[]).is_none());
        let far = EsCloud {
            lat_deg: -40.0,
            lon_deg: 150.0,
            radius_km: 200.0,
            foes_mhz: 10.0,
            start_hours: 0.0,
            end_hours: 3.0,
        };
        assert!(best_es_path(tx, rx, &[far]).is_none());
    }

    #[test]
    fn path_through_midpoint_cloud() {
        let tx = LatLon::new(50.0, 0.0);
        let rx = LatLon::new(50.0, 20.0);
        let mid = crate::geo::midpoint(tx, rx);
        let c = EsCloud {
            lat_deg: mid.lat_deg,
            lon_deg: mid.lon_deg,
            radius_km: 100.0,
            foes_mhz: 6.0,
            start_hours: 0.0,
            end_hours: 3.0,
        };
        let p = best_es_path(tx, rx, &[c]).expect("path");
        assert_eq!(p.hops, 1);
        assert_eq!(p.cloud_index, 0);
        assert!((p.loss_extra_db - 10.0).abs() < 1e-9);
        let hop = great_circle_km(tx, rx);
        assert!((p.muf_mhz - es_hop_muf_mhz(6.0, hop)).abs() < 1e-9);
    }

    #[test]
    fn deterministic_per_seed() {
        let a = clouds_for(175, 175.0 * 24.0 + 13.5, 42);
        let b = clouds_for(175, 175.0 * 24.0 + 13.5, 42);
        assert_eq!(a, b);
        let mut differs = false;
        for s in 0..20 {
            if clouds_for(175, 175.0 * 24.0 + 13.5, s) != a {
                differs = true;
            }
        }
        assert!(differs);
    }

    #[test]
    fn only_active_clouds_returned() {
        for s in 0..30 {
            let t = 180.0 * 24.0 + 15.0;
            for c in clouds_for(180, t, s) {
                assert!(c.start_hours <= t && t < c.end_hours);
            }
        }
    }
}
