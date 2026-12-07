// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A small "sky state" snapshot the server publishes about once a minute; each
//! client then runs the path model locally, so the server does no per-listener
//! radio maths.
//!
//! - [`SkyState`]: space weather scalars, up to 12 sporadic-E clouds, and a coarse
//!   foF2 grid ([`GRID_LAT`] x [`GRID_LON`], 10 degree cells, lat -85..85, lon -175..175).
//! - [`build`]: make a snapshot for a Unix time.
//! - [`SkyState::fof2_at`]: bilinear foF2 lookup (wraps in longitude, clamps in latitude).
//! - [`SkyState::encode`] / [`decode`]: compact big-endian binary.
//! - [`SkyState::to_env`]: convert to `path_model::Env` for `path_model::compute`.
//! - [`SkyState::age_secs`], [`SkyState::is_stale`] (older than 180 s).
//! - [`interpolate`]: blend two consecutive snapshots for smooth transitions.
//!
//! Wire layout (all big-endian):
//! ```text
//! 0   u8   version (1)
//! 1   f64  unix_secs
//! 9   f32  sfi, ssn, k_index, a_index, proton_flux_pfu, tid_phase (6 x 4 = 24)
//! 33  u8   flare
//! 34  u64  seed
//! 42  u8   cloud count n (0..=12)
//! 43  n x 15 bytes: i16 lat (0.01 deg), i16 lon (0.01 deg), u16 radius_km,
//!       u8 foes (0.1 MHz), f32 start_hours, f32 end_hours
//! ..  648 x u8 foF2 in 0.1 MHz (clamped 0..25.5), row-major, latitude rows first
//! ```
//! Size: 691 bytes with no clouds, at most 871 with 12 clouds.

use crate::spaceweather::{FlareClass, SpaceWeather};
use crate::sporadic_e::EsCloud;

pub const GRID_LAT: usize = 18;
pub const GRID_LON: usize = 36;

const VERSION: u8 = 1;
const MAX_CLOUDS: usize = 12;
const STALE_SECS: f64 = 180.0;
const TID_PERIOD_SECS: f64 = 3000.0;

#[derive(Clone, Debug, PartialEq)]
pub struct SkyState {
    pub unix_secs: f64,
    pub sfi: f64,
    pub ssn: f64,
    pub k_index: f64,
    pub a_index: f64,
    /// 0 none, 1 C, 2 M, 3 X.
    pub flare: u8,
    pub proton_flux_pfu: f32,
    pub es_clouds: Vec<EsCloud>,
    /// Row-major, `GRID_LAT * GRID_LON` values, MHz.
    pub fof2_grid: Vec<f32>,
    pub tid_phase: f32,
    pub seed: u64,
}

fn cell_lat(i: usize) -> f64 {
    -85.0 + 10.0 * i as f64
}
fn cell_lon(j: usize) -> f64 {
    -175.0 + 10.0 * j as f64
}

/// Build a snapshot for `unix_secs` from the given space weather.
pub fn build(unix_secs: f64, space: &SpaceWeather, seed: u64) -> SkyState {
    let t = crate::solar::SimTime::from_unix_secs(unix_secs);
    let mut grid = Vec::with_capacity(GRID_LAT * GRID_LON);
    for i in 0..GRID_LAT {
        for j in 0..GRID_LON {
            let v = crate::iri_lite::fof2_mhz(
                cell_lat(i),
                cell_lon(j),
                t.day_of_year,
                t.utc_hours,
                space.sfi,
            );
            grid.push(if v.is_finite() { v as f32 } else { 0.0 });
        }
    }
    let flare = match space.flare_class {
        None => 0,
        Some(FlareClass::C) => 1,
        Some(FlareClass::M) => 2,
        Some(FlareClass::X) => 3,
    };
    SkyState {
        unix_secs,
        sfi: space.sfi,
        ssn: ((space.sfi - 67.0) * 1.5).max(0.0),
        k_index: space.k_index,
        a_index: space.a_index,
        flare,
        proton_flux_pfu: 0.0,
        es_clouds: Vec::new(),
        fof2_grid: grid,
        tid_phase: ((unix_secs / TID_PERIOD_SECS).rem_euclid(1.0) * std::f64::consts::TAU) as f32,
        seed,
    }
}

/// Like [`build`] but also records the proton flux (pfu).
pub fn build_with_proton(unix_secs: f64, space: &SpaceWeather, proton_pfu: f32, seed: u64) -> SkyState {
    let mut s = build(unix_secs, space, seed);
    s.proton_flux_pfu = if proton_pfu.is_finite() { proton_pfu.max(0.0) } else { 0.0 };
    s
}

impl SkyState {
    /// Bilinear foF2 (MHz) at a place.
    pub fn fof2_at(&self, lat: f64, lon: f64) -> f64 {
        if self.fof2_grid.len() != GRID_LAT * GRID_LON {
            return 0.0;
        }
        let fi = ((lat + 85.0) / 10.0).clamp(0.0, (GRID_LAT - 1) as f64);
        let fj = ((lon + 175.0) / 10.0).rem_euclid(GRID_LON as f64);
        let i0 = (fi.floor() as usize).min(GRID_LAT - 1);
        let i1 = (i0 + 1).min(GRID_LAT - 1);
        let j0 = (fj.floor() as usize) % GRID_LON;
        let j1 = (j0 + 1) % GRID_LON;
        let (di, dj) = (fi - i0 as f64, fj - fj.floor());
        let g = |i: usize, j: usize| self.fof2_grid[i * GRID_LON + j] as f64;
        let top = g(i0, j0) * (1.0 - dj) + g(i0, j1) * dj;
        let bot = g(i1, j0) * (1.0 - dj) + g(i1, j1) * dj;
        top * (1.0 - di) + bot * di
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(43 + MAX_CLOUDS * 15 + GRID_LAT * GRID_LON);
        b.push(VERSION);
        b.extend_from_slice(&self.unix_secs.to_be_bytes());
        for v in [
            self.sfi as f32,
            self.ssn as f32,
            self.k_index as f32,
            self.a_index as f32,
            self.proton_flux_pfu,
            self.tid_phase,
        ] {
            b.extend_from_slice(&v.to_be_bytes());
        }
        b.push(self.flare.min(3));
        b.extend_from_slice(&self.seed.to_be_bytes());
        let n = self.es_clouds.len().min(MAX_CLOUDS);
        b.push(n as u8);
        for c in &self.es_clouds[..n] {
            let lat = (c.lat_deg * 100.0).round().clamp(-32768.0, 32767.0) as i16;
            let lon = (c.lon_deg * 100.0).round().clamp(-32768.0, 32767.0) as i16;
            b.extend_from_slice(&lat.to_be_bytes());
            b.extend_from_slice(&lon.to_be_bytes());
            b.extend_from_slice(&(c.radius_km.round().clamp(0.0, 65535.0) as u16).to_be_bytes());
            b.push((c.foes_mhz * 10.0).round().clamp(0.0, 255.0) as u8);
            b.extend_from_slice(&(c.start_hours as f32).to_be_bytes());
            b.extend_from_slice(&(c.end_hours as f32).to_be_bytes());
        }
        for i in 0..GRID_LAT * GRID_LON {
            let v = self.fof2_grid.get(i).copied().unwrap_or(0.0);
            b.push(if v.is_finite() {
                (v * 10.0).round().clamp(0.0, 255.0) as u8
            } else {
                0
            });
        }
        b
    }

    pub fn to_env(&self) -> crate::path_model::Env {
        let space = SpaceWeather {
            sfi: self.sfi,
            k_index: self.k_index,
            a_index: self.a_index,
            flare_class: match self.flare {
                1 => Some(FlareClass::C),
                2 => Some(FlareClass::M),
                3 => Some(FlareClass::X),
                _ => None,
            },
            flare_end_hours: if self.flare > 0 { 0.5 } else { 0.0 },
        };
        crate::path_model::Env {
            time: crate::solar::SimTime::from_unix_secs(self.unix_secs),
            sfi: self.sfi,
            k_index: self.k_index,
            space,
            seed: self.seed,
            unix_secs: self.unix_secs,
        }
    }

    pub fn age_secs(&self, now: f64) -> f64 {
        now - self.unix_secs
    }

    pub fn is_stale(&self, now: f64) -> bool {
        self.age_secs(now) > STALE_SECS
    }
}

struct Rd<'a>(&'a [u8]);
impl<'a> Rd<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if self.0.len() < n {
            return None;
        }
        let (h, t) = self.0.split_at(n);
        self.0 = t;
        Some(h)
    }
    fn u8(&mut self) -> Option<u8> {
        self.take(1).map(|s| s[0])
    }
    fn u16(&mut self) -> Option<u16> {
        self.take(2).map(|s| u16::from_be_bytes([s[0], s[1]]))
    }
    fn i16(&mut self) -> Option<i16> {
        self.u16().map(|v| v as i16)
    }
    fn f32(&mut self) -> Option<f32> {
        self.take(4)
            .map(|s| f32::from_be_bytes([s[0], s[1], s[2], s[3]]))
    }
    fn f64(&mut self) -> Option<f64> {
        self.take(8).map(|s| {
            let mut a = [0u8; 8];
            a.copy_from_slice(s);
            f64::from_be_bytes(a)
        })
    }
    fn u64(&mut self) -> Option<u64> {
        self.take(8).map(|s| {
            let mut a = [0u8; 8];
            a.copy_from_slice(s);
            u64::from_be_bytes(a)
        })
    }
}

/// Decode a snapshot; `None` on any malformed input (including trailing bytes).
pub fn decode(b: &[u8]) -> Option<SkyState> {
    let mut r = Rd(b);
    if r.u8()? != VERSION {
        return None;
    }
    let unix_secs = r.f64()?;
    let sfi = r.f32()? as f64;
    let ssn = r.f32()? as f64;
    let k_index = r.f32()? as f64;
    let a_index = r.f32()? as f64;
    let proton_flux_pfu = r.f32()?;
    let tid_phase = r.f32()?;
    let flare = r.u8()?;
    if flare > 3 {
        return None;
    }
    let seed = r.u64()?;
    let n = r.u8()? as usize;
    if n > MAX_CLOUDS {
        return None;
    }
    let mut es_clouds = Vec::with_capacity(n);
    for _ in 0..n {
        es_clouds.push(EsCloud {
            lat_deg: r.i16()? as f64 / 100.0,
            lon_deg: r.i16()? as f64 / 100.0,
            radius_km: r.u16()? as f64,
            foes_mhz: r.u8()? as f64 / 10.0,
            start_hours: r.f32()? as f64,
            end_hours: r.f32()? as f64,
        });
    }
    let g = r.take(GRID_LAT * GRID_LON)?;
    if !r.0.is_empty() || !unix_secs.is_finite() {
        return None;
    }
    let fof2_grid = g.iter().map(|&v| v as f32 / 10.0).collect();
    Some(SkyState {
        unix_secs,
        sfi,
        ssn,
        k_index,
        a_index,
        flare,
        proton_flux_pfu,
        es_clouds,
        fof2_grid,
        tid_phase,
        seed,
    })
}

/// Blend two consecutive snapshots at time `now` (weight clamped to 0..1).
/// Discrete fields (flare, clouds, seed) come from the nearer snapshot.
pub fn interpolate(a: &SkyState, b: &SkyState, now: f64) -> SkyState {
    let span = b.unix_secs - a.unix_secs;
    let t = if span.abs() < 1e-9 {
        0.0
    } else {
        ((now - a.unix_secs) / span).clamp(0.0, 1.0)
    };
    let mix = |x: f64, y: f64| x + (y - x) * t;
    let near = if t < 0.5 { a } else { b };
    let grid = if a.fof2_grid.len() == b.fof2_grid.len() {
        a.fof2_grid
            .iter()
            .zip(&b.fof2_grid)
            .map(|(&x, &y)| mix(x as f64, y as f64) as f32)
            .collect()
    } else {
        near.fof2_grid.clone()
    };
    SkyState {
        unix_secs: mix(a.unix_secs, b.unix_secs),
        sfi: mix(a.sfi, b.sfi),
        ssn: mix(a.ssn, b.ssn),
        k_index: mix(a.k_index, b.k_index),
        a_index: mix(a.a_index, b.a_index),
        flare: near.flare,
        proton_flux_pfu: mix(a.proton_flux_pfu as f64, b.proton_flux_pfu as f64) as f32,
        es_clouds: near.es_clouds.clone(),
        fof2_grid: grid,
        tid_phase: mix(a.tid_phase as f64, b.tid_phase as f64) as f32,
        seed: near.seed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOON: f64 = 1_749_988_800.0 - (1_749_988_800.0 % 86400.0) + 43200.0;

    fn sample(t: f64) -> SkyState {
        build(t, &SpaceWeather::default(), 7)
    }

    #[test]
    fn round_trip_and_size() {
        let s = sample(NOON);
        let e = s.encode();
        assert!(e.len() < 800, "{}", e.len());
        let d = decode(&e).unwrap();
        assert_eq!(d.fof2_grid.len(), GRID_LAT * GRID_LON);
        for (x, y) in s.fof2_grid.iter().zip(&d.fof2_grid) {
            assert!((x.clamp(0.0, 25.5) - y).abs() <= 0.051, "{x} {y}");
        }
        assert_eq!(d.seed, 7);
        assert_eq!(d.unix_secs, s.unix_secs);
        assert_eq!(d.flare, s.flare);
    }

    #[test]
    fn clouds_round_trip() {
        let mut s = sample(NOON);
        s.es_clouds.push(EsCloud {
            lat_deg: 40.5,
            lon_deg: -73.25,
            radius_km: 300.0,
            foes_mhz: 9.5,
            start_hours: 1.0,
            end_hours: 2.0,
        });
        let d = decode(&s.encode()).unwrap();
        assert_eq!(d.es_clouds, s.es_clouds);
    }

    #[test]
    fn cell_centre_equals_value() {
        let s = sample(NOON);
        let v = s.fof2_grid[3 * GRID_LON + 5] as f64;
        assert!((s.fof2_at(cell_lat(3), cell_lon(5)) - v).abs() < 1e-6);
    }

    #[test]
    fn wraps_at_antimeridian() {
        let mut s = sample(NOON);
        s.fof2_grid[9 * GRID_LON + 35] = 10.0;
        s.fof2_grid[9 * GRID_LON] = 6.0;
        let v = s.fof2_at(cell_lat(9), 180.0);
        assert!((v - 8.0).abs() < 1e-6, "{v}");
        assert!((s.fof2_at(cell_lat(9), -180.0) - 8.0).abs() < 1e-6);
    }

    #[test]
    fn day_higher_than_night() {
        let day = sample(NOON);
        let night = sample(NOON + 43200.0);
        assert!(day.fof2_at(0.0, 0.0) > night.fof2_at(0.0, 0.0));
    }

    #[test]
    fn truncated_and_garbage_rejected() {
        let e = sample(NOON).encode();
        for n in 0..e.len() {
            assert!(decode(&e[..n]).is_none(), "prefix {n}");
        }
        let mut x = e.clone();
        x.push(0);
        assert!(decode(&x).is_none());
        assert!(decode(&[0xFF; 900]).is_none());
    }

    #[test]
    fn interpolate_halfway_is_mean() {
        let a = sample(NOON);
        let mut b = sample(NOON + 60.0);
        b.sfi = a.sfi + 20.0;
        let m = interpolate(&a, &b, NOON + 30.0);
        assert!((m.sfi - (a.sfi + b.sfi) / 2.0).abs() < 1e-9);
        for i in 0..m.fof2_grid.len() {
            let mean = (a.fof2_grid[i] + b.fof2_grid[i]) / 2.0;
            assert!((m.fof2_grid[i] - mean).abs() < 1e-4);
        }
    }

    #[test]
    fn stale_logic() {
        let s = sample(NOON);
        assert!(!s.is_stale(NOON + 179.0));
        assert!(s.is_stale(NOON + 181.0));
        assert_eq!(s.age_secs(NOON + 60.0), 60.0);
        assert_eq!(s.to_env().unix_secs, NOON);
    }
}
