// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! (Stub, filled in by its agent.)
//! API SUMMARY
//!
//! Propagation mode competition in the style of ITU-R P.533 mode selection:
//! several E, F and Es modes can carry a path, each with its own MUF and
//! loss; the lowest-loss mode whose MUF reaches the operating frequency wins.
//!
//! - `Mode`: `E(n)`, `F(n)`, `Es(n)` with the hop count `n`.
//! - `ModeResult { mode, hops, muf_mhz, loss_db, elevation_deg }`.
//! - `candidates(dist_km, f_mhz, foe, fof2, hmf2_km, es_foes, absorb_per_hop_db)`
//!   enumerates modes (E: hop <= 2000 km at 110 km; F: hop <= 4000 km at
//!   `hmf2_km`; Es: hop <= 2500 km at 110 km, only if `es_foes` is given).
//!   The MUF of a multi-hop mode is that of its (equal) hop length.
//!   Loss = free space over the slant path + `absorb_per_hop_db` per hop
//!   + 2 dB per intermediate ground reflection + 20 dB per hop beyond
//!   max(2, minimum hops for the distance).
//! - `best_mode(cands, f_mhz)`: lowest loss among modes with `muf >= f`.
//! - `mode_spread_db(cands, f_mhz)`: loss gap between best and second best
//!   usable mode (0 if fewer than two), a proxy for multipath fading depth.

use crate::ionosphere::{leg_length_km, secant_phi};
use crate::propagation::fspl_db;

const EARTH_RADIUS_KM: f64 = 6371.0;
const E_HEIGHT_KM: f64 = 110.0;
const E_MAX_HOP_KM: f64 = 2000.0;
const F_MAX_HOP_KM: f64 = 4000.0;
const ES_MAX_HOP_KM: f64 = 2500.0;
const GROUND_LOSS_DB: f64 = 2.0;
const EXTRA_HOP_PENALTY_DB: f64 = 20.0;
/// Extra hop counts above the minimum that are enumerated.
const EXTRA_HOPS: u32 = 2;
const MAX_HOPS: u32 = 10;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Normal E layer with n hops.
    E(u32),
    /// F2 layer with n hops.
    F(u32),
    /// Sporadic E with n hops.
    Es(u32),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeResult {
    pub mode: Mode,
    pub hops: u32,
    pub muf_mhz: f64,
    pub loss_db: f64,
    pub elevation_deg: f64,
}

/// Take-off elevation (degrees) for a hop of `hop_km` off a layer at `h_km`.
fn elevation_deg(hop_km: f64, h_km: f64) -> f64 {
    let r = EARTH_RADIUS_KM;
    let theta = hop_km / (2.0 * r);
    (theta.cos() - r / (r + h_km))
        .atan2(theta.sin())
        .to_degrees()
}

fn build(
    mode: Mode,
    n: u32,
    dist_km: f64,
    f_mhz: f64,
    crit_mhz: f64,
    h_km: f64,
    n_min: u32,
    absorb: f64,
) -> ModeResult {
    let hop = (dist_km / n as f64).max(1.0);
    let muf = crit_mhz * secant_phi(hop, h_km);
    let slant = 2.0 * n as f64 * leg_length_km(hop, h_km);
    let typical = n_min.max(2);
    let loss = fspl_db(slant, f_mhz)
        + absorb * n as f64
        + GROUND_LOSS_DB * (n - 1) as f64
        + EXTRA_HOP_PENALTY_DB * n.saturating_sub(typical) as f64;
    ModeResult {
        mode,
        hops: n,
        muf_mhz: muf,
        loss_db: loss,
        elevation_deg: elevation_deg(hop, h_km),
    }
}

/// Enumerate all E, F and (optionally) Es modes able to span `dist_km`.
pub fn candidates(
    dist_km: f64,
    f_mhz: f64,
    foe: f64,
    fof2: f64,
    hmf2_km: f64,
    es_foes: Option<f64>,
    absorb_per_hop_db: f64,
) -> Vec<ModeResult> {
    let mut out = Vec::new();
    let dist = dist_km.max(1.0);
    let mut layer = |max_hop: f64, h: f64, crit: f64, mk: fn(u32) -> Mode| {
        let n_min = ((dist / max_hop).ceil() as u32).max(1);
        for n in n_min..=(n_min + EXTRA_HOPS).min(MAX_HOPS.max(n_min)) {
            out.push(build(mk(n), n, dist, f_mhz, crit, h, n_min, absorb_per_hop_db));
        }
    };
    layer(E_MAX_HOP_KM, E_HEIGHT_KM, foe, Mode::E);
    layer(F_MAX_HOP_KM, hmf2_km, fof2, Mode::F);
    if let Some(foes) = es_foes {
        layer(ES_MAX_HOP_KM, E_HEIGHT_KM, foes, Mode::Es);
    }
    out
}

/// Lowest-loss mode whose MUF is at least `f_mhz`.
pub fn best_mode(cands: &[ModeResult], f_mhz: f64) -> Option<&ModeResult> {
    cands
        .iter()
        .filter(|c| c.muf_mhz >= f_mhz)
        .min_by(|a, b| a.loss_db.total_cmp(&b.loss_db))
}

/// Loss difference (dB) between the best and second-best usable modes;
/// 0 when fewer than two modes are usable.
pub fn mode_spread_db(cands: &[ModeResult], f_mhz: f64) -> f64 {
    let mut l: Vec<f64> = cands
        .iter()
        .filter(|c| c.muf_mhz >= f_mhz)
        .map(|c| c.loss_db)
        .collect();
    l.sort_by(|a, b| a.total_cmp(b));
    if l.len() >= 2 {
        l[1] - l[0]
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_day_path_prefers_one_hop_f() {
        let c = candidates(300.0, 7.0, 3.0, 8.0, 300.0, None, 3.0);
        let b = best_mode(&c, 7.0).unwrap();
        assert_eq!(b.mode, Mode::F(1));
    }

    #[test]
    fn night_1500km_only_f() {
        let c = candidates(1500.0, 3.5, 0.3, 4.0, 300.0, None, 1.0);
        for u in c.iter().filter(|m| m.muf_mhz >= 3.5) {
            assert!(matches!(u.mode, Mode::F(_)));
        }
        assert!(best_mode(&c, 3.5).is_some());
    }

    #[test]
    fn long_path_needs_two_hops() {
        let c = candidates(6000.0, 7.0, 3.0, 8.0, 300.0, None, 1.0);
        assert!(c.iter().all(|m| m.hops >= 2 || !matches!(m.mode, Mode::F(_))));
        assert!(best_mode(&c, 7.0).unwrap().hops >= 2);
    }

    #[test]
    fn two_hop_muf_uses_hop_distance() {
        let c = candidates(6000.0, 7.0, 3.0, 8.0, 300.0, None, 1.0);
        let f2 = c.iter().find(|m| m.mode == Mode::F(2)).unwrap();
        let want = 8.0 * secant_phi(3000.0, 300.0);
        assert!((f2.muf_mhz - want).abs() < 1e-9);
    }

    #[test]
    fn above_every_muf_is_none() {
        let c = candidates(1500.0, 40.0, 3.0, 8.0, 300.0, None, 1.0);
        assert!(best_mode(&c, 40.0).is_none());
    }

    #[test]
    fn es_wins_when_strong() {
        let c = candidates(1200.0, 14.0, 3.0, 8.0, 300.0, Some(12.0), 1.0);
        let b = best_mode(&c, 14.0).unwrap();
        assert_eq!(b.mode, Mode::Es(1));
        assert!(mode_spread_db(&c, 14.0) >= 0.0);
    }

    #[test]
    fn loss_increases_with_hops() {
        let c = candidates(3000.0, 7.0, 3.0, 8.0, 300.0, None, 1.0);
        let l = |n| c.iter().find(|m| m.mode == Mode::F(n)).unwrap().loss_db;
        assert!(l(1) < l(2) && l(2) < l(3));
    }
}
