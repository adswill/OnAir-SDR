// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//! End-to-end path model that combines the realism modules.
//! - `Endpoint { pos, power_w, antenna, site }`: one end of a link; `site` is
//!   the optional terrain and clutter site (adds take-off blockage and clutter
//!   noise when given).
//! - `Env { time, sfi, k_index, space, seed, unix_secs }`: shared conditions.
//! - `PathOut { loss_db, mode, hops, muf_mhz, open_probability, fading,
//!   elevation_deg, absorption_db, usable }`: result of one path evaluation.
//! - `compute(tx, rx, f_mhz, env) -> PathOut`: ground wave below 300 km (Norton
//!   loss over the dominant ground); otherwise a sky wave over the short or
//!   long path with midpoint layers, a wandering MUF, mode enumeration (E, F,
//!   Es), D-layer and polar absorption, grey-line bonus, antenna gain at the
//!   take-off angle and site blockage. Unusable paths return `usable = false`
//!   and a loss of 250 dB. The loss is always finite.
//! - `receiver_noise_db(rx, f_mhz, env_kind, env) -> f64`: man-made, galactic
//!   and atmospheric (including lightning excess) noise power-summed into one
//!   Fam in dB.
//! The transmitter power is not part of the path loss; callers add it.

use crate::antenna::{efficiency_db, takeoff_elevation_deg, Antenna};
use crate::fading::Profile;
use crate::geo::{great_circle_km, midpoint, LatLon};
use crate::greyline::greyline_bonus_db;
use crate::longpath::{
    long_path_bearing_deg, long_path_km, long_path_loss_extra_db, long_path_midpoint,
    prefer_long_path, short_path_bearing_deg,
};
use crate::noise::Environment;
use crate::propagation::fspl_db;
use crate::real::doppler::{profile_for, PathFacts};
use crate::real::multihop::{best_mode, candidates, mode_spread_db, Mode};
use crate::real::site::Site;
use crate::real::{dlayer, geomag, groundtype, lightning, polar, reliability, site};
use crate::solar::{cos_zenith, SimTime};
use crate::spaceweather::SpaceWeather;

/// Paths shorter than this are ground wave, km.
const GROUND_WAVE_LIMIT_KM: f64 = 300.0;
/// Loss reported when no mode supports the frequency, dB.
const UNUSABLE_LOSS_DB: f64 = 250.0;
/// Absolute ceiling for any reported loss, dB.
const MAX_LOSS_DB: f64 = 400.0;
const Z90: f64 = 1.281_551_565_5;

/// One end of a link.
#[derive(Clone, Debug)]
pub struct Endpoint {
    pub pos: LatLon,
    pub power_w: f64,
    pub antenna: Antenna,
    /// Terrain and clutter site; `None` means a clear horizon.
    pub site: Option<Site>,
}

/// Shared conditions for a path evaluation.
#[derive(Clone, Copy, Debug)]
pub struct Env {
    pub time: SimTime,
    pub sfi: f64,
    pub k_index: f64,
    pub space: SpaceWeather,
    pub seed: u64,
    pub unix_secs: f64,
}

/// Result of one path evaluation.
#[derive(Clone, Debug)]
pub struct PathOut {
    pub loss_db: f64,
    /// "ground", "1F2", "2F2", "E", "Es", "long path" or "none".
    pub mode: String,
    pub hops: u32,
    pub muf_mhz: f64,
    pub open_probability: f64,
    pub fading: Profile,
    pub elevation_deg: f64,
    pub absorption_db: f64,
    pub usable: bool,
}

fn finite_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() {
        v
    } else {
        fallback
    }
}

fn wrap180(a: f64) -> f64 {
    (a + 540.0).rem_euclid(360.0) - 180.0
}

fn mode_name(m: Mode, long: bool) -> String {
    if long {
        return "long path".to_string();
    }
    match m {
        Mode::E(_) => "E".to_string(),
        Mode::F(n) => format!("{n}F2"),
        Mode::Es(_) => "Es".to_string(),
    }
}

/// Layer height used for the take-off angle of a mode, km.
fn mode_height_km(m: Mode, hmf2: f64) -> f64 {
    match m {
        Mode::F(_) => hmf2,
        _ => crate::sporadic_e::ES_HEIGHT_KM,
    }
}

/// Gain of an antenna toward a path bearing at a take-off elevation, dBi.
fn end_gain_db(ant: &Antenna, bearing_deg: f64, elevation_deg: f64) -> f64 {
    finite_or(ant.gain_dbi(elevation_deg, wrap180(bearing_deg - ant.azimuth_deg)), -40.0)
}

fn site_loss_db(ep: &Endpoint, bearing_deg: f64, elevation_deg: f64) -> f64 {
    match &ep.site {
        Some(s) => finite_or(site::takeoff_loss_db(s, bearing_deg, elevation_deg), 0.0).max(0.0),
        None => 0.0,
    }
}

fn unusable(muf: f64, p_open: f64, fading: Profile) -> PathOut {
    PathOut {
        loss_db: UNUSABLE_LOSS_DB,
        mode: "none".to_string(),
        hops: 0,
        muf_mhz: finite_or(muf, 0.0).max(0.0),
        open_probability: finite_or(p_open, 0.0).clamp(0.0, 1.0),
        fading,
        elevation_deg: 0.0,
        absorption_db: 0.0,
        usable: false,
    }
}

/// Scale of the MUF at this instant from the correlated wander state.
fn wander_scale(lat: f64, env: &Env) -> f64 {
    let z = reliability::time_correlated_state(env.time.day_of_year, env.time.utc_hours, env.seed);
    let (lo, hi) = reliability::muf_decile_ratios(lat, env.time.utc_hours);
    let s = if z >= 0.0 { 1.0 + z * (hi - 1.0) / Z90 } else { 1.0 + z * (1.0 - lo) / Z90 };
    s.clamp(0.3, 2.0)
}

fn ground_wave(tx: &Endpoint, rx: &Endpoint, f_mhz: f64, d: f64, env: &Env) -> PathOut {
    let g = groundtype::dominant_ground(
        (tx.pos.lat_deg, tx.pos.lon_deg),
        (rx.pos.lat_deg, rx.pos.lon_deg),
    );
    let loss = finite_or(crate::groundwave::loss_db(d, f_mhz, g), UNUSABLE_LOSS_DB);
    let facts = PathFacts {
        hops: 0,
        dist_km: d,
        f_over_muf: 0.0,
        geomag_lat_deg: geomag::geomag_lat_deg(tx.pos.lat_deg, tx.pos.lon_deg),
        k_index: env.k_index,
        night: false,
        ground_wave: true,
        mode_spread_db: 0.0,
    };
    let loss = loss.clamp(0.0, MAX_LOSS_DB);
    PathOut {
        loss_db: loss,
        mode: "ground".to_string(),
        hops: 0,
        muf_mhz: 1000.0,
        open_probability: 1.0,
        fading: profile_for(&facts),
        elevation_deg: 0.0,
        absorption_db: 0.0,
        usable: loss < 200.0,
    }
}

/// Fraction above the MUF over which a path fades out.
const ABOVE_MUF_SPAN: f64 = 0.15;
/// Extra loss at the end of that span.
const ABOVE_MUF_MAX_DB: f64 = 30.0;

/// Extra loss of a mode used above its MUF: 0 dB at the MUF, rising smoothly to
/// `ABOVE_MUF_MAX_DB` at `ABOVE_MUF_SPAN` above it and no further.
pub fn above_muf_loss_db(f_mhz: f64, muf_mhz: f64) -> f64 {
    if muf_mhz <= 0.0 || f_mhz <= muf_mhz {
        return 0.0;
    }
    let x = ((f_mhz / muf_mhz - 1.0) / ABOVE_MUF_SPAN).clamp(0.0, 1.0);
    ABOVE_MUF_MAX_DB * x * x
}

/// Extra loss per `ABOVE_MUF_SPAN` beyond the first one on paths past the ground-wave limit.
const FAR_ABOVE_MUF_DB: f64 = 40.0;
/// A sporadic-E cloud forms and decays over this long, hours.
const ES_EDGE_HOURS: f64 = 0.25;
/// Extra loss through a cloud at the instant it forms or vanishes, dB.
const ES_EDGE_DB: f64 = 90.0;

/// `above_muf_loss_db` carried on past the span in a straight line, so that a
/// layer moving quickly at sunrise or sunset cannot step the level.
fn far_above_muf_loss_db(f_mhz: f64, muf_mhz: f64) -> f64 {
    let x = (f_mhz / muf_mhz - 1.0) / ABOVE_MUF_SPAN;
    above_muf_loss_db(f_mhz, muf_mhz) + FAR_ABOVE_MUF_DB * (x - 1.0).max(0.0)
}

/// `above_muf_loss_db` carried on past the span along the same square law.
fn nvis_above_muf_loss_db(f_mhz: f64, muf_mhz: f64) -> f64 {
    let x = ((f_mhz / muf_mhz - 1.0) / ABOVE_MUF_SPAN).max(0.0);
    ABOVE_MUF_MAX_DB * x * x
}

/// Evaluate one path at one frequency.
pub fn compute(tx: &Endpoint, rx: &Endpoint, f_mhz: f64, env: &Env) -> PathOut {
    let f_mhz = if f_mhz.is_finite() { f_mhz.max(0.1) } else { 1.0 };
    let d = great_circle_km(tx.pos, rx.pos).max(0.0);
    if !d.is_finite() {
        return unusable(0.0, 0.0, Profile::MODERATE);
    }
    if d < GROUND_WAVE_LIMIT_KM {
        // Ground wave and near-vertical-incidence skywave (NVIS); the lower loss wins.
        let mut g = ground_wave(tx, rx, f_mhz, d, env);
        let eff = efficiency_db(tx.antenna.kind, f_mhz) + efficiency_db(rx.antenna.kind, f_mhz);
        g.loss_db = (g.loss_db - eff).min(MAX_LOSS_DB);
        g.usable = g.loss_db < 200.0;
        let sky = compute_sky(tx, rx, f_mhz, env, d);
        return if sky.usable && sky.loss_db < g.loss_db { sky } else { g };
    }
    compute_sky(tx, rx, f_mhz, env, d)
}

/// Skywave body of `compute` for a path of `d` km (also used for NVIS under 300 km).
fn compute_sky(tx: &Endpoint, rx: &Endpoint, f_mhz: f64, env: &Env, d: f64) -> PathOut {

    // Short or long path.
    let long = prefer_long_path(d, f_mhz);
    let path_km = if long { long_path_km(d) } else { d };
    let mid = if long { long_path_midpoint(tx.pos, rx.pos) } else { midpoint(tx.pos, rx.pos) };
    let (bear_tx, bear_rx) = if long {
        (long_path_bearing_deg(tx.pos, rx.pos), long_path_bearing_deg(rx.pos, tx.pos))
    } else {
        (short_path_bearing_deg(tx.pos, rx.pos), short_path_bearing_deg(rx.pos, tx.pos))
    };

    let t = env.time;
    let utc = t.utc_hours;
    let doy = t.day_of_year;
    let layer = crate::iri_lite::layers(mid.lat_deg, mid.lon_deg, doy, utc, env.sfi);
    let cz_mid = cos_zenith(mid, t);
    let cz_tx = cos_zenith(tx.pos, t);
    let cz_rx = cos_zenith(rx.pos, t);
    let night = cz_mid <= 0.0;
    let gm_lat = geomag::geomag_lat_deg(mid.lat_deg, mid.lon_deg);

    // D-layer absorption per hop for an assumed hop length.
    let n0 = ((path_km / 4000.0).ceil() as u32).max(1);
    let sec_d = crate::ionosphere::secant_phi(path_km / n0 as f64, 100.0);
    let ssn = ((env.sfi - 67.0) / 0.7).max(0.0);
    let i_idx = dlayer::absorption_index(cz_mid, ssn, layer.foe, mid.lat_deg, doy);
    let fh = geomag::gyro_freq_mhz(gm_lat);
    let per_hop = (dlayer::hop_absorption_db(f_mhz, fh, i_idx, sec_d)
        + dlayer::night_residual_db(f_mhz))
        // A flare acts in proportion near the terminator, not all at once at sunrise.
        * (1.0 + (env.space.absorption_factor(!night, mid.lat_deg) - 1.0) * (cz_mid / 0.2).clamp(0.0, 1.0));
    let per_hop = finite_or(per_hop, 0.0).max(0.0);

    // MUF: space-weather factor, then the instantaneous wander.
    let muf_fac = env.space.muf_factor(mid.lat_deg);
    let median_fof2 = layer.fof2 * muf_fac;
    let fof2 = median_fof2 * wander_scale(mid.lat_deg, env);
    let cands = candidates(path_km, f_mhz, layer.foe, fof2, layer.hmf2, None, per_hop);
    let median_cands = candidates(path_km, f_mhz, layer.foe, median_fof2, layer.hmf2, None, per_hop);
    let median_muf = median_cands.iter().map(|c| c.muf_mhz).fold(0.0, f64::max);
    let p_open = reliability::probability_open(f_mhz, median_muf, mid.lat_deg, utc);

    // Every way across competes at the level it would arrive with, antennas and site
    // included, so that a change of mode never steps the level. Above its MUF a mode does
    // not shut like a door: it fades out (the MUF is a median, and scatter carries some
    // energy past it). Under the ground-wave limit the sky wave fades along the square law
    // until the ground wave takes over.
    let nvis = d < GROUND_WAVE_LIMIT_KM;
    let ends_db = |hops: u32, h_layer: f64| {
        let elev = takeoff_elevation_deg(path_km / hops.max(1) as f64, h_layer);
        let gains = end_gain_db(&tx.antenna, bear_tx, elev) + end_gain_db(&rx.antenna, bear_rx, elev);
        site_loss_db(tx, bear_tx, elev) + site_loss_db(rx, bear_rx, elev) - gains
    };
    // (mode, hops, muf, loss, layer height)
    let mut ways: Vec<(Mode, u32, f64, f64, f64)> = cands
        .iter()
        .filter(|c| c.muf_mhz > 0.0)
        .map(|c| {
            let over = if nvis {
                if f_mhz > c.muf_mhz { nvis_above_muf_loss_db(f_mhz, c.muf_mhz) } else { 0.0 }
            } else {
                far_above_muf_loss_db(f_mhz, c.muf_mhz)
            };
            let h = mode_height_km(c.mode, layer.hmf2);
            (c.mode, c.hops, c.muf_mhz, c.loss_db + over + ends_db(c.hops, h), h)
        })
        .collect();

    // Sporadic E as extra ways (short path only), one per cloud.
    let mut es_muf = 0.0_f64;
    if !long {
        // The same clock as the Es clouds drawn elsewhere; it runs on through midnight.
        // Climatology callers give no instant, only the hour of the day.
        let hours = if env.unix_secs > 0.0 { env.unix_secs / 3600.0 } else { utc };
        for cloud in crate::sporadic_e::clouds_for(doy, hours, env.seed) {
            let one = std::slice::from_ref(&cloud);
            let Some(p) = crate::sporadic_e::best_es_path(tx.pos, rx.pos, one) else { continue };
            if p.muf_mhz < f_mhz {
                continue;
            }
            es_muf = es_muf.max(p.muf_mhz);
            let edge = (hours - cloud.start_hours).min(cloud.end_hours - hours).max(0.0);
            let h = crate::sporadic_e::ES_HEIGHT_KM;
            let loss = fspl_db(d * 1.05 + 20.0, f_mhz)
                + p.loss_extra_db
                + dlayer::night_residual_db(f_mhz) * p.hops as f64
                + ES_EDGE_DB * (1.0 - edge / ES_EDGE_HOURS).max(0.0)
                + ends_db(p.hops, h);
            ways.push((Mode::Es(p.hops), p.hops, p.muf_mhz, loss, h));
        }
    }
    let pick = ways.into_iter().min_by(|a, b| a.3.total_cmp(&b.3));

    let best_muf_hint = cands.iter().map(|c| c.muf_mhz).fold(es_muf, f64::max);
    let spread = mode_spread_db(&cands, f_mhz);

    let (mode, hops, muf, mut loss, h_layer) = match pick {
        Some(p) => p,
        None => {
            let facts = PathFacts {
                hops: n0,
                dist_km: path_km,
                f_over_muf: f_mhz / best_muf_hint.max(0.1),
                geomag_lat_deg: gm_lat,
                k_index: env.k_index,
                night,
                ground_wave: false,
                mode_spread_db: 0.0,
            };
            return unusable(best_muf_hint, p_open, profile_for(&facts));
        }
    };
    let elev = takeoff_elevation_deg(path_km / hops.max(1) as f64, h_layer);
    // The reported MUF is that of the lowest-loss open layer mode, whatever the
    // antennas favour.
    let path_muf = match mode {
        Mode::Es(_) => muf,
        _ => best_mode(&cands, f_mhz).map_or(muf, |c| c.muf_mhz),
    };

    // Polar penalty over tx, midpoint, rx.
    let lats = [
        geomag::geomag_lat_deg(tx.pos.lat_deg, tx.pos.lon_deg),
        gm_lat,
        geomag::geomag_lat_deg(rx.pos.lat_deg, rx.pos.lon_deg),
    ];
    let polar_db = finite_or(polar::polar_path_penalty_db(&lats, f_mhz, env.k_index, 0.0), 0.0).max(0.0);

    let grey = finite_or(greyline_bonus_db(cz_tx, cz_rx, f_mhz, cz_mid), 0.0).max(0.0);
    let efficiency = efficiency_db(tx.antenna.kind, f_mhz) + efficiency_db(rx.antenna.kind, f_mhz);
    let extra_long = if long { long_path_loss_extra_db(path_km) } else { 0.0 };

    loss += polar_db + extra_long - grey - efficiency;
    let absorption = per_hop * hops as f64 + polar_db;

    let facts = PathFacts {
        hops,
        dist_km: path_km,
        f_over_muf: f_mhz / muf.max(0.1),
        geomag_lat_deg: gm_lat,
        k_index: env.k_index,
        night,
        ground_wave: false,
        mode_spread_db: spread,
    };
    let mut fading = profile_for(&facts);
    fading.doppler_spread_hz =
        (fading.doppler_spread_hz + env.space.aurora_flutter_hz(gm_lat)).clamp(0.01, 50.0);

    if !loss.is_finite() || loss >= 200.0 {
        return unusable(path_muf, p_open, fading);
    }
    PathOut {
        loss_db: loss.clamp(0.0, MAX_LOSS_DB),
        mode: mode_name(mode, long),
        hops,
        muf_mhz: finite_or(path_muf, 0.0),
        open_probability: finite_or(p_open, 0.0).clamp(0.0, 1.0),
        fading,
        elevation_deg: elev,
        absorption_db: finite_or(absorption, 0.0),
        usable: true,
    }
}

/// Receiver noise figure Fam in dB: man-made (with site clutter offset),
/// galactic, atmospheric and distant-lightning excess, power-summed.
pub fn receiver_noise_db(rx: &Endpoint, f_mhz: f64, env_kind: Environment, env: &Env) -> f64 {
    let f = if f_mhz.is_finite() { f_mhz.max(0.1) } else { 1.0 };
    let boost = rx.site.as_ref().map_or(0.0, |s| site::clutter_noise_boost_db(s.clutter));
    let man = crate::noise::man_made_fam_db(env_kind, f) + finite_or(boost, 0.0);
    let gal = crate::noise::galactic_fam_db(f);
    let t = env.time;
    let atm = crate::atmos::atmospheric_fam_db(f, rx.pos.lat_deg, t.utc_hours, t.day_of_year)
        + lightning::noise_excess_db(rx.pos.lat_deg, rx.pos.lon_deg, f, t.day_of_year, t.utc_hours);
    let v = crate::atmos::combine_fam_db(&[man, gal, atm]);
    finite_or(v, 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn above_muf_fades_smoothly() {
        assert_eq!(above_muf_loss_db(7.0, 7.0), 0.0);
        assert_eq!(above_muf_loss_db(6.0, 7.0), 0.0);
        let a = above_muf_loss_db(7.35, 7.0);
        let b = above_muf_loss_db(7.7, 7.0);
        assert!(a > 0.0 && a < b, "{a} {b}");
        assert!((above_muf_loss_db(8.05, 7.0) - ABOVE_MUF_MAX_DB).abs() < 1e-9);
    }

    #[test]
    fn a_short_path_does_not_flicker_minute_to_minute() {
        // Berlin to Leipzig on 3.7 MHz: the level may drift with time but never jumps by
        // tens of dB between neighbouring minutes.
        let tx = Endpoint { pos: crate::geo::LatLon::new(52.52, 13.40), power_w: 100.0, antenna: Default::default(), site: None };
        let rx = Endpoint { pos: crate::geo::LatLon::new(51.34, 12.37), power_w: 0.0, antenna: Default::default(), site: None };
        let mut last: Option<f64> = None;
        for m in 0..180 {
            let unix = 1_795_442_400.0 + m as f64 * 60.0;
            let env = Env {
                time: crate::solar::SimTime::from_unix_secs(unix),
                sfi: 93.0,
                k_index: 1.0,
                space: Default::default(),
                seed: crate::band::IONOSPHERE_SEED,
                unix_secs: unix,
            };
            let l = compute(&tx, &rx, 3.7, &env).loss_db;
            if let Some(p) = last {
                assert!((l - p).abs() < 10.0, "minute {m}: {p:.1} -> {l:.1} dB");
            }
            last = Some(l);
        }
    }
    use crate::antenna::AntennaKind;
    use crate::rng::Rng;

    #[test]
    fn short_paths_do_not_step_through_a_day() {
        // Ground-wave range paths, low to high bands, four seasons, two solar levels.
        let paths = [
            ((52.52, 13.40), (51.34, 12.37)), // Berlin - Leipzig
            ((52.52, 13.40), (52.40, 13.06)), // Berlin - Potsdam
            ((50.0, 8.0), (52.2, 8.0)),       // 245 km
            ((45.0, 5.0), (45.0, 8.5)),       // 275 km east-west
        ];
        for (a, b) in paths {
            let (tx, rx) = (ep(a.0, a.1), ep(b.0, b.1));
            for f in [1.85, 3.7, 5.35, 7.1, 10.1, 14.1] {
                for doy in [15, 80, 172, 327] {
                    for sfi in [93.0, 170.0] {
                        let mut last: Option<f64> = None;
                        for m in 0..1440 {
                            let l = compute(&tx, &rx, f, &env(doy, m as f64 / 60.0, sfi)).loss_db;
                            if let Some(p) = last {
                                assert!(
                                    (l - p).abs() < 10.0,
                                    "{a:?}-{b:?} {f} MHz day {doy} sfi {sfi} minute {m}: {p:.1} -> {l:.1} dB"
                                );
                            }
                            last = Some(l);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn long_and_short_paths_do_not_step_across_midnight() {
        // Two days from each start, so both midnights and every sunrise and sunset are
        // crossed. Anything at or past 200 dB is no signal at all, hence the clamp.
        let paths = [
            ((51.5, -0.12), (40.42, -3.70)),    // London - Madrid
            ((51.5, -0.12), (40.7, -74.0)),     // London - New York
            ((51.5, -0.12), (35.68, 139.7)),    // London - Tokyo
            ((-1.29, 36.82), (6.45, 3.39)),     // Nairobi - Lagos
            ((64.15, -21.94), (69.65, 18.96)),  // Reykjavik - Tromso
            ((52.52, 13.40), (50.08, 8.24)),    // about 450 km
            ((50.0, 8.0), (52.8, 8.0)),         // about 310 km
            ((52.52, 13.40), (51.34, 12.37)),   // Berlin - Leipzig
        ];
        const YEAR_2026: f64 = 1_767_225_600.0;
        let mut worst = (0.0_f64, String::new());
        let mut over = 0u32;
        for (a, b) in paths {
            let (tx, rx) = (ep(a.0, a.1), ep(b.0, b.1));
            for f in [1.85, 3.7, 7.1, 10.1, 14.1, 21.1, 28.4] {
                for doy in [15, 80, 172, 266, 364] {
                    for sfi in [93.0, 170.0] {
                        let mut last: Option<f64> = None;
                        for m in 0..2880 {
                            let unix = YEAR_2026 + (doy - 1) as f64 * 86_400.0 + m as f64 * 60.0;
                            let mut e = env(doy, 0.0, sfi);
                            e.time = SimTime::from_unix_secs(unix);
                            e.unix_secs = unix;
                            let l = compute(&tx, &rx, f, &e).loss_db.min(UNUSABLE_LOSS_DB - 50.0);
                            if let Some(p) = last {
                                let step = (l - p).abs();
                                if step >= 10.0 {
                                    over += 1;
                                }
                                if step > worst.0 {
                                    worst = (step, format!("{a:?}-{b:?} {f} MHz day {doy} sfi {sfi} minute {m}: {p:.1} -> {l:.1} dB"));
                                }
                            }
                            last = Some(l);
                        }
                    }
                }
            }
        }
        assert!(worst.0 < 10.0, "{over} steps of 10 dB or more, worst {}", worst.1);
    }

    fn ep(lat: f64, lon: f64) -> Endpoint {
        Endpoint { pos: LatLon::new(lat, lon), power_w: 100.0, antenna: Antenna::default(), site: None }
    }

    fn env(doy: u32, utc: f64, sfi: f64) -> Env {
        Env {
            time: SimTime::new(doy, utc),
            sfi,
            k_index: 2.0,
            space: SpaceWeather { sfi, ..SpaceWeather::default() },
            seed: 1,
            unix_secs: 0.0,
        }
    }

    #[test]
    fn short_path_is_ground_wave_near_free_space() {
        // Mid-Atlantic, so the ground is sea: over land the Norton attenuation
        // at 7 MHz and 50 km is about 50 dB (numerical distance p ~ 190, A ~ 1/2p)
        // and a 40 m NVIS skywave legitimately beats it, so "near free space"
        // only holds over sea. Sea loss here is fspl plus about 1 dB.
        let a = ep(30.0, -40.0);
        let b = ep(30.45, -40.0); // about 50 km
        let d = great_circle_km(a.pos, b.pos);
        let r = compute(&a, &b, 7.0, &env(80, 12.0, 100.0));
        assert_eq!(r.mode, "ground");
        assert_eq!(r.hops, 0);
        let fs = fspl_db(d, 7.0);
        assert!(r.loss_db >= fs - 1.0 && r.loss_db <= fs + 25.0, "{} vs {}", r.loss_db, fs);
    }

    #[test]
    fn london_new_york_day_vs_night() {
        let l = ep(51.5, -0.12);
        let n = ep(40.7, -74.0);
        let day = compute(&l, &n, 14.1, &env(80, 14.5, 150.0));
        assert!(day.usable, "{day:?}");
        let night = compute(&l, &n, 14.1, &env(80, 2.5, 70.0));
        assert!(!night.usable, "{night:?}");
    }

    #[test]
    fn nvis_beats_ground_wave_at_150_km_on_40m() {
        let a = ep(50.0, 8.0);
        let b = ep(51.35, 8.0); // about 150 km
        let r = compute(&a, &b, 7.0, &env(80, 11.0, 120.0));
        let g = ground_wave(&a, &b, 7.0, great_circle_km(a.pos, b.pos), &env(80, 11.0, 120.0));
        assert_eq!(r.mode, "1F2", "{r:?}");
        assert!(r.loss_db < g.loss_db, "{} vs {}", r.loss_db, g.loss_db);
    }

    #[test]
    fn small_loop_receives_weaker_than_dipole_on_the_same_path() {
        let tx = ep(51.5, -0.12);
        let mut dip = ep(40.7, -74.0);
        let mut lp = dip.clone();
        // Aim both receive antennas along the path. A dipole left at azimuth 0
        // is ~51 deg off broadside to London (cos = -4 dB) and, at the ~8 deg
        // take-off of this one-hop path, only ~1 dB better than the loop, so
        // the unaimed comparison measures the mis-aim, not the antenna type.
        let bearing = short_path_bearing_deg(dip.pos, tx.pos);
        dip.antenna.height_wavelengths = 0.5;
        dip.antenna.azimuth_deg = bearing;
        lp.antenna = Antenna { kind: AntennaKind::MagneticLoop, height_wavelengths: 0.5, azimuth_deg: bearing };
        let e = env(80, 14.5, 150.0);
        let a = compute(&tx, &dip, 14.1, &e);
        let b = compute(&tx, &lp, 14.1, &e);
        // London-New York needs a take-off of only ~4-5 deg, where a 0.5
        // wavelength-high horizontal dipole is itself deep in its ground-
        // reflection lobe (about -5 dBi, versus -6 dBi for the loop), so the
        // two are within a couple of dB here. That is physical, hence the
        // small margin; the 3 dB or more deficit at useful angles is pinned
        // by antenna::tests::loop_weaker_than_dipole_at_moderate_takeoff.
        assert!(a.usable && b.usable && b.loss_db > a.loss_db + 0.5, "{} vs {}", a.loss_db, b.loss_db);
    }

    #[test]
    fn low_band_noon_much_worse_than_night() {
        let a = ep(50.0, 8.0);
        let b = ep(45.0, 14.0);
        let noon = compute(&a, &b, 3.6, &env(172, 11.0, 150.0));
        let night = compute(&a, &b, 3.6, &env(172, 0.5, 150.0));
        assert!(night.usable, "{night:?}");
        assert!(noon.loss_db > night.loss_db + 10.0, "{} vs {}", noon.loss_db, night.loss_db);
    }

    #[test]
    fn loss_always_finite_on_random_grid() {
        let mut rng = Rng::new(42);
        for i in 0..200u32 {
            let a = ep(rng.uniform() * 160.0 - 80.0, rng.uniform() * 360.0 - 180.0);
            let b = ep(rng.uniform() * 160.0 - 80.0, rng.uniform() * 360.0 - 180.0);
            let f = 1.8 + rng.uniform() * 28.0;
            let e = env(1 + (i * 7) % 365, rng.uniform() * 24.0, 70.0 + rng.uniform() * 150.0);
            let r = compute(&a, &b, f, &e);
            assert!(r.loss_db.is_finite() && r.loss_db >= 0.0, "{r:?}");
            assert!(r.muf_mhz.is_finite() && r.absorption_db.is_finite());
            assert!((0.0..=1.0).contains(&r.open_probability));
            if !r.usable {
                assert!(r.loss_db >= 200.0);
            }
        }
    }

    #[test]
    fn above_muf_is_unusable() {
        let r = compute(&ep(51.5, -0.12), &ep(40.7, -74.0), 30.0, &env(80, 2.5, 70.0));
        assert!(!r.usable);
        assert!(r.loss_db >= 200.0 && r.loss_db.is_finite());
    }

    #[test]
    fn antipodal_path_is_consistent() {
        let a = ep(0.0, 0.0);
        let b = ep(0.0, 180.0);
        let e = env(80, 12.0, 150.0);
        let r1 = compute(&a, &b, 14.0, &e);
        let r2 = compute(&b, &a, 14.0, &e);
        assert!(r1.loss_db.is_finite() && r2.loss_db.is_finite());
        let d = great_circle_km(a.pos, b.pos);
        let long = prefer_long_path(d, 14.0);
        for r in [&r1, &r2] {
            if r.usable {
                assert_eq!(r.mode == "long path", long, "{r:?}");
            }
        }
    }

    #[test]
    fn yagi_beats_dipole() {
        let rx = ep(40.7, -74.0);
        let bearing = short_path_bearing_deg(LatLon::new(51.5, -0.12), rx.pos);
        let mut dip = ep(51.5, -0.12);
        dip.antenna = Antenna {
            kind: AntennaKind::HalfWaveDipole,
            height_wavelengths: 0.5,
            azimuth_deg: bearing + 90.0,
        };
        let mut yagi = ep(51.5, -0.12);
        yagi.antenna = Antenna {
            kind: AntennaKind::Yagi3El,
            height_wavelengths: 0.5,
            azimuth_deg: bearing,
        };
        let e = env(80, 14.5, 150.0);
        let a = compute(&dip, &rx, 14.1, &e);
        let b = compute(&yagi, &rx, 14.1, &e);
        assert!(a.usable && b.usable);
        assert!(b.loss_db < a.loss_db, "{} vs {}", b.loss_db, a.loss_db);
    }

    #[test]
    fn noise_higher_on_low_band() {
        let rx = ep(48.0, 11.0);
        let e = env(80, 20.0, 100.0);
        let lo = receiver_noise_db(&rx, 3.5, Environment::Residential, &e);
        let hi = receiver_noise_db(&rx, 21.0, Environment::Residential, &e);
        assert!(lo.is_finite() && hi.is_finite());
        assert!(lo > hi, "{lo} vs {hi}");
    }
}
