// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A small VOACAP-style propagation planner built on our own path model.
//!
//! - [`Planner::new`]`(sfi, ssn, (month, day_of_year))`: fixes the solar and
//!   seasonal conditions (the second tuple element is the day of year).
//! - [`Planner::muf_curve`]: 24 h of MUF, FOT (0.85 MUF) and a LUF estimate
//!   ([`MufPoint`]) for a path, evaluated by the path model.
//! - [`Planner::reliability_grid`]: 24 hourly rows by band columns of the
//!   probability (0..1) that the circuit is open and meets the mode's SNR.
//! - [`Planner::best_band_now`]: the most reliable band at one UTC hour.
//! - [`Planner::opening_windows`]: hours where a 24-value row is open,
//!   wrapping midnight (a window with end < start crosses 00 UTC).
//! - [`Planner::coverage_map`]: probability grid around the world from one
//!   transmitter (row-major from the south pole, west to east).
//! - [`Planner::describe`]: plain-words summary of when bands open.
//! - [`Planner::muf_world_map`]: F2 MUF for a 3000 km path at every cell.
//! - [`ModeKind`]: CW (0 dB), SSB (10 dB), FT8 (-17 dB) in 2500 Hz.

use crate::ai::hearing::{copy_probability, copy_threshold_db, Mode};
use crate::antenna::Antenna;
use crate::geo::{great_circle_km, midpoint, LatLon};
use crate::noise::Environment;
use crate::path_model::{compute, receiver_noise_db, Endpoint, Env};
use crate::real::reliability::{fot_mhz, luf_mhz, probability_open};
use crate::solar::{cos_zenith, SimTime};
use crate::spaceweather::SpaceWeather;

/// Default size of a coverage or MUF map cell, degrees.
pub const DEFAULT_STEP_DEG: f64 = 10.0;

/// Frequency used to probe the MUF of a path, MHz.
const MUF_PROBE_MHZ: f64 = 14.0;

/// Operating mode, with the SNR (dB in 2500 Hz) a circuit needs for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeKind {
    Cw,
    Ssb,
    Ft8,
}

impl ModeKind {
    /// Required SNR in 2500 Hz, dB.
    pub fn required_snr_db(self) -> f64 {
        match self {
            ModeKind::Cw => 0.0,
            ModeKind::Ssb => 10.0,
            ModeKind::Ft8 => -17.0,
        }
    }

    fn hearing(self) -> Mode {
        match self {
            ModeKind::Cw => Mode::Cw,
            ModeKind::Ssb => Mode::Ssb,
            ModeKind::Ft8 => Mode::Ft8,
        }
    }

    /// Probability of copying at `snr_db` (2500 Hz): the hearing model's
    /// logistic, re-centred on the required SNR.
    fn p_copy(self, snr_db: f64) -> f64 {
        let m = self.hearing();
        let shift = self.required_snr_db() - copy_threshold_db(m);
        copy_probability(m, snr_db - shift)
    }
}

/// One point of a MUF curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MufPoint {
    pub utc_hours: f64,
    pub muf_mhz: f64,
    /// Frequency of optimum traffic, 0.85 MUF.
    pub fot_mhz: f64,
    /// Lowest usable frequency for a 100 W dipole at 10 dB SNR; `None` when
    /// no frequency below the FOT works.
    pub luf_mhz: Option<f64>,
}

/// Propagation planner for one set of solar conditions and one day.
#[derive(Clone, Debug)]
pub struct Planner {
    sfi: f64,
    ssn: f64,
    month: u32,
    doy: u32,
}

fn fin(v: f64, fallback: f64) -> f64 {
    if v.is_finite() {
        v
    } else {
        fallback
    }
}

fn ep(pos: LatLon, power_w: f64, antenna: Antenna) -> Endpoint {
    Endpoint { pos, power_w: power_w.max(1e-3), antenna, site: None }
}

fn band_label(mhz: f64) -> String {
    let table: [(f64, &str); 11] = [
        (1.9, "160 m"),
        (3.6, "80 m"),
        (5.35, "60 m"),
        (7.1, "40 m"),
        (10.12, "30 m"),
        (14.1, "20 m"),
        (18.1, "17 m"),
        (21.2, "15 m"),
        (24.9, "12 m"),
        (28.5, "10 m"),
        (50.1, "6 m"),
    ];
    let mut best = ("", f64::MAX);
    for (f, n) in table {
        let d = (mhz / f).ln().abs();
        if d < best.1 {
            best = (n, d);
        }
    }
    if best.1 < 0.12 {
        best.0.to_string()
    } else {
        format!("{mhz:.1} MHz")
    }
}

fn hhmm(hours: f32) -> String {
    let total = ((hours as f64).rem_euclid(24.0) * 60.0).round() as u32 % (24 * 60);
    format!("{:02}:{:02}", total / 60, total % 60)
}

/// (rows, columns, effective lat step, effective lon step) for a world grid.
fn grid_dims(lat_step: f64, lon_step: f64) -> (usize, usize, f64, f64) {
    let ls = if lat_step.is_finite() && lat_step >= 1.0 { lat_step.min(180.0) } else { DEFAULT_STEP_DEG };
    let os = if lon_step.is_finite() && lon_step >= 1.0 { lon_step.min(360.0) } else { DEFAULT_STEP_DEG };
    let nlat = (180.0 / ls).round().max(1.0);
    let nlon = (360.0 / os).round().max(1.0);
    (nlat as usize, nlon as usize, 180.0 / nlat, 360.0 / nlon)
}

impl Planner {
    /// `month_day` is `(month, day_of_year)`; the day of year drives the model.
    pub fn new(sfi: f64, ssn: f64, month_day: (u32, u32)) -> Planner {
        Planner {
            sfi: fin(sfi, 100.0).clamp(60.0, 400.0),
            ssn: fin(ssn, 50.0).max(0.0),
            month: month_day.0,
            doy: month_day.1.clamp(1, 366),
        }
    }

    /// Smoothed sunspot number this planner was built with.
    pub fn ssn(&self) -> f64 {
        self.ssn
    }

    /// Month this planner was built with (informational).
    pub fn month(&self) -> u32 {
        self.month
    }

    fn env(&self, utc_hours: f64) -> Env {
        Env {
            time: SimTime::new(self.doy, utc_hours.rem_euclid(24.0)),
            sfi: self.sfi,
            k_index: 2.0,
            space: SpaceWeather { sfi: self.sfi, ..SpaceWeather::default() },
            seed: 1,
            unix_secs: 0.0,
        }
    }

    /// SNR in 2500 Hz, path MUF and whether the path is ground wave.
    fn link(&self, tx: &Endpoint, rx: &Endpoint, f_mhz: f64, env: &Env) -> (f64, f64, bool) {
        let out = compute(tx, rx, f_mhz, env);
        let fam = receiver_noise_db(rx, f_mhz, Environment::Residential, env);
        let noise_dbm = -174.0 + 10.0 * 2500.0_f64.log10() + fam;
        let p_dbm = 10.0 * tx.power_w.log10() + 30.0;
        let snr = fin(p_dbm - out.loss_db - noise_dbm, -99.0);
        (snr, out.muf_mhz, out.mode == "ground")
    }

    /// Probability the circuit is open and meets the mode's SNR.
    fn circuit_p(&self, tx: &Endpoint, rx: &Endpoint, f_mhz: f64, mode: ModeKind, utc: f64) -> f32 {
        let env = self.env(utc);
        let (snr, muf, ground) = self.link(tx, rx, f_mhz, &env);
        let p_open = if ground {
            1.0
        } else {
            let mid = midpoint(tx.pos, rx.pos);
            probability_open(f_mhz, muf, mid.lat_deg, utc)
        };
        fin(p_open * mode.p_copy(snr), 0.0).clamp(0.0, 1.0) as f32
    }

    /// 24 hours of MUF, FOT and LUF at `step_minutes` spacing (at least 1).
    pub fn muf_curve(&self, a: LatLon, b: LatLon, step_minutes: u32) -> Vec<MufPoint> {
        let step = step_minutes.clamp(1, 24 * 60);
        let tx = ep(a, 100.0, Antenna::default());
        let rx = ep(b, 100.0, Antenna::default());
        let n = (24u32 * 60).div_ceil(step);
        (0..n)
            .map(|i| {
                let utc = (i * step) as f64 / 60.0;
                let env = self.env(utc);
                let muf = fin(compute(&tx, &rx, MUF_PROBE_MHZ, &env).muf_mhz, 0.0).max(0.0);
                let fot = fot_mhz(muf);
                let luf = if fot > 1.8 {
                    let snr_at = |f: f64| {
                        if !compute(&tx, &rx, f, &env).usable {
                            return -99.0;
                        }
                        self.link(&tx, &rx, f, &env).0
                    };
                    luf_mhz(ModeKind::Ssb.required_snr_db(), &snr_at, 1.8, fot)
                } else {
                    None
                };
                MufPoint { utc_hours: utc, muf_mhz: muf, fot_mhz: fot, luf_mhz: luf }
            })
            .collect()
    }

    /// 24 rows (UTC hour 0..23) by `bands_mhz.len()` columns of reliability.
    #[allow(clippy::too_many_arguments)]
    pub fn reliability_grid(
        &self,
        a: LatLon,
        b: LatLon,
        bands_mhz: &[f64],
        mode: ModeKind,
        power_w: f64,
        antenna_a: Antenna,
        antenna_b: Antenna,
    ) -> Vec<Vec<f32>> {
        let tx = ep(a, power_w, antenna_a);
        let rx = ep(b, power_w, antenna_b);
        (0..24)
            .map(|h| bands_mhz.iter().map(|&f| self.circuit_p(&tx, &rx, f, mode, h as f64)).collect())
            .collect()
    }

    /// Most reliable band at `utc_hours` among `bands_mhz`, if any is above 1%.
    #[allow(clippy::too_many_arguments)]
    pub fn best_band_now(
        &self,
        a: LatLon,
        b: LatLon,
        utc_hours: f64,
        bands_mhz: &[f64],
        mode: ModeKind,
        power_w: f64,
        antenna_a: Antenna,
        antenna_b: Antenna,
    ) -> Option<(f64, f32)> {
        let tx = ep(a, power_w, antenna_a);
        let rx = ep(b, power_w, antenna_b);
        let mut best: Option<(f64, f32)> = None;
        for &f in bands_mhz {
            let p = self.circuit_p(&tx, &rx, f, mode, utc_hours);
            if p > 0.01 && best.map_or(true, |(_, bp)| p > bp) {
                best = Some((f, p));
            }
        }
        best
    }

    /// Windows `(start_h, end_h)` where `grid_row` (evenly spaced over 24 h,
    /// value `i` covering `[i, i+1)` hours when 24 long) is at or above
    /// `threshold`. A window crossing midnight has `end < start`; an
    /// all-day opening is `(0, 24)`.
    pub fn opening_windows(&self, grid_row: &[f32], threshold: f32) -> Vec<(f32, f32)> {
        let n = grid_row.len();
        if n == 0 {
            return Vec::new();
        }
        let open: Vec<bool> = grid_row.iter().map(|&p| p >= threshold).collect();
        if open.iter().all(|&o| o) {
            return vec![(0.0, 24.0)];
        }
        let scale = 24.0 / n as f32;
        let mut out = Vec::new();
        for i in 0..n {
            let prev = open[(i + n - 1) % n];
            if open[i] && !prev {
                let mut j = i;
                while open[(j + 1) % n] {
                    j += 1;
                }
                let end = ((j + 1) % n) as f32 * scale;
                out.push((i as f32 * scale, end));
            }
        }
        out
    }

    /// Reliability from `tx` to every cell centre at `f_mhz`, 100 W dipoles
    /// at both ends, CW. Row-major from the south pole, west to east.
    pub fn coverage_map(&self, tx: LatLon, f_mhz: f64, utc_hours: f64, lat_step: f64, lon_step: f64) -> Vec<f32> {
        let (nlat, nlon, lat_step, lon_step) = grid_dims(lat_step, lon_step);
        let t = ep(tx, 100.0, Antenna::default());
        let mut out = Vec::with_capacity(nlat * nlon);
        for i in 0..nlat {
            let lat = -90.0 + lat_step * (i as f64 + 0.5);
            for j in 0..nlon {
                let lon = -180.0 + lon_step * (j as f64 + 0.5);
                let r = ep(LatLon::new(lat, lon), 100.0, Antenna::default());
                out.push(self.circuit_p(&t, &r, f_mhz, ModeKind::Cw, utc_hours));
            }
        }
        out
    }

    /// F2 MUF (MHz) for a 3000 km path centred on each cell, same layout as
    /// [`Planner::coverage_map`].
    pub fn muf_world_map(&self, utc_hours: f64, step_deg: f64) -> Vec<f32> {
        let (nlat, nlon, lat_step, lon_step) = grid_dims(step_deg, step_deg);
        let t = SimTime::new(self.doy, utc_hours.rem_euclid(24.0));
        let mut out = Vec::with_capacity(nlat * nlon);
        for i in 0..nlat {
            let lat = -90.0 + lat_step * (i as f64 + 0.5);
            for j in 0..nlon {
                let lon = -180.0 + lon_step * (j as f64 + 0.5);
                let fo = crate::iri_lite::fof2_mhz(lat, lon, self.doy, t.utc_hours, self.sfi);
                let cz = cos_zenith(LatLon::new(lat, lon), t);
                let hm = crate::iri_lite::hmf2_km(t.utc_hours, self.sfi, cz);
                let muf = fo * crate::ionosphere::secant_phi(3000.0, hm);
                out.push(fin(muf, 0.0).max(0.0) as f32);
            }
        }
        out
    }

    /// Plain-words summary of when each band is open on the circuit.
    #[allow(clippy::too_many_arguments)]
    pub fn describe(
        &self,
        a: LatLon,
        b: LatLon,
        bands_mhz: &[f64],
        mode: ModeKind,
        power_w: f64,
        antenna_a: Antenna,
        antenna_b: Antenna,
    ) -> String {
        let grid = self.reliability_grid(a, b, bands_mhz, mode, power_w, antenna_a, antenna_b);
        let km = great_circle_km(a, b);
        let mid_lon = midpoint(a, b).lon_deg;
        let mut parts = Vec::new();
        for (c, &f) in bands_mhz.iter().enumerate() {
            let row: Vec<f32> = grid.iter().map(|r| r[c]).collect();
            let peak = row.iter().cloned().fold(0.0_f32, f32::max);
            let name = band_label(f);
            if peak < 0.3 {
                parts.push(format!("{name} stays closed"));
                continue;
            }
            let thr = (peak * 0.5).max(0.3);
            let wins = self.opening_windows(&row, thr);
            let peak_h = row
                .iter()
                .enumerate()
                .fold((0usize, -1.0_f32), |m, (i, &p)| if p > m.1 { (i, p) } else { m })
                .0 as f32;
            let local = (peak_h as f64 + mid_lon / 15.0).rem_euclid(24.0);
            let night = !(6.0..20.0).contains(&local);
            let mut s = match wins.first() {
                Some(&(s, e)) if s == 0.0 && e == 24.0 => {
                    format!("{name} is open all day, peaking near {} UTC", hhmm(peak_h))
                }
                Some(&(s, e)) => {
                    format!("{name} opens at {} UTC, peaks near {}, closes about {}", hhmm(s), hhmm(peak_h), hhmm(e))
                }
                None => format!("{name} is marginal"),
            };
            if night {
                s.push_str(&format!(" ({name} is the night band)"));
            }
            parts.push(s);
        }
        format!("Path of {km:.0} km at SFI {:.0}: {}", self.sfi, parts.join("; "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BANDS: [f64; 4] = [3.6, 7.1, 14.1, 21.2];

    fn london() -> LatLon {
        LatLon::new(51.5, -0.12)
    }
    fn nyc() -> LatLon {
        LatLon::new(40.7, -74.0)
    }
    fn grid(p: &Planner, a: LatLon, b: LatLon, bands: &[f64], m: ModeKind) -> Vec<Vec<f32>> {
        p.reliability_grid(a, b, bands, m, 100.0, Antenna::default(), Antenna::default())
    }

    #[test]
    fn twenty_metres_day_beats_night() {
        let p = Planner::new(150.0, 100.0, (3, 80));
        let g = grid(&p, london(), nyc(), &[14.1], ModeKind::Cw);
        assert!(g[14][0] > g[3][0], "{} vs {}", g[14][0], g[3][0]);
    }

    #[test]
    fn eighty_metres_night_beats_noon() {
        let p = Planner::new(150.0, 100.0, (6, 172));
        let a = LatLon::new(50.0, 8.0);
        let b = LatLon::new(45.0, 14.0);
        let g = grid(&p, a, b, &[3.6], ModeKind::Cw);
        assert!(g[1][0] > g[11][0], "{} vs {}", g[1][0], g[11][0]);
    }

    #[test]
    fn ft8_ge_cw_ge_ssb() {
        let p = Planner::new(120.0, 70.0, (3, 80));
        let f = grid(&p, london(), nyc(), &BANDS, ModeKind::Ft8);
        let c = grid(&p, london(), nyc(), &BANDS, ModeKind::Cw);
        let s = grid(&p, london(), nyc(), &BANDS, ModeKind::Ssb);
        for h in 0..24 {
            for b in 0..BANDS.len() {
                assert!(
                    f[h][b] + 1e-4 >= c[h][b] && c[h][b] + 1e-4 >= s[h][b],
                    "h{h} b{b}: {} {} {}",
                    f[h][b],
                    c[h][b],
                    s[h][b]
                );
            }
        }
    }

    #[test]
    fn windows_wrap_midnight() {
        let p = Planner::new(100.0, 50.0, (1, 1));
        let mut row = vec![0.0_f32; 24];
        for h in [22, 23, 0, 1] {
            row[h] = 0.9;
        }
        assert_eq!(p.opening_windows(&row, 0.5), vec![(22.0, 2.0)]);
        assert_eq!(p.opening_windows(&[1.0; 24], 0.5), vec![(0.0, 24.0)]);
        assert!(p.opening_windows(&[0.0; 24], 0.5).is_empty());
    }

    #[test]
    fn grid_dimensions() {
        let p = Planner::new(100.0, 50.0, (3, 80));
        let g = grid(&p, london(), nyc(), &BANDS, ModeKind::Cw);
        assert_eq!(g.len(), 24);
        assert!(g.iter().all(|r| r.len() == 4));
        assert!(g.iter().flatten().all(|v| (0.0..=1.0).contains(v)));
        assert_eq!(p.muf_curve(london(), nyc(), 60).len(), 24);
        assert_eq!(p.coverage_map(london(), 14.1, 12.0, 10.0, 10.0).len(), 18 * 36);
        assert_eq!(p.muf_world_map(12.0, 10.0).len(), 18 * 36);
    }

    #[test]
    fn describe_mentions_band() {
        let p = Planner::new(150.0, 100.0, (3, 80));
        let s = p.describe(london(), nyc(), &BANDS, ModeKind::Cw, 100.0, Antenna::default(), Antenna::default());
        assert!(s.contains("20 m"), "{s}");
    }

    #[test]
    fn coverage_best_within_one_hop_of_transmitter() {
        // 20 m at noon: a nearby station only has the ground wave, so a single F2 hop of 1000 km or more may well beat
        // it. The best cell on the globe must still be within one hop (4000 km), and the nearby one must be usable.
        let p = Planner::new(150.0, 100.0, (3, 80));
        let tx = LatLon::new(5.3, 5.3);
        let m = p.coverage_map(tx, 14.1, 12.0, 10.0, 10.0);
        let near = m[9 * 36 + 18];
        let max = m.iter().cloned().fold(0.0_f32, f32::max);
        let one_hop = m
            .iter()
            .enumerate()
            .filter(|(i, _)| {
                let cell = LatLon::new(-85.0 + 10.0 * (i / 36) as f64, -175.0 + 10.0 * (i % 36) as f64);
                great_circle_km(tx, cell) <= 4000.0
            })
            .map(|(_, v)| *v)
            .fold(0.0_f32, f32::max);
        assert!(near > 0.5, "near {near}");
        assert!(one_hop >= max - 1e-6, "best within one hop {one_hop}, best anywhere {max}");
    }

    #[test]
    fn deterministic() {
        let p = Planner::new(150.0, 100.0, (3, 80));
        let a = grid(&p, london(), nyc(), &BANDS, ModeKind::Ssb);
        let b = grid(&p, london(), nyc(), &BANDS, ModeKind::Ssb);
        assert_eq!(a, b);
        assert_eq!(p.muf_curve(london(), nyc(), 120), p.muf_curve(london(), nyc(), 120));
    }
}
