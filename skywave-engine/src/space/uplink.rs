// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Satellite uplink link budget and footprint geometry.
//!
//! API SUMMARY
//! - [`footprint_radius_km`]: ground range to the edge of the visibility circle.
//! - [`mutual_visibility`]: elevations at two stations when both see the satellite.
//! - [`UplinkBudget`], [`uplink_budget`]: player-to-satellite budget (None below the horizon).
//! - [`downlink_snr_db`]: satellite-to-player SNR.
//! - [`end_to_end_snr_db`]: noise power-sum of the two legs.
//! - [`can_use`]: margin >= 0.
//! - [`best_pass_window`]: first interval both stations see the satellite.
//!
//! Public link-budget theory only: free-space path loss plus a fixed 3 dB
//! allowance for polarisation mismatch and pointing, thermal noise kTB.

use super::satellite::{look_angles, path_loss_db, Orbit};
use crate::antenna::{eirp_dbw, Antenna};

/// Earth radius used for footprint geometry (WGS-84 equatorial), km.
const R_KM: f64 = 6378.137;
/// Boltzmann constant, dBW/K/Hz.
const K_DBW: f64 = -228.6;
/// Combined polarisation mismatch and pointing loss, dB.
const POL_POINTING_LOSS_DB: f64 = 3.0;

/// Ground range in km from the subsatellite point to the edge of the area
/// where the satellite is above `min_el_deg`: R * (acos(R cos(el) / (R + h)) - el).
pub fn footprint_radius_km(alt_km: f64, min_el_deg: f64) -> f64 {
    let el = min_el_deg.to_radians();
    let x = (R_KM * el.cos() / (R_KM + alt_km)).clamp(-1.0, 1.0);
    R_KM * (x.acos() - el)
}

/// Elevations (at `a`, at `b`) when the satellite is above `min_el_deg` at
/// both stations, each given as (lat, lon) degrees.
pub fn mutual_visibility(
    o: &Orbit,
    a: (f64, f64),
    b: (f64, f64),
    unix: f64,
    min_el_deg: f64,
) -> Option<(f64, f64)> {
    let ea = look_angles(o, unix, a.0, a.1).0;
    let eb = look_angles(o, unix, b.0, b.1).0;
    if ea >= min_el_deg && eb >= min_el_deg {
        Some((ea, eb))
    } else {
        None
    }
}

/// Uplink budget terms, all in dB-based units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UplinkBudget {
    pub eirp_dbw: f64,
    pub path_loss_db: f64,
    pub rx_dbw_at_sat: f64,
    pub noise_dbw: f64,
    pub snr_db: f64,
    pub margin_db: f64,
}

/// Uplink budget from a ground station to the satellite. None when the
/// satellite is below the horizon. Antenna gain is taken at the satellite
/// elevation with azimuth offset 0 (omni types ignore it). Received power is
/// EIRP minus free-space loss minus a 3 dB polarisation and pointing loss;
/// the satellite receive antenna gain is taken as 0 dBi. Noise is kTB.
#[allow(clippy::too_many_arguments)]
pub fn uplink_budget(
    o: &Orbit,
    tx_pos: (f64, f64),
    unix: f64,
    f_up_mhz: f64,
    tx_power_w: f64,
    ant: &Antenna,
    sat_noise_temp_k: f64,
    bandwidth_hz: f64,
    required_snr_db: f64,
) -> Option<UplinkBudget> {
    let (el, _az, range) = look_angles(o, unix, tx_pos.0, tx_pos.1);
    if el < 0.0 {
        return None;
    }
    let eirp = eirp_dbw(tx_power_w, ant, el, 0.0, f_up_mhz);
    let pl = path_loss_db(range, f_up_mhz);
    let rx = eirp - pl - POL_POINTING_LOSS_DB;
    let noise = K_DBW + 10.0 * sat_noise_temp_k.max(1e-6).log10() + 10.0 * bandwidth_hz.max(1e-6).log10();
    let snr = rx - noise;
    Some(UplinkBudget {
        eirp_dbw: eirp,
        path_loss_db: pl,
        rx_dbw_at_sat: rx,
        noise_dbw: noise,
        snr_db: snr,
        margin_db: snr - required_snr_db,
    })
}

/// Downlink SNR in dB at a receiving station; None below the horizon.
/// Uses the same 3 dB polarisation and pointing allowance.
pub fn downlink_snr_db(
    o: &Orbit,
    rx_pos: (f64, f64),
    unix: f64,
    f_down_mhz: f64,
    sat_eirp_dbw: f64,
    rx_noise_dbw: f64,
) -> Option<f64> {
    let (el, _az, range) = look_angles(o, unix, rx_pos.0, rx_pos.1);
    if el < 0.0 {
        return None;
    }
    let rx = sat_eirp_dbw - path_loss_db(range, f_down_mhz) - POL_POINTING_LOSS_DB;
    Some(rx - rx_noise_dbw)
}

/// Cascaded SNR in dB: 1/snr_total = 1/snr_up + 1/snr_down (linear).
pub fn end_to_end_snr_db(up_snr_db: f64, down_snr_db: f64) -> f64 {
    let inv = 10f64.powf(-up_snr_db / 10.0) + 10f64.powf(-down_snr_db / 10.0);
    -10.0 * inv.log10()
}

/// True when the link margin is non-negative.
pub fn can_use(budget: &UplinkBudget) -> bool {
    budget.margin_db >= 0.0
}

/// First interval (10 s steps, searched over `hours`) in which the satellite
/// is above `min_el_deg` at both stations: (start, end) in Unix seconds.
pub fn best_pass_window(
    o: &Orbit,
    a: (f64, f64),
    b: (f64, f64),
    from_unix: f64,
    hours: f64,
    min_el_deg: f64,
) -> Option<(f64, f64)> {
    const STEP: f64 = 10.0;
    let steps = (hours * 3600.0 / STEP).max(0.0) as usize;
    let mut start: Option<f64> = None;
    let mut last = from_unix;
    for i in 0..=steps {
        let t = from_unix + i as f64 * STEP;
        let vis = mutual_visibility(o, a, b, t, min_el_deg).is_some();
        match (start, vis) {
            (None, true) => start = Some(t),
            (Some(s), false) => return Some((s, t)),
            _ => {}
        }
        last = t;
    }
    start.map(|s| (s, last))
}

#[cfg(test)]
mod tests {
    use super::super::satellite::{default_satellites, position};
    use super::*;
    use crate::antenna::AntennaKind;

    fn sat() -> Orbit {
        default_satellites().remove(0)
    }

    fn iso() -> Antenna {
        Antenna { kind: AntennaKind::Isotropic, height_wavelengths: 0.25, azimuth_deg: 0.0 }
    }

    #[test]
    fn footprint_formula() {
        let r0 = footprint_radius_km(420.0, 0.0);
        assert!((2200.0..2350.0).contains(&r0), "{r0}");
        let expect = R_KM * ((R_KM / (R_KM + 420.0)).acos());
        assert!((r0 - expect).abs() < 1e-9);
        let el = 10f64.to_radians();
        let expect10 = R_KM * ((R_KM * el.cos() / (R_KM + 420.0)).acos() - el);
        let r10 = footprint_radius_km(420.0, 10.0);
        assert!((r10 - expect10).abs() < 1e-9);
        assert!(r10 < r0);
    }

    #[test]
    fn antipodal_not_visible() {
        let o = sat();
        for k in 0..200 {
            let t = o.epoch_unix + k as f64 * 300.0;
            assert!(mutual_visibility(&o, (30.0, 10.0), (-30.0, -170.0), t, 0.0).is_none());
        }
    }

    /// Station under the satellite at t0, and the first later time at about 10 deg.
    fn near_and_far() -> (Orbit, (f64, f64), f64, f64) {
        let o = sat();
        let t0 = o.epoch_unix + 1000.0;
        let (lat, lon, _) = position(&o, t0);
        let mut t10 = t0;
        for i in 1..2000 {
            let t = t0 + i as f64 * 10.0;
            if look_angles(&o, t, lat, lon).0 <= 10.0 {
                t10 = t;
                break;
            }
        }
        (o, (lat, lon), t0, t10)
    }

    #[test]
    fn budget_decreases_with_distance() {
        let (o, p, t0, t10) = near_and_far();
        let e0 = look_angles(&o, t0, p.0, p.1).0;
        let e10 = look_angles(&o, t10, p.0, p.1).0;
        assert!(e0 > 80.0 && (0.0..=10.0).contains(&e10), "{e0} {e10}");
        let hi = uplink_budget(&o, p, t0, 145.9, 10.0, &iso(), 500.0, 3000.0, 10.0).unwrap();
        let lo = uplink_budget(&o, p, t10, 145.9, 10.0, &iso(), 500.0, 3000.0, 10.0).unwrap();
        assert!(hi.path_loss_db < lo.path_loss_db);
        assert!(hi.snr_db > lo.snr_db);
    }

    #[test]
    fn power_raises_snr() {
        let (o, p, t0, _) = near_and_far();
        let a = uplink_budget(&o, p, t0, 145.9, 1.0, &iso(), 500.0, 3000.0, 10.0).unwrap();
        let b = uplink_budget(&o, p, t0, 145.9, 10.0, &iso(), 500.0, 3000.0, 10.0).unwrap();
        assert!((b.snr_db - a.snr_db - 10.0).abs() < 1e-9);
        assert!((b.margin_db - a.margin_db - 10.0).abs() < 1e-9);
        assert_eq!(can_use(&b), b.margin_db >= 0.0);
    }

    #[test]
    fn below_horizon_none() {
        let o = sat();
        let (lat, lon, _) = position(&o, o.epoch_unix);
        let t = o.epoch_unix;
        assert!(uplink_budget(&o, (-lat, lon + 180.0), t, 145.9, 5.0, &iso(), 500.0, 3000.0, 10.0).is_none());
        assert!(downlink_snr_db(&o, (-lat, lon + 180.0), t, 29.45, 3.0, -150.0).is_none());
    }

    #[test]
    fn end_to_end_below_both() {
        let e = end_to_end_snr_db(30.0, 10.0);
        assert!(e < 10.0f64.min(30.0));
        assert!((e - 10.0).abs() < 0.1);
        let eq = end_to_end_snr_db(10.0, 10.0);
        assert!((eq - 6.9897).abs() < 1e-3);
    }

    #[test]
    fn window_nearby_and_antipodal() {
        let o = sat();
        let t0 = o.epoch_unix + 1000.0;
        let (lat, lon, _) = position(&o, t0);
        let a = (lat, lon);
        let b = (lat, lon + 1.0);
        let w = best_pass_window(&o, a, b, t0 - 3600.0, 48.0, 5.0).unwrap();
        assert!(w.1 > w.0);
        let anti = (-lat, lon + 180.0);
        assert!(best_pass_window(&o, a, anti, t0, 48.0, 0.0).is_none());
    }
}
