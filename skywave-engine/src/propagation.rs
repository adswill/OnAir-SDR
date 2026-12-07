// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Level 0 propagation: how much weaker a signal gets between two places.
//!
//! Pieces: free-space loss, a simple D-layer absorption, a one-layer F2 MUF
//! check (secant law on a curved Earth), and a stand-in for the ground wave on
//! short paths. Ground wave after ITU-R P.368 and a P.533-style monthly median
//! calculation come in later levels.

use crate::geo::{great_circle_km, midpoint, LatLon};
use crate::ionosphere::{
    fof2_mhz, leg_length_km, secant_phi, sfi_to_ssn, D_HEIGHT_KM, F2_HEIGHT_KM, MAX_HOP_KM,
};
use crate::solar::{cos_zenith, SimTime};

/// Paths shorter than this use the ground-wave stand-in, km.
pub const GROUND_WAVE_MAX_KM: f64 = 100.0;

#[derive(Clone, Copy, Debug)]
pub struct Conditions {
    /// 10.7 cm solar flux index.
    pub sfi: f64,
    pub time: SimTime,
}

#[derive(Clone, Copy, Debug)]
pub struct PathResult {
    pub distance_km: f64,
    /// 0 means ground wave.
    pub hops: u32,
    /// Maximum usable frequency of the path in MHz (infinite for ground wave).
    pub muf_mhz: f64,
    pub loss_db: f64,
    pub usable: bool,
}

/// Free-space path loss in dB: 32.45 + 20 log10(d_km) + 20 log10(f_MHz).
pub fn fspl_db(distance_km: f64, f_mhz: f64) -> f64 {
    32.45 + 20.0 * distance_km.log10() + 20.0 * f_mhz.log10()
}

/// Absorption in dB for one pass through the D layer.
///
/// Shape follows the classic form I / ((f + fL)^1.98 + 10.2) with a day factor
/// cos(zenith)^1.3, a sunspot term, and the secant of the incidence angle.
/// Level 0: coefficients are placeholders to be checked against P.533.
pub fn d_layer_absorption_db(f_mhz: f64, ssn: f64, cos_zen: f64, sec_phi_d: f64) -> f64 {
    let day = cos_zen.max(0.0).powf(1.3);
    let i = (1.0 + 0.0037 * ssn) * day;
    677.2 * i * sec_phi_d / ((f_mhz + 1.0).powf(1.98) + 10.2)
}

/// Total loss between a transmitter and a receiver at one frequency.
pub fn path(tx: LatLon, rx: LatLon, f_mhz: f64, cond: Conditions) -> PathResult {
    let d = great_circle_km(tx, rx);
    if d < GROUND_WAVE_MAX_KM {
        // Stand-in for the ground wave: free space plus 6 dB.
        return PathResult {
            distance_km: d,
            hops: 0,
            muf_mhz: f64::INFINITY,
            loss_db: fspl_db(d.max(1.0), f_mhz) + 6.0,
            usable: true,
        };
    }

    let hops = (d / MAX_HOP_KM).ceil().max(1.0) as u32;
    let hop_km = d / hops as f64;
    let mid = midpoint(tx, rx);
    let cz = cos_zenith(mid, cond.time);
    let ssn = sfi_to_ssn(cond.sfi);

    let muf = fof2_mhz(cond.sfi, cz) * secant_phi(hop_km, F2_HEIGHT_KM);

    let sky_len = hops as f64 * 2.0 * leg_length_km(hop_km, F2_HEIGHT_KM);
    let absorb = hops as f64
        * d_layer_absorption_db(f_mhz, ssn, cz, secant_phi(hop_km, D_HEIGHT_KM));
    let ground_reflections = 2.0 * (hops as f64 - 1.0);

    let mut loss = fspl_db(sky_len, f_mhz) + absorb + ground_reflections;
    let usable = f_mhz <= muf;
    if !usable {
        // Above the MUF the wave goes through the layer: add a steep penalty.
        loss += 20.0 + 100.0 * (f_mhz / muf - 1.0);
    }

    PathResult {
        distance_km: d,
        hops,
        muf_mhz: muf,
        loss_db: loss,
        usable,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn london() -> LatLon {
        LatLon::new(51.5074, -0.1278)
    }
    fn new_york() -> LatLon {
        LatLon::new(40.7128, -74.0060)
    }

    #[test]
    fn free_space_loss_reference_values() {
        // 1 km at 1 MHz: 32.45 dB by definition of the constant.
        assert!((fspl_db(1.0, 1.0) - 32.45).abs() < 1e-9);
        // 100 km at 100 MHz: 32.45 + 40 + 40 = 112.45 dB.
        assert!((fspl_db(100.0, 100.0) - 112.45).abs() < 1e-9);
        // Doubling distance adds 6.02 dB.
        assert!((fspl_db(200.0, 10.0) - fspl_db(100.0, 10.0) - 6.0206).abs() < 1e-3);
    }

    #[test]
    fn absorption_is_zero_at_night_and_larger_on_lower_bands() {
        assert_eq!(d_layer_absorption_db(7.0, 100.0, -0.5, 1.5), 0.0);
        let a80 = d_layer_absorption_db(3.5, 100.0, 1.0, 1.5);
        let a40 = d_layer_absorption_db(7.0, 100.0, 1.0, 1.5);
        let a20 = d_layer_absorption_db(14.0, 100.0, 1.0, 1.5);
        assert!(a80 > a40 && a40 > a20 && a20 > 0.0);
    }

    #[test]
    fn short_path_uses_ground_wave() {
        let a = LatLon::new(50.0, 10.0);
        let b = LatLon::new(50.3, 10.0); // about 33 km
        let c = Conditions {
            sfi: 120.0,
            time: SimTime::new(80, 12.0),
        };
        let p = path(a, b, 7.0, c);
        assert_eq!(p.hops, 0);
        assert!(p.usable);
        assert!(p.muf_mhz.is_infinite());
    }

    #[test]
    fn hop_count_follows_distance() {
        let c = Conditions {
            sfi: 120.0,
            time: SimTime::new(80, 12.0),
        };
        // London to New York is about 5570 km: two hops of at most 4000 km.
        assert_eq!(path(london(), new_york(), 14.0, c).hops, 2);
        // About 1500 km: one hop.
        let p = path(london(), LatLon::new(41.9, 12.5), 14.0, c);
        assert_eq!(p.hops, 1);
    }

    #[test]
    fn twenty_metres_open_by_day_closed_by_night_at_low_flux() {
        // Midpoint of London-New York is near 52N 37W: local noon there is ~14:30 UTC.
        let day = Conditions {
            sfi: 150.0,
            time: SimTime::new(80, 14.5),
        };
        let p = path(london(), new_york(), 14.1, day);
        assert!(p.usable, "MUF {} MHz", p.muf_mhz);

        // At 02:30 UTC the midpoint is in the dark and flux is at its lowest.
        let night = Conditions {
            sfi: 70.0,
            time: SimTime::new(80, 2.5),
        };
        let q = path(london(), new_york(), 14.1, night);
        assert!(!q.usable, "MUF {} MHz", q.muf_mhz);
        assert!(q.loss_db > p.loss_db + 20.0);
    }

    #[test]
    fn eighty_metres_works_at_night_but_is_eaten_by_day() {
        let day = Conditions {
            sfi: 120.0,
            time: SimTime::new(80, 14.5),
        };
        let night = Conditions {
            sfi: 120.0,
            time: SimTime::new(80, 2.5),
        };
        let a = LatLon::new(48.0, 11.0);
        let b = LatLon::new(52.0, 21.0); // about 800 km
        let d = path(a, b, 3.6, day);
        let n = path(a, b, 3.6, night);
        assert!(n.usable);
        assert!(d.loss_db > n.loss_db + 10.0);
    }

    #[test]
    fn loss_grows_with_distance_when_usable() {
        let c = Conditions {
            sfi: 150.0,
            time: SimTime::new(80, 12.0),
        };
        let a = LatLon::new(0.0, 0.0);
        let near = path(a, LatLon::new(0.0, 15.0), 10.0, c); // ~1670 km
        let far = path(a, LatLon::new(0.0, 30.0), 10.0, c); // ~3340 km
        assert!(near.usable && far.usable);
        assert!(far.loss_db > near.loss_db);
    }
}
