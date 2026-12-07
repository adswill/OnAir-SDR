// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! * [`PathFacts`]: summary of a propagation path (hops, distance, f/MUF,
//!   geomagnetic latitude, K index, night flag, ground-wave flag, mode
//!   strength spread in dB).
//! * [`profile_for`]: picks a [`crate::fading::Profile`] (delay and Doppler
//!   spread) from those facts instead of always using MODERATE.
//! * [`doppler_shift_hz`]: bulk Doppler shift from a moving ionospheric layer.
//! * [`tod_drift_hz`]: slow time-of-day Doppler drift around the terminators.
//!
//! Rules follow public HF channel descriptions (ITU-R F.1487 / F.520):
//! multipath spread is a fraction of a millisecond to a few milliseconds,
//! Doppler spread ranges from hundredths of a hertz (quiet mid-latitude) to
//! several hertz (polar flutter).
//!
//! Rules applied in `profile_for` (skywave):
//! 1. Single hop, mid-latitude day: 0.5 ms, 0.2 Hz (mid of 0.3..0.7 ms and
//!    0.1..0.3 Hz).
//! 2. f/MUF > 0.9: a second mode is near cut-off, +0.5 ms.
//! 3. Night or equatorial (|geomag lat| < 20 deg) spread-F: Doppler at least 1 Hz.
//! 4. High latitude (|geomag lat| > 60 deg) with K >= 3 (flutter): delay rises
//!    towards 3 ms and Doppler to 2..10 Hz, growing with K.
//! 5. Each extra hop adds 0.6 ms and 20% more Doppler.
//! 6. Mode spread under 6 dB means two near-equal modes: delay at least
//!    1..2 ms (about 1 ms per 300 km of path difference); otherwise a
//!    dominant mode shrinks the delay (down to half).
//! 7. Clamp to delay 0.05..7 ms, Doppler 0.01..30 Hz.
//!
//! Ground wave is a single stable path: 0.01 ms and 0.05 Hz, returned as is
//! (below the skywave delay clamp, since there is no real multipath).

use crate::fading::Profile;

/// Speed of light in m/s.
const C_M_S: f64 = 299_792_458.0;

/// Facts about one propagation path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathFacts {
    pub hops: u32,
    pub dist_km: f64,
    pub f_over_muf: f64,
    pub geomag_lat_deg: f64,
    pub k_index: f64,
    pub night: bool,
    pub ground_wave: bool,
    pub mode_spread_db: f64,
}

/// Choose a fading profile for a path using the rules in the module docs.
pub fn profile_for(p: &PathFacts) -> Profile {
    if p.ground_wave {
        return Profile {
            delay_ms: 0.01,
            doppler_spread_hz: 0.05,
        };
    }

    let mut delay: f64 = 0.5;
    let mut doppler: f64 = 0.2;

    if p.f_over_muf > 0.9 {
        delay += 0.5;
    }

    let lat = p.geomag_lat_deg.abs();
    if p.night || lat < 20.0 {
        doppler = doppler.max(1.0);
    }

    if lat > 60.0 && p.k_index >= 3.0 {
        let k = (p.k_index - 3.0).clamp(0.0, 6.0);
        delay = delay.max((1.5 + 0.4 * k).min(3.0));
        doppler = doppler.max((2.0 + 2.0 * k).min(10.0));
    }

    let extra = p.hops.saturating_sub(1);
    delay += 0.6 * extra as f64;
    doppler *= 1.2_f64.powi(extra.min(60) as i32);

    if p.mode_spread_db < 6.0 {
        let s = p.mode_spread_db.max(0.0);
        delay = delay.max(1.0 + (6.0 - s) / 6.0);
    } else {
        delay *= 0.5 + 0.5 * ((20.0 - p.mode_spread_db) / 14.0).clamp(0.0, 1.0);
    }

    Profile {
        delay_ms: delay.clamp(0.05, 7.0),
        doppler_spread_hz: doppler.clamp(0.01, 30.0),
    }
}

/// Doppler shift in Hz from an ionospheric layer moving vertically.
///
/// `shift = 2 f v cos(zenith) / c`, where the factor 2 is the two-way path
/// change, `zenith = 90 deg - elevation` is the angle of the ray from the
/// vertical, `v` is the layer vertical speed in m/s (typically a few m/s) and
/// `f_mhz` is the frequency in MHz. A rising layer (v > 0) gives a negative
/// shift by convention of the caller; this function returns the magnitude
/// sign of `v`.
pub fn doppler_shift_hz(f_mhz: f64, layer_velocity_m_s: f64, elevation_deg: f64) -> f64 {
    let zenith = (90.0 - elevation_deg).to_radians();
    2.0 * f_mhz * 1e6 * layer_velocity_m_s * zenith.cos() / C_M_S
}

/// Slow diurnal Doppler drift in Hz.
///
/// Local solar time is `utc_hours + lon_deg / 15`. The drift follows
/// `0.3 Hz * (f / 14 MHz) * sin(pi * lt / 12)`: positive near local sunrise
/// (layer descending as ionisation builds up), negative near sunset (layer
/// rising), zero at local noon and local midnight, antisymmetric about noon.
pub fn tod_drift_hz(f_mhz: f64, utc_hours: f64, lon_deg: f64) -> f64 {
    let lt = (utc_hours + lon_deg / 15.0).rem_euclid(24.0);
    0.3 * (f_mhz / 14.0) * (std::f64::consts::PI * lt / 12.0).sin()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base() -> PathFacts {
        PathFacts {
            hops: 1,
            dist_km: 2000.0,
            f_over_muf: 0.7,
            geomag_lat_deg: 40.0,
            k_index: 1.0,
            night: false,
            ground_wave: false,
            mode_spread_db: 12.0,
        }
    }

    #[test]
    fn monotone_in_hops() {
        let mut prev = profile_for(&PathFacts { hops: 1, ..base() });
        for h in 2..8 {
            let q = profile_for(&PathFacts { hops: h, ..base() });
            assert!(q.delay_ms > prev.delay_ms);
            assert!(q.doppler_spread_hz > prev.doppler_spread_hz);
            prev = q;
        }
    }

    #[test]
    fn ground_wave_is_smallest() {
        let g = profile_for(&PathFacts {
            ground_wave: true,
            ..base()
        });
        let s = profile_for(&base());
        assert!(g.delay_ms < s.delay_ms);
        assert!(g.doppler_spread_hz < s.doppler_spread_hz);
        assert_eq!(g.delay_ms, 0.01);
        assert_eq!(g.doppler_spread_hz, 0.05);
    }

    #[test]
    fn polar_disturbed_flutter() {
        let p = profile_for(&PathFacts {
            geomag_lat_deg: 70.0,
            k_index: 5.0,
            ..base()
        });
        assert!(p.doppler_spread_hz > 2.0);
        assert!(p.delay_ms <= 3.0 + 1e-9);
    }

    #[test]
    fn clamps_respected() {
        let p = profile_for(&PathFacts {
            hops: 1000,
            k_index: 9.0,
            geomag_lat_deg: 80.0,
            night: true,
            f_over_muf: 0.95,
            mode_spread_db: 0.0,
            ..base()
        });
        assert!(p.delay_ms <= 7.0 && p.doppler_spread_hz <= 30.0);
        let q = profile_for(&PathFacts {
            mode_spread_db: 40.0,
            ..base()
        });
        assert!(q.delay_ms >= 0.05 && q.doppler_spread_hz >= 0.01);
    }

    #[test]
    fn equal_modes_and_near_muf_raise_delay() {
        let calm = profile_for(&base());
        let equal = profile_for(&PathFacts {
            mode_spread_db: 2.0,
            ..base()
        });
        assert!(equal.delay_ms >= 1.0 && equal.delay_ms <= 2.0);
        assert!(equal.delay_ms > calm.delay_ms);
        let near = profile_for(&PathFacts {
            f_over_muf: 0.95,
            ..base()
        });
        assert!(near.delay_ms > calm.delay_ms);
    }

    #[test]
    fn night_raises_doppler() {
        let n = profile_for(&PathFacts {
            night: true,
            ..base()
        });
        assert!(n.doppler_spread_hz >= 0.5 && n.doppler_spread_hz <= 1.5);
    }

    #[test]
    fn doppler_shift_scales_with_frequency() {
        let a = doppler_shift_hz(7.0, 3.0, 90.0);
        let b = doppler_shift_hz(14.0, 3.0, 90.0);
        assert!((b - 2.0 * a).abs() < 1e-12);
        assert!((b - 0.28).abs() < 0.01);
        assert!(doppler_shift_hz(14.0, 3.0, 10.0) < b);
    }

    #[test]
    fn tod_drift_antisymmetric_and_zero_at_noon() {
        assert!(tod_drift_hz(14.0, 12.0, 0.0).abs() < 1e-12);
        assert!(tod_drift_hz(14.0, 0.0, 0.0).abs() < 1e-12);
        for x in [1.0, 3.5, 6.0, 9.0] {
            let a = tod_drift_hz(14.0, 12.0 + x, 0.0);
            let b = tod_drift_hz(14.0, 12.0 - x, 0.0);
            assert!((a + b).abs() < 1e-12);
        }
        assert!((tod_drift_hz(14.0, 6.0, 0.0) - 0.3).abs() < 1e-12);
        // Longitude shifts local time: 90 E at 06 UTC is local noon.
        assert!(tod_drift_hz(14.0, 6.0, 90.0).abs() < 1e-12);
    }
}
