// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Ground-wave loss for short HF paths (vertical polarization, flat earth).
//!
//! Method: Norton's flat-earth surface-wave attenuation as presented in
//! public textbooks (Terman, Radio Engineering) and ITU-R P.368. Ground
//! constants follow the ITU-R P.527 tables (sea water, wet/medium/dry ground).
//! Written from the public formulas only; the two web sources were not
//! fetched in this session, the formulas are the standard published ones.
//!
//! Validity: flat earth, up to about 300 km. Earth-curvature (diffraction)
//! effects are ignored; beyond 300 km an extra roll-off of 0.2 dB/km is added
//! so the loss keeps increasing.

/// Ground type with representative electrical constants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ground {
    Sea,
    WetLand,
    Land,
    DryLand,
}

impl Ground {
    /// (conductivity sigma in S/m, relative permittivity eps_r).
    ///
    /// Values in the style of ITU-R P.527: sea water 5 S/m and 70; wet ground
    /// 0.01 S/m and 30; average land 0.003 S/m and 22; dry ground 0.0001 S/m
    /// and 7 (P.527 lists very dry ground nearer eps_r 3; 7 is the project
    /// choice for a gentler, more typical dry-soil figure).
    pub fn constants(self) -> (f64, f64) {
        match self {
            Ground::Sea => (5.0, 70.0),
            Ground::WetLand => (0.01, 30.0),
            Ground::Land => (0.003, 22.0),
            Ground::DryLand => (0.0001, 7.0),
        }
    }
}

/// Norton numerical distance p for vertical polarization over flat earth.
///
/// With x = 18000 * sigma / f_MHz (ratio of conduction to displacement
/// current), the phase angle b = atan((eps_r + 1) / x) and wavelength
/// lambda = 299.792458 / f_MHz metres:
///
///   p = pi * d * cos(b) / (lambda * x)
///
/// (Terman's form). Small p (sea, low frequency) means almost no loss.
pub fn numerical_distance(d_km: f64, f_mhz: f64, sigma: f64, eps_r: f64) -> f64 {
    let f = f_mhz.max(1e-6);
    let x = (18000.0 * sigma / f).max(1e-12);
    let b = ((eps_r + 1.0) / x).atan();
    let lambda_m = 299.792458 / f;
    let d_m = d_km.max(0.0) * 1000.0;
    std::f64::consts::PI * d_m * b.cos() / (lambda_m * x)
}

/// Norton's approximate surface-wave attenuation factor
/// A = (2 + 0.3 p) / (2 + p + 0.6 p^2).
///
/// The phase-angle correction term is dropped (vertical polarization, b is
/// accepted for API completeness but unused). A -> 1 as p -> 0 and
/// A ~ 1/(2p) for large p.
pub fn attenuation_factor(p: f64, _b_rad: f64) -> f64 {
    let p = p.max(0.0);
    (2.0 + 0.3 * p) / (2.0 + p + 0.6 * p * p)
}

/// Ground-wave basic transmission loss in dB: free-space loss
/// (32.45 + 20 log f_MHz + 20 log d_km) plus the Norton attenuation
/// -20 log10(A), with A floored at 1e-6 and d clamped to >= 0.1 km.
/// Past 300 km an extra 0.2 dB/km is added.
pub fn loss_db(d_km: f64, f_mhz: f64, ground: Ground) -> f64 {
    let d = if d_km.is_finite() { d_km.max(0.1) } else { 0.1 };
    let f = if f_mhz.is_finite() { f_mhz.max(1e-3) } else { 1.0 };
    let (sigma, eps) = ground.constants();
    let p = numerical_distance(d, f, sigma, eps);
    let x = (18000.0 * sigma / f).max(1e-12);
    let b = ((eps + 1.0) / x).atan();
    let a = attenuation_factor(p, b).max(1e-6);
    let fspl = 32.45 + 20.0 * f.log10() + 20.0 * d.log10();
    let extra = if d > 300.0 { 0.2 * (d - 300.0) } else { 0.0 };
    fspl - 20.0 * a.log10() + extra
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Ground; 4] = [Ground::Sea, Ground::WetLand, Ground::Land, Ground::DryLand];

    #[test]
    fn a_tends_to_one_for_small_p() {
        assert!((attenuation_factor(0.0, 0.0) - 1.0).abs() < 1e-12);
        assert!(attenuation_factor(1e-4, 0.0) > 0.9999);
    }

    #[test]
    fn a_known_values() {
        assert!((attenuation_factor(1.0, 0.0) - 2.3 / 3.6).abs() < 1e-12);
        assert!((attenuation_factor(10.0, 0.0) - 5.0 / 72.0).abs() < 1e-12);
    }

    #[test]
    fn a_large_p_behaviour() {
        // A ~ 0.3 p / (0.6 p^2) = 1 / (2 p) for large p.
        let p = 1e4;
        let a = attenuation_factor(p, 0.0);
        assert!((a * 2.0 * p - 1.0).abs() < 0.01);
    }

    #[test]
    fn sea_beats_dry_land() {
        let sea = loss_db(100.0, 1.0, Ground::Sea);
        let dry = loss_db(100.0, 1.0, Ground::DryLand);
        assert!(dry - sea >= 15.0, "sea {sea} dry {dry}");
    }

    #[test]
    fn grows_with_frequency_over_land() {
        let mut prev = loss_db(100.0, 1.0, Ground::Land);
        for f in [2.0, 4.0, 8.0, 16.0, 30.0] {
            let l = loss_db(100.0, f, Ground::Land);
            assert!(l > prev, "f {f}: {l} <= {prev}");
            prev = l;
        }
    }

    #[test]
    fn monotonic_in_distance() {
        for g in ALL {
            for f in [1.0, 5.0, 15.0, 30.0] {
                let mut prev = loss_db(0.1, f, g);
                let mut d = 1.0;
                while d <= 1000.0 {
                    let l = loss_db(d, f, g);
                    assert!(l >= prev, "{g:?} f {f} d {d}: {l} < {prev}");
                    prev = l;
                    d += 1.0;
                }
            }
        }
    }

    #[test]
    fn always_finite() {
        for g in ALL {
            for fi in 1..=30 {
                for di in 0..=100 {
                    let l = loss_db(di as f64 * 10.0, fi as f64, g);
                    assert!(l.is_finite(), "{g:?} f {fi} d {}", di * 10);
                }
            }
        }
    }
}
