// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Polar-region HF propagation effects.
//!
//! API SUMMARY
//! - `polar_cap_absorption_db(f_mhz, geomag_lat_deg, proton_flux_pfu, cos_zenith)`:
//!   polar cap absorption (PCA) from solar proton events, in dB (one vertical D-region pass).
//! - `auroral_absorption_db(f_mhz, geomag_lat_deg, k_index, local_hours)`:
//!   auroral-oval absorption in dB (one vertical pass).
//! - `polar_path_penalty_db(path_points_geomag_lat, f_mhz, k_index, proton_flux_pfu)`:
//!   total extra loss for a sampled path crossing high geomagnetic latitudes.
//! - `flutter_doppler_hz(geomag_lat_deg, k_index)`:
//!   polar-path flutter fading Doppler spread in Hz (0 below 60 deg).
//!
//! All inputs are public-science, riometer-scale approximations. Latitudes are
//! geomagnetic and symmetric between hemispheres. Non-finite inputs give 0.

/// Reference frequency for the riometer-scale numbers (MHz).
const REF_F_MHZ: f64 = 30.0;
/// PCA reference: 2 dB at 30 MHz for 100 pfu (>10 MeV) in daylight, a known riometer-scale value.
const PCA_REF_DB: f64 = 2.0;
const PCA_REF_FLUX: f64 = 100.0;
/// Event threshold (>10 MeV proton flux, pfu); no PCA at or below it.
const PCA_THRESHOLD_PFU: f64 = 10.0;
/// Night-side PCA fraction of the sunlit value.
const PCA_NIGHT_FACTOR: f64 = 0.3;
/// Auroral reference: 1 dB at 30 MHz, K = 5, local midnight, oval centre.
const AUR_REF_DB: f64 = 1.0;
const AUR_REF_K: f64 = 5.0;

fn smoothstep(x: f64) -> f64 {
    let t = x.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn finite(vals: &[f64]) -> bool {
    vals.iter().all(|v| v.is_finite())
}

/// Polar cap absorption in dB.
///
/// Zero below 60 deg geomagnetic latitude, smooth ramp over 60..65 deg, full above.
/// Scales as sqrt(flux) above 10 pfu, normalised so 100 pfu gives 2 dB at 30 MHz
/// on the sunlit side, and as 1/f^2 with frequency. `cos_zenith` is the cosine of
/// the solar zenith angle: night gives 0.3 of the day value, with a smooth
/// twilight blend across cos_zenith in -0.1..0.1.
pub fn polar_cap_absorption_db(
    f_mhz: f64,
    geomag_lat_deg: f64,
    proton_flux_pfu: f64,
    cos_zenith: f64,
) -> f64 {
    if !finite(&[f_mhz, geomag_lat_deg, proton_flux_pfu, cos_zenith]) {
        return 0.0;
    }
    if proton_flux_pfu <= PCA_THRESHOLD_PFU {
        return 0.0;
    }
    let lat_w = smoothstep((geomag_lat_deg.abs() - 60.0) / 5.0);
    if lat_w <= 0.0 {
        return 0.0;
    }
    let f = f_mhz.max(1.0);
    let s0 = PCA_THRESHOLD_PFU.sqrt();
    let flux_term = (proton_flux_pfu.sqrt() - s0) / (PCA_REF_FLUX.sqrt() - s0);
    let freq_term = (REF_F_MHZ / f).powi(2);
    let day_w = smoothstep((cos_zenith + 0.1) / 0.2);
    let sun = PCA_NIGHT_FACTOR + (1.0 - PCA_NIGHT_FACTOR) * day_w;
    (PCA_REF_DB * flux_term * freq_term * sun * lat_w).max(0.0)
}

/// Auroral absorption in dB.
///
/// Peaks across the auroral oval (65..72 deg geomagnetic), with smooth shoulders
/// 62..65 and 72..76. Reference: 1 dB at 30 MHz for K = 5 at local midnight in
/// the oval. Grows as (K/5)^1.5 (K clamped to 0..9), falls as 1/f^1.5, and the
/// midnight sector is enhanced: noon gets 0.4 of the midnight value.
pub fn auroral_absorption_db(
    f_mhz: f64,
    geomag_lat_deg: f64,
    k_index: f64,
    local_hours: f64,
) -> f64 {
    if !finite(&[f_mhz, geomag_lat_deg, k_index, local_hours]) {
        return 0.0;
    }
    let lat = geomag_lat_deg.abs();
    let lat_w = smoothstep((lat - 62.0) / 3.0) * (1.0 - smoothstep((lat - 72.0) / 4.0));
    if lat_w <= 0.0 {
        return 0.0;
    }
    let k = k_index.clamp(0.0, 9.0);
    let k_term = (k / AUR_REF_K).powf(1.5);
    let f = f_mhz.max(1.0);
    let freq_term = (REF_F_MHZ / f).powf(1.5);
    let h = local_hours.rem_euclid(24.0);
    let mid = 0.5 + 0.5 * (std::f64::consts::TAU * h / 24.0).cos(); // 1 at midnight
    let lt_term = 0.4 + 0.6 * mid;
    (AUR_REF_DB * k_term * freq_term * lt_term * lat_w).max(0.0)
}

/// Extra path loss in dB for a path sampled at geomagnetic latitudes.
///
/// Per-point PCA and auroral absorption are averaged over all sampled points
/// (points at or below 60 deg contribute zero, so the result scales with the
/// fraction of the path inside the polar region) and doubled for the up and
/// down D-region traversals. Day/night and local time are unknown here, so
/// terminator conditions (cos_zenith 0) and local hour 6 (mid-level
/// local-time factor) are assumed. The total is max(pca, aurora) plus 0.2 of
/// the smaller, a small mixing term. An all-mid-latitude or empty path gives 0.
pub fn polar_path_penalty_db(
    path_points_geomag_lat: &[f64],
    f_mhz: f64,
    k_index: f64,
    proton_flux_pfu: f64,
) -> f64 {
    const MIX: f64 = 0.2;
    const TRAVERSALS: f64 = 2.0;
    if path_points_geomag_lat.is_empty() || !finite(&[f_mhz, k_index, proton_flux_pfu]) {
        return 0.0;
    }
    let mut pca = 0.0;
    let mut aur = 0.0;
    let mut any = false;
    for &lat in path_points_geomag_lat {
        if !lat.is_finite() || lat.abs() <= 60.0 {
            continue;
        }
        any = true;
        pca += polar_cap_absorption_db(f_mhz, lat, proton_flux_pfu, 0.0);
        aur += auroral_absorption_db(f_mhz, lat, k_index, 6.0);
    }
    if !any {
        return 0.0;
    }
    let n = path_points_geomag_lat.len() as f64;
    let pca = TRAVERSALS * pca / n;
    let aur = TRAVERSALS * aur / n;
    let (hi, lo) = if pca >= aur { (pca, aur) } else { (aur, pca) };
    (hi + MIX * lo).max(0.0)
}

/// Polar flutter fading Doppler spread in Hz.
///
/// Zero below 60 deg geomagnetic latitude, ramping over 60..65 deg to a
/// spread of 5 Hz at K = 0 rising to 20 Hz at K = 9.
pub fn flutter_doppler_hz(geomag_lat_deg: f64, k_index: f64) -> f64 {
    if !finite(&[geomag_lat_deg, k_index]) {
        return 0.0;
    }
    let w = smoothstep((geomag_lat_deg.abs() - 60.0) / 5.0);
    let k = k_index.clamp(0.0, 9.0);
    (w * (5.0 + 15.0 * k / 9.0)).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_at_mid_latitude() {
        assert_eq!(polar_cap_absorption_db(10.0, 45.0, 1000.0, 1.0), 0.0);
        assert_eq!(polar_cap_absorption_db(10.0, 60.0, 1000.0, 1.0), 0.0);
        assert_eq!(auroral_absorption_db(10.0, 45.0, 9.0, 0.0), 0.0);
        assert_eq!(flutter_doppler_hz(55.0, 9.0), 0.0);
    }

    #[test]
    fn pca_reference_point() {
        let a = polar_cap_absorption_db(30.0, 80.0, 100.0, 1.0);
        assert!((a - 2.0).abs() < 1e-9, "{a}");
        assert_eq!(polar_cap_absorption_db(30.0, 80.0, 10.0, 1.0), 0.0);
    }

    #[test]
    fn grows_with_flux_and_k() {
        let lo = polar_cap_absorption_db(15.0, 80.0, 50.0, 1.0);
        let hi = polar_cap_absorption_db(15.0, 80.0, 500.0, 1.0);
        assert!(hi > lo && lo > 0.0);
        let a1 = auroral_absorption_db(10.0, 68.0, 2.0, 0.0);
        let a2 = auroral_absorption_db(10.0, 68.0, 7.0, 0.0);
        assert!(a2 > a1 && a1 > 0.0);
        assert!(flutter_doppler_hz(75.0, 8.0) > flutter_doppler_hz(75.0, 1.0));
    }

    #[test]
    fn falls_with_frequency() {
        assert!(
            polar_cap_absorption_db(5.0, 80.0, 300.0, 1.0)
                > polar_cap_absorption_db(20.0, 80.0, 300.0, 1.0)
        );
        assert!(
            auroral_absorption_db(5.0, 68.0, 5.0, 0.0) > auroral_absorption_db(20.0, 68.0, 5.0, 0.0)
        );
    }

    #[test]
    fn pca_day_exceeds_night() {
        let day = polar_cap_absorption_db(10.0, 80.0, 300.0, 0.8);
        let night = polar_cap_absorption_db(10.0, 80.0, 300.0, -0.8);
        assert!(day > night && night > 0.0);
        assert!((night / day - 0.3).abs() < 1e-9);
    }

    #[test]
    fn auroral_midnight_exceeds_noon() {
        assert!(
            auroral_absorption_db(10.0, 68.0, 5.0, 0.0) > auroral_absorption_db(10.0, 68.0, 5.0, 12.0)
        );
    }

    #[test]
    fn monotone_through_ramps() {
        let mut prev = 0.0;
        let mut lat = 59.0;
        while lat <= 66.0 {
            let p = polar_cap_absorption_db(10.0, lat, 300.0, 1.0);
            assert!(p >= prev, "pca lat {lat}");
            prev = p;
            lat += 0.25;
        }
        let mut prev = 0.0;
        let mut lat = 60.0;
        while lat <= 68.0 {
            let a = auroral_absorption_db(10.0, lat, 6.0, 0.0);
            assert!(a >= prev, "aur lat {lat}");
            prev = a;
            lat += 0.25;
        }
        let mut prev = 0.0;
        let mut lat = 59.0;
        while lat <= 66.0 {
            let d = flutter_doppler_hz(lat, 5.0);
            assert!(d >= prev, "flutter lat {lat}");
            prev = d;
            lat += 0.25;
        }
        assert!(auroral_absorption_db(10.0, 68.0, 6.0, 0.0) > auroral_absorption_db(10.0, 85.0, 6.0, 0.0));
    }

    #[test]
    fn flutter_range() {
        assert!((flutter_doppler_hz(80.0, 0.0) - 5.0).abs() < 1e-9);
        assert!((flutter_doppler_hz(80.0, 9.0) - 20.0).abs() < 1e-9);
    }

    #[test]
    fn finite_non_negative_grid() {
        for &f in &[1.0, 3.5, 7.0, 14.0, 28.0] {
            let mut lat = -90.0;
            while lat <= 90.0 {
                for &k in &[0.0, 3.0, 9.0] {
                    for &p in &[0.0, 10.0, 100.0, 1e4] {
                        for &c in &[-1.0, 0.0, 1.0] {
                            let v = polar_cap_absorption_db(f, lat, p, c);
                            assert!(v.is_finite() && v >= 0.0);
                        }
                    }
                    for &h in &[0.0, 6.0, 12.0, 23.5] {
                        let v = auroral_absorption_db(f, lat, k, h);
                        assert!(v.is_finite() && v >= 0.0);
                    }
                    let d = flutter_doppler_hz(lat, k);
                    assert!(d.is_finite() && (0.0..=20.0).contains(&d));
                }
                lat += 2.5;
            }
        }
        assert_eq!(polar_cap_absorption_db(f64::NAN, 80.0, 100.0, 1.0), 0.0);
    }

    #[test]
    fn path_penalty() {
        let mid = [10.0, 30.0, 45.0, 55.0, -50.0];
        assert_eq!(polar_path_penalty_db(&mid, 10.0, 9.0, 1e4), 0.0);
        assert_eq!(polar_path_penalty_db(&[], 10.0, 9.0, 1e4), 0.0);
        let polar = [40.0, 62.0, 70.0, 85.0, 70.0, 62.0, 40.0];
        let quiet = polar_path_penalty_db(&polar, 10.0, 1.0, 0.0);
        let storm = polar_path_penalty_db(&polar, 10.0, 8.0, 500.0);
        assert!(quiet >= 0.0 && storm.is_finite());
        assert!(storm > quiet);
        let more = polar_path_penalty_db(&[85.0, 85.0, 85.0], 10.0, 5.0, 300.0);
        let less = polar_path_penalty_db(&[85.0, 40.0, 40.0], 10.0, 5.0, 300.0);
        assert!(more > less);
    }
}
