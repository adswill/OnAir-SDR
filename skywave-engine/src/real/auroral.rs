// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Feldstein-style auroral oval (simple public-science approximation).
//!
//! The oval is modelled as an ellipse-like band in geomagnetic latitude and
//! magnetic local time (MLT), offset toward the night side. For K = 0 the
//! equatorward edge is about 67 deg at magnetic midnight and 76 deg at noon,
//! and it moves about 1.7 deg equatorward per K step. Width is 8 deg at
//! midnight and 4 deg at noon.

const KP_SHIFT_DEG_PER_K: f64 = 1.7;

fn mlt_cos(mlt_hours: f64) -> f64 {
    (2.0 * std::f64::consts::PI * mlt_hours / 24.0).cos()
}

fn width_deg(mlt_hours: f64) -> f64 {
    6.0 + 2.0 * mlt_cos(mlt_hours)
}

/// Returns `(equatorward, poleward)` oval edges in geomagnetic latitude (deg).
pub fn oval_boundary_geomag_lat(mlt_hours: f64, k_index: f64) -> (f64, f64) {
    let k = k_index.clamp(0.0, 9.0);
    let eq = (71.5 - 4.5 * mlt_cos(mlt_hours) - KP_SHIFT_DEG_PER_K * k).max(40.0);
    let pol = (eq + width_deg(mlt_hours)).min(90.0);
    (eq, pol)
}

/// True if the geomagnetic latitude lies inside the oval at this MLT and K.
pub fn in_oval(geomag_lat: f64, mlt_hours: f64, k: f64) -> bool {
    let (eq, pol) = oval_boundary_geomag_lat(mlt_hours, k);
    geomag_lat >= eq && geomag_lat <= pol
}

/// Relative auroral intensity 0..1: Gaussian across the oval width (edges at
/// about 2 sigma), strongest near magnetic midnight, 0 outside the oval.
pub fn oval_intensity(geomag_lat: f64, mlt: f64, k: f64) -> f64 {
    if !in_oval(geomag_lat, mlt, k) {
        return 0.0;
    }
    let (eq, pol) = oval_boundary_geomag_lat(mlt, k);
    let sigma = ((pol - eq) / 4.0).max(0.25);
    let z = (geomag_lat - 0.5 * (eq + pol)) / sigma;
    let night = 0.6 + 0.4 * mlt_cos(mlt);
    (night * (-0.5 * z * z).exp()).clamp(0.0, 1.0)
}

/// True if a path of `(geomag lat, mlt)` points enters or jumps across the oval.
pub fn path_crosses_oval(points: &[(f64, f64)], k: f64) -> bool {
    let state = |p: &(f64, f64)| {
        let (eq, pol) = oval_boundary_geomag_lat(p.1, k);
        if p.0 < eq {
            -1
        } else if p.0 > pol {
            1
        } else {
            0
        }
    };
    let mut prev: Option<i32> = None;
    for p in points {
        let s = state(p);
        if s == 0 {
            return true;
        }
        if let Some(q) = prev {
            if q != s {
                return true;
            }
        }
        prev = Some(s);
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boundary_moves_equatorward_with_k() {
        let (e0, _) = oval_boundary_geomag_lat(0.0, 0.0);
        let (e5, _) = oval_boundary_geomag_lat(0.0, 5.0);
        assert!(e5 < e0);
        assert!((e0 - 67.0).abs() < 0.01);
        assert!((e0 - e5 - 8.5).abs() < 0.01);
    }

    #[test]
    fn lower_at_midnight_than_noon() {
        let (m, mp) = oval_boundary_geomag_lat(0.0, 2.0);
        let (n, np) = oval_boundary_geomag_lat(12.0, 2.0);
        assert!(m < n);
        assert!(mp - m >= 4.0 && np - n >= 4.0);
        assert!(mp - m <= 8.0 + 1e-9);
    }

    #[test]
    fn intensity_peaks_inside_and_zero_far() {
        let (e, p) = oval_boundary_geomag_lat(0.0, 3.0);
        let mid = 0.5 * (e + p);
        let peak = oval_intensity(mid, 0.0, 3.0);
        assert!(peak > 0.99 && peak <= 1.0);
        assert!(oval_intensity(e + 0.5, 0.0, 3.0) < peak);
        assert_eq!(oval_intensity(20.0, 0.0, 3.0), 0.0);
        assert_eq!(oval_intensity(89.9, 0.0, 0.0), 0.0);
        assert!(oval_intensity(mid, 12.0, 3.0) < peak);
    }

    #[test]
    fn synthetic_polar_path() {
        let cross: Vec<(f64, f64)> = (50..=85).step_by(5).map(|l| (l as f64, 0.0)).collect();
        assert!(path_crosses_oval(&cross, 3.0));
        let low: Vec<(f64, f64)> = (30..=45).step_by(5).map(|l| (l as f64, 0.0)).collect();
        assert!(!path_crosses_oval(&low, 3.0));
        // Jump over the oval without a sample inside it.
        assert!(path_crosses_oval(&[(50.0, 0.0), (89.0, 0.0)], 0.0));
    }
}
