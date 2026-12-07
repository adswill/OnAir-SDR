// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Fresnel reflection from a flat, homogeneous ground (public textbook
//! science only).
//!
//! - [`reflection_coefficient`]: complex Fresnel R for horizontal or vertical
//!   polarization at a grazing angle, using eps_c = eps_r - j 60 lambda sigma.
//! - [`reflection_loss_db`]: -20 log10 |R|, floored at 0 and capped at 30 dB.
//! - [`sky_wave_ground_loss_db`]: ground-reflection loss of a downgoing
//!   ionospheric hop (average of H and V powers, since Faraday rotation mixes
//!   the polarization).
//! - [`pseudo_brewster_deg`]: grazing angle of minimum |R| for vertical
//!   polarization (numerical search).
//! - [`two_ray_gain_db`]: ground-reflection interference factor
//!   |1 + R e^{-j delta}|^2 in dB for the ground-wave region.

use crate::cplx::C;
use crate::groundwave::Ground;

const C_MPS: f64 = 299_792_458.0;

fn csub(a: C, b: C) -> C {
    C::new(a.re - b.re, a.im - b.im)
}

fn cdiv(a: C, b: C) -> C {
    let d = b.norm_sqr();
    C::new(
        (a.re * b.re + a.im * b.im) / d,
        (a.im * b.re - a.re * b.im) / d,
    )
}

/// Principal square root.
fn csqrt(z: C) -> C {
    let m = z.norm_sqr().sqrt();
    let re = ((m + z.re) * 0.5).max(0.0).sqrt();
    let im = ((m - z.re) * 0.5).max(0.0).sqrt();
    C::new(re, if z.im < 0.0 { -im } else { im })
}

/// Complex Fresnel reflection coefficient at grazing angle `grazing_deg`.
pub fn reflection_coefficient(f_mhz: f64, ground: Ground, grazing_deg: f64, vertical_pol: bool) -> C {
    let (sigma, eps_r) = ground.constants();
    let f = f_mhz.max(1e-6);
    // eps_c = eps_r - j 60 lambda sigma, lambda = 299.79/f_MHz (about 18000 sigma / f_MHz).
    let eps_c = C::new(eps_r, -18000.0 * sigma / f);
    let psi = grazing_deg.to_radians();
    let (s, c) = psi.sin_cos();
    let root = csqrt(C::new(eps_c.re - c * c, eps_c.im));
    if vertical_pol {
        let es = eps_c * s;
        cdiv(csub(es, root), es + root)
    } else {
        let sc = C::new(s, 0.0);
        cdiv(csub(sc, root), sc + root)
    }
}

/// Reflection loss in dB: -20 log10 |R|, floored at 0, capped at 30.
pub fn reflection_loss_db(f_mhz: f64, ground: Ground, grazing_deg: f64, vertical_pol: bool) -> f64 {
    let r = reflection_coefficient(f_mhz, ground, grazing_deg, vertical_pol).norm_sqr();
    if r <= 1e-3 {
        return 30.0;
    }
    (-10.0 * r.log10()).clamp(0.0, 30.0)
}

/// Ground reflection loss for a downgoing ionospheric hop at the given
/// elevation (= grazing) angle, averaging horizontal and vertical powers.
pub fn sky_wave_ground_loss_db(f_mhz: f64, ground: Ground, elevation_deg: f64) -> f64 {
    let ph = reflection_coefficient(f_mhz, ground, elevation_deg, false).norm_sqr();
    let pv = reflection_coefficient(f_mhz, ground, elevation_deg, true).norm_sqr();
    let p = (0.5 * (ph + pv)).min(1.0);
    if p <= 1e-3 {
        return 30.0;
    }
    (-10.0 * p.log10()).clamp(0.0, 30.0)
}

/// Grazing angle (degrees) of minimum |R| for vertical polarization.
pub fn pseudo_brewster_deg(f_mhz: f64, ground: Ground) -> f64 {
    let mut best = 0.01;
    let mut best_r = f64::MAX;
    let mut a = 0.01;
    while a <= 90.0 {
        let r = reflection_coefficient(f_mhz, ground, a, true).norm_sqr();
        if r < best_r {
            best_r = r;
            best = a;
        }
        a += if a < 5.0 { 0.01 } else { 0.05 };
    }
    best
}

/// Ground-reflection interference gain in dB: 10 log10 |1 + R e^{-j delta}|^2,
/// vertical polarization, exact path difference between direct and reflected rays.
pub fn two_ray_gain_db(h_tx_m: f64, h_rx_m: f64, d_km: f64, f_mhz: f64, ground: Ground) -> f64 {
    let d = (d_km * 1000.0).max(1.0);
    let r1 = (d * d + (h_tx_m - h_rx_m).powi(2)).sqrt();
    let r2 = (d * d + (h_tx_m + h_rx_m).powi(2)).sqrt();
    let psi = ((h_tx_m + h_rx_m) / d).atan().to_degrees();
    let r = reflection_coefficient(f_mhz, ground, psi, true);
    let k = 2.0 * std::f64::consts::PI * f_mhz * 1e6 / C_MPS;
    let sum = C::ONE + r * C::cis(-k * (r2 - r1));
    10.0 * sum.norm_sqr().max(1e-12).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Ground; 4] = [Ground::Sea, Ground::WetLand, Ground::Land, Ground::DryLand];

    #[test]
    fn sea_vertical_near_total_reflection_at_one_degree() {
        assert!(reflection_loss_db(0.1, Ground::Sea, 1.0, true) < 1.0);
    }

    #[test]
    fn dry_land_loses_more_than_sea() {
        let sea = sky_wave_ground_loss_db(10.0, Ground::Sea, 5.0);
        let dry = sky_wave_ground_loss_db(10.0, Ground::DryLand, 5.0);
        assert!(sea < 1.0, "sea {sea}");
        assert!(dry > sea && dry > 1.0 && dry < 6.0, "dry {dry}");
    }

    #[test]
    fn horizontal_beats_vertical_over_land_at_20_deg() {
        let h = reflection_loss_db(10.0, Ground::Land, 20.0, false);
        let v = reflection_loss_db(10.0, Ground::Land, 20.0, true);
        assert!(h < v, "h {h} v {v}");
    }

    #[test]
    fn magnitude_never_exceeds_one() {
        for g in ALL {
            for f in [0.1, 1.0, 10.0, 30.0] {
                for a in [0.1, 1.0, 5.0, 20.0, 45.0, 89.9] {
                    for v in [false, true] {
                        let r = reflection_coefficient(f, g, a, v).norm_sqr();
                        assert!(r <= 1.0 + 1e-9, "{g:?} {f} {a} {v}: {r}");
                    }
                }
            }
        }
    }

    #[test]
    fn pseudo_brewster_of_land_is_in_range() {
        let a = pseudo_brewster_deg(10.0, Ground::Land);
        assert!(a > 5.0 && a < 25.0, "{a}");
    }

    #[test]
    fn outputs_finite_over_grid() {
        for g in ALL {
            for f in [0.1, 1.0, 10.0, 30.0] {
                for a in [0.0, 0.5, 5.0, 30.0, 90.0] {
                    assert!(reflection_loss_db(f, g, a, true).is_finite());
                    assert!(reflection_loss_db(f, g, a, false).is_finite());
                    assert!(sky_wave_ground_loss_db(f, g, a).is_finite());
                }
                assert!(pseudo_brewster_deg(f, g).is_finite());
                for d in [0.5, 1.0, 5.0, 20.0] {
                    assert!(two_ray_gain_db(10.0, 10.0, d, f, g).is_finite());
                }
            }
        }
    }

    #[test]
    fn two_ray_gain_oscillates() {
        let mut lo = f64::MAX;
        let mut hi = f64::MIN;
        for i in 0..400 {
            let d = 1.0 + 19.0 * i as f64 / 399.0;
            let g = two_ray_gain_db(10.0, 10.0, d, 300.0, Ground::Land);
            lo = lo.min(g);
            hi = hi.max(g);
        }
        assert!(hi - lo >= 6.0, "range {}", hi - lo);
    }
}
