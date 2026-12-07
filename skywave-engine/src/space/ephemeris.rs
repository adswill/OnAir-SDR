// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Low-precision astronomical ephemerides (Sun, Moon, Jupiter, Io).
//!
//! API SUMMARY
//! - `julian_date(unix_secs)`: Unix time to Julian Date (UTC treated as TT).
//! - `Equatorial { ra_rad, dec_rad, dist_km }`: geocentric equatorial position.
//! - `sun_equatorial(jd)`, `moon_equatorial(jd)`, `jupiter_equatorial(jd)`.
//! - `gmst_rad(jd)`: Greenwich mean sidereal time in radians.
//! - `alt_az(eq, jd, lat_deg, lon_deg)`: (altitude deg, azimuth deg from north,
//!   east longitude positive).
//! - `moon_phase_fraction(jd)`: illuminated fraction 0..1.
//! - `moon_age_days(jd)`: days since new moon (elongation based, about +/-0.6 d).
//! - `jupiter_cml_deg(jd)`: System III central meridian longitude, degrees.
//! - `io_phase_deg(jd)`: Io orbital phase from superior geocentric conjunction.
//!
//! Sources (all public):
//! - J. Meeus, "Astronomical Algorithms", 2nd ed.: ch. 7 (Julian Day), ch. 12
//!   (sidereal time), ch. 13 (coordinate transformation), ch. 25 (low-accuracy
//!   Sun), ch. 47 (Moon, main periodic terms of Tables 47.A and 47.B), ch. 48
//!   (illuminated fraction) and ch. 44 (Galilean satellites, low accuracy).
//! - JPL "Keplerian Elements for Approximate Positions of the Major Planets",
//!   Table 1 (valid 1800-2050), Jupiter and Earth-Moon barycenter.
//! - IAU WGCCRE report (2009): Jupiter pole (alpha0 268.0566, delta0 64.4953);
//!   System III rotation period 9h 55m 29.71s.
//!
//! Accuracy: Sun about 0.01 deg, Moon about 0.3 deg and 300 km, Jupiter about
//! 1 deg (J2000 equinox, no precession applied), Io phase a few degrees.

use std::f64::consts::PI;

const AU_KM: f64 = 149_597_870.7;
const C_KM_S: f64 = 299_792.458;
const J2000: f64 = 2_451_545.0;

fn rad(d: f64) -> f64 {
    d * PI / 180.0
}

fn norm360(d: f64) -> f64 {
    let r = d % 360.0;
    if r < 0.0 {
        r + 360.0
    } else {
        r
    }
}

/// Geocentric equatorial position (right ascension, declination, distance).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Equatorial {
    pub ra_rad: f64,
    pub dec_rad: f64,
    pub dist_km: f64,
}

/// Julian Date from Unix seconds (Meeus ch. 7; Unix epoch is JD 2440587.5).
pub fn julian_date(unix_secs: f64) -> f64 {
    unix_secs / 86_400.0 + 2_440_587.5
}

/// Julian centuries since J2000.
fn centuries(jd: f64) -> f64 {
    (jd - J2000) / 36_525.0
}

/// Mean obliquity of the ecliptic in degrees (Meeus 22.2, truncated).
fn mean_obliquity_deg(t: f64) -> f64 {
    23.439_291 - 0.013_004_2 * t - 1.64e-7 * t * t
}

/// Ecliptic (lon, lat) in degrees to equatorial (ra, dec) in radians (Meeus 13.3, 13.4).
fn ecl_to_eq(lon_deg: f64, lat_deg: f64, eps_deg: f64) -> (f64, f64) {
    let (l, b, e) = (rad(lon_deg), rad(lat_deg), rad(eps_deg));
    let ra = (l.sin() * e.cos() - b.tan() * e.sin()).atan2(l.cos());
    let dec = (b.sin() * e.cos() + b.cos() * e.sin() * l.sin()).asin();
    (ra.rem_euclid(2.0 * PI), dec)
}

/// Apparent Sun: (ecliptic longitude deg, distance AU, true obliquity deg). Meeus ch. 25.
fn sun_ecliptic(jd: f64) -> (f64, f64, f64) {
    let t = centuries(jd);
    let l0 = 280.466_46 + 36_000.769_83 * t + 0.000_303_2 * t * t;
    let m = 357.529_11 + 35_999.050_29 * t - 0.000_153_7 * t * t;
    let e = 0.016_708_634 - 0.000_042_037 * t - 0.000_000_126_7 * t * t;
    let mr = rad(m);
    let c = (1.914_602 - 0.004_817 * t - 0.000_014 * t * t) * mr.sin()
        + (0.019_993 - 0.000_101 * t) * (2.0 * mr).sin()
        + 0.000_289 * (3.0 * mr).sin();
    let true_lon = l0 + c;
    let v = m + c;
    let r_au = 1.000_001_018 * (1.0 - e * e) / (1.0 + e * rad(v).cos());
    let omega = rad(125.04 - 1_934.136 * t);
    let lambda = true_lon - 0.005_69 - 0.004_78 * omega.sin();
    let eps = mean_obliquity_deg(t) + 0.002_56 * omega.cos();
    (norm360(lambda), r_au, eps)
}

/// Geocentric Sun (Meeus ch. 25, low accuracy).
pub fn sun_equatorial(jd: f64) -> Equatorial {
    let (lon, r_au, eps) = sun_ecliptic(jd);
    let (ra, dec) = ecl_to_eq(lon, 0.0, eps);
    Equatorial { ra_rad: ra, dec_rad: dec, dist_km: r_au * AU_KM }
}

// Meeus Table 47.A (main terms): D, M, M', F, longitude coeff (1e-6 deg), distance coeff (1e-3 km).
const MOON_LR: [(i8, i8, i8, i8, f64, f64); 27] = [
    (0, 0, 1, 0, 6_288_774.0, -20_905_355.0),
    (2, 0, -1, 0, 1_274_027.0, -3_699_111.0),
    (2, 0, 0, 0, 658_314.0, -2_955_968.0),
    (0, 0, 2, 0, 213_618.0, -569_925.0),
    (0, 1, 0, 0, -185_116.0, 48_888.0),
    (0, 0, 0, 2, -114_332.0, -3_149.0),
    (2, 0, -2, 0, 58_793.0, 246_158.0),
    (2, -1, -1, 0, 57_066.0, -152_138.0),
    (2, 0, 1, 0, 53_322.0, -170_733.0),
    (2, -1, 0, 0, 45_758.0, -204_586.0),
    (0, 1, -1, 0, -40_923.0, -129_620.0),
    (1, 0, 0, 0, -34_720.0, 108_743.0),
    (0, 1, 1, 0, -30_383.0, 104_755.0),
    (2, 0, 0, -2, 15_327.0, 10_321.0),
    (0, 0, 1, 2, -12_528.0, 0.0),
    (0, 0, 1, -2, 10_980.0, 79_661.0),
    (4, 0, -1, 0, 10_675.0, -34_782.0),
    (0, 0, 3, 0, 10_034.0, -23_210.0),
    (4, 0, -2, 0, 8_548.0, -21_636.0),
    (2, 1, -1, 0, -7_888.0, 24_208.0),
    (2, 1, 0, 0, -6_766.0, 30_824.0),
    (1, 0, -1, 0, -5_163.0, -8_379.0),
    (1, 1, 0, 0, 4_987.0, -16_675.0),
    (2, -1, 1, 0, 4_036.0, -12_831.0),
    (2, 0, 2, 0, 3_994.0, -10_445.0),
    (4, 0, 0, 0, 3_861.0, -11_650.0),
    (2, 0, -3, 0, 3_665.0, 14_403.0),
];

// Meeus Table 47.B (main terms): D, M, M', F, latitude coeff (1e-6 deg).
const MOON_B: [(i8, i8, i8, i8, f64); 14] = [
    (0, 0, 0, 1, 5_128_122.0),
    (0, 0, 1, 1, 280_602.0),
    (0, 0, 1, -1, 277_693.0),
    (2, 0, 0, -1, 173_237.0),
    (2, 0, -1, 1, 55_413.0),
    (2, 0, -1, -1, 46_271.0),
    (2, 0, 0, 1, 32_573.0),
    (0, 0, 2, 1, 17_198.0),
    (2, 0, 1, -1, 9_266.0),
    (0, 0, 2, -1, 8_822.0),
    (2, -1, 0, -1, 8_216.0),
    (2, 0, -2, -1, 4_324.0),
    (2, 0, 1, 1, 4_200.0),
    (2, 1, 0, -1, -3_359.0),
];

/// Moon: (apparent ecliptic longitude deg, latitude deg, distance km). Meeus ch. 47, truncated.
fn moon_ecliptic(jd: f64) -> (f64, f64, f64) {
    let t = centuries(jd);
    let lp = 218.316_447_7 + 481_267.881_234_21 * t - 0.001_578_6 * t * t;
    let d = rad(297.850_192_1 + 445_267.111_403_4 * t - 0.001_881_9 * t * t);
    let m = rad(357.529_109_2 + 35_999.050_290_9 * t - 0.000_153_6 * t * t);
    let mp = rad(134.963_396_4 + 477_198.867_505_5 * t + 0.008_741_4 * t * t);
    let f = rad(93.272_095_0 + 483_202.017_523_3 * t - 0.003_653_9 * t * t);
    let a1 = rad(119.75 + 131.849 * t);
    let a2 = rad(53.09 + 479_264.290 * t);
    let e = 1.0 - 0.002_516 * t - 0.000_007_4 * t * t;
    let efac = |mm: i8| match mm.abs() {
        1 => e,
        2 => e * e,
        _ => 1.0,
    };
    let mut sl = 0.0;
    let mut sr = 0.0;
    for &(cd, cm, cmp, cf, l, r) in MOON_LR.iter() {
        let arg = cd as f64 * d + cm as f64 * m + cmp as f64 * mp + cf as f64 * f;
        let ef = efac(cm);
        sl += l * ef * arg.sin();
        sr += r * ef * arg.cos();
    }
    let mut sb = 0.0;
    for &(cd, cm, cmp, cf, b) in MOON_B.iter() {
        let arg = cd as f64 * d + cm as f64 * m + cmp as f64 * mp + cf as f64 * f;
        sb += b * efac(cm) * arg.sin();
    }
    let lp_r = rad(lp);
    sl += 3_958.0 * a1.sin() + 1_962.0 * (lp_r - f).sin() + 318.0 * a2.sin();
    sb += -2_235.0 * lp_r.sin() + 382.0 * rad(313.45 + 481_266.484 * t).sin()
        + 175.0 * (a1 - f).sin()
        + 175.0 * (a1 + f).sin()
        + 127.0 * (lp_r - mp).sin()
        - 115.0 * (lp_r + mp).sin();
    let omega = rad(125.04 - 1_934.136 * t);
    let lon = lp + sl / 1.0e6 - 0.004_78 * omega.sin();
    let lat = sb / 1.0e6;
    let dist = 385_000.56 + sr / 1.0e3;
    (norm360(lon), lat, dist)
}

/// Geocentric Moon (Meeus ch. 47 main terms; about 0.3 deg and 300 km).
pub fn moon_equatorial(jd: f64) -> Equatorial {
    let (lon, lat, dist) = moon_ecliptic(jd);
    let t = centuries(jd);
    let omega = rad(125.04 - 1_934.136 * t);
    let eps = mean_obliquity_deg(t) + 0.002_56 * omega.cos();
    let (ra, dec) = ecl_to_eq(lon, lat, eps);
    Equatorial { ra_rad: ra, dec_rad: dec, dist_km: dist }
}

/// Greenwich mean sidereal time in radians (Meeus 12.4).
pub fn gmst_rad(jd: f64) -> f64 {
    let t = centuries(jd);
    let deg = 280.460_618_37 + 360.985_647_366_29 * (jd - J2000) + 0.000_387_933 * t * t
        - t * t * t / 38_710_000.0;
    rad(norm360(deg))
}

/// Altitude and azimuth in degrees (azimuth from north, clockwise through east) for an
/// observer at `lat_deg` and `lon_deg` (east positive). No refraction (Meeus ch. 13).
pub fn alt_az(eq: &Equatorial, jd: f64, lat_deg: f64, lon_deg: f64) -> (f64, f64) {
    let lat = rad(lat_deg);
    let h = gmst_rad(jd) + rad(lon_deg) - eq.ra_rad;
    let (sd, cd) = (eq.dec_rad.sin(), eq.dec_rad.cos());
    let sin_alt = lat.sin() * sd + lat.cos() * cd * h.cos();
    let alt = sin_alt.clamp(-1.0, 1.0).asin();
    let az_south = h.sin().atan2(h.cos() * lat.sin() - eq.dec_rad.tan() * lat.cos());
    let az = norm360(az_south.to_degrees() + 180.0);
    (alt.to_degrees(), az)
}

/// Illuminated fraction of the Moon's disk, 0..1 (Meeus ch. 48).
pub fn moon_phase_fraction(jd: f64) -> f64 {
    let (lm, bm, dm) = moon_ecliptic(jd);
    let (ls, rs_au, _) = sun_ecliptic(jd);
    let rs = rs_au * AU_KM;
    let cos_psi = rad(bm).cos() * rad(lm - ls).cos();
    let psi = cos_psi.clamp(-1.0, 1.0).acos();
    let i = (rs * psi.sin()).atan2(dm - rs * psi.cos());
    ((1.0 + i.cos()) / 2.0).clamp(0.0, 1.0)
}

/// Days since the last new moon, from the Moon-Sun elongation scaled by the mean synodic
/// month (29.530589 d). Real lunations vary by about +/-0.6 d around this.
pub fn moon_age_days(jd: f64) -> f64 {
    let (lm, _, _) = moon_ecliptic(jd);
    let (ls, _, _) = sun_ecliptic(jd);
    norm360(lm - ls) / 360.0 * 29.530_589
}

fn jupiter_earth_elements_state(jd: f64) -> ([f64; 3], [f64; 3]) {
    // JPL approximate-positions Table 1: (a, e, I, L, long.peri, long.node) and rates per century.
    const JUP: [(f64, f64); 6] = [
        (5.202_887_00, 0.000_116_07),
        (0.048_386_24, -0.000_132_53),
        (1.304_396_95, -0.001_837_14),
        (34.396_440_51, 3_034.746_127_75),
        (14.728_479_83, 0.212_526_68),
        (100.473_909_09, 0.204_691_06),
    ];
    const EMB: [(f64, f64); 6] = [
        (1.000_002_61, 0.000_005_62),
        (0.016_711_23, -0.000_043_92),
        (-0.000_015_31, -0.012_946_68),
        (100.464_571_66, 35_999.372_449_81),
        (102.937_681_93, 0.323_273_64),
        (0.0, 0.0),
    ];
    let t = centuries(jd);
    (helio_ecliptic_j2000(&JUP, t), helio_ecliptic_j2000(&EMB, t))
}

/// Heliocentric position (AU, ecliptic J2000) from JPL Keplerian elements.
fn helio_ecliptic_j2000(el: &[(f64, f64); 6], t: f64) -> [f64; 3] {
    let v = |k: usize| el[k].0 + el[k].1 * t;
    let (a, e, i, l, lp, om) = (v(0), v(1), rad(v(2)), v(3), v(4), v(5));
    let w = rad(lp - om);
    let om = rad(om);
    let m = rad(norm360(l - lp + 180.0) - 180.0);
    let mut ea = m + e * m.sin();
    for _ in 0..12 {
        ea -= (ea - e * ea.sin() - m) / (1.0 - e * ea.cos());
    }
    let xp = a * (ea.cos() - e);
    let yp = a * (1.0 - e * e).sqrt() * ea.sin();
    let (cw, sw, co, so, ci, si) = (w.cos(), w.sin(), om.cos(), om.sin(), i.cos(), i.sin());
    [
        (cw * co - sw * so * ci) * xp + (-sw * co - cw * so * ci) * yp,
        (cw * so + sw * co * ci) * xp + (-sw * so + cw * co * ci) * yp,
        (sw * si) * xp + (cw * si) * yp,
    ]
}

/// Geocentric Jupiter vector in AU, equatorial J2000 axes.
fn jupiter_geo_vec(jd: f64) -> [f64; 3] {
    let (j, e) = jupiter_earth_elements_state(jd);
    let g = [j[0] - e[0], j[1] - e[1], j[2] - e[2]];
    let eps = rad(23.439_28);
    [g[0], g[1] * eps.cos() - g[2] * eps.sin(), g[1] * eps.sin() + g[2] * eps.cos()]
}

/// Geocentric Jupiter from the JPL approximate Keplerian elements (about 1 deg; J2000 equinox).
pub fn jupiter_equatorial(jd: f64) -> Equatorial {
    let v = jupiter_geo_vec(jd);
    let r = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    Equatorial {
        ra_rad: v[1].atan2(v[0]).rem_euclid(2.0 * PI),
        dec_rad: (v[2] / r).asin(),
        dist_km: r * AU_KM,
    }
}

/// System III central meridian longitude of Jupiter, degrees in [0, 360).
///
/// W = 284.95 + 870.5366420 * d (IAU prime meridian angle, d = days since J2000 corrected for
/// light time; rate = 360 deg / 9h 55m 29.71s). The sub-Earth longitude is W minus the angle,
/// measured in Jupiter's equatorial plane, from the ascending node (RA alpha0+90) to the
/// direction of Earth, which accounts for the 3 deg pole tilt geometry. Treats UTC as TT.
pub fn jupiter_cml_deg(jd: f64) -> f64 {
    let g = jupiter_geo_vec(jd);
    let dist_au = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
    let light_days = dist_au * AU_KM / C_KM_S / 86_400.0;
    let d = jd - J2000 - light_days;
    let w = 284.95 + 870.536_642 * d;
    let (a0, d0) = (rad(268.056_595), rad(64.495_303));
    let q = a0 + PI / 2.0;
    let pole = [d0.cos() * a0.cos(), d0.cos() * a0.sin(), d0.sin()];
    let node = [q.cos(), q.sin(), 0.0];
    let m = [
        pole[1] * node[2] - pole[2] * node[1],
        pole[2] * node[0] - pole[0] * node[2],
        pole[0] * node[1] - pole[1] * node[0],
    ];
    let u = [-g[0] / dist_au, -g[1] / dist_au, -g[2] / dist_au];
    let dot = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let phi = dot(&u, &m).atan2(dot(&u, &node)).to_degrees();
    norm360(w - phi)
}

/// Io orbital phase in degrees [0, 360) measured from superior geocentric conjunction
/// (Meeus ch. 44 low-accuracy method: u1 = 163.8069 + 203.4058646*(d - Delta/173) + psi - B,
/// with its own approximate Sun/Jupiter geometry giving the light-time and the
/// Earth-Jupiter-Sun parallax terms psi and B). Omits the small Io-Europa perturbation.
pub fn io_phase_deg(jd: f64) -> f64 {
    let d = jd - J2000;
    let v = rad(172.74 + 0.001_115_88 * d);
    let m = rad(357.529 + 0.985_600_3 * d);
    let n = rad(20.020 + 0.083_085_3 * d + 0.329 * v.sin());
    let j = rad(66.115 + 0.902_517_9 * d - 0.329 * v.sin());
    let a = 1.915 * m.sin() + 0.020 * (2.0 * m).sin();
    let b = 5.555 * n.sin() + 0.168 * (2.0 * n).sin();
    let k = j + rad(a - b);
    let r_e = 1.000_14 - 0.016_71 * m.cos() - 0.000_14 * (2.0 * m).cos();
    let r_j = 5.208_72 - 0.252_08 * n.cos() - 0.006_11 * (2.0 * n).cos();
    let delta = (r_j * r_j + r_e * r_e - 2.0 * r_j * r_e * k.cos()).sqrt();
    let psi = (r_e / delta * k.sin()).asin().to_degrees();
    norm360(163.806_9 + 203.405_864_6 * (d - delta / 173.0) + psi - b)
}

#[cfg(test)]
mod tests {
    use super::*;

    const UNIX_J2000: f64 = 946_728_000.0;

    /// Unwrapped advance of a modulo-360 quantity between two epochs, in degrees.
    fn rate(f: fn(f64) -> f64, jd: f64, dt: f64) -> f64 {
        let delta = norm360(f(jd + dt) - f(jd));
        delta / dt
    }

    #[test]
    fn julian_date_epochs() {
        assert!((julian_date(0.0) - 2_440_587.5).abs() < 1e-9);
        assert!((julian_date(UNIX_J2000) - 2_451_545.0).abs() < 1e-9);
    }

    #[test]
    fn gmst_at_j2000() {
        let deg = gmst_rad(J2000).to_degrees();
        assert!((deg - 280.46).abs() < 0.05, "{deg}");
    }

    #[test]
    fn sun_solstice_declination_and_distances() {
        // 2000-06-21 ~ JD 2451716.5 (solstice 01:48 UTC on the 21st).
        let s = sun_equatorial(2_451_716.6);
        assert!((s.dec_rad.to_degrees() - 23.43).abs() < 0.1);
        // Aphelion early July 2000, perihelion early January 2000.
        let jul = sun_equatorial(2_451_730.0).dist_km;
        let jan = sun_equatorial(2_451_546.0).dist_km;
        assert!((jul - 152.1e6).abs() / 152.1e6 < 0.01, "{jul}");
        assert!((jan - 147.1e6).abs() / 147.1e6 < 0.01, "{jan}");
    }

    #[test]
    fn sun_overhead_at_equinox_equator_noon() {
        // 2000-03-20 07:35 UTC equinox.
        let jd = 2_451_623.5 + 7.6 / 24.0;
        let s = sun_equatorial(jd);
        // Longitude where hour angle is zero.
        let lon = (s.ra_rad - gmst_rad(jd)).to_degrees();
        let (alt, _) = alt_az(&s, jd, 0.0, lon);
        assert!(alt > 85.0, "{alt}");
    }

    #[test]
    fn alt_az_conventions() {
        // A body on the meridian south of zenith for a northern observer: azimuth 180.
        let jd = 2_451_545.0;
        let eq = Equatorial { ra_rad: gmst_rad(jd), dec_rad: rad(10.0), dist_km: 1.0 };
        let (alt, az) = alt_az(&eq, jd, 45.0, 0.0);
        assert!((alt - 55.0).abs() < 1e-6);
        assert!((az - 180.0).abs() < 1e-6);
    }

    #[test]
    fn moon_phases() {
        assert!(moon_phase_fraction(2_451_550.26) < 0.02);
        assert!(moon_phase_fraction(2_451_564.69) > 0.98);
        assert!(moon_age_days(2_451_550.26) < 1.5 || moon_age_days(2_451_550.26) > 28.0);
        let half = moon_phase_fraction(2_451_557.5);
        assert!((half - 0.5).abs() < 0.15, "{half}");
    }

    #[test]
    fn moon_distance_in_range() {
        for k in 0..400 {
            let d = moon_equatorial(2_451_545.0 + k as f64 * 0.7).dist_km;
            assert!((356_000.0..407_000.0).contains(&d), "{d}");
        }
    }

    #[test]
    fn moon_position_sanity() {
        // Meeus example 47.a: 1992 Apr 12 0h TD (JD 2448724.5): lon 133.167 lat -3.229 dist 368409.7.
        let (lon, lat, dist) = moon_ecliptic(2_448_724.5);
        assert!((lon - 133.17).abs() < 0.4, "{lon}");
        assert!((lat + 3.23).abs() < 0.3, "{lat}");
        assert!((dist - 368_409.7).abs() < 1_500.0, "{dist}");
    }

    #[test]
    fn jupiter_distance_range() {
        for k in 0..366 {
            let d = jupiter_equatorial(2_451_545.0 + k as f64).dist_km / AU_KM;
            assert!((3.9..6.5).contains(&d), "{d}");
        }
    }

    #[test]
    fn jupiter_jan_2000_position() {
        // Jupiter on 2000-01-01 was near RA 1h 38m (24.5 deg), Dec +8.7 deg (approx).
        let j = jupiter_equatorial(2_451_545.0);
        let ra = j.ra_rad.to_degrees();
        assert!((ra - 24.5).abs() < 3.0, "{ra}");
        assert!((j.dec_rad.to_degrees() - 8.7).abs() < 3.0);
    }

    #[test]
    fn cml_and_io_rates() {
        let jd = 2_460_000.0;
        let r = rate(jupiter_cml_deg, jd, 0.1);
        assert!((r - 870.536).abs() < 1.0, "{r}");
        // Io phase relative advance, per day, over a short step.
        let r = rate(io_phase_deg, jd, 0.1);
        assert!((r - 203.49).abs() < 1.0, "{r}");
    }

    #[test]
    fn cml_and_io_monotonic_over_a_day() {
        let jd = 2_460_000.0;
        let mut prev_c = jupiter_cml_deg(jd);
        let mut prev_i = io_phase_deg(jd);
        for k in 1..=240 {
            let t = jd + k as f64 * 0.01;
            let (c, i) = (jupiter_cml_deg(t), io_phase_deg(t));
            let (dc, di) = (norm360(c - prev_c), norm360(i - prev_i));
            assert!(dc > 0.0 && dc < 20.0, "{dc}");
            assert!(di > 0.0 && di < 5.0, "{di}");
            prev_c = c;
            prev_i = i;
        }
    }
}
