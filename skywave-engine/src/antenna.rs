// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Simple, documented antenna models built from public textbook theory.
//!
//! - [`AntennaKind`]: Isotropic, HalfWaveDipole (default), QuarterWaveVertical,
//!   Yagi3El, LongWire, MagneticLoop.
//! - [`Antenna`]: a kind plus height in wavelengths and boresight azimuth.
//! - [`Antenna::gain_dbi`]: gain for an elevation angle and an azimuth offset
//!   from boresight (for the dipole, boresight is broadside to the wire).
//! - [`efficiency_db`]: extra loss (<= 0 dB) from small size or poor match on
//!   low bands.
//! - [`eirp_dbw`]: 10 log10(power W) + gain + efficiency.
//! - [`takeoff_elevation_deg`]: ray elevation for a given hop and layer height.
//! - [`narrow_noise_pickup`]: true for the magnetic loop (low noise pickup).

use crate::ionosphere::incidence_angle;

/// Antenna types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AntennaKind {
    Isotropic,
    #[default]
    HalfWaveDipole,
    QuarterWaveVertical,
    Yagi3El,
    LongWire,
    MagneticLoop,
}

/// An antenna installation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Antenna {
    pub kind: AntennaKind,
    /// Height of the horizontal radiator above ground, in wavelengths.
    pub height_wavelengths: f64,
    /// Boresight azimuth in degrees (used by directional types).
    pub azimuth_deg: f64,
}

impl Default for Antenna {
    fn default() -> Self {
        Antenna {
            kind: AntennaKind::default(),
            height_wavelengths: 0.25,
            azimuth_deg: 0.0,
        }
    }
}

/// Radiated power result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Radiated {
    pub eirp_dbw: f64,
}

/// Lowest gain we ever report, dBi.
const GAIN_FLOOR_DBI: f64 = -40.0;

fn wrap_deg(a: f64) -> f64 {
    let mut x = a % 360.0;
    if x > 180.0 {
        x -= 360.0;
    } else if x < -180.0 {
        x += 360.0;
    }
    x
}

/// Horizontal dipole elevation pattern over ground, dBi.
///
/// Image theory over perfect ground gives a field factor
/// F = 2 sin(2 pi h sin(el)), h in wavelengths. Free-space dipole gain is
/// 2.15 dBi, so gain = 2.15 + 20 log10 |F| minus 1.15 dB for average-ground
/// loss. The best height therefore peaks at 7.0 dBi; capped at 8 dBi.
fn dipole_elevation_dbi(h: f64, el_deg: f64) -> f64 {
    let el = el_deg.clamp(0.0, 90.0).to_radians();
    let f = 2.0 * (2.0 * std::f64::consts::PI * h.max(0.0) * el.sin()).sin();
    let g = 2.15 + 20.0 * f.abs().max(1e-3).log10() - 1.15;
    g.min(8.0)
}

impl Antenna {
    /// Gain in dBi at `elevation_deg` (0 horizon, 90 zenith) and
    /// `azimuth_off_boresight_deg`. Always finite, floored at -40 dBi.
    ///
    /// - Isotropic: 0 dBi.
    /// - Dipole: ground-reflection elevation pattern times a cos figure-eight
    ///   in azimuth (field ~ |cos(off)|, floor -25 dB), boresight broadside.
    /// - Vertical: 1 dBi flat from 0 to 20 deg, falling quadratically to
    ///   -14 dBi (15 dB down) at 90 deg; omnidirectional.
    /// - Yagi: dipole elevation pattern +7 dB, forward beam -3 dB at +/-30 deg
    ///   (about 60 deg beamwidth), 20 dB front-to-back.
    /// - Long wire: about 2.5 dBi peak near 25 deg, broad, 3 dB azimuth ripple.
    /// - Magnetic loop: -6 to -10 dBi (small-loop efficiency), weak null.
    pub fn gain_dbi(&self, elevation_deg: f64, azimuth_off_boresight_deg: f64) -> f64 {
        let el = if elevation_deg.is_finite() { elevation_deg.clamp(0.0, 90.0) } else { 0.0 };
        let off = if azimuth_off_boresight_deg.is_finite() {
            wrap_deg(azimuth_off_boresight_deg)
        } else {
            0.0
        };
        let g = match self.kind {
            AntennaKind::Isotropic => 0.0,
            AntennaKind::HalfWaveDipole => {
                let az = 20.0 * off.to_radians().cos().abs().max(0.056).log10();
                dipole_elevation_dbi(self.height_wavelengths, el) + az.max(-25.0)
            }
            AntennaKind::QuarterWaveVertical => {
                let rel = if el <= 20.0 { 0.0 } else { -15.0 * ((el - 20.0) / 70.0).powi(2) };
                1.0 + rel
            }
            AntennaKind::Yagi3El => {
                let a = off.abs();
                let rel = (-3.0 * (a / 30.0).powi(2)).max(-20.0);
                dipole_elevation_dbi(self.height_wavelengths, el) + 7.0 + rel
            }
            AntennaKind::LongWire => {
                2.5 - 4.0 * ((el - 25.0) / 65.0).powi(2) - 1.5 * (1.0 - off.to_radians().cos())
            }
            AntennaKind::MagneticLoop => {
                -6.0 - 3.0 * (el / 90.0) - 1.0 * off.to_radians().sin().abs()
            }
        };
        g.max(GAIN_FLOOR_DBI)
    }
}

/// True when the antenna has a narrow noise pickup (small loops reject
/// local electric-field noise).
pub fn narrow_noise_pickup(kind: AntennaKind) -> bool {
    kind == AntennaKind::MagneticLoop
}

/// Extra efficiency loss in dB (<= 0) at `f_mhz`. Below a reference
/// frequency each kind loses `k` dB per octave (electrically short radiators
/// and poor match). Floored at -40 dB.
pub fn efficiency_db(kind: AntennaKind, f_mhz: f64) -> f64 {
    let f = if f_mhz.is_finite() { f_mhz.max(0.1) } else { 0.1 };
    let (fref, k, base) = match kind {
        AntennaKind::Isotropic => return 0.0,
        AntennaKind::HalfWaveDipole => (3.5, 3.0, 0.0),
        AntennaKind::QuarterWaveVertical => (3.5, 3.0, -1.0),
        AntennaKind::Yagi3El => (14.0, 3.0, -0.5),
        AntennaKind::LongWire => (7.0, 4.0, -1.0),
        AntennaKind::MagneticLoop => (14.0, 6.0, 0.0),
    };
    let octaves = (fref / f).log2().max(0.0);
    (base - k * octaves).clamp(-40.0, 0.0)
}

/// EIRP in dBW: 10 log10(power) + gain + efficiency.
pub fn eirp_dbw(power_w: f64, ant: &Antenna, elevation_deg: f64, az_off: f64, f_mhz: f64) -> f64 {
    10.0 * power_w.max(1e-12).log10()
        + ant.gain_dbi(elevation_deg, az_off)
        + efficiency_db(ant.kind, f_mhz)
}

/// Takeoff elevation in degrees for one hop of `hop_km` off a layer at
/// `layer_height_km`.
///
/// Geometry: the triangle Earth centre, transmitter, reflection point has
/// angle theta = hop/(2R) at the centre, incidence angle phi at the layer
/// (from [`incidence_angle`]) and 90 deg + el at the transmitter, since the
/// ray makes angle el with the local horizontal. Angles sum to 180 deg, so
/// el = 90 deg - phi - theta.
pub fn takeoff_elevation_deg(hop_km: f64, layer_height_km: f64) -> f64 {
    let theta = hop_km / (2.0 * crate::geo::EARTH_RADIUS_KM);
    let phi = incidence_angle(hop_km, layer_height_km);
    (90.0 - phi.to_degrees() - theta.to_degrees()).clamp(0.0, 90.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ant(kind: AntennaKind, h: f64) -> Antenna {
        Antenna { kind, height_wavelengths: h, azimuth_deg: 0.0 }
    }

    /// Elevation of the lowest main lobe. Over perfect ground a dipole at
    /// h >= 0.75 wavelength has several equal-height lobes (2 sin(2 pi h sin el)
    /// peaks again at sin el = 3/(4h)); the physically relevant one for the
    /// "falls with height" claim is the lowest, so return the first elevation
    /// within 0.01 dB of the global maximum, not the arg max (which a float
    /// rounding tie can put on a higher lobe).
    fn peak_el(a: &Antenna) -> f64 {
        let gains: Vec<(f64, f64)> = (1..=900)
            .map(|i| {
                let el = i as f64 * 0.1;
                (a.gain_dbi(el, 0.0), el)
            })
            .collect();
        let max = gains.iter().fold(f64::MIN, |m, g| m.max(g.0));
        gains.iter().find(|g| g.0 >= max - 0.01).unwrap().1
    }

    #[test]
    fn dipole_peak_elevation_falls_with_height() {
        // Higher horizontal antennas radiate at lower angles (sin el = 1/(4h)).
        let p1 = peak_el(&ant(AntennaKind::HalfWaveDipole, 0.5));
        let p2 = peak_el(&ant(AntennaKind::HalfWaveDipole, 1.0));
        assert!(p1 > p2 + 5.0, "{p1} {p2}");
        let top = ant(AntennaKind::HalfWaveDipole, 0.25).gain_dbi(90.0, 0.0);
        assert!(top > 6.0 && top <= 8.0);
    }

    #[test]
    fn vertical_vs_dipole() {
        let v = ant(AntennaKind::QuarterWaveVertical, 0.0);
        let d = ant(AntennaKind::HalfWaveDipole, 0.25);
        assert!(v.gain_dbi(5.0, 0.0) > d.gain_dbi(5.0, 0.0));
        assert!(v.gain_dbi(80.0, 0.0) < d.gain_dbi(80.0, 0.0));
    }

    #[test]
    fn yagi_front_to_back() {
        let y = ant(AntennaKind::Yagi3El, 0.5);
        let diff = y.gain_dbi(15.0, 0.0) - y.gain_dbi(15.0, 180.0);
        assert!(diff >= 15.0, "{diff}");
    }

    #[test]
    fn gains_finite_over_grid() {
        let kinds = [
            AntennaKind::Isotropic,
            AntennaKind::HalfWaveDipole,
            AntennaKind::QuarterWaveVertical,
            AntennaKind::Yagi3El,
            AntennaKind::LongWire,
            AntennaKind::MagneticLoop,
        ];
        for k in kinds {
            for h in [0.0, 0.1, 0.5, 1.0] {
                let a = ant(k, h);
                for el in (-10..=100).step_by(5) {
                    for az in (-360..=360).step_by(15) {
                        let g = a.gain_dbi(el as f64, az as f64);
                        assert!(g.is_finite() && g >= GAIN_FLOOR_DBI, "{k:?} {el} {az}");
                    }
                }
            }
            for f in [1.8, 7.0, 14.0, 28.0] {
                let e = efficiency_db(k, f);
                assert!(e.is_finite() && e <= 0.0);
            }
        }
    }

    #[test]
    fn eirp_adds_10_db_per_decade() {
        let a = Antenna::default();
        let e1 = eirp_dbw(10.0, &a, 20.0, 0.0, 14.0);
        let e2 = eirp_dbw(100.0, &a, 20.0, 0.0, 14.0);
        assert!((e2 - e1 - 10.0).abs() < 1e-9);
    }

    #[test]
    fn loop_and_noise_flag() {
        assert!(narrow_noise_pickup(AntennaKind::MagneticLoop));
        let g = ant(AntennaKind::MagneticLoop, 0.0).gain_dbi(30.0, 0.0);
        assert!((-10.0..=-6.0).contains(&g));
        assert!(
            efficiency_db(AntennaKind::MagneticLoop, 3.5)
                < efficiency_db(AntennaKind::HalfWaveDipole, 3.5)
        );
    }

    #[test]
    fn loop_weaker_than_dipole_at_moderate_takeoff() {
        // At 15 deg a 0.5 wavelength-high dipole is about +4 dBi and the small
        // loop about -6.5 dBi, so the loop is well over 3 dB down at 14 MHz.
        let d = ant(AntennaKind::HalfWaveDipole, 0.5);
        let l = ant(AntennaKind::MagneticLoop, 0.5);
        let f = 14.1;
        let dg = d.gain_dbi(15.0, 0.0) + efficiency_db(d.kind, f);
        let lg = l.gain_dbi(15.0, 0.0) + efficiency_db(l.kind, f);
        assert!(dg > lg + 3.0, "{dg} vs {lg}");
    }

    #[test]
    fn takeoff_elevation_windows() {
        // Geometry for a 300 km layer: 3000 km hop is about 4 deg.
        let e3000 = takeoff_elevation_deg(3000.0, 300.0);
        assert!((2.0..=8.0).contains(&e3000), "{e3000}");
        let e500 = takeoff_elevation_deg(500.0, 300.0);
        assert!(e500 > e3000 + 20.0, "{e500}");
    }
}
