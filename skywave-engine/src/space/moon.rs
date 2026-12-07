// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Earth-Moon-Earth (EME, "moonbounce") link model.
//!
//! API SUMMARY
//! - `MOON_RADIUS_KM`, `REFLECTIVITY`: lunar constants.
//! - `echo_delay_secs(dist_km)`: round-trip delay, about 2.5 s.
//! - `eme_path_loss_db(f_mhz, dist_km)`: monostatic radar-equation loss, isotropic antennas.
//! - `libration_spread_hz(f_mhz)`: Doppler spread from lunar libration, linear in frequency.
//! - `window_open(f_mhz, fof2_mhz, elevation_deg)`: can the wave pass the F2 layer.
//! - `moon_visibility(jd, lat, lon)` -> `Visibility`: Moon altitude and azimuth.
//! - `eme_link(jd, tx, rx, f_mhz, fof2_tx, fof2_rx)` -> `Option<EmeLink>`.
//! - `sky_noise_moon_db(f_mhz)`: small noise contribution of the Moon itself.
//!
//! Honest scope note: EME is mainly a VHF and up mode (50 MHz, 144 MHz and
//! above), where the ionosphere is transparent. On shortwave it only works
//! near the top of HF, in the daytime, when the signal passes through the
//! ionosphere: the frequency must exceed the F2 critical frequency (foF2)
//! divided by the sine of the elevation angle, at both ends of the path.
//! Below that the layer reflects or absorbs the wave and nothing reaches the
//! Moon.
//!
//! Radar equation (isotropic antennas, public textbook physics):
//! `loss = 10 log10( (4 pi)^3 d^4 / (rho pi R^2 lambda^2) )`
//! with `d` the Earth-Moon distance, `R` the lunar radius, `rho` the lunar
//! reflectivity and `lambda` the wavelength. Sanity check: at 144 MHz and the
//! mean distance of 384400 km this gives about 252 dB, in line with the
//! commonly quoted 250 dB or so for amateur EME.

use crate::space::ephemeris::*;

/// Mean lunar radius in km.
pub const MOON_RADIUS_KM: f64 = 1737.4;
/// Effective radar reflectivity (albedo-like factor) of the lunar surface.
pub const REFLECTIVITY: f64 = 0.065;

const C_KM_S: f64 = 299_792.458;
/// Minimum Moon altitude (degrees) for a usable link.
const MIN_ALT_DEG: f64 = 5.0;
/// Margin on the ionospheric window (10 percent).
const WINDOW_MARGIN: f64 = 1.1;
/// Libration Doppler spread at 144 MHz, Hz (commonly quoted 0.1 to 0.2 Hz).
const LIBRATION_HZ_AT_144: f64 = 0.15;

/// Round-trip echo delay in seconds for a Moon distance in km (2 d / c).
pub fn echo_delay_secs(dist_km: f64) -> f64 {
    2.0 * dist_km / C_KM_S
}

/// Two-way EME path loss in dB for isotropic antennas (see module docs).
pub fn eme_path_loss_db(f_mhz: f64, dist_km: f64) -> f64 {
    let d = dist_km * 1000.0;
    let r = MOON_RADIUS_KM * 1000.0;
    let lambda = C_KM_S * 1000.0 / (f_mhz * 1.0e6);
    let four_pi = 4.0 * std::f64::consts::PI;
    let num = four_pi.powi(3) * d.powi(4);
    let den = REFLECTIVITY * std::f64::consts::PI * r * r * lambda * lambda;
    10.0 * (num / den).log10()
}

/// Libration Doppler spread in Hz. Taken as 0.15 Hz at 144 MHz and scaled
/// linearly with frequency (Doppler is proportional to f), so about 0.03 Hz
/// at 28 MHz.
pub fn libration_spread_hz(f_mhz: f64) -> f64 {
    LIBRATION_HZ_AT_144 * f_mhz / 144.0
}

/// True when a wave of `f_mhz` passes the F2 layer at the given elevation:
/// `f * sin(el) > 1.1 * foF2` (oblique-incidence approximation, 10% margin).
pub fn window_open(f_mhz: f64, fof2_mhz: f64, elevation_deg: f64) -> bool {
    if elevation_deg <= 0.0 {
        return false;
    }
    f_mhz * elevation_deg.to_radians().sin() > WINDOW_MARGIN * fof2_mhz
}

/// Moon position as seen from a station.
#[derive(Debug, Clone, Copy)]
pub struct Visibility {
    pub alt_deg: f64,
    pub az_deg: f64,
}

/// Moon altitude and azimuth at a station for Julian date `jd`.
pub fn moon_visibility(jd: f64, lat: f64, lon: f64) -> Visibility {
    let eq = moon_equatorial(jd);
    let (alt_deg, az_deg) = alt_az(&eq, jd, lat, lon);
    Visibility { alt_deg, az_deg }
}

/// Result of an EME link evaluation.
#[derive(Debug, Clone, Copy)]
pub struct EmeLink {
    pub loss_db: f64,
    pub delay_secs: f64,
    pub spread_hz: f64,
    pub moon_alt_tx: f64,
    pub moon_alt_rx: f64,
}

/// Evaluate an EME link. `tx` and `rx` are (lat, lon) in degrees. Returns
/// `None` unless the Moon is above 5 degrees at both stations and the
/// ionospheric window is open at both ends (Moon altitude used as elevation).
pub fn eme_link(
    jd: f64,
    tx: (f64, f64),
    rx: (f64, f64),
    f_mhz: f64,
    fof2_tx: f64,
    fof2_rx: f64,
) -> Option<EmeLink> {
    let v_tx = moon_visibility(jd, tx.0, tx.1);
    let v_rx = moon_visibility(jd, rx.0, rx.1);
    if v_tx.alt_deg < MIN_ALT_DEG || v_rx.alt_deg < MIN_ALT_DEG {
        return None;
    }
    if !window_open(f_mhz, fof2_tx, v_tx.alt_deg) || !window_open(f_mhz, fof2_rx, v_rx.alt_deg) {
        return None;
    }
    let dist_km = moon_equatorial(jd).dist_km;
    Some(EmeLink {
        loss_db: eme_path_loss_db(f_mhz, dist_km) + sky_noise_moon_db(f_mhz),
        delay_secs: echo_delay_secs(dist_km),
        spread_hz: libration_spread_hz(f_mhz),
        moon_alt_tx: v_tx.alt_deg,
        moon_alt_rx: v_rx.alt_deg,
    })
}

/// Extra noise (dB) from the Moon itself as a roughly 240 K thermal source.
/// A small documented constant that falls slowly with frequency: 0.5 dB
/// below 50 MHz, 0.3 dB up to 432 MHz, 0.2 dB above.
pub fn sky_noise_moon_db(f_mhz: f64) -> f64 {
    if f_mhz < 50.0 {
        0.5
    } else if f_mhz <= 432.0 {
        0.3
    } else {
        0.2
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MEAN_DIST: f64 = 384_400.0;

    #[test]
    fn path_loss_144_mhz() {
        let l = eme_path_loss_db(144.0, MEAN_DIST);
        assert!((248.0..254.0).contains(&l), "loss {l}");
    }

    #[test]
    fn path_loss_scaling() {
        let a = eme_path_loss_db(144.0, MEAN_DIST);
        let b = eme_path_loss_db(144.0, MEAN_DIST * 1.06);
        assert!((b - a - 40.0 * 1.06_f64.log10()).abs() < 1e-9);
        assert!((b - a - 1.012).abs() < 0.001);
        let c = eme_path_loss_db(288.0, MEAN_DIST);
        assert!((c - a - 20.0 * 2.0_f64.log10()).abs() < 1e-9);
    }

    #[test]
    fn delay_mean_distance() {
        let t = echo_delay_secs(MEAN_DIST);
        assert!((2.4..2.7).contains(&t), "delay {t}");
    }

    #[test]
    fn window_logic() {
        assert!(!window_open(14.0, 9.0, 20.0));
        assert!(window_open(144.0, 9.0, 20.0));
        assert!(!window_open(144.0, 9.0, -5.0));
    }

    #[test]
    fn libration_grows_with_frequency() {
        assert!(libration_spread_hz(144.0) > libration_spread_hz(28.0));
        assert!((0.1..0.2).contains(&libration_spread_hz(144.0)));
    }

    #[test]
    fn none_when_moon_down_at_one_end() {
        let base = 2_460_000.5;
        let mut found = false;
        for h in 0..48 {
            let jd = base + h as f64 / 24.0;
            let up = moon_visibility(jd, 0.0, 0.0).alt_deg;
            let anti = moon_visibility(jd, 0.0, 180.0).alt_deg;
            if up > 20.0 && anti < 0.0 {
                found = true;
                assert!(eme_link(jd, (0.0, 0.0), (0.0, 180.0), 144.0, 9.0, 9.0).is_none());
                break;
            }
        }
        assert!(found, "no suitable time found");
    }

    #[test]
    fn some_when_moon_up_and_window_open() {
        let base = 2_460_000.5;
        let mut found = false;
        for h in 0..48 {
            let jd = base + h as f64 / 24.0;
            if moon_visibility(jd, 0.0, 0.0).alt_deg > 20.0 {
                found = true;
                let l = eme_link(jd, (0.0, 0.0), (0.0, 0.0), 144.0, 9.0, 9.0).expect("link");
                assert!((248.0..255.0).contains(&l.loss_db));
                assert!((2.3..2.8).contains(&l.delay_secs));
                // 14 MHz with foF2 9 at 20+ degrees cannot pass.
                assert!(eme_link(jd, (0.0, 0.0), (0.0, 0.0), 14.0, 9.0, 9.0).is_none());
                break;
            }
        }
        assert!(found, "Moon never above 20 degrees");
    }
}
