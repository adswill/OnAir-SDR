// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Plain settings and parsing helpers for the app. No GUI code lives here.

use std::net::SocketAddr;

use onair_skywave::fading::Profile;
use onair_skywave::noise::Environment;

pub const MIN_CENTER_HZ: f64 = 100_000.0;
pub const MAX_CENTER_HZ: f64 = 30_000_000.0;
pub const MIN_RATE_HZ: f64 = 100_000.0;
pub const MAX_RATE_HZ: f64 = 3_200_000.0;

/// Keep a centre frequency inside the range the simulator covers.
pub fn clamp_center(hz: f64) -> f64 {
    if hz.is_nan() {
        return MIN_CENTER_HZ;
    }
    hz.clamp(MIN_CENTER_HZ, MAX_CENTER_HZ)
}

/// Keep a sample rate inside what rtl_tcp programs accept.
pub fn clamp_rate(hz: f64) -> f64 {
    if hz.is_nan() {
        return MIN_RATE_HZ;
    }
    hz.clamp(MIN_RATE_HZ, MAX_RATE_HZ)
}

/// Move the centre frequency by one step, staying in range.
pub fn step_center(hz: f64, step_hz: f64, up: bool) -> f64 {
    let step = step_hz.abs();
    clamp_center(if up { hz + step } else { hz - step })
}

#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub center_hz: f64,
    pub rate_hz: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub env: Environment,
    pub fading: Option<Profile>,
    pub rtl_listen: String,
    /// Receive antenna chosen in station setup (kind, height, azimuth).
    pub rx_antenna: onair_skywave::antenna::Antenna,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            center_hz: 7_000_000.0,
            rate_hz: 2_048_000.0,
            lat_deg: 51.5,
            lon_deg: -0.1,
            env: Environment::Residential,
            fading: Some(Profile::MODERATE),
            rtl_listen: "127.0.0.1:1234".to_string(),
            rx_antenna: Default::default(),
        }
    }
}

fn clamp_or(v: f64, lo: f64, hi: f64, fallback: f64) -> f64 {
    if v.is_nan() {
        fallback
    } else {
        v.clamp(lo, hi)
    }
}

impl Settings {
    /// Every value forced into its allowed range.
    pub fn sanitized(self) -> Settings {
        let d = Settings::default();
        Settings {
            center_hz: clamp_center(self.center_hz),
            rate_hz: clamp_rate(self.rate_hz),
            lat_deg: clamp_or(self.lat_deg, -90.0, 90.0, d.lat_deg),
            lon_deg: clamp_or(self.lon_deg, -180.0, 180.0, d.lon_deg),
            ..self
        }
    }
}

/// Check "host:port" text and explain any problem in plain words.
pub fn validate_listen_addr(s: &str) -> Result<SocketAddr, String> {
    let t = s.trim();
    if t.is_empty() {
        return Err("Type an address like 127.0.0.1:1234.".to_string());
    }
    match t.parse::<SocketAddr>() {
        Ok(a) => Ok(a),
        Err(_) => {
            if !t.contains(':') {
                Err("The address needs a port, for example 127.0.0.1:1234.".to_string())
            } else {
                Err("That is not a valid address. Use an IP address and a port, for example 127.0.0.1:1234.".to_string())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamp_center_limits() {
        assert_eq!(clamp_center(7e6), 7e6);
        assert_eq!(clamp_center(10.0), MIN_CENTER_HZ);
        assert_eq!(clamp_center(1e9), MAX_CENTER_HZ);
        assert_eq!(clamp_center(f64::NAN), MIN_CENTER_HZ);
    }

    #[test]
    fn clamp_rate_limits() {
        assert_eq!(clamp_rate(2_048_000.0), 2_048_000.0);
        assert_eq!(clamp_rate(1.0), 100_000.0);
        assert_eq!(clamp_rate(1e9), 3_200_000.0);
        assert_eq!(clamp_rate(f64::NAN), 100_000.0);
    }

    #[test]
    fn step_center_moves_and_clamps() {
        assert_eq!(step_center(7e6, 1000.0, true), 7_001_000.0);
        assert_eq!(step_center(7e6, 1000.0, false), 6_999_000.0);
        assert_eq!(step_center(MAX_CENTER_HZ, 1000.0, true), MAX_CENTER_HZ);
        assert_eq!(step_center(MIN_CENTER_HZ, 1000.0, false), MIN_CENTER_HZ);
        assert_eq!(step_center(7e6, -1000.0, true), 7_001_000.0);
    }

    #[test]
    fn settings_default_values() {
        let s = Settings::default();
        assert_eq!(s.center_hz, 7_000_000.0);
        assert_eq!(s.rate_hz, 2_048_000.0);
        assert_eq!(s.rtl_listen, "127.0.0.1:1234");
        assert_eq!(s.env, Environment::Residential);
        assert_eq!(s.fading, Some(Profile::MODERATE));
        assert_eq!(s.clone().sanitized(), s);
    }

    #[test]
    fn sanitized_clamps_everything() {
        let s = Settings {
            center_hz: 1e12,
            rate_hz: 5.0,
            lat_deg: 200.0,
            lon_deg: -400.0,
            ..Settings::default()
        }
        .sanitized();
        assert_eq!(s.center_hz, MAX_CENTER_HZ);
        assert_eq!(s.rate_hz, 100_000.0);
        assert_eq!(s.lat_deg, 90.0);
        assert_eq!(s.lon_deg, -180.0);

        let t = Settings {
            lat_deg: f64::NAN,
            ..Settings::default()
        }
        .sanitized();
        assert_eq!(t.lat_deg, 51.5);
    }

    #[test]
    fn listen_addr_validation() {
        assert_eq!(
            validate_listen_addr("127.0.0.1:1234").unwrap().port(),
            1234
        );
        assert!(validate_listen_addr(" 0.0.0.0:80 ").is_ok());
        assert!(validate_listen_addr("[::1]:1234").is_ok());
        assert!(validate_listen_addr("").unwrap_err().contains("address"));
        assert!(validate_listen_addr("127.0.0.1").unwrap_err().contains("port"));
        assert!(validate_listen_addr("abc:1234").is_err());
        assert!(validate_listen_addr("127.0.0.1:99999").is_err());
    }
}
