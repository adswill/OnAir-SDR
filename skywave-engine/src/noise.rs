// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Radio noise after ITU-R P.372: man-made and galactic noise.
//!
//! External noise figure Fam (dB above kT0 b) is `c - d * log10(f_MHz)`.
//! The constants below are the median values published in ITU-R Rec. P.372
//! (man-made noise by environment, and galactic noise). Check them against the
//! current edition before any release. Atmospheric (lightning) noise is left for
//! a later level.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Environment {
    City,
    Residential,
    Rural,
    QuietRural,
}

impl Environment {
    pub fn parse(s: &str) -> Option<Environment> {
        match s.to_ascii_lowercase().as_str() {
            "city" => Some(Environment::City),
            "residential" => Some(Environment::Residential),
            "rural" => Some(Environment::Rural),
            "quiet" | "quiet-rural" | "quietrural" => Some(Environment::QuietRural),
            _ => None,
        }
    }

    /// (c, d) of Fam = c - d log10(f_MHz).
    fn coefficients(self) -> (f64, f64) {
        match self {
            Environment::City => (76.8, 27.7),
            Environment::Residential => (72.5, 27.7),
            Environment::Rural => (67.2, 27.7),
            Environment::QuietRural => (53.6, 28.6),
        }
    }
}

/// Median man-made noise figure in dB.
pub fn man_made_fam_db(env: Environment, f_mhz: f64) -> f64 {
    let (c, d) = env.coefficients();
    c - d * f_mhz.log10()
}

/// Median galactic noise figure in dB.
pub fn galactic_fam_db(f_mhz: f64) -> f64 {
    52.0 - 23.0 * f_mhz.log10()
}

/// Man-made and galactic noise added as powers, in dB.
pub fn combined_fam_db(env: Environment, f_mhz: f64) -> f64 {
    let a = man_made_fam_db(env, f_mhz);
    let g = galactic_fam_db(f_mhz);
    10.0 * (10f64.powf(a / 10.0) + 10f64.powf(g / 10.0)).log10()
}

/// Noise power in dBW in a bandwidth: Fam + 10 log10(B) + 10 log10(k T0),
/// with k T0 = -204 dBW/Hz.
pub fn noise_power_dbw(fam_db: f64, bandwidth_hz: f64) -> f64 {
    fam_db + 10.0 * bandwidth_hz.log10() - 204.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn man_made_noise_at_1_mhz_equals_the_c_constant() {
        assert!((man_made_fam_db(Environment::City, 1.0) - 76.8).abs() < 1e-9);
        assert!((man_made_fam_db(Environment::Residential, 1.0) - 72.5).abs() < 1e-9);
        assert!((man_made_fam_db(Environment::Rural, 1.0) - 67.2).abs() < 1e-9);
        assert!((man_made_fam_db(Environment::QuietRural, 1.0) - 53.6).abs() < 1e-9);
    }

    #[test]
    fn quiet_rural_at_10_mhz() {
        // 53.6 - 28.6 * log10(10) = 25.0 dB
        assert!((man_made_fam_db(Environment::QuietRural, 10.0) - 25.0).abs() < 1e-9);
    }

    #[test]
    fn residential_at_7_mhz() {
        // 72.5 - 27.7 * 0.845098 = 49.09 dB
        assert!((man_made_fam_db(Environment::Residential, 7.0) - 49.09).abs() < 0.01);
    }

    #[test]
    fn galactic_noise_at_10_mhz_is_29_db() {
        assert!((galactic_fam_db(10.0) - 29.0).abs() < 1e-9);
    }

    #[test]
    fn noise_falls_with_frequency() {
        assert!(man_made_fam_db(Environment::City, 3.5) > man_made_fam_db(Environment::City, 14.0));
        assert!(galactic_fam_db(3.5) > galactic_fam_db(14.0));
    }

    #[test]
    fn two_equal_powers_add_three_db() {
        // Choose a frequency where both are equal (solve numerically by scanning).
        let mut best = (f64::MAX, 0.0);
        let mut f = 0.5;
        while f < 100.0 {
            let diff = (man_made_fam_db(Environment::QuietRural, f) - galactic_fam_db(f)).abs();
            if diff < best.0 {
                best = (diff, f);
            }
            f += 0.001;
        }
        let f = best.1;
        let a = man_made_fam_db(Environment::QuietRural, f);
        let sum = combined_fam_db(Environment::QuietRural, f);
        assert!((sum - a - 3.0103).abs() < 0.02, "{sum} {a} at {f}");
    }

    #[test]
    fn thermal_floor_in_2400_hz() {
        // Fam = 0 dB: kT0 B = -204 + 33.8 = -170.2 dBW.
        assert!((noise_power_dbw(0.0, 2400.0) + 170.2).abs() < 0.01);
    }

    #[test]
    fn parse_names() {
        assert_eq!(Environment::parse("City"), Some(Environment::City));
        assert_eq!(Environment::parse("quiet"), Some(Environment::QuietRural));
        assert_eq!(Environment::parse("moon"), None);
    }
}
