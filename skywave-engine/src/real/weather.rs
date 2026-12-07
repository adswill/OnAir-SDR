// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Weather at the receiver and the static it adds to the band.
//!
//! - [`Condition`]: sky condition at a site (Clear, Windy, Rain, Snow, Thunderstorm, Fog).
//! - [`climate_probabilities`]: chance of each condition on a day of the year at a latitude.
//! - [`condition_for`]: deterministic condition for a latitude, day, hour and seed. Hours
//!   0..2, 3..5 and so on form 3-hour blocks that share a condition, and the condition
//!   drifts smoothly from day to day.
//! - [`static_noise_db`]: extra broadband noise floor in dB for a condition.
//! - [`crackle_rate_per_sec`] and [`crackle_level`]: impulsive precipitation static clicks.
//! - [`describe`]: short human-readable label.
//!
//! Physical basis (public knowledge only): charged raindrops and snow particles striking an
//! antenna make precipitation static; a long wire collects more of it and also picks up wind
//! noise from swaying; thunderstorms produce strong crackle; fog and dew add small leakage
//! on insulators. Summer heat shimmer is negligible at HF and is not modelled.

use crate::rng::Rng;

/// Sky condition at a site.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    Clear,
    Windy,
    Rain,
    Snow,
    Thunderstorm,
    Fog,
}

const ALL_CONDITIONS: [Condition; 6] = [
    Condition::Clear,
    Condition::Windy,
    Condition::Rain,
    Condition::Snow,
    Condition::Thunderstorm,
    Condition::Fog,
];

fn clamp01(x: f64) -> f64 {
    x.clamp(0.0, 1.0)
}

fn smoothstep(x: f64) -> f64 {
    let x = clamp01(x);
    x * x * (3.0 - 2.0 * x)
}

/// Probability of each condition on `day_of_year` at latitude `lat_deg`.
///
/// Order of the array: Clear, Windy, Rain, Snow, Thunderstorm, Fog. The entries sum to 1.
pub fn climate_probabilities(lat_deg: f64, day_of_year: u32) -> [f64; 6] {
    let lat = lat_deg.clamp(-90.0, 90.0);
    let abs = lat.abs();

    // 1 at mid-winter of the site's own hemisphere, 0 at mid-summer.
    let phase = (std::f64::consts::TAU * (day_of_year as f64 - 15.0) / 365.0).cos();
    let hemi = if lat < 0.0 { -1.0 } else { 1.0 };
    let winter = clamp01((1.0 + hemi * phase) * 0.5);
    let summer = 1.0 - winter;

    // Latitude bands, each a smooth weight in 0..1.
    let tropical = clamp01((28.0 - abs) / 8.0);
    let desert = clamp01(((abs - 12.0) / 3.0).min((32.0 - abs) / 3.0));
    let midlat = clamp01((abs - 25.0) / 10.0) * clamp01((70.0 - abs) / 10.0);
    let polar = clamp01((abs - 62.0) / 8.0);
    let snow_zone = clamp01((abs - 40.0) / 15.0);

    let clear = 0.45 + 0.35 * desert;
    let windy = 0.12 + 0.10 * (abs / 90.0) + 0.20 * polar;
    let dry_scale = 1.0 - 0.7 * desert;
    // Tropical rain peaks in the wet (summer) monsoon-like season of each hemisphere.
    let rain = (0.08 + 0.25 * tropical * (0.4 + 0.6 * summer) + 0.10 * midlat) * dry_scale;
    // Snow only above 40 degrees, and only in the winter of the site's hemisphere.
    let snow = 0.40 * snow_zone * winter * winter;
    let thunder =
        (0.02 + 0.12 * tropical * (0.4 + 0.6 * summer) + 0.05 * midlat * summer) * dry_scale;
    let fog = 0.03 + 0.04 * midlat;

    let raw = [clear, windy, rain, snow, thunder, fog];
    let total: f64 = raw.iter().sum();
    let mut out = [0.0; 6];
    for (o, r) in out.iter_mut().zip(raw.iter()) {
        *o = r / total;
    }
    out
}

/// Pseudo-random value in [0, 1) fixed by the seed and a day index.
fn knot(seed: u64, k: u64) -> f64 {
    Rng::new(seed ^ k.wrapping_mul(0xD1B5_4A32_D192_ED03)).uniform()
}

/// Condition at a site for a given day, hour and seed.
///
/// `hour_block` is the hour of day; values are taken modulo 24 and grouped into 3-hour
/// blocks (`hour / 3`), so all hours within one block return the same condition. A
/// smooth noise value interpolates between one day's knot and the next, so the
/// condition changes gradually from day to day. Its mapping through the climate
/// probabilities keeps the long-run mix of conditions for the latitude. The
/// interpolation narrows the spread of the noise value somewhat, so the mix is
/// approximate.
pub fn condition_for(lat_deg: f64, day_of_year: u32, hour_block: u32, seed: u64) -> Condition {
    let group = ((hour_block % 24) / 3) as f64;
    let frac = group / 8.0;
    let u0 = knot(seed, day_of_year as u64);
    let u1 = knot(seed, day_of_year as u64 + 1);
    let u = u0 + (u1 - u0) * smoothstep(frac);

    let probs = climate_probabilities(lat_deg, day_of_year);
    let mut acc = 0.0;
    for (p, c) in probs.iter().zip(ALL_CONDITIONS.iter()) {
        acc += p;
        if u < acc {
            return *c;
        }
    }
    Condition::Fog
}

/// Extra broadband noise in dB added by a condition.
///
/// A long wire (more than a few wavelengths of collecting length) gathers more precipitation
/// static and sways more in the wind, so it gets the larger values for those conditions.
pub fn static_noise_db(c: Condition, antenna_is_long_wire: bool) -> f64 {
    match c {
        Condition::Clear => 0.0,
        Condition::Windy => {
            if antenna_is_long_wire {
                4.0
            } else {
                1.0
            }
        }
        Condition::Rain => {
            if antenna_is_long_wire {
                8.0
            } else {
                3.0
            }
        }
        Condition::Snow => {
            if antenna_is_long_wire {
                12.0
            } else {
                5.0
            }
        }
        Condition::Thunderstorm => 6.0,
        Condition::Fog => 1.0,
    }
}

/// Rate of impulsive static clicks per second from precipitation or lightning.
pub fn crackle_rate_per_sec(c: Condition) -> f64 {
    match c {
        Condition::Thunderstorm => 3.0,
        Condition::Snow => 8.0,
        Condition::Rain => 12.0,
        Condition::Clear | Condition::Windy | Condition::Fog => 0.0,
    }
}

/// Strength of each crackle click, 0..1. Rain clicks are tiny ticks.
pub fn crackle_level(c: Condition) -> f64 {
    match c {
        Condition::Clear => 0.0,
        Condition::Windy => 0.1,
        Condition::Rain => 0.2,
        Condition::Snow => 0.45,
        Condition::Thunderstorm => 0.9,
        Condition::Fog => 0.0,
    }
}

/// Short human-readable label for a condition.
pub fn describe(c: Condition) -> &'static str {
    match c {
        Condition::Clear => "clear",
        Condition::Windy => "windy",
        Condition::Rain => "rain",
        Condition::Snow => "snow",
        Condition::Thunderstorm => "thunderstorm",
        Condition::Fog => "fog",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probabilities_sum_to_one() {
        for lat_i in -18..=18 {
            let lat = lat_i as f64 * 5.0;
            for doy in (1..=365).step_by(7) {
                let p = climate_probabilities(lat, doy);
                let sum: f64 = p.iter().sum();
                assert!((sum - 1.0).abs() < 1e-9, "lat {lat} doy {doy} sum {sum}");
                assert!(p.iter().all(|&x| x >= 0.0), "negative at lat {lat} doy {doy}");
            }
        }
    }

    #[test]
    fn snow_impossible_at_equator() {
        for doy in 1..=365 {
            for lat in [-5.0, 0.0, 5.0] {
                let p = climate_probabilities(lat, doy);
                assert_eq!(p[3], 0.0, "snow at lat {lat} doy {doy}");
            }
        }
    }

    #[test]
    fn thunderstorms_likelier_in_tropical_wet_season_than_at_pole() {
        // Northern summer, tropics versus pole.
        let tropics_n = climate_probabilities(10.0, 200)[4];
        let pole_n = climate_probabilities(90.0, 200)[4];
        assert!(tropics_n > pole_n, "north: {tropics_n} vs {pole_n}");
        // Southern summer (northern winter), tropics versus pole.
        let tropics_s = climate_probabilities(-10.0, 15)[4];
        let pole_s = climate_probabilities(-90.0, 15)[4];
        assert!(tropics_s > pole_s, "south: {tropics_s} vs {pole_s}");
    }

    #[test]
    fn desert_latitudes_are_mostly_clear() {
        let p = climate_probabilities(23.0, 100);
        assert!(p[0] > 0.5, "clear {}", p[0]);
    }

    #[test]
    fn condition_is_deterministic() {
        for seed in [1u64, 42, 9999] {
            for doy in [1u32, 100, 300] {
                for hour in 0..24 {
                    let a = condition_for(47.0, doy, hour, seed);
                    let b = condition_for(47.0, doy, hour, seed);
                    assert_eq!(a, b);
                }
            }
        }
    }

    #[test]
    fn condition_persists_within_three_hour_blocks() {
        for seed in [3u64, 77] {
            for doy in [20u32, 180] {
                for block_start in [0u32, 3, 6, 9, 12, 15, 18, 21] {
                    let first = condition_for(52.0, doy, block_start, seed);
                    for h in block_start..block_start + 3 {
                        assert_eq!(condition_for(52.0, doy, h, seed), first);
                    }
                }
                // Hours wrap modulo 24.
                assert_eq!(
                    condition_for(52.0, doy, 24, seed),
                    condition_for(52.0, doy, 0, seed)
                );
            }
        }
    }

    #[test]
    fn static_noise_ordering() {
        assert_eq!(static_noise_db(Condition::Clear, false), 0.0);
        assert_eq!(static_noise_db(Condition::Clear, true), 0.0);
        assert!(
            static_noise_db(Condition::Rain, false) > static_noise_db(Condition::Windy, false)
        );
        assert!(
            static_noise_db(Condition::Snow, false) > static_noise_db(Condition::Rain, false)
        );
        assert!(
            static_noise_db(Condition::Thunderstorm, false)
                > static_noise_db(Condition::Rain, false)
        );
    }

    #[test]
    fn long_wire_is_worse_than_other_antennas() {
        assert_eq!(
            static_noise_db(Condition::Clear, true),
            static_noise_db(Condition::Clear, false)
        );
        for c in [Condition::Windy, Condition::Rain, Condition::Snow] {
            assert!(static_noise_db(c, true) > static_noise_db(c, false), "{c:?}");
        }
    }

    #[test]
    fn crackle_rates_and_levels() {
        assert_eq!(crackle_rate_per_sec(Condition::Thunderstorm), 3.0);
        assert_eq!(crackle_rate_per_sec(Condition::Snow), 8.0);
        assert_eq!(crackle_rate_per_sec(Condition::Rain), 12.0);
        assert_eq!(crackle_rate_per_sec(Condition::Clear), 0.0);
        assert_eq!(crackle_rate_per_sec(Condition::Windy), 0.0);
        assert_eq!(crackle_rate_per_sec(Condition::Fog), 0.0);
        for c in ALL_CONDITIONS {
            let l = crackle_level(c);
            assert!((0.0..=1.0).contains(&l), "{c:?} level {l}");
        }
    }

    #[test]
    fn descriptions_are_nonempty() {
        for c in ALL_CONDITIONS {
            assert!(!describe(c).is_empty());
        }
    }
}
