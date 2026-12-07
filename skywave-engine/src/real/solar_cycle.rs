// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Realistic default solar and geomagnetic activity for any date.
//!
//! - `smoothed_ssn(year, month)`: 13-month smoothed sunspot number from an
//!   embedded table (2008-01 to 2026-06), with an 11-year sinusoidal cycle
//!   model outside the table (blended in smoothly).
//! - `smoothed_ssn_daily(year, day_of_year)`: the same, linearly interpolated
//!   between month midpoints (continuous across month boundaries).
//! - `sfi_from_ssn(ssn)`: 10.7 cm flux regression, 63.7 + 0.728 SSN + 0.00089 SSN^2.
//! - `daily_variation(year, day_of_year, ssn, seed)`: multiplicative 27-day
//!   solar rotation recurrence plus smooth noise (about +-8% at maximum,
//!   +-3% at minimum), deterministic.
//! - `sfi_for(year, day_of_year, seed)`: combined solar flux, clamped 65..300.
//! - `k_index_climatology(day_of_year, seed)`: planetary K with equinoctial
//!   peaks (days ~80 and ~265), mean about 2, occasional storms K 5..7.
//!
//! Data source: the sunspot table is derived from the public SILSO (Royal
//! Observatory of Belgium, sidc.be/SILSO) monthly total sunspot number
//! series V2.0, smoothed with the standard 13-month running mean. Values are
//! APPROXIMATE and rounded to 0.1; the final months (after about 2025-10)
//! use a truncated smoothing window because later monthly values were not
//! yet final, so treat them as an estimate. No network access is used by
//! this code.

/// 13-month smoothed sunspot number, `(year, month, value)`, 2008-01..2026-06.
/// Approximate, derived from public SILSO data (see module docs).
const MONTHLY_SSN: &[(i32, u8, f32)] = &[
    (2008, 1, 7.2), (2008, 2, 6.7), (2008, 3, 6.1), (2008, 4, 5.6), (2008, 5, 5.0), (2008, 6, 4.4), (2008, 7, 4.0), (2008, 8, 3.7), (2008, 9, 3.5), (2008, 10, 3.4), (2008, 11, 3.2), (2008, 12, 3.1),
    (2009, 1, 3.1), (2009, 2, 3.4), (2009, 3, 3.8), (2009, 4, 4.4), (2009, 5, 5.1), (2009, 6, 6.0), (2009, 7, 6.9), (2009, 8, 7.9), (2009, 9, 9.1), (2009, 10, 10.5), (2009, 11, 12.0), (2009, 12, 13.7),
    (2010, 1, 15.4), (2010, 2, 17.0), (2010, 3, 18.6), (2010, 4, 20.4), (2010, 5, 22.6), (2010, 6, 25.0), (2010, 7, 27.5), (2010, 8, 30.2), (2010, 9, 33.0), (2010, 10, 36.2), (2010, 11, 39.8), (2010, 12, 43.9),
    (2011, 1, 48.5), (2011, 2, 53.5), (2011, 3, 58.3), (2011, 4, 62.9), (2011, 5, 67.2), (2011, 6, 71.4), (2011, 7, 75.5), (2011, 8, 79.7), (2011, 9, 83.6), (2011, 10, 86.9), (2011, 11, 89.2), (2011, 12, 90.5),
    (2012, 1, 90.9), (2012, 2, 90.9), (2012, 3, 90.8), (2012, 4, 90.7), (2012, 5, 90.5), (2012, 6, 90.3), (2012, 7, 89.7), (2012, 8, 88.9), (2012, 9, 87.8), (2012, 10, 86.8), (2012, 11, 86.1), (2012, 12, 86.2),
    (2013, 1, 86.8), (2013, 2, 87.8), (2013, 3, 89.1), (2013, 4, 90.8), (2013, 5, 92.5), (2013, 6, 94.1), (2013, 7, 95.9), (2013, 8, 97.8), (2013, 9, 100.1), (2013, 10, 102.7), (2013, 11, 105.2), (2013, 12, 107.3),
    (2014, 1, 109.0), (2014, 2, 110.2), (2014, 3, 110.4), (2014, 4, 109.9), (2014, 5, 109.0), (2014, 6, 107.9), (2014, 7, 106.4), (2014, 8, 104.5), (2014, 9, 102.2), (2014, 10, 99.3), (2014, 11, 96.1), (2014, 12, 92.7),
    (2015, 1, 89.1), (2015, 2, 85.5), (2015, 3, 82.3), (2015, 4, 79.4), (2015, 5, 76.6), (2015, 6, 73.8), (2015, 7, 70.9), (2015, 8, 68.1), (2015, 9, 65.3), (2015, 10, 62.7), (2015, 11, 60.1), (2015, 12, 57.5),
    (2016, 1, 55.0), (2016, 2, 52.5), (2016, 3, 49.9), (2016, 4, 47.2), (2016, 5, 44.5), (2016, 6, 42.0), (2016, 7, 39.6), (2016, 8, 37.4), (2016, 9, 35.3), (2016, 10, 33.3), (2016, 11, 31.5), (2016, 12, 29.8),
    (2017, 1, 28.3), (2017, 2, 26.8), (2017, 3, 25.5), (2017, 4, 24.3), (2017, 5, 23.1), (2017, 6, 21.9), (2017, 7, 20.8), (2017, 8, 19.7), (2017, 9, 18.4), (2017, 10, 17.1), (2017, 11, 15.7), (2017, 12, 14.4),
    (2018, 1, 13.2), (2018, 2, 12.1), (2018, 3, 11.0), (2018, 4, 10.1), (2018, 5, 9.4), (2018, 6, 8.6), (2018, 7, 7.9), (2018, 8, 7.2), (2018, 9, 6.7), (2018, 10, 6.3), (2018, 11, 6.0), (2018, 12, 5.7),
    (2019, 1, 5.4), (2019, 2, 5.1), (2019, 3, 4.8), (2019, 4, 4.5), (2019, 5, 4.2), (2019, 6, 3.8), (2019, 7, 3.5), (2019, 8, 3.2), (2019, 9, 3.1), (2019, 10, 3.0), (2019, 11, 3.0), (2019, 12, 3.3),
    (2020, 1, 3.7), (2020, 2, 4.2), (2020, 3, 4.7), (2020, 4, 5.4), (2020, 5, 6.3), (2020, 6, 7.3), (2020, 7, 8.5), (2020, 8, 9.8), (2020, 9, 11.3), (2020, 10, 13.0), (2020, 11, 14.7), (2020, 12, 16.3),
    (2021, 1, 18.1), (2021, 2, 20.1), (2021, 3, 22.4), (2021, 4, 25.1), (2021, 5, 28.0), (2021, 6, 31.2), (2021, 7, 34.7), (2021, 8, 38.4), (2021, 9, 42.3), (2021, 10, 46.2), (2021, 11, 50.4), (2021, 12, 54.8),
    (2022, 1, 59.3), (2022, 2, 64.0), (2022, 3, 68.7), (2022, 4, 73.3), (2022, 5, 77.6), (2022, 6, 81.9), (2022, 7, 86.2), (2022, 8, 90.6), (2022, 9, 95.0), (2022, 10, 99.3), (2022, 11, 103.3), (2022, 12, 107.1),
    (2023, 1, 110.5), (2023, 2, 113.4), (2023, 3, 115.9), (2023, 4, 118.1), (2023, 5, 120.3), (2023, 6, 122.4), (2023, 7, 124.1), (2023, 8, 125.6), (2023, 9, 127.2), (2023, 10, 129.0), (2023, 11, 130.9), (2023, 12, 133.1),
    (2024, 1, 135.5), (2024, 2, 138.1), (2024, 3, 141.0), (2024, 4, 143.9), (2024, 5, 146.7), (2024, 6, 148.8), (2024, 7, 150.3), (2024, 8, 151.1), (2024, 9, 151.0), (2024, 10, 150.3), (2024, 11, 148.9), (2024, 12, 146.9),
    (2025, 1, 144.4), (2025, 2, 141.4), (2025, 3, 137.9), (2025, 4, 133.8), (2025, 5, 129.5), (2025, 6, 125.6), (2025, 7, 122.0), (2025, 8, 118.6), (2025, 9, 115.2), (2025, 10, 111.6), (2025, 11, 109.7), (2025, 12, 108.0),
    (2026, 1, 106.3), (2026, 2, 104.5), (2026, 3, 102.8), (2026, 4, 101.3), (2026, 5, 100.1), (2026, 6, 98.8),
];

const TABLE_START_YEAR: i32 = 2008;

/// Cycle model: period 11 years, min 5, max 110, anchored at Dec 2019 minimum.
fn model_ssn(index: i64) -> f64 {
    // index = year*12 + month-1; month centre in decimal years.
    let t = (index as f64 + 0.5) / 12.0;
    let anchor = 2019.0 + 11.5 / 12.0;
    let phase = 2.0 * std::f64::consts::PI * (t - anchor) / 11.0;
    5.0 + (110.0 - 5.0) * 0.5 * (1.0 - phase.cos())
}

/// Smoothed SSN for an absolute month index (year*12 + month-1).
fn ssn_at_index(index: i64) -> f64 {
    let start = TABLE_START_YEAR as i64 * 12;
    let rel = index - start;
    let n = MONTHLY_SSN.len() as i64;
    if (0..n).contains(&rel) {
        return MONTHLY_SSN[rel as usize].2 as f64;
    }
    // Outside the table: cycle model, offset-blended so it is continuous at
    // the table edge; the offset decays with a 12-month time constant.
    let (edge_rel, edge_val) = if rel < 0 {
        (0, MONTHLY_SSN[0].2 as f64)
    } else {
        (n - 1, MONTHLY_SSN[(n - 1) as usize].2 as f64)
    };
    let edge_index = start + edge_rel;
    let offset = edge_val - model_ssn(edge_index);
    let dist = (index - edge_index).abs() as f64;
    (model_ssn(index) + offset * (-dist / 12.0).exp()).max(0.0)
}

fn is_leap(year: i32) -> bool {
    (year % 4 == 0 && year % 100 != 0) || year % 400 == 0
}

/// 13-month smoothed sunspot number for a month (1..=12).
pub fn smoothed_ssn(year: i32, month: u8) -> f64 {
    let m = month.clamp(1, 12) as i64;
    ssn_at_index(year as i64 * 12 + m - 1)
}

/// Smoothed SSN for a day of year, linearly interpolated between month centres.
pub fn smoothed_ssn_daily(year: i32, day_of_year: u32) -> f64 {
    let ylen = if is_leap(year) { 366.0 } else { 365.0 };
    let p = (day_of_year.max(1) as f64 - 0.5) / ylen * 12.0 - 0.5;
    let i0 = p.floor();
    let frac = p - i0;
    let base = year as i64 * 12 + i0 as i64;
    ssn_at_index(base) * (1.0 - frac) + ssn_at_index(base + 1) * frac
}

/// 10.7 cm solar flux regression from sunspot number.
pub fn sfi_from_ssn(ssn: f64) -> f64 {
    63.7 + 0.728 * ssn + 0.00089 * ssn * ssn
}

fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Deterministic uniform value in [0, 1).
fn unit(seed: u64, a: u64, b: u64) -> f64 {
    let h = mix(seed ^ mix(a.wrapping_mul(0x0100_0000_01B3) ^ mix(b)));
    (h >> 11) as f64 / (1u64 << 53) as f64
}

/// Multiplicative daily factor: 27-day recurrence plus smooth noise.
pub fn daily_variation(year: i32, day_of_year: u32, ssn: f64, seed: u64) -> f64 {
    let level = ((ssn - 5.0) / 105.0).clamp(0.0, 1.0);
    let rot_amp = 0.03 + 0.05 * level;
    let noise_amp = 0.01 + 0.01 * level;
    // Continuous day count so the recurrence runs through year boundaries.
    let y = year as i64 - 2000;
    let abs_day = y * 365 + (y + 3).div_euclid(4) + day_of_year as i64;
    let phase0 = unit(seed, 1, 0) * std::f64::consts::TAU;
    let ph = std::f64::consts::TAU * (abs_day as f64) / 27.0 + phase0;
    let rot = (ph.sin() + 0.3 * (2.0 * ph + 0.7).sin()) / 1.3;
    // Smooth value noise: knots every 3 days, smoothstep interpolation.
    let k = abs_day.div_euclid(3);
    let f = abs_day.rem_euclid(3) as f64 / 3.0;
    let s = f * f * (3.0 - 2.0 * f);
    let n0 = unit(seed, 2, k as u64) * 2.0 - 1.0;
    let n1 = unit(seed, 2, (k + 1) as u64) * 2.0 - 1.0;
    let noise = n0 * (1.0 - s) + n1 * s;
    1.0 + rot_amp * rot + noise_amp * noise
}

/// Solar flux index for a date, clamped to 65..300.
pub fn sfi_for(year: i32, day_of_year: u32, seed: u64) -> f64 {
    let ssn = smoothed_ssn_daily(year, day_of_year);
    let sfi = sfi_from_ssn(ssn) * daily_variation(year, day_of_year, ssn, seed);
    sfi.clamp(65.0, 300.0)
}

/// Climatological planetary K for a day: semi-annual equinoctial peaks near
/// days 80 and 265, mean about 2, storms (K 5..7) with ~3% daily probability.
pub fn k_index_climatology(day_of_year: u32, seed: u64) -> f64 {
    let d = day_of_year as f64;
    let g = |c: f64| {
        let x = (d - c).rem_euclid(365.25);
        let dd = x.min(365.25 - x);
        (-dd * dd / (2.0 * 30.0 * 30.0)).exp()
    };
    let season = (g(80.0) + g(265.0)).min(1.0);
    let day = day_of_year as u64;
    if unit(seed, 3, day) < 0.03 {
        return 5.0 + 2.0 * unit(seed, 4, day);
    }
    let noise = unit(seed, 5, day) + unit(seed, 6, day) + unit(seed, 7, day) - 1.5;
    (1.5 + season + 1.6 * noise).clamp(0.0, 4.5)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_complete_and_ordered() {
        assert_eq!(MONTHLY_SSN.len(), 18 * 12 + 6);
        for (i, e) in MONTHLY_SSN.iter().enumerate() {
            let idx = TABLE_START_YEAR * 12 + i as i32;
            assert_eq!(e.0 * 12 + e.1 as i32 - 1, idx);
        }
    }

    #[test]
    fn known_extrema() {
        let max24 = smoothed_ssn(2014, 4);
        assert!((80.0..=120.0).contains(&max24), "{max24}");
        assert!(smoothed_ssn(2019, 12) < 10.0);
        assert!(smoothed_ssn(2009, 1) < 10.0);
    }

    #[test]
    fn continuity_at_month_boundaries() {
        for year in [2010, 2014, 2024, 2030] {
            let ylen = if is_leap(year) { 366 } else { 365 };
            for d in 1..ylen {
                let a = smoothed_ssn_daily(year, d);
                let b = smoothed_ssn_daily(year, d + 1);
                assert!((a - b).abs() < 12.0, "{year} day {d}: {a} {b}");
            }
            let a = smoothed_ssn_daily(year, ylen);
            let b = smoothed_ssn_daily(year + 1, 1);
            assert!((a - b).abs() < 12.0, "{year} year end: {a} {b}");
        }
        let a = smoothed_ssn(2026, 6);
        let b = smoothed_ssn(2026, 7);
        assert!((a - b).abs() < 15.0, "{a} {b}");
    }

    #[test]
    fn regression_values() {
        assert!((sfi_from_ssn(0.0) - 63.7).abs() < 1e-9);
        assert!((sfi_from_ssn(100.0) - 145.4).abs() < 1e-9);
    }

    #[test]
    fn sfi_deterministic_and_clamped() {
        for year in 2008..=2040 {
            for doy in (1..=365).step_by(7) {
                let a = sfi_for(year, doy, 42);
                assert_eq!(a, sfi_for(year, doy, 42));
                assert!((65.0..=300.0).contains(&a), "{year} {doy} {a}");
            }
        }
    }

    #[test]
    fn variation_amplitude_scales_with_cycle() {
        let spread = |ssn: f64| {
            let mut lo: f64 = 10.0;
            let mut hi: f64 = 0.0;
            for d in 1..=365 {
                let v = daily_variation(2015, d, ssn, 7);
                lo = lo.min(v);
                hi = hi.max(v);
            }
            hi - lo
        };
        assert!(spread(110.0) > spread(5.0));
        assert!(spread(110.0) < 0.2);
    }

    #[test]
    fn equinox_k_exceeds_solstice() {
        let mean = |doy: u32| (0..300u64).map(|s| k_index_climatology(doy, s)).sum::<f64>() / 300.0;
        let eq = (mean(80) + mean(265)) / 2.0;
        let sol = (mean(172) + mean(355)) / 2.0;
        assert!(eq > sol, "{eq} {sol}");
    }

    #[test]
    fn storm_probability_is_realistic() {
        let mut storms = 0u32;
        let mut total = 0u32;
        let mut sum = 0.0;
        for seed in 0..300u64 {
            for doy in 1..=365u32 {
                let k = k_index_climatology(doy, seed);
                if k >= 5.0 {
                    storms += 1;
                    assert!(k <= 7.0);
                }
                sum += k;
                total += 1;
            }
        }
        let p = storms as f64 / total as f64;
        assert!((0.01..=0.06).contains(&p), "{p}");
        let mean = sum / total as f64;
        assert!((1.5..=2.6).contains(&mean), "{mean}");
    }
}
