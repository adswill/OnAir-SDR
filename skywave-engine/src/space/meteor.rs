// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Meteor-burst (meteor scatter) propagation.
//!
//! API SUMMARY
//! - [`Shower`], [`showers`]: annual meteor showers (peak day of year, width, ZHR).
//! - [`sporadic_rate_per_hour`]: diurnal sporadic rate, peak 06:00 local, minimum 18:00, 4:1.
//! - [`rate_per_hour`]: usable ping rate for a day, local hour and frequency.
//! - [`Ping`], [`pings`]: Poisson-distributed ping list for a time window and path.
//! - [`ping_gain_at`]: dB improvement over the no-trail case at a given time.
//!
//! Physics (public meteor-burst literature): a meteoroid ablates and leaves an ionised trail
//! that reflects VHF signals for a short time. Underdense trails (line density below about
//! 1e14 electrons/m) decay exponentially in a fraction of a second; overdense trails are
//! stronger and last from about one second to many seconds. More meteors strike the side of
//! the Earth facing its orbital motion, so the sporadic rate peaks near 06:00 local and is
//! lowest near 18:00. Usable path lengths are roughly 800..2200 km. Meteor scatter is mainly
//! a 28 MHz and above effect (practical use is 28..144 MHz); below about 20 MHz the trail
//! cannot be used and this module returns no pings.

use crate::rng::Rng;

/// An annual meteor shower.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shower {
    /// Common name.
    pub name: &'static str,
    /// Day of year of the peak (approximate, 1 = 1 January).
    pub peak_day: u32,
    /// Gaussian width (standard deviation) of the activity profile in days.
    pub width_days: f64,
    /// Zenithal hourly rate (IMO-style published values, meteors per hour).
    pub zhr: f64,
}

const SHOWERS: [Shower; 7] = [
    Shower { name: "Quadrantids", peak_day: 3, width_days: 0.6, zhr: 110.0 },
    Shower { name: "Lyrids", peak_day: 112, width_days: 2.0, zhr: 18.0 },
    Shower { name: "Eta Aquariids", peak_day: 126, width_days: 5.0, zhr: 50.0 },
    Shower { name: "Perseids", peak_day: 224, width_days: 4.0, zhr: 100.0 },
    Shower { name: "Orionids", peak_day: 294, width_days: 4.0, zhr: 20.0 },
    Shower { name: "Leonids", peak_day: 322, width_days: 1.5, zhr: 15.0 },
    Shower { name: "Geminids", peak_day: 348, width_days: 3.0, zhr: 150.0 },
];

/// The built-in table of major annual showers.
pub fn showers() -> &'static [Shower] {
    &SHOWERS
}

/// Mean usable sporadic ping rate per hour at 28 MHz on a nominal 1500 km path.
const SPORADIC_MEAN_PER_HOUR: f64 = 20.0;
/// Diurnal modulation depth: (1 + a) / (1 - a) = 4 gives a = 0.6.
const DIURNAL_DEPTH: f64 = 0.6;
/// Sporadic background expressed as an equivalent ZHR; a shower multiplies the
/// background by 1 + ZHR_profile / this value (a documented approximation).
const SPORADIC_ZHR_EQUIV: f64 = 25.0;
/// Usable meteor scatter frequency range, MHz.
const F_MIN_MHZ: f64 = 20.0;
const F_MAX_MHZ: f64 = 150.0;
/// Reference frequency of the rate model, MHz.
const F_REF_MHZ: f64 = 28.0;
/// Usable path distance range, km.
const DIST_MIN_KM: f64 = 800.0;
const DIST_MAX_KM: f64 = 2200.0;
/// Mean underdense duration at the reference frequency, seconds.
const UNDERDENSE_MEAN_S: f64 = 0.2;
/// Fraction of events that are overdense.
const OVERDENSE_FRACTION: f64 = 0.05;
/// Overdense pings always have at least this peak improvement; underdense stay below it.
const OVERDENSE_MIN_DB: f64 = 18.0;

/// Sporadic ping rate per hour at 28 MHz as a function of local solar time in hours.
/// Sinusoid with maximum at 06:00 and minimum at 18:00; max/min ratio is 4.
pub fn sporadic_rate_per_hour(local_hours: f64) -> f64 {
    let phase = 2.0 * std::f64::consts::PI * (local_hours - 6.0) / 24.0;
    SPORADIC_MEAN_PER_HOUR * (1.0 + DIURNAL_DEPTH * phase.cos())
}

fn shower_boost(day_of_year: u32) -> f64 {
    let mut boost = 0.0;
    for s in showers() {
        let d = (day_of_year as f64 - s.peak_day as f64 + 182.5).rem_euclid(365.0) - 182.5;
        let profile = (-0.5 * (d / s.width_days).powi(2)).exp();
        boost += s.zhr * profile / SPORADIC_ZHR_EQUIV;
    }
    boost
}

/// Usable ping rate per hour (sporadic plus showers) for the given day, local hour and
/// frequency. The rate is scaled by (28/f)^2.5 as a documented approximation (the ping
/// rate falls steeply with frequency); frequencies below 28 MHz are not boosted so that
/// 28 MHz has the most pings. Outside 20..150 MHz the result is 0: meteor scatter is
/// mainly a 28 MHz and above effect.
pub fn rate_per_hour(day_of_year: u32, local_hours: f64, f_mhz: f64) -> f64 {
    if !(F_MIN_MHZ..=F_MAX_MHZ).contains(&f_mhz) {
        return 0.0;
    }
    let scale = (F_REF_MHZ / f_mhz.max(F_REF_MHZ)).powf(2.5);
    sporadic_rate_per_hour(local_hours) * (1.0 + shower_boost(day_of_year)) * scale
}

/// One usable meteor ping.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ping {
    /// Start time in seconds from the beginning of the window.
    pub start_secs: f64,
    /// Duration in seconds.
    pub duration_secs: f64,
    /// Peak improvement in signal over the no-trail case, dB.
    pub peak_loss_improvement_db: f64,
    /// Doppler shift of the reflected signal, Hz.
    pub doppler_hz: f64,
}

fn exp_sample(rng: &mut Rng) -> f64 {
    -(1.0 - rng.uniform()).max(1e-300).ln()
}

/// Generate the pings in a window starting at `hour_start` (local hours) lasting
/// `duration_hours`. Arrivals are Poisson with the time-varying [`rate_per_hour`]
/// (rate evaluated per 60 s segment). Durations are exponential with mean 0.2 s
/// (underdense) for 95 % of events and uniform 1..10 s for 5 % (overdense), both scaled
/// by (28/f)^2. The path is usable only for `dist_km` in 800..2200; otherwise empty.
pub fn pings(
    day_of_year: u32,
    hour_start: f64,
    duration_hours: f64,
    f_mhz: f64,
    dist_km: f64,
    seed: u64,
) -> Vec<Ping> {
    let mut out = Vec::new();
    if !(DIST_MIN_KM..=DIST_MAX_KM).contains(&dist_km) || duration_hours <= 0.0 {
        return out;
    }
    let mut rng = Rng::new(seed);
    let total = duration_hours * 3600.0;
    let tscale = (F_REF_MHZ / f_mhz).powi(2);
    let seg = 60.0;
    let mut seg_start = 0.0;
    while seg_start < total {
        let seg_len = (total - seg_start).min(seg);
        let mid = seg_start + 0.5 * seg_len;
        let local = (hour_start + mid / 3600.0).rem_euclid(24.0);
        let lambda = rate_per_hour(day_of_year, local, f_mhz) / 3600.0;
        if lambda > 0.0 {
            let mut t = exp_sample(&mut rng) / lambda;
            while t < seg_len {
                let overdense = rng.uniform() < OVERDENSE_FRACTION;
                let (dur, peak) = if overdense {
                    (
                        (1.0 + 9.0 * rng.uniform()) * tscale,
                        OVERDENSE_MIN_DB + 10.0 * rng.uniform(),
                    )
                } else {
                    (
                        UNDERDENSE_MEAN_S * exp_sample(&mut rng) * tscale,
                        6.0 + 11.0 * rng.uniform(),
                    )
                };
                let doppler = rng.gaussian() * 30.0 * (f_mhz / F_REF_MHZ);
                out.push(Ping {
                    start_secs: seg_start + t,
                    duration_secs: dur,
                    peak_loss_improvement_db: peak,
                    doppler_hz: doppler,
                });
                t += exp_sample(&mut rng) / lambda;
            }
        }
        seg_start += seg;
    }
    out
}

/// Signal improvement in dB over the no-trail case at time `t_secs` (0 when no ping is
/// active; the strongest active ping wins). Underdense pings (peak below 18 dB) decay
/// exponentially from the start, reaching about 5 % of the peak at the stated duration.
/// Overdense pings hold the peak for 70 % of the duration, then decay exponentially.
pub fn ping_gain_at(pings: &[Ping], t_secs: f64) -> f64 {
    let mut best = 0.0_f64;
    for p in pings {
        let dt = t_secs - p.start_secs;
        if dt < 0.0 || dt > p.duration_secs || p.duration_secs <= 0.0 {
            continue;
        }
        let g = if p.peak_loss_improvement_db >= OVERDENSE_MIN_DB {
            let plateau = 0.7 * p.duration_secs;
            if dt <= plateau {
                p.peak_loss_improvement_db
            } else {
                let tail = p.duration_secs - plateau;
                p.peak_loss_improvement_db * (-3.0 * (dt - plateau) / tail).exp()
            }
        } else {
            p.peak_loss_improvement_db * (-3.0 * dt / p.duration_secs).exp()
        };
        best = best.max(g);
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic() {
        let a = pings(100, 3.0, 2.0, 50.0, 1500.0, 42);
        let b = pings(100, 3.0, 2.0, 50.0, 1500.0, 42);
        assert_eq!(a, b);
        assert!(!a.is_empty());
    }

    #[test]
    fn geminids_beat_quiet_day() {
        assert!(rate_per_hour(348, 6.0, 28.0) > 3.0 * rate_per_hour(60, 6.0, 28.0));
        assert_eq!(showers().len(), 7);
    }

    #[test]
    fn diurnal_ratio_about_four() {
        let r = sporadic_rate_per_hour(6.0) / sporadic_rate_per_hour(18.0);
        assert!((3.0..=5.0).contains(&r), "ratio {r}");
    }

    #[test]
    fn zero_outside_range() {
        assert_eq!(rate_per_hour(100, 6.0, 7.0), 0.0);
        assert_eq!(rate_per_hour(100, 6.0, 300.0), 0.0);
        assert!(pings(100, 0.0, 10.0, 50.0, 300.0, 1).is_empty());
        assert!(pings(100, 0.0, 10.0, 7.0, 1500.0, 1).is_empty());
    }

    #[test]
    fn duration_scales_with_frequency() {
        let mean = |f: f64| {
            let v = pings(100, 0.0, 200.0, f, 1500.0, 7);
            v.iter().map(|p| p.duration_secs).sum::<f64>() / v.len() as f64
        };
        let ratio = mean(28.0) / mean(56.0);
        assert!((2.5..=6.0).contains(&ratio), "ratio {ratio}");
    }

    #[test]
    fn counts_match_poisson_expectation() {
        let (day, h0, f) = (100, 0.0, 28.0);
        let mut expected = 0.0;
        for m in 0..600 {
            let local = (h0 + (m as f64 + 0.5) / 60.0).rem_euclid(24.0);
            expected += rate_per_hour(day, local, f) / 60.0;
        }
        let n = pings(day, h0, 10.0, f, 1500.0, 99).len() as f64;
        assert!((n - expected).abs() < 5.0 * expected.sqrt(), "n {n} expected {expected}");
    }

    #[test]
    fn gain_decays_after_start() {
        let p = Ping {
            start_secs: 10.0,
            duration_secs: 0.4,
            peak_loss_improvement_db: 12.0,
            doppler_hz: 0.0,
        };
        let v = [p];
        assert_eq!(ping_gain_at(&v, 5.0), 0.0);
        let g0 = ping_gain_at(&v, 10.0);
        let g1 = ping_gain_at(&v, 10.1);
        let g2 = ping_gain_at(&v, 10.3);
        assert!(g0 > g1 && g1 > g2 && g2 > 0.0);
        assert_eq!(ping_gain_at(&v, 11.0), 0.0);
    }
}
