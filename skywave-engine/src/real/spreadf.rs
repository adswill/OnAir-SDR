// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Ionospheric irregularities from public science only: equatorial spread-F,
//! travelling ionospheric disturbances (TIDs) and sunrise/sunset layer movement.
//!
//! - `spread_f_probability(geomag_lat_deg, local_hours, day_of_year, sfi)`:
//!   chance of spread-F; high at the magnetic equator after dusk, near the
//!   equinoxes and at high solar flux, about 2% elsewhere.
//! - `spread_f_doppler_hz(f_mhz)`: Doppler spread, 0.5..3 Hz, scales with frequency.
//! - `spread_f_delay_ms()`: delay spread, 1..3 ms.
//! - `Tid::new(seed)`, `Tid::muf_modulation(t_hours)` (multiplier on foF2),
//!   `Tid::height_modulation_km(t_hours)` (+-10..30 km), `Tid::is_active(t_hours)`:
//!   wave packets of 20..60 minute period lasting 1..3 hours that come and go.
//! - `terminator_enhancement(cos_zenith, f_mhz)`: small 1.0..1.1 multiplier around
//!   sunrise and sunset, strongest just before sunrise.

use crate::rng::Rng;

use std::f64::consts::PI;

/// Probability (0..1) that equatorial spread-F is present.
pub fn spread_f_probability(
    geomag_lat_deg: f64,
    local_hours: f64,
    day_of_year: u32,
    sfi: f64,
) -> f64 {
    const BASE: f64 = 0.02;
    if geomag_lat_deg.abs() >= 20.0 {
        return BASE;
    }
    // Night window 20:00..04:00 local.
    let x = (local_hours - 20.0).rem_euclid(24.0);
    if x >= 8.0 {
        return BASE;
    }
    let night = (PI * x / 8.0).sin().max(0.0).sqrt();
    // Equinox peaks near day 80 and 266, solstice minima.
    let s = 0.5 + 0.5 * (4.0 * PI * (day_of_year as f64 - 80.0) / 365.0).cos();
    let season = 0.25 + 0.75 * s;
    let sf = ((sfi - 70.0) / 130.0).clamp(0.0, 1.0);
    let solar = 0.2 + 0.8 * sf;
    (BASE + 0.78 * night * season * solar).clamp(0.0, 1.0)
}

/// Doppler spread (Hz) under spread-F, 0.5..3 Hz, growing with frequency.
pub fn spread_f_doppler_hz(f_mhz: f64) -> f64 {
    (0.1 * f_mhz).clamp(0.5, 3.0)
}

/// Delay spread (ms) under spread-F.
pub fn spread_f_delay_ms() -> f64 {
    2.0
}

#[derive(Debug, Clone)]
struct Packet {
    start_h: f64,
    dur_h: f64,
    amp: f64,
    period_h: f64,
    phase: f64,
    height_km: f64,
}

/// Cycle length over which TID packets repeat, in hours.
const CYCLE_H: f64 = 48.0;
/// Slot length: at most one packet per slot.
const SLOT_H: f64 = 6.0;

/// Travelling ionospheric disturbance generator (deterministic per seed).
#[derive(Debug, Clone)]
pub struct Tid {
    packets: Vec<Option<Packet>>,
}

impl Tid {
    pub fn new(seed: u64) -> Tid {
        let mut rng = Rng::new(seed);
        let slots = (CYCLE_H / SLOT_H) as usize;
        let mut packets = Vec::with_capacity(slots);
        for i in 0..slots {
            let present = rng.uniform() < 0.75;
            let dur_h = 1.0 + 2.0 * rng.uniform();
            let offset = rng.uniform() * (SLOT_H - dur_h);
            let amp = 0.01 + 0.05 * rng.uniform();
            let period_h = (20.0 + 40.0 * rng.uniform()) / 60.0;
            let phase = 2.0 * PI * rng.uniform();
            let height_km = 10.0 + 20.0 * rng.uniform();
            packets.push(if present {
                Some(Packet {
                    start_h: i as f64 * SLOT_H + offset,
                    dur_h,
                    amp,
                    period_h,
                    phase,
                    height_km,
                })
            } else {
                None
            });
        }
        Tid { packets }
    }

    /// Returns (packet, envelope 0..1, wave value -1..1) at time `t_hours`.
    fn eval(&self, t_hours: f64) -> Option<(&Packet, f64, f64)> {
        let t = t_hours.rem_euclid(CYCLE_H);
        let slot = ((t / SLOT_H) as usize).min(self.packets.len() - 1);
        let p = self.packets[slot].as_ref()?;
        let u = (t - p.start_h) / p.dur_h;
        if !(0.0..=1.0).contains(&u) {
            return None;
        }
        let env = (PI * u).sin().powi(2);
        let wave = (2.0 * PI * t / p.period_h + p.phase).sin();
        Some((p, env, wave))
    }

    /// Multiplier on foF2 (1 +- up to 6%).
    pub fn muf_modulation(&self, t_hours: f64) -> f64 {
        match self.eval(t_hours) {
            Some((p, env, wave)) => 1.0 + p.amp * env * wave,
            None => 1.0,
        }
    }

    /// Layer height perturbation in km (+-10..30 km at packet peak).
    pub fn height_modulation_km(&self, t_hours: f64) -> f64 {
        match self.eval(t_hours) {
            Some((p, env, wave)) => p.height_km * env * wave,
            None => 0.0,
        }
    }

    /// True while a wave packet is present.
    pub fn is_active(&self, t_hours: f64) -> bool {
        self.eval(t_hours).is_some()
    }
}

/// Sunrise/sunset enhancement multiplier, 1.0..1.1; strongest slightly before
/// sunrise (cos_zenith just below 0) and stronger at lower frequencies.
pub fn terminator_enhancement(cos_zenith: f64, f_mhz: f64) -> f64 {
    let d = (cos_zenith + 0.05) / 0.1;
    let shape = (-d * d).exp();
    let fscale = (1.0 - (f_mhz - 2.0) / 28.0).clamp(0.3, 1.0);
    (1.0 + 0.1 * shape * fscale).clamp(1.0, 1.1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equatorial_night_equinox_high_midlat_noon_low() {
        let hi = spread_f_probability(5.0, 22.0, 80, 150.0);
        let lo = spread_f_probability(45.0, 12.0, 80, 150.0);
        assert!(hi > 0.3, "{hi}");
        assert!(lo <= 0.03, "{lo}");
        assert!(spread_f_probability(5.0, 12.0, 172, 150.0) <= 0.03);
    }

    #[test]
    fn scales_with_sfi_and_season() {
        let a = spread_f_probability(0.0, 22.0, 80, 70.0);
        let b = spread_f_probability(0.0, 22.0, 80, 200.0);
        assert!(b > a);
        let sol = spread_f_probability(0.0, 22.0, 172, 150.0);
        let eq = spread_f_probability(0.0, 22.0, 266, 150.0);
        assert!(eq > sol);
    }

    #[test]
    fn doppler_and_delay_ranges() {
        for f in [1.0, 5.0, 10.0, 20.0, 30.0] {
            let d = spread_f_doppler_hz(f);
            assert!((0.5..=3.0).contains(&d));
        }
        assert!(spread_f_doppler_hz(25.0) > spread_f_doppler_hz(8.0));
        let ms = spread_f_delay_ms();
        assert!((1.0..=3.0).contains(&ms));
    }

    #[test]
    fn tid_deterministic_per_seed() {
        let a = Tid::new(7);
        let b = Tid::new(7);
        let c = Tid::new(8);
        let mut differs = false;
        for i in 0..2000 {
            let t = i as f64 * 0.05;
            assert_eq!(a.muf_modulation(t), b.muf_modulation(t));
            assert_eq!(a.height_modulation_km(t), b.height_modulation_km(t));
            if a.muf_modulation(t) != c.muf_modulation(t) {
                differs = true;
            }
        }
        assert!(differs);
    }

    #[test]
    fn modulation_bounded() {
        for seed in 0..20u64 {
            let tid = Tid::new(seed);
            for i in 0..5000 {
                let t = i as f64 * 0.02;
                let m = tid.muf_modulation(t);
                assert!((m - 1.0).abs() <= 0.07, "{m}");
                assert!(tid.height_modulation_km(t).abs() <= 30.0);
            }
        }
    }

    #[test]
    fn wave_has_stated_period() {
        // The middle half of a packet lasts dur/2 and holds about dur/period
        // zero crossings (two per period), so a short packet with a long period
        // legitimately has fewer than 3. Check only packets long enough to
        // hold at least 4 periods-worth of half-cycles (dur/period >= 4 gives
        // >= 3 crossings), over several seeds, and require that some exist.
        let mut checked = 0;
        for seed in 0..20u64 {
            let tid = Tid::new(seed);
            for p in tid.packets.iter().flatten().filter(|p| p.dur_h / p.period_h >= 4.0) {
                let mut crossings = Vec::new();
                let dt = 0.1 / 60.0;
                let mut t = p.start_h + 0.25 * p.dur_h;
                let end = p.start_h + 0.75 * p.dur_h;
                let mut prev = tid.muf_modulation(t) - 1.0;
                while t < end {
                    t += dt;
                    let cur = tid.muf_modulation(t) - 1.0;
                    if prev * cur < 0.0 {
                        crossings.push(t);
                    }
                    prev = cur;
                }
                assert!(crossings.len() >= 3, "seed {seed}: {} crossings", crossings.len());
                for w in crossings.windows(2) {
                    let min = (w[1] - w[0]) * 60.0;
                    // Half the shortest period is 10 min; allow floating-point
                    // slack at both bounds (10 min arrived as 9.99999999999).
                    assert!((10.0 - 1e-6..=30.0 + 1e-6).contains(&min), "{min}");
                    // Spacing is half the stated period.
                    assert!((min - 30.0 * p.period_h).abs() < 0.5, "{min} vs period {}", p.period_h * 60.0);
                }
                checked += 1;
            }
        }
        assert!(checked > 0, "no packet long enough to check");
    }

    #[test]
    fn active_less_than_sixty_percent() {
        let mut active = 0usize;
        let mut total = 0usize;
        for seed in 0..30u64 {
            let tid = Tid::new(seed);
            for i in 0..480 {
                total += 1;
                if tid.is_active(i as f64 * 0.1) {
                    active += 1;
                }
            }
        }
        assert!((active as f64 / total as f64) < 0.6);
        assert!(active > 0);
    }

    #[test]
    fn enhancement_bounds() {
        for i in -100..=100 {
            let e = terminator_enhancement(i as f64 / 100.0, 7.0);
            assert!((1.0..=1.1).contains(&e));
        }
        assert!(terminator_enhancement(-0.05, 5.0) > 1.05);
        assert!(terminator_enhancement(0.9, 5.0) < 1.001);
        assert!(terminator_enhancement(-0.05, 5.0) > terminator_enhancement(-0.05, 25.0));
    }
}
