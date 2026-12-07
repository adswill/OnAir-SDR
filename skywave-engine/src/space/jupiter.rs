// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Jupiter decametric radio emission as a natural noise source.
//!
//! API SUMMARY
//! - `Window { name, cml_lo, cml_hi, io_lo, io_hi, peak_prob }` and `windows()`
//! - `storm_probability(cml_deg, io_phase_deg) -> f64` (0..1, smooth edges)
//! - `max_frequency_mhz() -> f64` (40.0)
//! - `flux_over_galactic_db(f_mhz, probability_active) -> f64`
//! - `JupiterNoise::new(rate_hz, seed)` and `render_audio(active_level, out)`
//! - `is_active(unix_secs, lat, lon, seed) -> (bool, level)`
//!
//! HONEST NOTE: Jupiter cannot reflect our signals. It is far too distant and
//! its radio output is a natural, non-reflective source. In this simulator it
//! only adds noise to the receiver, like the "waves on a beach" hiss that
//! amateur radio astronomers (NASA Radio Jove) record near 20 MHz.
//!
//! Science summary (public sources: NASA Radio Jove "decametric" science
//! brief, Marques et al. 2017, A&A 604, A17): Jupiter's decametric (DAM)
//! emission appears between about 10 and 40 MHz and is never heard above
//! about 40 MHz (the maximum cyclotron frequency of its magnetic field).
//! Radio Jove receivers work near 20.1 MHz. Emission is classed as Io-related
//! (Io-A, Io-B from the northern hemisphere, Io-C, Io-D from the southern) or
//! non-Io-related (non-Io-A, non-Io-C...), which occur at CML intervals
//! regardless of Io's phase. Io phase is 0 when Io is directly behind Jupiter
//! as seen from Earth. Io-A has the highest chance of being heard.
//! L-bursts last seconds (slow, wave-like swells); S-bursts last milliseconds
//! (rapid clicks that drift in frequency). Storms last minutes to hours.
//!
//! The exact box boundaries are only in plots in the sources I could read, so
//! every CML / Io-phase window below is APPROXIMATE (see per-window notes).

use crate::rng::Rng;
use crate::space::ephemeris::*;

/// One CML / Io-phase box where storms are more likely.
#[derive(Debug, Clone, Copy)]
pub struct Window {
    pub name: &'static str,
    pub cml_lo: f64,
    pub cml_hi: f64,
    pub io_lo: f64,
    pub io_hi: f64,
    pub peak_prob: f64,
}

// Ranges in degrees; lo > hi would mean wrap through 360. A span of 360 or
// more (lo = 0, hi = 360) means "any value".
static WINDOWS: [Window; 5] = [
    // Io-A: strongest, most commonly heard. APPROXIMATE boundaries
    // (not confirmed numerically from the sources read).
    Window { name: "Io-A", cml_lo: 200.0, cml_hi: 270.0, io_lo: 195.0, io_hi: 250.0, peak_prob: 0.8 },
    // Io-B: APPROXIMATE boundaries (not confirmed).
    Window { name: "Io-B", cml_lo: 100.0, cml_hi: 190.0, io_lo: 80.0, io_hi: 125.0, peak_prob: 0.6 },
    // Io-C: southern source, onset near CML 230 reported at low frequencies
    // (LWA1); main box APPROXIMATE (not confirmed).
    Window { name: "Io-C", cml_lo: 290.0, cml_hi: 350.0, io_lo: 220.0, io_hi: 260.0, peak_prob: 0.4 },
    // Io-D: APPROXIMATE boundaries (not confirmed).
    Window { name: "Io-D", cml_lo: 0.0, cml_hi: 100.0, io_lo: 80.0, io_hi: 130.0, peak_prob: 0.3 },
    // non-Io-A: independent of Io phase (vertical stripe in the plots),
    // CML range APPROXIMATE (not confirmed).
    Window { name: "non-Io-A", cml_lo: 150.0, cml_hi: 250.0, io_lo: 0.0, io_hi: 360.0, peak_prob: 0.25 },
];

/// Width in degrees of the smooth fall-off outside a window.
const EDGE_DEG: f64 = 15.0;

pub fn windows() -> &'static [Window] {
    &WINDOWS
}

/// Degrees outside the circular interval [lo, hi] (0 when inside).
fn outside_deg(x: f64, lo: f64, hi: f64) -> f64 {
    let span = (hi - lo).rem_euclid(360.0);
    if hi - lo >= 360.0 {
        return 0.0;
    }
    let off = (x - lo).rem_euclid(360.0);
    if off <= span {
        0.0
    } else {
        (off - span).min(360.0 - off)
    }
}

fn edge_weight(d: f64) -> f64 {
    if d <= 0.0 {
        1.0
    } else if d >= EDGE_DEG {
        0.0
    } else {
        let t = d / EDGE_DEG;
        1.0 - t * t * (3.0 - 2.0 * t)
    }
}

/// Probability (0..1) of a Jupiter storm for this CML and Io phase.
pub fn storm_probability(cml_deg: f64, io_phase_deg: f64) -> f64 {
    let mut best: f64 = 0.0;
    for w in windows() {
        let wc = edge_weight(outside_deg(cml_deg, w.cml_lo, w.cml_hi));
        let wi = edge_weight(outside_deg(io_phase_deg, w.io_lo, w.io_hi));
        best = best.max(w.peak_prob * wc * wi);
    }
    best.clamp(0.0, 1.0)
}

/// Emission is never heard above about 40 MHz.
pub fn max_frequency_mhz() -> f64 {
    40.0
}

/// Jupiter flux relative to galactic noise, dB. 0 when quiet.
pub fn flux_over_galactic_db(f_mhz: f64, probability_active: bool) -> f64 {
    if !probability_active || f_mhz <= 0.0 || f_mhz >= max_frequency_mhz() {
        return 0.0;
    }
    // Plateau 18..22 MHz, Gaussian shoulders, sharp logistic edges.
    let shoulder = if f_mhz < 18.0 {
        let d = (18.0 - f_mhz) / 6.0;
        (-d * d).exp()
    } else if f_mhz > 22.0 {
        let d = (f_mhz - 22.0) / 9.0;
        (-d * d).exp()
    } else {
        1.0
    };
    let low_edge = 1.0 / (1.0 + ((9.0 - f_mhz) / 0.7).exp());
    let high_edge = 1.0 / (1.0 + ((f_mhz - 36.0) / 0.8).exp());
    15.0 * shoulder * low_edge * high_edge
}

/// Length of a storm block in seconds (storm state persists this long).
const BLOCK_SECS: f64 = 1800.0;

fn jd_from_unix(unix_secs: f64) -> f64 {
    unix_secs / 86400.0 + 2_440_587.5
}

/// Storm state of one time block, before the horizon check.
fn block_state(block: i64, seed: u64) -> (bool, f64) {
    let centre = (block as f64 + 0.5) * BLOCK_SECS;
    let jd = jd_from_unix(centre);
    let p = storm_probability(jupiter_cml_deg(jd), io_phase_deg(jd));
    let mut rng = Rng::new(seed ^ (block as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let draw = rng.uniform();
    let lvl = 0.3 + 0.7 * rng.uniform();
    if draw < p {
        (true, lvl)
    } else {
        (false, 0.0)
    }
}

/// (active, level 0..1) at a time and place. The draw is fixed for each
/// 30 minute block, and Jupiter must be above 5 degrees at the receiver.
pub fn is_active(unix_secs: f64, lat: f64, lon: f64, seed: u64) -> (bool, f64) {
    let jd = jd_from_unix(unix_secs);
    let eq = jupiter_equatorial(jd);
    let (alt, _az) = alt_az(&eq, jd, lat, lon);
    if alt <= 5.0 {
        return (false, 0.0);
    }
    let block = (unix_secs / BLOCK_SECS).floor() as i64;
    block_state(block, seed)
}

/// Generator of the Jupiter sound: L-bursts as slow swelling noise bursts
/// (waves on a beach) and S-bursts as rapid, pitch-drifting clicks.
pub struct JupiterNoise {
    rate: f64,
    rng: Rng,
    lp: f64,
    // L-burst envelope
    l_pos: usize,
    l_len: usize,
    l_gap: usize,
    // S-burst
    s_pos: usize,
    s_len: usize,
    s_gap: usize,
    s_phase: f64,
    s_f0: f64,
    s_drift: f64,
}

impl JupiterNoise {
    pub fn new(rate_hz: f64, seed: u64) -> JupiterNoise {
        let mut rng = Rng::new(seed);
        let l_gap = (rng.uniform() * 0.5 * rate_hz) as usize;
        JupiterNoise {
            rate: rate_hz.max(1.0),
            rng,
            lp: 0.0,
            l_pos: 0,
            l_len: 0,
            l_gap,
            s_pos: 0,
            s_len: 0,
            s_gap: (0.05 * rate_hz) as usize,
            s_phase: 0.0,
            s_f0: 1500.0,
            s_drift: -2000.0,
        }
    }

    pub fn render_audio(&mut self, active_level: f64, out: &mut [f32]) {
        let level = active_level.clamp(0.0, 1.0);
        if level <= 0.0 {
            for o in out.iter_mut() {
                *o = 0.0;
            }
            return;
        }
        let sr = self.rate;
        for o in out.iter_mut() {
            // L-burst scheduling: 0.5..5 s bursts separated by gaps.
            if self.l_pos >= self.l_len {
                if self.l_gap > 0 {
                    self.l_gap -= 1;
                } else {
                    self.l_len = ((0.5 + 4.5 * self.rng.uniform()) * sr) as usize + 1;
                    self.l_pos = 0;
                    self.l_gap = ((0.1 + 1.5 * self.rng.uniform()) * sr) as usize;
                }
            }
            let env = if self.l_pos < self.l_len {
                let x = std::f64::consts::PI * self.l_pos as f64 / self.l_len as f64;
                self.l_pos += 1;
                // Slow swell, sharpened a bit so the crest is wave-like.
                x.sin().powi(2)
            } else {
                0.0
            };
            let n = self.rng.gaussian();
            self.lp += 0.35 * (n - self.lp);
            let mut v = level * (0.04 * n + 0.30 * env * self.lp * 2.0);

            // S-bursts: only when the storm is strong.
            if level > 0.6 {
                if self.s_pos >= self.s_len {
                    if self.s_gap > 0 {
                        self.s_gap -= 1;
                    } else {
                        self.s_len = ((0.010 + 0.040 * self.rng.uniform()) * sr) as usize + 1;
                        self.s_pos = 0;
                        self.s_gap = ((0.02 + 0.12 * self.rng.uniform()) * sr) as usize;
                        // Pitch random walk between bursts, plus a down-chirp.
                        self.s_f0 = (self.s_f0 + 300.0 * self.rng.gaussian()).clamp(800.0, 3000.0);
                        self.s_drift = -1000.0 - 3000.0 * self.rng.uniform();
                    }
                }
                if self.s_pos < self.s_len {
                    let t = self.s_pos as f64 / sr;
                    let frac = self.s_pos as f64 / self.s_len as f64;
                    let hann = (std::f64::consts::PI * frac).sin().powi(2);
                    let f = (self.s_f0 + self.s_drift * t).max(100.0);
                    self.s_phase += std::f64::consts::TAU * f / sr;
                    v += (level - 0.6) * 1.5 * hann * self.s_phase.sin();
                    self.s_pos += 1;
                }
            }
            *o = v.clamp(-1.0, 1.0) as f32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn power(level: f64, seed: u64) -> f64 {
        let mut g = JupiterNoise::new(8000.0, seed);
        let mut buf = vec![0.0f32; 8000 * 30];
        g.render_audio(level, &mut buf);
        buf.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>() / buf.len() as f64
    }

    #[test]
    fn probabilities_in_range() {
        for c in (0..360).step_by(5) {
            for i in (0..360).step_by(5) {
                let p = storm_probability(c as f64, i as f64);
                assert!((0.0..=1.0).contains(&p));
            }
        }
    }

    #[test]
    fn zero_outside_all_windows() {
        assert_eq!(storm_probability(320.0, 20.0), 0.0);
    }

    #[test]
    fn high_inside_io_a_and_b() {
        assert!(storm_probability(235.0, 220.0) >= 0.7);
        assert!(storm_probability(145.0, 100.0) >= 0.5);
    }

    #[test]
    fn frequency_cutoff() {
        assert_eq!(max_frequency_mhz(), 40.0);
        assert_eq!(flux_over_galactic_db(41.0, true), 0.0);
        assert!(flux_over_galactic_db(39.0, true) < 1.0);
        let at20 = flux_over_galactic_db(20.0, true);
        assert!((10.0..=20.0).contains(&at20));
        assert!(flux_over_galactic_db(5.0, true) < 1.0);
    }

    #[test]
    fn quiet_gives_zero_db() {
        assert_eq!(flux_over_galactic_db(20.0, false), 0.0);
    }

    #[test]
    fn audio_deterministic_per_seed() {
        let mut a = JupiterNoise::new(8000.0, 7);
        let mut b = JupiterNoise::new(8000.0, 7);
        let mut c = JupiterNoise::new(8000.0, 8);
        let (mut x, mut y, mut z) = (vec![0.0f32; 4000], vec![0.0f32; 4000], vec![0.0f32; 4000]);
        a.render_audio(0.8, &mut x);
        b.render_audio(0.8, &mut y);
        c.render_audio(0.8, &mut z);
        assert_eq!(x, y);
        assert_ne!(x, z);
    }

    #[test]
    fn silent_at_level_zero() {
        let mut g = JupiterNoise::new(8000.0, 1);
        let mut buf = vec![1.0f32; 1000];
        g.render_audio(0.0, &mut buf);
        assert!(buf.iter().all(|&x| x == 0.0));
    }

    #[test]
    fn power_rises_with_level() {
        let p1 = power(0.2, 3);
        let p2 = power(0.5, 3);
        let p3 = power(0.9, 3);
        assert!(p1 > 0.0 && p2 > p1 && p3 > p2);
    }

    #[test]
    fn false_when_below_horizon() {
        // Scan one day for a moment when Jupiter is below 5 degrees.
        let (lat, lon) = (50.0, 10.0);
        let t0 = 1_700_000_000.0;
        let mut found = false;
        for k in 0..288 {
            let t = t0 + k as f64 * 300.0;
            let jd = jd_from_unix(t);
            let (alt, _) = alt_az(&jupiter_equatorial(jd), jd, lat, lon);
            if alt <= 5.0 {
                found = true;
                for seed in 0..50u64 {
                    assert_eq!(is_active(t, lat, lon, seed), (false, 0.0));
                }
                break;
            }
        }
        assert!(found, "Jupiter should set at some point during a day");
    }

    #[test]
    fn storm_persists_over_block() {
        let block = 1_000_000i64;
        for seed in 0..20u64 {
            let first = block_state(block, seed);
            // The draw for a block does not depend on the time inside it.
            let t_start = block as f64 * BLOCK_SECS + 10.0;
            let t_end = block as f64 * BLOCK_SECS + BLOCK_SECS - 10.0;
            assert_eq!((t_start / BLOCK_SECS).floor() as i64, block);
            assert_eq!((t_end / BLOCK_SECS).floor() as i64, block);
            assert_eq!(first, block_state(block, seed));
            let (a, l) = first;
            if a {
                assert!(l > 0.0 && l <= 1.0);
            } else {
                assert_eq!(l, 0.0);
            }
        }
    }
}
