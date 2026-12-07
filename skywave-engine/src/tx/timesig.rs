// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Server-run automatic broadcasters (all invented, synthetic content).
//! - [`Programme`]: `TimeTicks`, `SpokenDigits { seed, group_len }`,
//!   `Beacon { text, wpm }`, `WeatherTones`.
//! - [`ProgrammeGen::new`]`(programme, sample_rate_hz)` builds a generator.
//! - [`ProgrammeGen::audio_for`]`(utc_secs, n)` returns `n` mono samples
//!   starting at absolute UTC second `utc_secs`. It is stateless in time: the
//!   same `utc_secs` always gives the same samples, so every listener hears
//!   the same broadcast. Output never exceeds 1.0 in magnitude.
//! - [`ProgrammeGen::digits_for_minute`]: the digit groups sent in a minute.
//! - [`default_programmes`]: four invented stations with frequencies in Hz.
//!
//! Programme layouts:
//! - TimeTicks: a 5 ms 1000 Hz tick every second. Second 0 of each minute is
//!   the "minute beep", an 800 ms 1000 Hz tone (no voice). Seconds 29 and 59
//!   carry no tick at all.
//! - SpokenDigits: each minute starts with four 1 s "call" sweeps (500 to
//!   1500 Hz), then `group_len` digits, each a 400 ms two-tone burst followed
//!   by 200 ms of gap (digit d uses a low/high pair from a 4x3 grid). Digits
//!   come from a generator seeded by `seed` and the minute number.
//! - Beacon: Morse of the text at 700 Hz, 5 ms keying edges, repeating.
//! - WeatherTones: alternating 2 s blocks of 1050 Hz and 880 Hz, with the
//!   last 10 s of every minute silent.

use crate::stations::MorseKeyer;
use std::f64::consts::PI;

const EDGE_SECS: f64 = 0.005;
const TICK_HZ: f64 = 1000.0;
const BEACON_HZ: f64 = 700.0;
const DIGIT_LOW: [f64; 4] = [697.0, 770.0, 852.0, 941.0];
const DIGIT_HIGH: [f64; 3] = [1209.0, 1336.0, 1477.0];
const CALL_SWEEPS: usize = 4;
const DIGIT_TONE_SECS: f64 = 0.4;
const DIGIT_SLOT_SECS: f64 = 0.6;

#[derive(Clone, Debug, PartialEq)]
pub enum Programme {
    TimeTicks,
    SpokenDigits { seed: u64, group_len: usize },
    Beacon { text: String, wpm: f64 },
    WeatherTones,
}

pub struct ProgrammeGen {
    programme: Programme,
    sample_rate_hz: f64,
    keyer: Option<MorseKeyer>,
}

fn splitmix(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Linear fade-in/out envelope for a tone of `dur` seconds at local time `t`.
/// Edges are `EDGE_SECS` long but never more than a quarter of the tone: a
/// 5 ms tick with 5 ms edges was a triangle that peaked at half amplitude
/// instead of a tick with a flat top.
fn edge_env(t: f64, dur: f64) -> f64 {
    if t < 0.0 || t >= dur {
        return 0.0;
    }
    let edge = EDGE_SECS.min(dur / 4.0);
    (t / edge).min((dur - t) / edge).clamp(0.0, 1.0)
}

impl ProgrammeGen {
    pub fn new(programme: Programme, sample_rate_hz: f64) -> ProgrammeGen {
        let keyer = match &programme {
            Programme::Beacon { text, wpm } => Some(MorseKeyer::new(text, *wpm)),
            _ => None,
        };
        ProgrammeGen {
            programme,
            sample_rate_hz,
            keyer,
        }
    }

    /// Digits sent during the given minute (minutes since the UTC epoch).
    /// Empty unless the programme is `SpokenDigits`.
    pub fn digits_for_minute(&self, minute: i64) -> Vec<u8> {
        match &self.programme {
            Programme::SpokenDigits { seed, group_len } => {
                let mut state = seed ^ (minute as u64).wrapping_mul(0xD1B5_4A32_D192_ED03);
                (0..*group_len)
                    .map(|_| (splitmix(&mut state) % 10) as u8)
                    .collect()
            }
            _ => Vec::new(),
        }
    }

    /// Mono audio, `n` samples starting at absolute UTC second `utc_secs`.
    pub fn audio_for(&mut self, utc_secs: f64, n: usize) -> Vec<f32> {
        if n == 0 {
            return Vec::new();
        }
        let sr = self.sample_rate_hz;
        let mut out = Vec::with_capacity(n);
        let mut cached_minute = i64::MIN;
        let mut digits: Vec<u8> = Vec::new();
        for i in 0..n {
            let t = utc_secs + i as f64 / sr;
            let v = match &self.programme {
                Programme::TimeTicks => {
                    let sec = t.floor();
                    let frac = t - sec;
                    let s = (sec as i64).rem_euclid(60);
                    // Second 0: 800 ms minute beep. 29 and 59: omitted.
                    let dur = match s {
                        0 => 0.8,
                        29 | 59 => 0.0,
                        _ => 0.005,
                    };
                    0.8 * edge_env(frac, dur) * (2.0 * PI * TICK_HZ * frac).sin()
                }
                Programme::WeatherTones => {
                    let m = t.rem_euclid(60.0);
                    if m >= 50.0 {
                        0.0
                    } else {
                        let block = (m / 2.0).floor();
                        let local = m - block * 2.0;
                        let f = if (block as i64) % 2 == 0 { 1050.0 } else { 880.0 };
                        0.6 * edge_env(local, 2.0) * (2.0 * PI * f * local).sin()
                    }
                }
                Programme::Beacon { .. } => {
                    let keyer = self.keyer.as_ref().unwrap();
                    // Average the key over the preceding 5 ms: linear edges.
                    let mut env = 0.0;
                    for k in 0..=5 {
                        if keyer.keyed(t - k as f64 * 0.001) {
                            env += 1.0;
                        }
                    }
                    env /= 6.0;
                    let ph = t.rem_euclid(1.0) * BEACON_HZ;
                    0.8 * env * (2.0 * PI * ph).sin()
                }
                Programme::SpokenDigits { .. } => {
                    let minute = (t / 60.0).floor() as i64;
                    if minute != cached_minute {
                        digits = self.digits_for_minute(minute);
                        cached_minute = minute;
                    }
                    let m = t - minute as f64 * 60.0;
                    let call_secs = CALL_SWEEPS as f64;
                    if m < call_secs {
                        let tau = m - m.floor();
                        let k = 1000.0; // Hz per second
                        let ph = 500.0 * tau + 0.5 * k * tau * tau;
                        0.6 * edge_env(tau, 1.0) * (2.0 * PI * ph).sin()
                    } else {
                        let r = m - call_secs;
                        let idx = (r / DIGIT_SLOT_SECS).floor() as usize;
                        match digits.get(idx) {
                            Some(&d) => {
                                let local = r - idx as f64 * DIGIT_SLOT_SECS;
                                let lo = DIGIT_LOW[(d / 3) as usize];
                                let hi = DIGIT_HIGH[(d % 3) as usize];
                                0.4 * edge_env(local, DIGIT_TONE_SECS)
                                    * ((2.0 * PI * lo * local).sin() + (2.0 * PI * hi * local).sin())
                            }
                            None => 0.0,
                        }
                    }
                }
            };
            out.push(v as f32);
        }
        out
    }
}

/// Four invented stations: (name, programme, frequency in Hz).
pub fn default_programmes() -> Vec<(String, Programme, f64)> {
    vec![
        (
            "Harbour Time Service".to_string(),
            Programme::TimeTicks,
            6_135_000.0,
        ),
        (
            "Lantern Numbers".to_string(),
            Programme::SpokenDigits {
                seed: 0x1A7E_4C0D,
                group_len: 5,
            },
            9_873_000.0,
        ),
        (
            "Quill Beacon".to_string(),
            Programme::Beacon {
                text: "VVV DE QLB QLB".to_string(),
                wpm: 14.0,
            },
            7_041_000.0,
        ),
        (
            "Coastal Weather Tones".to_string(),
            Programme::WeatherTones,
            12_212_000.0,
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f64 = 8000.0;

    fn mk(p: Programme) -> ProgrammeGen {
        ProgrammeGen::new(p, SR)
    }

    fn rms(x: &[f32]) -> f64 {
        (x.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
    }

    fn digits_prog() -> Programme {
        Programme::SpokenDigits {
            seed: 42,
            group_len: 8,
        }
    }

    #[test]
    fn deterministic_for_same_utc() {
        for p in [
            Programme::TimeTicks,
            digits_prog(),
            Programme::Beacon {
                text: "CQ TEST".to_string(),
                wpm: 20.0,
            },
            Programme::WeatherTones,
        ] {
            let mut a = mk(p.clone());
            let mut b = mk(p);
            let x = a.audio_for(1_700_000_123.25, 4000);
            let _ = a.audio_for(5.0, 100);
            let y = b.audio_for(1_700_000_123.25, 4000);
            let z = a.audio_for(1_700_000_123.25, 4000);
            assert_eq!(x, y);
            assert_eq!(x, z);
        }
    }

    #[test]
    fn different_minute_gives_different_digits() {
        let g = mk(digits_prog());
        let sets: Vec<Vec<u8>> = (0..10).map(|m| g.digits_for_minute(1000 + m)).collect();
        assert!(sets.iter().all(|d| d.len() == 8 && d.iter().all(|&x| x < 10)));
        assert_ne!(sets[0], sets[1]);
        assert!(sets.windows(2).filter(|w| w[0] != w[1]).count() >= 8);
        assert_eq!(g.digits_for_minute(1000), sets[0]);
    }

    #[test]
    fn tick_energy_in_first_5ms_of_each_second() {
        let mut g = mk(Programme::TimeTicks);
        let audio = g.audio_for(100.0, SR as usize * 3);
        for s in 0..3 {
            let base = s * SR as usize;
            let tick = &audio[base..base + (0.005 * SR) as usize];
            let rest = &audio[base + (0.006 * SR) as usize..base + SR as usize];
            assert!(rms(tick) > 0.2, "tick missing at second {s}");
            assert!(rms(rest) < 1e-9, "unexpected audio after tick at second {s}");
        }
    }

    #[test]
    fn minute_beep_is_800ms() {
        let mut g = mk(Programme::TimeTicks);
        let audio = g.audio_for(120.0, SR as usize);
        assert!(rms(&audio[(0.1 * SR) as usize..(0.7 * SR) as usize]) > 0.4);
        assert!(rms(&audio[(0.85 * SR) as usize..]) < 1e-9);
    }

    #[test]
    fn omitted_seconds_are_silent() {
        let mut g = mk(Programme::TimeTicks);
        for utc in [29.0, 59.0, 3600.0 + 29.0, 7200.0 + 59.0] {
            let audio = g.audio_for(utc, SR as usize);
            assert!(audio.iter().all(|&v| v == 0.0), "utc {utc} not silent");
        }
    }

    #[test]
    fn level_never_above_one() {
        for p in [
            Programme::TimeTicks,
            digits_prog(),
            Programme::Beacon {
                text: "TEST 123".to_string(),
                wpm: 25.0,
            },
            Programme::WeatherTones,
        ] {
            let mut g = mk(p);
            let a = g.audio_for(1_700_000_000.0, SR as usize * 70);
            assert!(a.iter().all(|v| v.abs() <= 1.0 && v.is_finite()));
            assert!(a.iter().any(|v| v.abs() > 0.1));
        }
    }

    #[test]
    fn beacon_matches_keyer_units() {
        let (text, wpm) = ("PARIS", 20.0);
        let mut g = mk(Programme::Beacon {
            text: text.to_string(),
            wpm,
        });
        let unit = (1.2 / wpm * SR) as usize; // 480 samples
        let audio = g.audio_for(0.0, unit * 20);
        let keyer = MorseKeyer::new(text, wpm);
        for (i, &on) in keyer.units().iter().take(20).enumerate() {
            let w = &audio[i * unit + unit / 3..i * unit + 2 * unit / 3];
            assert_eq!(rms(w) > 0.2, on, "unit {i}");
        }
    }

    #[test]
    fn zero_samples_is_empty() {
        for p in [Programme::TimeTicks, digits_prog(), Programme::WeatherTones] {
            assert!(mk(p).audio_for(12.0, 0).is_empty());
        }
    }

    #[test]
    fn weather_has_ten_second_silence() {
        let mut g = mk(Programme::WeatherTones);
        let a = g.audio_for(600.0 + 51.0, SR as usize * 8);
        assert!(a.iter().all(|&v| v == 0.0));
        let b = g.audio_for(600.0 + 1.0, SR as usize);
        assert!(rms(&b) > 0.2);
    }

    #[test]
    fn defaults_are_four_with_hf_freqs() {
        let d = default_programmes();
        assert_eq!(d.len(), 4);
        assert!(d.iter().all(|(_, _, f)| *f > 3e6 && *f < 30e6));
    }
}
