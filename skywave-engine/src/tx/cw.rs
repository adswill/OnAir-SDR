// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! CW (Morse) transmit modulator: on/off key flags in, shaped complex baseband out.
//! The key edge follows a raised cosine so there are no key clicks, and the carrier
//! phase runs continuously whether or not the key is down.

use crate::cplx::C;
use crate::stations::MorseKeyer;
use std::f64::consts::PI;

pub struct CwMod {
    /// Carrier phase step per sample, radians.
    dphi: f64,
    phase: f64,
    /// Key position, 0 (up) to 1 (fully down).
    edge: f64,
    /// Change of `edge` per sample.
    edge_step: f64,
}

impl CwMod {
    pub fn new(sample_rate_hz: f64, tone_offset_hz: f64, rise_ms: f64) -> CwMod {
        let fs = sample_rate_hz.max(1.0);
        let rise_samples = (rise_ms * 1e-3 * fs).max(1.0);
        CwMod {
            dphi: 2.0 * PI * tone_offset_hz / fs,
            phase: 0.0,
            edge: 0.0,
            edge_step: 1.0 / rise_samples,
        }
    }

    /// Append one baseband sample per key flag.
    pub fn process_keys(&mut self, keyed: &[bool], out: &mut Vec<C>) {
        out.reserve(keyed.len());
        for &k in keyed {
            let target = if k { 1.0 } else { 0.0 };
            if self.edge < target {
                self.edge = (self.edge + self.edge_step).min(1.0);
            } else if self.edge > target {
                self.edge = (self.edge - self.edge_step).max(0.0);
            }
            let amp = 0.5 - 0.5 * (PI * self.edge).cos();
            out.push(C::new(amp * self.phase.cos(), amp * self.phase.sin()));
            self.phase += self.dphi;
            if self.phase > PI {
                self.phase -= 2.0 * PI;
            } else if self.phase < -PI {
                self.phase += 2.0 * PI;
            }
        }
    }
}

/// Key flags for `text`, one per sample, at `wpm` (PARIS timing).
pub fn keying_from_text(text: &str, wpm: f64, sample_rate_hz: f64) -> Vec<bool> {
    let keyer = MorseKeyer::new(text, wpm);
    let unit = 1.2 / wpm.max(1.0) * sample_rate_hz;
    let units = keyer.units();
    let mut flags = Vec::with_capacity((units.len() as f64 * unit) as usize + 1);
    for (i, &on) in units.iter().enumerate() {
        // Round the unit boundaries so timing does not drift when `unit` is fractional.
        let a = (i as f64 * unit).round() as usize;
        let b = ((i + 1) as f64 * unit).round() as usize;
        flags.extend(std::iter::repeat(on).take(b - a));
    }
    flags
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(keys: &[bool], fs: f64, f: f64, rise_ms: f64) -> Vec<C> {
        let mut m = CwMod::new(fs, f, rise_ms);
        let mut out = Vec::new();
        m.process_keys(keys, &mut out);
        out
    }

    #[test]
    fn rise_passes_half_amplitude_at_half_rise() {
        let fs = 48_000.0;
        let out = run(&vec![true; 1000], fs, 700.0, 5.0);
        let rise = (0.005 * fs) as usize; // 240
        let a = |i: usize| out[i].norm_sqr().sqrt();
        assert!(a(rise / 2 - 2) < 0.5 && a(rise / 2 + 2) > 0.5);
        assert!(a(0) < 0.01);
    }

    #[test]
    fn steady_state_is_unity_and_off_is_zero() {
        let out = run(&vec![true; 2000], 48_000.0, 700.0, 5.0);
        assert!((out[1999].norm_sqr().sqrt() - 1.0).abs() < 1e-9);
        let off = run(&vec![false; 100], 48_000.0, 700.0, 5.0);
        assert!(off.iter().all(|c| c.norm_sqr() == 0.0));
    }

    #[test]
    fn phase_is_continuous() {
        let mut keys = vec![true; 3000];
        keys.extend(vec![false; 3000]);
        keys.extend(vec![true; 3000]);
        let out = run(&keys, 48_000.0, 700.0, 5.0);
        // Check phase steps where the amplitude is non-negligible.
        for w in out.windows(2) {
            if w[0].norm_sqr() > 1e-6 && w[1].norm_sqr() > 1e-6 {
                let d = w[1].im.atan2(w[1].re) - w[0].im.atan2(w[0].re);
                let d = (d + PI).rem_euclid(2.0 * PI) - PI;
                assert!(d.abs() < 0.1, "phase jump {d}");
            }
        }
    }

    #[test]
    fn keying_run_lengths() {
        let k = keying_from_text("E", 20.0, 8000.0);
        let on = k.iter().take_while(|&&x| x).count();
        assert_eq!(on, 480);
        let off = k[on..].iter().take_while(|&&x| !x).count();
        assert_eq!(off, 480 * 7); // 3 letter gap + 4 trailing units
        assert_eq!(on + off, k.len());
    }

    #[test]
    fn energy_concentrates_at_carrier() {
        let fs = 8000.0;
        let f = 1000.0;
        let n = 4096;
        let out = run(&vec![true; n], fs, f, 5.0);
        let bin = |f0: f64| {
            let (mut re, mut im) = (0.0, 0.0);
            for (i, c) in out.iter().enumerate() {
                let p = -2.0 * PI * f0 * i as f64 / fs;
                re += c.re * p.cos() - c.im * p.sin();
                im += c.re * p.sin() + c.im * p.cos();
            }
            re * re + im * im
        };
        let at = bin(f);
        assert!(at > 100.0 * bin(f + 300.0));
        assert!(at > 100.0 * bin(f - 300.0));
    }
}
