// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! How well a computer-run (or human-simulated) operator can copy a signal,
//! so a player who calls CQ is answered only when a real station could hear
//! them.
//!
//! - [`Mode`]: Cw, Ft8, Wspr, Rtty, Psk31, Ssb, Am.
//! - [`copy_threshold_db`]: SNR (2500 Hz bandwidth) for ~50% copy.
//! - [`copy_probability`]: logistic copy probability around the threshold.
//! - [`char_error_rate`]: per-character error rate (FT8/WSPR: 0 or 1).
//! - [`garble`]: damages text according to the SNR.
//! - [`rst_report`]: readability/strength/tone style report.
//! - [`s_units_from_dbm`]: IARU S-meter reading (S9 = -73 dBm, 6 dB per unit).
//! - [`effective_snr_with_interference`]: SNR after adding QRM.
//! - [`Copy`] and [`try_copy`]: one-shot "did the operator copy it" draw.
//!
//! Thresholds are typical published figures (ARRL/amateur literature,
//! WSJT-X documentation for FT8 -21 dB and WSPR -29 dB in 2500 Hz), not
//! measurements of any particular receiver.

use crate::rng::Rng;

/// Operating mode of a signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Cw,
    Ft8,
    Wspr,
    Rtty,
    Psk31,
    Ssb,
    Am,
}

/// Result of an attempt to copy a message.
#[derive(Debug, Clone)]
pub struct Copy {
    pub text: String,
    pub ok: bool,
    pub snr_db: f64,
}

/// Minimum SNR (dB, 2500 Hz bandwidth) for about 50% character copy.
///
/// Typical published figures: CW -8 (a skilled bot decoder could do about
/// -12, but the human-like figure is used), FT8 -21, WSPR -29, RTTY +2,
/// PSK31 -8, SSB +6, AM +10.
pub fn copy_threshold_db(mode: Mode) -> f64 {
    match mode {
        Mode::Cw => -8.0,
        Mode::Ft8 => -21.0,
        Mode::Wspr => -29.0,
        Mode::Rtty => 2.0,
        Mode::Psk31 => -8.0,
        Mode::Ssb => 6.0,
        Mode::Am => 10.0,
    }
}

fn is_fec(mode: Mode) -> bool {
    matches!(mode, Mode::Ft8 | Mode::Wspr)
}

/// Logistic scale so that 10%..90% spans `width_db`.
fn logistic_scale(mode: Mode) -> f64 {
    let width = if is_fec(mode) { 3.0 } else { 5.0 };
    width / (2.0 * 9.0_f64.ln())
}

/// Probability of copying a message at the given SNR (2500 Hz).
pub fn copy_probability(mode: Mode, snr_db_2500: f64) -> f64 {
    let d = snr_db_2500 - copy_threshold_db(mode);
    1.0 / (1.0 + (-d / logistic_scale(mode)).exp())
}

/// Per-character error rate: 0 well above threshold, about 0.5 near and
/// below it. FT8 and WSPR are all-or-nothing: 0 or 1.
pub fn char_error_rate(mode: Mode, snr_db_2500: f64) -> f64 {
    let d = snr_db_2500 - copy_threshold_db(mode);
    if is_fec(mode) {
        return if d >= 0.0 { 0.0 } else { 1.0 };
    }
    if d >= 15.0 {
        return 0.0;
    }
    0.5 / (1.0 + ((d - 3.0) / 1.5).exp())
}

/// Similar-sounding Morse neighbours for a character.
fn morse_neighbours(c: char) -> &'static [char] {
    match c {
        'E' => &['I', 'T'],
        'T' => &['E', 'M', 'N'],
        'I' => &['E', 'S'],
        'S' => &['H', 'I'],
        'H' => &['S', '5'],
        'A' => &['N', 'U'],
        'N' => &['A', 'T'],
        'M' => &['T', 'O'],
        'O' => &['M', '0'],
        'U' => &['V', 'A'],
        'V' => &['U', 'B'],
        'B' => &['6', 'V'],
        'D' => &['B', 'N'],
        'R' => &['K', 'L'],
        'K' => &['R', 'N'],
        'L' => &['R', 'F'],
        'F' => &['L', 'U'],
        'W' => &['J', 'P'],
        'G' => &['Z', 'Q'],
        'Z' => &['G'],
        'Q' => &['G'],
        'P' => &['W'],
        'J' => &['W'],
        'X' => &['K'],
        'C' => &['Y'],
        'Y' => &['C'],
        '5' => &['H', '4'],
        '4' => &['5'],
        '0' => &['9', 'O'],
        '9' => &['0'],
        '6' => &['B'],
        _ => &[],
    }
}

/// Damage `text` as heard at the given SNR. FT8/WSPR return the exact text
/// or an empty string.
pub fn garble(text: &str, mode: Mode, snr_db_2500: f64, rng: &mut Rng) -> String {
    if is_fec(mode) {
        let p = copy_probability(mode, snr_db_2500);
        return if rng.uniform() < p {
            text.to_string()
        } else {
            String::new()
        };
    }
    let cer = char_error_rate(mode, snr_db_2500);
    if cer <= 0.0 {
        return text.to_string();
    }
    let chars: Vec<char> = text.chars().collect();
    // Below threshold the end of the message fades out.
    let d = snr_db_2500 - copy_threshold_db(mode);
    let keep = if d < 0.0 {
        let frac = (1.0 + d / 10.0).clamp(0.2, 1.0);
        ((chars.len() as f64) * frac).ceil() as usize
    } else {
        chars.len()
    };
    let mut out = String::new();
    for &c in chars.iter().take(keep) {
        if c == ' ' {
            if rng.uniform() < cer {
                continue; // word gap lost
            }
            out.push(' ');
            continue;
        }
        if rng.uniform() < cer {
            let up = c.to_ascii_uppercase();
            let nb = if mode == Mode::Cw { morse_neighbours(up) } else { &[] };
            if !nb.is_empty() && rng.uniform() < 0.5 {
                let i = ((rng.uniform() * nb.len() as f64) as usize).min(nb.len() - 1);
                out.push(nb[i]);
            } else {
                out.push('?');
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// Readability/strength/tone style report. SSB and AM give two digits
/// ("59"), FT8/WSPR a signed dB figure ("-07").
pub fn rst_report(mode: Mode, snr_db_2500: f64) -> String {
    if is_fec(mode) {
        let v = snr_db_2500.round().clamp(-30.0, 30.0) as i32;
        return format!("{:+03}", v);
    }
    let d = snr_db_2500 - copy_threshold_db(mode);
    let r = if d >= 15.0 {
        5
    } else if d >= 8.0 {
        4
    } else if d >= 3.0 {
        3
    } else if d >= 0.0 {
        2
    } else {
        1
    };
    let s = (((snr_db_2500 + 20.0) / 6.0).floor() as i32).clamp(1, 9);
    match mode {
        Mode::Ssb | Mode::Am => format!("{}{}", r, s),
        _ => format!("{}{}9", r, s),
    }
}

/// IARU S-meter reading: S9 = -73 dBm, 6 dB per S unit, clamped 0..9.
pub fn s_units_from_dbm(dbm: f64) -> u8 {
    if dbm >= -73.0 {
        return 9;
    }
    let s = 9.0 + ((dbm + 73.0) / 6.0).floor();
    s.clamp(0.0, 9.0) as u8
}

/// SNR after adding interference that sits `qrm_db_above_noise` dB above
/// the noise floor (powers add).
pub fn effective_snr_with_interference(snr_db: f64, qrm_db_above_noise: f64) -> f64 {
    let total = 1.0 + 10.0_f64.powf(qrm_db_above_noise / 10.0);
    snr_db - 10.0 * total.log10()
}

/// Try to copy `text`: succeeds with `copy_probability`, then returns the
/// (possibly garbled) text; on failure the text is empty.
pub fn try_copy(text: &str, mode: Mode, snr_db_2500: f64, rng: &mut Rng) -> Copy {
    let p = copy_probability(mode, snr_db_2500);
    if rng.uniform() < p {
        let t = if is_fec(mode) {
            text.to_string()
        } else {
            garble(text, mode, snr_db_2500, rng)
        };
        Copy { text: t, ok: true, snr_db: snr_db_2500 }
    } else {
        Copy { text: String::new(), ok: false, snr_db: snr_db_2500 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Mode; 7] = [
        Mode::Cw,
        Mode::Ft8,
        Mode::Wspr,
        Mode::Rtty,
        Mode::Psk31,
        Mode::Ssb,
        Mode::Am,
    ];

    #[test]
    fn threshold_ordering() {
        assert!(copy_threshold_db(Mode::Ft8) < copy_threshold_db(Mode::Cw));
        assert!(copy_threshold_db(Mode::Cw) < copy_threshold_db(Mode::Ssb));
    }

    #[test]
    fn half_at_threshold_and_monotone() {
        for m in ALL {
            let t = copy_threshold_db(m);
            assert!((copy_probability(m, t) - 0.5).abs() < 1e-9);
            let mut prev = 0.0;
            for i in 0..80 {
                let p = copy_probability(m, t - 20.0 + i as f64 * 0.5);
                assert!(p >= prev);
                prev = p;
            }
        }
    }

    #[test]
    fn text_modes_ten_ninety() {
        for m in [Mode::Cw, Mode::Rtty, Mode::Psk31, Mode::Ssb, Mode::Am] {
            let t = copy_threshold_db(m);
            assert!((copy_probability(m, t + 2.5) - 0.9).abs() < 0.05);
            assert!((copy_probability(m, t - 2.5) - 0.1).abs() < 0.05);
        }
    }

    #[test]
    fn fec_modes_sharp() {
        for m in [Mode::Ft8, Mode::Wspr] {
            let t = copy_threshold_db(m);
            assert!((copy_probability(m, t + 1.5) - 0.9).abs() < 0.05);
            assert!((copy_probability(m, t - 1.5) - 0.1).abs() < 0.05);
            assert_eq!(char_error_rate(m, t + 1.0), 0.0);
            assert_eq!(char_error_rate(m, t - 1.0), 1.0);
        }
    }

    #[test]
    fn garble_intact_when_strong() {
        let mut rng = Rng::new(1);
        let text = "CQ CQ DE W1AW K";
        for _ in 0..100 {
            assert_eq!(garble(text, Mode::Cw, 20.0, &mut rng), text);
        }
    }

    #[test]
    fn garble_damages_about_half_near_threshold() {
        let mut rng = Rng::new(7);
        let text = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
        let mut bad = 0usize;
        let mut total = 0usize;
        for _ in 0..2000 {
            let g = garble(text, Mode::Cw, copy_threshold_db(Mode::Cw), &mut rng);
            assert_eq!(g.chars().count(), text.chars().count());
            for (a, b) in text.chars().zip(g.chars()) {
                total += 1;
                if a != b {
                    bad += 1;
                }
            }
        }
        let frac = bad as f64 / total as f64;
        assert!(frac > 0.25 && frac < 0.65, "frac {}", frac);
    }

    #[test]
    fn garble_deterministic_per_seed() {
        let text = "CQ DE K1ABC 599 TU";
        let mut a = Rng::new(42);
        let mut b = Rng::new(42);
        for snr in [-12.0, -8.0, -4.0, 5.0] {
            assert_eq!(
                garble(text, Mode::Cw, snr, &mut a),
                garble(text, Mode::Cw, snr, &mut b)
            );
        }
    }

    #[test]
    fn fec_garble_exact_or_empty() {
        let mut rng = Rng::new(3);
        for _ in 0..50 {
            let g = garble("CQ K1ABC FN42", Mode::Ft8, -21.0, &mut rng);
            assert!(g.is_empty() || g == "CQ K1ABC FN42");
        }
    }

    #[test]
    fn s_units_table() {
        assert_eq!(s_units_from_dbm(-73.0), 9);
        assert_eq!(s_units_from_dbm(-79.0), 8);
        assert_eq!(s_units_from_dbm(-121.0), 1);
        assert_eq!(s_units_from_dbm(-130.0), 0);
        assert_eq!(s_units_from_dbm(-40.0), 9);
    }

    #[test]
    fn rst_reports() {
        assert_eq!(rst_report(Mode::Cw, 40.0), "599");
        assert_eq!(rst_report(Mode::Ssb, 40.0), "59");
        assert_eq!(rst_report(Mode::Ft8, -7.0), "-07");
        let weak = rst_report(Mode::Cw, -5.0);
        assert!(weak < "599".to_string());
        assert_ne!(weak, "599");
    }

    #[test]
    fn interference_lowers_snr() {
        let e = effective_snr_with_interference(10.0, 0.0);
        assert!((e - (10.0 - 10.0 * 2.0_f64.log10())).abs() < 1e-9);
        assert!(effective_snr_with_interference(10.0, 20.0) < 0.0);
    }

    #[test]
    fn try_copy_statistics() {
        let mut rng = Rng::new(5);
        let mut ok = 0;
        for _ in 0..1000 {
            if try_copy("CQ", Mode::Ft8, -21.0, &mut rng).ok {
                ok += 1;
            }
        }
        assert!(ok > 400 && ok < 600);
    }
}
