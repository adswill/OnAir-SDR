// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Interference between stations (public radio theory only).
//!
//! - `adjacent_channel_rejection_db(offset_hz, bw_hz, rolloff_db_per_oct)`: receiver
//!   selectivity. 0 dB inside the passband (|offset| <= bw/2), then a skirt of
//!   `rolloff_db_per_oct` per octave of distance from the band edge, floored at 90 dB.
//! - `spectral_overlap_fraction(f1, bw1, f2, bw2)`: overlap of two rectangular occupied
//!   bandwidths, relative to the wanted one (f1, bw1). Result 0..1.
//! - `heterodyne_hz(f1, f2)`: beat note |f1 - f2|.
//! - `is_audible_whistle(beat_hz)`: true for 50..=5000 Hz.
//! - `splatter_level_dbc(overdrive_db, offset_hz)`: out-of-band products of an overdriven
//!   SSB transmitter. -30 dBc at 1 dB overdrive and 3 kHz offset, -6 dB per octave of
//!   offset, +3 dB per dB of overdrive, clamped to -80..-20 dBc.
//! - `qrm_floor_dbw(powers_dbw)`: power sum of interferers in dBW (empty gives -300).
//! - `effective_snr_db(signal_dbw, noise_dbw, qrm_dbw)`: SNR against noise plus QRM.
//! - `capture_effect(signal_dbw, interferer_dbw, mode_is_fm)`: suppression factor 0..1
//!   of the weaker of two signals.

/// Rejection floor in dB.
const REJECTION_FLOOR_DB: f64 = 90.0;

/// Receiver selectivity in dB. 0 inside the passband (|offset| <= bw/2); outside,
/// `rolloff_db_per_oct * log2(|offset| / (bw/2))`, clamped to 0..90 dB.
pub fn adjacent_channel_rejection_db(offset_hz: f64, bw_hz: f64, rolloff_db_per_oct: f64) -> f64 {
    let half = bw_hz.abs() / 2.0;
    let off = offset_hz.abs();
    if off <= half || half <= 0.0 {
        return 0.0;
    }
    (rolloff_db_per_oct.max(0.0) * (off / half).log2()).clamp(0.0, REJECTION_FLOOR_DB)
}

/// Fraction (0..1) of the wanted signal's bandwidth (f1, bw1) covered by the
/// interferer (f2, bw2). Both are rectangles centred on their frequencies.
pub fn spectral_overlap_fraction(f1: f64, bw1: f64, f2: f64, bw2: f64) -> f64 {
    if bw1 <= 0.0 || bw2 <= 0.0 {
        return 0.0;
    }
    let lo = (f1 - bw1 / 2.0).max(f2 - bw2 / 2.0);
    let hi = (f1 + bw1 / 2.0).min(f2 + bw2 / 2.0);
    ((hi - lo).max(0.0) / bw1).clamp(0.0, 1.0)
}

/// Beat note between two carriers, Hz.
pub fn heterodyne_hz(f1: f64, f2: f64) -> f64 {
    (f1 - f2).abs()
}

/// True when the beat note falls in the audible whistle range 50..=5000 Hz.
pub fn is_audible_whistle(beat_hz: f64) -> bool {
    (50.0..=5000.0).contains(&beat_hz)
}

/// Splatter level in dBc of an overdriven SSB transmitter at a given offset.
pub fn splatter_level_dbc(overdrive_db: f64, offset_hz: f64) -> f64 {
    let off = offset_hz.abs().max(1.0);
    let level = -30.0 + 3.0 * (overdrive_db - 1.0) - 6.0 * (off / 3000.0).log2();
    level.clamp(-80.0, -20.0)
}

/// Power sum of interferers given in dBW; -300 for an empty list.
pub fn qrm_floor_dbw(sum_of_powers_dbw: &[f64]) -> f64 {
    if sum_of_powers_dbw.is_empty() {
        return -300.0;
    }
    let total: f64 = sum_of_powers_dbw.iter().map(|p| 10f64.powf(p / 10.0)).sum();
    10.0 * total.log10()
}

/// Signal-to-(noise + QRM) ratio in dB.
pub fn effective_snr_db(signal_dbw: f64, noise_dbw: f64, qrm_dbw: f64) -> f64 {
    let total = 10f64.powf(noise_dbw / 10.0) + 10f64.powf(qrm_dbw / 10.0);
    signal_dbw - 10.0 * total.log10()
}

/// Suppression factor 0..1 of the weaker signal (0 = unaffected, 1 = fully suppressed).
/// FM: 0 at equal level, 0.6 at 3 dB, 0.98 at 10 dB, 1 beyond (strong capture).
/// AM/SSB: both heard; suppression grows linearly to 1 at 20 dB difference.
pub fn capture_effect(signal_dbw: f64, interferer_dbw: f64, mode_is_fm: bool) -> f64 {
    let d = (signal_dbw - interferer_dbw).abs();
    if mode_is_fm {
        if d <= 3.0 {
            0.6 * d / 3.0
        } else if d <= 10.0 {
            0.6 + 0.38 * (d - 3.0) / 7.0
        } else {
            (0.98 + 0.02 * (d - 10.0) / 5.0).min(1.0)
        }
    } else {
        (d / 20.0).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejection_zero_in_passband_and_monotone() {
        assert_eq!(adjacent_channel_rejection_db(1000.0, 3000.0, 24.0), 0.0);
        let mut prev = 0.0;
        for k in 0..60 {
            let r = adjacent_channel_rejection_db(1500.0 + 200.0 * k as f64, 3000.0, 24.0);
            assert!(r >= prev);
            prev = r;
        }
        assert_eq!(adjacent_channel_rejection_db(1e9, 3000.0, 24.0), 90.0);
    }

    #[test]
    fn overlap_cases() {
        assert!((spectral_overlap_fraction(7e6, 3000.0, 7e6, 3000.0) - 1.0).abs() < 1e-12);
        assert_eq!(spectral_overlap_fraction(7e6, 3000.0, 7.1e6, 3000.0), 0.0);
        assert!((spectral_overlap_fraction(7e6, 3000.0, 7e6 + 1500.0, 3000.0) - 0.5).abs() < 1e-9);
    }

    #[test]
    fn heterodyne_and_whistle() {
        assert!((heterodyne_hz(7.0000e6, 7.0012e6) - 1200.0).abs() < 1e-6);
        assert!(!is_audible_whistle(49.9));
        assert!(is_audible_whistle(50.0));
        assert!(is_audible_whistle(5000.0));
        assert!(!is_audible_whistle(5000.1));
    }

    #[test]
    fn splatter_slopes() {
        assert!((splatter_level_dbc(1.0, 3000.0) + 30.0).abs() < 1e-9);
        let d = splatter_level_dbc(3.0, 3000.0) - splatter_level_dbc(2.0, 3000.0);
        assert!((d - 3.0).abs() < 1e-9);
        let o = splatter_level_dbc(1.0, 6000.0) - splatter_level_dbc(1.0, 3000.0);
        assert!((o + 6.0).abs() < 1e-9);
        assert_eq!(splatter_level_dbc(30.0, 3000.0), -20.0);
        assert_eq!(splatter_level_dbc(1.0, 1e8), -80.0);
    }

    #[test]
    fn power_sum_and_snr() {
        assert!((qrm_floor_dbw(&[-100.0, -100.0]) - (-100.0 + 3.0103)).abs() < 1e-3);
        assert_eq!(qrm_floor_dbw(&[]), -300.0);
        let snr = effective_snr_db(-100.0, -150.0, -110.0);
        assert!((snr - 10.0).abs() < 0.5);
    }

    #[test]
    fn fm_capture_factors() {
        assert!(capture_effect(-100.0, -100.0, true) < 1e-9);
        assert!((capture_effect(-97.0, -100.0, true) - 0.6).abs() < 1e-9);
        assert!(capture_effect(-90.0, -100.0, true) > 0.95);
        assert!(capture_effect(-100.0, -90.0, false) < 0.6);
    }
}
