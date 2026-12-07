// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Small helpers for blocks of unsigned 8-bit I/Q and for the receiver sliders.

use std::time::Duration;

use onair_skywave::cplx::C;

/// Real time covered by one engine block.
pub const TICK: Duration = Duration::from_millis(25);
/// Blocks per second.
pub const TICKS_PER_SEC: f64 = 40.0;

/// Samples (I/Q pairs) in one block: one tick of the stream, even, at least 2.
pub fn block_samples(rate_hz: f64) -> usize {
    (((rate_hz / TICKS_PER_SEC) as usize).max(2)) & !1
}

/// Mean power of an 8-bit I/Q block in dB relative to full scale (a sample of
/// +-127.5 on both axes reads +3 dB).
pub fn block_power_dbfs(iq: &[u8]) -> f32 {
    if iq.is_empty() {
        return -120.0;
    }
    let sum: f64 = iq.iter().map(|&b| ((b as f64 - 127.5) / 127.5).powi(2)).sum();
    (10.0 * (sum / iq.len() as f64 * 2.0 + 1e-12).log10()) as f32
}

/// Add baseband samples scaled by `counts` (I/Q amplitude for a unit sample) to a block.
pub fn add_scaled(buf: &mut [u8], samples: &[C], counts: f64) {
    for (pair, c) in buf.chunks_exact_mut(2).zip(samples) {
        pair[0] = (pair[0] as f64 + c.re * counts).round().clamp(0.0, 255.0) as u8;
        pair[1] = (pair[1] as f64 + c.im * counts).round().clamp(0.0, 255.0) as u8;
    }
}

/// RF gain slider (0..1, 0.5 = unity) to dB: -30 dB to +30 dB.
pub fn rf_gain_db(v: f32) -> f32 {
    (v.clamp(0.0, 1.0) - 0.5) * 60.0
}

/// Squelch slider to an I/Q level threshold in dBFS; `None` when off.
pub fn squelch_threshold_db(v: f32) -> Option<f32> {
    if v <= 0.01 {
        None
    } else {
        Some(-100.0 + v.clamp(0.0, 1.0) * 90.0)
    }
}

/// Output volume after mute.
pub fn effective_volume(volume: f32, muted: bool) -> f32 {
    if muted {
        0.0
    } else {
        volume.clamp(0.0, 1.0)
    }
}

/// Scale 8-bit I/Q around the 127.5 midpoint by `db`, saturating, into `out`.
/// At 0 dB the block is copied unchanged.
pub fn apply_rf_gain(iq: &[u8], db: f32, out: &mut Vec<u8>) {
    out.clear();
    if db == 0.0 {
        out.extend_from_slice(iq);
        return;
    }
    let g = 10f32.powf(db / 20.0);
    out.extend(iq.iter().map(|&b| ((b as f32 - 127.5) * g + 127.5).round().clamp(0.0, 255.0) as u8));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_is_one_tick() {
        assert_eq!(block_samples(2_048_000.0), 51_200);
        assert_eq!(block_samples(100_000.0), 2_500);
        assert_eq!(block_samples(0.0), 2);
        assert_eq!(block_samples(100_015.0) % 2, 0);
        assert!((TICK.as_secs_f64() * TICKS_PER_SEC - 1.0).abs() < 1e-9);
    }

    #[test]
    fn block_power_reads_full_scale_and_silence() {
        assert!(block_power_dbfs(&[127, 128, 127, 128]) < -40.0);
        assert!((block_power_dbfs(&[255, 255, 0, 0]) - 3.0).abs() < 0.1);
        assert_eq!(block_power_dbfs(&[]), -120.0);
    }

    #[test]
    fn add_scaled_clamps() {
        let mut b = [250u8, 5, 127, 127];
        add_scaled(&mut b, &[C::new(1.0, -1.0), C::new(0.5, 0.0)], 70.0);
        assert_eq!(b, [255, 0, 162, 127]);
    }

    #[test]
    fn rx_controls_map_sensibly() {
        assert_eq!(rf_gain_db(0.5), 0.0);
        assert_eq!(rf_gain_db(0.0), -30.0);
        assert_eq!(rf_gain_db(2.0), 30.0);
        assert_eq!(squelch_threshold_db(0.0), None);
        assert_eq!(squelch_threshold_db(1.0), Some(-10.0));
        assert_eq!(effective_volume(0.8, true), 0.0);
        assert_eq!(effective_volume(0.8, false), 0.8);
        assert_eq!(effective_volume(3.0, false), 1.0);
    }

    #[test]
    fn rf_gain_scales_and_saturates() {
        let mut out = Vec::new();
        apply_rf_gain(&[128, 127, 255, 0], 0.0, &mut out);
        assert_eq!(out, vec![128, 127, 255, 0]);
        apply_rf_gain(&[137, 118, 250, 5], -20.0, &mut out);
        assert!(out[0] > 127 && out[0] < 137);
        apply_rf_gain(&[200, 50], 30.0, &mut out);
        assert_eq!(out, vec![255, 0]);
    }
}
