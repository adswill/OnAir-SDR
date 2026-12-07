// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! One dB scale from the antenna terminals to the display.
//!
//! Everything is referred to dBm at the antenna terminals. Noise comes from
//! ITU-R P.372 (`noise.rs`) scaled by the antenna's coupling, plus the
//! receiver's own noise. The 8-bit stream is then calibrated against that
//! noise floor, so a count-power maps back to dBm with no fudge factor.
//! IARU Region 1 HF: S9 = -73 dBm into 50 ohm, 6 dB per S unit.

use crate::antenna::{efficiency_db, AntennaKind};

pub const S9_DBM: f64 = -73.0;
pub const S0_DBM: f64 = S9_DBM - 54.0;
/// Receiver noise figure of a direct-sampling dongle, dB.
pub const RX_NOISE_FIGURE_DB: f64 = 18.0;

pub fn dbw_to_dbm(dbw: f64) -> f64 {
    dbw + 30.0
}

/// S-meter reading as (S unit 0..=9, dB over S9).
pub fn s_reading(dbm: f64) -> (u32, f64) {
    if dbm >= S9_DBM {
        (9, dbm - S9_DBM)
    } else {
        (((dbm - S0_DBM) / 6.0).floor().clamp(0.0, 9.0) as u32, 0.0)
    }
}

fn power_sum_db(a: f64, b: f64) -> f64 {
    10.0 * (10f64.powf(a / 10.0) + 10f64.powf(b / 10.0)).log10()
}

/// How strongly diffuse external noise couples into an antenna, dB (<= 0).
/// Diffuse noise follows radiation efficiency, not directivity; the small
/// loop's -6 dBi in `antenna.rs` is efficiency too, so it counts here.
pub fn noise_coupling_db(kind: AntennaKind, f_mhz: f64) -> f64 {
    let eff = efficiency_db(kind, f_mhz);
    match kind {
        AntennaKind::MagneticLoop => eff - 6.0,
        _ => eff,
    }
}

/// Noise power at the antenna terminals in dBm for external noise figure
/// `ext_fam_db` (P.372 Fam), antenna coupling and receiver noise.
pub fn terminal_noise_dbm(ext_fam_db: f64, coupling_db: f64, bandwidth_hz: f64) -> f64 {
    let base = 10.0 * bandwidth_hz.max(1.0).log10() - 204.0 + 30.0;
    power_sum_db(ext_fam_db + coupling_db + base, RX_NOISE_FIGURE_DB + base)
}

/// Maps rendered 8-bit counts to dBm at the antenna terminals.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    /// Noise power at the terminals in the full sample bandwidth, dBm.
    pub noise_dbm: f64,
    /// Noise sigma per component in the stream, counts (after any gain change).
    pub sigma: f64,
}

impl Calibration {
    /// dBm for a mean I/Q power in counts squared (noise alone is 2 sigma^2).
    pub fn counts_power_to_dbm(&self, power_counts2: f64) -> f64 {
        let r = (power_counts2 / (2.0 * self.sigma * self.sigma)).max(1e-30);
        self.noise_dbm + 10.0 * r.log10()
    }
    /// dBm of a carrier of the given amplitude in counts.
    pub fn amp_to_dbm(&self, amp: f64) -> f64 {
        self.counts_power_to_dbm(amp * amp)
    }
    /// Carrier amplitude in counts for a level in dBm.
    pub fn dbm_to_amp(&self, dbm: f64) -> f64 {
        self.sigma * (2.0 * 10f64.powf((dbm - self.noise_dbm) / 10.0)).sqrt()
    }
    /// Level in dBm of an FFT bin given the dB relative to the noise-only bin
    /// level (white noise reads the same in every bin).
    pub fn db_over_noise_to_dbm(&self, db_over: f64, rbw_hz: f64, rate_hz: f64) -> f64 {
        self.noise_dbm + 10.0 * (rbw_hz / rate_hz).log10() + db_over
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::antenna::Antenna;
    use crate::noise::{combined_fam_db, Environment};

    #[test]
    fn s9_is_minus_73() {
        assert_eq!(s_reading(-73.0), (9, 0.0));
        assert_eq!(s_reading(-100.0).0, 4);
        let (s, over) = s_reading(-53.0);
        assert_eq!((s, over.round() as i32), (9, 20));
    }

    #[test]
    fn noise_calibration_round_trips() {
        let c = Calibration { noise_dbm: -80.0, sigma: 12.0 };
        assert!((c.counts_power_to_dbm(2.0 * 144.0) + 80.0).abs() < 1e-9);
        let a = c.dbm_to_amp(-60.0);
        assert!((c.amp_to_dbm(a) + 60.0).abs() < 1e-9);
        // 20 dB over noise is 10x the amplitude of a 0 dB carrier (amp = sigma sqrt 2).
        assert!((c.dbm_to_amp(-60.0) / c.dbm_to_amp(-80.0) - 10.0).abs() < 1e-9);
    }

    #[test]
    fn terminal_noise_matches_p372_when_external_dominates() {
        let fam = combined_fam_db(Environment::City, 7.0);
        let want = crate::noise::noise_power_dbw(fam, 2400.0) + 30.0;
        let got = terminal_noise_dbm(fam, 0.0, 2400.0);
        assert!(got >= want && got - want < 0.1, "{got} vs {want}");
    }

    fn snr(kind: AntennaKind, env: Environment, f: f64, sig_dbm_isotropic: f64) -> f64 {
        let ant = Antenna { kind, height_wavelengths: 0.5, azimuth_deg: 0.0 };
        let sig = sig_dbm_isotropic + ant.gain_dbi(10.0, 0.0) + efficiency_db(kind, f);
        sig - terminal_noise_dbm(combined_fam_db(env, f), noise_coupling_db(kind, f), 2400.0)
    }

    #[test]
    fn small_loop_hears_less_and_has_worse_snr_than_dipole_on_a_quiet_band() {
        let (f, e) = (28.0, Environment::QuietRural);
        let dip = snr(AntennaKind::HalfWaveDipole, e, f, -100.0);
        let lp = snr(AntennaKind::MagneticLoop, e, f, -100.0);
        assert!(lp < dip - 2.0, "{lp} vs {dip}");
        let nd = terminal_noise_dbm(combined_fam_db(e, f), noise_coupling_db(AntennaKind::HalfWaveDipole, f), 2400.0);
        let nl = terminal_noise_dbm(combined_fam_db(e, f), noise_coupling_db(AntennaKind::MagneticLoop, f), 2400.0);
        assert!(nl < nd - 1.0, "noise floor must drop with the small antenna");
    }

    #[test]
    fn broadcaster_and_qrp_levels_against_noise() {
        // Residential 7 MHz, 250 kHz bandwidth. 100 kW over ~130 dB loss vs 5 W over ~150 dB.
        let n = terminal_noise_dbm(combined_fam_db(Environment::Residential, 7.0), 0.0, 250_000.0);
        let cal = Calibration { noise_dbm: n, sigma: 12.0 };
        let big = dbw_to_dbm(50.0 - 130.0);
        let qrp = dbw_to_dbm(10.0 * 5f64.log10() - 150.0);
        assert!(big > qrp + 40.0);
        assert!((cal.amp_to_dbm(cal.dbm_to_amp(big)) - big).abs() < 1e-9);
        assert!(cal.dbm_to_amp(big) > 50.0 * cal.dbm_to_amp(qrp));
    }
}
