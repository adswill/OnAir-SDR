// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Trans-equatorial propagation (TEP) and low-band night ducting.
//! Pairs must sit roughly symmetric about the geomagnetic equator; the 3000..8000 km
//! distance check belongs to the caller since only latitudes are passed here.

/// Stations 10..25 degrees from the geomagnetic equator on opposite sides, roughly symmetric.
pub fn is_tep_pair(geomag_lat_a: f64, geomag_lat_b: f64) -> bool {
    let (a, b) = (geomag_lat_a, geomag_lat_b);
    if a * b >= 0.0 {
        return false;
    }
    let (aa, ab) = (a.abs(), b.abs());
    (10.0..=25.0).contains(&aa) && (10.0..=25.0).contains(&ab) && (aa - ab).abs() <= 8.0
}

/// Multiplier on the normal MUF, 1.0..1.3. Afternoon/evening (15..22 local), equinoxes, high SFI.
pub fn tep_muf_boost(local_hours: f64, day_of_year: u32, sfi: f64) -> f64 {
    let h = local_hours.rem_euclid(24.0);
    let time = if (15.0..=22.0).contains(&h) {
        0.5 + 0.5 * ((h - 18.5) / 3.5 * std::f64::consts::PI).cos()
    } else {
        0.0
    };
    let season = 0.5 + 0.5 * (4.0 * std::f64::consts::PI * (day_of_year as f64 - 80.0) / 365.25).cos();
    let solar = ((sfi - 70.0) / 110.0).clamp(0.0, 1.0);
    1.0 + 0.3 * time * (0.3 + 0.7 * season) * solar
}

/// Loss in dB: free space at 50 MHz scale over the great-circle distance, plus 5 dB.
pub fn tep_loss_db(dist_km: f64) -> f64 {
    32.45 + 20.0 * 50.0_f64.log10() + 20.0 * dist_km.max(1.0).log10() + 5.0
}

/// Fast flutter fading in Hz: 10..30 Hz in the VHF range (about 20 at 50 MHz), low at HF.
pub fn tep_flutter_hz(f_mhz: f64) -> f64 {
    if f_mhz < 28.0 {
        (f_mhz * 10.0 / 28.0).max(0.0)
    } else {
        (0.4 * f_mhz).clamp(10.0, 30.0)
    }
}

/// Chordal-hop ducting works when the operating frequency is at or below the (boosted) MUF.
pub fn chordal_hop_possible(f_mhz: f64, muf_mhz: f64) -> bool {
    f_mhz >= 10.0 && f_mhz <= muf_mhz
}

/// Night-time low-band ducting bonus, 0..6 dB below 4 MHz at night only.
pub fn whispering_gallery_bonus_db(f_mhz: f64, is_night: bool) -> f64 {
    if is_night && f_mhz > 0.0 && f_mhz < 4.0 {
        6.0 * (1.0 - f_mhz / 4.0)
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pair_symmetric_both_ways() {
        assert!(is_tep_pair(15.0, -15.0));
        assert!(is_tep_pair(-18.0, 14.0));
    }

    #[test]
    fn pair_rejections() {
        assert!(!is_tep_pair(15.0, 15.0));
        assert!(!is_tep_pair(-15.0, -20.0));
        assert!(!is_tep_pair(5.0, -15.0));
        assert!(!is_tep_pair(30.0, -15.0));
        assert!(!is_tep_pair(11.0, -24.0));
    }

    #[test]
    fn boost_peaks_evening_at_equinox() {
        let eve = tep_muf_boost(18.5, 80, 180.0);
        assert!((eve - 1.3).abs() < 1e-6);
        assert!(eve > tep_muf_boost(9.0, 80, 180.0));
        assert!(eve > tep_muf_boost(18.5, 171, 180.0));
        assert!(eve > tep_muf_boost(18.5, 80, 80.0));
        assert_eq!(tep_muf_boost(9.0, 80, 180.0), 1.0);
    }

    #[test]
    fn loss_grows_with_distance() {
        assert!(tep_loss_db(8000.0) > tep_loss_db(3000.0));
    }

    #[test]
    fn flutter_and_chordal() {
        let f50 = tep_flutter_hz(50.0);
        assert!((10.0..=30.0).contains(&f50));
        assert!(tep_flutter_hz(7.0) < 5.0);
        assert!(chordal_hop_possible(50.0, 60.0));
        assert!(!chordal_hop_possible(50.0, 40.0));
    }

    #[test]
    fn whispering_gallery() {
        assert_eq!(whispering_gallery_bonus_db(1.8, false), 0.0);
        let b = whispering_gallery_bonus_db(1.8, true);
        assert!(b > 0.0 && b <= 6.0);
        assert_eq!(whispering_gallery_bonus_db(7.0, true), 0.0);
    }
}
