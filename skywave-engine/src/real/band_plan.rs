// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! HF band plan: public frequency allocations used for realism.
//!
//! API SUMMARY
//! - `enum Service { Amateur, Broadcast, TimeSignal, Maritime, Aviation, Utility, Cb, Other }`
//! - `struct Segment { lo_hz, hi_hz, service, name, mode_hint }`
//! - `enum Region { R1, R2, R3 }` and `amateur_edges(region, band) -> Option<(f64, f64)>`
//! - `segments() -> &'static [Segment]`, sorted ascending by `lo_hz`
//! - `classify(freq_hz) -> Option<&'static Segment>`
//! - `band_name_of(freq_hz) -> Option<&'static str>`
//! - `weak_signal_calling_frequencies() -> &'static [(f64, &'static str)]`
//! - `license_note() -> &'static str`
//!
//! Edge convention: a segment covers `lo_hz <= f < hi_hz` (lower edge
//! inclusive, upper edge exclusive), so adjacent segments never both match.
//! Where segments of different services overlap (for example the 5 MHz time
//! signal inside the 60 m broadcast band) `classify` returns the narrowest
//! match.
//!
//! Sources: ITU Radio Regulations Article 5 table of allocations, ITU HF
//! broadcasting bands, IARU Region 1 HF band plan (2020/2021 revision).
//! Only a web search of the IARU R1 plan was done; it did not return the
//! full segment table, so the CW/digital/phone sub-band boundaries below are
//! from memory of the public plan and are marked UNCONFIRMED. The amateur
//! band edges and broadcast band edges are the standard ITU values.
//! Sub-bands for Regions 2 and 3 are not modelled, only their band edges.

/// Radio service of a segment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    Amateur,
    Broadcast,
    TimeSignal,
    Maritime,
    Aviation,
    Utility,
    Cb,
    Other,
}

/// One frequency range, `lo_hz <= f < hi_hz`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub service: Service,
    pub name: &'static str,
    pub mode_hint: &'static str,
}

/// ITU/IARU region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    R1,
    R2,
    R3,
}

fn s(lo_khz: f64, hi_khz: f64, service: Service, name: &'static str, mode_hint: &'static str) -> Segment {
    Segment { lo_hz: lo_khz * 1e3, hi_hz: hi_khz * 1e3, service, name, mode_hint }
}

use Service::{Amateur as A, Aviation as V, Broadcast as B, Cb, Maritime as M, TimeSignal as T};

// Source table (any order); `segments()` sorts it by lower edge.
// Amateur sub-bands are IARU Region 1; sub-band edges UNCONFIRMED.
fn table() -> Vec<Segment> {
    vec![
    // Amateur 160 m (R1 1.810-2.000)
    s(1810.0, 1838.0, A, "160 m", "CW"),
    s(1838.0, 1843.0, A, "160 m", "Digital"),
    s(1843.0, 2000.0, A, "160 m", "Phone"),
    // 80 m (R1 3.500-3.800)
    s(3500.0, 3570.0, A, "80 m", "CW"),
    s(3570.0, 3600.0, A, "80 m", "Digital"),
    s(3600.0, 3800.0, A, "80 m", "Phone"),
    // 60 m: WRC-15 harmonised 5351.5-5366.5 kHz; wider national channel
    // allocations (e.g. UK 5258.5-5406.5) are UNCONFIRMED.
    s(5258.5, 5351.5, A, "60 m", "Channels (national)"),
    s(5351.5, 5366.5, A, "60 m", "Channels"),
    s(5366.5, 5406.5, A, "60 m", "Channels (national)"),
    // 40 m (R1 7.000-7.200)
    s(7000.0, 7040.0, A, "40 m", "CW"),
    s(7040.0, 7060.0, A, "40 m", "Digital"),
    s(7060.0, 7200.0, A, "40 m", "Phone"),
    // 30 m (no phone)
    s(10100.0, 10130.0, A, "30 m", "CW"),
    s(10130.0, 10150.0, A, "30 m", "Digital"),
    // 20 m
    s(14000.0, 14070.0, A, "20 m", "CW"),
    s(14070.0, 14099.0, A, "20 m", "Digital"),
    s(14099.0, 14101.0, A, "20 m", "Beacons"),
    s(14101.0, 14350.0, A, "20 m", "Phone"),
    // 17 m
    s(18068.0, 18095.0, A, "17 m", "CW"),
    s(18095.0, 18109.0, A, "17 m", "Digital"),
    s(18109.0, 18111.0, A, "17 m", "Beacons"),
    s(18111.0, 18168.0, A, "17 m", "Phone"),
    // 15 m
    s(21000.0, 21070.0, A, "15 m", "CW"),
    s(21070.0, 21150.0, A, "15 m", "Digital"),
    s(21150.0, 21450.0, A, "15 m", "Phone"),
    // 12 m
    s(24890.0, 24915.0, A, "12 m", "CW"),
    s(24915.0, 24930.0, A, "12 m", "Digital"),
    s(24930.0, 24990.0, A, "12 m", "Phone"),
    // 10 m
    s(28000.0, 28070.0, A, "10 m", "CW"),
    s(28070.0, 28190.0, A, "10 m", "Digital"),
    s(28190.0, 28225.0, A, "10 m", "Beacons"),
    s(28225.0, 29700.0, A, "10 m", "Phone"),
    // International shortwave broadcast bands (ITU HF broadcasting)
    s(2300.0, 2495.0, B, "120 m", "AM"),
    s(3200.0, 3400.0, B, "90 m", "AM"),
    s(3900.0, 4000.0, B, "75 m", "AM"),
    s(4750.0, 5060.0, B, "60 m", "AM"),
    s(5900.0, 6200.0, B, "49 m", "AM"),
    s(7200.0, 7450.0, B, "41 m", "AM"),
    s(9400.0, 9900.0, B, "31 m", "AM"),
    s(11600.0, 12100.0, B, "25 m", "AM"),
    s(13570.0, 13870.0, B, "22 m", "AM"),
    s(15100.0, 15800.0, B, "19 m", "AM"),
    s(17480.0, 17900.0, B, "16 m", "AM"),
    s(18900.0, 19020.0, B, "15 m (19 MHz)", "AM"),
    s(21450.0, 21850.0, B, "13 m", "AM"),
    s(25670.0, 26100.0, B, "11 m", "AM"),
    // Standard time signals, +-5 kHz around the carrier
    s(2495.0, 2505.0, T, "2.5 MHz time", "AM"),
    s(4995.0, 5005.0, T, "5 MHz time", "AM"),
    s(9995.0, 10005.0, T, "10 MHz time", "AM"),
    s(14995.0, 15005.0, T, "15 MHz time", "AM"),
    s(19995.0, 20005.0, T, "20 MHz time", "AM"),
    // Citizens band 11 m (40 channels)
    s(26965.0, 27405.0, Cb, "CB 11 m", "AM/FM/SSB"),
    // Aeronautical mobile (R) blocks (ITU RR Appendix 26/27 style; edges UNCONFIRMED)
    s(2850.0, 3025.0, V, "Aeronautical 3 MHz", "USB"),
    s(3400.0, 3500.0, V, "Aeronautical 3.4 MHz", "USB"),
    s(5450.0, 5730.0, V, "Aeronautical 5 MHz", "USB"),
    s(6525.0, 6765.0, V, "Aeronautical 6.5 MHz", "USB"),
    s(8815.0, 9040.0, V, "Aeronautical 9 MHz", "USB"),
    s(10005.0, 10100.0, V, "Aeronautical 10 MHz", "USB"),
    s(11175.0, 11400.0, V, "Aeronautical 11 MHz", "USB"),
    s(13200.0, 13360.0, V, "Aeronautical 13 MHz", "USB"),
    s(15010.0, 15100.0, V, "Aeronautical 15 MHz", "USB"),
    s(17900.0, 17970.0, V, "Aeronautical 18 MHz", "USB"),
    s(21870.0, 22000.0, V, "Aeronautical 22 MHz", "USB"),
    // Maritime mobile blocks (ITU RR Article 5 / Appendix 17 style; edges UNCONFIRMED)
    s(4063.0, 4438.0, M, "Maritime 4 MHz", "USB"),
    s(6200.0, 6525.0, M, "Maritime 6 MHz", "USB"),
    s(8195.0, 8815.0, M, "Maritime 8 MHz", "USB"),
    s(12230.0, 13200.0, M, "Maritime 12 MHz", "USB"),
    s(16360.0, 17410.0, M, "Maritime 16 MHz", "USB"),
    s(22000.0, 22855.0, M, "Maritime 22 MHz", "USB"),
    ]
}

/// All known segments, sorted ascending by `lo_hz`.
pub fn segments() -> &'static [Segment] {
    static SORTED: std::sync::OnceLock<Vec<Segment>> = std::sync::OnceLock::new();
    SORTED.get_or_init(|| {
        let mut v = table();
        v.sort_by(|a, b| a.lo_hz.total_cmp(&b.lo_hz));
        v
    })
}

/// Segment containing `freq_hz` (`lo <= f < hi`); the narrowest match wins.
pub fn classify(freq_hz: f64) -> Option<&'static Segment> {
    segments()
        .iter()
        .filter(|g| freq_hz >= g.lo_hz && freq_hz < g.hi_hz)
        .min_by(|a, b| (a.hi_hz - a.lo_hz).total_cmp(&(b.hi_hz - b.lo_hz)))
}

/// Band name of the segment containing `freq_hz`, e.g. "40 m" or "49 m".
pub fn band_name_of(freq_hz: f64) -> Option<&'static str> {
    classify(freq_hz).map(|g| g.name)
}

/// Amateur band edges `(lo_hz, hi_hz)` for a region; `band` is e.g. "40 m".
/// Here both edges are the allocation limits (hi is the top edge, treated as
/// exclusive like `classify`). 80 m and 40 m differ between regions;
/// 160 m (R2/R3 from 1.800) and 60 m (harmonised channel block) are given as
/// the ITU values, 160 m R3 and 80 m R3 UNCONFIRMED nationally.
pub fn amateur_edges(region: Region, band: &str) -> Option<(f64, f64)> {
    let khz = |lo: f64, hi: f64| Some((lo * 1e3, hi * 1e3));
    match (band, region) {
        ("160 m", Region::R1) => khz(1810.0, 2000.0),
        ("160 m", _) => khz(1800.0, 2000.0),
        ("80 m", Region::R1) => khz(3500.0, 3800.0),
        ("80 m", Region::R2) => khz(3500.0, 4000.0),
        ("80 m", Region::R3) => khz(3500.0, 3900.0),
        ("60 m", _) => khz(5351.5, 5366.5),
        ("40 m", Region::R2) => khz(7000.0, 7300.0),
        ("40 m", _) => khz(7000.0, 7200.0),
        ("30 m", _) => khz(10100.0, 10150.0),
        ("20 m", _) => khz(14000.0, 14350.0),
        ("17 m", _) => khz(18068.0, 18168.0),
        ("15 m", _) => khz(21000.0, 21450.0),
        ("12 m", _) => khz(24890.0, 24990.0),
        ("10 m", _) => khz(28000.0, 29700.0),
        _ => None,
    }
}

/// Weak-signal dial (calling) frequencies in Hz: FT8 then WSPR, per band.
pub fn weak_signal_calling_frequencies() -> &'static [(f64, &'static str)] {
    &[
        (1_840_000.0, "FT8 160 m"),
        (3_573_000.0, "FT8 80 m"),
        (5_357_000.0, "FT8 60 m"),
        (7_074_000.0, "FT8 40 m"),
        (10_136_000.0, "FT8 30 m"),
        (14_074_000.0, "FT8 20 m"),
        (18_100_000.0, "FT8 17 m"),
        (21_074_000.0, "FT8 15 m"),
        (24_915_000.0, "FT8 12 m"),
        (28_074_000.0, "FT8 10 m"),
        (1_836_600.0, "WSPR 160 m"),
        (3_568_600.0, "WSPR 80 m"),
        (5_287_200.0, "WSPR 60 m"),
        (7_038_600.0, "WSPR 40 m"),
        (10_138_700.0, "WSPR 30 m"),
        (14_095_600.0, "WSPR 20 m"),
        (18_104_600.0, "WSPR 17 m"),
        (21_094_600.0, "WSPR 15 m"),
        (24_924_600.0, "WSPR 12 m"),
        (28_124_600.0, "WSPR 10 m"),
    ]
}

/// Disclaimer shown wherever the band plan is surfaced.
pub fn license_note() -> &'static str {
    "Simulation only: these allocations are for realism and are not licensing advice."
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_known_frequencies() {
        let g = classify(7_074_000.0).unwrap();
        assert_eq!(g.service, Service::Amateur);
        assert_eq!(g.name, "40 m");
        let g = classify(6_000_000.0).unwrap();
        assert_eq!(g.service, Service::Broadcast);
        assert_eq!(g.name, "49 m");
        assert_eq!(classify(10_000_000.0).unwrap().service, Service::TimeSignal);
        assert_eq!(classify(27_185_000.0).unwrap().service, Service::Cb);
        assert_eq!(band_name_of(14_200_000.0), Some("20 m"));
        assert!(classify(1_000_000.0).is_none());
    }

    #[test]
    fn edges_lower_inclusive_upper_exclusive() {
        assert_eq!(classify(7_000_000.0).unwrap().service, Service::Amateur);
        // 7.200 MHz is the 40 m amateur top edge (exclusive) and the 41 m broadcast bottom.
        assert_eq!(classify(7_200_000.0).unwrap().service, Service::Broadcast);
        assert_eq!(classify(7_199_999.0).unwrap().service, Service::Amateur);
        assert_eq!(classify(5_900_000.0).unwrap().name, "49 m");
        assert!(classify(6_200_000.0).map_or(true, |g| g.name != "49 m"));
        // time signal wins inside the 60 m broadcast band
        assert_eq!(classify(5_000_000.0).unwrap().service, Service::TimeSignal);
        assert_eq!(classify(4_994_999.0).unwrap().service, Service::Broadcast);
    }

    #[test]
    fn segments_sorted_and_non_overlapping_per_service() {
        let v = segments();
        assert!(v.windows(2).all(|w| w[0].lo_hz <= w[1].lo_hz));
        for g in v {
            assert!(g.lo_hz < g.hi_hz, "{} empty", g.name);
        }
        for (i, a) in v.iter().enumerate() {
            for b in &v[i + 1..] {
                if a.service == b.service {
                    assert!(
                        a.hi_hz <= b.lo_hz,
                        "{} {} overlaps {} {}",
                        a.name, a.mode_hint, b.name, b.mode_hint
                    );
                }
            }
        }
    }

    #[test]
    fn region_differences_for_40m_and_80m() {
        assert_eq!(amateur_edges(Region::R1, "40 m"), Some((7_000_000.0, 7_200_000.0)));
        assert_eq!(amateur_edges(Region::R2, "40 m"), Some((7_000_000.0, 7_300_000.0)));
        assert_ne!(amateur_edges(Region::R1, "80 m"), amateur_edges(Region::R2, "80 m"));
        assert_ne!(amateur_edges(Region::R1, "80 m"), amateur_edges(Region::R3, "80 m"));
        assert_eq!(amateur_edges(Region::R1, "6 m"), None);
    }

    #[test]
    fn weak_signal_frequencies_are_in_amateur_bands() {
        let f = weak_signal_calling_frequencies();
        assert_eq!(f.len(), 20);
        for (hz, label) in f {
            let g = classify(*hz).unwrap_or_else(|| panic!("{label} unclassified"));
            assert_eq!(g.service, Service::Amateur, "{label}");
        }
    }

    #[test]
    fn license_note_text() {
        assert!(license_note().starts_with("Simulation only"));
    }
}
