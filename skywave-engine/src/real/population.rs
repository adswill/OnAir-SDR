// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A deterministic generator of a believable background crowd of stations.
//! All names and call signs are invented and do not belong to real
//! organisations.
//!
//! - [`Scheduled`]: a [`Station`] plus the UTC hour windows in which it is on
//!   the air (`[start, end)`, may wrap midnight) and a weekday-only flag.
//! - [`generate`]: `(seed, count)` gives exactly `count` stations. The same
//!   seed always gives the same list. Mix: international broadcasters
//!   (50..500 kW AM on 49/41/31/25/19 m at a 5 kHz raster, evening-local blocks
//!   aimed at a target meridian), utility CW beacons and weather broadcasts
//!   (1..10 kW), amateurs (5..100 W, CW or AM tone, evening-local bias),
//!   numbered stations (odd kHz, fixed minutes past the hour) and a few time
//!   signal stations. Frequencies are kept at least 3 kHz apart, except for
//!   about 10% deliberate channel sharing (exactly equal frequency) for QRM.
//! - [`is_on_air`]: weekday is 0 = Monday .. 6 = Sunday; 0..=4 count as
//!   weekdays for `weekdays_only` stations.
//! - [`active`]: the stations on the air now.
//! - [`band_activity_fraction`]: share of the stations inside a band that are
//!   on the air now (0 when the band has no stations).

use crate::geo::LatLon;
use crate::stations::{Modulation, Station};

/// A station with its broadcast schedule.
#[derive(Clone, Debug)]
pub struct Scheduled {
    pub station: Station,
    /// `[start, end)` windows in UTC hours, may wrap midnight (start > end).
    pub on_air_utc_hours: Vec<(f64, f64)>,
    pub weekdays_only: bool,
}

/// True when the station is transmitting at `utc_hours` on `weekday`
/// (0 = Monday .. 6 = Sunday).
pub fn is_on_air(s: &Scheduled, utc_hours: f64, weekday: u32) -> bool {
    if s.weekdays_only && weekday % 7 >= 5 {
        return false;
    }
    let h = utc_hours.rem_euclid(24.0);
    s.on_air_utc_hours.iter().any(|&(a, b)| {
        if a < b {
            h >= a && h < b
        } else if a > b {
            h >= a || h < b
        } else {
            false
        }
    })
}

/// All stations on the air at the given time.
pub fn active(list: &[Scheduled], utc_hours: f64, weekday: u32) -> Vec<&Scheduled> {
    list.iter()
        .filter(|s| is_on_air(s, utc_hours, weekday))
        .collect()
}

/// Fraction of the stations with frequency in `[band_lo_hz, band_hi_hz]` that
/// are on the air now. Zero when the band holds no stations.
pub fn band_activity_fraction(
    list: &[Scheduled],
    band_lo_hz: f64,
    band_hi_hz: f64,
    utc_hours: f64,
    weekday: u32,
) -> f64 {
    let mut total = 0usize;
    let mut on = 0usize;
    for s in list {
        let f = s.station.freq_hz;
        if f >= band_lo_hz && f <= band_hi_hz {
            total += 1;
            if is_on_air(s, utc_hours, weekday) {
                on += 1;
            }
        }
    }
    if total == 0 {
        0.0
    } else {
        on as f64 / total as f64
    }
}

// ---------------------------------------------------------------------------
// Deterministic random numbers (splitmix64).

struct Rng(u64);

impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in [0, 1).
    fn f(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f()
    }
    /// Uniform integer in [lo, hi] inclusive.
    fn int(&mut self, lo: u64, hi: u64) -> u64 {
        lo + self.next_u64() % (hi - lo + 1)
    }
    fn idx(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }
    fn chance(&mut self, p: f64) -> bool {
        self.f() < p
    }
}

// ---------------------------------------------------------------------------
// Tables. Transmitter sites are invented, near big-city coordinates (lat, lon).

const SITES: &[(f64, f64)] = &[
    (51.4, 0.2),
    (48.7, 2.6),
    (55.6, 37.9),
    (40.0, 116.6),
    (28.5, 77.3),
    (35.5, 139.9),
    (30.0, 31.3),
    (6.5, 3.5),
    (-23.6, -46.4),
    (40.5, -74.2),
    (-33.9, 151.0),
    (-26.3, 28.0),
    (19.3, -99.2),
    (25.1, 55.4),
    (1.3, 103.8),
    (-1.4, 36.9),
    (52.4, 13.6),
    (41.2, 28.9),
    (37.5, 127.2),
    (34.0, -118.0),
];

/// Target meridians (degrees east).
const TARGET_LONS: &[f64] = &[
    10.0, 45.0, 80.0, 115.0, 145.0, -75.0, -115.0, -55.0, 0.0, 35.0,
];

/// 49/41/31/25/19 m broadcast bands in kHz.
const BC_BANDS_KHZ: &[(u64, u64)] = &[
    (5900, 6200),
    (7200, 7450),
    (9400, 9900),
    (11600, 12100),
    (15100, 15800),
];

const UTIL_RANGES_KHZ: &[(u64, u64)] = &[
    (2000, 2850),
    (4000, 4700),
    (8000, 8700),
    (12000, 13200),
    (16000, 17400),
    (22000, 22800),
];

const HAM_RANGES_KHZ: &[(u64, u64)] = &[
    (1810, 1990),
    (3510, 3790),
    (7010, 7190),
    (10105, 10145),
    (14010, 14340),
    (18070, 18160),
    (21010, 21440),
    (24895, 24985),
    (28010, 29690),
];

const TIME_FREQS_HZ: &[f64] = &[2_500_000.0, 5_000_000.0, 10_000_000.0, 15_000_000.0];

const BC_NAMES: &[&str] = &[
    "NORVALE",
    "KESTRELIA",
    "MARENDOR",
    "TALVERN",
    "OSKARIA",
    "BELMORE",
    "QUILLON",
    "DRAVENNA",
    "SOLMARA",
    "EVERHAVEN",
    "ZANTHRIA",
    "VELDORA",
];

const MIN_SPACING_HZ: f64 = 3000.0;
const SHARE_PROB: f64 = 0.10;

fn letters(rng: &mut Rng, n: usize) -> String {
    (0..n).map(|_| (b'A' + rng.idx(26) as u8) as char).collect()
}

fn free(taken: &[f64], f: f64) -> bool {
    taken.iter().all(|t| (t - f).abs() >= MIN_SPACING_HZ)
}

/// Pick a frequency: about 10% of the time share a channel already used by the
/// same class, otherwise a candidate at least 3 kHz from everything taken.
/// Falls back to sharing exactly if no free slot is found.
fn alloc(
    rng: &mut Rng,
    taken: &mut Vec<f64>,
    class: &mut Vec<f64>,
    cand: &mut dyn FnMut(&mut Rng) -> f64,
) -> f64 {
    if !class.is_empty() && rng.chance(SHARE_PROB) {
        let i = rng.idx(class.len());
        return class[i];
    }
    for _ in 0..200 {
        let f = cand(rng);
        if free(taken, f) {
            taken.push(f);
            class.push(f);
            return f;
        }
    }
    if !class.is_empty() {
        let i = rng.idx(class.len());
        return class[i];
    }
    let i = rng.idx(taken.len());
    taken[i]
}

fn khz_pick(rng: &mut Rng, ranges: &[(u64, u64)]) -> u64 {
    let (a, b) = ranges[rng.idx(ranges.len())];
    rng.int(a, b)
}

/// Broadcast-band frequency in kHz on a 5 kHz raster.
fn khz_pick5(rng: &mut Rng) -> u64 {
    let (a, b) = BC_BANDS_KHZ[rng.idx(BC_BANDS_KHZ.len())];
    rng.int(a / 5, b / 5) * 5
}

/// UTC hour for a local hour at the given longitude.
fn local_to_utc(local: f64, lon_deg: f64) -> f64 {
    (local - lon_deg / 15.0).rem_euclid(24.0)
}

fn window(start_utc: f64, dur: f64) -> (f64, f64) {
    if dur >= 24.0 {
        (0.0, 24.0)
    } else {
        (start_utc.rem_euclid(24.0), (start_utc + dur).rem_euclid(24.0))
    }
}

fn jitter(rng: &mut Rng, base: (f64, f64), deg: f64) -> LatLon {
    let lat = (base.0 + rng.range(-deg, deg)).clamp(-89.0, 89.0);
    let mut lon = base.1 + rng.range(-deg, deg);
    if lon > 180.0 {
        lon -= 360.0;
    }
    if lon < -180.0 {
        lon += 360.0;
    }
    LatLon::new(lat, lon)
}

fn half_hours(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    (rng.range(lo, hi) * 2.0).round() / 2.0
}

/// Generates the crowd and, for broadcasters, the target longitude.
fn gen_all(seed: u64, count: usize) -> Vec<(Scheduled, Option<f64>)> {
    let mut rng = Rng(seed ^ 0x5EED_0A15_C0DE_1234);
    let n_ts = (count / 40).min(TIME_FREQS_HZ.len());
    let n_num = count / 12;
    let n_util = count * 15 / 100;
    let n_ham = count * 25 / 100;
    let n_bc = count.saturating_sub(n_ts + n_num + n_util + n_ham);

    let mut out: Vec<(Scheduled, Option<f64>)> = Vec::with_capacity(count);
    let mut taken: Vec<f64> = Vec::new();

    // Time signals: fixed channels, always on.
    for (i, &f) in TIME_FREQS_HZ.iter().enumerate().take(n_ts) {
        taken.push(f);
        let site = SITES[rng.idx(SITES.len())];
        let pos = jitter(&mut rng, site, 1.0);
        let power_w = rng.range(2_000.0, 10_000.0);
        out.push((
            Scheduled {
                station: Station {
                    name: format!("TIME STATION KORVEN {}", i + 1),
                    pos,
                    freq_hz: f,
                    power_w,
                    modulation: Modulation::Am {
                        tone_hz: 1000.0,
                        depth: 0.5,
                    },
                },
                on_air_utc_hours: vec![(0.0, 24.0)],
                weekdays_only: false,
            },
            None,
        ));
    }

    // International broadcasters.
    let mut class: Vec<f64> = Vec::new();
    for i in 0..n_bc {
        let site = SITES[rng.idx(SITES.len())];
        let mut tlon = TARGET_LONS[rng.idx(TARGET_LONS.len())];
        for _ in 0..10 {
            if (tlon - site.1).abs() > 40.0 {
                break;
            }
            tlon = TARGET_LONS[rng.idx(TARGET_LONS.len())];
        }
        let f = alloc(&mut rng, &mut taken, &mut class, &mut |r| {
            khz_pick5(r) as f64 * 1000.0
        });
        let mut wins = Vec::new();
        let dur = half_hours(&mut rng, 1.0, 4.0).clamp(1.0, 4.0);
        let local = if rng.chance(0.85) {
            half_hours(&mut rng, 18.0, 21.5)
        } else {
            rng.range(0.0, 24.0)
        };
        wins.push(window(local_to_utc(local, tlon), dur));
        if rng.chance(0.4) {
            let l2 = half_hours(&mut rng, 5.0, 8.0);
            let d2 = half_hours(&mut rng, 1.0, 2.0).clamp(1.0, 2.0);
            wins.push(window(local_to_utc(l2, tlon), d2));
        }
        let base = BC_NAMES[rng.idx(BC_NAMES.len())];
        let pos = jitter(&mut rng, site, 0.3);
        let power_w = rng.range(50_000.0, 500_000.0);
        let tone_hz = rng.range(300.0, 1500.0);
        let depth = rng.range(0.5, 0.9);
        out.push((
            Scheduled {
                station: Station {
                    name: format!("RADIO {} TX{}", base, i + 1),
                    pos,
                    freq_hz: f,
                    power_w,
                    modulation: Modulation::Am { tone_hz, depth },
                },
                on_air_utc_hours: wins,
                weekdays_only: false,
            },
            Some(tlon),
        ));
    }

    // Utility beacons and weather broadcasts.
    let mut class: Vec<f64> = Vec::new();
    for i in 0..n_util {
        let f = alloc(&mut rng, &mut taken, &mut class, &mut |r| {
            khz_pick(r, UTIL_RANGES_KHZ) as f64 * 1000.0
        });
        let site = SITES[rng.idx(SITES.len())];
        let call = letters(&mut rng, 3);
        let (wins, text) = if rng.chance(0.4) {
            let off = rng.int(0, 5) as f64 * 0.25 + 0.5;
            let w: Vec<(f64, f64)> = (0..4)
                .map(|k| window(k as f64 * 6.0 + off, 0.5))
                .collect();
            (w, format!("WX DE {}Q BULLETIN 0{} QAM", call, rng.int(1, 9)))
        } else if rng.chance(0.5) {
            (vec![(0.0, 24.0)], format!("VVV VVV DE {}Q BCN", call))
        } else {
            let st = rng.range(0.0, 24.0);
            let d = rng.range(6.0, 16.0);
            (
                vec![window(st, d)],
                format!("DE {}Q QRV {}", call, rng.int(10, 99)),
            )
        };
        let pos = jitter(&mut rng, site, 2.0);
        let power_w = rng.range(1_000.0, 10_000.0);
        let wpm = rng.range(12.0, 25.0).round();
        let weekdays_only = rng.chance(0.3);
        out.push((
            Scheduled {
                station: Station {
                    name: format!("UTILITY {}Q{}", call, i + 1),
                    pos,
                    freq_hz: f,
                    power_w,
                    modulation: Modulation::Cw { text, wpm },
                },
                on_air_utc_hours: wins,
                weekdays_only,
            },
            None,
        ));
    }

    // Amateurs.
    let mut class: Vec<f64> = Vec::new();
    for _ in 0..n_ham {
        let f = alloc(&mut rng, &mut taken, &mut class, &mut |r| {
            khz_pick(r, HAM_RANGES_KHZ) as f64 * 1000.0
        });
        let site = SITES[rng.idx(SITES.len())];
        let pos = jitter(&mut rng, site, 3.0);
        let call = format!("QX{}{}", rng.int(0, 9), letters(&mut rng, 3));
        let local = if rng.chance(0.7) {
            rng.range(18.0, 22.0)
        } else {
            rng.range(0.0, 24.0)
        };
        let dur = (rng.range(0.5, 4.0) * 4.0).round() / 4.0;
        let modulation = if rng.chance(0.6) {
            Modulation::Cw {
                text: format!("CQ CQ DE {} K", call),
                wpm: rng.range(10.0, 25.0).round(),
            }
        } else {
            Modulation::Am {
                tone_hz: rng.range(400.0, 1500.0),
                depth: rng.range(0.3, 0.7),
            }
        };
        let power_w = rng.range(5.0, 100.0);
        out.push((
            Scheduled {
                station: Station {
                    name: call,
                    pos,
                    freq_hz: f,
                    power_w,
                    modulation,
                },
                on_air_utc_hours: vec![window(local_to_utc(local, pos.lon_deg), dur)],
                weekdays_only: false,
            },
            None,
        ));
    }

    // Numbered stations: odd whole kHz, fixed minutes past the hour.
    let mut class: Vec<f64> = Vec::new();
    for i in 0..n_num {
        let f = alloc(&mut rng, &mut taken, &mut class, &mut |r| {
            (2 * r.int(1500, 13999) + 1) as f64 * 1000.0
        });
        let minute = [0.0, 15.0, 30.0, 45.0][rng.idx(4)];
        let n_hours = rng.int(2, 3) as usize;
        let mut hours: Vec<u64> = Vec::new();
        while hours.len() < n_hours {
            let h = rng.int(0, 23);
            if !hours.contains(&h) {
                hours.push(h);
            }
        }
        hours.sort_unstable();
        let dur_min = rng.int(8, 20) as f64;
        let wins: Vec<(f64, f64)> = hours
            .iter()
            .map(|&h| window(h as f64 + minute / 60.0, dur_min / 60.0))
            .collect();
        let site = SITES[rng.idx(SITES.len())];
        let pos = jitter(&mut rng, site, 2.0);
        let tag = letters(&mut rng, 2);
        let power_w = rng.range(5_000.0, 20_000.0);
        let tone_hz = rng.range(500.0, 900.0);
        out.push((
            Scheduled {
                station: Station {
                    name: format!("NUMBERS {}{}", tag, i + 1),
                    pos,
                    freq_hz: f,
                    power_w,
                    modulation: Modulation::Am {
                        tone_hz,
                        depth: 0.6,
                    },
                },
                on_air_utc_hours: wins,
                weekdays_only: false,
            },
            None,
        ));
    }

    out.truncate(count);
    out
}

/// Deterministic background crowd: exactly `count` stations for a given seed.
pub fn generate(seed: u64, count: usize) -> Vec<Scheduled> {
    gen_all(seed, count).into_iter().map(|(s, _)| s).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy(win: Vec<(f64, f64)>, weekdays_only: bool) -> Scheduled {
        Scheduled {
            station: Station {
                name: "T".into(),
                pos: LatLon::new(0.0, 0.0),
                freq_hz: 7_000_000.0,
                power_w: 10.0,
                modulation: Modulation::Carrier,
            },
            on_air_utc_hours: win,
            weekdays_only,
        }
    }

    #[test]
    fn deterministic_per_seed() {
        let a = generate(42, 120);
        let b = generate(42, 120);
        let c = generate(43, 120);
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(b.iter()) {
            assert_eq!(x.station.name, y.station.name);
            assert_eq!(x.station.freq_hz, y.station.freq_hz);
            assert_eq!(x.on_air_utc_hours, y.on_air_utc_hours);
        }
        assert!(a
            .iter()
            .zip(c.iter())
            .any(|(x, y)| x.station.freq_hz != y.station.freq_hz));
    }

    #[test]
    fn count_respected() {
        for n in [0usize, 1, 5, 40, 100, 333] {
            assert_eq!(generate(1, n).len(), n);
        }
    }

    #[test]
    fn frequencies_in_hf() {
        for s in generate(9, 400) {
            let f = s.station.freq_hz;
            assert!((1.8e6..=30.0e6).contains(&f), "{} at {}", s.station.name, f);
        }
    }

    #[test]
    fn spacing_or_exact_sharing() {
        let l = generate(5, 300);
        let mut shared = 0usize;
        for i in 0..l.len() {
            for j in (i + 1)..l.len() {
                let d = (l[i].station.freq_hz - l[j].station.freq_hz).abs();
                assert!(
                    d >= 1000.0 || d == 0.0,
                    "{} vs {}",
                    l[i].station.name,
                    l[j].station.name
                );
                if d == 0.0 {
                    shared += 1;
                }
            }
        }
        assert!(shared < l.len() / 3);
    }

    #[test]
    fn window_wraps_midnight() {
        let s = dummy(vec![(22.0, 2.0)], false);
        assert!(is_on_air(&s, 23.5, 0));
        assert!(is_on_air(&s, 1.0, 0));
        assert!(!is_on_air(&s, 3.0, 0));
        assert!(!is_on_air(&s, 12.0, 0));
    }

    #[test]
    fn broadcasters_evening_local() {
        let all = gen_all(7, 400);
        let mut n = 0usize;
        let mut ok = 0usize;
        for (s, t) in &all {
            if let Some(lon) = t {
                n += 1;
                let (a, b) = s.on_air_utc_hours[0];
                let dur = (b - a).rem_euclid(24.0);
                let local = (a + dur / 2.0 + lon / 15.0).rem_euclid(24.0);
                if (17.0..24.0).contains(&local) {
                    ok += 1;
                }
            }
        }
        assert!(n >= 100);
        assert!(ok as f64 / n as f64 > 0.6);
    }

    #[test]
    fn weekday_gating() {
        let s = dummy(vec![(0.0, 24.0)], true);
        assert!(is_on_air(&s, 12.0, 2));
        assert!(!is_on_air(&s, 12.0, 5));
        assert!(!is_on_air(&s, 12.0, 6));
        let l = vec![s, dummy(vec![(0.0, 24.0)], false)];
        assert_eq!(active(&l, 12.0, 6).len(), 1);
        assert!((band_activity_fraction(&l, 6e6, 8e6, 12.0, 6) - 0.5).abs() < 1e-9);
        assert_eq!(band_activity_fraction(&l, 1e6, 2e6, 12.0, 6), 0.0);
    }

    #[test]
    fn positions_valid() {
        for s in generate(11, 300) {
            let p = s.station.pos;
            assert!((-90.0..=90.0).contains(&p.lat_deg));
            assert!((-180.0..=180.0).contains(&p.lon_deg));
            assert!(s.station.power_w > 0.0);
            for (a, b) in s.on_air_utc_hours {
                assert!((0.0..=24.0).contains(&a) && (0.0..=24.0).contains(&b));
            }
        }
    }
}
