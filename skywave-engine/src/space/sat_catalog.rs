// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//! - `enum Payload`: `Linear`, `Fm`, `CwBeacon`, `Digipeater`.
//! - `struct Sat`: orbit, payload and a short description.
//! - `catalog()`: 12 fictional amateur satellites in HF uplink/downlink bands.
//! - `find(name)`, `downlink_hz(sat)`, `is_in_hf_range(sat)`, `kind_name(payload)`.

use super::satellite::Orbit;
use super::transponder::{FmRepeater, Linear};

/// What a satellite carries.
pub enum Payload {
    Linear(Linear),
    Fm(FmRepeater),
    CwBeacon { freq_hz: f64, eirp_dbw: f64 },
    Digipeater { up_hz: f64, down_hz: f64, baud: u32 },
}

/// A catalogued satellite.
pub struct Sat {
    pub orbit: Orbit,
    pub payload: Payload,
    pub description: &'static str,
}

const EPOCH: f64 = 1_790_000_000.0;

fn orbit(
    name: &'static str,
    altitude_km: f64,
    inclination_deg: f64,
    raan_deg: f64,
    phase0_deg: f64,
    downlink_mhz: f64,
    eirp_w: f64,
) -> Orbit {
    Orbit {
        name,
        altitude_km,
        inclination_deg,
        raan_deg,
        phase0_deg,
        epoch_unix: EPOCH,
        downlink_mhz,
        eirp_w,
    }
}

fn linear(name: &'static str, inverting: bool, eirp_dbw: f64) -> Payload {
    Payload::Linear(Linear {
        name,
        up_lo_hz: 21_100_000.0,
        up_hi_hz: 21_200_000.0,
        down_lo_hz: 28_300_000.0,
        down_hi_hz: 28_400_000.0,
        inverting,
        eirp_dbw,
    })
}

fn fm(name: &'static str, down_hz: f64, ctcss_hz: Option<f64>, eirp_dbw: f64) -> Payload {
    Payload::Fm(FmRepeater {
        name,
        up_hz: 21_250_000.0,
        down_hz,
        ctcss_hz,
        eirp_dbw,
    })
}

/// The built-in catalogue of 12 fictional satellites.
pub fn catalog() -> Vec<Sat> {
    vec![
        Sat {
            orbit: orbit("SKYSAT-1", 420.0, 51.6, 10.0, 0.0, 28.350, 5.0),
            payload: linear("SKYSAT-1 LIN", false, 7.0),
            description: "Low crewed-station-like orbit, non-inverting linear transponder",
        },
        Sat {
            orbit: orbit("AURORA-2", 600.0, 98.0, 40.0, 60.0, 28.350, 4.0),
            payload: linear("AURORA-2 LIN", true, 6.0),
            description: "Sun-synchronous, inverting linear transponder",
        },
        Sat {
            orbit: orbit("NIMBUS-HF", 800.0, 98.0, 130.0, 150.0, 29.600, 6.0),
            payload: fm("NIMBUS-HF FM", 29_600_000.0, Some(67.0), 8.0),
            description: "Sun-synchronous FM repeater with 67.0 Hz CTCSS",
        },
        Sat {
            orbit: orbit("PIXIE-3", 550.0, 53.0, 200.0, 220.0, 29.400, 1.0),
            payload: Payload::CwBeacon { freq_hz: 29_400_000.0, eirp_dbw: 0.0 },
            description: "Pico satellite with a CW telemetry beacon",
        },
        Sat {
            orbit: orbit("QUASAR-4", 1200.0, 63.4, 280.0, 300.0, 28.350, 8.0),
            payload: linear("QUASAR-4 LIN", true, 9.0),
            description: "High inclination 63.4 degree orbit, inverting linear transponder",
        },
        Sat {
            orbit: orbit("EQUINOX-5", 900.0, 0.0, 0.0, 90.0, 29.600, 5.0),
            payload: fm("EQUINOX-5 FM", 29_600_000.0, None, 7.0),
            description: "Equatorial orbit FM repeater",
        },
        Sat {
            orbit: orbit("POLARIS-6", 1000.0, 82.0, 70.0, 180.0, 29.520, 3.0),
            payload: Payload::CwBeacon { freq_hz: 29_520_000.0, eirp_dbw: 2.0 },
            description: "Polar orbit CW beacon",
        },
        Sat {
            orbit: orbit("ZEPHYR-7", 700.0, 70.0, 160.0, 250.0, 28.350, 5.0),
            payload: linear("ZEPHYR-7 LIN", false, 6.5),
            description: "Mid-inclination non-inverting linear transponder",
        },
        Sat {
            orbit: orbit("COMET-8", 1500.0, 45.0, 330.0, 20.0, 29.560, 4.0),
            payload: Payload::Digipeater { up_hz: 21_300_000.0, down_hz: 29_560_000.0, baud: 1200 },
            description: "High orbit 1200 baud packet digipeater",
        },
        Sat {
            orbit: orbit("TERRA-9", 500.0, 35.0, 100.0, 110.0, 29.600, 4.0),
            payload: fm("TERRA-9 FM", 29_600_000.0, None, 6.0),
            description: "Low inclination FM repeater",
        },
        Sat {
            orbit: orbit("LUMEN-10", 650.0, 75.0, 240.0, 330.0, 29.450, 2.0),
            payload: Payload::CwBeacon { freq_hz: 29_450_000.0, eirp_dbw: 1.0 },
            description: "CW beacon on a steep orbit",
        },
        Sat {
            orbit: orbit("VEGA-11", 1100.0, 60.0, 310.0, 120.0, 28.350, 7.0),
            payload: linear("VEGA-11 LIN", false, 8.0),
            description: "Linear transponder, mid-high orbit",
        },
    ]
}

/// Look up a satellite by name.
pub fn find(name: &str) -> Option<Sat> {
    catalog().into_iter().find(|s| s.orbit.name == name)
}

/// Centre frequency (Hz) of the downlink or beacon.
pub fn downlink_hz(sat: &Sat) -> f64 {
    match &sat.payload {
        Payload::Linear(l) => 0.5 * (l.down_lo_hz + l.down_hi_hz),
        Payload::Fm(f) => f.down_hz,
        Payload::CwBeacon { freq_hz, .. } => *freq_hz,
        Payload::Digipeater { down_hz, .. } => *down_hz,
    }
}

fn payload_freqs(p: &Payload) -> Vec<f64> {
    match p {
        Payload::Linear(l) => vec![l.up_lo_hz, l.up_hi_hz, l.down_lo_hz, l.down_hi_hz],
        Payload::Fm(f) => vec![f.up_hz, f.down_hz],
        Payload::CwBeacon { freq_hz, .. } => vec![*freq_hz],
        Payload::Digipeater { up_hz, down_hz, .. } => vec![*up_hz, *down_hz],
    }
}

/// True if every payload frequency lies within 1.8..30 MHz.
pub fn is_in_hf_range(sat: &Sat) -> bool {
    payload_freqs(&sat.payload)
        .iter()
        .all(|&f| (1_800_000.0..=30_000_000.0).contains(&f))
}

/// Short name of a payload kind.
pub fn kind_name(p: &Payload) -> &'static str {
    match p {
        Payload::Linear(_) => "Linear transponder",
        Payload::Fm(_) => "FM repeater",
        Payload::CwBeacon { .. } => "CW beacon",
        Payload::Digipeater { .. } => "Digipeater",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space::satellite::look_angles;

    #[test]
    fn twelve_unique_names() {
        let c = catalog();
        assert_eq!(c.len(), 12);
        let mut names: Vec<_> = c.iter().map(|s| s.orbit.name).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), 12);
    }

    #[test]
    fn payload_mix() {
        let c = catalog();
        let n = |k: &str| c.iter().filter(|s| kind_name(&s.payload) == k).count();
        assert_eq!(n("Linear transponder"), 5);
        assert_eq!(n("FM repeater"), 3);
        assert_eq!(n("CW beacon"), 3);
        assert_eq!(n("Digipeater"), 1);
    }

    #[test]
    fn frequencies_in_bands() {
        for s in catalog() {
            assert!(is_in_hf_range(&s), "{}", s.orbit.name);
            for f in payload_freqs(&s.payload) {
                let up = (21_000_000.0..=21_500_000.0).contains(&f);
                let down = (28_000_000.0..=29_700_000.0).contains(&f);
                assert!(up || down, "{} {}", s.orbit.name, f);
            }
            let d = downlink_hz(&s);
            assert!((28_000_000.0..=29_700_000.0).contains(&d));
        }
    }

    #[test]
    fn uplinks_in_passband() {
        for s in catalog() {
            let ups: Vec<f64> = match &s.payload {
                Payload::Linear(l) => vec![l.up_lo_hz, l.up_hi_hz],
                Payload::Fm(f) => vec![f.up_hz],
                Payload::Digipeater { up_hz, .. } => vec![*up_hz],
                Payload::CwBeacon { .. } => vec![],
            };
            for f in ups {
                assert!((21_000_000.0..=21_450_000.0).contains(&f), "{}", s.orbit.name);
            }
        }
    }

    #[test]
    fn inclinations_vary() {
        let c = catalog();
        let mut incs: Vec<i64> = c.iter().map(|s| (s.orbit.inclination_deg * 10.0) as i64).collect();
        incs.sort();
        incs.dedup();
        assert!(incs.len() >= 6);
    }

    #[test]
    fn find_works() {
        assert_eq!(find("SKYSAT-1").unwrap().orbit.altitude_km, 420.0);
        assert!(find("NOPE").is_none());
    }

    #[test]
    fn several_visible_in_a_day() {
        let c = catalog();
        let mut seen = vec![false; c.len()];
        let mut t = EPOCH;
        while t < EPOCH + 86_400.0 {
            for (i, s) in c.iter().enumerate() {
                let (el, _, _) = look_angles(&s.orbit, t, 45.0, 10.0);
                if el > 0.0 {
                    seen[i] = true;
                }
            }
            t += 120.0;
        }
        assert!(seen.iter().filter(|&&b| b).count() >= 3);
    }
}
