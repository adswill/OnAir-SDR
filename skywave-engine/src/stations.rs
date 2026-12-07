// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Virtual transmitters for the local proof of concept.

use crate::geo::LatLon;

#[derive(Clone, Debug, PartialEq)]
pub enum Modulation {
    /// Plain carrier.
    Carrier,
    /// Amplitude modulation with one audio test tone.
    Am { tone_hz: f64, depth: f64 },
    /// Morse code, carrier keyed on and off.
    Cw { text: String, wpm: f64 },
}

#[derive(Clone, Debug)]
pub struct Station {
    pub name: String,
    pub pos: LatLon,
    pub freq_hz: f64,
    /// Radiated power in watts (ERP).
    pub power_w: f64,
    pub modulation: Modulation,
}

/// A small made-up set of stations so there is always something to hear.
/// Names are invented for this simulator.
pub fn default_stations() -> Vec<Station> {
    vec![
        Station {
            name: "SKYWAVE-AM1".into(),
            pos: LatLon::new(48.86, 2.35),
            freq_hz: 6_000_000.0,
            power_w: 100_000.0,
            modulation: Modulation::Am {
                tone_hz: 1000.0,
                depth: 0.8,
            },
        },
        Station {
            name: "SKYWAVE-AM2".into(),
            pos: LatLon::new(40.71, -74.01),
            freq_hz: 9_700_000.0,
            power_w: 50_000.0,
            modulation: Modulation::Am {
                tone_hz: 600.0,
                depth: 0.7,
            },
        },
        Station {
            name: "SKYWAVE-CW1".into(),
            pos: LatLon::new(35.68, 139.69),
            freq_hz: 14_100_000.0,
            power_w: 100.0,
            modulation: Modulation::Cw {
                text: "VVV DE SKYWAVE BEACON".into(),
                wpm: 15.0,
            },
        },
        Station {
            name: "SKYWAVE-CW2".into(),
            pos: LatLon::new(55.75, 37.62),
            freq_hz: 7_030_000.0,
            power_w: 20.0,
            modulation: Modulation::Cw {
                text: "CQ CQ DE SKYWAVE TEST".into(),
                wpm: 20.0,
            },
        },
    ]
}

fn morse(c: char) -> Option<&'static str> {
    Some(match c {
        'A' => ".-",
        'B' => "-...",
        'C' => "-.-.",
        'D' => "-..",
        'E' => ".",
        'F' => "..-.",
        'G' => "--.",
        'H' => "....",
        'I' => "..",
        'J' => ".---",
        'K' => "-.-",
        'L' => ".-..",
        'M' => "--",
        'N' => "-.",
        'O' => "---",
        'P' => ".--.",
        'Q' => "--.-",
        'R' => ".-.",
        'S' => "...",
        'T' => "-",
        'U' => "..-",
        'V' => "...-",
        'W' => ".--",
        'X' => "-..-",
        'Y' => "-.--",
        'Z' => "--..",
        '0' => "-----",
        '1' => ".----",
        '2' => "..---",
        '3' => "...--",
        '4' => "....-",
        '5' => ".....",
        '6' => "-....",
        '7' => "--...",
        '8' => "---..",
        '9' => "----.",
        '/' => "-..-.",
        '?' => "..--..",
        '.' => ".-.-.-",
        ',' => "--..--",
        _ => return None,
    })
}

/// Turns text into on/off keying, one entry per "dit" time unit.
/// Dit = 1 on, dah = 3 on, gap inside a letter = 1 off, between letters = 3 off,
/// between words = 7 off. The message repeats with a pause at the end.
pub struct MorseKeyer {
    units: Vec<bool>,
    unit_secs: f64,
}

impl MorseKeyer {
    pub fn new(text: &str, wpm: f64) -> MorseKeyer {
        let mut units: Vec<bool> = Vec::new();
        for ch in text.chars() {
            if ch == ' ' {
                units.extend([false; 4]);
                continue;
            }
            if let Some(code) = morse(ch.to_ascii_uppercase()) {
                for (i, e) in code.chars().enumerate() {
                    if i > 0 {
                        units.push(false);
                    }
                    let on = if e == '-' { 3 } else { 1 };
                    units.extend(std::iter::repeat_n(true, on));
                }
                units.extend([false; 3]);
            }
        }
        units.extend([false; 4]);
        MorseKeyer {
            units,
            // The standard word "PARIS" is 50 units long.
            unit_secs: 1.2 / wpm.max(1.0),
        }
    }

    pub fn units(&self) -> &[bool] {
        &self.units
    }

    pub fn keyed(&self, t_secs: f64) -> bool {
        let idx = (t_secs / self.unit_secs) as usize % self.units.len();
        self.units[idx]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn letter_e_is_one_dit() {
        let k = MorseKeyer::new("E", 20.0);
        assert_eq!(
            k.units(),
            &[true, false, false, false, false, false, false, false]
        );
    }

    #[test]
    fn letter_a_is_dit_dah() {
        let k = MorseKeyer::new("A", 20.0);
        assert_eq!(&k.units()[..8], &[true, false, true, true, true, false, false, false]);
    }

    #[test]
    fn word_gap_is_seven_units() {
        // E E : dit, 3 off (letter gap) + 4 off (word gap) = 7 off, then dit.
        let k = MorseKeyer::new("E E", 20.0);
        let u = k.units();
        assert!(u[0]);
        assert!(u[1..8].iter().all(|x| !x));
        assert!(u[8]);
    }

    #[test]
    fn paris_is_fifty_units_at_the_word_rate() {
        // "PARIS " = 50 units; our message also adds a 4 unit pause at the end
        // of the text, so compare the part before it.
        let k = MorseKeyer::new("PARIS ", 12.0);
        assert_eq!(k.units().len() - 4, 50);
        // 12 wpm = 1 word (50 units) in 5 s, so a unit lasts 0.1 s.
        assert!(k.keyed(0.05)); // first dit of P
        assert!(!k.keyed(0.15)); // gap after it
    }

    #[test]
    fn default_stations_have_sane_values() {
        for s in default_stations() {
            assert!(s.freq_hz > 1e6 && s.freq_hz < 30e6);
            assert!(s.power_w > 0.0);
            assert!(s.pos.lat_deg.abs() <= 90.0);
        }
    }
}
