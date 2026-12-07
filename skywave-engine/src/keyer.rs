// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! CW keyer: straight key and iambic (A/B) paddle logic, macros and text keying.
//!
//! API SUMMARY
//! - `KeyerMode::{Straight, IambicA, IambicB}`
//! - `Keyer::new(mode, wpm)`, `set_wpm(wpm)`, `paddle(dit, dah, now_secs)`,
//!   `straight(down, now_secs)`, `tick(now_secs) -> bool` (carrier keyed now).
//!   Time is injected by the caller; the keyer never reads a clock.
//!   Dit = 1.2 / wpm seconds, dah = 3 dits, element gap = 1 dit. A WPM change
//!   applies from the next element (the running element and its gap keep
//!   their length).
//! - `Macros::new()` with defaults "CQ", "RST", "73"; `get`, `set`, `names`.
//! - `expand(template, call, name)` replaces `{CALL}` and `{NAME}`.
//! - `text_to_keying_events(text, wpm) -> Vec<(bool, f64)>` (on/off, seconds).

use crate::stations::MorseKeyer;

/// Keying mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeyerMode {
    Straight,
    IambicA,
    IambicB,
}

#[derive(Clone, Copy, Debug)]
enum State {
    Idle,
    /// Element sounding until `end`; `gap` is the following silence length.
    On { is_dit: bool, end: f64, gap: f64 },
    /// Inter-element gap until `end`.
    Off { end: f64 },
}

/// Time-injected CW keyer.
pub struct Keyer {
    mode: KeyerMode,
    wpm: f64,
    dit_down: bool,
    dah_down: bool,
    dit_mem: bool,
    dah_mem: bool,
    straight_down: bool,
    last_dit: Option<bool>,
    state: State,
}

impl Keyer {
    pub fn new(mode: KeyerMode, wpm: f64) -> Keyer {
        Keyer {
            mode,
            wpm: wpm.max(1.0),
            dit_down: false,
            dah_down: false,
            dit_mem: false,
            dah_mem: false,
            straight_down: false,
            last_dit: None,
            state: State::Idle,
        }
    }

    pub fn set_wpm(&mut self, wpm: f64) {
        self.wpm = wpm.max(1.0);
    }

    fn dit_secs(&self) -> f64 {
        1.2 / self.wpm
    }

    /// Update paddle state at `now_secs`.
    pub fn paddle(&mut self, dit: bool, dah: bool, now_secs: f64) {
        self.advance(now_secs);
        if self.mode != KeyerMode::Straight {
            let new_dit = dit && !self.dit_down;
            let new_dah = dah && !self.dah_down;
            match self.state {
                State::On { is_dit, .. } => {
                    if new_dit && !is_dit {
                        self.dit_mem = true;
                    }
                    if new_dah && is_dit {
                        self.dah_mem = true;
                    }
                }
                State::Off { .. } => {
                    if new_dit {
                        self.dit_mem = true;
                    }
                    if new_dah {
                        self.dah_mem = true;
                    }
                }
                State::Idle => {}
            }
        }
        self.dit_down = dit;
        self.dah_down = dah;
        self.advance(now_secs);
    }

    /// Straight key up/down.
    pub fn straight(&mut self, down: bool, now_secs: f64) {
        self.advance(now_secs);
        self.straight_down = down;
    }

    /// Advance to `now_secs`; returns whether the carrier is keyed.
    pub fn tick(&mut self, now_secs: f64) -> bool {
        self.advance(now_secs);
        match self.mode {
            KeyerMode::Straight => self.straight_down,
            _ => self.straight_down || matches!(self.state, State::On { .. }),
        }
    }

    fn start_element(&mut self, is_dit: bool, t: f64) {
        let dit = self.dit_secs();
        let len = if is_dit { dit } else { 3.0 * dit };
        // Opposite paddle held at start counts as remembered (squeeze).
        if is_dit {
            self.dit_mem = false;
            self.dah_mem = self.dah_down;
        } else {
            self.dah_mem = false;
            self.dit_mem = self.dit_down;
        }
        self.last_dit = Some(is_dit);
        self.state = State::On {
            is_dit,
            end: t + len,
            gap: dit,
        };
    }

    fn choose(&self) -> Option<bool> {
        let want_dit = self.dit_down || self.dit_mem;
        let want_dah = self.dah_down || self.dah_mem;
        match (want_dit, want_dah) {
            (false, false) => None,
            (true, false) => Some(true),
            (false, true) => Some(false),
            (true, true) => Some(!self.last_dit.unwrap_or(false)),
        }
    }

    fn advance(&mut self, now: f64) {
        if self.mode == KeyerMode::Straight {
            return;
        }
        loop {
            match self.state {
                State::Idle => {
                    match self.choose() {
                        Some(d) => self.start_element(d, now),
                        None => self.last_dit = None,
                    }
                    break;
                }
                State::On { end, gap, .. } => {
                    if now < end {
                        break;
                    }
                    if self.mode == KeyerMode::IambicA && !self.dit_down && !self.dah_down {
                        // Mode A: releasing during the element drops the memory.
                        self.dit_mem = false;
                        self.dah_mem = false;
                    }
                    self.state = State::Off { end: end + gap };
                }
                State::Off { end } => {
                    if now < end {
                        break;
                    }
                    match self.choose() {
                        Some(d) => self.start_element(d, end),
                        None => {
                            self.last_dit = None;
                            self.state = State::Idle;
                            break;
                        }
                    }
                }
            }
        }
    }
}

/// Named text snippets for sending.
pub struct Macros {
    items: Vec<(String, String)>,
}

impl Default for Macros {
    fn default() -> Self {
        Macros::new()
    }
}

impl Macros {
    pub fn new() -> Macros {
        Macros {
            items: vec![
                ("CQ".to_string(), "CQ CQ DE {CALL} {CALL} K".to_string()),
                ("RST".to_string(), "UR RST 599 599".to_string()),
                ("73".to_string(), "73 TU EE".to_string()),
            ],
        }
    }

    pub fn get(&self, name: &str) -> Option<&str> {
        self.items
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, t)| t.as_str())
    }

    pub fn set(&mut self, name: &str, text: &str) {
        if let Some(item) = self.items.iter_mut().find(|(n, _)| n == name) {
            item.1 = text.to_string();
        } else {
            self.items.push((name.to_string(), text.to_string()));
        }
    }

    pub fn names(&self) -> Vec<&str> {
        self.items.iter().map(|(n, _)| n.as_str()).collect()
    }
}

/// Replaces `{CALL}` and `{NAME}` in `template`.
pub fn expand(template: &str, call: &str, name: &str) -> String {
    template.replace("{CALL}", call).replace("{NAME}", name)
}

/// Converts text to run-length keying events (on/off, duration in seconds).
pub fn text_to_keying_events(text: &str, wpm: f64) -> Vec<(bool, f64)> {
    let unit = 1.2 / wpm.max(1.0);
    let keyer = MorseKeyer::new(text, wpm);
    let mut out: Vec<(bool, f64)> = Vec::new();
    let mut run: Option<(bool, usize)> = None;
    for &u in keyer.units() {
        run = match run {
            Some((s, n)) if s == u => Some((s, n + 1)),
            Some((s, n)) => {
                out.push((s, n as f64 * unit));
                Some((u, 1))
            }
            None => Some((u, 1)),
        };
    }
    if let Some((s, n)) = run {
        out.push((s, n as f64 * unit));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs 1 ms ticks; events are (ms, dit, dah). Returns per-ms keyed states.
    fn run(k: &mut Keyer, total_ms: usize, events: &[(usize, bool, bool)]) -> Vec<bool> {
        let mut v = Vec::new();
        for i in 0..total_ms {
            let t = i as f64 * 0.001;
            for &(ms, d, h) in events {
                if ms == i {
                    k.paddle(d, h, t);
                }
            }
            v.push(k.tick(t));
        }
        v
    }

    /// Run lengths in ms of (state, length), starting at the first "on".
    fn runs(states: &[bool]) -> Vec<(bool, usize)> {
        let mut out: Vec<(bool, usize)> = Vec::new();
        for &s in states {
            match out.last_mut() {
                Some((p, n)) if *p == s => *n += 1,
                _ => out.push((s, 1)),
            }
        }
        if matches!(out.first(), Some((false, _))) {
            out.remove(0);
        }
        out
    }

    fn near(a: usize, b: usize) -> bool {
        (a as i64 - b as i64).abs() <= 2
    }

    #[test]
    fn straight_key_passes_through() {
        let mut k = Keyer::new(KeyerMode::Straight, 20.0);
        assert!(!k.tick(0.0));
        k.straight(true, 0.1);
        assert!(k.tick(0.1));
        assert!(k.tick(0.5));
        k.straight(false, 0.6);
        assert!(!k.tick(0.6));
        k.paddle(true, true, 0.7);
        assert!(!k.tick(0.9));
    }

    #[test]
    fn iambic_dit_only_repeats() {
        let mut k = Keyer::new(KeyerMode::IambicA, 20.0);
        let s = run(&mut k, 700, &[(0, true, false)]);
        let r = runs(&s);
        assert!(r.len() >= 8);
        for (i, &(on, n)) in r.iter().enumerate().take(r.len() - 1) {
            assert_eq!(on, i % 2 == 0);
            assert!(near(n, 60), "run {} was {} ms", i, n);
        }
    }

    #[test]
    fn squeeze_alternates_dit_dah() {
        let mut k = Keyer::new(KeyerMode::IambicB, 20.0);
        let s = run(&mut k, 1000, &[(0, true, true)]);
        let r = runs(&s);
        let ons: Vec<usize> = r.iter().filter(|x| x.0).map(|x| x.1).collect();
        assert!(ons.len() >= 4);
        assert!(near(ons[0], 60) && near(ons[1], 180));
        assert!(near(ons[2], 60) && near(ons[3], 180));
    }

    #[test]
    fn mode_a_and_b_differ_on_release() {
        // Squeeze, release both during the first dit.
        let ev = [(0, true, true), (20, false, false)];
        let mut a = Keyer::new(KeyerMode::IambicA, 20.0);
        let ra = runs(&run(&mut a, 600, &ev));
        let mut b = Keyer::new(KeyerMode::IambicB, 20.0);
        let rb = runs(&run(&mut b, 600, &ev));
        let ons_a: Vec<usize> = ra.iter().filter(|x| x.0).map(|x| x.1).collect();
        let ons_b: Vec<usize> = rb.iter().filter(|x| x.0).map(|x| x.1).collect();
        assert_eq!(ons_a.len(), 1);
        assert_eq!(ons_b.len(), 2);
        assert!(near(ons_b[0], 60) && near(ons_b[1], 180));
    }

    #[test]
    fn wpm_change_applies_to_next_element() {
        let mut k = Keyer::new(KeyerMode::IambicA, 20.0);
        let mut states = Vec::new();
        for i in 0..800 {
            let t = i as f64 * 0.001;
            if i == 0 {
                k.paddle(true, false, t);
            }
            if i == 130 {
                k.set_wpm(10.0);
            }
            states.push(k.tick(t));
        }
        let ons: Vec<usize> = runs(&states).iter().filter(|x| x.0).map(|x| x.1).collect();
        assert!(near(ons[0], 60) && near(ons[1], 60));
        assert!(near(ons[2], 120));
    }

    #[test]
    fn macro_expansion() {
        let m = Macros::new();
        assert_eq!(
            expand(m.get("CQ").unwrap(), "W1AW", "BOB"),
            "CQ CQ DE W1AW W1AW K"
        );
        assert_eq!(expand("HI {NAME}", "X", "ANN"), "HI ANN");
        assert_eq!(m.get("73"), Some("73 TU EE"));
        assert_eq!(m.get("RST"), Some("UR RST 599 599"));
    }

    #[test]
    fn events_for_e_have_one_dit_on_time() {
        let ev = text_to_keying_events("E", 20.0);
        let on: f64 = ev.iter().filter(|e| e.0).map(|e| e.1).sum();
        assert!((on - 0.06).abs() < 1e-9);
    }
}
