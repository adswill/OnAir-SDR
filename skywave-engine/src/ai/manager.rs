// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Decides how many computer-run stations ("bots") are on the air and where,
//! so the HF bands are never empty, and fades them out as real players arrive.
//!
//! - `target_bot_count(humans, max_bots, utc_hours) -> usize`: desired number
//!   of bots. About `max_bots` with no humans (modulated 60%..100% by a mild
//!   world-activity curve peaking in the evening UTC), ~70% at 10 humans, ~40%
//!   at 30, floor of 10% of `max_bots` from 100 humans on. Monotone
//!   non-increasing in humans for a fixed hour, never above `max_bots`.
//! - `Slot { bot_id, freq_hz, mode, since_secs }`: one assigned frequency.
//!   `mode` is an opaque code chosen by the caller.
//! - `Plan`: a set of slots plus a count of slots that had to share.
//! - `assign_frequencies(ids, preferred, spacing_hz, rng) -> Vec<Slot>`: each
//!   bot gets a frequency near its preferred one, at least `spacing_hz` from
//!   already assigned frequencies of the same mode (nudged by multiples of the
//!   spacing within +-3 kHz; sharing accepted after 5 tries).
//! - `Fleet::new(max_bots, seed)`, `update(humans, utc_hours, now_secs) ->
//!   FleetChange { joined, left }`: ids `0..max_bots`; bots leave in a
//!   deterministic random order as the target falls and re-join in reverse
//!   order when it rises, at most 2 changes per call. `set_busy(id, bool)`
//!   protects a bot mid-QSO from removal. `active_ids()` (sorted, unique),
//!   `is_active(id)`, `human_share()` (humans / (humans + active bots)).

use crate::rng::Rng;

/// UTC hour at which world activity peaks.
const PEAK_HOUR_UTC: f64 = 19.0;
/// Maximum number of joins/leaves per `Fleet::update` call.
const MAX_CHANGES_PER_UPDATE: usize = 2;
/// Maximum nudge from the preferred frequency.
const MAX_NUDGE_HZ: f64 = 3000.0;
/// Frequency used for a bot with no stated preference.
const DEFAULT_FREQ_HZ: f64 = 7_100_000.0;

/// Mild world-activity curve, 0.6 (quietest) to 1.0 (at the peak hour).
fn activity(utc_hours: f64) -> f64 {
    let phase = 2.0 * std::f64::consts::PI * (utc_hours - PEAK_HOUR_UTC) / 24.0;
    0.8 + 0.2 * phase.cos()
}

/// Fraction of bots kept for a given number of humans (piecewise linear).
fn human_factor(humans: usize) -> f64 {
    const PTS: [(f64, f64); 4] = [(0.0, 1.0), (10.0, 0.7), (30.0, 0.4), (100.0, 0.1)];
    let h = humans as f64;
    for w in PTS.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if h <= x1 {
            return y0 + (y1 - y0) * (h - x0) / (x1 - x0);
        }
    }
    PTS[PTS.len() - 1].1
}

/// Desired number of bots on the air.
pub fn target_bot_count(humans: usize, max_bots: usize, utc_hours: f64) -> usize {
    if max_bots == 0 {
        return 0;
    }
    let max = max_bots as f64;
    let hours = if utc_hours.is_finite() { utc_hours } else { PEAK_HOUR_UTC };
    let raw = max * activity(hours) * human_factor(humans);
    let floor = 0.1 * max;
    let t = raw.max(floor).min(max);
    (t.round() as usize).min(max_bots)
}

/// One frequency assignment.
#[derive(Debug, Clone, PartialEq)]
pub struct Slot {
    pub bot_id: u32,
    pub freq_hz: f64,
    /// Opaque mode code chosen by the caller.
    pub mode: u8,
    pub since_secs: f64,
}

/// A set of slots plus how many had to share a frequency.
#[derive(Debug, Clone, Default)]
pub struct Plan {
    pub slots: Vec<Slot>,
    pub shared: usize,
}

impl Plan {
    /// Build a plan from slots, counting same-mode pairs closer than `spacing_hz`.
    pub fn from_slots(slots: Vec<Slot>, spacing_hz: f64) -> Plan {
        let mut shared = 0;
        for (i, a) in slots.iter().enumerate() {
            if slots[..i]
                .iter()
                .any(|b| b.mode == a.mode && (b.freq_hz - a.freq_hz).abs() < spacing_hz - 1e-6)
            {
                shared += 1;
            }
        }
        Plan { slots, shared }
    }
}

fn is_free(taken: &[Slot], mode: u8, freq: f64, spacing: f64) -> bool {
    !taken
        .iter()
        .any(|s| s.mode == mode && (s.freq_hz - freq).abs() < spacing - 1e-6)
}

/// Give every bot a frequency near its preferred one, keeping `spacing_hz`
/// between same-mode stations where possible. Never panics.
pub fn assign_frequencies(
    ids: &[u32],
    preferred: &[(u32, f64, u8)],
    spacing_hz: f64,
    rng: &mut Rng,
) -> Vec<Slot> {
    let mut out: Vec<Slot> = Vec::with_capacity(ids.len());
    let spacing = if spacing_hz.is_finite() && spacing_hz > 0.0 { spacing_hz } else { 0.0 };
    for &id in ids {
        let (pref, mode) = preferred
            .iter()
            .find(|p| p.0 == id)
            .map(|p| (p.1, p.2))
            .unwrap_or((DEFAULT_FREQ_HZ, 0));
        let pref = if pref.is_finite() { pref } else { DEFAULT_FREQ_HZ };
        let mut chosen = pref;
        if spacing > 0.0 && !is_free(&out, mode, pref, spacing) {
            let max_k = ((MAX_NUDGE_HZ / spacing).floor() as u64).max(1);
            let mut found = false;
            // Tries 1..=4: random nudges by multiples of the spacing.
            for _ in 0..4 {
                let k = 1 + rng.next_u64() % max_k;
                let sign = if rng.next_u64() & 1 == 0 { 1.0 } else { -1.0 };
                let cand = pref + sign * k as f64 * spacing;
                chosen = cand;
                if is_free(&out, mode, cand, spacing) {
                    found = true;
                    break;
                }
            }
            // Try 5: nearest free multiple, scanning outward.
            if !found {
                for k in 1..=max_k {
                    let up = pref + k as f64 * spacing;
                    let down = pref - k as f64 * spacing;
                    if is_free(&out, mode, up, spacing) {
                        chosen = up;
                        found = true;
                        break;
                    }
                    if is_free(&out, mode, down, spacing) {
                        chosen = down;
                        found = true;
                        break;
                    }
                }
            }
            if !found {
                chosen = pref; // accept sharing
            }
        }
        out.push(Slot { bot_id: id, freq_hz: chosen, mode, since_secs: 0.0 });
    }
    out
}

/// Bots that joined or left during one `Fleet::update`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FleetChange {
    pub joined: Vec<u32>,
    pub left: Vec<u32>,
}

/// The pool of computer-run stations and who is currently on the air.
#[derive(Debug, Clone)]
pub struct Fleet {
    max_bots: usize,
    /// Deterministic random order; bots leave from the back, join from the front.
    order: Vec<u32>,
    active: Vec<bool>,
    busy: Vec<bool>,
    humans: usize,
}

impl Fleet {
    pub fn new(max_bots: usize, seed: u64) -> Fleet {
        let mut rng = Rng::new(seed);
        let mut order: Vec<u32> = (0..max_bots as u32).collect();
        for i in (1..order.len()).rev() {
            let j = (rng.next_u64() % (i as u64 + 1)) as usize;
            order.swap(i, j);
        }
        Fleet {
            max_bots,
            order,
            active: vec![true; max_bots],
            busy: vec![false; max_bots],
            humans: 0,
        }
    }

    /// Mark a bot as mid-QSO (it will not be removed while busy).
    pub fn set_busy(&mut self, id: u32, busy: bool) {
        if let Some(b) = self.busy.get_mut(id as usize) {
            *b = busy;
        }
    }

    /// Move the fleet towards the target, at most 2 changes per call.
    pub fn update(&mut self, humans: usize, utc_hours: f64, _now_secs: f64) -> FleetChange {
        self.humans = humans;
        let target = target_bot_count(humans, self.max_bots, utc_hours);
        let mut count = self.active.iter().filter(|&&a| a).count();
        let mut change = FleetChange::default();
        let mut changes = 0;
        while changes < MAX_CHANGES_PER_UPDATE && count != target {
            if count > target {
                let pos = self
                    .order
                    .iter()
                    .rposition(|&id| self.active[id as usize] && !self.busy[id as usize]);
                match pos {
                    Some(p) => {
                        let id = self.order[p];
                        self.active[id as usize] = false;
                        change.left.push(id);
                        count -= 1;
                        changes += 1;
                    }
                    None => break,
                }
            } else {
                let pos = self.order.iter().position(|&id| !self.active[id as usize]);
                match pos {
                    Some(p) => {
                        let id = self.order[p];
                        self.active[id as usize] = true;
                        change.joined.push(id);
                        count += 1;
                        changes += 1;
                    }
                    None => break,
                }
            }
        }
        change
    }

    /// Sorted, unique ids of bots on the air.
    pub fn active_ids(&self) -> Vec<u32> {
        (0..self.max_bots as u32)
            .filter(|&id| self.active[id as usize])
            .collect()
    }

    pub fn is_active(&self, id: u32) -> bool {
        self.active.get(id as usize).copied().unwrap_or(false)
    }

    /// humans / (humans + active bots), for the UI.
    pub fn human_share(&self) -> f64 {
        let bots = self.active.iter().filter(|&&a| a).count();
        let total = self.humans + bots;
        if total == 0 {
            0.0
        } else {
            self.humans as f64 / total as f64
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn max_at_zero_humans_peak_hour() {
        assert_eq!(target_bot_count(0, 100, PEAK_HOUR_UTC), 100);
        let quiet = target_bot_count(0, 100, PEAK_HOUR_UTC - 12.0);
        assert!((58..=62).contains(&quiet), "quiet = {quiet}");
    }

    #[test]
    fn marks_70_and_40_percent() {
        let t10 = target_bot_count(10, 100, PEAK_HOUR_UTC) as f64;
        let t30 = target_bot_count(30, 100, PEAK_HOUR_UTC) as f64;
        assert!((t10 - 70.0).abs() <= 8.0, "t10 = {t10}");
        assert!((t30 - 40.0).abs() <= 8.0, "t30 = {t30}");
    }

    #[test]
    fn floor_at_many_humans() {
        for h in [0.0, 6.0, 12.0, 19.0] {
            let t = target_bot_count(1000, 100, h);
            assert_eq!(t, 10, "hour {h}");
        }
        assert_eq!(target_bot_count(5, 0, 12.0), 0);
    }

    #[test]
    fn monotone_in_humans_and_capped() {
        for hour in [0.0, 5.5, 12.0, 19.0, 23.9] {
            let mut prev = usize::MAX;
            for h in 0..300 {
                let t = target_bot_count(h, 80, hour);
                assert!(t <= prev, "hour {hour} humans {h}");
                assert!(t <= 80);
                prev = t;
            }
        }
    }

    #[test]
    fn update_changes_at_most_two() {
        let mut f = Fleet::new(60, 7);
        for step in 0..100 {
            let humans = if step < 50 { 40 } else { 0 };
            let c = f.update(humans, 19.0, step as f64);
            assert!(c.joined.len() + c.left.len() <= 2);
        }
    }

    #[test]
    fn busy_bots_not_removed_until_free() {
        let mut f = Fleet::new(20, 3);
        for id in 0..20 {
            f.set_busy(id, true);
        }
        for i in 0..50 {
            let c = f.update(500, 19.0, i as f64);
            assert!(c.left.is_empty());
        }
        assert_eq!(f.active_ids().len(), 20);
        for id in 0..20 {
            f.set_busy(id, false);
        }
        for i in 0..50 {
            f.update(500, 19.0, i as f64);
        }
        assert_eq!(f.active_ids().len(), target_bot_count(500, 20, 19.0));
    }

    #[test]
    fn deterministic_per_seed() {
        let run = |seed| {
            let mut f = Fleet::new(40, seed);
            let mut log = Vec::new();
            for i in 0..40 {
                log.push(f.update(i * 2, 10.0, i as f64));
            }
            (log, f.active_ids())
        };
        assert_eq!(run(5), run(5));
        assert_ne!(run(5).0, run(6).0);
    }

    #[test]
    fn assign_keeps_spacing_when_possible() {
        let ids: Vec<u32> = (0..50).collect();
        let pref: Vec<(u32, f64, u8)> = ids
            .iter()
            .map(|&i| (i, 7_100_000.0 + (i as f64) * 200.0, 1))
            .collect();
        let mut rng = Rng::new(11);
        let slots = assign_frequencies(&ids, &pref, 100.0, &mut rng);
        assert_eq!(slots.len(), 50);
        for (i, a) in slots.iter().enumerate() {
            for b in &slots[..i] {
                assert!((a.freq_hz - b.freq_hz).abs() >= 100.0 - 1e-6);
            }
        }
    }

    #[test]
    fn assign_never_panics_when_crowded() {
        let ids: Vec<u32> = (0..500).collect();
        let pref: Vec<(u32, f64, u8)> = ids.iter().map(|&i| (i, 14_200_000.0, 2)).collect();
        let mut rng = Rng::new(1);
        let slots = assign_frequencies(&ids, &pref, 1000.0, &mut rng);
        assert_eq!(slots.len(), 500);
        let _ = Plan::from_slots(slots, 1000.0);
        let none = assign_frequencies(&[1, 2], &[], 0.0, &mut rng);
        assert_eq!(none.len(), 2);
    }

    #[test]
    fn active_ids_sorted_unique() {
        let mut f = Fleet::new(30, 9);
        for i in 0..30 {
            f.update(25, 3.0, i as f64);
        }
        let ids = f.active_ids();
        let mut sorted = ids.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(ids, sorted);
        assert!(ids.iter().all(|&id| f.is_active(id)));
    }

    #[test]
    fn fleet_size_follows_target() {
        let mut f = Fleet::new(50, 2);
        for i in 0..100 {
            f.update(30, 19.0, i as f64);
        }
        assert_eq!(f.active_ids().len(), target_bot_count(30, 50, 19.0));
        for i in 0..100 {
            f.update(0, 19.0, i as f64);
        }
        assert_eq!(f.active_ids().len(), 50);
        let share = f.human_share();
        assert_eq!(share, 0.0);
    }
}
