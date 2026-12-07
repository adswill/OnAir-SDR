// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! The shared computer-run world: every client derives the same bots purely
//! from `(WORLD_SEED, UTC time)`, so nothing per bot crosses the wire and two
//! players hear the same stations at the same moment.
//!
//! - [`WORLD_SEED`], [`WORLD_EPOCH_UNIX`], [`WORLD_BOTS`]: the single place the
//!   shared constants live (not yet on the wire, see docs/SKY-STATE-GAPS.md).
//! - [`plan_cell`]: pure function `(personas, seed, cell) -> Cell`: who is on air
//!   in one `CELL_SECS` window, mode, dial, frequency, pairing, and the whole
//!   transcript (message text and timing, FT8 slots) of every QSO or CQ run.
//!   No state, no wall clock, no listener input.
//! - [`SharedWorld`]: playback of those plans at a UTC time. Bots fade out as
//!   the server-reported human count rises, in a fixed hash order (same bots
//!   leave first on every client), eased at `FADE_RATE` bots per second.
//!
//! Not shared by design: bots answering a human's CQ live in `ai::world::World`.

use std::collections::{BTreeMap, HashMap};

use crate::ai::ft8bot::{self, Ft8Operator, Heard, Parsed};
use crate::ai::hearing::{self, Mode};
use crate::ai::manager;
use crate::ai::persona::{self, Mode as PMode, Persona};
use crate::ai::qso::{Operator, Phase};
use crate::ai::world::{BotRow, ContactNote, DigitalTx, WorldOut};
use crate::geo::{great_circle_km, LatLon};
use crate::rng::Rng;
use crate::slots::{self, SlotMode};
use crate::stations::{Modulation, Station};

/// Shared world seed. Everyone must use the same value.
pub const WORLD_SEED: u64 = 0x534B_5957_4156_4531;
/// World epoch (2026-01-01T00:00:00Z): cell numbering starts here.
pub const WORLD_EPOCH_UNIX: i64 = 1_767_225_600;
/// Size of the shared bot population (also fixes persona generation).
pub const WORLD_BOTS: usize = 60;
/// Length of one planning window in seconds. A bot session never spans cells.
pub const CELL_SECS: f64 = 900.0;
/// Bots added or removed per second as the human count changes.
pub const FADE_RATE: f64 = 0.2;

const FT8_DIALS: [f64; 7] = [3.573e6, 7.074e6, 10.136e6, 14.074e6, 18.100e6, 21.074e6, 28.074e6];
const SPACING_HZ: f64 = 100.0;

fn sm(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// Stateless hash of `(seed, a, b, c)`.
pub fn mix(seed: u64, a: u64, b: u64, c: u64) -> u64 {
    sm(sm(sm(seed ^ a.wrapping_mul(0x9E37_79B9_7F4A_7C15)) ^ b) ^ c)
}

fn unit(h: u64) -> f64 {
    (h >> 11) as f64 / (1u64 << 53) as f64
}

fn to_hearing(m: PMode) -> Mode {
    match m {
        PMode::Cw => Mode::Cw,
        PMode::Ft8 => Mode::Ft8,
        PMode::Rtty => Mode::Rtty,
        PMode::Psk31 => Mode::Psk31,
    }
}

fn mode_code(m: Mode) -> u8 {
    match m {
        Mode::Cw => 0,
        Mode::Ft8 => 1,
        Mode::Rtty => 2,
        Mode::Psk31 => 3,
        _ => 4,
    }
}

fn is_ft8_dial(f: f64) -> bool {
    FT8_DIALS.iter().any(|d| (d - f).abs() < 1.0)
}

fn is_cq(text: &str) -> bool {
    text.split_whitespace().any(|w| w.eq_ignore_ascii_case("CQ"))
}

fn tx_secs(mode: Mode, text: &str, wpm: f64) -> f64 {
    let n = text.chars().count().max(1) as f64;
    match mode {
        Mode::Cw => n * 12.0 / wpm.clamp(5.0, 60.0),
        Mode::Rtty => n * 0.165,
        Mode::Psk31 => n * 0.32,
        _ => 12.64,
    }
}

/// Cell index containing `unix`.
pub fn cell_of(unix: f64) -> i64 {
    ((unix - WORLD_EPOCH_UNIX as f64) / CELL_SECS).floor() as i64
}

/// One bot's presence in a cell.
#[derive(Debug, Clone, PartialEq)]
pub struct Slot {
    pub bot: usize,
    pub start: f64,
    pub end: f64,
    pub mode: Mode,
    pub dial_hz: f64,
    pub freq_hz: f64,
    pub partner: Option<usize>,
}

/// One scripted transmission.
#[derive(Debug, Clone, PartialEq)]
pub struct TxEvent {
    pub bot: usize,
    pub start: f64,
    pub end: f64,
    pub text: String,
}

/// Everything planned for one window.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Cell {
    pub slots: Vec<Slot>,
    /// Sorted by start time, then bot.
    pub events: Vec<TxEvent>,
    /// Completed contacts: (utc, bot a, bot b, mode).
    pub contacts: Vec<(f64, usize, usize, Mode)>,
}

struct St {
    op: Operator,
    pending: Option<(f64, String)>,
    air_end: f64,
    next_cq: f64,
    partner: Option<usize>,
}

struct Sim<'a> {
    ps: &'a [Persona],
    mode: Mode,
    bots: Vec<usize>,
    st: Vec<St>,
    rng: Rng,
    snr: f64,
    ev: Vec<TxEvent>,
}

impl Sim<'_> {
    fn emit(&mut self, k: usize, text: String, t: f64) {
        let wpm = self.ps[self.bots[k]].wpm;
        let dur = tx_secs(self.mode, &text, wpm);
        self.ev.push(TxEvent { bot: self.bots[k], start: t, end: t + dur, text: text.clone() });
        self.st[k].air_end = t + dur;
        if self.st.len() < 2 {
            return;
        }
        let j = 1 - k;
        let phase_j = self.st[j].op.phase();
        let routed = self.st[j].partner == Some(k)
            || (self.st[j].partner.is_none() && self.st[k].partner == Some(j) && phase_j == Phase::CallingCq);
        let delay = 2.0 + self.rng.uniform() * 10.0;
        if routed {
            let c = hearing::try_copy(&text, self.mode, self.snr, &mut self.rng);
            if c.ok {
                let reply = self.st[j].op.on_heard(&c.text, self.snr, t);
                if self.st[j].partner.is_none() {
                    self.st[j].partner = Some(k);
                }
                if let Some(r) = reply {
                    if self.st[j].pending.is_none() {
                        self.st[j].pending = Some((t + delay, r));
                    }
                }
            }
        } else if is_cq(&text)
            && self.st[k].partner.is_none()
            && phase_j == Phase::Idle
            && self.st[j].pending.is_none()
            && self.st[j].partner.is_none()
        {
            let c = hearing::try_copy(&text, self.mode, self.snr, &mut self.rng);
            if c.ok {
                if let Some(r) = self.st[j].op.answer_cq(&c.text, t) {
                    self.st[j].partner = Some(k);
                    self.st[j].pending = Some((t + delay, r));
                    self.st[k].partner = None;
                }
            }
        }
    }
}

/// CW / RTTY / PSK31: run one or two operators from `t0` to `t1`; returns
/// the time the QSO finished, if it did.
fn sim_text(ps: &[Persona], seed: u64, cu: u64, mode: Mode, bots: &[usize], t0: f64, t1: f64) -> (Vec<TxEvent>, Option<f64>) {
    let b0 = bots[0] as u64;
    let st = bots
        .iter()
        .enumerate()
        .map(|(k, &b)| {
            let p = &ps[b];
            St {
                op: Operator::new(&p.call, &p.name, &p.grid, p.wpm, mix(seed, b as u64, cu, 20)),
                pending: None,
                air_end: 0.0,
                next_cq: if k == 0 {
                    t0 + 2.0 + unit(mix(seed, b as u64, cu, 21)) * 40.0 * (1.4 - p.talkative)
                } else {
                    f64::INFINITY
                },
                partner: None,
            }
        })
        .collect();
    let mut s = Sim {
        ps,
        mode,
        bots: bots.to_vec(),
        st,
        rng: Rng::new(mix(seed, b0, cu, 22)),
        snr: 8.0 + unit(mix(seed, b0, cu, 23)) * 20.0,
        ev: Vec::new(),
    };
    let mut t = t0;
    while t < t1 {
        for k in 0..s.st.len() {
            if matches!(&s.st[k].pending, Some((due, _)) if *due <= t) {
                let (_, txt) = s.st[k].pending.take().unwrap();
                s.emit(k, txt, t);
            }
            match s.st[k].op.phase() {
                Phase::Done => {
                    if s.st[k].pending.is_none() && s.st[k].air_end <= t {
                        return (s.ev, Some(t));
                    }
                }
                Phase::GaveUp => {
                    let p = &ps[s.bots[k]];
                    let seed2 = s.rng.next_u64();
                    s.st[k].op = Operator::new(&p.call, &p.name, &p.grid, p.wpm, seed2);
                    s.st[k].next_cq = t + 20.0 + s.rng.uniform() * 70.0;
                    s.st[k].partner = None;
                    s.st[k].pending = None;
                }
                Phase::Idle => {
                    if s.st[k].pending.is_none() && s.st[k].partner.is_none() && t >= s.st[k].next_cq {
                        let txt = s.st[k].op.start_cq(t);
                        s.emit(k, txt, t);
                    }
                }
                _ => {
                    if let Some(txt) = s.st[k].op.tick(t) {
                        if s.st[k].pending.is_none() {
                            s.emit(k, txt, t);
                        }
                    }
                }
            }
        }
        t += 0.5;
    }
    (s.ev, None)
}

/// FT8: whole-slot script for one or two operators.
fn sim_ft8(ps: &[Persona], seed: u64, cu: u64, bots: &[usize], t0: f64, t1: f64) -> (Vec<TxEvent>, Option<f64>) {
    let b0 = bots[0] as u64;
    let even0 = unit(mix(seed, b0, cu, 30)) < 0.5;
    let mut ops: Vec<Ft8Operator> = bots
        .iter()
        .enumerate()
        .map(|(k, &b)| {
            let p = &ps[b];
            let mut o = Ft8Operator::new(&p.call, &p.grid, mix(seed, b as u64, cu, 31));
            o.set_even_slot(if k == 0 { even0 } else { !even0 });
            o.set_auto_cq(k == 0, 0.6);
            o
        })
        .collect();
    let mut rng = Rng::new(mix(seed, b0, cu, 32));
    let snr = 2.0 + unit(mix(seed, b0, cu, 33)) * 20.0;
    let off = SlotMode::Ft8.tx_start_offset_secs();
    let dur = SlotMode::Ft8.tx_duration_secs();
    let mut prev: Vec<(usize, String)> = Vec::new();
    let mut ev = Vec::new();
    let mut s = slots::slot_index(SlotMode::Ft8, t0) + 1;
    loop {
        let start = s as f64 * SlotMode::Ft8.slot_secs() + off;
        if start + dur > t1 {
            return (ev, None);
        }
        let mut cur: Vec<(usize, String)> = Vec::new();
        for k in 0..ops.len() {
            let mut heard: Vec<Heard> = Vec::new();
            for (from, tx) in prev.iter().filter(|(f, _)| *f != k) {
                let _ = from;
                let c = hearing::try_copy(tx, Mode::Ft8, snr, &mut rng);
                if c.ok {
                    heard.push(Heard { text: c.text, snr_db: snr, freq_hz: 0.0 });
                }
            }
            let mut out: Option<String> = None;
            if ops[k].state() == ft8bot::State::Idle {
                for h in &heard {
                    if matches!(ft8bot::parse_message(&h.text), Parsed::Cq { .. }) {
                        ops[k].set_even_slot(s % 2 == 0);
                        out = ops[k].answer_cq_of(h);
                        if out.is_some() {
                            break;
                        }
                    }
                }
            }
            if out.is_none() {
                out = ops[k].next_message(s, &heard);
            }
            if let Some(text) = out {
                ev.push(TxEvent { bot: bots[k], start, end: start + dur, text: text.clone() });
                cur.push((k, text));
            }
        }
        prev = cur;
        s += 1;
        if ops.iter().any(|o| matches!(o.state(), ft8bot::State::Done | ft8bot::State::GaveUp)) {
            return (ev, Some(start + dur));
        }
    }
}

/// Plan one window of the shared world. Pure in its arguments.
pub fn plan_cell(ps: &[Persona], seed: u64, cell: i64) -> Cell {
    let c0 = WORLD_EPOCH_UNIX as f64 + cell as f64 * CELL_SECS;
    let cu = cell as u64;
    let mid_h = (c0 + CELL_SECS / 2.0).rem_euclid(86400.0) / 3600.0;
    let mut slots: Vec<Slot> = Vec::new();
    for (i, p) in ps.iter().enumerate() {
        let h = |k: u64| mix(seed, i as u64, cu, k);
        let lh = (persona::local_hour(mid_h, p.pos.lon_deg) as usize).min(23);
        let nm = p.modes.len();
        if nm == 0 || unit(h(1)) >= p.hourly_activity[lh] {
            continue;
        }
        let start = c0 + unit(h(2)) * 120.0;
        let end = c0 + CELL_SECS - unit(h(3)) * 120.0;
        let first = (h(4) % nm as u64) as usize;
        let day = (6..18).contains(&lh);
        let mut chosen = None;
        for k in 0..nm {
            let m = p.modes[(first + k) % nm];
            let want = m == PMode::Ft8;
            let cands: Vec<f64> = p.bands_hz.iter().copied().filter(|f| is_ft8_dial(*f) == want).collect();
            if cands.is_empty() {
                continue;
            }
            let mut pc = p.clone();
            pc.bands_hz = cands;
            let score = |f: f64| {
                let hf = (f / 30e6).min(1.0);
                (if day { hf } else { 1.0 - hf }) + unit(mix(seed, i as u64, cu, f as u64)) * 0.6
            };
            if let Some(d) = persona::best_band(&pc, &score) {
                chosen = Some((m, d));
                break;
            }
        }
        let Some((m, dial)) = chosen else { continue };
        let hm = to_hearing(m);
        let r = unit(h(5));
        let off = match (m, hm) {
            (PMode::Ft8, _) => 200.0 + r * 2600.0,
            (_, Mode::Psk31) => 40_000.0 + r * 3000.0,
            (_, Mode::Rtty) => 50_000.0 + r * 3000.0,
            _ => r * 3000.0,
        };
        slots.push(Slot { bot: i, start, end, mode: hm, dial_hz: dial, freq_hz: dial + off, partner: None });
    }

    // Frequency spacing and pairing, per (mode, dial) group, in bot order.
    let mut groups: BTreeMap<(u8, u64), Vec<usize>> = BTreeMap::new();
    for (k, s) in slots.iter().enumerate() {
        groups.entry((mode_code(s.mode), s.dial_hz as u64)).or_default().push(k);
    }
    let mut cell_out = Cell::default();
    for ((code, dial), idx) in &groups {
        let ids: Vec<u32> = idx.iter().map(|&k| k as u32).collect();
        let pref: Vec<(u32, f64, u8)> = idx.iter().map(|&k| (k as u32, slots[k].freq_hz, *code)).collect();
        let mut rng = Rng::new(mix(seed, cu, *code as u64, *dial));
        for a in manager::assign_frequencies(&ids, &pref, SPACING_HZ, &mut rng) {
            slots[a.bot_id as usize].freq_hz = a.freq_hz;
        }
        let mut order = idx.clone();
        order.sort_by_key(|&k| mix(seed, slots[k].bot as u64, cu, 6));
        for chunk in order.chunks(2) {
            let mut members: Vec<usize> = chunk.to_vec();
            if members.len() == 2 {
                let lo = slots[members[0]].start.max(slots[members[1]].start);
                let hi = slots[members[0]].end.min(slots[members[1]].end);
                if hi - lo < 240.0 {
                    // No overlap worth a QSO: each calls CQ alone.
                    for k in members {
                        run_group(ps, seed, cu, &mut slots, &[k], &mut cell_out);
                    }
                    continue;
                }
                members = vec![members[0], members[1]];
            }
            run_group(ps, seed, cu, &mut slots, &members, &mut cell_out);
        }
    }
    cell_out.events.sort_by(|a, b| a.start.partial_cmp(&b.start).unwrap().then(a.bot.cmp(&b.bot)));
    cell_out.contacts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    cell_out.slots = slots;
    cell_out
}

fn run_group(ps: &[Persona], seed: u64, cu: u64, slots: &mut [Slot], members: &[usize], out: &mut Cell) {
    let bots: Vec<usize> = members.iter().map(|&k| slots[k].bot).collect();
    let (t0, t1) = (
        members.iter().map(|&k| slots[k].start).fold(f64::MIN, f64::max),
        members.iter().map(|&k| slots[k].end).fold(f64::MAX, f64::min),
    );
    let mode = slots[members[0]].mode;
    if members.len() == 2 {
        let (a, b) = (members[0], members[1]);
        slots[a].partner = Some(slots[b].bot);
        slots[b].partner = Some(slots[a].bot);
        if mode != Mode::Ft8 {
            slots[b].freq_hz = slots[a].freq_hz + 110.0;
        } else {
            slots[b].freq_hz = slots[a].freq_hz;
        }
    }
    let (ev, done) = if mode == Mode::Ft8 {
        sim_ft8(ps, seed, cu, &bots, t0, t1)
    } else {
        sim_text(ps, seed, cu, mode, &bots, t0, t1)
    };
    if let Some(t) = done {
        for &k in members {
            slots[k].end = slots[k].end.min(t + 5.0);
        }
        if members.len() == 2 {
            out.contacts.push((t, bots[0], bots[1], mode));
        }
    }
    out.events.extend(ev);
}

/// Playback of the shared plan at a UTC time, with human-count fade-out.
pub struct SharedWorld {
    seed: u64,
    personas: Vec<Persona>,
    /// `rank[i]`: position of bot `i` in the fade order (0 leaves last).
    rank: Vec<usize>,
    cells: HashMap<i64, Cell>,
    level: Option<f64>,
    last_now: f64,
}

impl SharedWorld {
    pub fn new(seed: u64, bots: usize) -> SharedWorld {
        let personas = persona::generate(seed, bots);
        let mut order: Vec<usize> = (0..bots).collect();
        order.sort_by_key(|&i| mix(seed, i as u64, 0xFADE, 0));
        let mut rank = vec![0; bots];
        for (pos, &i) in order.iter().enumerate() {
            rank[i] = pos;
        }
        SharedWorld { seed, personas, rank, cells: HashMap::new(), level: None, last_now: f64::NEG_INFINITY }
    }

    /// The shared world with the global constants.
    pub fn standard() -> SharedWorld {
        SharedWorld::new(WORLD_SEED, WORLD_BOTS)
    }

    /// Current fade level: how many bots (fractional) are allowed on air.
    pub fn level(&self) -> f64 {
        self.level.unwrap_or(self.personas.len() as f64)
    }

    fn weight(&self, bot: usize) -> f64 {
        (self.level() - self.rank[bot] as f64).clamp(0.0, 1.0)
    }

    /// What is on air at `now_unix`, for `humans` players on the band.
    pub fn tick(&mut self, now_unix: f64, humans: usize, listener: LatLon) -> WorldOut {
        let mut out = WorldOut::default();
        if !now_unix.is_finite() || self.personas.is_empty() {
            return out;
        }
        let now = (now_unix * 10.0).round() / 10.0;
        let target = manager::target_bot_count(humans, self.personas.len(), now.rem_euclid(86400.0) / 3600.0) as f64;
        let level = match self.level {
            None => target,
            Some(l) => {
                let dt = (now - self.last_now).clamp(0.0, 60.0);
                l + (target - l).clamp(-FADE_RATE * dt, FADE_RATE * dt)
            }
        };
        self.level = Some(level);
        let prev = self.last_now;
        self.last_now = now;

        let c = cell_of(now);
        if self.cells.len() > 3 {
            self.cells.retain(|k, _| (*k - c).abs() <= 1);
        }
        let (seed, personas) = (self.seed, &self.personas);
        let cell = self.cells.entry(c).or_insert_with(|| plan_cell(personas, seed, c));
        let ps = &self.personas;
        let w = |bot: usize| (level - self.rank[bot] as f64).clamp(0.0, 1.0);
        let slot_of = |bot: usize| cell.slots.iter().find(|s| s.bot == bot);
        for e in cell.events.iter().filter(|e| e.start <= now && now < e.end) {
            let (Some(s), wt) = (slot_of(e.bot), w(e.bot)) else { continue };
            if wt <= 0.0 || now >= s.end {
                continue;
            }
            let p = &ps[e.bot];
            if s.mode == Mode::Cw {
                out.stations.push(Station {
                    name: p.call.clone(),
                    pos: p.pos,
                    freq_hz: s.freq_hz,
                    power_w: p.power_w * wt * wt,
                    modulation: Modulation::Cw { text: e.text.clone(), wpm: p.wpm },
                });
            } else {
                out.digital.push(DigitalTx {
                    call: p.call.clone(),
                    freq_hz: s.freq_hz,
                    mode: s.mode,
                    text: e.text.clone(),
                    start_unix: e.start,
                    power_w: p.power_w * wt * wt,
                    pos: p.pos,
                });
            }
        }
        for s in cell.slots.iter().filter(|s| s.start <= now && now < s.end) {
            if w(s.bot) <= 0.0 {
                continue;
            }
            let p = &ps[s.bot];
            let last = cell.events.iter().rev().find(|e| e.bot == s.bot && e.start <= now);
            let in_qso_with = s.partner.and_then(|pb| {
                cell.events
                    .iter()
                    .any(|e| e.bot == pb && e.start <= now)
                    .then(|| ps[pb].call.clone())
            });
            out.rows.push(BotRow {
                call: p.call.clone(),
                city: p.city.clone(),
                country: p.country.clone(),
                country_code: p.country_code.clone(),
                grid: p.grid.clone(),
                lat_deg: p.pos.lat_deg,
                lon_deg: p.pos.lon_deg,
                mode: s.mode,
                freq_hz: s.freq_hz,
                last_text: last.map(|e| e.text.clone()).unwrap_or_default(),
                in_qso_with,
                distance_km: great_circle_km(p.pos, listener),
                snr_db: -99.0,
            });
        }
        for &(t, a, b, mode) in cell.contacts.iter().filter(|c| c.0 > prev && c.0 <= now) {
            out.contacts.push(ContactNote { call_a: ps[a].call.clone(), call_b: ps[b].call.clone(), mode, utc: t });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T0: f64 = WORLD_EPOCH_UNIX as f64 + 100.0 * 86400.0 + 19.0 * 3600.0;

    fn here() -> LatLon {
        LatLon::new(50.0, 8.0)
    }

    fn sig(o: &WorldOut) -> Vec<String> {
        let mut v: Vec<String> = o
            .stations
            .iter()
            .map(|s| format!("{}|{}|{}|{:?}", s.name, s.freq_hz, s.power_w, s.modulation))
            .collect();
        v.extend(o.digital.iter().map(|d| format!("{}|{}|{:?}|{}|{}", d.call, d.freq_hz, d.mode, d.text, d.start_unix)));
        v.extend(o.rows.iter().map(|r| format!("{}|{}|{:?}|{}|{:?}", r.call, r.freq_hz, r.mode, r.last_text, r.in_qso_with)));
        v
    }

    /// Contact notes are one-shot events (delivered by the tick whose window
    /// `(previous tick, now]` contains them), not state, so they are compared
    /// as the accumulated stream rather than per tick.
    fn contact_sigs(o: &WorldOut) -> Vec<String> {
        o.contacts.iter().map(|c| format!("{}|{}|{}", c.call_a, c.call_b, c.utc)).collect()
    }

    /// Two independent worlds, same seed, same UTC: identical on-air sets and
    /// messages over a simulated hour, even though one is ticked more often.
    #[test]
    fn independent_worlds_agree_for_an_hour() {
        let mut a = SharedWorld::new(WORLD_SEED, 40);
        let mut b = SharedWorld::new(WORLD_SEED, 40);
        let mut any_text = false;
        let mut t = T0;
        let (mut ca, mut cb) = (Vec::new(), Vec::new());
        // T0 is on a cell boundary and b's first off-grid tick lands in the
        // previous cell, which would dump that whole cell's contacts into b.
        // Warm b up there and discard it; later windows are contiguous.
        let _ = b.tick(T0 - 0.7, 3, here());
        while t < T0 + 3600.0 {
            let oa = a.tick(t, 3, here());
            // World b is also ticked at off-grid times in between.
            let om = b.tick(t - 0.7, 3, here());
            let ob = b.tick(t, 3, here());
            assert_eq!(sig(&oa), sig(&ob), "at t+{}", t - T0);
            ca.extend(contact_sigs(&oa));
            cb.extend(contact_sigs(&om));
            cb.extend(contact_sigs(&ob));
            any_text |= !oa.rows.is_empty() && oa.rows.iter().any(|r| !r.last_text.is_empty());
            t += 5.0;
        }
        assert!(any_text, "nobody ever transmitted");
        assert_eq!(ca, cb, "contact streams differ");
    }

    #[test]
    fn plan_is_pure_and_seed_dependent() {
        let ps = persona::generate(WORLD_SEED, 40);
        let c = cell_of(T0);
        assert_eq!(plan_cell(&ps, WORLD_SEED, c), plan_cell(&ps, WORLD_SEED, c));
        let other = persona::generate(WORLD_SEED ^ 1, 40);
        assert_ne!(plan_cell(&ps, WORLD_SEED, c).events, plan_cell(&other, WORLD_SEED ^ 1, c).events);
    }

    #[test]
    fn plan_has_qsos_with_two_distinct_calls() {
        let ps = persona::generate(WORLD_SEED, WORLD_BOTS);
        let mut paired = 0;
        for k in 0..8 {
            let cell = plan_cell(&ps, WORLD_SEED, cell_of(T0) + k);
            paired += cell.slots.iter().filter(|s| s.partner.is_some()).count();
            for s in &cell.slots {
                assert!(s.end > s.start);
                assert!(cell.slots.iter().all(|o| o.bot == s.bot || o.partner != Some(s.bot) || s.partner == Some(o.bot)));
            }
            for c in &cell.contacts {
                assert_ne!(ps[c.1].call, ps[c.2].call);
            }
        }
        assert!(paired > 0, "no paired bots in 2 hours");
    }

    /// Humans make bots leave in the same fixed order everywhere: the set on
    /// air with many humans is a subset of the set with none.
    #[test]
    fn fade_drops_same_bots_first() {
        let mut quiet = SharedWorld::new(WORLD_SEED, WORLD_BOTS);
        let mut busy = SharedWorld::new(WORLD_SEED, WORLD_BOTS);
        // Converge the busy world to a high human count first.
        for k in 0..2000 {
            busy.tick(T0 - 2000.0 + k as f64, 100, here());
        }
        for k in 0..20 {
            let t = T0 + k as f64 * 30.0;
            let q: std::collections::HashSet<String> = quiet.tick(t, 0, here()).rows.into_iter().map(|r| r.call).collect();
            let b: std::collections::HashSet<String> = busy.tick(t, 100, here()).rows.into_iter().map(|r| r.call).collect();
            assert!(b.is_subset(&q), "busy set not a subset at step {k}");
        }
        assert!(busy.level() < quiet.level());
    }

    /// The bot count follows the human count gradually, never in one jump.
    #[test]
    fn fade_is_gradual() {
        let mut w = SharedWorld::new(WORLD_SEED, WORLD_BOTS);
        w.tick(T0, 0, here());
        let mut last = w.level();
        for k in 1..=60 {
            w.tick(T0 + k as f64, 100, here());
            let l = w.level();
            assert!((last - l).abs() <= FADE_RATE + 1e-9, "jump {last} -> {l}");
            last = l;
        }
        assert!(last < w.personas.len() as f64);
    }

    #[test]
    fn world_stations_depend_only_on_utc() {
        let t = T0 as i64;
        let a: Vec<String> = crate::worldstations::stations_at(t).iter().map(|s| format!("{}{}", s.name, s.freq_hz)).collect();
        let b: Vec<String> = crate::worldstations::stations_at(t).iter().map(|s| format!("{}{}", s.name, s.freq_hz)).collect();
        assert_eq!(a, b);
        assert!(!a.is_empty());
    }
}
