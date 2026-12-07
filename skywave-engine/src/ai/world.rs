// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The living band: runs the invented operators (personas) so the HF bands are
//! never empty. Each tick decides who is on air, where, what they send, who
//! hears whom (through `path_model`), and how they answer each other and the
//! player. Deterministic for a given seed and the same sequence of inputs.

use std::collections::HashMap;

use crate::ai::ft8bot::{self, Ft8Operator, Heard, Parsed};
use crate::ai::hearing::{self, Mode};
use crate::ai::manager::{self, Fleet};
use crate::ai::persona::{self, Mode as PMode, Persona};
use crate::ai::qso::{Operator, Phase};
use crate::antenna::Antenna;
use crate::geo::{great_circle_km, LatLon};
use crate::noise::Environment;
use crate::path_model::{self, Endpoint, Env};
use crate::rng::Rng;
use crate::slots::{self, SlotMode};
use crate::stations::{Modulation, Station};

/// FT8 dial frequencies (Hz) of the persona band table.
const FT8_DIALS: [f64; 7] = [3.573e6, 7.074e6, 10.136e6, 14.074e6, 18.100e6, 21.074e6, 28.074e6];
/// Minimum spacing between same-mode stations (Hz).
const SPACING_HZ: f64 = 100.0;
/// How far from its own frequency an idle bot listens for CQs (Hz).
const LISTEN_HZ: f64 = 4000.0;
/// How far from a player's frequency a bot may be and still answer (Hz).
const PLAYER_LISTEN_HZ: f64 = 8000.0;
/// Seconds between session management passes.
const SLOW_SECS: f64 = 1.0;

/// A signal from a human player as heard at the computer-run stations.
#[derive(Debug, Clone)]
pub struct PlayerSignal {
    pub call: String,
    pub freq_hz: f64,
    pub mode: Mode,
    pub text: String,
    pub snr_db_2500: f64,
}

/// The player's transmission with the sender's station, so every bot can hear
/// it through its own path (copy probability from `hearing`).
#[derive(Debug, Clone)]
pub struct PlayerTx {
    pub call: String,
    pub freq_hz: f64,
    pub mode: Mode,
    pub text: String,
    pub ep: Endpoint,
}

/// A contact a bot made with the player, ready for the logbook. RSTs are from
/// the player's side: `rst_sent` is what the player sent, `rst_rcvd` what the
/// bot sent back, both from the link SNR.
#[derive(Debug, Clone, PartialEq)]
pub struct PlayerContact {
    pub bot_call: String,
    pub bot_name: Option<String>,
    pub bot_grid: Option<String>,
    pub mode: Mode,
    pub freq_hz: f64,
    pub rst_sent: String,
    pub rst_rcvd: String,
    pub utc: f64,
}

struct PlayerLink {
    call: String,
    freq_hz: f64,
    snr_up: f64,
    snr_down: f64,
}

/// A digital transmission the bridge renders with the `tx` modulators.
#[derive(Debug, Clone)]
pub struct DigitalTx {
    pub call: String,
    pub freq_hz: f64,
    pub mode: Mode,
    pub text: String,
    pub start_unix: f64,
    pub power_w: f64,
    pub pos: LatLon,
}

/// One line of the band activity panel.
#[derive(Debug, Clone)]
pub struct BotRow {
    pub call: String,
    pub city: String,
    pub country: String,
    pub country_code: String,
    pub grid: String,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub mode: Mode,
    pub freq_hz: f64,
    pub last_text: String,
    pub in_qso_with: Option<String>,
    pub distance_km: f64,
    pub snr_db: f64,
}

/// A completed contact between two stations.
#[derive(Debug, Clone)]
pub struct ContactNote {
    pub call_a: String,
    pub call_b: String,
    pub mode: Mode,
    pub utc: f64,
}

/// Everything the world puts on the air in one tick.
#[derive(Debug, Clone, Default)]
pub struct WorldOut {
    /// CW stations transmitting right now.
    pub stations: Vec<Station>,
    /// FT8, PSK31 and RTTY transmissions in progress.
    pub digital: Vec<DigitalTx>,
    pub rows: Vec<BotRow>,
    pub contacts: Vec<ContactNote>,
    /// Contacts bots completed with the player this tick.
    pub player_contacts: Vec<PlayerContact>,
}

#[derive(Debug, Clone)]
struct Air {
    text: String,
    start: f64,
    end: f64,
}

struct Bot {
    active: bool,
    rest_until: f64,
    next_decision: f64,
    session_end: f64,
    mode: Mode,
    dial_hz: f64,
    freq_hz: f64,
    op: Option<Operator>,
    f8: Option<Ft8Operator>,
    rng: Rng,
    partner: Option<usize>,
    partner_player: Option<String>,
    pending: Option<(f64, String)>,
    air: Option<Air>,
    last_text: String,
    next_cq: f64,
    even: bool,
    noted: bool,
    l_snr: f64,
    l_snr_time: f64,
}

struct F8Tx {
    from: usize,
    text: String,
    freq_hz: f64,
    dial_hz: f64,
    even: bool,
}

/// The simulated population of computer-run stations.
pub struct World {
    personas: Vec<Persona>,
    eps: Vec<Endpoint>,
    bots: Vec<Bot>,
    fleet: Fleet,
    rng: Rng,
    last_slow: f64,
    last_ft8_slot: Option<u64>,
    ft8_air: Vec<F8Tx>,
    player_ft8: Vec<(PlayerSignal, Option<Vec<f64>>)>,
    player_links: HashMap<usize, PlayerLink>,
    player_log: Vec<PlayerContact>,
    notes: Vec<ContactNote>,
    recent: HashMap<(String, String), f64>,
    snr_cache: HashMap<(usize, usize, u32, u64), f64>,
}

fn range(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    lo + rng.uniform() * (hi - lo)
}

fn to_hearing(m: PMode) -> Mode {
    match m {
        PMode::Cw => Mode::Cw,
        PMode::Ft8 => Mode::Ft8,
        PMode::Rtty => Mode::Rtty,
        PMode::Psk31 => Mode::Psk31,
    }
}

/// Player voice (SSB/AM) is answered by CW stations; otherwise modes must match.
fn modes_compatible(player: Mode, bot: Mode) -> bool {
    player == bot || (matches!(player, Mode::Ssb | Mode::Am) && bot == Mode::Cw)
}

fn is_ft8_dial(f: f64) -> bool {
    FT8_DIALS.iter().any(|d| (d - f).abs() < 1.0)
}

fn is_cq(text: &str) -> bool {
    text.split_whitespace().any(|w| w.eq_ignore_ascii_case("CQ"))
}

/// Seconds a text takes to send.
fn tx_secs(mode: Mode, text: &str, wpm: f64) -> f64 {
    let n = text.chars().count().max(1) as f64;
    match mode {
        Mode::Cw => n * 12.0 / wpm.clamp(5.0, 60.0),
        Mode::Rtty => n * 0.165,
        Mode::Psk31 => n * 0.32,
        _ => 12.64,
    }
}

fn noise_for(seed: u64, i: usize, f: f64, bucket: u64) -> f64 {
    let mut r = Rng::new(seed ^ (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (f as u64) ^ bucket.wrapping_mul(31));
    r.uniform() * 0.6
}

/// SNR in 2500 Hz at `rx` for a signal from `tx`; very low when the path is closed.
fn link_snr(tx: &Endpoint, rx: &Endpoint, f_hz: f64, env: &Env) -> f64 {
    let f_mhz = (f_hz / 1e6).max(0.1);
    let out = path_model::compute(tx, rx, f_mhz, env);
    if !out.usable {
        return -99.0;
    }
    let fam = path_model::receiver_noise_db(rx, f_mhz, Environment::Residential, env);
    let noise_dbm = -174.0 + 10.0 * 2500.0_f64.log10() + fam;
    let p_dbm = 10.0 * tx.power_w.max(1e-3).log10() + 30.0;
    let v = p_dbm - out.loss_db - noise_dbm;
    if v.is_finite() { v } else { -99.0 }
}

fn pending_delay(mode: Mode, rng: &mut Rng) -> f64 {
    match mode {
        Mode::Cw => range(rng, 2.0, 20.0),
        _ => range(rng, 2.0, 12.0),
    }
}

impl World {
    pub fn new(seed: u64, max_bots: usize) -> World {
        let personas = persona::generate(seed, max_bots);
        let eps: Vec<Endpoint> = personas
            .iter()
            .map(|p| Endpoint {
                pos: p.pos,
                power_w: p.power_w,
                antenna: Antenna { kind: p.antenna, height_wavelengths: 0.25, azimuth_deg: 0.0 },
                site: None,
            })
            .collect();
        let bots = (0..max_bots)
            .map(|i| Bot {
                active: false,
                rest_until: 0.0,
                next_decision: 0.0,
                session_end: 0.0,
                mode: Mode::Cw,
                dial_hz: 0.0,
                freq_hz: 0.0,
                op: None,
                f8: None,
                rng: Rng::new(seed ^ 0xB07 ^ (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15)),
                partner: None,
                partner_player: None,
                pending: None,
                air: None,
                last_text: String::new(),
                next_cq: 0.0,
                even: true,
                noted: false,
                l_snr: -99.0,
                l_snr_time: f64::NEG_INFINITY,
            })
            .collect();
        World {
            personas,
            eps,
            bots,
            fleet: Fleet::new(max_bots, seed),
            rng: Rng::new(seed ^ 0x574F_524C_44),
            last_slow: f64::NEG_INFINITY,
            last_ft8_slot: None,
            ft8_air: Vec::new(),
            player_ft8: Vec::new(),
            player_links: HashMap::new(),
            player_log: Vec::new(),
            notes: Vec::new(),
            recent: HashMap::new(),
            snr_cache: HashMap::new(),
        }
    }

    fn snr(&mut self, i: usize, j: usize, f_hz: f64, now: f64, env: &Env) -> f64 {
        let key = (i, j, (f_hz / 1000.0) as u32, (now / 300.0) as u64);
        if let Some(v) = self.snr_cache.get(&key) {
            return *v;
        }
        if self.snr_cache.len() > 50_000 {
            self.snr_cache.clear();
        }
        let v = link_snr(&self.eps[i], &self.eps[j], f_hz, env);
        self.snr_cache.insert(key, v);
        v
    }

    fn note(&mut self, a: &str, b: &str, mode: Mode, now: f64) {
        let key = if a <= b { (a.to_string(), b.to_string()) } else { (b.to_string(), a.to_string()) };
        if let Some(t) = self.recent.get(&key) {
            if now - *t < 180.0 {
                return;
            }
        }
        if self.recent.len() > 5000 {
            self.recent.clear();
        }
        self.recent.insert(key, now);
        self.notes.push(ContactNote { call_a: a.to_string(), call_b: b.to_string(), mode, utc: now });
    }

    fn end_session(&mut self, i: usize, now: f64, rest_lo: f64, rest_hi: f64) {
        let rest = range(&mut self.rng, rest_lo, rest_hi);
        let b = &mut self.bots[i];
        b.active = false;
        b.rest_until = now + rest;
        b.next_decision = b.rest_until;
        b.op = None;
        b.f8 = None;
        b.partner = None;
        b.partner_player = None;
        b.pending = None;
        b.air = None;
        b.noted = false;
        self.fleet.set_busy(i as u32, false);
        for o in self.bots.iter_mut() {
            if o.partner == Some(i) {
                o.partner = None;
            }
        }
    }

    fn fresh_operator(&mut self, i: usize) -> Operator {
        let p = &self.personas[i];
        let seed = self.bots[i].rng.next_u64();
        Operator::new(&p.call, &p.name, &p.grid, p.wpm, seed)
    }

    /// Pick mode and band, create the operator; returns false when nothing fits.
    fn start_session(&mut self, i: usize, now: f64, listener: &Endpoint, env: &Env) -> bool {
        let p = self.personas[i].clone();
        let nm = p.modes.len().max(1);
        let first = (self.bots[i].rng.next_u64() % nm as u64) as usize;
        let bucket = (now / 3600.0) as u64;
        let seed = self.rng.next_u64() & 0xFFFF;
        for k in 0..p.modes.len() {
            let m = p.modes[(first + k) % nm];
            let want_ft8 = m == PMode::Ft8;
            let cands: Vec<f64> = p.bands_hz.iter().copied().filter(|f| is_ft8_dial(*f) == want_ft8).collect();
            if cands.is_empty() {
                continue;
            }
            let mut pc = p.clone();
            pc.bands_hz = cands;
            let ep = &self.eps[i];
            let score = |f: f64| -> f64 {
                let r = path_model::compute(ep, listener, (f / 1e6).max(0.1), env);
                let ratio = if r.muf_mhz.is_finite() { (r.muf_mhz / (f / 1e6)).clamp(0.0, 2.0) } else { 0.0 };
                (if r.usable { 2.0 } else { 0.0 }) + r.open_probability + 0.5 * ratio + noise_for(seed, i, f, bucket)
            };
            let dial = match persona::best_band(&pc, &score) {
                Some(d) => d,
                None => continue,
            };
            let hm = to_hearing(m);
            let b = &mut self.bots[i];
            b.mode = hm;
            b.dial_hz = dial;
            b.freq_hz = dial;
            return self.finish_start(i, hm, now);
        }
        false
    }

    fn finish_start(&mut self, i: usize, hm: Mode, now: f64) -> bool {
        let p = &self.personas[i];
        let (call, grid, talk) = (p.call.clone(), p.grid.clone(), p.talkative);
        let seed = self.bots[i].rng.next_u64();
        let dur = range(&mut self.rng, 10.0 * 60.0, 40.0 * 60.0);
        let b = &mut self.bots[i];
        b.active = true;
        b.noted = false;
        b.partner = None;
        b.partner_player = None;
        b.pending = None;
        b.air = None;
        b.last_text.clear();
        b.session_end = now + dur;
        b.next_cq = now + range(&mut b.rng, 5.0, 60.0) * (1.4 - talk);
        b.even = b.rng.next_u64() & 1 == 0;
        if hm == Mode::Ft8 {
            let mut f8 = Ft8Operator::new(&call, &grid, seed);
            f8.set_even_slot(b.even);
            f8.set_auto_cq(true, 0.05 + 0.15 * talk);
            b.f8 = Some(f8);
            b.op = None;
        } else {
            b.f8 = None;
            b.op = None;
        }
        if hm != Mode::Ft8 {
            let op = self.fresh_operator(i);
            self.bots[i].op = Some(op);
        }
        true
    }

    /// Put `text` on the air from bot `i` and let the others hear it (non-FT8 modes).
    fn emit(&mut self, i: usize, text: String, now: f64, env: &Env) {
        let mode = self.bots[i].mode;
        let wpm = self.personas[i].wpm;
        let dur = tx_secs(mode, &text, wpm);
        self.bots[i].air = Some(Air { text: text.clone(), start: now, end: now + dur });
        self.bots[i].last_text = text.clone();
        let f = self.bots[i].freq_hz;
        let dial = self.bots[i].dial_hz;
        let cq = is_cq(&text);
        let mut claimed = false;
        for j in 0..self.bots.len() {
            if j == i || !self.bots[j].active || self.bots[j].mode != mode || self.bots[j].op.is_none() {
                continue;
            }
            let phase_j = self.bots[j].op.as_ref().map(|o| o.phase()).unwrap_or(Phase::Done);
            let routed = self.bots[j].partner == Some(i)
                || (self.bots[j].partner.is_none()
                    && self.bots[i].partner == Some(j)
                    && phase_j == Phase::CallingCq);
            if routed {
                let snr = self.snr(i, j, f, now, env);
                let c = {
                    let b = &mut self.bots[j];
                    hearing::try_copy(&text, mode, snr, &mut b.rng)
                };
                if c.ok {
                    let reply = self.bots[j].op.as_mut().and_then(|o| o.on_heard(&c.text, snr, now));
                    if self.bots[j].partner.is_none() {
                        self.bots[j].partner = Some(i);
                    }
                    if let Some(r) = reply {
                        let d = pending_delay(mode, &mut self.bots[j].rng);
                        if self.bots[j].pending.is_none() {
                            self.bots[j].pending = Some((now + d, r));
                        }
                    }
                }
                continue;
            }
            if cq
                && !claimed
                && self.bots[i].partner.is_none()
                && phase_j == Phase::Idle
                && self.bots[j].pending.is_none()
                && self.bots[j].partner.is_none()
                && self.bots[j].partner_player.is_none()
                && (self.bots[j].dial_hz - dial).abs() < 1.0
                && (self.bots[j].freq_hz - f).abs() <= LISTEN_HZ
            {
                let snr = self.snr(i, j, f, now, env);
                let c = {
                    let b = &mut self.bots[j];
                    hearing::try_copy(&text, mode, snr, &mut b.rng)
                };
                if !c.ok {
                    continue;
                }
                let reply = self.bots[j].op.as_mut().and_then(|o| o.answer_cq(&c.text, now));
                if let Some(r) = reply {
                    let d = pending_delay(mode, &mut self.bots[j].rng);
                    let b = &mut self.bots[j];
                    b.partner = Some(i);
                    b.pending = Some((now + d, r));
                    b.freq_hz = f + 110.0;
                    claimed = true;
                    self.bots[i].partner = None;
                }
            }
        }
    }

    fn handle_player(&mut self, ps: &PlayerSignal, now: f64) {
        let thr = hearing::copy_threshold_db(ps.mode);
        if !ps.snr_db_2500.is_finite() || ps.snr_db_2500 < thr {
            return;
        }
        if ps.mode == Mode::Ft8 {
            self.player_ft8.push((ps.clone(), None));
            return;
        }
        let mode = ps.mode;
        // Continuing contact with a bot that already answered.
        let partnered = (0..self.bots.len()).find(|&j| {
            self.bots[j].active && self.bots[j].partner_player.as_deref() == Some(ps.call.as_str())
        });
        if let Some(j) = partnered {
            if self.bots[j].mode != mode {
                return;
            }
            let c = {
                let b = &mut self.bots[j];
                hearing::try_copy(&ps.text, mode, ps.snr_db_2500, &mut b.rng)
            };
            if c.ok {
                let reply = self.bots[j].op.as_mut().and_then(|o| o.on_heard(&c.text, ps.snr_db_2500, now));
                if let Some(r) = reply {
                    let d = pending_delay(mode, &mut self.bots[j].rng);
                    if self.bots[j].pending.is_none() {
                        self.bots[j].pending = Some((now + d, r));
                    }
                }
            }
            return;
        }
        if !is_cq(&ps.text) {
            return;
        }
        let mut cands: Vec<usize> = (0..self.bots.len())
            .filter(|&j| {
                let b = &self.bots[j];
                b.active
                    && b.mode == mode
                    && b.pending.is_none()
                    && b.partner.is_none()
                    && b.partner_player.is_none()
                    && b.op.as_ref().map_or(false, |o| o.phase() == Phase::Idle)
                    && (b.freq_hz - ps.freq_hz).abs() <= PLAYER_LISTEN_HZ
            })
            .collect();
        for k in (1..cands.len()).rev() {
            let r = (self.rng.next_u64() % (k as u64 + 1)) as usize;
            cands.swap(k, r);
        }
        for j in cands {
            let c = {
                let b = &mut self.bots[j];
                hearing::try_copy(&ps.text, mode, ps.snr_db_2500, &mut b.rng)
            };
            if !c.ok {
                continue;
            }
            let reply = self.bots[j].op.as_mut().and_then(|o| o.answer_cq(&c.text, now));
            if let Some(r) = reply {
                let d = pending_delay(mode, &mut self.bots[j].rng);
                let b = &mut self.bots[j];
                b.partner_player = Some(ps.call.to_uppercase());
                b.pending = Some((now + d, r));
                b.freq_hz = ps.freq_hz + if b.rng.uniform() < 0.5 { 100.0 } else { -100.0 };
                break;
            }
        }
    }

    fn run_ft8_slot(&mut self, s: u64, now: f64, env: &Env) {
        let prev_ok = self.last_ft8_slot.map_or(false, |l| l + 1 == s);
        let prev_air = std::mem::take(&mut self.ft8_air);
        let prev_air = if prev_ok { prev_air } else { Vec::new() };
        let players = std::mem::take(&mut self.player_ft8);
        let slot_start = slots::slot_start(SlotMode::Ft8, now);
        let start = slot_start + SlotMode::Ft8.tx_start_offset_secs();
        let end = start + SlotMode::Ft8.tx_duration_secs();
        let prev_even = s >= 1 && (s - 1) % 2 == 0;
        let mut new_air: Vec<F8Tx> = Vec::new();
        for b in 0..self.bots.len() {
            if !self.bots[b].active || self.bots[b].f8.is_none() {
                continue;
            }
            let my_dial = self.bots[b].dial_hz;
            let my_even = self.bots[b].even;
            let mut heard: Vec<Heard> = Vec::new();
            let mut from_player: Vec<bool> = Vec::new();
            if prev_even != my_even {
                for tx in &prev_air {
                    if tx.from == b || (tx.dial_hz - my_dial).abs() > 1.0 {
                        continue;
                    }
                    let snr = self.snr(tx.from, b, tx.freq_hz, now, env);
                    let c = hearing::try_copy(&tx.text, Mode::Ft8, snr, &mut self.bots[b].rng);
                    if c.ok {
                        heard.push(Heard { text: c.text, snr_db: snr, freq_hz: tx.freq_hz });
                        from_player.push(false);
                    }
                }
            }
            for (ps, per_bot) in &players {
                let d = ps.freq_hz - my_dial;
                if !(-100.0..=3200.0).contains(&d) {
                    continue;
                }
                let snr_b = per_bot.as_ref().and_then(|v| v.get(b)).copied().unwrap_or(ps.snr_db_2500);
                let c = hearing::try_copy(&ps.text, Mode::Ft8, snr_b, &mut self.bots[b].rng);
                if c.ok {
                    heard.push(Heard { text: c.text, snr_db: snr_b, freq_hz: ps.freq_hz });
                    from_player.push(true);
                }
            }
            let msg = {
                let bot = &mut self.bots[b];
                let f8 = bot.f8.as_mut().unwrap();
                let mut out: Option<String> = None;
                if f8.state() == ft8bot::State::Idle {
                    // Answer a heard CQ (players are favoured).
                    for (h, fp) in heard.iter().zip(from_player.iter()) {
                        if !matches!(ft8bot::parse_message(&h.text), Parsed::Cq { .. }) {
                            continue;
                        }
                        let p = if *fp { 0.85 } else { 0.3 };
                        if bot.rng.uniform() < p {
                            f8.set_even_slot(s % 2 == 0);
                            bot.even = s % 2 == 0;
                            out = f8.answer_cq_of(h);
                            if out.is_some() {
                                bot.freq_hz = h.freq_hz;
                                break;
                            }
                        }
                    }
                }
                if out.is_none() {
                    out = f8.next_message(s, &heard);
                }
                out
            };
            if let Some(text) = msg {
                let bot = &mut self.bots[b];
                bot.air = Some(Air { text: text.clone(), start, end });
                bot.last_text = text.clone();
                new_air.push(F8Tx {
                    from: b,
                    text,
                    freq_hz: bot.freq_hz,
                    dial_hz: bot.dial_hz,
                    even: s % 2 == 0,
                });
            }
        }
        let _ = new_air.iter().map(|t| t.even).count();
        self.ft8_air = new_air;
        self.last_ft8_slot = Some(s);

        // Completed or abandoned FT8 QSOs.
        for b in 0..self.bots.len() {
            if !self.bots[b].active || self.bots[b].f8.is_none() {
                continue;
            }
            let (state, contact) = {
                let f8 = self.bots[b].f8.as_ref().unwrap();
                (f8.state(), f8.contact())
            };
            match state {
                ft8bot::State::Done => {
                    if let Some(c) = contact {
                        let me = self.personas[b].call.clone();
                        if me != c.their_call {
                            self.note(&me, &c.their_call, Mode::Ft8, now);
                        }
                        if let Some(l) = self.player_links.get(&b).filter(|l| l.call.eq_ignore_ascii_case(&c.their_call)) {
                            self.player_log.push(PlayerContact {
                                bot_call: me.clone(),
                                bot_name: None,
                                bot_grid: Some(self.personas[b].grid.clone()),
                                mode: Mode::Ft8,
                                freq_hz: l.freq_hz,
                                rst_sent: ft8bot::snr_report_string(l.snr_down),
                                rst_rcvd: ft8bot::snr_report_string(l.snr_up),
                                utc: now,
                            });
                        }
                    }
                    self.player_links.remove(&b);
                    self.end_session(b, now, 60.0, 600.0);
                }
                ft8bot::State::GaveUp => {
                    let seed = self.bots[b].rng.next_u64();
                    let p = &self.personas[b];
                    let mut f8 = Ft8Operator::new(&p.call, &p.grid, seed);
                    let even = self.bots[b].even;
                    f8.set_even_slot(even);
                    f8.set_auto_cq(true, 0.05 + 0.15 * p.talkative);
                    self.bots[b].f8 = Some(f8);
                    self.bots[b].last_text.clear();
                }
                _ => {}
            }
        }
    }

    /// Advance the world to `now_unix` and return what is on the air.
    pub fn tick(
        &mut self,
        now_unix: f64,
        humans: usize,
        listener: &Endpoint,
        env: &Env,
        heard_from_players: &[PlayerSignal],
    ) -> WorldOut {
        let mut out = WorldOut::default();
        if !now_unix.is_finite() || self.bots.is_empty() {
            return out;
        }
        let now = (now_unix * 10.0).round() / 10.0;
        let utc_hours = now.rem_euclid(86400.0) / 3600.0;

        // Session management, about once a second.
        if now - self.last_slow >= SLOW_SECS || now < self.last_slow {
            self.last_slow = now;
            self.fleet.update(humans, utc_hours, now);
            for i in 0..self.bots.len() {
                let busy = {
                    let b = &self.bots[i];
                    b.active
                        && (b.partner.is_some()
                            || b.partner_player.is_some()
                            || b.op.as_ref().map_or(false, |o| {
                                !matches!(o.phase(), Phase::Idle | Phase::Done | Phase::GaveUp)
                            })
                            || b.f8.as_ref().map_or(false, |f| {
                                !matches!(
                                    f.state(),
                                    ft8bot::State::Idle | ft8bot::State::Done | ft8bot::State::GaveUp
                                )
                            }))
                };
                self.fleet.set_busy(i as u32, busy);
                if self.bots[i].active {
                    if !self.fleet.is_active(i as u32) && !busy {
                        self.end_session(i, now, 30.0, 120.0);
                    } else if now >= self.bots[i].session_end && !busy {
                        self.end_session(i, now, 60.0, 300.0);
                    }
                } else if self.fleet.is_active(i as u32)
                    && now >= self.bots[i].rest_until
                    && now >= self.bots[i].next_decision
                {
                    let active = {
                        let p = &self.personas[i];
                        persona::is_active_now(p, utc_hours, &mut self.bots[i].rng)
                    };
                    if active {
                        if !self.start_session(i, now, listener, env) {
                            self.bots[i].next_decision = now + 300.0;
                        } else {
                            let b = &self.bots[i];
                            let (mode, dial, f8) = (b.mode, b.dial_hz, b.f8.is_some());
                            let off = if f8 {
                                range(&mut self.rng, 200.0, 2800.0)
                            } else {
                                match mode {
                                    Mode::Psk31 => 40_000.0 + range(&mut self.rng, 0.0, 3000.0),
                                    Mode::Rtty => 50_000.0 + range(&mut self.rng, 0.0, 3000.0),
                                    _ => range(&mut self.rng, 0.0, 3000.0),
                                }
                            };
                            self.assign(i, mode, dial + off);
                        }
                    } else {
                        let d = range(&mut self.rng, 20.0, 90.0);
                        self.bots[i].next_decision = now + d;
                    }
                }
            }
        }

        // Players.
        for ps in heard_from_players {
            self.handle_player(ps, now);
        }

        // Operators of the non-FT8 modes.
        for i in 0..self.bots.len() {
            if !self.bots[i].active || self.bots[i].op.is_none() {
                continue;
            }
            if let Some((due, _)) = &self.bots[i].pending {
                if *due <= now {
                    let (_, t) = self.bots[i].pending.take().unwrap();
                    self.emit(i, t, now, env);
                }
            }
            let phase = self.bots[i].op.as_ref().map(|o| o.phase()).unwrap();
            match phase {
                Phase::Done => {
                    if !self.bots[i].noted {
                        self.bots[i].noted = true;
                        let c = self.bots[i].op.as_ref().and_then(|o| o.finished_contact());
                        if let Some(c) = c {
                            let me = self.personas[i].call.clone();
                            let mode = self.bots[i].mode;
                            if me != c.their_call {
                                self.note(&me, &c.their_call, mode, now);
                            }
                            if let Some(l) = self.player_links.remove(&i).filter(|l| l.call.eq_ignore_ascii_case(&c.their_call)) {
                                self.player_log.push(PlayerContact {
                                    bot_call: me.clone(),
                                    bot_name: c.their_name.clone().map(|_| self.personas[i].name.clone()),
                                    bot_grid: Some(self.personas[i].grid.clone()),
                                    mode,
                                    freq_hz: l.freq_hz,
                                    rst_sent: crate::ai::qso::rst_from_snr(l.snr_down),
                                    rst_rcvd: crate::ai::qso::rst_from_snr(l.snr_up),
                                    utc: now,
                                });
                            }
                        }
                    }
                    let b = &self.bots[i];
                    let on_air = b.air.as_ref().map_or(false, |a| a.end > now);
                    if b.pending.is_none() && !on_air {
                        self.end_session(i, now, 60.0, 600.0);
                    }
                }
                Phase::GaveUp => {
                    let op = self.fresh_operator(i);
                    let d = range(&mut self.rng, 20.0, 90.0);
                    let b = &mut self.bots[i];
                    b.op = Some(op);
                    b.partner = None;
                    b.partner_player = None;
                    b.pending = None;
                    b.next_cq = now + d;
                }
                Phase::Idle => {
                    if self.bots[i].pending.is_none()
                        && self.bots[i].partner.is_none()
                        && now >= self.bots[i].next_cq
                    {
                        let t = self.bots[i].op.as_mut().unwrap().start_cq(now);
                        self.emit(i, t, now, env);
                    }
                }
                _ => {
                    if let Some(t) = self.bots[i].op.as_mut().unwrap().tick(now) {
                        if self.bots[i].pending.is_none() {
                            self.emit(i, t, now, env);
                        }
                    }
                }
            }
        }

        // FT8 slots.
        let s = slots::slot_index(SlotMode::Ft8, now);
        if self.last_ft8_slot != Some(s) {
            self.run_ft8_slot(s, now, env);
        }

        // Output.
        for i in 0..self.bots.len() {
            if !self.bots[i].active {
                continue;
            }
            let p = &self.personas[i];
            let b = &self.bots[i];
            if let Some(a) = &b.air {
                if a.start <= now && now < a.end {
                    match b.mode {
                        Mode::Cw => out.stations.push(Station {
                            name: p.call.clone(),
                            pos: p.pos,
                            freq_hz: b.freq_hz,
                            power_w: p.power_w,
                            modulation: Modulation::Cw { text: a.text.clone(), wpm: p.wpm },
                        }),
                        m => out.digital.push(DigitalTx {
                            call: p.call.clone(),
                            freq_hz: b.freq_hz,
                            mode: m,
                            text: a.text.clone(),
                            start_unix: a.start,
                            power_w: p.power_w,
                            pos: p.pos,
                        }),
                    }
                }
            }
        }
        for i in 0..self.bots.len() {
            if !self.bots[i].active {
                continue;
            }
            if now - self.bots[i].l_snr_time > 300.0 {
                let f = self.bots[i].freq_hz;
                let v = link_snr(&self.eps[i], listener, f, env);
                self.bots[i].l_snr = v;
                self.bots[i].l_snr_time = now;
            }
            let b = &self.bots[i];
            let p = &self.personas[i];
            let in_qso_with = if let Some(f8) = &b.f8 {
                match f8.state() {
                    ft8bot::State::Reply
                    | ft8bot::State::Report
                    | ft8bot::State::RogerReport
                    | ft8bot::State::Final => match ft8bot::parse_message(&b.last_text) {
                        Parsed::Grid { to, .. }
                        | Parsed::Report { to, .. }
                        | Parsed::RogerReport { to, .. }
                        | Parsed::Rrr { to, .. }
                        | Parsed::Rr73 { to, .. }
                        | Parsed::SeventyThree { to, .. } => Some(to),
                        _ => None,
                    },
                    _ => None,
                }
            } else if let Some(pc) = &b.partner_player {
                Some(pc.clone())
            } else {
                b.partner.map(|j| self.personas[j].call.clone())
            };
            out.rows.push(BotRow {
                call: p.call.clone(),
                city: p.city.clone(),
                country: p.country.clone(),
                country_code: p.country_code.clone(),
                grid: p.grid.clone(),
                lat_deg: p.pos.lat_deg,
                lon_deg: p.pos.lon_deg,
                mode: b.mode,
                freq_hz: b.freq_hz,
                last_text: b.last_text.clone(),
                in_qso_with,
                distance_km: great_circle_km(p.pos, listener.pos),
                snr_db: b.l_snr,
            });
        }
        out.contacts = std::mem::take(&mut self.notes);
        out.player_contacts = std::mem::take(&mut self.player_log);
        out
    }

    /// Let every computer-run station hear the player's transmission through
    /// its own path: SNR from the path model, copy by `hearing`. An idle
    /// station answers a CQ or a call addressed to it (same mode; a voice
    /// transmission is answered in CW text); a station already in contact
    /// with the player continues the exchange. FT8 is queued for the next slot
    /// with each station's own SNR.
    pub fn hear_player_tx(&mut self, tx: &PlayerTx, env: &Env, now: f64) {
        let mut snrs = vec![f64::NAN; self.bots.len()];
        let ft8 = tx.mode == Mode::Ft8;
        let pcall = tx.call.to_uppercase();
        for j in 0..self.bots.len() {
            if !self.bots[j].active {
                continue;
            }
            let snr = link_snr(&tx.ep, &self.eps[j], tx.freq_hz, env);
            snrs[j] = snr;
            if ft8 || !modes_compatible(tx.mode, self.bots[j].mode) {
                continue;
            }
            let partnered = self.bots[j].partner_player.as_deref() == Some(pcall.as_str());
            if !partnered && (self.bots[j].freq_hz - tx.freq_hz).abs() > PLAYER_LISTEN_HZ {
                continue;
            }
            let c = hearing::try_copy(&tx.text, tx.mode, snr, &mut self.bots[j].rng);
            if !c.ok {
                continue;
            }
            let mode = self.bots[j].mode;
            let reply = if partnered {
                self.bots[j].op.as_mut().and_then(|o| o.on_heard(&c.text, snr, now))
            } else if self.bots[j].pending.is_none()
                && self.bots[j].partner.is_none()
                && self.bots[j].partner_player.is_none()
                && self.bots[j].op.as_ref().map_or(false, |o| o.phase() == Phase::Idle)
            {
                let r = self.bots[j].op.as_mut().and_then(|o| {
                    if is_cq(&c.text) { o.answer_cq(&c.text, now) } else { o.answer_call(&c.text, now) }
                });
                if r.is_some() {
                    let b = &mut self.bots[j];
                    b.partner_player = Some(pcall.clone());
                    b.freq_hz = tx.freq_hz + if b.rng.uniform() < 0.5 { 100.0 } else { -100.0 };
                }
                r
            } else {
                None
            };
            if self.bots[j].partner_player.is_some() {
                let down = link_snr(&self.eps[j], &tx.ep, tx.freq_hz, env);
                self.player_links.insert(
                    j,
                    PlayerLink { call: pcall.clone(), freq_hz: tx.freq_hz, snr_up: snr, snr_down: down },
                );
            }
            if let Some(r) = reply {
                if self.bots[j].pending.is_none() {
                    let d = pending_delay(mode, &mut self.bots[j].rng);
                    self.bots[j].pending = Some((now + d, r));
                }
            }
        }
        if ft8 {
            let thr = hearing::copy_threshold_db(Mode::Ft8);
            if snrs.iter().any(|s| s.is_finite() && *s >= thr) {
                for (j, s) in snrs.iter().enumerate() {
                    if s.is_finite() && *s >= thr {
                        let down = link_snr(&self.eps[j], &tx.ep, tx.freq_hz, env);
                        self.player_links.insert(
                            j,
                            PlayerLink { call: pcall.clone(), freq_hz: tx.freq_hz, snr_up: *s, snr_down: down },
                        );
                    }
                }
                let ps = PlayerSignal {
                    call: tx.call.clone(),
                    freq_hz: tx.freq_hz,
                    mode: Mode::Ft8,
                    text: tx.text.clone(),
                    snr_db_2500: f64::NEG_INFINITY,
                };
                self.player_ft8.push((ps, Some(snrs)));
            }
        }
    }

    /// Give bot `i` a frequency near `pref`, keeping others where they are.
    fn assign(&mut self, i: usize, mode: Mode, pref: f64) {
        let code = |m: Mode| -> u8 {
            match m {
                Mode::Cw => 0,
                Mode::Ft8 => 1,
                Mode::Rtty => 2,
                Mode::Psk31 => 3,
                _ => 4,
            }
        };
        let mut ids: Vec<u32> = Vec::new();
        let mut preferred: Vec<(u32, f64, u8)> = Vec::new();
        for (j, b) in self.bots.iter().enumerate() {
            if j != i && b.active {
                ids.push(j as u32);
                preferred.push((j as u32, b.freq_hz, code(b.mode)));
            }
        }
        ids.push(i as u32);
        preferred.push((i as u32, pref, code(mode)));
        let plan = manager::assign_frequencies(&ids, &preferred, SPACING_HZ, &mut self.rng);
        let f = plan
            .iter()
            .find(|s| s.bot_id == i as u32)
            .map(|s| s.freq_hz)
            .unwrap_or(pref);
        self.bots[i].freq_hz = f;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solar::SimTime;
    use crate::spaceweather::SpaceWeather;

    const T0: f64 = 100.0 * 86400.0 + 20.0 * 3600.0;

    fn listener() -> Endpoint {
        Endpoint {
            pos: LatLon::new(50.0, 8.0),
            power_w: 100.0,
            antenna: Antenna::default(),
            site: None,
        }
    }

    fn env(t: f64) -> Env {
        let secs = t.rem_euclid(86400.0);
        Env {
            time: SimTime::new(101, secs / 3600.0),
            sfi: 140.0,
            k_index: 2.0,
            space: SpaceWeather { sfi: 140.0, ..SpaceWeather::default() },
            seed: 1,
            unix_secs: t,
        }
    }

    fn run(w: &mut World, humans: usize, secs: f64, step: f64) -> Vec<WorldOut> {
        let l = listener();
        let mut v = Vec::new();
        let mut t = T0;
        while t < T0 + secs {
            v.push(w.tick(t, humans, &l, &env(t), &[]));
            t += step;
        }
        v
    }

    #[test]
    fn rows_non_empty_and_many_distinct_calls() {
        let mut w = World::new(7, 60);
        let outs = run(&mut w, 0, 600.0, 2.0);
        assert!(!outs[0].rows.is_empty() || !outs[5].rows.is_empty());
        let mut calls = std::collections::HashSet::new();
        for o in &outs {
            for r in &o.rows {
                calls.insert(r.call.clone());
            }
        }
        assert!(calls.len() > 10, "{}", calls.len());
    }

    #[test]
    fn humans_reduce_active_bots() {
        let mut a = World::new(7, 60);
        let mut b = World::new(7, 60);
        let oa = run(&mut a, 0, 300.0, 2.0);
        let ob = run(&mut b, 100, 300.0, 2.0);
        assert!(oa.last().unwrap().rows.len() > ob.last().unwrap().rows.len());
    }

    #[test]
    fn cw_rows_are_spaced() {
        let mut w = World::new(11, 60);
        let outs = run(&mut w, 0, 300.0, 2.0);
        let mut close = 0;
        for o in &outs {
            let cw: Vec<&BotRow> = o.rows.iter().filter(|r| r.mode == Mode::Cw && r.in_qso_with.is_none()).collect();
            for (k, a) in cw.iter().enumerate() {
                for b in &cw[..k] {
                    if (a.freq_hz - b.freq_hz).abs() < 100.0 - 1e-6 {
                        close += 1;
                    }
                }
            }
        }
        assert_eq!(close, 0);
    }

    fn find_idle_cw(w: &mut World, l: &Endpoint) -> (f64, f64) {
        let mut t = T0;
        while t < T0 + 1200.0 {
            let o = w.tick(t, 0, l, &env(t), &[]);
            if let Some(r) = o.rows.iter().find(|r| r.mode == Mode::Cw && r.in_qso_with.is_none()) {
                return (r.freq_hz, t);
            }
            t += 2.0;
        }
        panic!("no cw row");
    }

    fn player_scenario(snr: f64) -> bool {
        let mut w = World::new(5, 60);
        let l = listener();
        let (f, t0) = find_idle_cw(&mut w, &l);
        let mut t = t0 + 2.0;
        let end = t + 60.0;
        while t < end {
            let ps = PlayerSignal {
                call: "N0PLY".into(),
                freq_hz: f + 300.0,
                mode: Mode::Cw,
                text: "CQ CQ DE N0PLY N0PLY K".into(),
                snr_db_2500: snr,
            };
            let o = w.tick(t, 0, &l, &env(t), &[ps]);
            if o.rows.iter().any(|r| r.in_qso_with.as_deref() == Some("N0PLY")) {
                return true;
            }
            t += 2.0;
        }
        false
    }

    #[test]
    fn strong_player_cq_is_answered() {
        assert!(player_scenario(30.0));
    }

    #[test]
    fn weak_player_cq_is_never_answered() {
        assert!(!player_scenario(hearing::copy_threshold_db(Mode::Cw) - 3.0));
    }

    #[test]
    fn deterministic() {
        let mut a = World::new(3, 40);
        let mut b = World::new(3, 40);
        let oa = run(&mut a, 5, 200.0, 2.0);
        let ob = run(&mut b, 5, 200.0, 2.0);
        for (x, y) in oa.iter().zip(ob.iter()) {
            assert_eq!(x.rows.len(), y.rows.len());
            for (r, s) in x.rows.iter().zip(y.rows.iter()) {
                assert_eq!(r.call, s.call);
                assert_eq!(r.freq_hz, s.freq_hz);
                assert_eq!(r.last_text, s.last_text);
            }
            assert_eq!(x.contacts.len(), y.contacts.len());
        }
    }

    #[test]
    fn contacts_have_distinct_calls() {
        let mut w = World::new(9, 60);
        let outs = run(&mut w, 0, 1800.0, 2.0);
        for o in &outs {
            for c in &o.contacts {
                assert_ne!(c.call_a, c.call_b);
            }
        }
    }
}
