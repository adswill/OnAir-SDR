// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A computer-run operator that holds plain-text CW/RTTY/PSK31 style QSOs
//! the way a human does, using ordinary public amateur-radio practice.
//!
//! * [`Operator::new`] builds an operator (call, name, grid, wpm, rng seed).
//! * [`Operator::start_cq`] sends `CQ .. DE CALL CALL K` (1..3 CQ repeats).
//! * [`Operator::on_heard`] feeds received text (with an SNR) into the QSO
//!   state machine and returns the reply to transmit, if any.
//! * [`Operator::tick`] drives timeouts: CQ retransmits (up to 4 tries) and
//!   one retry while waiting for a reply, then [`Phase::GaveUp`].
//! * [`Operator::answer_cq`] answers a heard CQ with probability 0.7.
//! * [`Operator::finished_contact`] returns the logged [`Contact`] once done.
//! * [`rst_from_snr`], [`extract_calls`], [`typing_error_rate`] and
//!   [`maybe_garble`] are free helper functions.
//!
//! Typical exchange (A calls CQ, B answers):
//!
//! ```text
//! A: CQ CQ DE W1ABC W1ABC K
//! B: W1ABC DE K2XYZ K2XYZ K
//! A: K2XYZ DE W1ABC UR 599 599 NAME ALICE QTH FN31 K
//! B: W1ABC DE K2XYZ R UR 579 579 NAME BOB QTH FN20 K
//! A: K2XYZ DE W1ABC R TU 73 E E
//! B: TU 73 E E
//! ```

use crate::rng::Rng;

/// Where an operator is in its QSO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Idle,
    CallingCq,
    Answering,
    ExchangingReports,
    Closing,
    Done,
    GaveUp,
}

/// A completed contact, as it would be logged.
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    pub their_call: String,
    pub rst_sent: String,
    pub rst_rcvd: String,
    pub their_name: Option<String>,
    pub their_grid: Option<String>,
    pub utc_secs: f64,
}

/// A computer-run amateur operator.
pub struct Operator {
    call: String,
    name: String,
    grid: String,
    wpm: f64,
    rng: Rng,
    phase: Phase,
    last_tx: Option<String>,
    deadline: f64,
    tries: u32,
    retry_used: bool,
    their_call: Option<String>,
    their_name: Option<String>,
    their_grid: Option<String>,
    rst_sent: Option<String>,
    rst_rcvd: Option<String>,
    contact: Option<Contact>,
}

impl Operator {
    pub fn new(call: &str, name: &str, qth_grid: &str, wpm: f64, seed: u64) -> Operator {
        Operator {
            call: call.trim().to_uppercase(),
            name: name.trim().to_uppercase(),
            grid: qth_grid.trim().to_uppercase(),
            wpm,
            rng: Rng::new(seed),
            phase: Phase::Idle,
            last_tx: None,
            deadline: 0.0,
            tries: 0,
            retry_used: false,
            their_call: None,
            their_name: None,
            their_grid: None,
            rst_sent: None,
            rst_rcvd: None,
            contact: None,
        }
    }

    pub fn call(&self) -> &str {
        &self.call
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Sending speed this operator was created with.
    pub fn wpm(&self) -> f64 {
        self.wpm
    }

    fn reset_qso(&mut self) {
        self.last_tx = None;
        self.tries = 0;
        self.retry_used = false;
        self.their_call = None;
        self.their_name = None;
        self.their_grid = None;
        self.rst_sent = None;
        self.rst_rcvd = None;
        self.contact = None;
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.rng.uniform() * (hi - lo)
    }

    /// Remember `text` as the last transmission and arm the reply timer.
    fn transmit(&mut self, text: String, now: f64, lo: f64, hi: f64) -> String {
        self.deadline = now + self.range(lo, hi);
        self.retry_used = false;
        self.last_tx = Some(text.clone());
        text
    }

    /// Start calling CQ: `CQ CQ CQ DE W1ABC W1ABC K` with 1..3 CQ repeats.
    pub fn start_cq(&mut self, now_secs: f64) -> String {
        self.reset_qso();
        let n = 1 + (self.rng.next_u64() % 3) as usize;
        let cqs = vec!["CQ"; n].join(" ");
        let text = format!("{} DE {} {} K", cqs, self.call, self.call);
        self.phase = Phase::CallingCq;
        self.tries = 1;
        let t = self.transmit(text, now_secs, 8.0, 20.0);
        t
    }

    fn finish(&mut self, now: f64) {
        self.phase = Phase::Done;
        if let Some(their) = self.their_call.clone() {
            self.contact = Some(Contact {
                their_call: their,
                rst_sent: self.rst_sent.clone().unwrap_or_else(|| "599".to_string()),
                // Assumed 599 if the partner closed before sending a report.
                rst_rcvd: self.rst_rcvd.clone().unwrap_or_else(|| "599".to_string()),
                their_name: self.their_name.clone(),
                their_grid: self.their_grid.clone(),
                utc_secs: now,
            });
        }
    }

    fn report_text(&self, to: &str, rst: &str, ack: bool) -> String {
        format!(
            "{} DE {} {}UR {} {} NAME {} QTH {} K",
            to,
            self.call,
            if ack { "R " } else { "" },
            rst,
            rst,
            self.name,
            self.grid
        )
    }

    /// Feed heard text into the operator; returns the text to send, if any.
    pub fn on_heard(&mut self, text: &str, snr_db: f64, now_secs: f64) -> Option<String> {
        if matches!(self.phase, Phase::Idle | Phase::Done | Phase::GaveUp) {
            return None;
        }
        let w = words(text);
        if w.is_empty() {
            return None;
        }

        // Repeat request from the other station: resend our last transmission.
        let asks_repeat = w.iter().any(|x| x == "?" || x.trim_end_matches('?') == "AGN");
        if asks_repeat {
            let t = self.last_tx.clone()?;
            self.deadline = now_secs + self.range(10.0, 30.0);
            return Some(t);
        }

        // Garbled copy: ask for a repeat (does not replace our last_tx).
        let garbled = w.iter().any(|x| x.len() > 1 && x.contains('?') && x != "QRZ?");
        if garbled {
            self.deadline = now_secs + self.range(10.0, 30.0);
            return Some("AGN?".to_string());
        }

        // Closing: 73 / TU from our partner.
        let has_73 = w.iter().any(|x| x == "73" || x == "TU");
        if has_73 && self.their_call.is_some() && self.phase != Phase::CallingCq {
            self.finish(now_secs);
            return Some("TU 73 E E".to_string());
        }

        let addressed = w.iter().any(|x| *x == self.call);

        match self.phase {
            Phase::CallingCq => {
                // "<our call> DE <their call>"
                for i in 0..w.len().saturating_sub(2) {
                    if w[i] == self.call && w[i + 1] == "DE" && is_callsign(&w[i + 2]) {
                        let their = w[i + 2].clone();
                        let rst = rst_from_snr(snr_db);
                        self.their_call = Some(their.clone());
                        self.rst_sent = Some(rst.clone());
                        self.phase = Phase::ExchangingReports;
                        let t = self.report_text(&their, &rst, false);
                        return Some(self.transmit(t, now_secs, 10.0, 30.0));
                    }
                }
                None
            }
            Phase::Answering => {
                if !addressed {
                    return None;
                }
                let (rst, name, grid) = parse_report(&w)?;
                if let Some(c) = caller_of(&w, &self.call) {
                    self.their_call = Some(c);
                }
                let their = self.their_call.clone()?;
                self.rst_rcvd = Some(rst);
                self.their_name = name;
                self.their_grid = grid;
                let mine = rst_from_snr(snr_db);
                self.rst_sent = Some(mine.clone());
                self.phase = Phase::Closing;
                let t = self.report_text(&their, &mine, true);
                Some(self.transmit(t, now_secs, 10.0, 30.0))
            }
            Phase::ExchangingReports => {
                if !addressed {
                    return None;
                }
                let (rst, name, grid) = parse_report(&w)?;
                let their = self.their_call.clone()?;
                self.rst_rcvd = Some(rst);
                self.their_name = name;
                self.their_grid = grid;
                self.finish(now_secs);
                Some(format!("{} DE {} R TU 73 E E", their, self.call))
            }
            Phase::Closing => {
                // They repeated their report: resend ours.
                if addressed && parse_report(&w).is_some() {
                    let t = self.last_tx.clone()?;
                    self.deadline = now_secs + self.range(10.0, 30.0);
                    return Some(t);
                }
                None
            }
            _ => None,
        }
    }

    /// Drive timeouts. Returns a retransmission when one is due.
    pub fn tick(&mut self, now_secs: f64) -> Option<String> {
        match self.phase {
            Phase::Idle | Phase::Done | Phase::GaveUp => None,
            Phase::CallingCq => {
                if now_secs < self.deadline {
                    return None;
                }
                if self.tries >= 4 {
                    self.phase = Phase::GaveUp;
                    return None;
                }
                self.tries += 1;
                self.deadline = now_secs + self.range(8.0, 20.0);
                self.last_tx.clone()
            }
            _ => {
                if now_secs < self.deadline {
                    return None;
                }
                if self.retry_used {
                    self.phase = Phase::GaveUp;
                    return None;
                }
                self.retry_used = true;
                self.deadline = now_secs + self.range(10.0, 30.0);
                self.last_tx.clone()
            }
        }
    }

    /// Answer a heard CQ with probability 0.7: `THEIRCALL DE MYCALL MYCALL K`.
    pub fn answer_cq(&mut self, heard_text: &str, now_secs: f64) -> Option<String> {
        if self.phase != Phase::Idle {
            return None;
        }
        let w = words(heard_text);
        let cq = w.iter().position(|x| x == "CQ")?;
        let de = w[cq..].iter().position(|x| x == "DE")? + cq;
        let their = w.get(de + 1)?.clone();
        if !is_callsign(&their) || their == self.call {
            return None;
        }
        if self.rng.uniform() >= 0.7 {
            return None;
        }
        self.reset_qso();
        self.their_call = Some(their.clone());
        self.phase = Phase::Answering;
        self.tries = 1;
        let t = format!("{} DE {} {} K", their, self.call, self.call);
        Some(self.transmit(t, now_secs, 10.0, 30.0))
    }

    /// Answer a station that called us directly (`MYCALL DE THEIRCALL ...`).
    /// Always answers when idle and the call is addressed to us.
    pub fn answer_call(&mut self, heard_text: &str, now_secs: f64) -> Option<String> {
        if self.phase != Phase::Idle {
            return None;
        }
        let w = words(heard_text);
        let me = self.call.clone();
        let their = caller_of(&w, &me)?;
        if their == me {
            return None;
        }
        self.reset_qso();
        self.their_call = Some(their.clone());
        self.phase = Phase::Answering;
        self.tries = 1;
        let t = format!("{} DE {} {} K", their, self.call, self.call);
        Some(self.transmit(t, now_secs, 6.0, 15.0))
    }

    /// The logged contact, once the QSO is [`Phase::Done`].
    pub fn finished_contact(&self) -> Option<Contact> {
        self.contact.clone()
    }
}

/// Split into upper-case words with trailing punctuation removed ('?' kept).
fn words(text: &str) -> Vec<String> {
    text.split_whitespace()
        .map(|t| {
            t.trim_matches(|c: char| matches!(c, ',' | '.' | ';' | ':' | '!'))
                .to_uppercase()
        })
        .filter(|t| !t.is_empty())
        .collect()
}

/// The call after "<us> DE", if present.
fn caller_of(w: &[String], me: &str) -> Option<String> {
    for i in 0..w.len().saturating_sub(2) {
        if w[i] == me && w[i + 1] == "DE" && is_callsign(&w[i + 2]) {
            return Some(w[i + 2].clone());
        }
    }
    None
}

/// Accept `599` or the CW shorthand `5NN` (N = 9); returns digits.
fn normalize_rst(w: &str) -> Option<String> {
    let c: Vec<char> = w.chars().collect();
    if c.len() != 3 || !('1'..='5').contains(&c[0]) {
        return None;
    }
    let mut s = String::new();
    s.push(c[0]);
    for &x in &c[1..] {
        if x.is_ascii_digit() {
            s.push(x);
        } else if x == 'N' {
            s.push('9');
        } else {
            return None;
        }
    }
    Some(s)
}

/// Parse `UR 599 599 NAME X QTH GRID`: (rst, name, grid).
fn parse_report(w: &[String]) -> Option<(String, Option<String>, Option<String>)> {
    let ur = w.iter().position(|x| x == "UR" || x == "RST")?;
    let rst = normalize_rst(w.get(ur + 1)?)?;
    let after = |key: &str| -> Option<String> {
        let i = w.iter().position(|x| x == key)?;
        w.get(i + 1).cloned()
    };
    Some((rst, after("NAME"), after("QTH")))
}

/// RST derived from SNR (CW tone T is always 9).
///
/// ```text
///   snr >= 20        -> 599
///   10 <= snr < 20   -> 589
///    0 <= snr < 10   -> 579
///  -10 <= snr <  0   -> 559
///   snr < -10        -> 339
/// ```
pub fn rst_from_snr(snr_db: f64) -> String {
    let s = if snr_db >= 20.0 {
        "599"
    } else if snr_db >= 10.0 {
        "589"
    } else if snr_db >= 0.0 {
        "579"
    } else if snr_db >= -10.0 {
        "559"
    } else {
        "339"
    };
    s.to_string()
}

fn is_alnum_up(c: char) -> bool {
    c.is_ascii_uppercase() || c.is_ascii_digit()
}

/// Base call: 1-2 alphanumeric prefix chars, a digit, 1-3 letters.
fn is_base_call(p: &str) -> bool {
    let c: Vec<char> = p.chars().collect();
    (1..=2usize).any(|pl| {
        c.len() > pl + 1
            && c.len() <= pl + 4
            && c[..pl].iter().all(|&x| is_alnum_up(x))
            && c[pl].is_ascii_digit()
            && c[pl + 1..].iter().all(|x| x.is_ascii_uppercase())
    })
}

/// Country prefix used before a slash, e.g. `EA3`.
fn is_prefix_part(p: &str) -> bool {
    let c: Vec<char> = p.chars().collect();
    (2..=3).contains(&c.len())
        && c.iter().all(|&x| is_alnum_up(x))
        && c[c.len() - 1].is_ascii_digit()
        && c.iter().any(|x| x.is_ascii_uppercase())
}

fn is_suffix_part(p: &str) -> bool {
    matches!(p, "P" | "M" | "MM" | "QRP") || (p.len() == 1 && p.as_bytes()[0].is_ascii_digit())
}

/// True for a callsign-shaped token (already upper-case, no punctuation).
fn is_callsign(tok: &str) -> bool {
    let parts: Vec<&str> = tok.split('/').collect();
    if parts.len() == 1 {
        return is_base_call(tok);
    }
    if parts.iter().any(|p| p.is_empty()) {
        return false;
    }
    parts.iter().filter(|p| is_base_call(p)).count() == 1
        && parts
            .iter()
            .all(|p| is_base_call(p) || is_prefix_part(p) || is_suffix_part(p))
}

/// Callsign-shaped tokens in `text`, upper-cased, in order, without repeats.
///
/// Shape: 1-2 letter/digit prefix, a digit, 1-3 letters. Slash forms such as
/// `EA3/DL1XYZ/P` (prefix and/or `/P`, `/M`, `/MM`, `/QRP`, `/<digit>`) are
/// returned whole as one call.
pub fn extract_calls(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for t in words(text) {
        let t = t.trim_end_matches('?').to_string();
        if is_callsign(&t) && !out.contains(&t) {
            out.push(t);
        }
    }
    out
}

/// Chance per character of a typing error: 0.5% up to 25 wpm, then rising
/// linearly to a 2% ceiling (reached around 50 wpm).
pub fn typing_error_rate(wpm: f64) -> f64 {
    let base = 0.005;
    let extra = if wpm > 25.0 { (wpm - 25.0) * 0.0006 } else { 0.0 };
    (base + extra).clamp(0.0, 0.02)
}

/// Human-style errors: each non-space character is, with probability `rate`,
/// either replaced by a random character of its kind or (at most once per
/// call) dropped. Output length therefore differs by at most one character.
pub fn maybe_garble(text: &str, rate: f64, rng: &mut Rng) -> String {
    let mut out = String::with_capacity(text.len());
    if rate <= 0.0 {
        out.push_str(text);
        return out;
    }
    let mut dropped = false;
    for c in text.chars() {
        if c.is_whitespace() || rng.uniform() >= rate {
            out.push(c);
            continue;
        }
        if !dropped && rng.uniform() < 0.5 {
            dropped = true;
            continue;
        }
        if c.is_ascii_alphabetic() {
            out.push((b'A' + (rng.next_u64() % 26) as u8) as char);
        } else if c.is_ascii_digit() {
            out.push((b'0' + (rng.next_u64() % 10) as u8) as char);
        } else {
            out.push(c);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> (Operator, Operator, String) {
        let mut a = Operator::new("W1ABC", "Alice", "FN31", 18.0, 1);
        let cq = a.start_cq(0.0);
        for seed in 0..500 {
            let mut b = Operator::new("K2XYZ", "Bob", "FN20", 18.0, seed);
            if let Some(reply) = b.answer_cq(&cq, 1.0) {
                return (a, b, reply);
            }
        }
        panic!("no seed answered");
    }

    #[test]
    fn full_scripted_qso() {
        let (mut a, mut b, reply) = pair();
        assert_eq!(reply, "W1ABC DE K2XYZ K2XYZ K");
        assert_eq!(b.phase(), Phase::Answering);
        let mut msg = reply;
        let mut turn_a = true;
        let mut now = 2.0;
        for _ in 0..10 {
            let out = if turn_a {
                a.on_heard(&msg, 25.0, now)
            } else {
                b.on_heard(&msg, 5.0, now)
            };
            match out {
                Some(m) => msg = m,
                None => break,
            }
            turn_a = !turn_a;
            now += 2.0;
        }
        assert_eq!(a.phase(), Phase::Done);
        assert_eq!(b.phase(), Phase::Done);
        let ca = a.finished_contact().expect("a contact");
        let cb = b.finished_contact().expect("b contact");
        assert_eq!(ca.their_call, "K2XYZ");
        assert_eq!(cb.their_call, "W1ABC");
        assert_eq!(ca.their_name.as_deref(), Some("BOB"));
        assert_eq!(cb.their_name.as_deref(), Some("ALICE"));
        assert_eq!(ca.their_grid.as_deref(), Some("FN20"));
        assert_eq!(cb.their_grid.as_deref(), Some("FN31"));
        assert_eq!(ca.rst_sent, "599");
        assert_eq!(cb.rst_rcvd, "599");
        assert_eq!(cb.rst_sent, "579");
        assert_eq!(ca.rst_rcvd, "579");
    }

    #[test]
    fn cq_format_and_give_up() {
        let mut a = Operator::new("W1ABC", "ALICE", "FN31", 18.0, 7);
        let cq = a.start_cq(0.0);
        assert!(cq.starts_with("CQ ") && cq.ends_with("DE W1ABC W1ABC K"));
        assert_eq!(a.phase(), Phase::CallingCq);
        let mut resends = 0;
        let mut t = 0.0;
        while t < 200.0 {
            if a.tick(t).is_some() {
                resends += 1;
            }
            t += 1.0;
        }
        assert_eq!(resends, 3);
        assert_eq!(a.phase(), Phase::GaveUp);
        assert!(a.finished_contact().is_none());
    }

    #[test]
    fn answering_retries_once_then_gives_up() {
        let (_a, mut b, _reply) = pair();
        let mut resends = 0;
        let mut t = 1.0;
        while t < 200.0 {
            if b.tick(t).is_some() {
                resends += 1;
            }
            t += 1.0;
        }
        assert_eq!(resends, 1);
        assert_eq!(b.phase(), Phase::GaveUp);
    }

    #[test]
    fn agn_repeats_last_transmission() {
        let (mut a, _b, reply) = pair();
        let rep = a.on_heard(&reply, 15.0, 2.0).unwrap();
        assert_eq!(a.phase(), Phase::ExchangingReports);
        assert_eq!(a.on_heard("W1ABC DE K2XYZ AGN", 15.0, 3.0), Some(rep.clone()));
        assert_eq!(a.on_heard("w1abc de k2xyz agn?", 15.0, 4.0), Some(rep.clone()));
        assert_eq!(a.on_heard("?", 15.0, 5.0), Some(rep.clone()));
        assert_eq!(a.on_heard("W1A?C DE K2XYZ UR 5?9", 15.0, 6.0).as_deref(), Some("AGN?"));
        // AGN? did not replace the last transmission.
        assert_eq!(a.on_heard("AGN", 15.0, 7.0), Some(rep));
    }

    #[test]
    fn rst_table_boundaries() {
        assert_eq!(rst_from_snr(40.0), "599");
        assert_eq!(rst_from_snr(20.0), "599");
        assert_eq!(rst_from_snr(19.9), "589");
        assert_eq!(rst_from_snr(10.0), "589");
        assert_eq!(rst_from_snr(9.9), "579");
        assert_eq!(rst_from_snr(0.0), "579");
        assert_eq!(rst_from_snr(-0.1), "559");
        assert_eq!(rst_from_snr(-10.0), "559");
        assert_eq!(rst_from_snr(-10.1), "339");
    }

    #[test]
    fn extract_calls_cases() {
        assert_eq!(extract_calls("CQ DE W1ABC K"), vec!["W1ABC"]);
        assert_eq!(extract_calls("w1abc de k2xyz/p, ok"), vec!["W1ABC", "K2XYZ/P"]);
        assert_eq!(extract_calls("EA3/DL1XYZ/P"), vec!["EA3/DL1XYZ/P"]);
        assert_eq!(extract_calls("UR 599 NAME BOB QTH FN31 73 5NN"), Vec::<String>::new());
        assert_eq!(extract_calls("W1ABC W1ABC"), vec!["W1ABC"]);
        assert!(extract_calls("CQ CQ DE K").is_empty());
    }

    #[test]
    fn error_rate_monotone() {
        let mut prev = -1.0;
        let mut w = 5.0;
        while w <= 80.0 {
            let r = typing_error_rate(w);
            assert!(r >= prev && (0.0..=0.02).contains(&r));
            prev = r;
            w += 1.0;
        }
        assert_eq!(typing_error_rate(10.0), typing_error_rate(25.0));
        assert!(typing_error_rate(40.0) > typing_error_rate(25.0));
    }

    #[test]
    fn garble_properties() {
        let mut rng = Rng::new(3);
        let s = "CQ CQ DE W1ABC W1ABC K";
        assert_eq!(maybe_garble(s, 0.0, &mut rng), s);
        for seed in 0..50 {
            let mut rng = Rng::new(seed);
            let g = maybe_garble(s, 0.5, &mut rng);
            let d = g.chars().count() as i64 - s.chars().count() as i64;
            assert!(d.abs() <= 1);
        }
        let mut rng = Rng::new(9);
        assert_ne!(maybe_garble(s, 1.0, &mut rng), s);
    }
}
