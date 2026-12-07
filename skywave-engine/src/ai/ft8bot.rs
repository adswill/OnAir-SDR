// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! FT8 operator model: message parsing and the standard QSO sequence.
//!
//! API SUMMARY
//! - `Heard { text, snr_db, freq_hz }`: one decoded message.
//! - `State`: Idle, Cq, Reply, Report, RogerReport, Final, Done, GaveUp.
//! - `Ft8Operator::new(call, grid, seed)`, `state()`, `set_even_slot(bool)`,
//!   `set_auto_cq(on, probability)`, `next_message(slot_index, heard)`,
//!   `answer_cq_of(&Heard)`, `contact()`.
//! - `Ft8Contact { their_call, their_grid, report_sent, report_rcvd, utc_slot }`.
//! - `parse_message(text) -> Parsed`, `snr_report_string(snr)`, `with_r(report)`,
//!   `slot_parity_ok(slot_index, even)`.
//!
//! Standard sequence: `CQ A GRID`; `A B GRID`; `B A -07`; `A B R-12`;
//! `B A RR73` (or RRR); `A B 73`. The caller answers in the other slot parity,
//! the CQ station picks the strongest decodable caller, and an unanswered
//! message is repeated up to 5 times before giving up.

use crate::rng::Rng;

/// Maximum number of unanswered repeats before giving up.
const MAX_REPEATS: u32 = 5;

/// One decoded message.
#[derive(Debug, Clone, PartialEq)]
pub struct Heard {
    pub text: String,
    pub snr_db: f64,
    pub freq_hz: f64,
}

/// Operator state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Idle,
    Cq,
    Reply,
    Report,
    RogerReport,
    Final,
    Done,
    GaveUp,
}

/// A logged contact.
#[derive(Debug, Clone, PartialEq)]
pub struct Ft8Contact {
    pub their_call: String,
    pub their_grid: Option<String>,
    pub report_sent: i32,
    pub report_rcvd: i32,
    pub utc_slot: u64,
}

/// A parsed FT8 message.
#[derive(Debug, Clone, PartialEq)]
pub enum Parsed {
    Cq { call: String, grid: Option<String> },
    Grid { to: String, from: String, grid: String },
    Report { to: String, from: String, report: i32 },
    RogerReport { to: String, from: String, report: i32 },
    Rrr { to: String, from: String },
    Rr73 { to: String, from: String },
    SeventyThree { to: String, from: String },
    Other,
}

fn snr_to_i32(snr_db: f64) -> i32 {
    snr_db.round().clamp(-30.0, 32.0) as i32
}

/// Format an SNR as a signed two-digit report, clamped to -30..+32.
pub fn snr_report_string(snr_db: f64) -> String {
    format!("{:+03}", snr_to_i32(snr_db))
}

/// Turn a report like "-07" into the roger form "R-07".
pub fn with_r(report: &str) -> String {
    format!("R{}", report)
}

/// True when `slot_index` has the parity we transmit in.
pub fn slot_parity_ok(slot_index: u64, even: bool) -> bool {
    (slot_index % 2 == 0) == even
}

fn is_grid(s: &str) -> bool {
    let b = s.as_bytes();
    b.len() == 4
        && (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit()
}

fn parse_report(s: &str) -> Option<i32> {
    let b = s.as_bytes();
    if b.len() < 2 || (b[0] != b'+' && b[0] != b'-') {
        return None;
    }
    let digits = &s[1..];
    if !digits.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let v: i32 = digits.parse().ok()?;
    Some(if b[0] == b'-' { -v } else { v })
}

/// Parse one FT8 free-text message into its standard shape.
pub fn parse_message(text: &str) -> Parsed {
    let upper = text.to_uppercase();
    let tok: Vec<&str> = upper.split_whitespace().collect();
    if tok.is_empty() {
        return Parsed::Other;
    }
    if tok[0] == "CQ" {
        let mut rest: Vec<&str> = tok[1..].to_vec();
        if rest.is_empty() {
            return Parsed::Other;
        }
        let mut grid = None;
        if rest.len() >= 2 && is_grid(rest[rest.len() - 1]) {
            grid = rest.pop().map(|g| g.to_string());
        }
        let call = rest[rest.len() - 1].to_string();
        return Parsed::Cq { call, grid };
    }
    if tok.len() != 3 {
        return Parsed::Other;
    }
    let to = tok[0].to_string();
    let from = tok[1].to_string();
    let x = tok[2];
    if x == "RR73" {
        Parsed::Rr73 { to, from }
    } else if x == "RRR" {
        Parsed::Rrr { to, from }
    } else if x == "73" {
        Parsed::SeventyThree { to, from }
    } else if is_grid(x) {
        Parsed::Grid { to, from, grid: x.to_string() }
    } else if let Some(report) = parse_report(x) {
        Parsed::Report { to, from, report }
    } else if let Some(report) = x.strip_prefix('R').and_then(parse_report) {
        Parsed::RogerReport { to, from, report }
    } else {
        Parsed::Other
    }
}

/// A simulated FT8 operator.
pub struct Ft8Operator {
    call: String,
    grid: String,
    rng: Rng,
    state: State,
    even: bool,
    auto_cq: bool,
    cq_probability: f64,
    partner: Option<String>,
    partner_grid: Option<String>,
    last_msg: Option<String>,
    repeats: u32,
    fresh: bool,
    report_sent: i32,
    report_rcvd: i32,
    contact: Option<Ft8Contact>,
}

impl Ft8Operator {
    pub fn new(call: &str, grid: &str, seed: u64) -> Ft8Operator {
        Ft8Operator {
            call: call.to_uppercase(),
            grid: grid.to_uppercase(),
            rng: Rng::new(seed),
            state: State::Idle,
            even: true,
            auto_cq: false,
            cq_probability: 0.0,
            partner: None,
            partner_grid: None,
            last_msg: None,
            repeats: 0,
            fresh: false,
            report_sent: 0,
            report_rcvd: 0,
            contact: None,
        }
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// Choose the slot parity we transmit in.
    pub fn set_even_slot(&mut self, even: bool) {
        self.even = even;
    }

    pub fn set_auto_cq(&mut self, on: bool, probability: f64) {
        self.auto_cq = on;
        self.cq_probability = probability.clamp(0.0, 1.0);
    }

    /// The logged contact, available once a QSO has been completed.
    pub fn contact(&self) -> Option<Ft8Contact> {
        self.contact.clone()
    }

    fn is_me(&self, c: &str) -> bool {
        self.call.eq_ignore_ascii_case(c)
    }

    fn is_partner(&self, c: &str) -> bool {
        self.partner.as_deref().map_or(false, |p| p.eq_ignore_ascii_case(c))
    }

    fn send(&mut self, msg: String) -> Option<String> {
        self.last_msg = Some(msg.clone());
        self.repeats = 0;
        Some(msg)
    }

    fn repeat(&mut self) -> Option<String> {
        if self.repeats >= MAX_REPEATS || self.last_msg.is_none() {
            self.state = State::GaveUp;
            return None;
        }
        self.repeats += 1;
        self.last_msg.clone()
    }

    fn log_contact(&mut self, slot_index: u64) {
        if let Some(p) = self.partner.clone() {
            self.contact = Some(Ft8Contact {
                their_call: p,
                their_grid: self.partner_grid.clone(),
                report_sent: self.report_sent,
                report_rcvd: self.report_rcvd,
                utc_slot: slot_index,
            });
        }
    }

    /// First report addressed to us from our partner (plain or roger form).
    fn find_report(&self, heard: &[Heard], roger: bool) -> Option<(i32, f64)> {
        for h in heard {
            match parse_message(&h.text) {
                Parsed::Report { to, from, report }
                    if !roger && self.is_me(&to) && self.is_partner(&from) =>
                {
                    return Some((report, h.snr_db));
                }
                Parsed::RogerReport { to, from, report }
                    if roger && self.is_me(&to) && self.is_partner(&from) =>
                {
                    return Some((report, h.snr_db));
                }
                _ => {}
            }
        }
        None
    }

    fn cq_message(&self) -> String {
        format!("CQ {} {}", self.call, self.grid)
    }

    /// Decide what to send at the start of our transmit window.
    pub fn next_message(&mut self, slot_index: u64, heard: &[Heard]) -> Option<String> {
        if !slot_parity_ok(slot_index, self.even) {
            return None;
        }
        match self.state {
            State::Done | State::GaveUp => None,
            State::Final => {
                self.state = State::Done;
                None
            }
            State::Idle => {
                if !self.auto_cq {
                    return None;
                }
                let go = self.cq_probability >= 1.0
                    || (self.cq_probability > 0.0 && self.rng.uniform() < self.cq_probability);
                if !go {
                    return None;
                }
                self.state = State::Cq;
                let msg = self.cq_message();
                self.send(msg)
            }
            State::Cq => {
                // Pick the strongest decodable caller addressed to us.
                let mut best: Option<(String, String, f64)> = None;
                for h in heard {
                    if let Parsed::Grid { to, from, grid } = parse_message(&h.text) {
                        if self.is_me(&to) && !self.is_me(&from) {
                            let better = match &best {
                                Some((_, _, s)) => h.snr_db > *s,
                                None => true,
                            };
                            if better {
                                best = Some((from, grid, h.snr_db));
                            }
                        }
                    }
                }
                if let Some((from, grid, snr)) = best {
                    self.partner = Some(from.clone());
                    self.partner_grid = Some(grid);
                    self.report_sent = snr_to_i32(snr);
                    self.state = State::Report;
                    let msg = format!("{} {} {}", from, self.call, snr_report_string(snr));
                    return self.send(msg);
                }
                if self.auto_cq {
                    let msg = self.cq_message();
                    self.send(msg)
                } else {
                    self.state = State::Idle;
                    None
                }
            }
            State::Reply => {
                if let Some((rep, snr)) = self.find_report(heard, false) {
                    self.report_rcvd = rep;
                    self.report_sent = snr_to_i32(snr);
                    self.state = State::RogerReport;
                    let partner = self.partner.clone().unwrap_or_default();
                    let msg = format!(
                        "{} {} {}",
                        partner,
                        self.call,
                        with_r(&snr_report_string(snr))
                    );
                    return self.send(msg);
                }
                self.resend_or_repeat()
            }
            State::Report => {
                if let Some((rep, _)) = self.find_report(heard, true) {
                    self.report_rcvd = rep;
                    self.state = State::Final;
                    self.log_contact(slot_index);
                    let partner = self.partner.clone().unwrap_or_default();
                    let msg = format!("{} {} RR73", partner, self.call);
                    return self.send(msg);
                }
                self.resend_or_repeat()
            }
            State::RogerReport => {
                let closed = heard.iter().any(|h| match parse_message(&h.text) {
                    Parsed::Rr73 { to, from } | Parsed::Rrr { to, from } => {
                        self.is_me(&to) && self.is_partner(&from)
                    }
                    _ => false,
                });
                if closed {
                    self.state = State::Done;
                    self.log_contact(slot_index);
                    let partner = self.partner.clone().unwrap_or_default();
                    let msg = format!("{} {} 73", partner, self.call);
                    return self.send(msg);
                }
                self.resend_or_repeat()
            }
        }
    }

    /// The first transmission after `answer_cq_of` is not a repeat.
    fn resend_or_repeat(&mut self) -> Option<String> {
        if self.fresh {
            self.fresh = false;
            return self.last_msg.clone();
        }
        self.repeat()
    }

    /// Start a QSO by answering a heard CQ.
    pub fn answer_cq_of(&mut self, cq: &Heard) -> Option<String> {
        match self.state {
            State::Idle | State::Cq | State::Done | State::GaveUp => {}
            _ => return None,
        }
        if let Parsed::Cq { call, grid } = parse_message(&cq.text) {
            if self.is_me(&call) {
                return None;
            }
            let msg = format!("{} {} {}", call, self.call, self.grid);
            self.partner = Some(call);
            self.partner_grid = grid;
            self.contact = None;
            self.state = State::Reply;
            self.fresh = true;
            return self.send(msg);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heard(text: &str, snr: f64) -> Heard {
        Heard { text: text.to_string(), snr_db: snr, freq_hz: 1500.0 }
    }

    #[test]
    fn full_scripted_qso() {
        let mut a = Ft8Operator::new("K1ABC", "FN42", 1);
        let mut b = Ft8Operator::new("W9XYZ", "EN34", 2);
        a.set_even_slot(true);
        b.set_even_slot(false);
        a.set_auto_cq(true, 1.0);

        let cq = a.next_message(0, &[]).unwrap();
        assert_eq!(cq, "CQ K1ABC FN42");
        let m1 = b.answer_cq_of(&heard(&cq, -10.0)).unwrap();
        assert_eq!(m1, "K1ABC W9XYZ EN34");
        assert_eq!(b.next_message(1, &[]).unwrap(), m1);

        let m2 = a.next_message(2, &[heard(&m1, -9.0)]).unwrap();
        assert_eq!(m2, "W9XYZ K1ABC -09");
        let m3 = b.next_message(3, &[heard(&m2, -8.0)]).unwrap();
        assert_eq!(m3, "K1ABC W9XYZ R-08");
        let m4 = a.next_message(4, &[heard(&m3, -9.0)]).unwrap();
        assert_eq!(m4, "W9XYZ K1ABC RR73");
        assert_eq!(a.state(), State::Final);
        let m5 = b.next_message(5, &[heard(&m4, -8.0)]).unwrap();
        assert_eq!(m5, "K1ABC W9XYZ 73");
        assert_eq!(b.state(), State::Done);
        assert_eq!(a.next_message(6, &[heard(&m5, -9.0)]), None);
        assert_eq!(a.state(), State::Done);

        let ca = a.contact().unwrap();
        let cb = b.contact().unwrap();
        assert_eq!(ca.their_call, "W9XYZ");
        assert_eq!(ca.their_grid.as_deref(), Some("EN34"));
        assert_eq!(cb.their_call, "K1ABC");
        assert_eq!(cb.their_grid.as_deref(), Some("FN42"));
        assert_eq!(ca.report_sent, -9);
        assert_eq!(ca.report_rcvd, -8);
        assert_eq!(cb.report_sent, -8);
        assert_eq!(cb.report_rcvd, -9);
        assert_eq!(ca.report_sent, cb.report_rcvd);
        assert_eq!(ca.report_rcvd, cb.report_sent);
    }

    #[test]
    fn parse_every_shape() {
        assert_eq!(
            parse_message("CQ K1ABC FN42"),
            Parsed::Cq { call: "K1ABC".into(), grid: Some("FN42".into()) }
        );
        assert_eq!(
            parse_message("CQ DX K1ABC FN42"),
            Parsed::Cq { call: "K1ABC".into(), grid: Some("FN42".into()) }
        );
        assert_eq!(
            parse_message("CQ K1ABC"),
            Parsed::Cq { call: "K1ABC".into(), grid: None }
        );
        assert_eq!(
            parse_message("K1ABC W9XYZ EN34"),
            Parsed::Grid { to: "K1ABC".into(), from: "W9XYZ".into(), grid: "EN34".into() }
        );
        assert_eq!(
            parse_message("K1ABC W9XYZ -07"),
            Parsed::Report { to: "K1ABC".into(), from: "W9XYZ".into(), report: -7 }
        );
        assert_eq!(
            parse_message("K1ABC W9XYZ +05"),
            Parsed::Report { to: "K1ABC".into(), from: "W9XYZ".into(), report: 5 }
        );
        assert_eq!(
            parse_message("W9XYZ K1ABC R-12"),
            Parsed::RogerReport { to: "W9XYZ".into(), from: "K1ABC".into(), report: -12 }
        );
        assert_eq!(
            parse_message("W9XYZ K1ABC RRR"),
            Parsed::Rrr { to: "W9XYZ".into(), from: "K1ABC".into() }
        );
        assert_eq!(
            parse_message("W9XYZ K1ABC RR73"),
            Parsed::Rr73 { to: "W9XYZ".into(), from: "K1ABC".into() }
        );
        assert_eq!(
            parse_message("K1ABC W9XYZ 73"),
            Parsed::SeventyThree { to: "K1ABC".into(), from: "W9XYZ".into() }
        );
        assert_eq!(parse_message("hello there"), Parsed::Other);
        assert_eq!(parse_message(""), Parsed::Other);
    }

    #[test]
    fn strongest_caller_chosen() {
        let mut a = Ft8Operator::new("K1ABC", "FN42", 3);
        a.set_auto_cq(true, 1.0);
        a.next_message(0, &[]).unwrap();
        let hs = vec![
            heard("K1ABC AA1AAA FN31", -15.0),
            heard("K1ABC BB2BBB EM73", -5.0),
            heard("K1ABC CC3CCC IO91", -20.0),
        ];
        let msg = a.next_message(2, &hs).unwrap();
        assert_eq!(msg, "BB2BBB K1ABC -05");
        assert_eq!(a.state(), State::Report);
    }

    #[test]
    fn gives_up_after_five_repeats() {
        let mut b = Ft8Operator::new("W9XYZ", "EN34", 4);
        b.set_even_slot(false);
        let first = b.answer_cq_of(&heard("CQ K1ABC FN42", -10.0)).unwrap();
        let mut sent = 0;
        let mut slot = 1u64;
        while let Some(m) = b.next_message(slot, &[]) {
            assert_eq!(m, first);
            sent += 1;
            slot += 2;
            assert!(sent < 20);
        }
        // original transmission plus 5 repeats
        assert_eq!(sent, 6);
        assert_eq!(b.state(), State::GaveUp);
    }

    #[test]
    fn wrong_parity_never_transmits() {
        let mut a = Ft8Operator::new("K1ABC", "FN42", 5);
        a.set_even_slot(true);
        a.set_auto_cq(true, 1.0);
        assert_eq!(a.next_message(1, &[]), None);
        assert_eq!(a.next_message(3, &[]), None);
        assert_eq!(a.state(), State::Idle);
        assert!(a.next_message(2, &[]).is_some());
        assert!(slot_parity_ok(4, true));
        assert!(!slot_parity_ok(4, false));
        assert!(slot_parity_ok(5, false));
    }

    #[test]
    fn snr_formatting() {
        assert_eq!(snr_report_string(-30.0), "-30");
        assert_eq!(snr_report_string(-7.0), "-07");
        assert_eq!(snr_report_string(0.0), "+00");
        assert_eq!(snr_report_string(12.0), "+12");
        assert_eq!(snr_report_string(40.0), "+32");
        assert_eq!(snr_report_string(-45.0), "-30");
        assert_eq!(with_r("-07"), "R-07");
    }

    #[test]
    fn rr73_closes_without_waiting_for_73() {
        let mut a = Ft8Operator::new("K1ABC", "FN42", 6);
        a.set_auto_cq(true, 1.0);
        a.next_message(0, &[]).unwrap();
        a.next_message(2, &[heard("K1ABC W9XYZ EN34", -9.0)]).unwrap();
        let m = a.next_message(4, &[heard("K1ABC W9XYZ R-08", -9.0)]).unwrap();
        assert_eq!(m, "W9XYZ K1ABC RR73");
        assert!(a.contact().is_some());
        // No 73 heard; the next window still closes the QSO.
        assert_eq!(a.next_message(6, &[]), None);
        assert_eq!(a.state(), State::Done);
    }
}
