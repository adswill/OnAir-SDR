// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Store-and-forward mailbox aboard a satellite, in the spirit of the old
//! PACSAT message systems. A player uploads a message during a pass; the
//! satellite carries it and hands it to the addressee when they next ask.
//!
//! - [`Mailbox::new`]`(capacity_bytes, max_messages, ttl_secs)`
//! - [`Mailbox::upload`] -> `Result<u64, MailError>` (text max 160 chars,
//!   calls 3..10 alphanumeric or '/', upper-cased, 5 pending per sender,
//!   capacity counts text bytes plus 32 bytes overhead per message)
//! - [`Mailbox::list_for`] -> headers only ([`MailHeader`])
//! - [`Mailbox::fetch`] -> the message once; it is marked delivered and kept
//!   for one hour so the sender can collect a receipt
//! - [`Mailbox::take_receipts`] -> [`Receipt`]s, each given out only once
//! - [`Mailbox::expire`], [`Mailbox::used_bytes`], [`Mailbox::len`]
//! - [`Mailbox::bulletin`] / [`Mailbox::bulletins`]: 'QST' broadcasts, 24 h, max 3
//! - [`transfer_time_secs`]: 8N1 framing (10 bits per byte) plus 0.5 s overhead

/// Maximum message text length in characters.
pub const MAX_TEXT_CHARS: usize = 160;
/// Fixed per-message storage overhead in bytes.
pub const OVERHEAD_BYTES: usize = 32;
/// Maximum pending (undelivered) messages per sender.
pub const SENDER_QUOTA: usize = 5;
/// How long a delivered message is kept for receipts, seconds.
pub const DELIVERED_KEEP_SECS: f64 = 3600.0;
/// How long a bulletin is kept, seconds.
pub const BULLETIN_KEEP_SECS: f64 = 24.0 * 3600.0;
/// Maximum number of bulletins kept.
pub const MAX_BULLETINS: usize = 3;

/// Errors from [`Mailbox::upload`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MailError {
    /// Out of bytes or message slots.
    Full,
    /// Text longer than 160 characters.
    TooLong,
    /// Sender or addressee call is invalid.
    BadCall,
    /// Sender already has 5 pending messages.
    QuotaExceeded,
    /// Text is empty.
    Empty,
}

/// A stored message.
#[derive(Debug, Clone, PartialEq)]
pub struct Mail {
    pub id: u64,
    pub from: String,
    pub to: String,
    pub text: String,
    pub uploaded_unix: f64,
    pub expires_unix: f64,
    pub size_bytes: usize,
    pub delivered: bool,
    pub receipt_requested: bool,
}

/// Header-only view of a waiting message.
#[derive(Debug, Clone, PartialEq)]
pub struct MailHeader {
    pub id: u64,
    pub from: String,
    pub size_bytes: usize,
    pub age_secs: f64,
}

/// Delivery receipt for the sender.
#[derive(Debug, Clone, PartialEq)]
pub struct Receipt {
    pub id: u64,
    pub to: String,
    pub delivered_unix: f64,
}

#[derive(Debug, Clone)]
struct Entry {
    mail: Mail,
    delivered_unix: Option<f64>,
    receipt_taken: bool,
}

/// The satellite mailbox.
#[derive(Debug, Clone)]
pub struct Mailbox {
    capacity_bytes: usize,
    max_messages: usize,
    ttl_secs: f64,
    next_id: u64,
    entries: Vec<Entry>,
    bulletins: Vec<(String, f64)>,
}

/// Normalise a call: upper-case, 3..=10 chars of alphanumeric or '/'.
fn normalize_call(call: &str) -> Option<String> {
    let c = call.trim().to_uppercase();
    let n = c.chars().count();
    if (3..=10).contains(&n) && c.chars().all(|ch| ch.is_ascii_alphanumeric() || ch == '/') {
        Some(c)
    } else {
        None
    }
}

impl Mailbox {
    pub fn new(capacity_bytes: usize, max_messages: usize, ttl_secs: f64) -> Self {
        Mailbox {
            capacity_bytes,
            max_messages,
            ttl_secs,
            next_id: 1,
            entries: Vec::new(),
            bulletins: Vec::new(),
        }
    }

    fn live(e: &Entry, now: f64) -> bool {
        match e.delivered_unix {
            Some(d) => now < d + DELIVERED_KEEP_SECS,
            None => now < e.mail.expires_unix,
        }
    }

    /// Upload a message. Returns its id.
    pub fn upload(
        &mut self,
        from: &str,
        to: &str,
        text: &str,
        now_unix: f64,
        receipt: bool,
    ) -> Result<u64, MailError> {
        let from = normalize_call(from).ok_or(MailError::BadCall)?;
        let to = normalize_call(to).ok_or(MailError::BadCall)?;
        if text.trim().is_empty() {
            return Err(MailError::Empty);
        }
        if text.chars().count() > MAX_TEXT_CHARS {
            return Err(MailError::TooLong);
        }
        self.expire(now_unix);
        let pending = self
            .entries
            .iter()
            .filter(|e| e.mail.from == from && !e.mail.delivered)
            .count();
        if pending >= SENDER_QUOTA {
            return Err(MailError::QuotaExceeded);
        }
        let size = text.len() + OVERHEAD_BYTES;
        if self.entries.len() >= self.max_messages || self.used_bytes() + size > self.capacity_bytes
        {
            return Err(MailError::Full);
        }
        let id = self.next_id;
        self.next_id += 1;
        self.entries.push(Entry {
            mail: Mail {
                id,
                from,
                to,
                text: text.to_string(),
                uploaded_unix: now_unix,
                expires_unix: now_unix + self.ttl_secs,
                size_bytes: size,
                delivered: false,
                receipt_requested: receipt,
            },
            delivered_unix: None,
            receipt_taken: false,
        });
        Ok(id)
    }

    /// Headers of undelivered, unexpired mail for `call`.
    pub fn list_for(&self, call: &str, now_unix: f64) -> Vec<MailHeader> {
        let Some(call) = normalize_call(call) else {
            return Vec::new();
        };
        self.entries
            .iter()
            .filter(|e| e.mail.to == call && !e.mail.delivered && Self::live(e, now_unix))
            .map(|e| MailHeader {
                id: e.mail.id,
                from: e.mail.from.clone(),
                size_bytes: e.mail.size_bytes,
                age_secs: (now_unix - e.mail.uploaded_unix).max(0.0),
            })
            .collect()
    }

    /// Fetch a message addressed to `call`; delivers it exactly once.
    pub fn fetch(&mut self, call: &str, id: u64, now_unix: f64) -> Option<Mail> {
        let call = normalize_call(call)?;
        let e = self.entries.iter_mut().find(|e| e.mail.id == id)?;
        if e.mail.to != call || e.mail.delivered || !Self::live(e, now_unix) {
            return None;
        }
        e.mail.delivered = true;
        e.delivered_unix = Some(now_unix);
        Some(e.mail.clone())
    }

    /// Receipts for the sender's delivered messages that asked for one.
    /// Each receipt is handed out once; the message is then removed.
    pub fn take_receipts(&mut self, sender: &str, now_unix: f64) -> Vec<Receipt> {
        let Some(sender) = normalize_call(sender) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for e in self.entries.iter_mut() {
            if e.mail.from == sender
                && e.mail.receipt_requested
                && !e.receipt_taken
                && Self::live(e, now_unix)
            {
                if let Some(d) = e.delivered_unix {
                    e.receipt_taken = true;
                    out.push(Receipt {
                        id: e.mail.id,
                        to: e.mail.to.clone(),
                        delivered_unix: d,
                    });
                }
            }
        }
        self.entries.retain(|e| !e.receipt_taken);
        out
    }

    /// Drop expired messages; returns how many were removed.
    pub fn expire(&mut self, now_unix: f64) -> usize {
        let before = self.entries.len();
        self.entries.retain(|e| Self::live(e, now_unix));
        before - self.entries.len()
    }

    pub fn used_bytes(&self) -> usize {
        self.entries.iter().map(|e| e.mail.size_bytes).sum()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Add a broadcast bulletin (kept 24 h, newest 3 only).
    pub fn bulletin(&mut self, text: &str, now_unix: f64) {
        self.bulletins.retain(|(_, t)| now_unix < t + BULLETIN_KEEP_SECS);
        let t: String = text.chars().take(MAX_TEXT_CHARS).collect();
        self.bulletins.push((t, now_unix));
        while self.bulletins.len() > MAX_BULLETINS {
            self.bulletins.remove(0);
        }
    }

    /// Current bulletins, oldest first.
    pub fn bulletins(&self, now_unix: f64) -> Vec<String> {
        self.bulletins
            .iter()
            .filter(|(_, t)| now_unix < t + BULLETIN_KEEP_SECS)
            .map(|(s, _)| s.clone())
            .collect()
    }
}

/// Time to transfer `bytes` at `baud` with 8N1 framing plus 0.5 s overhead.
pub fn transfer_time_secs(bytes: usize, baud: u32) -> f64 {
    if baud == 0 {
        return f64::INFINITY;
    }
    bytes as f64 * 10.0 / baud as f64 + 0.5
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upload_list_fetch_delivers_once() {
        let mut m = Mailbox::new(10_000, 50, 86_400.0);
        let id = m.upload("K1ABC", "W2XYZ", "hello", 0.0, false).unwrap();
        let l = m.list_for("W2XYZ", 60.0);
        assert_eq!(l.len(), 1);
        assert_eq!(l[0].id, id);
        assert_eq!(l[0].from, "K1ABC");
        assert_eq!(l[0].size_bytes, 5 + 32);
        assert!((l[0].age_secs - 60.0).abs() < 1e-9);
        let mail = m.fetch("W2XYZ", id, 60.0).unwrap();
        assert_eq!(mail.text, "hello");
        assert!(mail.delivered);
        assert!(m.fetch("W2XYZ", id, 61.0).is_none());
        assert!(m.list_for("W2XYZ", 61.0).is_empty());
    }

    #[test]
    fn ttl_expiry() {
        let mut m = Mailbox::new(10_000, 50, 100.0);
        let id = m.upload("K1ABC", "W2XYZ", "hi", 0.0, false).unwrap();
        assert!(m.list_for("W2XYZ", 99.0).len() == 1);
        assert!(m.list_for("W2XYZ", 100.0).is_empty());
        assert!(m.fetch("W2XYZ", id, 100.0).is_none());
        assert_eq!(m.expire(100.0), 1);
        assert_eq!(m.len(), 0);
        assert_eq!(m.used_bytes(), 0);
    }

    #[test]
    fn full_mailbox_rejects() {
        let mut m = Mailbox::new(100, 50, 1000.0);
        m.upload("K1ABC", "W2XYZ", "aaaaaaaaaa", 0.0, false).unwrap(); // 42
        m.upload("K1DEF", "W2XYZ", "aaaaaaaaaa", 0.0, false).unwrap(); // 84
        assert_eq!(
            m.upload("K1GHI", "W2XYZ", "aaaaaaaaaa", 0.0, false),
            Err(MailError::Full)
        );
        let mut m2 = Mailbox::new(10_000, 1, 1000.0);
        m2.upload("K1ABC", "W2XYZ", "a", 0.0, false).unwrap();
        assert_eq!(m2.upload("K1DEF", "W2XYZ", "b", 0.0, false), Err(MailError::Full));
    }

    #[test]
    fn sender_quota() {
        let mut m = Mailbox::new(100_000, 100, 1000.0);
        for _ in 0..5 {
            m.upload("K1ABC", "W2XYZ", "x", 0.0, false).unwrap();
        }
        assert_eq!(
            m.upload("K1ABC", "W2XYZ", "x", 0.0, false),
            Err(MailError::QuotaExceeded)
        );
        m.upload("K1DEF", "W2XYZ", "x", 0.0, false).unwrap();
    }

    #[test]
    fn bad_input() {
        let mut m = Mailbox::new(100_000, 100, 1000.0);
        assert_eq!(m.upload("AB", "W2XYZ", "x", 0.0, false), Err(MailError::BadCall));
        assert_eq!(m.upload("K1ABC", "W2-XYZ", "x", 0.0, false), Err(MailError::BadCall));
        assert_eq!(m.upload("K1ABC", "ABCDEFGHIJK", "x", 0.0, false), Err(MailError::BadCall));
        assert_eq!(m.upload("K1ABC", "W2XYZ", "", 0.0, false), Err(MailError::Empty));
        let long = "a".repeat(161);
        assert_eq!(m.upload("K1ABC", "W2XYZ", &long, 0.0, false), Err(MailError::TooLong));
        let ok = "a".repeat(160);
        assert!(m.upload("K1ABC", "W2XYZ", &ok, 0.0, false).is_ok());
        assert!(m.upload("K1ABC/P", "W2XYZ", "x", 0.0, false).is_ok());
    }

    #[test]
    fn receipts_only_when_asked_and_once() {
        let mut m = Mailbox::new(100_000, 100, 10_000.0);
        let a = m.upload("K1ABC", "W2XYZ", "one", 0.0, true).unwrap();
        let b = m.upload("K1ABC", "W2XYZ", "two", 0.0, false).unwrap();
        assert!(m.take_receipts("K1ABC", 5.0).is_empty());
        m.fetch("W2XYZ", a, 10.0).unwrap();
        m.fetch("W2XYZ", b, 10.0).unwrap();
        let r = m.take_receipts("k1abc", 20.0);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].id, a);
        assert_eq!(r[0].to, "W2XYZ");
        assert!((r[0].delivered_unix - 10.0).abs() < 1e-9);
        assert!(m.take_receipts("K1ABC", 30.0).is_empty());
    }

    #[test]
    fn delivered_removed_after_one_hour() {
        let mut m = Mailbox::new(100_000, 100, 100_000.0);
        let id = m.upload("K1ABC", "W2XYZ", "one", 0.0, true).unwrap();
        m.fetch("W2XYZ", id, 10.0).unwrap();
        assert_eq!(m.expire(3000.0), 0);
        assert_eq!(m.expire(10.0 + 3600.0), 1);
        assert!(m.take_receipts("K1ABC", 4000.0).is_empty());
    }

    #[test]
    fn bulletins_cap_and_expiry() {
        let mut m = Mailbox::new(1000, 10, 100.0);
        for i in 0..5 {
            m.bulletin(&format!("QST {i}"), i as f64);
        }
        let b = m.bulletins(10.0);
        assert_eq!(b, vec!["QST 2", "QST 3", "QST 4"]);
        assert_eq!(m.bulletins(3.0 + 86_400.0), vec!["QST 4"]);
        assert!(m.bulletins(4.0 + 86_400.0).is_empty());
    }

    #[test]
    fn transfer_time_1200_baud() {
        let t = transfer_time_secs(100, 1200);
        let expect = 100.0 * 10.0 / 1200.0 + 0.5;
        assert!((t - expect).abs() < 1e-9);
        assert!((t - 1.33).abs() < 0.01);
    }

    #[test]
    fn case_insensitive_addressing() {
        let mut m = Mailbox::new(100_000, 100, 1000.0);
        let id = m.upload("k1abc", "w2xyz", "hi", 0.0, false).unwrap();
        assert_eq!(m.list_for("W2xYz", 1.0).len(), 1);
        let mail = m.fetch("w2xyz", id, 1.0).unwrap();
        assert_eq!(mail.from, "K1ABC");
        assert_eq!(mail.to, "W2XYZ");
    }

    #[test]
    fn wrong_call_cannot_fetch() {
        let mut m = Mailbox::new(100_000, 100, 1000.0);
        let id = m.upload("K1ABC", "W2XYZ", "hi", 0.0, false).unwrap();
        assert!(m.fetch("N3OOO", id, 1.0).is_none());
        assert!(m.list_for("N3OOO", 1.0).is_empty());
        assert!(m.fetch("W2XYZ", id, 1.0).is_some());
    }
}
