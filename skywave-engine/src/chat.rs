// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Server-side chat channels: pure, clock-injected, no sockets.
//!
//! API SUMMARY
//! - Channels are `u8`: 0 = world, 1..=8 = one per band (160, 80, 40, 30, 20,
//!   17, 15, 10 m), 9 = net-control.
//! - [`Message`]: `{ channel, from, text, utc_secs }`.
//! - [`ChatRooms::new`]`(history_per_channel)`.
//! - [`ChatRooms::post`]`(from, channel, text, now_secs) -> Result<Message, ChatError>`:
//!   sanitizes, rejects empty / over 200 chars, mutes, repeat spam (3 identical
//!   in a row), and rate limits (5 per 10 s, burst 3). Blocked words are
//!   masked with asterisks of equal length rather than rejected.
//! - [`ChatRooms::mute`] / [`ChatRooms::is_muted`], [`ChatRooms::set_blocked_words`].
//! - [`ChatRooms::history`]`(channel, limit)`: newest `limit` messages, oldest first.
//! - [`channel_for_freq`], [`channel_name`], [`sanitize`].

use crate::limits::{BanList, TokenBucket};
use std::collections::{HashMap, VecDeque};

/// Maximum message length in characters (after sanitizing).
pub const MAX_TEXT_CHARS: usize = 200;
/// Burst size of the per-sender rate limit.
pub const RATE_BURST: f64 = 3.0;
/// Sustained rate: 5 messages per 10 s.
pub const RATE_PER_SEC: f64 = 5.0 / 10.0;
/// Highest valid channel number.
pub const MAX_CHANNEL: u8 = 9;

/// Why a post was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChatError {
    RateLimited,
    TooLong,
    Empty,
    BadChannel,
    Muted,
    Spam,
}

/// A stored chat message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    pub channel: u8,
    pub from: String,
    pub text: String,
    pub utc_secs: u32,
}

#[derive(Debug, Clone)]
struct Sender {
    bucket: TokenBucket,
    last_text: String,
    repeats: u32,
}

/// All chat channels and per-sender state.
#[derive(Debug, Clone)]
pub struct ChatRooms {
    history_per_channel: usize,
    channels: Vec<VecDeque<Message>>,
    senders: HashMap<String, Sender>,
    mutes: BanList,
    blocked: Vec<String>,
}

impl ChatRooms {
    pub fn new(history_per_channel: usize) -> Self {
        ChatRooms {
            history_per_channel,
            channels: (0..=MAX_CHANNEL).map(|_| VecDeque::new()).collect(),
            senders: HashMap::new(),
            mutes: BanList::new(),
            blocked: Vec::new(),
        }
    }

    /// Replace the blocked-word list (matched case-insensitively on word boundaries).
    pub fn set_blocked_words(&mut self, words: Vec<String>) {
        self.blocked = words
            .into_iter()
            .map(|w| w.trim().to_lowercase())
            .filter(|w| !w.is_empty())
            .collect();
    }

    /// Mute `call` until `until_secs`.
    pub fn mute(&mut self, call: &str, until_secs: f64) {
        self.mutes.ban(call.trim().to_uppercase(), until_secs);
    }

    pub fn is_muted(&self, call: &str, now_secs: f64) -> bool {
        self.mutes.is_banned(&call.trim().to_uppercase(), now_secs)
    }

    pub fn post(
        &mut self,
        from: &str,
        channel: u8,
        text: &str,
        now_secs: f64,
    ) -> Result<Message, ChatError> {
        if channel > MAX_CHANNEL {
            return Err(ChatError::BadChannel);
        }
        if self.is_muted(from, now_secs) {
            return Err(ChatError::Muted);
        }
        let clean = sanitize(text);
        if clean.is_empty() {
            return Err(ChatError::Empty);
        }
        if clean.chars().count() > MAX_TEXT_CHARS {
            return Err(ChatError::TooLong);
        }
        let key = from.trim().to_uppercase();
        let sender = self.senders.entry(key).or_insert_with(|| Sender {
            bucket: TokenBucket::new(RATE_BURST, RATE_PER_SEC),
            last_text: String::new(),
            repeats: 0,
        });
        if sender.repeats >= 2 && sender.last_text == clean {
            return Err(ChatError::Spam);
        }
        if !sender.bucket.try_take(now_secs, 1.0) {
            return Err(ChatError::RateLimited);
        }
        if sender.last_text == clean {
            sender.repeats += 1;
        } else {
            sender.last_text = clean.clone();
            sender.repeats = 1;
        }
        let msg = Message {
            channel,
            from: from.trim().to_string(),
            text: filter_words(&clean, &self.blocked),
            utc_secs: if now_secs.is_finite() && now_secs > 0.0 { now_secs as u32 } else { 0 },
        };
        let q = &mut self.channels[channel as usize];
        q.push_back(msg.clone());
        while q.len() > self.history_per_channel {
            q.pop_front();
        }
        Ok(msg)
    }

    /// The newest `limit` messages of `channel`, oldest first.
    pub fn history(&self, channel: u8, limit: usize) -> Vec<Message> {
        match self.channels.get(channel as usize) {
            None => Vec::new(),
            Some(q) => q.iter().skip(q.len().saturating_sub(limit)).cloned().collect(),
        }
    }
}

/// Mask blocked words (whole words, case-insensitive) with `*` of equal length.
fn filter_words(text: &str, blocked: &[String]) -> String {
    if blocked.is_empty() {
        return text.to_string();
    }
    fn flush(word: &mut String, out: &mut String, blocked: &[String]) {
        if !word.is_empty() {
            let lower = word.to_lowercase();
            if blocked.iter().any(|b| *b == lower) {
                out.extend(std::iter::repeat('*').take(word.chars().count()));
            } else {
                out.push_str(word);
            }
            word.clear();
        }
    }
    let mut out = String::with_capacity(text.len());
    let mut word = String::new();
    for c in text.chars() {
        if c.is_alphanumeric() || c == '_' {
            word.push(c);
        } else {
            flush(&mut word, &mut out, blocked);
            out.push(c);
        }
    }
    flush(&mut word, &mut out, blocked);
    out
}

/// Strip control characters, turn whitespace runs into one space, trim.
pub fn sanitize(text: &str) -> String {
    let mapped: String = text
        .chars()
        .filter_map(|c| {
            if c.is_whitespace() {
                Some(' ')
            } else if c.is_control() {
                None
            } else {
                Some(c)
            }
        })
        .collect();
    mapped.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// Band channel (1..=8) for an amateur-band frequency in Hz, else 0 (world).
pub fn channel_for_freq(freq_hz: f64) -> u8 {
    const BANDS: [(f64, f64, u8); 8] = [
        (1.8e6, 2.0e6, 1),
        (3.5e6, 4.0e6, 2),
        (7.0e6, 7.3e6, 3),
        (10.1e6, 10.15e6, 4),
        (14.0e6, 14.35e6, 5),
        (18.068e6, 18.168e6, 6),
        (21.0e6, 21.45e6, 7),
        (28.0e6, 29.7e6, 8),
    ];
    BANDS
        .iter()
        .find(|(lo, hi, _)| freq_hz >= *lo && freq_hz <= *hi)
        .map(|b| b.2)
        .unwrap_or(0)
}

pub fn channel_name(ch: u8) -> &'static str {
    match ch {
        0 => "World",
        1 => "160 m",
        2 => "80 m",
        3 => "40 m",
        4 => "30 m",
        5 => "20 m",
        6 => "17 m",
        7 => "15 m",
        8 => "10 m",
        9 => "Net Control",
        _ => "Unknown",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn errors() {
        let mut r = ChatRooms::new(10);
        assert_eq!(r.post("A", 10, "hi", 0.0), Err(ChatError::BadChannel));
        assert_eq!(r.post("A", 0, " \t\n ", 0.0), Err(ChatError::Empty));
        assert_eq!(r.post("A", 0, &"x".repeat(201), 0.0), Err(ChatError::TooLong));
        assert!(r.post("A", 0, &"x".repeat(200), 0.0).is_ok());
        r.mute("B", 100.0);
        assert_eq!(r.post("b", 0, "hi", 1.0), Err(ChatError::Muted));
    }

    #[test]
    fn whitespace_and_control() {
        assert_eq!(sanitize("  a \t b\n\nc  "), "a b c");
        assert_eq!(sanitize("he\u{7}l\u{0}lo"), "hello");
        let mut r = ChatRooms::new(10);
        let m = r.post("A", 0, "  hi   there\u{1b} ", 0.0).unwrap();
        assert_eq!(m.text, "hi there");
    }

    #[test]
    fn rate_limit_refills() {
        let mut r = ChatRooms::new(50);
        for i in 0..3 {
            assert!(r.post("A", 0, &format!("m{i}"), 0.0).is_ok());
        }
        assert_eq!(r.post("A", 0, "m3", 0.0), Err(ChatError::RateLimited));
        assert_eq!(r.post("A", 0, "m3", 1.0), Err(ChatError::RateLimited));
        assert!(r.post("A", 0, "m3", 2.1).is_ok());
        // other senders are independent
        assert!(r.post("B", 0, "x", 2.1).is_ok());
    }

    #[test]
    fn repeat_spam() {
        let mut r = ChatRooms::new(10);
        assert!(r.post("A", 0, "same", 0.0).is_ok());
        assert!(r.post("A", 0, "same", 10.0).is_ok());
        assert_eq!(r.post("A", 0, "same", 20.0), Err(ChatError::Spam));
        assert!(r.post("A", 0, "different", 30.0).is_ok());
        assert!(r.post("A", 0, "same", 40.0).is_ok());
    }

    #[test]
    fn word_filter() {
        let mut r = ChatRooms::new(10);
        r.set_blocked_words(vec!["ASS".into(), "bad".into()]);
        let m = r.post("A", 0, "class Ass bad, BAD! badly", 0.0).unwrap();
        assert_eq!(m.text, "class *** ***, ***! badly");
        assert_eq!(m.text.len(), "class Ass bad, BAD! badly".len());
    }

    #[test]
    fn history_trim_and_order() {
        let mut r = ChatRooms::new(3);
        for i in 0..5 {
            r.post("A", 2, &format!("m{i}"), i as f64 * 10.0).unwrap();
        }
        let h = r.history(2, 10);
        let texts: Vec<_> = h.iter().map(|m| m.text.as_str()).collect();
        assert_eq!(texts, ["m2", "m3", "m4"]);
        let h2 = r.history(2, 2);
        assert_eq!(h2[0].text, "m3");
        assert!(r.history(0, 5).is_empty());
        assert!(r.history(99, 5).is_empty());
    }

    #[test]
    fn freq_channels() {
        assert_eq!(channel_for_freq(7.074e6), 3);
        assert_eq!(channel_for_freq(14.074e6), 5);
        assert_eq!(channel_for_freq(1.0e6), 0);
        assert_eq!(channel_for_freq(100.0e6), 0);
        assert_eq!(channel_name(3), "40 m");
        assert_eq!(channel_name(0), "World");
        assert_eq!(channel_name(9), "Net Control");
    }

    #[test]
    fn mute_expiry() {
        let mut r = ChatRooms::new(10);
        r.mute("K1ABC", 50.0);
        assert!(r.is_muted("k1abc", 10.0));
        assert_eq!(r.post("K1ABC", 0, "hi", 10.0), Err(ChatError::Muted));
        assert!(!r.is_muted("K1ABC", 60.0));
        assert!(r.post("K1ABC", 0, "hi", 60.0).is_ok());
    }
}
