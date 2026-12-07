// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Station bookmarks and a friends (callsign) list, with a plain-text save format.
//!
//! - [`Bookmark`] and [`Friend`] are plain records with public fields.
//! - [`Book`] owns both lists and keeps them sorted at all times: bookmarks by
//!   frequency (ties keep insertion order), friends by callsign.
//! - `Book::new()`, `add_bookmark(bm)` (replaces a bookmark with the same name),
//!   `remove_bookmark(name) -> bool`, `bookmarks() -> &[Bookmark]`,
//!   `nearest(freq_hz, within_hz) -> Option<&Bookmark>` (closest bookmark whose
//!   distance is `<= within_hz`; ties go to the lower frequency).
//! - `add_friend(call, note) -> bool` (false when the callsign is invalid, otherwise
//!   replaces the note of an existing friend), `remove_friend(call) -> bool`,
//!   `friends() -> &[Friend]`, `is_friend(call) -> bool`.
//! - `normalize_call(call) -> Option<String>`: trims, upper-cases, and checks a
//!   callsign is 3 to 10 characters of ASCII letters, digits or `/`.
//! - `to_text(&self) -> String` and `from_text(&str) -> Book`: one record per line,
//!   `B\tname\tfreq_hz\tmode\tnote` and `F\tcall\tnote`. Backslash, tab, newline
//!   and carriage return inside a field are written as `\\`, `\t`, `\n`, `\r`.
//!   `from_text` ignores blank lines and any line it cannot parse (wrong field
//!   count, unparsable or non-finite frequency, empty bookmark name, invalid
//!   callsign). A later record with the same name or callsign replaces an earlier one.

use std::cmp::Ordering;

/// A named station frequency.
#[derive(Debug, Clone, PartialEq)]
pub struct Bookmark {
    pub name: String,
    pub freq_hz: f64,
    pub mode: String,
    pub note: String,
}

/// A friend's callsign with a free-text note.
#[derive(Debug, Clone, PartialEq)]
pub struct Friend {
    pub call: String,
    pub note: String,
}

/// Bookmarks and friends. Storage is always sorted (see module docs).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Book {
    bookmarks: Vec<Bookmark>,
    friends: Vec<Friend>,
}

/// Trims and upper-cases a callsign; `None` if it is not 3 to 10 characters of
/// ASCII letters, digits or `/`.
pub fn normalize_call(call: &str) -> Option<String> {
    let up = call.trim().to_ascii_uppercase();
    let n = up.chars().count();
    if !(3..=10).contains(&n) {
        return None;
    }
    if up.chars().all(|c| c.is_ascii_alphanumeric() || c == '/') {
        Some(up)
    } else {
        None
    }
}

impl Book {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a bookmark, replacing any existing bookmark with the same name.
    pub fn add_bookmark(&mut self, bm: Bookmark) {
        self.remove_bookmark(&bm.name);
        let f = bm.freq_hz;
        let pos = self
            .bookmarks
            .partition_point(|b| b.freq_hz.total_cmp(&f) != Ordering::Greater);
        self.bookmarks.insert(pos, bm);
    }

    /// Removes the bookmark with exactly this name. Returns whether one was removed.
    pub fn remove_bookmark(&mut self, name: &str) -> bool {
        match self.bookmarks.iter().position(|b| b.name == name) {
            Some(i) => {
                self.bookmarks.remove(i);
                true
            }
            None => false,
        }
    }

    /// All bookmarks, sorted by frequency.
    pub fn bookmarks(&self) -> &[Bookmark] {
        &self.bookmarks
    }

    /// The bookmark closest to `freq_hz` whose distance is at most `within_hz`.
    pub fn nearest(&self, freq_hz: f64, within_hz: f64) -> Option<&Bookmark> {
        let mut best: Option<(&Bookmark, f64)> = None;
        for b in &self.bookmarks {
            let d = (b.freq_hz - freq_hz).abs();
            if !(d <= within_hz) {
                continue;
            }
            match best {
                Some((_, bd)) if bd <= d => {}
                _ => best = Some((b, d)),
            }
        }
        best.map(|(b, _)| b)
    }

    /// Adds a friend, or replaces the note of an existing one. Returns false if
    /// the callsign is invalid.
    pub fn add_friend(&mut self, call: &str, note: &str) -> bool {
        let Some(call) = normalize_call(call) else {
            return false;
        };
        match self
            .friends
            .binary_search_by(|f| f.call.as_str().cmp(call.as_str()))
        {
            Ok(i) => self.friends[i].note = note.to_string(),
            Err(i) => self.friends.insert(
                i,
                Friend {
                    call,
                    note: note.to_string(),
                },
            ),
        }
        true
    }

    /// Removes a friend. Returns whether one was removed.
    pub fn remove_friend(&mut self, call: &str) -> bool {
        let Some(call) = normalize_call(call) else {
            return false;
        };
        match self
            .friends
            .binary_search_by(|f| f.call.as_str().cmp(call.as_str()))
        {
            Ok(i) => {
                self.friends.remove(i);
                true
            }
            Err(_) => false,
        }
    }

    /// All friends, sorted by callsign.
    pub fn friends(&self) -> &[Friend] {
        &self.friends
    }

    /// Whether the callsign (normalized first) is in the friends list.
    pub fn is_friend(&self, call: &str) -> bool {
        match normalize_call(call) {
            Some(c) => self
                .friends
                .binary_search_by(|f| f.call.as_str().cmp(c.as_str()))
                .is_ok(),
            None => false,
        }
    }

    /// Serializes to the line format described in the module docs.
    pub fn to_text(&self) -> String {
        let mut out = String::new();
        for b in &self.bookmarks {
            out.push_str(&format!(
                "B\t{}\t{}\t{}\t{}\n",
                escape(&b.name),
                b.freq_hz,
                escape(&b.mode),
                escape(&b.note)
            ));
        }
        for f in &self.friends {
            out.push_str(&format!("F\t{}\t{}\n", escape(&f.call), escape(&f.note)));
        }
        out
    }

    /// Parses the line format, ignoring lines it cannot read.
    pub fn from_text(text: &str) -> Book {
        let mut book = Book::new();
        for line in text.lines() {
            let fields: Vec<&str> = line.split('\t').collect();
            match fields.as_slice() {
                ["B", name, freq, mode, note] => {
                    let name = unescape(name);
                    let Ok(freq_hz) = freq.parse::<f64>() else {
                        continue;
                    };
                    if name.is_empty() || !freq_hz.is_finite() {
                        continue;
                    }
                    book.add_bookmark(Bookmark {
                        name,
                        freq_hz,
                        mode: unescape(mode),
                        note: unescape(note),
                    });
                }
                ["F", call, note] => {
                    book.add_friend(&unescape(call), &unescape(note));
                }
                _ => {}
            }
        }
        book
    }
}

fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\t' => out.push_str("\\t"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            _ => out.push(c),
        }
    }
    out
}

fn unescape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        match chars.peek() {
            Some('t') => {
                chars.next();
                out.push('\t');
            }
            Some('n') => {
                chars.next();
                out.push('\n');
            }
            Some('r') => {
                chars.next();
                out.push('\r');
            }
            Some('\\') => {
                chars.next();
                out.push('\\');
            }
            _ => out.push('\\'),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bm(name: &str, freq_hz: f64) -> Bookmark {
        Bookmark {
            name: name.to_string(),
            freq_hz,
            mode: "AM".to_string(),
            note: String::new(),
        }
    }

    #[test]
    fn add_replaces_same_name() {
        let mut b = Book::new();
        b.add_bookmark(bm("BBC", 6_000_000.0));
        b.add_bookmark(Bookmark {
            name: "BBC".to_string(),
            freq_hz: 9_500_000.0,
            mode: "USB".to_string(),
            note: "moved".to_string(),
        });
        assert_eq!(b.bookmarks().len(), 1);
        assert_eq!(b.bookmarks()[0].freq_hz, 9_500_000.0);
        assert_eq!(b.bookmarks()[0].mode, "USB");
        assert_eq!(b.bookmarks()[0].note, "moved");
    }

    #[test]
    fn remove_bookmark_reports_result() {
        let mut b = Book::new();
        b.add_bookmark(bm("A", 1.0e6));
        assert!(b.remove_bookmark("A"));
        assert!(!b.remove_bookmark("A"));
        assert!(b.bookmarks().is_empty());
    }

    #[test]
    fn bookmarks_sorted_by_frequency() {
        let mut b = Book::new();
        b.add_bookmark(bm("c", 15_000_000.0));
        b.add_bookmark(bm("a", 5_000_000.0));
        b.add_bookmark(bm("b", 9_000_000.0));
        let freqs: Vec<f64> = b.bookmarks().iter().map(|x| x.freq_hz).collect();
        assert_eq!(freqs, vec![5_000_000.0, 9_000_000.0, 15_000_000.0]);
    }

    #[test]
    fn nearest_within_and_outside_tolerance() {
        let mut b = Book::new();
        b.add_bookmark(bm("40m", 7_000_000.0));
        b.add_bookmark(bm("41m-alt", 7_100_000.0));
        // 10 kHz from 40m, within 20 kHz.
        assert_eq!(b.nearest(7_010_000.0, 20_000.0).unwrap().name, "40m");
        // 50 kHz from both, outside 20 kHz.
        assert!(b.nearest(7_050_000.0, 20_000.0).is_none());
        // 40 kHz from 7.1 MHz, 60 kHz from 7.0 MHz: the closer one wins.
        assert_eq!(b.nearest(7_060_000.0, 100_000.0).unwrap().name, "41m-alt");
        // Exact tolerance boundary is inclusive.
        assert_eq!(b.nearest(6_990_000.0, 10_000.0).unwrap().name, "40m");
    }

    #[test]
    fn friend_validation_and_normalization() {
        let mut b = Book::new();
        assert!(b.add_friend("  g4abc ", "UK"));
        assert_eq!(b.friends()[0].call, "G4ABC");
        assert!(b.is_friend("g4abc"));
        assert!(b.add_friend("k1/p", "portable"));
        assert!(b.add_friend("ABCDEFGHIJ", "ten chars"));
        assert!(!b.add_friend("ab", "too short"));
        assert!(!b.add_friend("ABCDEFGHIJK", "eleven chars"));
        assert!(!b.add_friend("AB-CD", "hyphen"));
        assert!(!b.add_friend("AB CD", "space"));
        assert!(!b.add_friend("ÄBC1", "non-ascii"));
        assert!(!b.add_friend("", "empty"));
        assert_eq!(b.friends().len(), 3);
        assert!(!b.is_friend("bad-call"));
        assert!(b.remove_friend("G4ABC"));
        assert!(!b.remove_friend("G4ABC"));
        assert!(!b.is_friend("G4ABC"));
    }

    #[test]
    fn add_friend_replaces_note() {
        let mut b = Book::new();
        b.add_friend("W1AW", "old");
        b.add_friend("w1aw", "new");
        assert_eq!(b.friends().len(), 1);
        assert_eq!(b.friends()[0].note, "new");
    }

    #[test]
    fn round_trip_awkward_characters() {
        let mut b = Book::new();
        b.add_bookmark(Bookmark {
            name: "tab\there\nnew\\line\rcr".to_string(),
            freq_hz: 7_074_000.5,
            mode: "USB\t".to_string(),
            note: "a\\tb \\ \n\n end\\".to_string(),
        });
        b.add_friend("w1aw", "tricky\tnote\\\nx");
        let text = b.to_text();
        assert_eq!(text.lines().count(), 2);
        assert_eq!(Book::from_text(&text), b);
    }

    #[test]
    fn garbage_lines_ignored() {
        let text = [
            "garbage",
            "B\tonly two",
            "B\tOK\t14000000\tCW\tgood",
            "B\tBAD\tnot-a-number\tAM\tx",
            "B\t\t7000000\tAM\tempty name",
            "B\tINF\tinf\tAM\tx",
            "F\tbad call\tx",
            "F\tg4abc\tfriend",
            "F\tg4abc",
            "",
            "\t\t\t",
            "B\tOK\t15000000\tUSB\treplaced",
        ]
        .join("\n");
        let b = Book::from_text(&text);
        assert_eq!(b.bookmarks().len(), 1);
        assert_eq!(b.bookmarks()[0].name, "OK");
        assert_eq!(b.bookmarks()[0].freq_hz, 15_000_000.0);
        assert_eq!(b.bookmarks()[0].note, "replaced");
        assert_eq!(b.friends().len(), 1);
        assert_eq!(b.friends()[0].call, "G4ABC");
        assert_eq!(b.friends()[0].note, "friend");
    }
}
