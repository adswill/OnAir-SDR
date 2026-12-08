// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The guest token for a callsign, and why there is none. The user never signs in; no text here
//! may ask for it.

use std::time::Duration;

use serde_json::{json, Value};

use crate::net::state::http_base;

/// Why transmitting is not possible; `status` carries it as `reasonCode` and `reason`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Why {
    CallsignTaken,
    CallsignInvalid,
    RateLimited,
    Unreachable,
    ServerError,
    GuestsOff,
    TokenRejected,
    Banned,
}

impl Why {
    pub fn code(self) -> &'static str {
        match self {
            Why::CallsignTaken => "callsign-taken",
            Why::CallsignInvalid => "callsign-invalid",
            Why::RateLimited => "rate-limited",
            Why::Unreachable => "server-unreachable",
            Why::ServerError => "server-error",
            Why::GuestsOff => "guests-off",
            Why::TokenRejected => "token-rejected",
            Why::Banned => "banned",
        }
    }

    pub fn text(self) -> &'static str {
        match self {
            Why::CallsignTaken => "This callsign is already in use. Listening only.",
            Why::CallsignInvalid => "Callsign: 3 to 10 letters and digits",
            Why::RateLimited => "Too many new callsigns from this address; trying again later. Listening only.",
            Why::Unreachable => "Cannot reach the server; trying again.",
            Why::ServerError => "The server had an error; trying again.",
            Why::GuestsOff => "The server is not accepting guests. Listening only.",
            Why::TokenRejected => "The server did not accept this device. Listening only.",
            Why::Banned => "This callsign is banned. Listening only.",
        }
    }

    /// Worth asking again when the link comes up. The others stay as they are until the callsign
    /// changes, and asking would only use up the server's allowance.
    pub fn may_pass(self) -> bool {
        matches!(self, Why::Unreachable | Why::ServerError | Why::GuestsOff | Why::RateLimited)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Failure {
    pub why: Why,
    /// How long the server wants to be left alone (429).
    pub wait: Option<Duration>,
}

impl From<Why> for Failure {
    fn from(why: Why) -> Failure {
        Failure { why, wait: None }
    }
}

const RATE_WAIT: Duration = Duration::from_secs(3600);

/// Wait before try number `tries + 1` of a passing failure: 2 s doubling to 60 s.
pub fn backoff(tries: u32) -> Duration {
    Duration::from_secs((2u64 << tries.min(5)).min(60))
}

/// The server's rule for a guest callsign.
pub fn valid_call(call: &str) -> bool {
    (3..=10).contains(&call.len()) && call.bytes().all(|b| b.is_ascii_alphanumeric()) && call.bytes().any(|b| b.is_ascii_alphabetic())
}

fn refusal(status: u16, retry_after: Option<&str>) -> Failure {
    let why = match status {
        400 => Why::CallsignInvalid,
        403 | 404 | 405 => Why::GuestsOff,
        409 => Why::CallsignTaken,
        429 => {
            let secs = retry_after.and_then(|v| v.trim().parse::<u64>().ok());
            let wait = secs.map_or(RATE_WAIT, |s| Duration::from_secs(s.clamp(1, 86_400)));
            return Failure { why: Why::RateLimited, wait: Some(wait) };
        }
        _ => Why::ServerError,
    };
    why.into()
}

/// `POST /auth/guest`.
pub fn guest_token(url: &str, call: &str, key: Option<&str>) -> Result<String, Failure> {
    if !valid_call(call) {
        return Err(Why::CallsignInvalid.into());
    }
    let base = http_base(url).ok_or(Why::Unreachable)?;
    let mut body = json!({ "callsign": call });
    if let Some(key) = key {
        body["deviceKey"] = key.into();
    }
    let res = ureq::post(&format!("{base}/auth/guest"))
        .timeout(Duration::from_secs(5))
        .set("Content-Type", "application/json")
        .send_string(&body.to_string());
    let res = match res {
        Ok(res) => res,
        Err(ureq::Error::Status(code, res)) => return Err(refusal(code, res.header("Retry-After"))),
        Err(_) => return Err(Why::Unreachable.into()),
    };
    let v: Option<Value> = res.into_string().ok().and_then(|t| serde_json::from_str(&t).ok());
    v.and_then(|v| v["token"].as_str().filter(|t| !t.is_empty()).map(str::to_string)).ok_or_else(|| Why::ServerError.into())
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use std::io::{BufRead, BufReader, Read, Write};
    use std::net::{TcpListener, TcpStream};

    /// Read one request (all of it: closing with unread bytes can lose the answer), answer it,
    /// and give back the request body.
    pub fn answer(mut s: TcpStream, status: u16, headers: &str, body: &str) -> String {
        let mut r = BufReader::new(&s);
        let (mut line, mut len) = (String::new(), 0);
        while line != "\r\n" {
            line.clear();
            assert!(r.read_line(&mut line).unwrap() > 0, "request ended early");
            if let Some((k, v)) = line.split_once(':') {
                if k.eq_ignore_ascii_case("content-length") {
                    len = v.trim().parse().unwrap();
                }
            }
        }
        let mut got = vec![0; len];
        r.read_exact(&mut got).unwrap();
        write!(s, "HTTP/1.1 {status} X\r\n{headers}Content-Length: {}\r\nConnection: close\r\n\r\n{body}", body.len()).unwrap();
        String::from_utf8(got).unwrap()
    }

    fn ask(status: u16, headers: &'static str, body: &'static str) -> (Result<String, Failure>, String) {
        let srv = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("ws://{}/ws", srv.local_addr().unwrap());
        let t = std::thread::spawn(move || answer(srv.accept().unwrap().0, status, headers, body));
        let r = guest_token(&url, "T1AAA", Some("abc"));
        (r, t.join().unwrap())
    }

    #[test]
    fn the_guest_sign_in_sends_the_device_key() {
        let (r, sent) = ask(200, "", "{\"token\":\"t\"}");
        assert_eq!(r, Ok("t".to_string()));
        assert!(sent.contains("\"deviceKey\":\"abc\""));
    }

    #[test]
    fn every_refusal_has_a_reason() {
        for (status, why) in [(400, Why::CallsignInvalid), (404, Why::GuestsOff), (409, Why::CallsignTaken), (500, Why::ServerError), (503, Why::ServerError)] {
            assert_eq!(ask(status, "", "").0, Err(why.into()), "{status}");
        }
        assert_eq!(ask(200, "", "{}").0, Err(Why::ServerError.into()));
        let gone = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
        assert_eq!(guest_token(&format!("ws://{gone}/ws"), "T1AAA", None), Err(Why::Unreachable.into()));
    }

    #[test]
    fn a_429_waits_as_long_as_the_server_says() {
        assert_eq!(ask(429, "Retry-After: 90\r\n", "").0.unwrap_err().wait, Some(Duration::from_secs(90)));
        assert_eq!(ask(429, "", "").0.unwrap_err().wait, Some(RATE_WAIT));
    }

    #[test]
    fn no_text_asks_the_user_to_sign_in() {
        use Why::*;
        for w in [CallsignTaken, CallsignInvalid, RateLimited, Unreachable, ServerError, GuestsOff, TokenRejected, Banned] {
            let t = w.text().to_lowercase().replace('-', " ");
            assert!(!t.contains("sign in") && !t.contains("log in"), "{}", w.text());
        }
    }

    #[test]
    fn the_callsign_is_checked_before_the_server_is_asked() {
        for ok in ["AB1", "N0ME", "LY2EN", "ABCDEFGHIJ"] {
            assert!(valid_call(ok), "{ok}");
        }
        // No server listens here: a request would say "unreachable".
        for bad in ["AB", "123", "LY2EN/P", "ABCDEFGHIJK", "A B1", ""] {
            assert_eq!(guest_token("ws://127.0.0.1:9/ws", bad, None), Err(Why::CallsignInvalid.into()), "{bad}");
        }
    }

    #[test]
    fn the_wait_doubles_from_2_to_60_seconds() {
        let got: Vec<u64> = (0..8).map(|n| backoff(n).as_secs()).collect();
        assert_eq!(got, [2, 4, 8, 16, 32, 60, 60, 60]);
    }
}
