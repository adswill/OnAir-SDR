// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The server's `/relay` WebSocket: transmit samples out, other players' samples in.
//! Binary chunk: `u32 seq | f32 scale | int8 I,Q`, little endian; a sample is `int8 * scale`
//! with full scale 1.0. From the server it is preceded by `u32 id`.

use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use onair_skywave::cplx::C;
use serde_json::{json, Value};
use tungstenite::client::IntoClientRequest;
use tungstenite::stream::MaybeTlsStream;
use tungstenite::{HandshakeError, Message, WebSocket};

/// A link that lasted this long starts the retry backoff afresh.
const STABLE: Duration = Duration::from_secs(60);
/// A step of the wall clock this large between two turns of the loop: the computer slept.
const JUMP: Duration = Duration::from_secs(30);

/// For the TCP connect, and for each read and write of the upgrade.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);

/// Why there is no link: a code for programs and a sentence for people.
#[derive(Clone, Debug, PartialEq)]
pub struct Refusal {
    pub code: &'static str,
    pub reason: &'static str,
}

const UNREACHABLE: Refusal = Refusal { code: "server-unreachable", reason: "The server cannot be reached; trying again." };

/// What the server's answer to a refused upgrade means.
fn refusal(status: u16, body: &str) -> Refusal {
    let (code, reason) = match status {
        429 => ("too-many-connections", "Too many connections from your network; close another copy. Trying again."),
        403 => ("banned", "The server has banned this address for a while; trying again later."),
        503 if body.contains("budget") => ("full", "The server has used up this month's budget; it is back next month."),
        503 if body.contains("Room full") => ("full", "The server is full; trying again."),
        503 => ("full", "The server is full or switched off; trying again."),
        _ => return UNREACHABLE,
    };
    Refusal { code, reason }
}

/// The upgraded socket, or why there is none.
fn open(url: &str) -> Result<WebSocket<MaybeTlsStream<TcpStream>>, Refusal> {
    let request = url.into_client_request().map_err(|_| UNREACHABLE)?;
    let uri = request.uri();
    let host = uri.host().ok_or(UNREACHABLE)?.trim_matches(['[', ']']);
    let port = uri.port_u16().unwrap_or(if uri.scheme_str() == Some("wss") { 443 } else { 80 });
    let addresses = (host, port).to_socket_addrs().map_err(|_| UNREACHABLE)?;
    let stream = addresses.into_iter().find_map(|a| TcpStream::connect_timeout(&a, CONNECT_TIMEOUT).ok()).ok_or(UNREACHABLE)?;
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(CONNECT_TIMEOUT));
    let _ = stream.set_write_timeout(Some(CONNECT_TIMEOUT));
    match tungstenite::client_tls(request, stream) {
        Ok((ws, _)) => Ok(ws),
        Err(HandshakeError::Failure(tungstenite::Error::Http(answer))) => {
            let body = answer.body().as_deref().map(String::from_utf8_lossy).unwrap_or_default();
            Err(refusal(answer.status().as_u16(), &body))
        }
        Err(_) => Err(UNREACHABLE),
    }
}

/// How a silently dead link is noticed.
#[derive(Clone, Copy)]
struct Timing {
    ping_every: Duration,
    /// Nothing at all from the server for this long (a pong counts): drop the link.
    dead_after: Duration,
}

const TIMING: Timing = Timing { ping_every: Duration::from_secs(20), dead_after: Duration::from_secs(65) };

fn jumped(before: SystemTime, now: SystemTime) -> bool {
    now.duration_since(before).is_ok_and(|d| d > JUMP)
}

pub fn encode_chunk(seq: u32, samples: &[C]) -> Vec<u8> {
    let peak = samples.iter().fold(0.0f64, |m, c| m.max(c.re.abs()).max(c.im.abs()));
    let scale = if peak > 0.0 { peak / 127.0 } else { 1.0 / 127.0 };
    let mut out = Vec::with_capacity(8 + samples.len() * 2);
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&(scale as f32).to_le_bytes());
    for c in samples {
        out.push((c.re / scale).round().clamp(-127.0, 127.0) as i8 as u8);
        out.push((c.im / scale).round().clamp(-127.0, 127.0) as i8 as u8);
    }
    out
}

/// A chunk from the server: transmission id, `seq` and samples.
pub fn decode_from_server(b: &[u8]) -> Option<(u32, u32, Vec<C>)> {
    if b.len() < 12 {
        return None;
    }
    let id = u32::from_le_bytes(b[..4].try_into().ok()?);
    let seq = u32::from_le_bytes(b[4..8].try_into().ok()?);
    let scale = f64::from(f32::from_le_bytes(b[8..12].try_into().ok()?));
    if !scale.is_finite() || !(0.0..=1.0).contains(&scale) {
        return None;
    }
    let v = |x: u8| f64::from(x as i8) * scale;
    Some((id, seq, b[12..].chunks_exact(2).map(|p| C::new(v(p[0]), v(p[1]))).collect()))
}

pub enum Event {
    /// Joined: send `listen` and any running transmission again.
    Up,
    Down,
    /// A try to connect failed; the next one follows.
    Refused(Refusal),
    Json(Value),
    Samples(u32, u32, Vec<C>),
}

pub enum Out {
    Json(Value),
    Chunk(Vec<u8>),
}

/// A running link; dropping it closes it.
pub struct Relay {
    out: Sender<Out>,
    events: Receiver<Event>,
    stop: Arc<AtomicBool>,
}

impl Relay {
    /// `url` is the `/relay` address. It reconnects until dropped.
    pub fn start(url: String, token: String) -> Relay {
        Relay::start_with(url, token, TIMING)
    }

    fn start_with(url: String, token: String, timing: Timing) -> Relay {
        let (out, out_rx) = mpsc::channel();
        let (ev_tx, events) = mpsc::sync_channel(512);
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        thread::spawn(move || {
            let mut wait = 1;
            while !flag.load(Ordering::Relaxed) {
                match open(&url) {
                    Ok(ws) => {
                        let up = Instant::now();
                        session(ws, &token, &out_rx, &ev_tx, &flag, timing);
                        let _ = ev_tx.send(Event::Down);
                        if up.elapsed() >= STABLE {
                            wait = 1;
                        }
                    }
                    Err(why) => {
                        let _ = ev_tx.send(Event::Refused(why));
                    }
                }
                for _ in 0..wait * 10 {
                    if flag.load(Ordering::Relaxed) {
                        return;
                    }
                    thread::sleep(Duration::from_millis(100));
                    // What was queued while down is stale.
                    while out_rx.try_recv().is_ok() {}
                }
                wait = (wait * 2).min(30);
            }
        });
        Relay { out, events, stop }
    }

    pub fn send(&self, o: Out) {
        let _ = self.out.send(o);
    }

    pub fn poll(&self) -> impl Iterator<Item = Event> + '_ {
        self.events.try_iter()
    }
}

impl Drop for Relay {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

fn session(
    mut ws: WebSocket<MaybeTlsStream<TcpStream>>,
    token: &str,
    out: &Receiver<Out>,
    events: &mpsc::SyncSender<Event>,
    stop: &AtomicBool,
    timing: Timing,
) {
    let timeout = Some(Duration::from_millis(5));
    let socket = match ws.get_ref() {
        MaybeTlsStream::Plain(s) => Some(s),
        MaybeTlsStream::Rustls(s) => Some(&s.sock),
        _ => None,
    };
    if let Some(s) = socket {
        let _ = s.set_read_timeout(timeout);
        // A dead link must not block a send for ever.
        let _ = s.set_write_timeout(Some(timing.ping_every));
    }
    if ws.send(Message::Text(json!({"type": "join", "token": token}).to_string())).is_err() || events.send(Event::Up).is_err() {
        return;
    }
    // A protocol ping frame costs the server nothing and keeps the connection from timing out.
    let (mut pinged, mut heard, mut wall) = (Instant::now(), Instant::now(), SystemTime::now());
    while !stop.load(Ordering::Relaxed) {
        let now = SystemTime::now();
        if jumped(wall, now) || heard.elapsed() >= timing.dead_after {
            return;
        }
        wall = now;
        if pinged.elapsed() >= timing.ping_every {
            pinged = Instant::now();
            if ws.send(Message::Ping(Vec::new())).is_err() {
                return;
            }
        }
        loop {
            let m = match out.try_recv() {
                Ok(Out::Json(v)) => Message::Text(v.to_string()),
                Ok(Out::Chunk(b)) => Message::Binary(b),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return,
            };
            if ws.send(m).is_err() {
                return;
            }
        }
        let read = ws.read();
        if read.is_ok() {
            heard = Instant::now();
        }
        let ev = match read {
            Ok(Message::Text(t)) => serde_json::from_str(&t).ok().map(Event::Json),
            Ok(Message::Binary(b)) => decode_from_server(&b).map(|(id, seq, s)| Event::Samples(id, seq, s)),
            Ok(Message::Close(_)) => return,
            Ok(_) => None,
            Err(tungstenite::Error::Io(e)) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => None,
            Err(_) => return,
        };
        if let Some(ev) = ev {
            if events.send(ev).is_err() {
                return;
            }
        }
    }
    let _ = ws.close(None);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    const FAST: Timing = Timing { ping_every: Duration::from_millis(50), dead_after: Duration::from_millis(400) };

    /// A WebSocket server on loopback. A mute one never reads, so it answers no ping.
    fn fake(mute: bool) -> String {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("ws://{}/relay", l.local_addr().unwrap());
        thread::spawn(move || {
            let mut kept = Vec::new();
            for s in l.incoming().flatten() {
                let mut ws = tungstenite::accept(s).unwrap();
                if mute {
                    kept.push(ws);
                } else {
                    thread::spawn(move || while ws.read().is_ok() {});
                }
            }
        });
        url
    }

    fn ups_and_downs(r: &Relay, time: Duration) -> (usize, usize) {
        let (end, mut n) = (Instant::now() + time, (0, 0));
        while Instant::now() < end {
            for e in r.poll() {
                match e {
                    Event::Up => n.0 += 1,
                    Event::Down => n.1 += 1,
                    _ => {}
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
        n
    }

    #[test]
    fn a_silent_link_is_dropped_and_joined_again() {
        let r = Relay::start_with(fake(true), String::new(), FAST);
        let (up, down) = ups_and_downs(&r, Duration::from_millis(2500));
        assert!(up >= 2 && down >= 1, "up {up}, down {down}");
    }

    #[test]
    fn pongs_keep_a_quiet_link_up() {
        let r = Relay::start_with(fake(false), String::new(), FAST);
        assert_eq!(ups_and_downs(&r, Duration::from_millis(1500)), (1, 0));
    }

    #[test]
    fn a_refused_upgrade_has_a_reason() {
        for (status, code) in [(429, "too-many-connections"), (403, "banned"), (503, "full"), (500, "server-unreachable")] {
            assert_eq!(refusal(status, "").code, code);
        }
        assert!(refusal(503, "This month's budget is used up.").reason.contains("budget"));
    }

    #[test]
    fn a_wall_clock_jump_is_a_drop() {
        let t = SystemTime::now();
        assert!(jumped(t, t + Duration::from_secs(120)));
        assert!(!jumped(t, t + Duration::from_secs(2)));
        // A clock set back is not a sleep.
        assert!(!jumped(t, t - Duration::from_secs(120)));
    }

    #[test]
    fn chunks_round_trip_with_the_id_in_front() {
        let s = vec![C::new(0.5, -0.25), C::new(0.0, 0.1)];
        let mut b = 9u32.to_le_bytes().to_vec();
        b.extend(encode_chunk(3, &s));
        let (id, seq, got) = decode_from_server(&b).unwrap();
        assert_eq!((id, seq), (9, 3));
        assert!(got.iter().zip(&s).all(|(a, b)| (a.re - b.re).abs() < 0.005 && (a.im - b.im).abs() < 0.005));
        assert!(decode_from_server(&b[..8]).is_none());
        // 50 ms at the fastest rate stays inside the server's 64 KiB.
        assert!(encode_chunk(0, &vec![C::ZERO; 31_250]).len() <= 65_536);
    }
}
