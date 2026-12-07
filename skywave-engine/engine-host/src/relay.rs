// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The server's `/relay` WebSocket: transmit samples out, other players' samples in.
//! Binary chunk: `u32 seq | f32 scale | int8 I,Q`, little endian; a sample is `int8 * scale`
//! with full scale 1.0. From the server it is preceded by `u32 id`.

use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use onair_skywave::cplx::C;
use serde_json::{json, Value};
use tungstenite::stream::MaybeTlsStream;
use tungstenite::{Message, WebSocket};

const PING_EVERY: Duration = Duration::from_secs(60);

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
        let (out, out_rx) = mpsc::channel();
        let (ev_tx, events) = mpsc::sync_channel(512);
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        thread::spawn(move || {
            let mut wait = 1;
            while !flag.load(Ordering::Relaxed) {
                if let Ok((ws, _)) = tungstenite::connect(url.as_str()) {
                    let up = Instant::now();
                    session(ws, &token, &out_rx, &ev_tx, &flag);
                    let _ = ev_tx.send(Event::Down);
                    if up.elapsed() >= PING_EVERY {
                        wait = 1;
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
) {
    let timeout = Some(Duration::from_millis(5));
    let _ = match ws.get_ref() {
        MaybeTlsStream::Plain(s) => s.set_read_timeout(timeout),
        MaybeTlsStream::Rustls(s) => s.sock.set_read_timeout(timeout),
        _ => Ok(()),
    };
    if ws.send(Message::Text(json!({"type": "join", "token": token}).to_string())).is_err() || events.send(Event::Up).is_err() {
        return;
    }
    // A protocol ping frame costs the server nothing and keeps the connection from timing out.
    let mut pinged = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        if pinged.elapsed() >= PING_EVERY {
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
        let ev = match ws.read() {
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
