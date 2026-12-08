// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Transmit input for other programs: raw interleaved float32 I,Q (little endian) at 48000 S/s
//! on a loopback port, no setup. One program at a time.

use std::io::{ErrorKind, Read};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::thread;
use std::time::{Duration, Instant};

use onair_skywave::cplx::C;

pub const PORT: u16 = 7355;
pub const RATE: f64 = 48_000.0;
const QUIET: Duration = Duration::from_secs(1);

/// Listen on 127.0.0.1 only. `sink` gets the samples, and `None` when the program disconnects or
/// goes quiet; it returns false to stop. Returns the port, or 0 if it is taken.
pub fn serve(port: u16, sink: impl FnMut(Option<Vec<C>>) -> bool + Send + 'static) -> u16 {
    let Ok(l) = TcpListener::bind((Ipv4Addr::LOCALHOST, port)) else { return 0 };
    let port = l.local_addr().map_or(0, |a| a.port());
    let mut sink = sink;
    thread::spawn(move || {
        for s in l.incoming().flatten() {
            if !take(s, &mut sink) {
                return;
            }
        }
    });
    port
}

fn take(mut s: TcpStream, sink: &mut impl FnMut(Option<Vec<C>>) -> bool) -> bool {
    if s.set_read_timeout(Some(QUIET)).is_err() {
        return true;
    }
    // 50 ms of samples.
    let mut buf = [0u8; 8 * 2400];
    let (mut held, mut due) = (0, Instant::now());
    loop {
        match s.read(&mut buf[held..]) {
            Ok(0) => break,
            Ok(n) => held += n,
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                if !sink(None) {
                    return false;
                }
                continue;
            }
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(_) => break,
        }
        let whole = held - held % 8;
        let value = |b: &[u8]| {
            let v = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
            if v.is_finite() { f64::from(v.clamp(-1.0, 1.0)) } else { 0.0 }
        };
        let samples: Vec<C> = buf[..whole].chunks_exact(8).map(|b| C { re: value(&b[..4]), im: value(&b[4..]) }).collect();
        buf.copy_within(whole..held, 0);
        held -= whole;
        if samples.is_empty() {
            continue;
        }
        // Never faster than real time: a program without a throttle is held back by TCP.
        let now = Instant::now();
        due = due.max(now.checked_sub(Duration::from_millis(200)).unwrap_or(now)) + Duration::from_secs_f64(samples.len() as f64 / RATE);
        if !sink(Some(samples)) {
            return false;
        }
        thread::sleep(due.saturating_duration_since(Instant::now()));
    }
    sink(None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::sync::mpsc;

    #[test]
    fn samples_arrive_and_quiet_and_disconnect_end_them() {
        let (tx, rx) = mpsc::channel();
        let port = serve(0, move |s| tx.send(s).is_ok());
        assert_ne!(port, 0);
        assert_eq!(serve(port, |_| true), 0, "taken");
        let mut p = TcpStream::connect(("127.0.0.1", port)).unwrap();
        let bytes: Vec<u8> = [0.5f32, -0.25, f32::NAN].iter().flat_map(|v| v.to_le_bytes()).collect();
        // A sample split over two writes.
        p.write_all(&bytes).unwrap();
        let wait = Duration::from_secs(3);
        let got = rx.recv_timeout(wait).unwrap().unwrap();
        assert_eq!((got.len(), got[0].re, got[0].im), (1, 0.5, -0.25));
        p.write_all(&0.75f32.to_le_bytes()).unwrap();
        assert_eq!(rx.recv_timeout(wait).unwrap().unwrap()[0].im, 0.75);
        assert!(rx.recv_timeout(wait).unwrap().is_none(), "quiet");
        drop(p);
        assert!(rx.recv_timeout(wait).unwrap().is_none(), "disconnected");
    }
}
