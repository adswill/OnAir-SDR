// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The rtl_tcp network format, which is public and simple:
//!
//! * On connect the server sends 12 bytes: the text "RTL0", then the tuner type
//!   and the number of gain steps, each as a 32-bit big-endian number.
//! * After that it streams unsigned 8-bit I/Q pairs forever.
//! * The client may send 5-byte commands at any time: one command byte and a
//!   32-bit big-endian number.

use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::render::{RenderConfig, Renderer};
use crate::solar::SimTime;
use crate::stations::Station;

pub const MAGIC: &[u8; 4] = b"RTL0";
/// Tuner type number we announce (the one SDR programs know best, R820T).
pub const TUNER_TYPE: u32 = 5;
pub const GAIN_STEPS: u32 = 29;
pub const DEFAULT_CENTER_HZ: u32 = 7_000_000;
pub const DEFAULT_RATE_HZ: u32 = 2_048_000;
pub const MIN_RATE_HZ: u32 = 100_000;
pub const MAX_RATE_HZ: u32 = 3_200_000;
/// Samples (I/Q pairs) per network write.
const BLOCK_SAMPLES: usize = 8192;

pub fn header() -> [u8; 12] {
    let mut h = [0u8; 12];
    h[0..4].copy_from_slice(MAGIC);
    h[4..8].copy_from_slice(&TUNER_TYPE.to_be_bytes());
    h[8..12].copy_from_slice(&GAIN_STEPS.to_be_bytes());
    h
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    SetFrequency(u32),
    SetSampleRate(u32),
    SetGainMode(u32),
    SetGain(u32),
    SetFrequencyCorrection(i32),
    SetIfGain(u32),
    SetTestMode(u32),
    SetAgcMode(u32),
    SetDirectSampling(u32),
    SetOffsetTuning(u32),
    /// Any other command number: accepted and ignored.
    Other(u8, u32),
}

pub fn parse_command(buf: &[u8; 5]) -> Command {
    let p = u32::from_be_bytes([buf[1], buf[2], buf[3], buf[4]]);
    match buf[0] {
        0x01 => Command::SetFrequency(p),
        0x02 => Command::SetSampleRate(p),
        0x03 => Command::SetGainMode(p),
        0x04 => Command::SetGain(p),
        0x05 => Command::SetFrequencyCorrection(p as i32),
        0x06 => Command::SetIfGain(p),
        0x07 => Command::SetTestMode(p),
        0x08 => Command::SetAgcMode(p),
        0x09 => Command::SetDirectSampling(p),
        0x0a => Command::SetOffsetTuning(p),
        c => Command::Other(c, p),
    }
}

/// Everything the server needs to know.
#[derive(Clone, Debug)]
pub struct ServerConfig {
    pub render: RenderConfig,
    pub stations: Vec<Station>,
    pub start_time: SimTime,
}

impl Default for ServerConfig {
    fn default() -> Self {
        ServerConfig {
            render: RenderConfig::default(),
            stations: crate::stations::default_stations(),
            start_time: SimTime::new(80, 12.0),
        }
    }
}

struct Shared {
    freq: AtomicU32,
    rate: AtomicU32,
    closed: AtomicBool,
}

/// Accept clients forever. Each client gets its own simulated receiver.
pub fn serve(listener: TcpListener, cfg: ServerConfig) -> io::Result<()> {
    let mut counter: u64 = 0;
    let never = Arc::new(AtomicBool::new(false));
    for stream in listener.incoming() {
        let stream = match stream {
            Ok(s) => s,
            Err(_) => continue,
        };
        counter += 1;
        let mut c = cfg.clone();
        c.render.seed = c.render.seed.wrapping_add(counter.wrapping_mul(0x9E37_79B9));
        let stop = Arc::clone(&never);
        thread::spawn(move || {
            let _ = handle_client(stream, c, stop);
        });
    }
    Ok(())
}

/// Like `serve`, but returns `Ok(())` once `stop` is set. The listener is
/// polled every 50 ms, and every client thread ends when `stop` is set.
pub fn serve_until(
    listener: TcpListener,
    cfg: ServerConfig,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    listener.set_nonblocking(true)?;
    let mut counter: u64 = 0;
    while !stop.load(Ordering::Relaxed) {
        match listener.accept() {
            Ok((stream, _)) => {
                // Accepted sockets may inherit non-blocking mode on some systems.
                if stream.set_nonblocking(false).is_err() {
                    continue;
                }
                counter += 1;
                let mut c = cfg.clone();
                c.render.seed = c.render.seed.wrapping_add(counter.wrapping_mul(0x9E37_79B9));
                let flag = Arc::clone(&stop);
                thread::spawn(move || {
                    let _ = handle_client(stream, c, flag);
                });
            }
            Err(_) => thread::sleep(Duration::from_millis(50)),
        }
    }
    Ok(())
}

fn handle_client(
    mut stream: TcpStream,
    cfg: ServerConfig,
    stop: Arc<AtomicBool>,
) -> io::Result<()> {
    stream.set_nodelay(true)?;
    stream.write_all(&header())?;

    let shared = Arc::new(Shared {
        freq: AtomicU32::new(DEFAULT_CENTER_HZ),
        rate: AtomicU32::new(DEFAULT_RATE_HZ),
        closed: AtomicBool::new(false),
    });

    let mut reader = stream.try_clone()?;
    let sh = Arc::clone(&shared);
    thread::spawn(move || {
        let mut buf = [0u8; 5];
        while reader.read_exact(&mut buf).is_ok() {
            match parse_command(&buf) {
                Command::SetFrequency(f) => sh.freq.store(f, Ordering::Relaxed),
                Command::SetSampleRate(r) => sh
                    .rate
                    .store(r.clamp(MIN_RATE_HZ, MAX_RATE_HZ), Ordering::Relaxed),
                _ => {} // gain, AGC, direct sampling and the rest do not change the simulation
            }
        }
        sh.closed.store(true, Ordering::Relaxed);
    });

    let mut freq = shared.freq.load(Ordering::Relaxed);
    let mut rate = shared.rate.load(Ordering::Relaxed);
    let mut renderer = Renderer::new(
        cfg.render.clone(),
        cfg.stations.clone(),
        cfg.start_time,
        rate as f64,
        freq as f64,
    );
    let mut block = vec![0u8; BLOCK_SAMPLES * 2];
    let mut start = Instant::now();
    let mut sent: u64 = 0;

    while !shared.closed.load(Ordering::Relaxed) && !stop.load(Ordering::Relaxed) {
        let f = shared.freq.load(Ordering::Relaxed);
        let r = shared.rate.load(Ordering::Relaxed);
        if f != freq || r != rate {
            freq = f;
            rate = r;
            renderer.retune(freq as f64, rate as f64);
            start = Instant::now();
            sent = 0;
        }
        renderer.render(&mut block);
        stream.write_all(&block)?;
        sent += BLOCK_SAMPLES as u64;
        let due = Duration::from_secs_f64(sent as f64 / rate as f64);
        let elapsed = start.elapsed();
        if due > elapsed {
            thread::sleep(due - elapsed);
        }
    }
    // Wake the command-reader thread so it ends too.
    let _ = stream.shutdown(std::net::Shutdown::Both);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_layout() {
        let h = header();
        assert_eq!(&h[0..4], b"RTL0");
        assert_eq!(&h[4..8], &[0, 0, 0, 5]);
        assert_eq!(&h[8..12], &[0, 0, 0, 29]);
    }

    #[test]
    fn parse_set_frequency() {
        // 7.1 MHz = 7_100_000 = 0x006C_5660
        let c = parse_command(&[0x01, 0x00, 0x6C, 0x56, 0x60]);
        assert_eq!(c, Command::SetFrequency(7_100_000));
    }

    #[test]
    fn parse_set_sample_rate() {
        // 250000 = 0x0003_D090
        let c = parse_command(&[0x02, 0x00, 0x03, 0xD0, 0x90]);
        assert_eq!(c, Command::SetSampleRate(250_000));
    }

    #[test]
    fn parse_unknown_and_signed_commands() {
        assert_eq!(
            parse_command(&[0x05, 0xFF, 0xFF, 0xFF, 0xFF]),
            Command::SetFrequencyCorrection(-1)
        );
        assert_eq!(
            parse_command(&[0x7F, 0, 0, 0, 1]),
            Command::Other(0x7F, 1)
        );
        assert_eq!(parse_command(&[0x09, 0, 0, 0, 2]), Command::SetDirectSampling(2));
    }
}
