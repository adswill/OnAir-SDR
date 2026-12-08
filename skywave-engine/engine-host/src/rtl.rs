// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Each site as rtl_tcp on loopback. Nothing is rendered until a program connects.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use onair_skywave::noise::Environment;
use onair_skywave::rtl_tcp::{header, parse_command, Command};
use serde_json::{json, Value};

use crate::air::SharedAir;
use crate::engine::iq::TICK;
use crate::rx::{Rx, DEFAULT_RATE_HZ};
use crate::sites::Site;

/// Serve every site whose port is free, one program per site at a time. Returns the list for the
/// `sites` message: `rtlPort` 0 where another program has the port.
pub fn serve_all(sites: &'static [Site], air: &SharedAir) -> Vec<Value> {
    sites.iter().map(|s| json!({"id": s.id, "name": s.name, "lat": s.lat, "lon": s.lon, "rtlPort": serve(s, air)})).collect()
}

/// The port now served, or 0.
fn serve(site: &'static Site, air: &SharedAir) -> u16 {
    let Ok(listener) = TcpListener::bind((Ipv4Addr::LOCALHOST, site.port)) else {
        eprintln!("skywave-engine: rtl_tcp port {} is busy", site.port);
        return 0;
    };
    let air = air.clone();
    thread::spawn(move || {
        for stream in listener.incoming().flatten() {
            client(stream, site, air.clone());
        }
    });
    site.port
}

fn client(mut stream: TcpStream, site: &'static Site, air: SharedAir) {
    let Ok(mut reader) = stream.try_clone() else { return };
    let (tx, rx_cmd) = mpsc::channel();
    let commands = thread::spawn(move || {
        let mut b = [0u8; 5];
        while reader.read_exact(&mut b).is_ok() {
            if tx.send(parse_command(&b)).is_err() {
                break;
            }
        }
    });
    let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));
    if stream.write_all(&header()).is_ok() {
        let (mut centre, mut rate) = (7_100_000.0, DEFAULT_RATE_HZ);
        let mut rx = Rx::new(site, Environment::Rural, centre, rate, air.clone());
        air.lock().unwrap().rtl.insert(site.port, (centre, rate));
        let (mut iq, mut bytes) = (Vec::new(), Vec::new());
        let mut deadline = Instant::now();
        loop {
            for c in rx_cmd.try_iter() {
                match c {
                    Command::SetFrequency(f) => centre = f64::from(f),
                    Command::SetSampleRate(r) => rate = f64::from(r),
                    _ => {}
                }
                rx.set(site, Environment::Rural, centre, rate);
                air.lock().unwrap().rtl.insert(site.port, (rx.settings.center_hz, rx.settings.rate_hz));
            }
            rx.block(&mut iq);
            bytes.clear();
            bytes.extend(iq.iter().map(|v| (v + 127.5).round().clamp(0.0, 255.0) as u8));
            if stream.write_all(&bytes).is_err() {
                break;
            }
            deadline += TICK;
            let now = Instant::now();
            if deadline > now {
                thread::sleep(deadline - now);
            } else if now - deadline > Duration::from_millis(250) {
                deadline = now;
            }
        }
    }
    air.lock().unwrap().rtl.remove(&site.port);
    let _ = stream.shutdown(std::net::Shutdown::Both);
    let _ = commands.join();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_taken_port_is_not_advertised() {
        let bind = || TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let (taken, spare) = (bind(), bind());
        let port = |l: &TcpListener| l.local_addr().unwrap().port();
        let (busy, free) = (port(&taken), port(&spare));
        drop(spare);
        let site = |p| Site { id: "t", name: "T", lat: 0.0, lon: 0.0, port: p };
        let list = serve_all(Box::leak(Box::new([site(busy), site(free)])), &SharedAir::default());
        assert_eq!((list[0]["rtlPort"].as_u64(), list[1]["rtlPort"].as_u64()), (Some(0), Some(u64::from(free))));
    }
}
