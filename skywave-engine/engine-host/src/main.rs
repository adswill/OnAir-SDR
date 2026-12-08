// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! `skywave-engine --connect 127.0.0.1:PORT`: the headless helper behind OnAir's Skywave
//! tab. The link is described in OnAir's docs/SKYWAVE-ENGINE.md. It plays no sound,
//! opens no window and never prints the server address or a token.

// The app modules below are shared as they are; the helper uses only part of each.

mod air;
mod catalogue;
mod chan;
mod control;
mod extiq;
mod frame;
mod key;
mod lists;
mod relay;
mod repeaters;
mod rtl;
mod rx;
mod signin;
mod sites;
mod tx;

#[allow(dead_code)]
#[path = "../../app/src/data"]
mod data {
    pub mod settings;
    pub mod station_rows;
}

#[allow(dead_code)]
#[path = "../../app/src/engine"]
mod engine {
    pub mod iq;
    pub mod remote;
    pub mod world;
    pub mod world_thread;
}

#[allow(dead_code)]
#[path = "../../app/src/net"]
mod net {
    pub mod link;
    pub mod state;
    /// The name the shared world thread knows it by.
    pub use state as session;
}

use std::net::{SocketAddr, TcpStream};
use std::process::ExitCode;

fn connect_arg(args: &[String]) -> Option<SocketAddr> {
    let i = args.iter().position(|a| a == "--connect")?;
    args.get(i + 1)?.parse::<SocketAddr>().ok().filter(|a| a.ip().is_loopback())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    let Some(addr) = connect_arg(&args) else {
        eprintln!("usage: skywave-engine --connect 127.0.0.1:PORT (started by OnAir)");
        return ExitCode::from(2);
    };
    let ipc_token = std::env::var("SKYWAVE_IPC_TOKEN").unwrap_or_default();
    let Ok(stream) = TcpStream::connect(addr) else {
        eprintln!("skywave-engine: cannot connect to OnAir");
        return ExitCode::FAILURE;
    };
    let _ = stream.set_nodelay(true);
    match control::run(stream, &ipc_token) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("skywave-engine: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_loopback_address_is_accepted() {
        let a = |s: &str| connect_arg(&["x".into(), "--connect".into(), s.into()]);
        assert_eq!(a("127.0.0.1:4000").map(|a| a.port()), Some(4000));
        assert_eq!(a("10.0.0.1:4000"), None);
        assert_eq!(a("nonsense"), None);
        assert_eq!(connect_arg(&["x".into()]), None);
    }
}
