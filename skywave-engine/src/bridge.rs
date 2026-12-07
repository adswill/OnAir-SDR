// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The bridge that runs on the player's PC. It joins a server (or runs fully
//! offline), keeps a local `Session` that renders the band, mixes remote
//! players' transmissions into it with path loss computed locally from the
//! server's sky state, and serves the result as rtl_tcp to the player's SDR
//! program.
//!
//! Servers that only speak the old protocol (BandState, no SkyState) are
//! still served through the plain `Synth` path.

use std::collections::HashMap;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::antenna::Antenna;
use crate::cplx::C;
use crate::fading::Profile;
use crate::geo::LatLon;
use crate::link::Link;
use crate::net::{read_frame, write_frame};
use crate::noise::{combined_fam_db, noise_power_dbw, Environment};
use crate::path_model::{self, Endpoint};
use crate::protocol::{
    ClientMsg, ServerMsg, SliceItem, MAX_SUB_SLICES, PROTOCOL_VERSION, PROTOCOL_VERSION_MAX,
};
use crate::render::amplitude_from_snr_db;
use crate::rtl_tcp::{
    header, parse_command, Command, DEFAULT_CENTER_HZ, DEFAULT_RATE_HZ, MAX_RATE_HZ, MIN_RATE_HZ,
};
use crate::session::{Session, SessionConfig};
use crate::sky_state::{self, SkyState};
use crate::synth::{Synth, SynthConfig};
use crate::txpipe::{mode_from_code, RemoteVoice};

/// Samples (I/Q pairs) per network write.
const BLOCK_SAMPLES: usize = 8192;
/// Width of one subscription slice, Hz.
pub const SLICE_HZ: f64 = 50_000.0;
/// Notice code that carries slice tickets as JSON.
pub const NOTICE_TICKETS: u16 = 100;
/// Receiver noise sigma used by `Session`, counts.
const NOISE_SIGMA: f64 = 12.0;
/// Most queued slice items waiting for the render thread.
const MAX_PENDING: usize = 4096;
/// How often remote path loss is recomputed, seconds.
const PATH_REFRESH_SECS: f64 = 1.0;
/// 2026-01-01 00:00 UTC.
const EPOCH_2026: f64 = 1_767_225_600.0;

// ---------------------------------------------------------------------------
// Configuration and command line

/// Hides a secret from `Debug` output.
#[derive(Clone, PartialEq)]
pub struct Secret(pub String);

impl std::fmt::Debug for Secret {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Secret(***)")
    }
}

#[derive(Clone, Debug)]
pub struct Config {
    pub server_addr: String,
    pub listen_addr: String,
    pub callsign: String,
    pub token: Option<Secret>,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub fading: Option<Profile>,
    pub env: Environment,
    pub offline: bool,
    pub scenario: Option<String>,
    pub utc_hours: Option<f64>,
    pub day_of_year: Option<u32>,
    pub sfi: Option<f64>,
    pub time_scale: f64,
    pub help: bool,
    pub list_scenarios: bool,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            server_addr: "127.0.0.1:4000".to_string(),
            listen_addr: "127.0.0.1:1234".to_string(),
            callsign: "GUEST".to_string(),
            token: None,
            lat_deg: 51.5,
            lon_deg: -0.1,
            fading: Some(Profile::MODERATE),
            env: Environment::Residential,
            offline: false,
            scenario: None,
            utc_hours: None,
            day_of_year: None,
            sfi: None,
            time_scale: 1.0,
            help: false,
            list_scenarios: false,
        }
    }
}

impl Config {
    /// Simulated start time for offline runs.
    pub fn start_unix(&self) -> f64 {
        let day = self.day_of_year.unwrap_or(1).max(1) as f64 - 1.0;
        let h = self.utc_hours.unwrap_or(20.0);
        EPOCH_2026 + day * 86_400.0 + h * 3600.0
    }
}

fn value<'a>(it: &mut std::slice::Iter<'a, String>, name: &str) -> Result<&'a String, String> {
    it.next().ok_or_else(|| format!("{name} needs a value"))
}

fn number(it: &mut std::slice::Iter<'_, String>, name: &str) -> Result<f64, String> {
    match value(it, name)?.parse::<f64>() {
        Ok(v) if v.is_finite() => Ok(v),
        _ => Err(format!("{name} needs a number")),
    }
}

/// Parse the command line (without the program name).
pub fn parse_args(args: &[String]) -> Result<Config, String> {
    let mut c = Config::default();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--help" | "-h" => c.help = true,
            "--list-scenarios" => c.list_scenarios = true,
            "--offline" => c.offline = true,
            "--server" => c.server_addr = value(&mut it, "--server")?.clone(),
            "--listen" => c.listen_addr = value(&mut it, "--listen")?.clone(),
            "--callsign" | "--call" => c.callsign = value(&mut it, "--callsign")?.clone(),
            "--token" => c.token = Some(Secret(value(&mut it, "--token")?.clone())),
            "--lat" => {
                let v = number(&mut it, "--lat")?;
                if !(-90.0..=90.0).contains(&v) {
                    return Err("--lat must be between -90 and 90".into());
                }
                c.lat_deg = v;
            }
            "--lon" => {
                let v = number(&mut it, "--lon")?;
                if !(-180.0..=180.0).contains(&v) {
                    return Err("--lon must be between -180 and 180".into());
                }
                c.lon_deg = v;
            }
            "--fading" => {
                let v = value(&mut it, "--fading")?;
                c.fading = Profile::parse(v)
                    .ok_or_else(|| "--fading must be none, good, moderate or poor".to_string())?;
            }
            "--env" => {
                let v = value(&mut it, "--env")?;
                c.env = Environment::parse(v)
                    .ok_or_else(|| "--env must be city, residential, rural or quiet".to_string())?;
            }
            "--scenario" => {
                let v = value(&mut it, "--scenario")?;
                if crate::events::by_name(v).is_none() {
                    return Err(format!("unknown scenario {v} (see --list-scenarios)"));
                }
                c.scenario = Some(v.clone());
            }
            "--utc" => {
                let v = number(&mut it, "--utc")?;
                if !(0.0..24.0).contains(&v) {
                    return Err("--utc must be from 0 up to 24 hours".into());
                }
                c.utc_hours = Some(v);
            }
            "--day" => {
                let v = number(&mut it, "--day")?;
                if v.fract() != 0.0 || !(1.0..=366.0).contains(&v) {
                    return Err("--day must be a day of the year, 1 to 366".into());
                }
                c.day_of_year = Some(v as u32);
            }
            "--sfi" => {
                let v = number(&mut it, "--sfi")?;
                if !(50.0..=400.0).contains(&v) {
                    return Err("--sfi must be between 50 and 400".into());
                }
                c.sfi = Some(v);
            }
            "--time-scale" => {
                let v = number(&mut it, "--time-scale")?;
                if !(0.0..=10_000.0).contains(&v) {
                    return Err("--time-scale must be between 0 and 10000".into());
                }
                c.time_scale = v;
            }
            other => return Err(format!("unknown option {other}")),
        }
    }
    Ok(c)
}

// ---------------------------------------------------------------------------
// Pure helpers

/// Keep a requested sample rate inside what the simulator supports.
pub fn clamp_rate(r: u32) -> u32 {
    r.clamp(MIN_RATE_HZ, MAX_RATE_HZ)
}

/// The slice a frequency belongs to.
pub fn slice_of(freq_hz: f64) -> u16 {
    (freq_hz / SLICE_HZ).floor().clamp(0.0, u16::MAX as f64) as u16
}

/// Slices covering `centre +- rate/2`, at most 64 (the ones nearest the centre).
pub fn slices_for_window(centre_hz: f64, rate_hz: f64) -> Vec<u16> {
    let half = rate_hz.abs() / 2.0;
    let first = slice_of((centre_hz - half).max(0.0));
    let last = slice_of((centre_hz + half).max(0.0));
    let max = MAX_SUB_SLICES as u32;
    let count = last as u32 - first as u32 + 1;
    let (first, last) = if count > max {
        let c = slice_of(centre_hz.max(0.0)) as u32;
        let start = c
            .saturating_sub(max / 2)
            .clamp(first as u32, last as u32 + 1 - max);
        (start as u16, (start + max - 1) as u16)
    } else {
        (first, last)
    };
    (first..=last).collect()
}

/// Slices to add and to remove to go from `old` to `new`.
pub fn slice_diff(old: &[u16], new: &[u16]) -> (Vec<u16>, Vec<u16>) {
    let added = new.iter().copied().filter(|s| !old.contains(s)).collect();
    let removed = old.iter().copied().filter(|s| !new.contains(s)).collect();
    (added, removed)
}

/// Delay before reconnect attempt number `attempt` (0 based): 1 s doubling to 30 s.
pub fn backoff_delay(attempt: u32) -> Duration {
    Duration::from_secs((1u64 << attempt.min(5)).min(30))
}

/// Slice tickets from a code 100 Notice.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Tickets {
    pub slices: Vec<u16>,
    pub tickets: Vec<(u16, String)>,
}

/// Parse `{"slices":[1,2],"tickets":{"1":"abc","2":"def"}}` by hand. Unknown
/// keys are skipped; returns `None` when the text is not that shape.
pub fn parse_tickets(text: &str) -> Option<Tickets> {
    let b = text.as_bytes();
    let mut p = 0usize;
    fn ws(b: &[u8], p: &mut usize) {
        while *p < b.len() && b[*p].is_ascii_whitespace() {
            *p += 1;
        }
    }
    fn eat(b: &[u8], p: &mut usize, c: u8) -> Option<()> {
        ws(b, p);
        if *p < b.len() && b[*p] == c {
            *p += 1;
            Some(())
        } else {
            None
        }
    }
    fn string(b: &[u8], p: &mut usize) -> Option<String> {
        eat(b, p, b'"')?;
        let mut out = Vec::new();
        while *p < b.len() {
            let c = b[*p];
            *p += 1;
            match c {
                b'"' => return String::from_utf8(out).ok(),
                b'\\' => {
                    let e = *b.get(*p)?;
                    *p += 1;
                    match e {
                        b'"' | b'\\' | b'/' => out.push(e),
                        b'n' => out.push(b'\n'),
                        b't' => out.push(b'\t'),
                        b'r' => out.push(b'\r'),
                        _ => return None,
                    }
                }
                _ => out.push(c),
            }
        }
        None
    }
    fn uint(b: &[u8], p: &mut usize) -> Option<u32> {
        ws(b, p);
        let s = *p;
        while *p < b.len() && b[*p].is_ascii_digit() {
            *p += 1;
        }
        std::str::from_utf8(&b[s..*p]).ok()?.parse().ok()
    }
    /// Skip any JSON value (only strings, numbers and flat arrays/objects).
    fn skip(b: &[u8], p: &mut usize) -> Option<()> {
        ws(b, p);
        match *b.get(*p)? {
            b'"' => string(b, p).map(|_| ()),
            b'[' | b'{' => {
                let mut depth = 0i32;
                while *p < b.len() {
                    match b[*p] {
                        b'"' => {
                            string(b, p)?;
                            continue;
                        }
                        b'[' | b'{' => depth += 1,
                        b']' | b'}' => {
                            depth -= 1;
                            if depth == 0 {
                                *p += 1;
                                return Some(());
                            }
                        }
                        _ => {}
                    }
                    *p += 1;
                }
                None
            }
            _ => {
                while *p < b.len() && !matches!(b[*p], b',' | b'}' | b']') {
                    *p += 1;
                }
                Some(())
            }
        }
    }

    let mut out = Tickets::default();
    let mut seen_tickets = false;
    eat(b, &mut p, b'{')?;
    ws(b, &mut p);
    if eat(b, &mut p, b'}').is_some() {
        return None;
    }
    loop {
        let key = string(b, &mut p)?;
        eat(b, &mut p, b':')?;
        match key.as_str() {
            "slices" => {
                eat(b, &mut p, b'[')?;
                ws(b, &mut p);
                if eat(b, &mut p, b']').is_none() {
                    loop {
                        let n = uint(b, &mut p)?;
                        out.slices.push(u16::try_from(n).ok()?);
                        if eat(b, &mut p, b',').is_some() {
                            continue;
                        }
                        eat(b, &mut p, b']')?;
                        break;
                    }
                }
            }
            "tickets" => {
                seen_tickets = true;
                eat(b, &mut p, b'{')?;
                ws(b, &mut p);
                if eat(b, &mut p, b'}').is_none() {
                    loop {
                        let k = string(b, &mut p)?;
                        eat(b, &mut p, b':')?;
                        let t = string(b, &mut p)?;
                        out.tickets.push((k.parse::<u16>().ok()?, t));
                        if eat(b, &mut p, b',').is_some() {
                            continue;
                        }
                        eat(b, &mut p, b'}')?;
                        break;
                    }
                }
            }
            _ => skip(b, &mut p)?,
        }
        if eat(b, &mut p, b',').is_some() {
            continue;
        }
        eat(b, &mut p, b'}')?;
        break;
    }
    if !seen_tickets {
        return None;
    }
    Some(out)
}

/// The URL of a slice connection, when `server` is the `/ws/control` kind.
pub fn slice_url(server: &str, n: u16, ticket: &str) -> Option<String> {
    let no_query = server.split(['?', '#']).next().unwrap_or(server);
    let base = no_query.trim_end_matches('/').strip_suffix("/ws/control")?;
    let mut enc = String::with_capacity(ticket.len());
    for c in ticket.bytes() {
        if c.is_ascii_alphanumeric() || matches!(c, b'-' | b'.' | b'_' | b'~') {
            enc.push(c as char);
        } else {
            enc.push_str(&format!("%{c:02X}"));
        }
    }
    Some(format!("{base}/ws/slice/{n}?ticket={enc}"))
}

/// `HH:MM:SS` UTC for log lines.
fn clock() -> String {
    let s = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("{:02}:{:02}:{:02}", (s / 3600) % 24, (s / 60) % 60, s % 60)
}

fn log(msg: &str) {
    eprintln!("[{} UTC] {msg}", clock());
}

fn bad_data(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.to_string())
}

// ---------------------------------------------------------------------------
// Shared state between the network threads and the renderer

struct TxMeta {
    mode: u8,
    freq_hz: f64,
    power_w: f32,
    pos: LatLon,
}

#[derive(Default)]
struct Shared {
    /// Newest two sky snapshots, oldest first.
    sky: Mutex<Vec<SkyState>>,
    /// Slices the SDR window needs, and a counter that grows on change.
    want: Mutex<Vec<u16>>,
    want_ver: AtomicU64,
    txmeta: Mutex<HashMap<u32, TxMeta>>,
    pending: Mutex<Vec<SliceItem>>,
    players: AtomicU32,
    /// Old-protocol band state.
    links: Mutex<Vec<Link>>,
    links_ver: AtomicU64,
    legacy: AtomicBool,
}

impl Shared {
    fn set_want(&self, slices: Vec<u16>) {
        if let Ok(mut w) = self.want.lock() {
            if *w != slices {
                *w = slices;
                self.want_ver.fetch_add(1, Ordering::Release);
            }
        }
    }

    fn push_sky(&self, s: SkyState) {
        if let Ok(mut g) = self.sky.lock() {
            if g.iter().any(|x| x.unix_secs == s.unix_secs) {
                return;
            }
            g.push(s);
            g.sort_by(|a, b| a.unix_secs.total_cmp(&b.unix_secs));
            while g.len() > 2 {
                g.remove(0);
            }
        }
    }

    /// Sky at sim time `now`, interpolated between the newest two snapshots.
    fn sky_at(&self, now: f64) -> Option<SkyState> {
        let g = self.sky.lock().ok()?;
        match g.len() {
            0 => None,
            1 => Some(g[0].clone()),
            _ => Some(sky_state::interpolate(&g[0], &g[1], now)),
        }
    }

    fn newest_sky_unix(&self) -> Option<f64> {
        self.sky.lock().ok()?.last().map(|s| s.unix_secs)
    }

    fn item(&self, item: SliceItem) {
        match &item {
            SliceItem::TxStart {
                tx_id,
                mode,
                freq_hz,
                power_w,
                lat_e4,
                lon_e4,
                ..
            } => {
                if let Ok(mut m) = self.txmeta.lock() {
                    m.insert(
                        *tx_id,
                        TxMeta {
                            mode: *mode,
                            freq_hz: *freq_hz,
                            power_w: *power_w,
                            pos: LatLon::new(*lat_e4 as f64 / 1e4, *lon_e4 as f64 / 1e4),
                        },
                    );
                }
            }
            SliceItem::TxStop { tx_id } => {
                if let Ok(mut m) = self.txmeta.lock() {
                    m.remove(tx_id);
                }
            }
            _ => {}
        }
        if let Ok(mut p) = self.pending.lock() {
            if p.len() >= MAX_PENDING {
                let half = p.len() / 2;
                p.drain(..half);
            }
            p.push(item);
        }
    }
}

// ---------------------------------------------------------------------------
// Transport

enum Sender {
    Tcp(TcpStream),
    #[cfg(feature = "ws")]
    Ws(crate::ws::WsConn),
}

impl Sender {
    fn send(&mut self, msg: &[u8]) -> io::Result<()> {
        match self {
            Sender::Tcp(s) => write_frame(s, msg),
            #[cfg(feature = "ws")]
            Sender::Ws(c) => c.send(msg),
        }
    }
}

enum Receiver {
    Tcp(TcpStream),
    #[cfg(feature = "ws")]
    Ws(crate::ws::WsConn),
}

impl Receiver {
    fn recv(&mut self) -> io::Result<Vec<u8>> {
        match self {
            Receiver::Tcp(s) => read_frame(s),
            #[cfg(feature = "ws")]
            Receiver::Ws(c) => c.recv(),
        }
    }
}

/// Connect to `addr`: a ws:// or wss:// URL, or a plain HOST:PORT for TCP.
fn connect_server(addr: &str) -> io::Result<(Sender, Receiver)> {
    if addr.starts_with("ws://") || addr.starts_with("wss://") {
        #[cfg(feature = "ws")]
        {
            let c = crate::ws::WsConn::connect(addr)?;
            return Ok((Sender::Ws(c.clone()), Receiver::Ws(c)));
        }
        #[cfg(not(feature = "ws"))]
        {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "WebSocket servers need a build with --features ws",
            ));
        }
    }
    let server = TcpStream::connect(addr)?;
    server.set_nodelay(true)?;
    let reader = server.try_clone()?;
    Ok((Sender::Tcp(server), Receiver::Tcp(reader)))
}

/// One slice connection; `stop` ends its reader, `dead` is set when it ends.
struct SliceConn {
    stop: Arc<AtomicBool>,
    dead: Arc<AtomicBool>,
}

#[cfg(feature = "ws")]
fn open_slice(url: &str, sh: &Arc<Shared>, n: u16) -> io::Result<SliceConn> {
    let conn = crate::ws::WsConn::connect(url)?;
    let stop = Arc::new(AtomicBool::new(false));
    let dead = Arc::new(AtomicBool::new(false));
    let (s2, d2, sh2) = (Arc::clone(&stop), Arc::clone(&dead), Arc::clone(sh));
    thread::spawn(move || {
        while !s2.load(Ordering::Relaxed) {
            let frame = match conn.recv() {
                Ok(f) => f,
                Err(_) => break,
            };
            match ServerMsg::decode(&frame) {
                Ok(ServerMsg::SliceBatch { items, .. }) => {
                    if !s2.load(Ordering::Relaxed) {
                        for it in items {
                            sh2.item(it);
                        }
                    }
                }
                Ok(_) => {}
                Err(_) => break,
            }
        }
        d2.store(true, Ordering::Release);
    });
    log(&format!("slice {n} connected"));
    Ok(SliceConn { stop, dead })
}

#[cfg(not(feature = "ws"))]
fn open_slice(_url: &str, _sh: &Arc<Shared>, _n: u16) -> io::Result<SliceConn> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "slice connections need a build with --features ws",
    ))
}

/// What the control connection's reader learned.
#[derive(Default)]
struct CtlState {
    tickets: Mutex<HashMap<u16, String>>,
}

fn handle_server_msg(msg: ServerMsg, sh: &Shared, ctl: &CtlState) {
    match msg {
        ServerMsg::SkyState { bytes } => {
            if let Some(s) = sky_state::decode(&bytes) {
                sh.push_sky(s);
            }
        }
        ServerMsg::SliceBatch { items, .. } => {
            for it in items {
                sh.item(it);
            }
        }
        ServerMsg::SliceTicket { slice, role: 0, ticket, .. } => {
            if let Ok(mut m) = ctl.tickets.lock() {
                m.insert(slice, ticket);
            }
        }
        ServerMsg::Notice { code, text } => {
            if code == NOTICE_TICKETS {
                match parse_tickets(&text) {
                    Some(t) => {
                        if let Ok(mut m) = ctl.tickets.lock() {
                            for (n, tk) in t.tickets {
                                m.insert(n, tk);
                            }
                        }
                    }
                    None => log("server sent tickets in a shape this bridge does not understand"),
                }
            } else {
                log(&format!("server notice {code}: {text}"));
            }
        }
        ServerMsg::Players { count } => sh.players.store(count, Ordering::Relaxed),
        ServerMsg::BandState { links, .. } => {
            if let Ok(mut g) = sh.links.lock() {
                *g = links;
            }
            sh.links_ver.fetch_add(1, Ordering::Release);
        }
        _ => {}
    }
}

/// Run one server connection until it drops. `established` is set once the
/// handshake succeeded. `v1` selects the old Hello (and sticks).
fn run_connection(
    cfg: &Config,
    sh: &Arc<Shared>,
    v1: &mut bool,
    established: &mut bool,
) -> io::Result<()> {
    let (mut tx, mut rx) = connect_server(&cfg.server_addr)?;
    let hello = if *v1 {
        ClientMsg::Hello {
            version: PROTOCOL_VERSION,
            callsign: cfg.callsign.clone(),
        }
    } else {
        ClientMsg::HelloV2 {
            version: PROTOCOL_VERSION_MAX,
            callsign: cfg.callsign.clone(),
            token: cfg.token.as_ref().map(|t| t.0.clone()).unwrap_or_default(),
        }
    };
    let shake = (|| -> io::Result<u16> {
        tx.send(&hello.encode())?;
        match ServerMsg::decode(&rx.recv()?) {
            Ok(ServerMsg::Welcome { version, .. }) => Ok(version),
            _ => Err(bad_data("server did not answer with Welcome")),
        }
    })();
    let version = match shake {
        Ok(v) => v,
        Err(e) => {
            if !*v1 && !(cfg.server_addr.starts_with("ws://") || cfg.server_addr.starts_with("wss://")) {
                *v1 = true; // an old server may not know HelloV2
            }
            return Err(e);
        }
    };
    *established = true;
    let legacy = version < 3;
    sh.legacy.store(legacy, Ordering::Release);
    log(&format!(
        "connected, protocol {}{}",
        version,
        if legacy { " (old single-connection server)" } else { "" }
    ));
    if legacy {
        // Old servers do the path maths and need to know where we are.
        tx.send(
            &ClientMsg::SetPosition {
                lat_deg: cfg.lat_deg,
                lon_deg: cfg.lon_deg,
            }
            .encode(),
        )?;
    }

    let ctl = Arc::new(CtlState::default());
    let dead = Arc::new(AtomicBool::new(false));
    {
        let (sh, ctl, dead) = (Arc::clone(sh), Arc::clone(&ctl), Arc::clone(&dead));
        thread::spawn(move || {
            while let Ok(frame) = rx.recv() {
                match ServerMsg::decode(&frame) {
                    Ok(m) => handle_server_msg(m, &sh, &ctl),
                    Err(_) => break,
                }
            }
            dead.store(true, Ordering::Release);
        });
    }

    let mut slices: HashMap<u16, SliceConn> = HashMap::new();
    let mut seen_ver = u64::MAX;
    let mut resub_at = Instant::now();
    let mut last_ping = Instant::now();
    let mut nonce = 0u32;
    let result = loop {
        if dead.load(Ordering::Acquire) {
            break Err(io::Error::new(
                io::ErrorKind::ConnectionAborted,
                "server connection lost",
            ));
        }
        let want: Vec<u16> = sh.want.lock().map(|w| w.clone()).unwrap_or_default();
        let ver = sh.want_ver.load(Ordering::Acquire);
        if !legacy && (ver != seen_ver) && Instant::now() >= resub_at {
            seen_ver = ver;
            if let Err(e) = tx.send(&ClientMsg::Subscribe { slices: want.clone() }.encode()) {
                break Err(e);
            }
        }
        if !legacy && slice_url(&cfg.server_addr, 0, "x").is_some() {
            // Close slices nobody wants, forget ended ones, open new ones.
            let (_, removed) = slice_diff(&slices.keys().copied().collect::<Vec<_>>(), &want);
            for n in removed {
                if let Some(c) = slices.remove(&n) {
                    c.stop.store(true, Ordering::Relaxed);
                }
            }
            let ended: Vec<u16> = slices
                .iter()
                .filter(|(_, c)| c.dead.load(Ordering::Acquire))
                .map(|(n, _)| *n)
                .collect();
            if !ended.is_empty() {
                for n in ended {
                    slices.remove(&n);
                    if let Ok(mut t) = ctl.tickets.lock() {
                        t.remove(&n); // tickets are single use
                    }
                }
                seen_ver = u64::MAX; // ask for fresh tickets, not too fast
                resub_at = Instant::now() + Duration::from_secs(2);
            }
            for n in &want {
                if slices.contains_key(n) {
                    continue;
                }
                let ticket = ctl.tickets.lock().ok().and_then(|t| t.get(n).cloned());
                if let Some(url) = ticket.and_then(|t| slice_url(&cfg.server_addr, *n, &t)) {
                    if let Ok(mut t) = ctl.tickets.lock() {
                        t.remove(n);
                    }
                    match open_slice(&url, sh, *n) {
                        Ok(c) => {
                            slices.insert(*n, c);
                        }
                        Err(e) => log(&format!("slice {n} failed: {e}")),
                    }
                }
            }
        }
        if last_ping.elapsed() >= Duration::from_secs(20) {
            last_ping = Instant::now();
            nonce = nonce.wrapping_add(1);
            if let Err(e) = tx.send(&ClientMsg::Ping { nonce }.encode()) {
                break Err(e);
            }
        }
        thread::sleep(Duration::from_millis(100));
    };
    for (_, c) in slices {
        c.stop.store(true, Ordering::Relaxed);
    }
    sh.legacy.store(false, Ordering::Release);
    if let Ok(mut m) = sh.txmeta.lock() {
        m.clear();
    }
    result
}

/// Connect, serve, and reconnect with backoff for as long as the process lives.
fn server_loop(cfg: Config, sh: Arc<Shared>) {
    let mut attempt = 0u32;
    let mut v1 = false;
    loop {
        let mut established = false;
        let r = run_connection(&cfg, &sh, &mut v1, &mut established);
        if established {
            attempt = 0;
        }
        let delay = backoff_delay(attempt);
        attempt = attempt.saturating_add(1);
        match r {
            Err(e) => log(&format!("server: {e}; retrying in {} s", delay.as_secs())),
            Ok(()) => log(&format!("server closed; retrying in {} s", delay.as_secs())),
        }
        thread::sleep(delay);
    }
}

// ---------------------------------------------------------------------------
// Rendering

struct Voice {
    rv: RemoteVoice,
    amp: f64,
    freq_hz: f64,
    power_w: f32,
    pos: LatLon,
    amp_due: f64,
}

enum Engine {
    Modern(Box<Modern>),
    Legacy { synth: Synth, seen: u64 },
}

struct Modern {
    session: Session,
    voices: HashMap<u32, Voice>,
    rx: Endpoint,
    env_kind: Environment,
    centre: f64,
    rate: f64,
    players: u32,
    accr: Vec<f64>,
    acci: Vec<f64>,
    samples: Vec<C>,
}

impl Modern {
    fn retune(&mut self, centre: f64, rate: f64) {
        self.centre = centre;
        self.rate = rate;
        self.session.retune(centre, rate);
        self.voices.clear();
    }

    fn in_window(&self, freq_hz: f64) -> bool {
        (freq_hz - self.centre).abs() < 0.5 * self.rate
    }

    fn apply(&mut self, items: Vec<SliceItem>, meta: &Mutex<HashMap<u32, TxMeta>>) {
        for it in items {
            let id = match &it {
                SliceItem::Audio { tx_id, .. }
                | SliceItem::Key { tx_id, .. }
                | SliceItem::Text { tx_id, .. }
                | SliceItem::TxStart { tx_id, .. }
                | SliceItem::TxStop { tx_id } => *tx_id,
            };
            if !self.voices.contains_key(&id) {
                if matches!(it, SliceItem::TxStop { .. }) {
                    continue;
                }
                let m = meta.lock().ok().and_then(|m| {
                    m.get(&id)
                        .map(|m| (m.mode, m.freq_hz, m.power_w, m.pos))
                });
                let Some((mode, freq, power, pos)) = m else { continue };
                let Some(mode) = mode_from_code(mode) else { continue };
                if !self.in_window(freq) {
                    continue;
                }
                self.voices.insert(
                    id,
                    Voice {
                        rv: RemoteVoice::new(mode, freq, self.rate, self.centre),
                        amp: 0.0,
                        freq_hz: freq,
                        power_w: power,
                        pos,
                        amp_due: f64::NEG_INFINITY,
                    },
                );
            }
            if let Some(v) = self.voices.get_mut(&id) {
                v.rv.feed(&it);
            }
        }
    }

    fn refresh_amps(&mut self, sky: Option<&SkyState>) {
        let now = self.session.sim_unix();
        let Some(sky) = sky else {
            for v in self.voices.values_mut() {
                v.amp = 0.0;
            }
            return;
        };
        let env = sky.to_env();
        let fam = combined_fam_db(self.env_kind, self.centre / 1e6);
        let pn = noise_power_dbw(fam, self.rate);
        for v in self.voices.values_mut() {
            if now < v.amp_due {
                continue;
            }
            v.amp_due = now + PATH_REFRESH_SECS;
            let tx = Endpoint {
                pos: v.pos,
                power_w: v.power_w as f64,
                antenna: Antenna::default(),
                site: None,
            };
            let p = path_model::compute(&tx, &self.rx, v.freq_hz / 1e6, &env);
            let dbw = 10.0 * (v.power_w as f64).max(1e-9).log10() - p.loss_db;
            v.amp = if dbw.is_finite() {
                amplitude_from_snr_db(dbw - pn, NOISE_SIGMA)
            } else {
                0.0
            };
        }
    }

    fn render(&mut self, out: &mut [u8], sh: Option<&Shared>) {
        let n = out.len() / 2;
        if let Some(sh) = sh {
            let players = sh.players.load(Ordering::Relaxed);
            if players != self.players {
                self.players = players;
                self.session.set_humans(players as usize);
            }
            let items = sh
                .pending
                .lock()
                .map(|mut p| std::mem::take(&mut *p))
                .unwrap_or_default();
            if !items.is_empty() {
                self.apply(items, &sh.txmeta);
            }
        }
        self.session.render(out);
        let Some(sh) = sh else { return };
        if self.voices.is_empty() {
            return;
        }
        let sky = sh.sky_at(self.session.sim_unix());
        self.refresh_amps(sky.as_ref());
        if self.accr.len() < n {
            self.accr.resize(n, 0.0);
            self.acci.resize(n, 0.0);
        }
        self.accr[..n].fill(0.0);
        self.acci[..n].fill(0.0);
        let mut any = false;
        for v in self.voices.values_mut() {
            if !v.rv.is_active() {
                continue;
            }
            self.samples.clear();
            v.rv.render(&mut self.samples, n);
            if v.amp <= 0.0 {
                continue;
            }
            any = true;
            for (i, c) in self.samples.iter().enumerate().take(n) {
                self.accr[i] += c.re * v.amp;
                self.acci[i] += c.im * v.amp;
            }
        }
        let alive: Vec<u32> = sh
            .txmeta
            .lock()
            .map(|m| m.keys().copied().collect())
            .unwrap_or_default();
        self.voices
            .retain(|id, v| v.rv.is_active() || alive.contains(id));
        if !any {
            return;
        }
        for i in 0..n {
            let r = out[2 * i] as f64 + self.accr[i];
            let q = out[2 * i + 1] as f64 + self.acci[i];
            out[2 * i] = r.round().clamp(0.0, 255.0) as u8;
            out[2 * i + 1] = q.round().clamp(0.0, 255.0) as u8;
        }
    }
}

impl Engine {
    fn retune(&mut self, centre: f64, rate: f64) {
        match self {
            Engine::Modern(m) => m.retune(centre, rate),
            Engine::Legacy { synth, .. } => synth.retune(centre, rate),
        }
    }

    fn render(&mut self, out: &mut [u8], sh: Option<&Shared>) {
        match self {
            Engine::Modern(m) => m.render(out, sh),
            Engine::Legacy { synth, seen } => {
                if let Some(sh) = sh {
                    let v = sh.links_ver.load(Ordering::Acquire);
                    if v != *seen {
                        *seen = v;
                        if let Ok(g) = sh.links.lock() {
                            synth.set_links(&g);
                        }
                    }
                }
                synth.render(out);
            }
        }
    }
}

fn build_engine(cfg: &Config, sh: &Shared, centre: f64, rate: f64) -> Engine {
    if !cfg.offline && sh.legacy.load(Ordering::Acquire) {
        let synth = Synth::new(
            SynthConfig {
                env: cfg.env,
                fading: cfg.fading,
                ..Default::default()
            },
            rate,
            centre,
        );
        return Engine::Legacy { synth, seen: u64::MAX };
    }
    let rx = Endpoint {
        pos: LatLon::new(cfg.lat_deg, cfg.lon_deg),
        power_w: 0.0,
        antenna: Antenna::default(),
        site: None,
    };
    let mut sc = SessionConfig {
        rx: rx.clone(),
        env_kind: cfg.env,
        rate_hz: rate,
        center_hz: centre,
        ..Default::default()
    };
    if cfg.offline {
        sc.start_unix = cfg.start_unix();
        sc.time_scale = cfg.time_scale;
    } else if let Some(u) = sh.newest_sky_unix() {
        sc.start_unix = u;
    }
    Engine::Modern(Box::new(Modern {
        session: Session::new(sc),
        voices: HashMap::new(),
        rx,
        env_kind: cfg.env,
        centre,
        rate,
        players: 0,
        accr: Vec::new(),
        acci: Vec::new(),
        samples: Vec::new(),
    }))
}

struct Tuning {
    freq: AtomicU32,
    rate: AtomicU32,
    closed: AtomicBool,
}

/// Serve one SDR client until it goes away.
fn stream_client(mut stream: TcpStream, cfg: &Config, sh: &Arc<Shared>) -> io::Result<()> {
    stream.set_nonblocking(false)?;
    stream.set_nodelay(true)?;
    stream.write_all(&header())?;

    let tuning = Arc::new(Tuning {
        freq: AtomicU32::new(DEFAULT_CENTER_HZ),
        rate: AtomicU32::new(DEFAULT_RATE_HZ),
        closed: AtomicBool::new(false),
    });
    let mut reader = stream.try_clone()?;
    let t = Arc::clone(&tuning);
    thread::spawn(move || {
        let mut buf = [0u8; 5];
        while reader.read_exact(&mut buf).is_ok() {
            match parse_command(&buf) {
                Command::SetFrequency(f) => t.freq.store(f, Ordering::Relaxed),
                Command::SetSampleRate(r) => t.rate.store(clamp_rate(r), Ordering::Relaxed),
                _ => {}
            }
        }
        t.closed.store(true, Ordering::Relaxed);
    });

    log("SDR client connected");
    let mut freq = tuning.freq.load(Ordering::Relaxed);
    let mut rate = tuning.rate.load(Ordering::Relaxed);
    let mut engine = build_engine(cfg, sh, freq as f64, rate as f64);
    let online = !cfg.offline;
    if online {
        sh.set_want(slices_for_window(freq as f64, rate as f64));
    }
    let mut block = vec![0u8; BLOCK_SAMPLES * 2];
    let mut start = Instant::now();
    let mut sent: u64 = 0;

    let result = (|| -> io::Result<()> {
        while !tuning.closed.load(Ordering::Relaxed) {
            let f = tuning.freq.load(Ordering::Relaxed);
            let r = tuning.rate.load(Ordering::Relaxed);
            if f != freq || r != rate {
                freq = f;
                rate = r;
                engine.retune(freq as f64, rate as f64);
                if online {
                    sh.set_want(slices_for_window(freq as f64, rate as f64));
                }
                start = Instant::now();
                sent = 0;
            }
            // A server that turned out to be the old kind: swap engines once.
            if online {
                let legacy = sh.legacy.load(Ordering::Acquire);
                if legacy != matches!(engine, Engine::Legacy { .. }) {
                    engine = build_engine(cfg, sh, freq as f64, rate as f64);
                }
            }
            engine.render(&mut block, if online { Some(sh) } else { None });
            stream.write_all(&block)?;
            sent += BLOCK_SAMPLES as u64;
            let due = Duration::from_secs_f64(sent as f64 / rate as f64);
            let elapsed = start.elapsed();
            if due > elapsed {
                thread::sleep(due - elapsed);
            }
        }
        Ok(())
    })();
    if online {
        sh.set_want(Vec::new());
    }
    log("SDR client left");
    result
}

pub fn run(cfg: Config) -> io::Result<()> {
    let sh = Arc::new(Shared::default());
    if cfg.offline {
        log("offline: running the local session only");
        if let Some(name) = &cfg.scenario {
            log(&format!("scenario {name} selected"));
        }
    } else {
        let (c, s) = (cfg.clone(), Arc::clone(&sh));
        thread::spawn(move || server_loop(c, s));
    }
    let listener = TcpListener::bind(&cfg.listen_addr)?;
    listener.set_nonblocking(true)?;
    loop {
        match listener.accept() {
            Ok((stream, _)) => {
                // A failed or closed SDR client just means: wait for the next one.
                let _ = stream_client(stream, &cfg, &sh);
            }
            Err(_) => thread::sleep(Duration::from_millis(100)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(|x| x.to_string()).collect()
    }

    #[test]
    fn clamp_rate_limits() {
        assert_eq!(clamp_rate(0), MIN_RATE_HZ);
        assert_eq!(clamp_rate(u32::MAX), MAX_RATE_HZ);
        assert_eq!(clamp_rate(250_000), 250_000);
        assert_eq!(clamp_rate(MIN_RATE_HZ), MIN_RATE_HZ);
        assert_eq!(clamp_rate(MAX_RATE_HZ), MAX_RATE_HZ);
    }

    #[test]
    fn window_slices() {
        // 7.1 MHz +- 125 kHz = 6.975 .. 7.225 MHz: slices 139..=144.
        assert_eq!(slices_for_window(7_100_000.0, 250_000.0), vec![139, 140, 141, 142, 143, 144]);
        // Edge exactly on a boundary lands in the upper slice.
        assert_eq!(slices_for_window(7_025_000.0, 50_000.0), vec![140, 141]);
        // Never below zero. 10 kHz +- 35 kHz is -25 .. 45 kHz: slice 0 only.
        // (A 100 kHz window reaches 60 kHz, which is already slice 1.)
        assert_eq!(slices_for_window(10_000.0, 70_000.0), vec![0]);
        assert_eq!(slices_for_window(10_000.0, 100_000.0), vec![0, 1]);
    }

    #[test]
    fn window_slices_capped_near_centre() {
        let s = slices_for_window(10_000_000.0, 3_200_000.0);
        assert_eq!(s.len(), 64);
        assert!(s.contains(&slice_of(10_000_000.0)));
        assert!(s.windows(2).all(|w| w[1] == w[0] + 1));
        let s = slices_for_window(0.0, 3_200_000.0);
        assert_eq!(s.len(), 33);
        assert_eq!(s[0], 0);
    }

    #[test]
    fn diff() {
        let (a, r) = slice_diff(&[1, 2, 3], &[2, 3, 4, 5]);
        assert_eq!(a, vec![4, 5]);
        assert_eq!(r, vec![1]);
        assert_eq!(slice_diff(&[], &[]), (vec![], vec![]));
        assert_eq!(slice_diff(&[7], &[7]), (vec![], vec![]));
    }

    #[test]
    fn tickets_parse() {
        let t = parse_tickets(r#"{"slices":[140,141],"tickets":{"140":"aB-1.x","141":"q\"z"}}"#)
            .unwrap();
        assert_eq!(t.slices, vec![140, 141]);
        assert_eq!(
            t.tickets,
            vec![(140, "aB-1.x".to_string()), (141, "q\"z".to_string())]
        );
        let t = parse_tickets(" { \"extra\" : [1,{\"a\":2}], \"tickets\" : { } , \"slices\":[] } ")
            .unwrap();
        assert!(t.slices.is_empty() && t.tickets.is_empty());
        assert!(parse_tickets("").is_none());
        assert!(parse_tickets("{}").is_none());
        assert!(parse_tickets(r#"{"slices":[70000],"tickets":{}}"#).is_none());
        assert!(parse_tickets(r#"{"slices":[1],"tickets":{"x":"t"}}"#).is_none());
        assert!(parse_tickets(r#"{"slices":[1],"tickets":{"1":"t""#).is_none());
        assert!(parse_tickets(r#"{"slices":[1]}"#).is_none());
    }

    #[test]
    fn backoff_schedule() {
        let s: Vec<u64> = (0..8).map(|i| backoff_delay(i).as_secs()).collect();
        assert_eq!(s, vec![1, 2, 4, 8, 16, 30, 30, 30]);
        assert_eq!(backoff_delay(u32::MAX).as_secs(), 30);
    }

    #[test]
    fn slice_urls() {
        assert_eq!(
            slice_url("wss://h.example/ws/control", 7, "a+b").as_deref(),
            Some("wss://h.example/ws/slice/7?ticket=a%2Bb")
        );
        assert_eq!(
            slice_url("ws://127.0.0.1:4000/ws/control/?x=1", 0, "t").as_deref(),
            Some("ws://127.0.0.1:4000/ws/slice/0?ticket=t")
        );
        assert!(slice_url("ws://127.0.0.1:4000/ws", 0, "t").is_none());
        assert!(slice_url("127.0.0.1:4000", 0, "t").is_none());
    }

    #[test]
    fn args_defaults_and_values() {
        let c = parse_args(&[]).unwrap();
        assert!(!c.offline && c.token.is_none());
        assert_eq!(c.listen_addr, "127.0.0.1:1234");
        let name = crate::events::all()[0].name;
        // Scenario names can contain spaces ("Real time"), so pass the name as
        // one argument instead of splitting it with the whitespace helper.
        let mut argv = args("--offline --scenario");
        argv.push(name.to_string());
        argv.extend(args(
            "--utc 6.5 --day 100 --sfi 150 --time-scale 60 \
             --env city --fading none --lat 10 --lon -20 --call XY1ABC --token s3cret",
        ));
        let c = parse_args(&argv).unwrap();
        assert!(c.offline);
        assert_eq!(c.scenario.as_deref(), Some(name));
        assert_eq!(c.utc_hours, Some(6.5));
        assert_eq!(c.day_of_year, Some(100));
        assert_eq!(c.sfi, Some(150.0));
        assert_eq!(c.time_scale, 60.0);
        assert_eq!(c.env, Environment::City);
        assert!(c.fading.is_none());
        assert_eq!(c.callsign, "XY1ABC");
        assert_eq!((c.lat_deg, c.lon_deg), (10.0, -20.0));
        assert!(!format!("{c:?}").contains("s3cret"));
        assert_eq!(c.start_unix(), EPOCH_2026 + 99.0 * 86_400.0 + 6.5 * 3600.0);
    }

    #[test]
    fn args_errors() {
        for bad in [
            "--lat", "--lat x", "--lat 91", "--lon 181", "--bogus", "--fading loud", "--env moon",
            "--scenario nope-nope", "--utc 24", "--day 0", "--day 1.5", "--sfi 5",
            "--time-scale -1", "--server",
        ] {
            assert!(parse_args(&args(bad)).is_err(), "{bad}");
        }
        assert!(parse_args(&args("--help")).unwrap().help);
        assert!(parse_args(&args("--list-scenarios")).unwrap().list_scenarios);
    }
}
