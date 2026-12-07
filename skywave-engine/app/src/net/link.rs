// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Network layer of the app. UI-free: the UI sends [`NetCmd`]s and polls [`NetEvent`]s.
//!
//! API SUMMARY
//! - [`NetLink::connect`]`(NetConfig)` spawns a supervisor thread and returns at once.
//! - [`NetLink::send`]`(NetCmd)` never blocks (bounded queue, newest dropped when full).
//! - [`NetLink::poll`]`() -> Vec<NetEvent>` drains the event queue (bounded, oldest bulk
//!   events dropped first when the UI is slow). [`NetLink::error_count`] counts garbage frames.
//! - One control socket (HelloV2, pings every 10 s, reconnect with 1 to 30 s jittered
//!   exponential backoff) plus one reader thread per slice socket. Slice sockets open and close
//!   as `Notice` code 100 ticket sets arrive after each subscription change.
//! - Pure helpers: [`plan_slices`], [`parse_ticket_notice`], [`backoff_secs`], [`slice_url`].
//! - Dropping the [`NetLink`] stops the worker; reader threads are detached and exit when their
//!   socket next yields a frame or closes (the shared `WsConn` cannot interrupt a blocked read).
#![allow(dead_code)]

use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use onair_skywave::chat::Message;
use onair_skywave::protocol::{
    ClientMsg, ServerMsg, SliceItem, MAX_BATCH_FRAMES, MAX_CHAT, MAX_FRAME, MAX_KEY_EVENTS,
    MAX_SUB_SLICES, MAX_SUMMARY_SLICES, PROTOCOL_VERSION_MAX,
};
use onair_skywave::ws::{is_ws_url, WsConn};

/// Width of one slice in Hz: slice = floor(freq_hz / SLICE_HZ).
pub const SLICE_HZ: f64 = 50_000.0;
const PING_EVERY: Duration = Duration::from_secs(10);
const TICK: Duration = Duration::from_millis(50);
const EVENT_CAP: usize = 512;
const CMD_CAP: usize = 256;
const INBOUND_CAP: usize = 1024;
const MAX_TX_TEXT: usize = 255;

#[derive(Clone)]
pub struct NetConfig {
    pub control_url: String,
    pub call: String,
    pub token: Option<String>,
    pub lat: f64,
    pub lon: f64,
}

impl std::fmt::Debug for NetConfig {
    /// The token is never printed.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NetConfig")
            .field("control_url", &self.control_url)
            .field("call", &self.call)
            .field("token", &self.token.as_ref().map(|_| "<hidden>"))
            .finish()
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkState {
    Disconnected,
    Connecting,
    Connected,
    Reconnecting { in_secs: u32 },
    Failed(String),
}

#[derive(Clone, Debug)]
pub enum NetCmd {
    Subscribe(Vec<u16>),
    SubscribeSummary(Vec<u16>),
    Chat { channel: u8, text: String },
    TransmitStart { mode: u8, freq_hz: f64, power_w: f32, text: String },
    TransmitBatch { frames: Vec<(u32, Vec<u8>)> },
    /// More text for the running transmission (slice socket).
    TransmitText(String),
    KeyEvents { events: Vec<(u32, bool)> },
    TransmitStop,
    ReportSpot { tx_call: String, snr_db: f32, freq_hz: f64, mode: u8 },
    SetPosition(f64, f64),
    Ping,
    Disconnect,
}

#[derive(Clone, Debug)]
pub enum NetEvent {
    State(LinkState),
    Welcome { players: u32 },
    Sky(Vec<u8>),
    Slice { slice: u16, items: Vec<SliceItem> },
    Chat(Message),
    Spot(Vec<u8>),
    Notice { code: u16, text: String },
    Players(u32),
    Dropped { slice: u16, count: u16 },
    Latency(u32),
}

/// Slice set and tickets from a `Notice` code 100.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct TicketSet {
    pub slices: Vec<u16>,
    pub tickets: HashMap<u16, String>,
}

// ---------- pure helpers ----------

/// Slices covering `centre_hz +- rate_hz / 2`, ascending. When more than `max` are needed the
/// ones nearest the centre win.
pub fn plan_slices(centre_hz: f64, rate_hz: f64, max: usize) -> Vec<u16> {
    if !centre_hz.is_finite() || !rate_hz.is_finite() || rate_hz <= 0.0 || max == 0 {
        return Vec::new();
    }
    let lo = (centre_hz - rate_hz / 2.0).max(0.0);
    let hi = (centre_hz + rate_hz / 2.0).max(0.0);
    let top = f64::from(u16::MAX);
    let first = (lo / SLICE_HZ).floor().min(top);
    let last = ((hi / SLICE_HZ).ceil() - 1.0).max(first).min(top);
    let mut v: Vec<u16> = (first as u32..=last as u32).map(|n| n as u16).collect();
    if v.len() > max {
        let dist = |n: &u16| ((f64::from(*n) + 0.5) * SLICE_HZ - centre_hz).abs();
        v.sort_by(|a, b| dist(a).total_cmp(&dist(b)));
        v.truncate(max);
        v.sort_unstable();
    }
    v
}

/// Reconnect delay in whole seconds: 1, 2, 4, .. capped at 30, minus up to 25 % jitter from
/// `jitter_seed`. Always within 1..=30.
pub fn backoff_secs(attempt: u32, jitter_seed: u64) -> u32 {
    let base = (1u32 << attempt.min(5)).min(30);
    let mut z = jitter_seed
        .wrapping_add(u64::from(attempt))
        .wrapping_mul(0x9E37_79B9_7F4A_7C15);
    z ^= z >> 30;
    z = z.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z ^= z >> 27;
    z = z.wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    let frac = (z % 1000) as f64 / 1000.0;
    ((f64::from(base) * (0.75 + 0.25 * frac)).round() as u32).clamp(1, 30)
}

enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

struct JsonParser<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> JsonParser<'a> {
    fn ws(&mut self) {
        while matches!(self.b.get(self.i), Some(b' ' | b'\t' | b'\n' | b'\r')) {
            self.i += 1;
        }
    }

    fn eat(&mut self, c: u8) -> Option<()> {
        self.ws();
        if self.b.get(self.i) == Some(&c) {
            self.i += 1;
            Some(())
        } else {
            None
        }
    }

    fn lit(&mut self, word: &str, v: Json) -> Option<Json> {
        if self.b[self.i..].starts_with(word.as_bytes()) {
            self.i += word.len();
            Some(v)
        } else {
            None
        }
    }

    fn value(&mut self, depth: u32) -> Option<Json> {
        if depth > 16 {
            return None;
        }
        self.ws();
        match *self.b.get(self.i)? {
            b'{' => {
                self.i += 1;
                let mut out = Vec::new();
                if self.eat(b'}').is_some() {
                    return Some(Json::Obj(out));
                }
                loop {
                    self.ws();
                    let k = self.string()?;
                    self.eat(b':')?;
                    out.push((k, self.value(depth + 1)?));
                    if self.eat(b',').is_some() {
                        continue;
                    }
                    self.eat(b'}')?;
                    return Some(Json::Obj(out));
                }
            }
            b'[' => {
                self.i += 1;
                let mut out = Vec::new();
                if self.eat(b']').is_some() {
                    return Some(Json::Arr(out));
                }
                loop {
                    out.push(self.value(depth + 1)?);
                    if self.eat(b',').is_some() {
                        continue;
                    }
                    self.eat(b']')?;
                    return Some(Json::Arr(out));
                }
            }
            b'"' => self.string().map(Json::Str),
            b't' => self.lit("true", Json::Bool(true)),
            b'f' => self.lit("false", Json::Bool(false)),
            b'n' => self.lit("null", Json::Null),
            _ => self.number(),
        }
    }

    fn number(&mut self) -> Option<Json> {
        let s = self.i;
        while matches!(self.b.get(self.i), Some(b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E')) {
            self.i += 1;
        }
        std::str::from_utf8(&self.b[s..self.i])
            .ok()?
            .parse::<f64>()
            .ok()
            .filter(|n| n.is_finite())
            .map(Json::Num)
    }

    fn hex4(&mut self) -> Option<u32> {
        let h = self.b.get(self.i..self.i + 4)?;
        self.i += 4;
        u32::from_str_radix(std::str::from_utf8(h).ok()?, 16).ok()
    }

    fn string(&mut self) -> Option<String> {
        if self.b.get(self.i) != Some(&b'"') {
            return None;
        }
        self.i += 1;
        let mut out: Vec<u8> = Vec::new();
        loop {
            let c = *self.b.get(self.i)?;
            self.i += 1;
            match c {
                b'"' => return String::from_utf8(out).ok(),
                b'\\' => {
                    let e = *self.b.get(self.i)?;
                    self.i += 1;
                    let ch = match e {
                        b'"' => '"',
                        b'\\' => '\\',
                        b'/' => '/',
                        b'b' => '\u{8}',
                        b'f' => '\u{c}',
                        b'n' => '\n',
                        b'r' => '\r',
                        b't' => '\t',
                        b'u' => {
                            let mut cp = self.hex4()?;
                            if (0xD800..0xDC00).contains(&cp)
                                && self.b.get(self.i..self.i + 2) == Some(b"\\u")
                            {
                                self.i += 2;
                                let lo = self.hex4()?;
                                cp = 0x10000 + ((cp - 0xD800) << 10) + lo.wrapping_sub(0xDC00);
                            }
                            char::from_u32(cp).unwrap_or('\u{FFFD}')
                        }
                        _ => return None,
                    };
                    let mut buf = [0u8; 4];
                    out.extend_from_slice(ch.encode_utf8(&mut buf).as_bytes());
                }
                0..=0x1f => return None,
                _ => out.push(c),
            }
        }
    }
}

fn json_u16(j: &Json) -> Option<u16> {
    match j {
        Json::Num(n) if n.fract() == 0.0 && (0.0..=65535.0).contains(n) => Some(*n as u16),
        _ => None,
    }
}

/// Parse the text of a `Notice` code 100: `{"slices":[..],"tickets":{"n":"t"}}`. Extra keys
/// (`added`, `removed`) are ignored. `None` for anything malformed.
pub fn parse_ticket_notice(text: &str) -> Option<TicketSet> {
    let mut p = JsonParser { b: text.as_bytes(), i: 0 };
    let root = p.value(0)?;
    p.ws();
    if p.i != p.b.len() {
        return None;
    }
    let Json::Obj(fields) = root else { return None };
    let mut slices = None;
    let mut tickets = None;
    for (k, v) in fields {
        match (k.as_str(), v) {
            ("slices", Json::Arr(a)) => {
                slices = Some(a.iter().map(json_u16).collect::<Option<Vec<u16>>>()?)
            }
            ("tickets", Json::Obj(o)) => {
                let mut m = HashMap::new();
                for (n, t) in o {
                    let Json::Str(t) = t else { return None };
                    m.insert(n.parse::<u16>().ok()?, t);
                }
                tickets = Some(m);
            }
            ("slices" | "tickets", _) => return None,
            _ => {}
        }
    }
    Some(TicketSet { slices: slices?, tickets: tickets? })
}

fn pct_encode(s: &str) -> String {
    let mut out = String::new();
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

/// Slice socket URL from a `SliceTicket` path: `<scheme>://<authority><path>?ticket=<ticket>`.
/// The path must be a `/ws/slice/<n>` path; anything else is refused.
pub fn ticket_url(control_url: &str, path: &str, ticket: &str) -> Option<String> {
    if !path.starts_with("/ws/slice/") || path.contains(['?', '#', ' ']) {
        return None;
    }
    let (scheme, rest) = control_url.split_once("://")?;
    let authority = rest.split(['/', '?', '#']).next().filter(|a| !a.is_empty())?;
    Some(format!("{scheme}://{authority}{path}?ticket={}", pct_encode(ticket)))
}

/// Slice socket URL: `<scheme>://<authority>/ws/slice/<n>?ticket=<ticket>`.
pub fn slice_url(control_url: &str, slice: u16, ticket: &str) -> Option<String> {
    let (scheme, rest) = control_url.split_once("://")?;
    let authority = rest.split(['/', '?', '#']).next().filter(|a| !a.is_empty())?;
    Some(format!("{scheme}://{authority}/ws/slice/{slice}?ticket={}", pct_encode(ticket)))
}

fn truncate_utf8(s: &str, max: usize) -> &str {
    if s.len() <= max {
        return s;
    }
    let mut n = max;
    while !s.is_char_boundary(n) {
        n -= 1;
    }
    &s[..n]
}

fn clean_slices(v: &[u16], max: u16) -> Vec<u16> {
    let mut out: Vec<u16> = Vec::new();
    for n in v {
        if !out.contains(n) && out.len() < usize::from(max) {
            out.push(*n);
        }
    }
    out
}

// ---------- event queue ----------

struct EventQueue {
    q: Mutex<VecDeque<NetEvent>>,
    cap: usize,
}

impl EventQueue {
    fn new(cap: usize) -> Self {
        EventQueue { q: Mutex::new(VecDeque::new()), cap }
    }

    /// Push, dropping the oldest bulk event (or failing that the oldest event) when full.
    fn push(&self, ev: NetEvent) {
        let mut g = self.q.lock().unwrap_or_else(|p| p.into_inner());
        if g.len() >= self.cap {
            let bulk = g
                .iter()
                .position(|e| matches!(e, NetEvent::Slice { .. } | NetEvent::Sky(_) | NetEvent::Spot(_)));
            match bulk {
                Some(i) => {
                    g.remove(i);
                }
                None => {
                    g.pop_front();
                }
            }
        }
        g.push_back(ev);
    }

    fn drain(&self) -> Vec<NetEvent> {
        self.q.lock().unwrap_or_else(|p| p.into_inner()).drain(..).collect()
    }
}

// ---------- public handle ----------

pub struct NetLink {
    cmd_tx: SyncSender<NetCmd>,
    events: Arc<EventQueue>,
    stop: Arc<AtomicBool>,
    errors: Arc<AtomicU64>,
}

impl NetLink {
    pub fn connect(cfg: NetConfig) -> NetLink {
        let (cmd_tx, cmd_rx) = mpsc::sync_channel(CMD_CAP);
        let (in_tx, in_rx) = mpsc::sync_channel(INBOUND_CAP);
        let events = Arc::new(EventQueue::new(EVENT_CAP));
        let stop = Arc::new(AtomicBool::new(false));
        let errors = Arc::new(AtomicU64::new(0));
        let w = Worker {
            subs: Vec::new(),
            summary: Vec::new(),
            lat: cfg.lat,
            lon: cfg.lon,
            cfg,
            events: events.clone(),
            cmd_rx,
            stop: stop.clone(),
            errors: errors.clone(),
            in_tx,
            in_rx,
            slices: HashMap::new(),
            tx_slice: None,
            tx_start: None,
            tx_backlog: Vec::new(),
            next_gen: 1,
            last_state: None,
        };
        let spawned = thread::Builder::new().name("netlink".into()).spawn(move || w.run());
        if spawned.is_err() {
            events.push(NetEvent::State(LinkState::Failed("cannot start network thread".into())));
        }
        NetLink { cmd_tx, events, stop, errors }
    }

    /// Queue a command. Never blocks; dropped when the queue is full or the link has ended.
    pub fn send(&self, cmd: NetCmd) {
        let _ = self.cmd_tx.try_send(cmd);
    }

    /// Take everything that happened since the last poll.
    pub fn poll(&self) -> Vec<NetEvent> {
        self.events.drain()
    }

    /// Undecodable frames seen so far (each closed its socket).
    pub fn error_count(&self) -> u64 {
        self.errors.load(Ordering::Relaxed)
    }
}

impl Drop for NetLink {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

// ---------- worker ----------

enum Inbound {
    Ctl(u64, ServerMsg),
    CtlEnded(u64, String),
    Slice(u16, u64, ServerMsg),
    SliceEnded(u16, u64),
}

enum SessionEnd {
    Stop,
    Lost { reason: String, was_connected: bool },
}

struct SliceSock {
    gen: u64,
    stop: Arc<AtomicBool>,
}

struct Worker {
    cfg: NetConfig,
    events: Arc<EventQueue>,
    cmd_rx: Receiver<NetCmd>,
    stop: Arc<AtomicBool>,
    errors: Arc<AtomicU64>,
    in_tx: SyncSender<Inbound>,
    in_rx: Receiver<Inbound>,
    subs: Vec<u16>,
    summary: Vec<u16>,
    lat: f64,
    lon: f64,
    slices: HashMap<u16, SliceSock>,
    /// Transmit slice socket (send only) once its `SliceTicket` arrived.
    tx_slice: Option<WsConn>,
    /// The `TransmitStart` to replay on the transmit slice socket.
    tx_start: Option<ClientMsg>,
    /// Frames and key events sent before the transmit socket opened.
    tx_backlog: Vec<ClientMsg>,
    next_gen: u64,
    last_state: Option<LinkState>,
}

/// Read frames until the socket ends or `stop` is set. Returns why it ended.
/// How often a listening slice socket acknowledges what it received. The server treats a
/// listener that has not acknowledged for a second as slow and then forwards only the newest
/// voice frame of each batch, which turns speech into fragments.
const SLICE_ACK_EVERY: Duration = Duration::from_millis(250);

/// Read loop of a listening slice socket: like [`read_loop`], and acknowledges received data
/// regularly so the server keeps sending every frame.
fn listen_loop(
    conn: &WsConn,
    stop: &AtomicBool,
    errors: &AtomicU64,
    mut on_msg: impl FnMut(ServerMsg) -> bool,
) -> String {
    let ack = ClientMsg::Subscribe { slices: Vec::new() }.encode();
    let mut last_ack = Instant::now();
    read_loop(conn, stop, errors, |m| {
        if last_ack.elapsed() >= SLICE_ACK_EVERY {
            last_ack = Instant::now();
            // A failed ack only means the socket is closing; the read loop sees that next.
            let _ = conn.send(&ack);
        }
        on_msg(m)
    })
}

fn read_loop(
    conn: &WsConn,
    stop: &AtomicBool,
    errors: &AtomicU64,
    mut on_msg: impl FnMut(ServerMsg) -> bool,
) -> String {
    loop {
        if stop.load(Ordering::Relaxed) {
            return "stopped".into();
        }
        match conn.recv() {
            Ok(b) => match ServerMsg::decode(&b) {
                Ok(m) => {
                    if !on_msg(m) {
                        return "receiver gone".into();
                    }
                }
                Err(e) => {
                    errors.fetch_add(1, Ordering::Relaxed);
                    return format!("bad message: {e:?}");
                }
            },
            Err(e) => return e.to_string(),
        }
    }
}

impl Worker {
    fn set_state(&mut self, s: LinkState) {
        if self.last_state.as_ref() != Some(&s) {
            self.last_state = Some(s.clone());
            self.events.push(NetEvent::State(s));
        }
    }

    fn stopped(&self) -> bool {
        self.stop.load(Ordering::SeqCst)
    }

    fn run(mut self) {
        if !is_ws_url(&self.cfg.control_url) {
            self.set_state(LinkState::Failed("control URL must start with ws:// or wss://".into()));
            return;
        }
        let mut attempt = 0u32;
        loop {
            if self.stopped() {
                break;
            }
            self.set_state(LinkState::Connecting);
            match self.session() {
                SessionEnd::Stop => break,
                SessionEnd::Lost { was_connected, reason } => {
                    // The reason can name the server: only with the diagnostic switch on.
                    if std::env::var_os("SKYWAVE_NETLOG").is_some() {
                        eprintln!("network: link lost: {reason}");
                    }
                    if was_connected {
                        attempt = 0;
                    }
                    let secs = backoff_secs(attempt, seed());
                    attempt = attempt.saturating_add(1);
                    self.set_state(LinkState::Reconnecting { in_secs: secs });
                    if !self.wait(secs) {
                        break;
                    }
                }
            }
        }
        self.close_all_slices();
        self.set_state(LinkState::Disconnected);
    }

    /// Sleep `secs` while still taking subscription commands. False when asked to stop.
    fn wait(&mut self, secs: u32) -> bool {
        let end = Instant::now() + Duration::from_secs(u64::from(secs));
        while Instant::now() < end {
            if self.stopped() {
                return false;
            }
            while let Ok(cmd) = self.cmd_rx.try_recv() {
                match cmd {
                    NetCmd::Disconnect => return false,
                    NetCmd::Subscribe(v) => self.subs = clean_slices(&v, MAX_SUB_SLICES),
                    NetCmd::SubscribeSummary(v) => {
                        self.summary = clean_slices(&v, MAX_SUMMARY_SLICES)
                    }
                    NetCmd::SetPosition(a, b) => {
                        self.lat = a;
                        self.lon = b;
                    }
                    _ => {}
                }
            }
            thread::sleep(TICK);
        }
        // Stale messages from the dead session are discarded by generation.
        while self.in_rx.try_recv().is_ok() {}
        true
    }

    fn close_all_slices(&mut self) {
        self.tx_slice = None;
        self.tx_start = None;
        self.tx_backlog.clear();
        for (_, s) in self.slices.drain() {
            s.stop.store(true, Ordering::SeqCst);
        }
    }

    fn send_msg(&self, conn: &WsConn, m: &ClientMsg) -> Result<(), String> {
        conn.send(&m.encode()).map_err(|e| e.to_string())
    }

    fn session(&mut self) -> SessionEnd {
        let conn = match WsConn::connect(&self.cfg.control_url) {
            Ok(c) => c,
            Err(e) => return SessionEnd::Lost { reason: e.to_string(), was_connected: false },
        };
        if self.stopped() {
            return SessionEnd::Stop;
        }
        let gen = self.next_gen;
        self.next_gen += 1;
        let reader_stop = Arc::new(AtomicBool::new(false));
        {
            let (conn, stop, errors, tx) =
                (conn.clone(), reader_stop.clone(), self.errors.clone(), self.in_tx.clone());
            let tx2 = tx.clone();
            let _ = thread::Builder::new().name("netlink-ctl".into()).spawn(move || {
                let why = read_loop(&conn, &stop, &errors, |m| match tx.try_send(
                    Inbound::Ctl(gen, m),
                ) {
                    Err(mpsc::TrySendError::Disconnected(_)) => false,
                    _ => true,
                });
                let _ = tx2.send(Inbound::CtlEnded(gen, why));
            });
        }
        let end = self.drive(&conn, gen);
        reader_stop.store(true, Ordering::SeqCst);
        self.close_all_slices();
        // Wake a reader blocked in recv so it notices the stop flag.
        let _ = conn.send(&ClientMsg::Ping { nonce: 0 }.encode());
        end
    }

    fn drive(&mut self, conn: &WsConn, gen: u64) -> SessionEnd {
        let hello = ClientMsg::HelloV2 {
            version: PROTOCOL_VERSION_MAX,
            callsign: self.cfg.call.clone(),
            token: self.cfg.token.clone().unwrap_or_default(),
        };
        if let Err(reason) = self.send_msg(conn, &hello) {
            return SessionEnd::Lost { reason, was_connected: false };
        }
        let mut connected = false;
        let mut last_ping = Instant::now();
        let mut nonce = 0u32;
        let mut pings: HashMap<u32, Instant> = HashMap::new();
        loop {
            if self.stopped() {
                return SessionEnd::Stop;
            }
            while let Ok(cmd) = self.cmd_rx.try_recv() {
                if matches!(cmd, NetCmd::Disconnect) {
                    return SessionEnd::Stop;
                }
                if matches!(cmd, NetCmd::Ping) {
                    if connected {
                        nonce = nonce.wrapping_add(1);
                        pings.insert(nonce, Instant::now());
                        if let Err(reason) = self.send_msg(conn, &ClientMsg::Ping { nonce }) {
                            return SessionEnd::Lost { reason, was_connected: connected };
                        }
                    }
                    continue;
                }
                if let Err(reason) = self.handle_cmd(conn, cmd, connected) {
                    return SessionEnd::Lost { reason, was_connected: connected };
                }
            }
            if connected && last_ping.elapsed() >= PING_EVERY {
                last_ping = Instant::now();
                nonce = nonce.wrapping_add(1);
                if pings.len() > 16 {
                    pings.clear();
                }
                pings.insert(nonce, Instant::now());
                if let Err(reason) = self.send_msg(conn, &ClientMsg::Ping { nonce }) {
                    return SessionEnd::Lost { reason, was_connected: connected };
                }
            }
            match self.in_rx.recv_timeout(TICK) {
                Ok(Inbound::Ctl(g, msg)) if g == gen => {
                    if let Err(reason) = self.on_ctl(conn, msg, &mut connected, &mut pings) {
                        return SessionEnd::Lost { reason, was_connected: connected };
                    }
                }
                Ok(Inbound::CtlEnded(g, reason)) if g == gen => {
                    return SessionEnd::Lost { reason, was_connected: connected };
                }
                Ok(Inbound::Slice(n, g, msg)) => {
                    if self.slices.get(&n).map(|s| s.gen) == Some(g) {
                        self.dispatch(msg);
                    }
                }
                Ok(Inbound::SliceEnded(n, g)) => {
                    if self.slices.get(&n).map(|s| s.gen) == Some(g) {
                        self.slices.remove(&n);
                    }
                }
                Ok(_) | Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => {
                    return SessionEnd::Lost { reason: "worker channel closed".into(), was_connected: connected }
                }
            }
        }
    }

    fn handle_cmd(&mut self, conn: &WsConn, cmd: NetCmd, connected: bool) -> Result<(), String> {
        match cmd {
            NetCmd::Subscribe(v) => {
                self.subs = clean_slices(&v, MAX_SUB_SLICES);
                self.prune_slices();
                if connected {
                    self.send_msg(conn, &ClientMsg::Subscribe { slices: self.subs.clone() })?;
                }
            }
            NetCmd::SubscribeSummary(v) => {
                self.summary = clean_slices(&v, MAX_SUMMARY_SLICES);
                if connected {
                    self.send_msg(
                        conn,
                        &ClientMsg::SubscribeSummary { slices: self.summary.clone() },
                    )?;
                }
            }
            NetCmd::SetPosition(lat, lon) => {
                self.lat = lat;
                self.lon = lon;
                if connected {
                    self.send_msg(conn, &ClientMsg::SetPosition { lat_deg: lat, lon_deg: lon })?;
                }
            }
            _ if !connected => {}
            NetCmd::Chat { channel, text } => {
                let text = truncate_utf8(&text, MAX_CHAT).to_string();
                self.send_msg(conn, &ClientMsg::Chat { channel, text })?;
            }
            NetCmd::TransmitStart { mode, freq_hz, power_w, text } => {
                let text = truncate_utf8(&text, MAX_TX_TEXT).to_string();
                let m = ClientMsg::TransmitStart { mode, freq_hz, power_w, text };
                self.tx_slice = None;
                self.tx_backlog.clear();
                self.tx_start = Some(m.clone());
                self.send_msg(conn, &m)?;
            }
            NetCmd::TransmitBatch { frames } => {
                let ok: Vec<(u32, Vec<u8>)> =
                    frames.into_iter().filter(|(_, f)| f.len() <= MAX_FRAME).collect();
                for c in ok.chunks(usize::from(MAX_BATCH_FRAMES)) {
                    self.tx_send(ClientMsg::TransmitFrameBatch { frames: c.to_vec() });
                }
            }
            NetCmd::KeyEvents { events } => {
                for c in events.chunks(usize::from(MAX_KEY_EVENTS)) {
                    self.tx_send(ClientMsg::KeyEvents { events: c.to_vec() });
                }
            }
            NetCmd::TransmitText(_) => {}
            NetCmd::TransmitStop => {
                if let Some(c) = &self.tx_slice {
                    let _ = c.send(&ClientMsg::TransmitStop.encode());
                }
                self.tx_slice = None;
                self.tx_start = None;
                self.tx_backlog.clear();
                self.send_msg(conn, &ClientMsg::TransmitStop)?
            }
            NetCmd::ReportSpot { tx_call, snr_db, freq_hz, mode } => {
                self.send_msg(conn, &ClientMsg::ReportSpot { tx_call, snr_db, freq_hz, mode })?;
            }
            NetCmd::Ping | NetCmd::Disconnect => {}
        }
        Ok(())
    }

    fn on_ctl(
        &mut self,
        conn: &WsConn,
        msg: ServerMsg,
        connected: &mut bool,
        pings: &mut HashMap<u32, Instant>,
    ) -> Result<(), String> {
        match msg {
            ServerMsg::Welcome { station_count, .. } => {
                *connected = true;
                self.set_state(LinkState::Connected);
                self.events.push(NetEvent::Welcome { players: station_count });
                self.send_msg(
                    conn,
                    &ClientMsg::SetPosition { lat_deg: self.lat, lon_deg: self.lon },
                )?;
                if !self.subs.is_empty() {
                    self.send_msg(conn, &ClientMsg::Subscribe { slices: self.subs.clone() })?;
                }
                if !self.summary.is_empty() {
                    self.send_msg(
                        conn,
                        &ClientMsg::SubscribeSummary { slices: self.summary.clone() },
                    )?;
                }
            }
            ServerMsg::Pong { nonce } => {
                if let Some(t) = pings.remove(&nonce) {
                    let ms = t.elapsed().as_millis().min(u128::from(u32::MAX)) as u32;
                    self.events.push(NetEvent::Latency(ms));
                }
            }
            ServerMsg::SliceTicket { slice, role, ticket, path, .. } => {
                self.on_slice_ticket(slice, role, &ticket, &path)
            }
            ServerMsg::Notice { code: 100, text } => match parse_ticket_notice(&text) {
                Some(ts) => self.apply_tickets(ts),
                None => self.events.push(NetEvent::Notice { code: 100, text }),
            },
            other => self.dispatch(other),
        }
        Ok(())
    }

    /// Turn a server message into a UI event.
    fn dispatch(&mut self, msg: ServerMsg) {
        let ev = match msg {
            ServerMsg::ChatBroadcast { channel, from, text, utc_secs } => {
                NetEvent::Chat(Message { channel, from, text, utc_secs })
            }
            ServerMsg::Spot { report } => NetEvent::Spot(report),
            ServerMsg::Notice { code, text } => NetEvent::Notice { code, text },
            ServerMsg::Players { count } => NetEvent::Players(count),
            ServerMsg::SkyState { bytes } => NetEvent::Sky(bytes),
            ServerMsg::SliceBatch { slice, items } => NetEvent::Slice { slice, items },
            ServerMsg::Dropped { slice, count } => NetEvent::Dropped { slice, count },
            _ => return,
        };
        self.events.push(ev);
    }

    /// A `SliceTicket`: open a listen socket for a wanted slice, or the transmit socket.
    fn on_slice_ticket(&mut self, slice: u16, role: u8, ticket: &str, path: &str) {
        let Some(url) = ticket_url(&self.cfg.control_url, path, ticket) else { return };
        if role == 1 {
            let Ok(conn) = WsConn::connect(&url) else { return };
            if let Some(m) = &self.tx_start {
                if conn.send(&m.encode()).is_err() {
                    return;
                }
            }
            for m in self.tx_backlog.drain(..) {
                if conn.send(&m.encode()).is_err() {
                    return;
                }
            }
            self.tx_slice = Some(conn);
            return;
        }
        if !self.subs.contains(&slice) && !self.summary.contains(&slice) {
            return;
        }
        self.open_listen(slice, url);
    }

    /// Close listen sockets for slices no longer subscribed.
    fn prune_slices(&mut self) {
        let gone: Vec<u16> = self
            .slices
            .keys()
            .copied()
            .filter(|n| !self.subs.contains(n) && !self.summary.contains(n))
            .collect();
        for n in gone {
            if let Some(s) = self.slices.remove(&n) {
                s.stop.store(true, Ordering::SeqCst);
            }
        }
    }

    /// Send on the transmit slice socket, or queue until its ticket arrives.
    fn tx_send(&mut self, m: ClientMsg) {
        if let Some(c) = &self.tx_slice {
            if c.send(&m.encode()).is_err() {
                self.tx_slice = None;
            }
            return;
        }
        if self.tx_start.is_some() && self.tx_backlog.len() < 256 {
            self.tx_backlog.push(m);
        }
    }

    fn open_listen(&mut self, n: u16, url: String) {
        if self.slices.contains_key(&n) {
            return;
        }
        let gen = self.next_gen;
        self.next_gen += 1;
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, errors, st) = (self.in_tx.clone(), self.errors.clone(), stop.clone());
        let spawned = thread::Builder::new().name(format!("netlink-slice-{n}")).spawn(move || {
            if let Ok(conn) = WsConn::connect(&url) {
                listen_loop(&conn, &st, &errors, |m| {
                    !matches!(
                        tx.try_send(Inbound::Slice(n, gen, m)),
                        Err(mpsc::TrySendError::Disconnected(_))
                    )
                });
            }
            let _ = tx.try_send(Inbound::SliceEnded(n, gen));
        });
        if spawned.is_ok() {
            self.slices.insert(n, SliceSock { gen, stop });
        }
    }

    fn apply_tickets(&mut self, ts: TicketSet) {
        let gone: Vec<u16> =
            self.slices.keys().copied().filter(|n| !ts.slices.contains(n)).collect();
        for n in gone {
            if let Some(s) = self.slices.remove(&n) {
                s.stop.store(true, Ordering::SeqCst);
            }
        }
        for n in &ts.slices {
            if self.slices.contains_key(n) {
                continue;
            }
            let Some(ticket) = ts.tickets.get(n) else { continue };
            let Some(url) = slice_url(&self.cfg.control_url, *n, ticket) else { continue };
            let gen = self.next_gen;
            self.next_gen += 1;
            let stop = Arc::new(AtomicBool::new(false));
            let (tx, errors, st, n) = (self.in_tx.clone(), self.errors.clone(), stop.clone(), *n);
            let spawned = thread::Builder::new().name(format!("netlink-slice-{n}")).spawn(move || {
                if let Ok(conn) = WsConn::connect(&url) {
                    listen_loop(&conn, &st, &errors, |m| {
                        // Drop when the supervisor is behind; never block here.
                        !matches!(
                            tx.try_send(Inbound::Slice(n, gen, m)),
                            Err(mpsc::TrySendError::Disconnected(_))
                        )
                    });
                }
                let _ = tx.try_send(Inbound::SliceEnded(n, gen));
            });
            if spawned.is_ok() {
                self.slices.insert(n, SliceSock { gen, stop });
            }
        }
    }
}

fn seed() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(12345)
}

// ---------- tests ----------

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::{TcpListener, TcpStream};

    #[test]
    fn ticket_urls() {
        assert_eq!(
            ticket_url("wss://h.example/ws", "/ws/slice/280", "a+b").as_deref(),
            Some("wss://h.example/ws/slice/280?ticket=a%2Bb")
        );
        assert!(ticket_url("wss://h.example/ws", "/evil?x=1", "t").is_none());
        assert!(ticket_url("nonsense", "/ws/slice/1", "t").is_none());
    }

    #[test]
    fn plan_slices_single_and_span() {
        assert_eq!(plan_slices(14_025_000.0, 2_000.0, 8), vec![280]);
        // 14.0 MHz centre, 100 kHz wide: spans slices 279 and 280.
        assert_eq!(plan_slices(14_000_000.0, 100_000.0, 8), vec![279, 280]);
    }

    #[test]
    fn plan_slices_boundary_exclusive() {
        // Upper edge exactly on a slice boundary does not pull in the next slice.
        assert_eq!(plan_slices(7_025_000.0, 50_000.0, 8), vec![140]);
    }

    #[test]
    fn plan_slices_caps_to_nearest() {
        let v = plan_slices(10_000_000.0, 1_000_000.0, 3);
        assert_eq!(v.len(), 3);
        assert!(v.contains(&200) || v.contains(&199));
        assert!(v.windows(2).all(|w| w[0] < w[1]));
    }

    #[test]
    fn plan_slices_degenerate() {
        assert!(plan_slices(f64::NAN, 1.0, 4).is_empty());
        assert!(plan_slices(1e6, 0.0, 4).is_empty());
        assert!(plan_slices(1e6, 1e3, 0).is_empty());
        assert_eq!(plan_slices(0.0, 10_000.0, 4), vec![0]);
        assert_eq!(plan_slices(1e12, 1e3, 4), vec![65535]);
    }

    #[test]
    fn ticket_notice_parses() {
        let t = parse_ticket_notice(
            r#" {"slices":[280, 281],"added":[281],"removed":[],"tickets":{"281":"ab.c+d"}} "#,
        )
        .unwrap();
        assert_eq!(t.slices, vec![280, 281]);
        assert_eq!(t.tickets.get(&281).map(String::as_str), Some("ab.c+d"));
        assert_eq!(t.tickets.len(), 1);
    }

    #[test]
    fn ticket_notice_escapes_and_empty() {
        let t = parse_ticket_notice(r#"{"slices":[],"tickets":{"1":"a\"b\\cA😀"}}"#)
            .unwrap();
        assert_eq!(t.tickets[&1], "a\"b\\cA\u{1F600}");
        assert!(parse_ticket_notice(r#"{"slices":[],"tickets":{}}"#).unwrap().slices.is_empty());
    }

    #[test]
    fn ticket_notice_rejects_garbage() {
        for bad in [
            "",
            "[]",
            "{",
            r#"{"slices":[1]}"#,
            r#"{"tickets":{}}"#,
            r#"{"slices":[70000],"tickets":{}}"#,
            r#"{"slices":[1.5],"tickets":{}}"#,
            r#"{"slices":[1],"tickets":{"x":"t"}}"#,
            r#"{"slices":[1],"tickets":{"1":5}}"#,
            r#"{"slices":[],"tickets":{}} trailing"#,
        ] {
            assert!(parse_ticket_notice(bad).is_none(), "accepted {bad:?}");
        }
    }

    #[test]
    fn backoff_grows_and_caps() {
        assert_eq!(backoff_secs(0, 1), 1);
        for seed in 0..50u64 {
            let mut prev_base = 0;
            for a in 0..12u32 {
                let s = backoff_secs(a, seed);
                assert!((1..=30).contains(&s));
                let base = (1u32 << a.min(5)).min(30);
                assert!(s <= base && f64::from(s) >= f64::from(base) * 0.75 - 0.5);
                assert!(base >= prev_base);
                prev_base = base;
            }
        }
        assert!(backoff_secs(10, 7) >= 22);
    }

    #[test]
    fn backoff_jitter_varies_and_is_deterministic() {
        let set: std::collections::HashSet<u32> = (0..200).map(|s| backoff_secs(5, s)).collect();
        assert!(set.len() > 3);
        assert_eq!(backoff_secs(4, 99), backoff_secs(4, 99));
    }

    #[test]
    fn slice_url_builds_from_origin() {
        assert_eq!(
            slice_url("wss://host.example:8443/ws/control?x=1", 280, "a+b/c").unwrap(),
            "wss://host.example:8443/ws/slice/280?ticket=a%2Bb%2Fc"
        );
        assert_eq!(
            slice_url("ws://127.0.0.1:9", 0, "t").unwrap(),
            "ws://127.0.0.1:9/ws/slice/0?ticket=t"
        );
        assert!(slice_url("nonsense", 1, "t").is_none());
    }

    #[test]
    fn utf8_truncation_and_slice_cleanup() {
        assert_eq!(truncate_utf8("héllo", 2), "h");
        assert_eq!(truncate_utf8("abc", 10), "abc");
        assert_eq!(clean_slices(&[3, 3, 1, 2, 9], 3), vec![3, 1, 2]);
    }

    #[test]
    fn event_queue_drops_oldest_bulk_first() {
        let q = EventQueue::new(3);
        q.push(NetEvent::State(LinkState::Connected));
        q.push(NetEvent::Sky(vec![1]));
        q.push(NetEvent::Players(1));
        q.push(NetEvent::Players(2));
        let v = q.drain();
        assert_eq!(v.len(), 3);
        assert!(matches!(v[0], NetEvent::State(LinkState::Connected)));
        assert!(!v.iter().any(|e| matches!(e, NetEvent::Sky(_))));
        assert!(q.drain().is_empty());
    }

    #[test]
    fn bad_url_fails_without_retry() {
        let link = NetLink::connect(cfg("http://example.com/ws"));
        let evs = collect(&link, |e| matches!(e, NetEvent::State(LinkState::Failed(_))), 3);
        assert!(evs.iter().any(|e| matches!(e, NetEvent::State(LinkState::Failed(_)))));
    }

    #[test]
    fn refused_connection_goes_reconnecting() {
        let port = {
            let l = TcpListener::bind("127.0.0.1:0").unwrap();
            l.local_addr().unwrap().port()
        };
        let link = NetLink::connect(cfg(&format!("ws://127.0.0.1:{port}/ws/control")));
        let evs =
            collect(&link, |e| matches!(e, NetEvent::State(LinkState::Reconnecting { .. })), 5);
        assert!(matches!(evs[0], NetEvent::State(LinkState::Connecting)));
        assert!(evs
            .iter()
            .any(|e| matches!(e, NetEvent::State(LinkState::Reconnecting { in_secs: 1..=30 }))));
    }

    #[test]
    fn loopback_hello_welcome_and_state_transitions() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            handshake(&mut s);
            let hello = ClientMsg::decode(&read_frame(&mut s).unwrap()).unwrap();
            assert_eq!(
                hello,
                ClientMsg::HelloV2 {
                    version: PROTOCOL_VERSION_MAX,
                    callsign: "W1AW".into(),
                    token: "tok".into()
                }
            );
            write_frame(&mut s, &ServerMsg::Welcome { version: 3, station_count: 7 }.encode());
            let pos = ClientMsg::decode(&read_frame(&mut s).unwrap()).unwrap();
            assert_eq!(pos, ClientMsg::SetPosition { lat_deg: 51.5, lon_deg: -0.1 });
            write_frame(&mut s, &ServerMsg::Players { count: 9 }.encode());
            // Hold the socket open until the client goes away.
            s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            while read_frame(&mut s).is_some() {}
        });
        let mut c = cfg(&format!("ws://127.0.0.1:{port}/ws/control"));
        c.token = Some("tok".into());
        let link = NetLink::connect(c);
        let evs = collect(&link, |e| matches!(e, NetEvent::Players(9)), 5);
        let states: Vec<&LinkState> = evs
            .iter()
            .filter_map(|e| if let NetEvent::State(s) = e { Some(s) } else { None })
            .collect();
        assert_eq!(states, vec![&LinkState::Connecting, &LinkState::Connected]);
        assert!(evs.iter().any(|e| matches!(e, NetEvent::Welcome { players: 7 })));
        drop(link);
        // The server loop ends once the client socket closes or its read times out.
        server.join().unwrap();
    }

    // -- test helpers: a tiny WebSocket server (tungstenite is not a dependency of the app) --

    fn cfg(url: &str) -> NetConfig {
        NetConfig {
            control_url: url.into(),
            call: "W1AW".into(),
            token: None,
            lat: 51.5,
            lon: -0.1,
        }
    }

    /// Poll until `done` matches an event or `secs` pass. Returns every event seen.
    fn collect(link: &NetLink, done: impl Fn(&NetEvent) -> bool, secs: u64) -> Vec<NetEvent> {
        let end = Instant::now() + Duration::from_secs(secs);
        let mut all = Vec::new();
        while Instant::now() < end {
            let got = link.poll();
            let hit = got.iter().any(&done);
            all.extend(got);
            if hit {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        all
    }

    fn sha1(data: &[u8]) -> [u8; 20] {
        let mut h: [u32; 5] = [0x6745_2301, 0xEFCD_AB89, 0x98BA_DCFE, 0x1032_5476, 0xC3D2_E1F0];
        let mut msg = data.to_vec();
        msg.push(0x80);
        while msg.len() % 64 != 56 {
            msg.push(0);
        }
        msg.extend_from_slice(&((data.len() as u64) * 8).to_be_bytes());
        for chunk in msg.chunks(64) {
            let mut w = [0u32; 80];
            for i in 0..16 {
                w[i] = u32::from_be_bytes([chunk[4 * i], chunk[4 * i + 1], chunk[4 * i + 2], chunk[4 * i + 3]]);
            }
            for i in 16..80 {
                w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
            }
            let [mut a, mut b, mut c, mut d, mut e] = h;
            for (i, wi) in w.iter().enumerate() {
                let (f, k) = match i {
                    0..=19 => ((b & c) | (!b & d), 0x5A82_7999u32),
                    20..=39 => (b ^ c ^ d, 0x6ED9_EBA1),
                    40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1B_BCDC),
                    _ => (b ^ c ^ d, 0xCA62_C1D6),
                };
                let t = a
                    .rotate_left(5)
                    .wrapping_add(f)
                    .wrapping_add(e)
                    .wrapping_add(k)
                    .wrapping_add(*wi);
                e = d;
                d = c;
                c = b.rotate_left(30);
                b = a;
                a = t;
            }
            for (x, y) in h.iter_mut().zip([a, b, c, d, e]) {
                *x = x.wrapping_add(y);
            }
        }
        let mut out = [0u8; 20];
        for (i, x) in h.iter().enumerate() {
            out[4 * i..4 * i + 4].copy_from_slice(&x.to_be_bytes());
        }
        out
    }

    fn base64(data: &[u8]) -> String {
        const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let mut s = String::new();
        for c in data.chunks(3) {
            let n = (u32::from(c[0]) << 16)
                | (u32::from(*c.get(1).unwrap_or(&0)) << 8)
                | u32::from(*c.get(2).unwrap_or(&0));
            s.push(T[(n >> 18) as usize & 63] as char);
            s.push(T[(n >> 12) as usize & 63] as char);
            s.push(if c.len() > 1 { T[(n >> 6) as usize & 63] as char } else { '=' });
            s.push(if c.len() > 2 { T[n as usize & 63] as char } else { '=' });
        }
        s
    }

    #[test]
    fn test_helpers_match_rfc6455() {
        let hex: String = sha1(b"abc").iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(hex, "a9993e364706816aba3e25717850c26c9cd0d89d");
        let accept = base64(&sha1(b"dGhlIHNhbXBsZSBub25jZQ==258EAFA5-E914-47DA-95CA-C5AB0DC85B11"));
        assert_eq!(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
    }

    fn handshake(s: &mut TcpStream) {
        let mut head = Vec::new();
        let mut b = [0u8; 1];
        while !head.ends_with(b"\r\n\r\n") {
            s.read_exact(&mut b).unwrap();
            head.push(b[0]);
        }
        let head = String::from_utf8(head).unwrap();
        let key = head
            .lines()
            .find_map(|l| {
                let (k, v) = l.split_once(':')?;
                k.eq_ignore_ascii_case("sec-websocket-key").then(|| v.trim().to_string())
            })
            .unwrap();
        let accept = base64(&sha1(format!("{key}258EAFA5-E914-47DA-95CA-C5AB0DC85B11").as_bytes()));
        write!(
            s,
            "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n"
        )
        .unwrap();
    }

    /// Next binary payload from the client (masked frames, no fragmentation). None on close/EOF.
    fn read_frame(s: &mut TcpStream) -> Option<Vec<u8>> {
        loop {
            let mut h = [0u8; 2];
            s.read_exact(&mut h).ok()?;
            let op = h[0] & 0x0f;
            let mut len = usize::from(h[1] & 0x7f);
            if len == 126 {
                let mut l = [0u8; 2];
                s.read_exact(&mut l).ok()?;
                len = usize::from(u16::from_be_bytes(l));
            }
            let mut mask = [0u8; 4];
            s.read_exact(&mut mask).ok()?;
            let mut p = vec![0u8; len];
            s.read_exact(&mut p).ok()?;
            for (i, b) in p.iter_mut().enumerate() {
                *b ^= mask[i % 4];
            }
            match op {
                2 => return Some(p),
                8 => return None,
                _ => {} // ping/pong/text: skip
            }
        }
    }

    fn write_frame(s: &mut TcpStream, payload: &[u8]) {
        let mut f = vec![0x82u8];
        if payload.len() < 126 {
            f.push(payload.len() as u8);
        } else {
            f.push(126);
            f.extend_from_slice(&(payload.len() as u16).to_be_bytes());
        }
        f.extend_from_slice(payload);
        s.write_all(&f).unwrap();
    }
}
