// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! What is kept of the server link, and server address helpers. No GUI: shared by the
//! app and by the headless `skywave-engine` helper.

use std::collections::HashMap;

use onair_skywave::chat::Message;
use onair_skywave::geo::LatLon;
use onair_skywave::protocol::SliceItem;
use onair_skywave::reports::Report;
use onair_skywave::sky_state::{self, SkyState};

use crate::net::link::{LinkState, NetEvent};

/// Set in the station id of every remote transmitter.
pub const REMOTE_ID_FLAG: u32 = 0x8000_0000;

/// Most slice items kept for the engine when nothing drains them.
const KEEP_ITEMS: usize = 4000;

const KEEP_CHAT: usize = 300;

const KEEP_SPOTS: usize = 200;

/// What the window shows: the connecting screen, the live app, or the live app frozen with a
/// "link lost" banner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gate {
    Connecting,
    Live,
    LinkLost,
}

/// `connected`: the link is up. `fresh`: a sky state arrived on this link. `has_sky`: a sky
/// state was ever received (so there is a last known state to show frozen).
pub fn gate(connected: bool, fresh: bool, has_sky: bool) -> Gate {
    if connected && fresh {
        Gate::Live
    } else if has_sky {
        Gate::LinkLost
    } else {
        Gate::Connecting
    }
}

/// The control socket lives at `/ws/control`. Players give the server address as `wss://host/ws`
/// (or just the host), so map it to the control path.
pub fn control_url_for(url: &str) -> String {
    let t = url.trim().trim_end_matches('/');
    if t.ends_with("/ws/control") {
        return t.to_string();
    }
    if let Some(base) = t.strip_suffix("/ws") {
        return format!("{base}/ws/control");
    }
    let rest = t.split_once("://").map(|(_, r)| r).unwrap_or("");
    if rest.contains('/') {
        t.to_string()
    } else {
        format!("{t}/ws/control")
    }
}

/// Check a server address typed by the player and return it trimmed.
pub fn normalize_server_url(s: &str) -> Result<String, String> {
    let t = s.trim();
    if t.is_empty() {
        return Err("Type a server address like wss://example.org/ws.".to_string());
    }
    if !onair_skywave::ws::is_ws_url(t) {
        return Err("The address must start with ws:// or wss://.".to_string());
    }
    let rest = t.split_once("://").map(|(_, r)| r).unwrap_or("");
    if rest.is_empty() || rest.starts_with('/') || t.chars().any(|c| c.is_whitespace()) {
        return Err("That address has no host name.".to_string());
    }
    Ok(t.to_string())
}

/// `wss://host/ws` -> `https://host`, `ws://h:1/ws` -> `http://h:1`.
pub fn http_base(ws_url: &str) -> Option<String> {
    let (scheme, rest) = ws_url.trim().split_once("://")?;
    let scheme = match scheme {
        "wss" => "https",
        "ws" => "http",
        _ => return None,
    };
    let host = rest.split('/').next().filter(|h| !h.is_empty())?;
    Some(format!("{scheme}://{host}"))
}

/// A human transmitter heard through the server.
#[derive(Clone, Debug, PartialEq)]
pub struct RemoteTx {
    pub call: String,
    pub mode: u8,
    pub freq_hz: f64,
    pub power_w: f32,
    pub pos: LatLon,
    pub text: String,
}

/// Station id of another player's transmitter: the top bit is set, so it can never be
/// the id of a fixed or computer-run station (those have the top bit clear).
pub fn remote_station_id(tx_id: u32) -> u32 {
    REMOTE_ID_FLAG | tx_id
}

/// `SKYWAVE_NETLOG=1` prints transmit starts and stops, sent and heard, to the terminal.
pub(crate) fn netlog() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SKYWAVE_NETLOG").is_ok())
}

/// Everything the UI shows about the connection, updated from [`NetEvent`]s.
#[derive(Default)]
pub struct NetState {
    pub link: Option<LinkState>,
    pub players: u32,
    pub ping_ms: Option<u32>,
    pub sky: Option<SkyState>,
    pub remote: HashMap<u32, RemoteTx>,
    pub spots: Vec<Report>,
    pub notices: Vec<(u16, String)>,
    /// Chat waiting for the Messages panel.
    pub chat_inbox: Vec<Message>,
    /// Everything other players sent, in order, waiting for the engine.
    pub slice_outbox: Vec<SliceItem>,
    /// Set when the link dropped: the engine silences other players.
    pub link_dropped: bool,
    pub sky_dirty: bool,
    /// Connection attempts since the last successful connect.
    pub attempts: u32,
    /// A sky state arrived on the current link.
    pub sky_fresh: bool,
}

impl NetState {
    pub fn apply(&mut self, ev: NetEvent) {
        match ev {
            NetEvent::State(s) => {
                match &s {
                    LinkState::Connecting if !matches!(self.link, Some(LinkState::Connecting)) => {
                        self.attempts = self.attempts.saturating_add(1)
                    }
                    LinkState::Connected => self.attempts = 0,
                    _ => {}
                }
                if !matches!(s, LinkState::Connected) {
                    self.sky_fresh = false;
                    self.ping_ms = None;
                    self.remote.clear();
                    self.slice_outbox.clear();
                    if matches!(self.link, Some(LinkState::Connected)) {
                        self.link_dropped = true;
                    }
                }
                self.link = Some(s);
            }
            NetEvent::Welcome { players } | NetEvent::Players(players) => self.players = players,
            NetEvent::Latency(ms) => self.ping_ms = Some(ms),
            NetEvent::Sky(bytes) => {
                if let Some(s) = sky_state::decode(&bytes) {
                    self.sky = Some(s);
                    self.sky_fresh = true;
                    self.sky_dirty = true;
                }
            }
            NetEvent::Chat(m) => {
                self.chat_inbox.push(m);
                if self.chat_inbox.len() > KEEP_CHAT {
                    self.chat_inbox.remove(0);
                }
            }
            NetEvent::Spot(b) => {
                if let Some(r) = onair_skywave::spotter::from_server_spot(&b) {
                    self.spots.push(r);
                    if self.spots.len() > KEEP_SPOTS {
                        self.spots.remove(0);
                    }
                }
            }
            NetEvent::Notice { code, text } => {
                self.notices.push((code, text));
                if self.notices.len() > 20 {
                    self.notices.remove(0);
                }
            }
            NetEvent::Slice { items, .. } => {
                for it in items {
                    self.apply_item(&it);
                    self.slice_outbox.push(it);
                }
                if self.slice_outbox.len() > KEEP_ITEMS {
                    let extra = self.slice_outbox.len() - KEEP_ITEMS;
                    self.slice_outbox.drain(..extra);
                }
            }
            NetEvent::Dropped { .. } => {}
        }
    }

    fn apply_item(&mut self, it: &SliceItem) {
        if netlog() {
            match it {
                SliceItem::TxStart { tx_id, call, mode, freq_hz, .. } => eprintln!("net: heard start id {tx_id} {call} mode {mode} {freq_hz} Hz"),
                SliceItem::TxStop { tx_id } => eprintln!("net: heard stop id {tx_id}"),
                _ => {}
            }
        }
        match it {
            SliceItem::TxStart { tx_id, call, mode, freq_hz, power_w, lat_e4, lon_e4 } => {
                self.remote.insert(
                    *tx_id,
                    RemoteTx {
                        call: call.clone(),
                        mode: *mode,
                        freq_hz: *freq_hz,
                        power_w: *power_w,
                        pos: LatLon::new(f64::from(*lat_e4) / 1e4, f64::from(*lon_e4) / 1e4),
                        text: String::new(),
                    },
                );
            }
            SliceItem::Text { tx_id, text } => {
                if let Some(t) = self.remote.get_mut(tx_id) {
                    t.text = text.clone();
                }
            }
            SliceItem::TxStop { tx_id } => {
                self.remote.remove(tx_id);
            }
            SliceItem::Audio { .. } | SliceItem::Key { .. } => {}
        }
    }

    pub fn is_online(&self) -> bool {
        matches!(self.link, Some(LinkState::Connected))
    }

    pub fn gate(&self) -> Gate {
        gate(self.is_online(), self.sky_fresh, self.sky.is_some())
    }
}
