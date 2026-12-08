// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The glue the app kept in its window code: OnAir's messages to the signal thread and the
//! server link, and what comes back from both.

use std::collections::HashSet;
use std::io::{BufReader, Read, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use onair_skywave::ai::world::PlayerContact;
use onair_skywave::antenna::{Antenna, AntennaKind};
use onair_skywave::cplx::C;
use onair_skywave::geo::LatLon;
use onair_skywave::live::{LiveWeather, Source};
use onair_skywave::noise::Environment;
use onair_skywave::path_model::Endpoint;
use onair_skywave::sky_state::{self, SkyState};
use serde_json::{json, Value};

use crate::air::{Meta, SharedAir, OWN_ID};
use crate::chan::{limits, Source as TxSource};
use crate::engine::iq::TICK;
use crate::engine::world::mode_name;
use crate::engine::world_thread::{unix_now, WorldCmd};
use onair_skywave::protocol::ClientMsg;
use crate::frame::{iq_payload, read_frame, tx_iq_from_payload, write_frame, KIND_IQ, KIND_JSON, KIND_TX_IQ};
use crate::key::Keyer;
use crate::lists;
use crate::net::state::{control_url_for, http_base, normalize_server_url};
use crate::relay::{Event, Out, Refusal, Relay};
use crate::rx::{noise_dbm, settings_for, Rx, DEFAULT_RATE_HZ};
use crate::signin::{self, Failure, Why};
use crate::sites::{self, Site, SITES};
use crate::tx::Upload;

/// Fastest transmit stream the relay carries; faster signals are "wide".
const MAX_IQ_RATE: f64 = 625_000.0;
const MAX_PARAMS: usize = 4096;
const MAX_TX_TIME: Duration = Duration::from_secs(600);
/// Connect as a listener if OnAir sends no `configure` this long after the start.
const CONFIGURE_WAIT: Duration = Duration::from_secs(2);
const STATUS_EVERY: Duration = Duration::from_millis(250);
const LISTS_EVERY: Duration = Duration::from_secs(1);
const SKY_EVERY: Duration = Duration::from_secs(10);
/// The server caches `/sky`; asking more often gains nothing.
const SKY_FETCH_EVERY: Duration = Duration::from_secs(60);
/// Most `listen` windows the server reads.
const MAX_WINDOWS: usize = 10;
/// A first link that has not joined after this long is reported as unreachable.
const JOIN_WAIT: Duration = Duration::from_secs(10);

enum Input {
    Json(Value),
    Iq(Vec<C>),
    /// From another program on the IQ port; `None`: it stopped.
    Ext(Option<Vec<C>>),
    /// Answer of the guest sign-in for this callsign.
    Guest(String, Result<String, Failure>),
    /// Body of `GET /sky`.
    Sky(Vec<u8>),
    Closed,
}

/// `SKYWAVE_SERVER`, else the address built in. Never printed.
fn server_url() -> Option<String> {
    let env = std::env::var("SKYWAVE_SERVER").ok();
    env.as_deref()
        .and_then(|e| normalize_server_url(e).ok())
        .or_else(|| option_env!("SKYWAVE_DEFAULT_SERVER").and_then(|d| normalize_server_url(d).ok()))
}

/// The file with this device's key: `SKYWAVE_DEVICE_KEY_FILE`, else the user's config directory.
fn device_key_path() -> Option<PathBuf> {
    let var = |n| std::env::var_os(n).filter(|v| !v.is_empty()).map(PathBuf::from);
    if let Some(p) = var("SKYWAVE_DEVICE_KEY_FILE") {
        return Some(p);
    }
    let dir = if cfg!(windows) {
        var("APPDATA")?
    } else if cfg!(target_os = "macos") {
        var("HOME")?.join("Library/Application Support")
    } else {
        var("XDG_CONFIG_HOME").or_else(|| Some(var("HOME")?.join(".config")))?
    };
    Some(dir.join("onair-skywave").join("device.key"))
}

/// The random key that lets this device take its guest callsign back; made once. `None` if it
/// cannot be stored, since a key that is forgotten claims nothing.
fn device_key(path: &Path) -> Option<String> {
    let read = || {
        let k = std::fs::read_to_string(path).ok()?.trim().to_string();
        (k.len() == 64 && k.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))).then_some(k)
    };
    if let Some(k) = read() {
        return Some(k);
    }
    let mut raw = [0u8; 32];
    getrandom::getrandom(&mut raw).ok()?;
    let key: String = raw.iter().map(|b| format!("{b:02x}")).collect();
    std::fs::create_dir_all(path.parent()?).ok()?;
    // Written aside and linked into place, so two engines starting together agree on one key.
    let tmp = path.with_extension(format!("tmp{}", &key[..8]));
    let mut open = std::fs::OpenOptions::new();
    open.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut open, 0o600);
    open.open(&tmp).ok()?.write_all(key.as_bytes()).ok()?;
    if std::fs::hard_link(&tmp, path).is_err() && read().is_none() {
        let _ = std::fs::rename(&tmp, path); // a damaged file, or no hard links here
    }
    let _ = std::fs::remove_file(&tmp);
    read()
}

/// `GET /sky`: the sky state, encoded.
fn fetch_sky(url: &str) -> Option<Vec<u8>> {
    let res = ureq::get(&format!("{}/sky", http_base(url)?)).timeout(Duration::from_secs(5)).call().ok()?;
    let mut body = Vec::new();
    res.into_reader().take(65_536).read_to_end(&mut body).ok()?;
    Some(body)
}

/// The `listen` message: what OnAir and the rtl_tcp programs are tuned to, as [centre, rate].
fn listen_message(site: &str, tuned: impl Iterator<Item = (f64, f64)>) -> Value {
    let windows: Vec<[f64; 2]> = tuned.take(MAX_WINDOWS).map(|(c, r)| [c - r / 2.0, c + r / 2.0]).collect();
    json!({"type": "listen", "site": site, "windows": windows})
}

/// The user's own station (transmit side) and what reception it was set up for.
#[derive(Clone, Debug, PartialEq)]
pub struct Station {
    pub pos: LatLon,
    pub antenna: String,
    pub height_m: f64,
    pub azimuth_deg: f64,
    pub power_w: f64,
    pub site: &'static str,
    pub noise: Environment,
}

impl Default for Station {
    fn default() -> Self {
        Station { pos: LatLon::new(51.5, -0.1), antenna: "dipole".into(), height_m: 10.0, azimuth_deg: 0.0, power_w: 100.0, site: "europe", noise: Environment::Residential }
    }
}

impl Station {
    pub fn configure(&mut self, m: &Value) {
        if let (Some(lat), Some(lon)) = (m["lat"].as_f64(), m["lon"].as_f64()) {
            self.pos = LatLon::new(lat.clamp(-90.0, 90.0), lon.clamp(-180.0, 180.0));
        }
        if let Some(a) = m["antenna"].as_str() {
            self.antenna = a.chars().take(32).collect();
        }
        let num = |k: &str, old: f64| m[k].as_f64().filter(|v| v.is_finite()).unwrap_or(old);
        self.height_m = num("antennaHeightM", self.height_m).clamp(0.5, 500.0);
        self.azimuth_deg = num("antennaAzimuthDeg", self.azimuth_deg);
        self.power_w = num("powerW", self.power_w).max(0.0);
        if let Some(s) = m["rxSite"].as_str() {
            self.site = sites::find(s).id;
        }
        if let Some(n) = m["noise"].as_str() {
            self.noise = match n.to_ascii_lowercase().as_str() {
                "city" => Environment::City,
                "rural" => Environment::Rural,
                "quiet" => Environment::QuietRural,
                _ => Environment::Residential,
            };
        }
    }
}

pub fn antenna(name: &str, height_m: f64, azimuth_deg: f64, freq_hz: f64) -> Antenna {
    let kind = match name.to_ascii_lowercase().as_str() {
        "isotropic" => AntennaKind::Isotropic,
        "vertical" => AntennaKind::QuarterWaveVertical,
        "yagi" | "yagi3" => AntennaKind::Yagi3El,
        "longwire" => AntennaKind::LongWire,
        "loop" => AntennaKind::MagneticLoop,
        _ => AntennaKind::HalfWaveDipole,
    };
    Antenna { kind, height_wavelengths: (height_m * freq_hz / 299_792_458.0).clamp(0.02, 3.0), azimuth_deg }
}

/// A `txStart` (from OnAir) or `txBegin` (from the relay) checked against the limits.
/// Power is clamped; too wide is refused.
pub fn tx_meta(m: &Value, from: &str, station: &Station) -> Result<Meta, &'static str> {
    let freq = m["freqHz"].as_f64().filter(|f| f.is_finite() && *f > 0.0).ok_or("No transmit frequency.")?;
    let (max_bw, max_w) = limits(freq);
    let bandwidth = m["bandwidthHz"].as_f64().unwrap_or(3000.0);
    if !(bandwidth > 0.0 && bandwidth <= max_bw) {
        return Err("This signal is wider than the limit for its frequency.");
    }
    if let Some(why) = crate::chan::uplink_refusal(freq, bandwidth) {
        return Err(why);
    }
    let rate = m["sampleRate"].as_f64().unwrap_or(48_000.0);
    let wide = m["wide"].as_bool().unwrap_or(false);
    if !wide && !(rate >= 1000.0 && rate <= MAX_IQ_RATE) {
        return Err("The sample rate must be 1000 to 625000, or the signal sent as wide.");
    }
    let params = match &m["params"] {
        Value::Null => "{}".to_string(),
        p => p.to_string(),
    };
    if params.len() > MAX_PARAMS {
        return Err("The mode settings are too large.");
    }
    let num = |k: &str, or: f64| m[k].as_f64().filter(|v| v.is_finite()).unwrap_or(or);
    let height = num("antennaHeightM", station.height_m);
    let source = TxSource {
        freq_hz: freq,
        power_w: num("powerW", station.power_w).clamp(0.0, max_w),
        pos: LatLon::new(num("lat", station.pos.lat_deg), num("lon", station.pos.lon_deg)),
        antenna: antenna(m["antenna"].as_str().unwrap_or(&station.antenna), height, num("antennaAzimuthDeg", station.azimuth_deg), freq),
        height_m: height,
    };
    let mode_id = m["modeId"].as_str().unwrap_or("").chars().take(64).collect();
    Ok(Meta { from: from.chars().take(16).collect(), mode_id, params, bandwidth_hz: bandwidth, sample_rate: rate, wide, source })
}

/// The code the computer-run stations know a mode by. `psk` is OnAir's name for PSK31.
fn mode_code(mode_id: &str) -> Option<u8> {
    Some(match mode_id {
        "cw" => 0,
        "am" => 1,
        "usb" => 2,
        "lsb" => 3,
        "ft8" => 6,
        "wspr" => 7,
        "rtty" => 8,
        "psk" | "psk31" => 9,
        _ => return None,
    })
}

/// What the computer-run stations hear of a `txStart`: the typed text, if any, from the
/// user's own place and antenna. Stays in this process.
fn own_tx(m: &Value, meta: &Meta) -> Option<WorldCmd> {
    let mut text = m["text"].as_str().unwrap_or("");
    let mut end = text.len().min(255);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    text = &text[..end];
    let s = &meta.source;
    let start = ClientMsg::TransmitStart { mode: mode_code(&meta.mode_id)?, freq_hz: s.freq_hz, power_w: s.power_w as f32, text: text.into() };
    let from = Endpoint { pos: s.pos, power_w: s.power_w, antenna: s.antenna, site: None };
    Some(WorldCmd::OwnTx { msgs: vec![start], call: meta.from.clone(), from })
}

/// `log`: a contact a computer-run station made with the user.
fn log_message(c: &PlayerContact) -> Value {
    json!({"type": "log", "call": c.bot_call, "mode": mode_name(c.mode).to_ascii_lowercase(), "freqHz": c.freq_hz,
        "rstSent": c.rst_sent, "rstRcvd": c.rst_rcvd, "grid": c.bot_grid.clone().unwrap_or_default(), "timeMs": (c.utc * 1000.0).round() as i64})
}

/// `txBegin` for the relay.
fn tx_begin(m: &Meta, st: &Station, sample_rate: f64) -> Value {
    json!({
        "type": "txBegin", "freqHz": m.source.freq_hz, "bandwidthHz": m.bandwidth_hz, "sampleRate": sample_rate,
        "powerW": m.source.power_w, "modeId": m.mode_id, "wide": m.wide,
        "params": serde_json::from_str::<Value>(&m.params).unwrap_or_else(|_| json!({})),
        "lat": m.source.pos.lat_deg, "lon": m.source.pos.lon_deg, "antenna": st.antenna,
        "antennaHeightM": st.height_m, "antennaAzimuthDeg": st.azimuth_deg,
    })
}

struct OwnTx {
    meta: Meta,
    up: Upload,
    started: Instant,
    /// Mode "cw": the samples are made here from `txKey`.
    keyer: Option<Keyer>,
}

fn weather_from_sky(s: &SkyState) -> LiveWeather {
    LiveWeather {
        sfi: s.sfi,
        ssn: s.ssn,
        k_index: s.k_index,
        a_index: s.a_index,
        xray_flux_wm2: [3.0e-7, 1.0e-6, 1.0e-5, 1.0e-4][usize::from(s.flare.min(3))],
        proton_pfu: f64::from(s.proton_flux_pfu),
        fetched_unix: s.unix_secs,
        source: Source::Live,
    }
}

struct Control {
    out: SyncSender<(u8, Vec<u8>)>,
    inbox: Sender<Input>,
    rx: Rx,
    air: SharedAir,
    centre_hz: f64,
    rate_hz: f64,
    server: Option<String>,
    relay: Option<Relay>,
    /// The server accepted the join on the current link.
    joined: bool,
    /// A link was up and is gone.
    lost: bool,
    /// Why the last try to connect failed.
    refused: Option<Refusal>,
    sky: Option<SkyState>,
    sky_fetched: Option<Instant>,
    /// The last `listen` sent on this link.
    listening: Value,
    station: Station,
    call: String,
    token: Option<String>,
    /// No link until the guest sign-in answers.
    signing_in: bool,
    /// A guest sign-in request is in flight.
    asking: bool,
    /// Why there is no token.
    problem: Option<Why>,
    retry_at: Option<Instant>,
    /// Passing failures in a row.
    tries: u32,
    /// A rejected token was already replaced once.
    renewed: bool,
    /// When the link was started.
    linking_since: Instant,
    /// This device's key file, and a token made by hand for servers without guest sign-in.
    key_file: Option<PathBuf>,
    by_hand: Option<String>,
    wanted_connect: bool,
    humans: u32,
    tx: Option<OwnTx>,
    /// The running transmission comes from the IQ port.
    ext: bool,
    /// Refused or stopped: not keyed again until the program has stopped.
    ext_blocked: bool,
    /// 0: not listening.
    iq_port: u16,
    /// Last transmit frequency since the last `tune`.
    sent_hz: Option<f64>,
    /// Wide transmissions announced to OnAir.
    wide: HashSet<u64>,
    weather: Option<LiveWeather>,
    kinds: std::collections::HashMap<String, &'static str>,
    sky_at: Option<Instant>,
}

impl Control {
    fn new(out: SyncSender<(u8, Vec<u8>)>, inbox: Sender<Input>, air: SharedAir, server: Option<String>) -> Control {
        let station = Station::default();
        Control {
            out,
            inbox,
            rx: Rx::new(sites::find(station.site), station.noise, 7.1e6, DEFAULT_RATE_HZ, air.clone()),
            air,
            centre_hz: 7.1e6,
            rate_hz: DEFAULT_RATE_HZ,
            server,
            relay: None,
            joined: false,
            lost: false,
            refused: None,
            sky: None,
            sky_fetched: None,
            listening: Value::Null,
            station,
            call: String::new(),
            token: None,
            signing_in: false,
            asking: false,
            problem: None,
            retry_at: None,
            tries: 0,
            renewed: false,
            linking_since: Instant::now(),
            key_file: None,
            by_hand: None,
            wanted_connect: false,
            humans: 0,
            tx: None,
            ext: false,
            ext_blocked: false,
            iq_port: 0,
            sent_hz: None,
            wide: HashSet::new(),
            weather: None,
            kinds: lists::world_kinds(),
            sky_at: None,
        }
    }

    fn say(&self, v: Value) {
        let _ = self.out.send((KIND_JSON, v.to_string().into_bytes()));
    }

    fn error(&self, text: &str) {
        self.say(json!({"type": "error", "text": text}));
    }

    fn online(&self) -> bool {
        self.joined
    }

    fn can_transmit(&self) -> bool {
        self.online() && self.token.is_some()
    }

    fn site(&self) -> &'static Site {
        sites::find(self.station.site)
    }

    fn retune(&mut self) {
        let site = self.site();
        self.rx.set(site, self.station.noise, self.centre_hz, self.rate_hz);
        self.centre_hz = self.rx.settings.center_hz;
        self.rate_hz = self.rx.settings.rate_hz;
    }

    fn disconnect(&mut self) {
        self.tx_stop();
        self.relay = None;
        self.refused = None;
        self.air.lock().unwrap().clear_others();
        (self.joined, self.lost, self.sky_fetched, self.listening) = (false, false, None, Value::Null);
    }

    fn connect(&mut self) {
        self.wanted_connect = true;
        if self.signing_in {
            return;
        }
        self.disconnect();
        let Some(url) = self.server.clone() else {
            self.error("No server is configured in this build.");
            return;
        };
        let relay_url = control_url_for(&url).replace("/ws/control", "/relay");
        self.linking_since = Instant::now();
        self.relay = Some(Relay::start(relay_url, self.token.clone().unwrap_or_default()));
    }

    /// Get a token before linking.
    fn sign_in(&mut self) {
        if self.server.is_none() {
            return self.connect();
        }
        self.signing_in = true;
        self.ask();
    }

    /// Ask for the guest token; the answer comes back as `Input::Guest`.
    fn ask(&mut self) {
        let Some(url) = self.server.clone() else { return };
        (self.asking, self.retry_at) = (true, None);
        let (call, inbox) = (self.call.clone(), self.inbox.clone());
        let (key_file, by_hand) = (self.key_file.clone(), self.by_hand.clone());
        thread::spawn(move || {
            let key = key_file.and_then(|p| device_key(&p));
            let token = signin::guest_token(&url, &call, key.as_deref()).or_else(|f| by_hand.ok_or(f));
            let _ = inbox.send(Input::Guest(call, token));
        });
    }

    fn guest(&mut self, call: &str, answer: Result<String, Failure>) {
        if !self.asking || call != self.call {
            return;
        }
        self.asking = false;
        let waiting = std::mem::take(&mut self.signing_in);
        match answer {
            Ok(token) => {
                (self.token, self.problem, self.tries) = (Some(token), None, 0);
                self.connect();
            }
            Err(f) => {
                self.fail(f.why);
                self.retry_at = match f.why {
                    Why::Unreachable | Why::ServerError => {
                        self.tries += 1;
                        Some(Instant::now() + signin::backoff(self.tries - 1))
                    }
                    Why::RateLimited => f.wait.map(|w| Instant::now() + w),
                    _ => None,
                };
                if waiting {
                    self.connect();
                }
            }
        }
    }

    /// Keep the reason for `status`, and say it once.
    fn fail(&mut self, why: Why) {
        if self.problem != Some(why) {
            self.problem = Some(why);
            self.error(why.text());
        }
    }

    /// Try again if a passing failure left us without a token. `link_up` does not wait for the
    /// backoff, but nothing shortens the server's rate limit.
    fn retry(&mut self, link_up: bool) {
        let Some(why) = self.problem.filter(|w| w.may_pass()) else { return };
        if self.asking || self.token.is_some() {
            return;
        }
        let due = self.retry_at.is_some_and(|t| Instant::now() >= t);
        let early = link_up && (why != Why::RateLimited || self.retry_at.is_none());
        if due || early {
            self.ask();
        }
    }

    /// The server refused the token when we joined. Replace it once, then stay a listener.
    fn token_refused(&mut self, text: &str) {
        self.token = None;
        // The link would go on joining with the same token.
        self.disconnect();
        if text == "token banned" {
            self.fail(Why::Banned);
        } else if !self.renewed {
            self.renewed = true;
            return self.sign_in();
        } else {
            self.fail(Why::TokenRejected);
        }
        self.connect();
    }

    /// `reasonCode` and `reason` of `status`: empty when all is well or still on the way.
    fn why_not(&self) -> (&'static str, &'static str) {
        if self.server.is_none() {
            (Why::Unreachable.code(), "No server is configured.")
        } else if let Some(r) = self.refused.as_ref().filter(|_| !self.joined) {
            (r.code, r.reason)
        } else if let Some(w) = self.problem {
            (w.code(), w.text())
        } else if self.lost {
            (Why::Unreachable.code(), "The link was lost; trying again.")
        } else if self.wanted_connect && !self.signing_in && self.call.is_empty() {
            (Why::CallsignInvalid.code(), Why::CallsignInvalid.text())
        } else if !self.joined && self.relay.is_some() && self.linking_since.elapsed() >= JOIN_WAIT {
            (Why::Unreachable.code(), Why::Unreachable.text())
        } else {
            ("", "")
        }
    }

    fn configure(&mut self, m: &Value) {
        let before = self.station.clone();
        self.station.configure(m);
        if self.station != before {
            self.retune();
        }
        let call = m["callsign"].as_str().map(|c| c.trim().to_ascii_uppercase());
        let call = call.unwrap_or_else(|| self.call.clone());
        if call != self.call {
            self.call = call.clone();
            self.token = None;
            (self.signing_in, self.asking, self.renewed) = (false, false, false);
            (self.problem, self.retry_at, self.tries) = (None, None, 0);
            self.disconnect();
            self.wanted_connect = true;
            if call.is_empty() {
                self.connect();
            } else {
                self.sign_in();
            }
        } else if !self.wanted_connect {
            self.connect();
        }
    }

    /// Tell the server what is tuned, when it changed. Audio comes only for these windows.
    fn listen(&mut self) {
        if self.relay.is_none() || !self.joined {
            return;
        }
        let own = std::iter::once((self.centre_hz, self.rate_hz));
        let m = listen_message(self.station.site, own.chain(self.air.lock().unwrap().rtl.values().copied()));
        if let (Some(r), true) = (&self.relay, m != self.listening) {
            r.send(Out::Json(m.clone()));
            self.listening = m;
        }
    }

    fn tx_start(&mut self, m: &Value) {
        if !self.can_transmit() {
            self.error("Transmitting needs a callsign the server accepts and a live connection.");
            return;
        }
        let meta = match tx_meta(m, &self.call, &self.station) {
            Ok(meta) => meta,
            Err(e) => return self.error(e),
        };
        self.tx_stop();
        // A new own wide signal is announced afresh.
        if self.wide.remove(&OWN_ID) {
            self.say(json!({"type": "wideEnd", "id": OWN_ID.to_string()}));
        }
        // A wide signal sends no samples, so its rate stays as it is.
        let up = Upload::new(meta.sample_rate, if meta.wide { meta.sample_rate } else { meta.bandwidth_hz });
        if let Some(r) = &self.relay {
            r.send(Out::Json(tx_begin(&meta, &self.station, up.rate)));
        }
        // The own signal reaches the receive site like anybody else's, unless switched off.
        if m["monitor"].as_bool().unwrap_or(true) {
            self.air.lock().unwrap().begin(OWN_ID, meta.clone());
        }
        if let Some(cmd) = own_tx(m, &meta) {
            self.rx.world(cmd);
        }
        self.sent_hz = Some(meta.source.freq_hz);
        let keyer = (meta.mode_id == "cw" && !meta.wide).then(|| Keyer::new(meta.sample_rate));
        self.tx = Some(OwnTx { meta, up, started: Instant::now(), keyer });
    }

    /// The carrier up to now, so a key change takes effect where it happened.
    fn keyed(&mut self) {
        let Some(t) = self.tx.as_mut() else { return };
        let Some(k) = t.keyer.as_mut() else { return };
        let s = k.until(t.started.elapsed());
        self.send_samples(s);
    }

    fn tx_key(&mut self, down: bool) {
        self.keyed();
        if let Some(k) = self.tx.as_mut().and_then(|t| t.keyer.as_mut()) {
            k.down = down;
        }
    }

    /// Samples from OnAir. They replace the keyer, so a `cw` sent as samples is not doubled.
    fn tx_iq(&mut self, samples: Vec<C>) {
        if self.ext {
            return;
        }
        if let Some(t) = self.tx.as_mut() {
            t.keyer = None;
        }
        self.send_samples(samples);
    }

    /// Samples from the IQ port key a transmission on the user's transmit frequency, unless
    /// the app itself is transmitting.
    fn ext_iq(&mut self, samples: Option<Vec<C>>) {
        let Some(samples) = samples else {
            if self.ext {
                self.tx_stop();
            }
            self.ext_blocked = false;
            return;
        };
        if self.ext_blocked || !self.can_transmit() || (self.tx.is_some() && !self.ext) {
            return;
        }
        if self.tx.is_none() {
            let hz = self.sent_hz.unwrap_or(self.centre_hz);
            self.tx_start(&json!({"freqHz": hz, "sampleRate": crate::extiq::RATE, "bandwidthHz": crate::extiq::RATE, "modeId": "iq"}));
            self.ext = self.tx.is_some();
            self.ext_blocked = !self.ext;
        }
        self.send_samples(samples);
    }

    fn send_samples(&mut self, samples: Vec<C>) {
        let Some(t) = self.tx.as_mut() else { return };
        if t.meta.wide {
            return;
        }
        self.air.lock().unwrap().push(OWN_ID, &samples);
        for b in t.up.push(&samples) {
            if let Some(r) = &self.relay {
                r.send(Out::Chunk(b));
            }
        }
    }

    fn tx_stop(&mut self) {
        let Some(mut t) = self.tx.take() else { return };
        self.ext = false;
        if let Some(r) = &self.relay {
            if let Some(b) = t.up.finish() {
                r.send(Out::Chunk(b));
            }
            r.send(Out::Json(json!({"type": "txEnd"})));
        }
        self.air.lock().unwrap().end(OWN_ID);
    }

    /// Returns false on `quit`.
    fn message(&mut self, m: &Value) -> bool {
        match m["type"].as_str().unwrap_or("") {
            "configure" => self.configure(m),
            "tune" => {
                self.sent_hz = None;
                self.centre_hz = m["centerHz"].as_f64().unwrap_or(self.centre_hz);
                self.rate_hz = m["rateHz"].as_f64().filter(|r| *r > 0.0).unwrap_or(DEFAULT_RATE_HZ);
                self.retune();
            }
            "txStart" => self.tx_start(m),
            "txKey" => self.tx_key(m["down"].as_bool().unwrap_or(false)),
            "txStop" => {
                self.ext_blocked |= self.ext;
                self.tx_stop();
            }
            "chat" => {
                let channel = m["room"].as_str().and_then(|r| r.parse::<u8>().ok()).filter(|c| *c <= 9).unwrap_or(0);
                let text = m["text"].as_str().unwrap_or("").to_string();
                match &self.relay {
                    Some(r) if self.online() && !text.is_empty() => r.send(Out::Json(json!({"type": "chat", "room": channel, "text": text}))),
                    _ => self.error("Chat needs a live connection."),
                }
            }
            "mute" => {
                let call: String = m["callsign"].as_str().unwrap_or("").chars().take(16).collect();
                let muted = &mut self.air.lock().unwrap().muted;
                if !m["muted"].as_bool().unwrap_or(false) {
                    muted.remove(&call);
                } else if !call.is_empty() && muted.len() < 1000 {
                    muted.insert(call);
                }
            }
            "quit" => return false,
            _ => {}
        }
        true
    }

    fn relay_events(&mut self) {
        let Some(r) = &self.relay else { return };
        let events: Vec<Event> = r.poll().collect();
        for e in events {
            if !self.relay_event(e) {
                break; // the rest came from a link that is gone
            }
        }
    }

    /// Returns false when the event ended this link.
    fn relay_event(&mut self, e: Event) -> bool {
        match e {
            Event::Refused(why) => self.refused = Some(why),
            Event::Up => {
                self.refused = None;
                self.listening = Value::Null;
                if let (Some(r), Some(t)) = (&self.relay, &mut self.tx) {
                    // The new link has not counted the listeners yet.
                    t.up.audience = None;
                    r.send(Out::Json(tx_begin(&t.meta, &self.station, t.up.rate)));
                }
                self.retry(true);
            }
            Event::Down => {
                self.lost |= self.joined;
                self.joined = false;
                self.tx_stop();
                self.air.lock().unwrap().clear_others();
            }
            Event::Samples(id, seq, s) => self.air.lock().unwrap().push_at(u64::from(id), seq, &s),
            Event::Json(m) => {
                let id = m["id"].as_u64().filter(|i| *i < OWN_ID);
                match (m["type"].as_str().unwrap_or(""), id) {
                    ("txBegin", Some(id)) => {
                        // Their station, not ours, where the message says nothing.
                        if let Ok(meta) = tx_meta(&m, m["from"].as_str().unwrap_or("?"), &Station::default()) {
                            self.air.lock().unwrap().begin(id, meta);
                        }
                    }
                    ("txEnd", Some(id)) => self.air.lock().unwrap().end(id),
                    ("online", _) => {
                        self.joined = true;
                        self.lost = false;
                        self.renewed &= self.token.is_none();
                        self.set_humans(m["count"].as_u64().unwrap_or(0) as u32);
                    }
                    ("chat", _) => self.say(m),
                    ("audience", _) => {
                        if let Some(t) = &mut self.tx {
                            t.up.audience = Some(m["count"].as_u64().unwrap_or(0));
                        }
                    }
                    // Nothing is on air: drop it without a `txEnd`.
                    ("error", _) if m["code"] == "txRefused" => {
                        self.tx = None;
                        self.ext_blocked |= std::mem::take(&mut self.ext);
                        self.air.lock().unwrap().end(OWN_ID);
                        self.error(m["text"].as_str().unwrap_or("The server refused the transmission."));
                    }
                    ("error", _) => {
                        let text = m["text"].as_str().unwrap_or("refused");
                        self.error(&format!("Server: {text}"));
                        if text.starts_with("token ") && self.token.is_some() {
                            self.token_refused(text);
                            return false;
                        }
                    }
                    _ => {}
                }
            }
        }
        true
    }

    /// `wideBegin` and `wideEnd` for transmissions too wide to carry as samples.
    fn wide_signals(&mut self) {
        let air = self.air.lock().unwrap();
        let mut now = HashSet::new();
        let mut say = Vec::new();
        for (id, m) in air.on_air() {
            // The own one comes back only from the satellite.
            if !m.wide || air.silenced(*id, m) || (*id == OWN_ID && !crate::chan::via_geo(m.source.freq_hz)) {
                continue;
            }
            let Some(p) = crate::chan::path(&m.source, self.site(), &air.weather, unix_now()) else { continue };
            now.insert(*id);
            if !self.wide.contains(id) {
                say.push(json!({"type": "wideBegin", "id": id.to_string(), "from": m.from, "modeId": m.mode_id,
                    "params": serde_json::from_str::<Value>(&m.params).unwrap_or_else(|_| json!({})),
                    "freqHz": p.freq_hz, "bandwidthHz": m.bandwidth_hz, "signalDbm": ((p.rx_dbw + 30.0) * 10.0).round() / 10.0}));
            }
        }
        drop(air);
        say.extend(self.wide.difference(&now).map(|id| json!({"type": "wideEnd", "id": id.to_string()})));
        self.wide = now;
        say.into_iter().for_each(|v| self.say(v));
    }

    fn logs(&mut self) {
        for contact in std::mem::take(&mut self.rx.contacts) {
            self.say(log_message(&contact));
        }
    }

    /// Move network events into the receiver and to OnAir.
    fn pump(&mut self) {
        self.relay_events();
        self.retry(false);
        self.logs();
        if self.tx.as_ref().is_some_and(|t| t.started.elapsed() > MAX_TX_TIME) {
            self.ext_blocked |= self.ext;
            self.tx_stop();
            self.error("A transmission can last 10 minutes at most.");
        }
        if !self.joined {
            self.set_humans(0);
        }
        self.listen();
        if let Some(url) = self.server.clone().filter(|_| self.joined) {
            if self.sky_fetched.map_or(true, |t| t.elapsed() >= SKY_FETCH_EVERY) {
                self.sky_fetched = Some(Instant::now());
                let inbox = self.inbox.clone();
                thread::spawn(move || {
                    if let Some(b) = fetch_sky(&url) {
                        let _ = inbox.send(Input::Sky(b));
                    }
                });
            }
        }
    }

    fn set_humans(&mut self, n: u32) {
        if n != self.humans {
            self.humans = n;
            self.rx.world(WorldCmd::Humans(n as usize));
        }
    }

    fn new_sky(&mut self, bytes: &[u8]) {
        let Some(s) = sky_state::decode(bytes) else { return };
        let w = weather_from_sky(&s);
        if self.weather != Some(w) {
            self.weather = Some(w);
            self.air.lock().unwrap().weather = w.to_space_weather(unix_now());
            self.rx.world(WorldCmd::Weather(w));
            self.sky_at = None;
        }
        self.rx.world(WorldCmd::Sfi(s.sfi));
        self.sky = Some(s);
    }

    fn status(&self) {
        let link = if self.joined {
            "online"
        } else if self.refused.is_none() && !self.lost && self.server.is_some() && (self.signing_in || self.relay.is_some() || !self.wanted_connect) {
            "connecting"
        } else {
            "offline"
        };
        let (reason_code, reason) = self.why_not();
        let smeter = f64::from(self.rx.smeter_dbm());
        self.say(json!({"type": "status", "link": link, "reason": reason, "reasonCode": reason_code, "callsign": self.call,
            "signedIn": self.token.is_some(), "canTransmit": self.can_transmit(), "onAir": self.tx.is_some(),
            "externalTx": self.ext, "iqPort": self.iq_port,
            "playersOnline": self.humans, "smeterDbm": (smeter * 10.0).round() / 10.0, "rxSite": self.station.site}));
    }

    /// `reach`: how well each receive site would hear the user now.
    fn reach(&self) -> Value {
        let st = &self.station;
        let hz = self.tx.as_ref().map(|t| t.meta.source.freq_hz).or(self.sent_hz).unwrap_or(self.centre_hz);
        let source = self.tx.as_ref().map_or_else(
            || TxSource { freq_hz: hz, power_w: st.power_w.min(limits(hz).1), pos: st.pos, antenna: antenna(&st.antenna, st.height_m, st.azimuth_deg, hz), height_m: st.height_m },
            |t| t.meta.source,
        );
        let weather = self.air.lock().unwrap().weather;
        let list: Vec<Value> = SITES
            .iter()
            .map(|site| {
                let snr = crate::chan::path(&source, site, &weather, unix_now())
                    .map_or(-100.0, |p| p.rx_dbw + 30.0 - noise_dbm(&settings_for(site, st.noise, hz, self.rate_hz), p.freq_hz));
                json!({"site": site.id, "snrDb": (snr.max(-100.0) * 10.0).round() / 10.0})
            })
            .collect();
        json!({"type": "reach", "hz": hz, "list": list})
    }

    fn lists(&mut self) {
        let (stations, players) = {
            let mut air = self.air.lock().unwrap();
            air.prune();
            lists::stations_and_players(&self.rx.settings, self.rx.site, &self.rx.rows, &air, unix_now(), &self.kinds, self.station.pos)
        };
        self.say(stations);
        self.say(players);
        if self.joined {
            self.say(self.reach());
        }
        self.wide_signals();
        if self.sky_at.map_or(true, |t| t.elapsed() >= SKY_EVERY) {
            if let Some(s) = &self.sky {
                let m = lists::sky_message(&self.rx.settings, s, unix_now());
                self.say(m);
                self.sky_at = Some(Instant::now());
            }
        }
    }
}

fn read_loop(stream: TcpStream, tx: Sender<Input>) {
    let mut r = BufReader::new(stream);
    while let Ok((kind, payload)) = read_frame(&mut r) {
        let input = match kind {
            KIND_JSON => match serde_json::from_slice::<Value>(&payload) {
                Ok(v) => Input::Json(v),
                Err(_) => continue,
            },
            KIND_TX_IQ => Input::Iq(tx_iq_from_payload(&payload)),
            _ => continue,
        };
        if tx.send(input).is_err() {
            return;
        }
    }
    let _ = tx.send(Input::Closed);
}

/// One thread: a block of received I/Q every 25 ms, everything else in between. The slow
/// propagation work is on the world thread.
fn events(c: &mut Control, rx: &Receiver<Input>) {
    let start = Instant::now();
    let (mut status_at, mut lists_at, mut deadline) = (start, start + LISTS_EVERY, start);
    let mut iq = Vec::new();
    loop {
        match rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            Ok(Input::Json(v)) => {
                if !c.message(&v) {
                    return;
                }
            }
            Ok(Input::Iq(s)) => c.tx_iq(s),
            Ok(Input::Ext(s)) => c.ext_iq(s),
            Ok(Input::Guest(call, token)) => c.guest(&call, token),
            Ok(Input::Sky(b)) => c.new_sky(&b),
            Ok(Input::Closed) | Err(RecvTimeoutError::Disconnected) => return,
            Err(RecvTimeoutError::Timeout) => {}
        }
        let now = Instant::now();
        if now < deadline {
            continue;
        }
        deadline += TICK;
        if now.saturating_duration_since(deadline) > Duration::from_millis(250) {
            deadline = now + TICK;
        }
        c.pump();
        c.keyed();
        c.rx.block(&mut iq);
        // A reader that cannot keep up loses blocks; the sky does not wait.
        let _ = c.out.try_send((KIND_IQ, iq_payload(c.rx.settings.center_hz, c.rx.settings.rate_hz as u32, &iq)));
        if !c.wanted_connect && now.duration_since(start) >= CONFIGURE_WAIT && c.server.is_some() {
            c.connect();
        }
        if now >= status_at {
            status_at = now + STATUS_EVERY;
            c.status();
        }
        if now >= lists_at {
            lists_at = now + LISTS_EVERY;
            c.lists();
        }
    }
}

pub fn run(stream: TcpStream, ipc_token: &str) -> Result<(), &'static str> {
    let mut writer = stream.try_clone().map_err(|_| "socket")?;
    let reader = stream.try_clone().map_err(|_| "socket")?;
    let (out, out_rx) = mpsc::sync_channel::<(u8, Vec<u8>)>(32);
    let write = thread::spawn(move || {
        for (kind, payload) in out_rx {
            if write_frame(&mut writer, kind, &payload).is_err() {
                break;
            }
        }
    });
    let hello = json!({"type": "hello", "token": ipc_token, "version": 1});
    out.send((KIND_JSON, hello.to_string().into_bytes())).map_err(|_| "socket")?;
    let air = SharedAir::default();
    let list = crate::rtl::serve_all(&SITES, &air);
    out.send((KIND_JSON, json!({"type": "sites", "list": list}).to_string().into_bytes())).map_err(|_| "socket")?;

    let (inbox, inbox_rx) = mpsc::channel();
    let tx = inbox.clone();
    thread::spawn(move || read_loop(reader, tx));

    let mut c = Control::new(out, inbox, air, server_url());
    c.key_file = device_key_path();
    // SKYWAVE_TOKEN: a token made by hand, for servers without guest sign-in.
    c.by_hand = std::env::var("SKYWAVE_TOKEN").ok().filter(|t| !t.is_empty());
    let ext = c.inbox.clone();
    c.iq_port = crate::extiq::serve(crate::extiq::PORT, move |s| ext.send(Input::Ext(s)).is_ok());
    events(&mut c, &inbox_rx);
    // End a running transmission and leave the server before going.
    c.disconnect();
    thread::sleep(Duration::from_millis(100));
    drop(c);
    let _ = stream.shutdown(std::net::Shutdown::Both);
    let _ = write.join();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn configure_sets_the_station_and_ignores_unknown_fields() {
        let mut s = Station::default();
        s.configure(&json!({"lat": 54.7, "lon": 25.3, "antenna": "vertical", "antennaHeightM": 10.0, "rxSite": "asia",
            "antennaAzimuthDeg": 90, "noise": "quiet", "powerW": 5, "whatever": [1]}));
        assert_eq!((s.pos.lat_deg, s.site, s.noise, s.power_w), (54.7, "asia", Environment::QuietRural, 5.0));
        let a = antenna(&s.antenna, s.height_m, s.azimuth_deg, 7.1e6);
        assert_eq!(a.kind, AntennaKind::QuarterWaveVertical);
        assert!((a.height_wavelengths - 0.2368).abs() < 0.001);
        let old = s.clone();
        s.configure(&json!({}));
        assert_eq!(s, old);
    }

    #[test]
    fn every_antenna_and_noise_id_of_the_app_is_known() {
        use AntennaKind::*;
        // antIds and noiseIds in app/skywave/skywave_view.cpp.
        for (id, kind) in [("dipole", HalfWaveDipole), ("vertical", QuarterWaveVertical), ("yagi3", Yagi3El), ("yagi", Yagi3El), ("longwire", LongWire)] {
            assert_eq!(antenna(id, 10.0, 0.0, 14e6).kind, kind, "{id}");
        }
        for (id, env) in [("city", Environment::City), ("residential", Environment::Residential), ("rural", Environment::Rural), ("quiet", Environment::QuietRural)] {
            let mut s = Station { noise: Environment::City, ..Station::default() };
            s.configure(&json!({"noise": id}));
            assert_eq!(s.noise, env, "{id}");
        }
    }

    #[test]
    fn listen_covers_every_tuned_receiver() {
        let m = listen_message("europe", [(7.1e6, 2e5), (145e6, 1e6)].into_iter());
        assert_eq!(m, json!({"type": "listen", "site": "europe", "windows": [[7.0e6, 7.2e6], [144.5e6, 145.5e6]]}));
    }

    #[test]
    fn the_device_key_is_made_once_and_private() {
        let dir = std::env::temp_dir().join(format!("skywave-key-test-{}", std::process::id()));
        let path = dir.join("sub").join("device.key");
        let key = device_key(&path).unwrap();
        assert_eq!(key.len(), 64);
        assert_eq!(device_key(&path).unwrap(), key);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        }
        std::fs::write(&path, "damaged").unwrap();
        let new = device_key(&path).unwrap();
        assert!(new.len() == 64 && new != key);
        assert_eq!(std::fs::read_dir(path.parent().unwrap()).unwrap().count(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn limits_are_enforced() {
        let st = Station::default();
        let m = tx_meta(&json!({"freqHz": 7.1e6, "powerW": 9000}), "A", &st).unwrap();
        assert_eq!(m.source.power_w, 1500.0);
        assert!(tx_meta(&json!({"freqHz": 7.1e6, "bandwidthHz": 600e3}), "A", &st).is_err());
        assert!(tx_meta(&json!({"freqHz": 433e6, "sampleRate": 2e6}), "A", &st).is_err());
        assert!(tx_meta(&json!({"freqHz": 433e6, "sampleRate": 2e6, "bandwidthHz": 1.5e6, "wide": true}), "A", &st).is_ok());
        assert!(tx_meta(&json!({"freqHz": 7.1e6, "params": {"a": "x".repeat(5000)}}), "A", &st).is_err());
        assert!(tx_meta(&json!({}), "A", &st).is_err());
    }

    /// A signed-in, joined engine with no server behind it.
    fn joined() -> (Control, Receiver<(u8, Vec<u8>)>) {
        let (out, out_rx) = mpsc::sync_channel(256);
        let mut c = Control::new(out, mpsc::channel().0, SharedAir::default(), None);
        (c.joined, c.token, c.call) = (true, Some("t".into()), "N0ME".into());
        (c, out_rx)
    }

    fn said(rx: &Receiver<(u8, Vec<u8>)>, kind: &str) -> Vec<Value> {
        rx.try_iter().filter_map(|(_, b)| serde_json::from_slice::<Value>(&b).ok()).filter(|v| v["type"] == kind).collect()
    }

    #[test]
    fn a_refused_connection_shows_why_in_status() {
        use std::io::{Read, Write};
        let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("ws://{}", l.local_addr().unwrap());
        thread::spawn(move || {
            for mut s in l.incoming().flatten() {
                let _ = s.read(&mut [0u8; 2048]);
                let _ = write!(s, "HTTP/1.1 429 No\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
            }
        });
        let (out, out_rx) = mpsc::sync_channel(256);
        let mut c = Control::new(out, mpsc::channel().0, SharedAir::default(), Some(url));
        c.connect();
        let end = Instant::now() + Duration::from_secs(5);
        let status = loop {
            c.relay_events();
            c.status();
            let s = said(&out_rx, "status").remove(0);
            if s["link"] != "connecting" || Instant::now() > end {
                break s;
            }
            thread::sleep(Duration::from_millis(20));
        };
        assert_eq!((status["link"].as_str(), status["reasonCode"].as_str()), (Some("offline"), Some("too-many-connections")));
        assert!(status["reason"].as_str().unwrap().contains("Too many"));
    }

    #[test]
    fn satellite_inputs_refuse_what_is_too_wide() {
        let st = Station::default();
        let try_bw = |hz: f64, bw: f64| tx_meta(&json!({"freqHz": hz, "bandwidthHz": bw, "sampleRate": 1e7, "wide": true}), "A", &st).map(|_| ());
        assert!(try_bw(2_400.25e6, 600e3).unwrap_err().contains("500 kHz"));
        assert!(try_bw(145.99e6, 30e3).unwrap_err().contains("25 kHz"));
        assert!(try_bw(2_400.25e6, 500e3).is_ok() && try_bw(145.99e6, 25e3).is_ok() && try_bw(2_405e6, 8e6).is_ok());
    }

    #[test]
    fn the_sender_receives_its_own_television_from_the_satellite() {
        let (mut c, out) = joined();
        c.message(&json!({"type": "configure", "lat": 52.0, "lon": 5.0, "rxSite": "europe", "callsign": "N0ME"}));
        (c.joined, c.token) = (true, Some("t".into()));
        let start = |hz: f64| json!({"type": "txStart", "freqHz": hz, "bandwidthHz": 2e6, "sampleRate": 4e6, "wide": true, "modeId": "dvbs2"});
        c.message(&start(2_405.0e6));
        c.wide_signals();
        let begun = said(&out, "wideBegin");
        assert_eq!((begun.len(), begun[0]["freqHz"].as_f64()), (1, Some(10_494.5e6)));
        // On the ground the sender does not get itself back.
        c.message(&start(433.0e6));
        c.wide_signals();
        assert!(said(&out, "wideBegin").is_empty());
    }

    #[test]
    fn a_muted_player_s_wide_signal_ends() {
        let (mut c, out) = joined();
        c.message(&json!({"type": "configure", "lat": 52.0, "lon": 5.0, "rxSite": "europe", "callsign": "N0ME"}));
        let m = json!({"freqHz": 2_405.0e6, "bandwidthHz": 2e6, "sampleRate": 4e6, "wide": true, "modeId": "dvbs"});
        let meta = tx_meta(&m, "A", &Station { pos: LatLon::new(52.0, 5.0), ..Station::default() }).unwrap();
        c.air.lock().unwrap().begin(7, meta);
        c.wide_signals();
        assert_eq!(said(&out, "wideBegin").len(), 1);
        c.message(&json!({"type": "mute", "callsign": "A", "muted": true}));
        c.wide_signals();
        assert_eq!(said(&out, "wideEnd").len(), 1);
        c.message(&json!({"type": "mute", "callsign": "A", "muted": false}));
        c.wide_signals();
        assert_eq!(said(&out, "wideBegin").len(), 1);
    }

    #[test]
    fn another_program_keys_a_transmission_under_the_usual_rules() {
        let (mut c, out) = joined();
        let on = |c: &Control| {
            c.status();
            let s = said(&out, "status").remove(0);
            (s["externalTx"] == true, s["onAir"] == true)
        };
        let chunk = || Some(vec![C::cis(0.0); 480]);
        c.joined = false;
        c.ext_iq(chunk());
        assert_eq!(on(&c), (false, false), "not joined");
        c.joined = true;
        c.message(&json!({"type": "tune", "centerHz": 14.1e6}));
        c.ext_iq(chunk());
        assert_eq!(on(&c), (true, true));
        assert_eq!(c.tx.as_ref().unwrap().meta.source.freq_hz, 14.1e6);
        c.ext_iq(None);
        assert_eq!(on(&c), (false, false));
        // The app's own transmission is never replaced.
        c.message(&json!({"type": "txStart", "freqHz": 7.1e6, "modeId": "usb"}));
        c.ext_iq(chunk());
        assert_eq!(on(&c), (false, true));
        c.message(&json!({"type": "txStop"}));
        // A refusal is said once and holds until the program stops.
        c.message(&json!({"type": "tune", "centerHz": 145.99e6}));
        c.ext_iq(chunk());
        c.ext_iq(chunk());
        assert_eq!(said(&out, "error").len(), 1);
        c.ext_iq(None);
        c.message(&json!({"type": "tune", "centerHz": 14.1e6}));
        c.ext_iq(chunk());
        c.relay_event(Event::Json(json!({"type": "error", "code": "txRefused", "text": "Daily airtime used."})));
        c.ext_iq(chunk());
        assert_eq!(on(&c), (false, false));
    }

    #[test]
    fn typed_text_reaches_the_computer_run_stations() {
        let (mut c, _out) = joined();
        c.station.pos = LatLon::new(54.7, 25.3);
        c.message(&json!({"type": "txStart", "freqHz": 14.03e6, "modeId": "cw", "powerW": 50, "text": "é".repeat(200)}));
        let sent = c.rx.own_tx.borrow();
        let (msgs, call, from) = &sent[0];
        assert!(matches!(&msgs[0], ClientMsg::TransmitStart { mode: 0, text, .. } if text.len() == 254));
        assert_eq!((call.as_str(), from.pos.lat_deg, from.power_w), ("N0ME", 54.7, 50.0));
    }

    #[test]
    fn a_contact_is_logged_once() {
        let (mut c, out) = joined();
        c.rx.contacts.push(PlayerContact { bot_call: "DL1AAA".into(), bot_name: None, bot_grid: Some("JO62".into()),
            mode: onair_skywave::ai::hearing::Mode::Cw, freq_hz: 14.03e6, rst_sent: "579".into(), rst_rcvd: "599".into(), utc: 1.8e9 });
        c.pump();
        c.pump();
        let log = said(&out, "log");
        assert_eq!(log, [json!({"type": "log", "call": "DL1AAA", "mode": "cw", "freqHz": 14.03e6, "rstSent": "579",
            "rstRcvd": "599", "grid": "JO62", "timeMs": 1_800_000_000_000i64})]);
    }

    #[test]
    fn reach_follows_the_transmit_frequency_while_joined() {
        let (mut c, out) = joined();
        c.station.pos = LatLon::new(52.3, 6.9);
        c.station.power_w = 100.0;
        c.message(&json!({"type": "tune", "centerHz": 145.0e6, "rateHz": 768000}));
        c.lists();
        let r = said(&out, "reach").remove(0);
        assert_eq!((r["hz"].as_f64(), r["list"].as_array().unwrap().len()), (Some(145.0e6), SITES.len()));
        let snr = |id: &str| r["list"].as_array().unwrap().iter().find(|e| e["site"] == id).unwrap()["snrDb"].as_f64().unwrap();
        // Next door to the European site; nothing gets from there to Japan on 2 m.
        assert!(snr("europe") > 10.0, "{}", snr("europe"));
        assert_eq!(snr("asia"), -100.0);
        let hz = |c: &mut Control| {
            c.lists();
            said(&out, "reach")[0]["hz"].as_f64().unwrap()
        };
        c.message(&json!({"type": "txStart", "freqHz": 145.5e6, "modeId": "usb"}));
        assert_eq!(hz(&mut c), 145.5e6);
        c.message(&json!({"type": "txStop"}));
        assert_eq!(hz(&mut c), 145.5e6);
        c.message(&json!({"type": "tune", "centerHz": 144.2e6, "rateHz": 768000}));
        assert_eq!(hz(&mut c), 144.2e6);
        c.joined = false;
        c.lists();
        assert!(said(&out, "reach").is_empty());
    }

    /// A server on 127.0.0.1: `/auth/guest` answers from `guest` in turn (the last one repeats);
    /// `/relay` refuses the token "bad" and lets everyone else in.
    fn fake_server(guest: &'static [(u16, &'static str)]) -> (String, Arc<Mutex<Vec<String>>>) {
        let srv = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("ws://{}/ws", srv.local_addr().unwrap());
        let seen = Arc::new(Mutex::new(Vec::new()));
        let log = seen.clone();
        thread::spawn(move || {
            let mut asked = 0;
            for s in srv.incoming().flatten() {
                let mut head = [0u8; 4];
                while matches!(s.peek(&mut head), Ok(n) if n > 0 && n < 4) {}
                if &head == b"POST" {
                    let (status, token) = guest[asked.min(guest.len() - 1)];
                    asked += 1;
                    log.lock().unwrap().push("guest".to_string());
                    crate::signin::tests::answer(s, status, "", &json!({ "token": token }).to_string());
                    continue;
                }
                let log = log.clone();
                thread::spawn(move || {
                    let Ok(mut ws) = tungstenite::accept(s) else { return };
                    let Ok(join) = ws.read() else { return };
                    let join: Value = serde_json::from_str(join.to_text().unwrap_or("")).unwrap_or(Value::Null);
                    let token = join["token"].as_str().unwrap_or("?").to_string();
                    log.lock().unwrap().push(format!("join {token}"));
                    let reply = if token == "bad" { json!({"type": "error", "text": "token invalid"}) } else { json!({"type": "online", "count": 1}) };
                    let _ = ws.send(tungstenite::Message::Text(reply.to_string()));
                    if token == "bad" {
                        let _ = ws.close(None);
                    }
                    while ws.read().is_ok() {}
                });
            }
        });
        (url, seen)
    }

    fn engine(url: &str) -> (Control, Receiver<Input>, Receiver<(u8, Vec<u8>)>) {
        let (out, out_rx) = mpsc::sync_channel(1024);
        let (inbox, inbox_rx) = mpsc::channel();
        (Control::new(out, inbox, SharedAir::default(), Some(url.to_string())), inbox_rx, out_rx)
    }

    /// Run the engine's sign-in and link until `done`.
    fn until(c: &mut Control, inbox: &Receiver<Input>, done: impl Fn(&Control) -> bool) {
        let end = Instant::now() + Duration::from_secs(15);
        while !done(c) {
            assert!(Instant::now() < end, "timed out: {:?}", c.why_not());
            if let Ok(Input::Guest(call, token)) = inbox.recv_timeout(Duration::from_millis(10)) {
                c.guest(&call, token);
            }
            c.relay_events();
            c.retry(false);
        }
    }

    fn status_of(c: &Control, out: &Receiver<(u8, Vec<u8>)>) -> (Value, Value, Value) {
        while out.try_recv().is_ok() {}
        c.status();
        let s = said(out, "status").remove(0);
        (s["reasonCode"].clone(), s["reason"].clone(), s["canTransmit"].clone())
    }

    #[test]
    fn a_failed_sign_in_is_tried_again_after_a_wait() {
        let (url, seen) = fake_server(&[(503, "")]);
        let (mut c, inbox, out) = engine(&url);
        c.call = "N0ME".into();
        c.sign_in();
        let Ok(Input::Guest(call, answer)) = inbox.recv_timeout(Duration::from_secs(10)) else { panic!("no answer") };
        let before = Instant::now();
        c.guest(&call, answer);
        assert!(c.relay.is_some(), "listens meanwhile");
        let wait = c.retry_at.expect("a retry is planned") - before;
        assert!(wait >= Duration::from_secs(2) && wait < Duration::from_secs(3), "{wait:?}");
        assert_eq!(status_of(&c, &out), ("server-error".into(), Why::ServerError.text().into(), false.into()));
        c.retry(false);
        assert!(!c.asking, "not before the wait is over");
        c.retry_at = Some(Instant::now());
        c.retry(false);
        assert!(c.asking);
        let Ok(Input::Guest(call, answer)) = inbox.recv_timeout(Duration::from_secs(10)) else { panic!("no answer") };
        c.guest(&call, answer);
        assert!(c.retry_at.unwrap() - Instant::now() > Duration::from_secs(3), "the wait doubles");
        assert_eq!(seen.lock().unwrap().iter().filter(|s| *s == "guest").count(), 2);
    }

    #[test]
    fn the_link_coming_up_signs_in_again() {
        let (url, seen) = fake_server(&[(500, ""), (200, "good")]);
        let (mut c, inbox, out) = engine(&url);
        c.configure(&json!({"callsign": "n0me"}));
        // Well before the 2 s backoff: only the link can have caused the second request.
        let start = Instant::now();
        until(&mut c, &inbox, |c| c.joined && c.token.is_some());
        assert!(start.elapsed() < Duration::from_millis(1900), "{:?}", start.elapsed());
        assert_eq!(status_of(&c, &out), ("".into(), "".into(), true.into()));
        assert!(seen.lock().unwrap().contains(&"join good".to_string()));
    }

    #[test]
    fn a_rate_limit_is_not_cut_short_by_the_link() {
        let (mut c, _inbox, _out) = engine("ws://127.0.0.1:9/ws");
        (c.call, c.asking) = ("N0ME".into(), true);
        c.guest("N0ME", Err(Failure { why: Why::RateLimited, wait: Some(Duration::from_secs(3600)) }));
        c.relay_event(Event::Up);
        assert!(!c.asking);
        c.retry_at = Some(Instant::now());
        c.retry(false);
        assert!(c.asking);
    }

    #[test]
    fn a_lasting_refusal_is_kept_and_not_asked_again() {
        let (url, seen) = fake_server(&[(409, "")]);
        let (mut c, inbox, out) = engine(&url);
        c.configure(&json!({"callsign": "N0ME"}));
        until(&mut c, &inbox, |c| c.joined);
        assert!(!c.asking && c.retry_at.is_none());
        assert_eq!(said(&out, "error").len(), 1);
        for _ in 0..2 {
            assert_eq!(status_of(&c, &out), ("callsign-taken".into(), Why::CallsignTaken.text().into(), false.into()));
        }
        assert_eq!(seen.lock().unwrap().iter().filter(|s| *s == "guest").count(), 1);
    }

    #[test]
    fn a_bad_callsign_is_explained_without_asking() {
        let (url, seen) = fake_server(&[(200, "good")]);
        let (mut c, inbox, out) = engine(&url);
        c.configure(&json!({"callsign": "LY2EN/P"}));
        until(&mut c, &inbox, |c| c.joined);
        assert_eq!(status_of(&c, &out), ("callsign-invalid".into(), "Callsign: 3 to 10 letters and digits".into(), false.into()));
        assert!(!seen.lock().unwrap().contains(&"guest".to_string()));
    }

    #[test]
    fn a_rejected_token_is_replaced_once() {
        let (url, seen) = fake_server(&[(200, "bad"), (200, "good")]);
        let (mut c, inbox, out) = engine(&url);
        c.configure(&json!({"callsign": "N0ME"}));
        until(&mut c, &inbox, |c| c.joined);
        assert_eq!(status_of(&c, &out), ("".into(), "".into(), true.into()));
        assert_eq!(*seen.lock().unwrap(), ["guest", "join bad", "guest", "join good"]);
    }

    #[test]
    fn a_token_rejected_twice_leaves_a_listener() {
        let (url, seen) = fake_server(&[(200, "bad")]);
        let (mut c, inbox, out) = engine(&url);
        c.configure(&json!({"callsign": "N0ME"}));
        until(&mut c, &inbox, |c| c.joined);
        assert!(c.token.is_none() && !c.asking);
        assert_eq!(status_of(&c, &out), ("token-rejected".into(), Why::TokenRejected.text().into(), false.into()));
        assert_eq!(*seen.lock().unwrap(), ["guest", "join bad", "guest", "join bad", "join "]);
    }

    #[test]
    fn a_banned_token_is_not_replaced() {
        let (url, seen) = fake_server(&[(200, "good")]);
        let (mut c, inbox, out) = engine(&url);
        (c.call, c.token, c.wanted_connect) = ("N0ME".into(), Some("old".into()), true);
        assert!(!c.relay_event(Event::Json(json!({"type": "error", "text": "token banned"}))));
        until(&mut c, &inbox, |c| c.joined);
        assert_eq!(status_of(&c, &out), ("banned".into(), Why::Banned.text().into(), false.into()));
        assert_eq!(*seen.lock().unwrap(), ["join "]);
    }
}
