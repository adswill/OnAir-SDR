// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The slow half of the engine on its own thread: who is on the air, and how strongly
//! each station reaches this listener. The signal thread never waits for it.

use std::collections::HashMap;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use onair_skywave::ai::world::PlayerContact;
use onair_skywave::band::Band;
use onair_skywave::geo::LatLon;
use onair_skywave::link::{Link, LinkEx};
use onair_skywave::live::LiveWeather;
use onair_skywave::path_model::Endpoint;
use onair_skywave::protocol::ClientMsg;
use onair_skywave::solar::SimTime;
use onair_skywave::spaceweather::SpaceWeather;
use onair_skywave::stations::Station;
use onair_skywave::worldstations;

use super::remote::RemoteLevel;
use super::world::WorldHost;
use crate::net::session::remote_station_id;
use crate::data::settings::Settings;
use crate::data::station_rows::{self, StationRow};

/// Time between full refreshes when nothing changed.
const REFRESH: Duration = Duration::from_secs(1);

pub enum WorldCmd {
    Settings(Settings),
    /// Solar flux from the server sky state.
    Sfi(f64),
    Weather(LiveWeather),
    Humans(usize),
    /// The player's own transmit messages (start and text only).
    OwnTx { msgs: Vec<ClientMsg>, call: String, from: Endpoint },
    /// Other players on the air, by transmitter id.
    Remote(Vec<(u32, Station)>),
    Quit,
}

/// One refresh of the world for this listener.
pub struct WorldUpdate {
    /// Fixed stations and computer-run stations, for the band synthesiser.
    pub links: Vec<LinkEx>,
    /// The same plus other players, for the display.
    pub all_links: Vec<Link>,
    /// Every station inside the receiver window, strongest first.
    pub rows: Vec<StationRow>,
    /// Every fixed and computer-run station, in the window or not (other players left out).
    pub every_row: Vec<StationRow>,
    pub remote: Vec<RemoteLevel>,
    pub contacts: Vec<PlayerContact>,
    pub time: SimTime,
}

pub fn unix_now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

/// Receive endpoint from the station antenna chosen in setup.
pub fn rx_endpoint(s: &Settings) -> Endpoint {
    Endpoint { pos: LatLon::new(s.lat_deg, s.lon_deg), power_w: 0.0, antenna: s.rx_antenna, site: None }
}

pub struct WorldThread {
    tx: Sender<WorldCmd>,
    updates: Receiver<WorldUpdate>,
    handle: Option<JoinHandle<()>>,
}

impl WorldThread {
    pub fn start(settings: Settings) -> WorldThread {
        let (tx, rx) = mpsc::channel();
        let (up_tx, updates) = mpsc::channel();
        let handle = thread::Builder::new().name("skywave-world".into()).spawn(move || run(settings, rx, up_tx)).ok();
        WorldThread { tx, updates, handle }
    }

    pub fn send(&self, cmd: WorldCmd) {
        let _ = self.tx.send(cmd);
    }

    /// The newest refresh, if one arrived since the last call. Contacts of skipped
    /// refreshes are kept.
    pub fn latest(&self) -> Option<WorldUpdate> {
        let mut last: Option<WorldUpdate> = None;
        while let Ok(mut u) = self.updates.try_recv() {
            if let Some(old) = last.take() {
                let mut c = old.contacts;
                c.append(&mut u.contacts);
                u.contacts = c;
            }
            last = Some(u);
        }
        last
    }
}

impl Drop for WorldThread {
    fn drop(&mut self) {
        let _ = self.tx.send(WorldCmd::Quit);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

struct State {
    settings: Settings,
    space: SpaceWeather,
    /// Solar flux from the server; wins over the weather's own figure.
    sky_sfi: Option<f64>,
    band: Band,
    host: WorldHost,
    remote: Vec<(u32, Station)>,
    last: Instant,
}

impl State {
    fn new(settings: Settings) -> State {
        let space = SpaceWeather::default();
        State {
            band: Band::new(Vec::new(), space.sfi, SimTime::from_unix_secs(unix_now())),
            settings,
            space,
            sky_sfi: None,
            host: WorldHost::new(),
            remote: Vec::new(),
            last: Instant::now(),
        }
    }

    fn set_sfi(&mut self, sfi: f64) {
        self.space.sfi = sfi.clamp(60.0, 300.0);
        self.band.set_sfi(self.space.sfi);
    }

    fn apply(&mut self, cmd: WorldCmd) {
        match cmd {
            WorldCmd::Settings(s) => self.settings = s,
            WorldCmd::Sfi(v) => {
                self.sky_sfi = Some(v);
                self.set_sfi(v);
            }
            WorldCmd::Weather(wx) => {
                self.space = wx.to_space_weather(unix_now());
                let sfi = self.sky_sfi.unwrap_or(self.space.sfi);
                self.set_sfi(sfi);
                self.band.set_space_weather(self.space);
            }
            WorldCmd::Humans(n) => self.host.set_humans(n),
            WorldCmd::OwnTx { msgs, call, from } => {
                let unix = unix_now();
                let env = WorldHost::env(&self.band, &self.space, unix);
                self.host.on_tx(&msgs, &call, &from, unix, &env);
            }
            WorldCmd::Remote(v) => self.remote = v,
            WorldCmd::Quit => {}
        }
    }

    fn refresh(&mut self) -> WorldUpdate {
        let now = Instant::now();
        self.band.advance(now.duration_since(self.last).as_secs_f64());
        self.last = now;
        let s = &self.settings;
        let rxe = rx_endpoint(s);
        let unix = unix_now();
        let half = s.rate_hz / 2.0;
        let env = WorldHost::env(&self.band, &self.space, unix);
        let stations = self.host.tick(unix, &rxe, &env);
        let contacts = self.host.take_contacts();

        // Rich rows for the real transmitters on air, keyed by station name.
        let mut world_rows: HashMap<String, StationRow> = HashMap::new();
        for tx in worldstations::active_at(unix as i64) {
            let (st, row) = station_rows::from_world(&tx);
            world_rows.insert(st.name, row);
        }
        self.band.set_stations(stations);
        let links = self.band.links_ex_for(&rxe, s.env, &self.space);
        let mut rows: Vec<StationRow> = Vec::new();
        let mut every_row: Vec<StationRow> = Vec::new();
        for (st, k) in self.band.stations().iter().zip(&links) {
            let mut r = match world_rows.get(&st.name) {
                Some(r) => r.clone(),
                None => station_rows::from_station(st, None),
            };
            r.snr_db = station_rows::snr_for(f64::from(k.link.rx_power_dbw));
            if (st.freq_hz - s.center_hz).abs() <= half {
                rows.push(r.clone());
            }
            every_row.push(r);
        }
        let mut all_links: Vec<Link> = links.iter().map(|x| x.link.clone()).collect();

        let mut remote = Vec::with_capacity(self.remote.len());
        if !self.remote.is_empty() {
            let stations: Vec<Station> = self.remote.iter().map(|(_, st)| st.clone()).collect();
            let rb = Band::new(stations, self.space.sfi, self.band.time());
            let rex = rb.links_ex_for(&rxe, s.env, &self.space);
            for ((id, st), k) in self.remote.iter().zip(rex) {
                let dbw = f64::from(k.link.rx_power_dbw);
                remote.push(RemoteLevel { tx_id: *id, rx_power_dbw: dbw, fading: s.fading.map(|_| k.fading) });
                if (st.freq_hz - s.center_hz).abs() <= half {
                    rows.push(station_rows::from_station(st, Some(dbw)));
                }
                let mut l = k.link;
                l.station_id = remote_station_id(*id);
                all_links.push(l);
            }
        }
        rows.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
        WorldUpdate { links, all_links, rows, every_row, remote, contacts, time: self.band.time() }
    }
}

fn run(settings: Settings, rx: Receiver<WorldCmd>, out: Sender<WorldUpdate>) {
    let mut st = State::new(settings);
    let mut due = Instant::now();
    loop {
        let wait = due.saturating_duration_since(Instant::now());
        match rx.recv_timeout(wait) {
            Ok(WorldCmd::Quit) | Err(RecvTimeoutError::Disconnected) => return,
            Ok(cmd) => {
                // A change of place, tuning or of the players on air is answered at once.
                let urgent = matches!(cmd, WorldCmd::Settings(_) | WorldCmd::Remote(_));
                st.apply(cmd);
                // Take everything else that is already waiting before working.
                loop {
                    match rx.try_recv() {
                        Ok(WorldCmd::Quit) => return,
                        Ok(c) => st.apply(c),
                        Err(_) => break,
                    }
                }
                if !urgent {
                    continue;
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
        }
        let t = Instant::now();
        let update = st.refresh();
        let took = t.elapsed();
        if took > Duration::from_millis(250) {
            eprintln!("world: refresh took {} ms ({} stations)", took.as_millis(), update.links.len());
        }
        if out.send(update).is_err() {
            return;
        }
        due = Instant::now() + REFRESH;
    }
}
