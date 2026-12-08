// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Engine-side host of the shared computer-run world, the bots that answer the
//! player, and the satellite transponder relay of the player's own signal.
//!
//! - `WorldHost`: owns a `SharedWorld` (ambient traffic, same on every client),
//!   a `World` used only for answering the player (same `WORLD_SEED`, so the
//!   same bot identities) and the relay voice. `tick` returns the full station
//!   list for `Band::set_stations`; `on_tx` takes the player's protocol
//!   messages; `take_contacts` drains auto-logged contacts.
//! - Pure helpers: `digital_station`, `ambient_stations`, `reply_stations`,
//!   `contact_to_qso`, `hearing_mode`, `relay_gain`, `best_relay`.
//!
//! Digital bot transmissions (FT8/RTTY/PSK31) are rendered as plain carriers
//! on the band, the app has no digital modulator for them yet.

use std::collections::HashSet;

use onair_skywave::ai::hearing::Mode as HMode;
use onair_skywave::ai::persona::{self, Persona};
use onair_skywave::ai::schedule::{SharedWorld, WORLD_BOTS, WORLD_SEED};
use onair_skywave::ai::world::{DigitalTx, PlayerContact, PlayerTx, World, WorldOut};
use onair_skywave::band::Band;
use onair_skywave::geo::{great_circle_km, LatLon};
use onair_skywave::path_model::{Endpoint, Env};
use onair_skywave::protocol::ClientMsg;
use onair_skywave::qsl::Qso;
use onair_skywave::space::relay::{relay, Relayed};
use onair_skywave::space::sat_catalog::Sat;
use onair_skywave::spaceweather::SpaceWeather;
use onair_skywave::stations::{Modulation, Station};
use onair_skywave::txpipe::{mode_from_code, TxMode};
use onair_skywave::worldstations;


/// Listener noise power in 2500 Hz used for the downlink budget, dBW.
const RX_NOISE_DBW: f64 = -150.0;

/// A scheduled CW net of computer-run stations: every hour from `offset_s` past it,
/// for `NET_SECS`. Callsigns are invented (no country has the Q prefix).
pub struct Net {
    pub id: &'static str,
    pub name: &'static str,
    pub freq_hz: f64,
    pub offset_s: i64,
    /// Call, latitude, longitude; the first is net control.
    pub members: [(&'static str, f64, f64); 4],
}

pub const NET_SECS: i64 = 720;
const NET_TURN_SECS: i64 = 30;
pub const NET_CONTROL_W: f64 = 100.0;
const NET_MEMBER_W: f64 = 50.0;

pub const NETS: [Net; 4] = [
    Net { id: "net:80m", name: "Harbour CW net (80 m)", freq_hz: 3_560_000.0, offset_s: 0,
        members: [("Q1HB", 52.1, 5.3), ("Q2HB", 55.7, 12.6), ("Q3HB", 48.2, 16.4), ("Q4HB", 53.4, -2.2)] },
    Net { id: "net:40m", name: "Lantern CW net (40 m)", freq_hz: 7_030_000.0, offset_s: 900,
        members: [("Q1LN", 41.9, -87.6), ("Q2LN", 45.5, -73.6), ("Q3LN", 33.7, -84.4), ("Q4LN", 39.7, -105.0)] },
    Net { id: "net:20m", name: "Meridian CW net (20 m)", freq_hz: 14_050_000.0, offset_s: 1800,
        members: [("Q1MD", 25.2, 55.3), ("Q2MD", 1.35, 103.8), ("Q3MD", -33.9, 18.4), ("Q4MD", 38.0, 23.7)] },
    Net { id: "net:30m", name: "Compass CW net (30 m)", freq_hz: 10_120_000.0, offset_s: 2700,
        members: [("Q1CP", -33.9, 151.2), ("Q2CP", 35.7, 139.7), ("Q3CP", -36.8, 174.8), ("Q4CP", -23.5, -46.6)] },
];

impl Net {
    /// Seconds since this hour's start.
    fn into_s(&self, unix: f64) -> i64 {
        (unix as i64 - self.offset_s).rem_euclid(3600)
    }

    /// 0 while the net runs, else the Unix time it next starts.
    pub fn next_unix(&self, unix: f64) -> i64 {
        let into = self.into_s(unix);
        if into < NET_SECS { 0 } else { unix as i64 - into + 3600 }
    }

    /// The station sending now: net control on every other turn and to close,
    /// the members one after another in between.
    pub fn speaker(&self, unix: f64) -> Option<Station> {
        let into = self.into_s(unix);
        if into >= NET_SECS {
            return None;
        }
        let turn = into / NET_TURN_SECS;
        let closing = turn >= NET_SECS / NET_TURN_SECS - 2;
        let member = 1 + (turn / 2) as usize % (self.members.len() - 1);
        let who = if closing || turn % 2 == 0 { 0 } else { member };
        let ncs = self.members[0].0;
        let (call, lat, lon) = self.members[who];
        let text = if closing {
            format!("NET QRT 73 DE {ncs} SK")
        } else if turn == 0 {
            format!("CQ NET DE {ncs} {ncs} QNI K")
        } else if who == 0 {
            format!("{} DE {ncs} GE PSE K", self.members[member].0)
        } else {
            format!("{ncs} DE {call} QNI RST 579 K")
        };
        let power_w = if who == 0 { NET_CONTROL_W } else { NET_MEMBER_W };
        let modulation = Modulation::Cw { text, wpm: 18.0 };
        Some(Station { name: call.to_string(), pos: LatLon::new(lat, lon), freq_hz: self.freq_hz, power_w, modulation })
    }
}

/// Digital transmission as a plain carrier (see module note).
pub fn digital_station(d: &DigitalTx) -> Station {
    Station { name: d.call.clone(), pos: d.pos, freq_hz: d.freq_hz, power_w: d.power_w, modulation: Modulation::Carrier }
}

/// Every transmission of a world tick as band stations.
pub fn ambient_stations(out: &WorldOut) -> Vec<Station> {
    let mut v = out.stations.clone();
    v.extend(out.digital.iter().map(digital_station));
    v
}

/// Only the stations that are in contact with `player_call` right now.
pub fn reply_stations(out: &WorldOut, player_call: &str) -> Vec<Station> {
    if player_call.is_empty() {
        return Vec::new();
    }
    let calls: HashSet<&str> = out
        .rows
        .iter()
        .filter(|r| r.in_qso_with.as_deref().map_or(false, |c| c.eq_ignore_ascii_case(player_call)))
        .map(|r| r.call.as_str())
        .collect();
    let mut v: Vec<Station> = out.stations.iter().filter(|s| calls.contains(s.name.as_str())).cloned().collect();
    v.extend(out.digital.iter().filter(|d| calls.contains(d.call.as_str())).map(digital_station));
    v
}

/// Protocol mode to the answering model's mode.
pub fn hearing_mode(m: TxMode) -> Option<HMode> {
    Some(match m {
        TxMode::Cw => HMode::Cw,
        TxMode::Ft8 => HMode::Ft8,
        TxMode::Wspr => HMode::Wspr,
        TxMode::Rtty => HMode::Rtty,
        TxMode::Psk31 => HMode::Psk31,
        TxMode::Usb | TxMode::Lsb => HMode::Ssb,
        TxMode::Am => HMode::Am,
        _ => return None,
    })
}

pub fn mode_name(m: HMode) -> &'static str {
    match m {
        HMode::Cw => "CW",
        HMode::Ft8 => "FT8",
        HMode::Wspr => "WSPR",
        HMode::Rtty => "RTTY",
        HMode::Psk31 => "PSK31",
        HMode::Ssb => "SSB",
        HMode::Am => "AM",
    }
}

/// Logbook entry for a contact a bot made with the player, plus a
/// "City, Country" note (the `Qso` record has no place field).
pub fn contact_to_qso(c: &PlayerContact, personas: &[Persona], my_call: &str, me: LatLon) -> (Qso, String) {
    let p = personas.iter().find(|p| p.call.eq_ignore_ascii_case(&c.bot_call));
    let place = p.map(|p| format!("{}, {}", p.city, p.country)).unwrap_or_default();
    let q = Qso {
        call: c.bot_call.clone(),
        my_call: my_call.to_string(),
        utc_secs: c.utc.max(0.0) as u64,
        freq_hz: c.freq_hz,
        mode: mode_name(c.mode).to_string(),
        rst_sent: c.rst_sent.clone(),
        rst_rcvd: c.rst_rcvd.clone(),
        grid: c.bot_grid.clone().unwrap_or_default(),
        distance_km: p.map_or(0.0, |p| great_circle_km(p.pos, me)),
    };
    (q, place)
}

/// Audio gain of the relayed copy from its end-to-end SNR (30 dB = full).
pub fn relay_gain(snr_db: f64) -> f32 {
    if !snr_db.is_finite() {
        return 0.0;
    }
    10f64.powf((snr_db - 30.0) / 20.0).clamp(0.0, 1.0) as f32
}

/// The satellite that carries `tx_hz` best for this listener, if any is
/// overhead for both and has `tx_hz` inside its uplink passband.
pub fn best_relay(
    sats: &[Sat],
    tx_hz: f64,
    tx_pos: (f64, f64),
    power_w: f64,
    ant: &onair_skywave::antenna::Antenna,
    rx_pos: (f64, f64),
    unix: f64,
) -> Option<Relayed> {
    sats.iter()
        .filter_map(|s| relay(s, tx_hz, tx_pos, power_w, ant, rx_pos, RX_NOISE_DBW, unix))
        .max_by(|a, b| a.snr_db.total_cmp(&b.snr_db))
}

#[derive(Default)]
struct Pending {
    mode: Option<TxMode>,
    freq_hz: f64,
    power_w: f64,
}

pub struct WorldHost {
    shared: SharedWorld,
    answer: World,
    personas: Vec<Persona>,
    humans: usize,
    player_call: String,
    pending: Pending,
    contacts: Vec<PlayerContact>,
}

impl WorldHost {
    pub fn new() -> WorldHost {
        WorldHost {
            shared: SharedWorld::standard(),
            answer: World::new(WORLD_SEED, WORLD_BOTS),
            personas: persona::generate(WORLD_SEED, WORLD_BOTS),
            humans: 0,
            player_call: String::new(),
            pending: Pending::default(),
            contacts: Vec::new(),
        }
    }

    pub fn set_humans(&mut self, n: usize) {
        self.humans = n;
    }

    pub fn personas(&self) -> &[Persona] {
        &self.personas
    }

    /// Path conditions from the band clock and the live space weather.
    pub fn env(band: &Band, space: &SpaceWeather, unix: f64) -> Env {
        Env { time: band.time(), sfi: space.sfi, k_index: space.k_index, space: space.clone(), seed: 1, unix_secs: unix }
    }

    /// Stations for `Band::set_stations`: fixed world stations, ambient bots,
    /// bots currently answering the player and, last, running nets.
    pub fn tick(&mut self, unix: f64, listener: &Endpoint, env: &Env) -> Vec<Station> {
        let mut v = worldstations::stations_at(unix as i64);
        v.extend(ambient_stations(&self.shared.tick(unix, self.humans, listener.pos)));
        let out = self.answer.tick(unix, self.humans, listener, env, &[]);
        v.extend(reply_stations(&out, &self.player_call));
        self.contacts.extend(out.player_contacts);
        v.extend(NETS.iter().filter_map(|n| n.speaker(unix)));
        v
    }

    pub fn take_contacts(&mut self) -> Vec<PlayerContact> {
        std::mem::take(&mut self.contacts)
    }

    /// The player's transmit messages: the bots near the frequency hear typed text.
    pub fn on_tx(&mut self, msgs: &[ClientMsg], call: &str, from: &Endpoint, unix: f64, env: &Env) {
        if self.player_call != call {
            self.player_call = call.to_string();
        }
        for m in msgs {
            match m {
                ClientMsg::TransmitStart { mode, freq_hz, power_w, text } => {
                    self.pending = Pending { mode: mode_from_code(*mode), freq_hz: *freq_hz, power_w: f64::from(*power_w) };
                    if !text.is_empty() {
                        self.hear(text, call, from, unix, env);
                    }
                }
                _ => {}
            }
        }
    }

    fn hear(&mut self, text: &str, call: &str, from: &Endpoint, unix: f64, env: &Env) {
        let Some(hm) = self.pending.mode.and_then(hearing_mode) else { return };
        let ep = Endpoint { pos: from.pos, power_w: self.pending.power_w, antenna: from.antenna, site: None };
        let tx = PlayerTx { call: call.to_string(), freq_hz: self.pending.freq_hz, mode: hm, text: text.to_string(), ep };
        self.answer.hear_player_tx(&tx, env, unix);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_skywave::ai::world::BotRow;

    fn row(call: &str, with: Option<&str>) -> BotRow {
        BotRow {
            call: call.into(),
            city: String::new(),
            country: String::new(),
            country_code: String::new(),
            grid: String::new(),
            lat_deg: 0.0,
            lon_deg: 0.0,
            mode: HMode::Cw,
            freq_hz: 14.0e6,
            last_text: String::new(),
            in_qso_with: with.map(String::from),
            distance_km: 0.0,
            snr_db: 0.0,
        }
    }

    fn cw(call: &str) -> Station {
        Station {
            name: call.into(),
            pos: LatLon::new(0.0, 0.0),
            freq_hz: 14.0e6,
            power_w: 100.0,
            modulation: Modulation::Cw { text: "X".into(), wpm: 20.0 },
        }
    }

    #[test]
    fn only_bots_talking_to_the_player_reply() {
        let mut out = WorldOut::default();
        out.rows = vec![row("DL1AAA", Some("N0ME")), row("F5BBB", Some("G3CCC")), row("EA1DDD", None)];
        out.stations = vec![cw("DL1AAA"), cw("F5BBB"), cw("EA1DDD")];
        let r = reply_stations(&out, "n0me");
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].name, "DL1AAA");
        assert!(reply_stations(&out, "").is_empty());
        assert_eq!(ambient_stations(&out).len(), 3);
    }

    #[test]
    fn digital_becomes_carrier() {
        let d = DigitalTx {
            call: "K1ABC".into(),
            freq_hz: 7.074e6,
            mode: HMode::Ft8,
            text: "CQ".into(),
            start_unix: 0.0,
            power_w: 5.0,
            pos: LatLon::new(1.0, 2.0),
        };
        let s = digital_station(&d);
        assert_eq!(s.name, "K1ABC");
        assert!(matches!(s.modulation, Modulation::Carrier));
    }

    #[test]
    fn contact_becomes_a_qso_with_place() {
        let ps = persona::generate(WORLD_SEED, WORLD_BOTS);
        let p = &ps[0];
        let c = PlayerContact {
            bot_call: p.call.clone(),
            bot_name: None,
            bot_grid: Some(p.grid.clone()),
            mode: HMode::Cw,
            freq_hz: 14.03e6,
            rst_sent: "579".into(),
            rst_rcvd: "599".into(),
            utc: 1.8e9,
        };
        let (q, place) = contact_to_qso(&c, &ps, "N0ME", LatLon::new(50.0, 8.0));
        assert_eq!(q.call, p.call);
        assert_eq!(q.mode, "CW");
        assert_eq!((q.rst_sent.as_str(), q.rst_rcvd.as_str()), ("579", "599"));
        assert_eq!(q.my_call, "N0ME");
        assert!(place.contains(&p.country));
        assert!(q.distance_km >= 0.0);
    }

    #[test]
    fn modes_and_gain() {
        assert_eq!(hearing_mode(TxMode::Lsb), Some(HMode::Ssb));
        assert_eq!(hearing_mode(TxMode::Sstv), None);
        assert_eq!(relay_gain(30.0), 1.0);
        assert!(relay_gain(10.0) < 0.2);
        assert_eq!(relay_gain(f64::NAN), 0.0);
        assert_eq!(relay_gain(80.0), 1.0);
    }

    #[test]
    fn no_relay_outside_any_passband() {
        let sats = onair_skywave::space::sat_catalog::catalog();
        let ant = onair_skywave::antenna::Antenna::default();
        // 7 MHz is in no amateur satellite uplink passband.
        assert!(best_relay(&sats, 7.1e6, (50.0, 8.0), 100.0, &ant, (50.0, 8.0), 1.79e9).is_none());
    }
}
