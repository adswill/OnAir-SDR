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

use crate::data::settings::Settings;

/// Listener noise power in 2500 Hz used for the downlink budget, dBW.
const RX_NOISE_DBW: f64 = -150.0;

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

fn mode_name(m: HMode) -> &'static str {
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

    /// Stations for `Band::set_stations`: fixed world stations, ambient bots
    /// and bots currently answering the player.
    pub fn tick(&mut self, unix: f64, listener: &Endpoint, env: &Env) -> Vec<Station> {
        let mut v = worldstations::stations_at(unix as i64);
        v.extend(ambient_stations(&self.shared.tick(unix, self.humans, listener.pos)));
        let out = self.answer.tick(unix, self.humans, listener, env, &[]);
        v.extend(reply_stations(&out, &self.player_call));
        self.contacts.extend(out.player_contacts);
        v
    }

    pub fn take_contacts(&mut self) -> Vec<PlayerContact> {
        std::mem::take(&mut self.contacts)
    }

    /// The player's transmit messages: the bots near the frequency hear typed text.
    pub fn on_tx(&mut self, msgs: &[ClientMsg], call: &str, s: &Settings, unix: f64, env: &Env) {
        if self.player_call != call {
            self.player_call = call.to_string();
        }
        for m in msgs {
            match m {
                ClientMsg::TransmitStart { mode, freq_hz, power_w, text } => {
                    self.pending = Pending { mode: mode_from_code(*mode), freq_hz: *freq_hz, power_w: f64::from(*power_w) };
                    if !text.is_empty() {
                        self.hear(text, call, s, unix, env);
                    }
                }
                _ => {}
            }
        }
    }

    fn hear(&mut self, text: &str, call: &str, s: &Settings, unix: f64, env: &Env) {
        let Some(hm) = self.pending.mode.and_then(hearing_mode) else { return };
        let ep = Endpoint { pos: LatLon::new(s.lat_deg, s.lon_deg), power_w: self.pending.power_w, antenna: s.rx_antenna, site: None };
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
