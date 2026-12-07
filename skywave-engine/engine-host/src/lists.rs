// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The `stations`, `players` and `sky` messages.

use std::collections::HashMap;
use std::f64::consts::PI;

use onair_skywave::antenna::Antenna;
use onair_skywave::geo::LatLon;
use onair_skywave::path_model::{compute, Endpoint, Env};
use onair_skywave::prediction::{ModeKind, Planner};
use onair_skywave::reports::grid_square;
use onair_skywave::sky_state::SkyState;
use onair_skywave::solar::SimTime;
use onair_skywave::spaceweather::SpaceWeather;
use onair_skywave::worldstations::{self, Kind};
use serde_json::{json, Value};

use crate::data::settings::Settings;
use crate::data::station_rows::StationRow;
use crate::air::{Air, OWN_ID};
use crate::chan::{self, GEO_SHIFT_HZ, GEO_UP, LEO, LEO_DOWN_HZ};
use crate::rx::noise_dbm;
use crate::sites::Site;

/// Most stations in one message.
const MAX_STATIONS: usize = 600;

/// The bands in the `sky` message: name, low Hz, high Hz.
const BANDS: [(&str, f64, f64); 16] = [
    ("160m", 1.81e6, 2.0e6),
    ("80m", 3.5e6, 3.8e6),
    ("60m", 5.3515e6, 5.3665e6),
    ("40m", 7.0e6, 7.2e6),
    ("30m", 10.1e6, 10.15e6),
    ("20m", 14.0e6, 14.35e6),
    ("17m", 18.068e6, 18.168e6),
    ("15m", 21.0e6, 21.45e6),
    ("12m", 24.89e6, 24.99e6),
    ("10m", 28.0e6, 29.7e6),
    ("6m", 50.0e6, 52.0e6),
    ("4m", 70.0e6, 70.5e6),
    ("2m", 144.0e6, 146.0e6),
    ("70cm", 430.0e6, 440.0e6),
    ("23cm", 1240.0e6, 1300.0e6),
    ("13cm", 2300.0e6, 2450.0e6),
];

pub fn kind_name(k: Kind) -> &'static str {
    match k {
        Kind::Broadcast => "broadcast",
        Kind::TimeSignal => "time",
        Kind::Ncdxf | Kind::Beacon => "beacon",
        _ => "utility",
    }
}

/// Ids of the pre-made world stations and what each is.
pub fn world_kinds() -> HashMap<String, &'static str> {
    worldstations::all().iter().map(|s| (s.id.to_string(), kind_name(s.kind))).collect()
}

fn round1(v: f64) -> f64 {
    if v.is_finite() {
        (v * 10.0).round() / 10.0
    } else {
        0.0
    }
}

fn station(s: &Settings, r: &StationRow, kinds: &HashMap<String, &'static str>) -> Value {
    let kind = kinds.get(&r.call).copied();
    // Row SNR is against a fixed -130 dBW floor.
    entry(s, format!("{}@{}", r.call, (r.freq_hz / 1000.0).round()), if kind.is_some() { &r.name } else { &r.call },
        kind.unwrap_or("bot"), &r.mode.to_ascii_lowercase(), r.freq_hz, r.pos(), r.power_w, Some(r.snr_db - 130.0))
}

/// Level of something heard at the site: signal, SNR, distance and bearing fields.
fn entry(s: &Settings, id: String, name: &str, kind: &str, mode: &str, freq_hz: f64, pos: LatLon, power_w: f64, rx_dbw: Option<f64>) -> Value {
    let signal = rx_dbw.map_or(-200.0, |d| d + 30.0);
    let me = LatLon::new(s.lat_deg, s.lon_deg);
    json!({
        "id": id, "name": name, "kind": kind, "mode": mode, "freqHz": freq_hz, "lat": pos.lat_deg, "lon": pos.lon_deg,
        "powerW": power_w, "signalDbm": round1(signal),
        "snrDb": round1(if rx_dbw.is_some() { signal - noise_dbm(s, freq_hz) } else { -100.0 }),
        "distanceKm": round1(onair_skywave::geo::great_circle_km(me, pos)),
        "bearingDeg": round1(onair_skywave::longpath::short_path_bearing_deg(me, pos)), "onAir": rx_dbw.is_some(),
    })
}

fn satellites(s: &Settings, site: &Site, unix: f64) -> [Value; 2] {
    let (lat, lon, _) = onair_skywave::space::satellite::position(&LEO, unix);
    let (el, _, km) = onair_skywave::space::satellite::look_angles(&LEO, unix, site.lat, site.lon);
    let down = (el > 0.0).then(|| 10.0 * LEO.eirp_w.log10() - onair_skywave::space::satellite::path_loss_db(km, LEO.downlink_mhz));
    [
        entry(s, "sat:geo".into(), "Geostationary relay (up 2400.000-2400.500 MHz)", "satellite", "linear",
            GEO_UP.0 + GEO_SHIFT_HZ, LatLon::new(0.0, 25.9), 10.0, site.geo.then_some(-130.0)),
        entry(s, "sat:leo".into(), "Low-orbit FM repeater (up 145.990 MHz)", "satellite", "fm", LEO_DOWN_HZ, LatLon::new(lat, lon), LEO.eirp_w, down),
    ]
}

/// `stations` (strongest first) and `players`, as heard at the site.
pub fn stations_and_players(
    s: &Settings,
    site: &Site,
    rows: &[StationRow],
    air: &Air,
    unix: f64,
    kinds: &HashMap<String, &'static str>,
) -> (Value, Value) {
    let mut stations: Vec<Value> = rows.iter().map(|r| station(s, r, kinds)).collect();
    stations.extend(satellites(s, site, unix));
    let mut players = Vec::new();
    for (id, m) in air.on_air() {
        if *id == OWN_ID {
            continue;
        }
        let path = chan::path(&m.source, site, &air.weather, unix);
        let freq = path.map_or(m.source.freq_hz, |p| p.freq_hz);
        let e = entry(s, format!("player:{id}"), &m.from, "player", &m.mode_id, freq, m.source.pos, m.source.power_w, path.map(|p| p.rx_dbw));
        players.push(json!({
            "callsign": m.from, "grid": grid_square(m.source.pos), "mode": m.mode_id, "freqHz": freq,
            "snrDb": e["snrDb"], "lat": m.source.pos.lat_deg, "lon": m.source.pos.lon_deg, "onAir": true,
        }));
        stations.push(e);
    }
    let level = |v: &Value| v["signalDbm"].as_f64().unwrap_or(-200.0);
    stations.sort_by(|a, b| level(b).total_cmp(&level(a)));
    stations.truncate(MAX_STATIONS);
    (json!({"type": "stations", "list": stations}), json!({"type": "players", "list": players}))
}

/// Point `km` from `from` on bearing `deg`.
fn destination(from: LatLon, deg: f64, km: f64) -> LatLon {
    let d = km / 6371.0;
    let (lat, lon, b) = (from.lat_deg * PI / 180.0, from.lon_deg * PI / 180.0, deg * PI / 180.0);
    let lat2 = (lat.sin() * d.cos() + lat.cos() * d.sin() * b.cos()).asin();
    let lon2 = lon + (b.sin() * d.sin() * lat.cos()).atan2(d.cos() - lat.sin() * lat2.sin());
    LatLon::new(lat2 * 180.0 / PI, (lon2 * 180.0 / PI + 540.0).rem_euclid(360.0) - 180.0)
}

/// 2 open, 1 marginal, 0 closed, from the best SSB circuit probability found.
pub fn band_state(p: f32) -> u8 {
    if p >= 0.5 {
        2
    } else if p >= 0.15 {
        1
    } else {
        0
    }
}

/// The `sky` message: space weather from the server, MUF of a 3000 km hop and each
/// band's state for 100 W SSB from here to places 800, 3000 and 8000 km away.
pub fn sky_message(s: &Settings, sky: &SkyState, unix: f64) -> Value {
    let me = LatLon::new(s.lat_deg, s.lon_deg);
    let t = SimTime::from_unix_secs(unix);
    let planner = Planner::new(sky.sfi, sky.ssn, (1, t.day_of_year));
    let end = |pos: LatLon, antenna: Antenna| Endpoint { pos, power_w: 100.0, antenna, site: None };
    let env = Env {
        time: t,
        sfi: sky.sfi,
        k_index: sky.k_index,
        space: SpaceWeather { sfi: sky.sfi, ..SpaceWeather::default() },
        seed: 1,
        unix_secs: unix,
    };
    let bearings = [0.0, 90.0, 180.0, 270.0];
    let muf: f64 = bearings
        .iter()
        .map(|&b| compute(&end(me, s.rx_antenna), &end(destination(me, b, 3000.0), Antenna::default()), 14.0, &env).muf_mhz)
        .filter(|m| m.is_finite())
        .sum::<f64>()
        / bearings.len() as f64;
    let targets: Vec<LatLon> = [800.0, 3000.0, 8000.0].iter().flat_map(|&km| bearings.iter().map(move |&b| destination(me, b, km))).collect();
    let bands: Vec<Value> = BANDS
        .iter()
        .map(|&(name, low, high)| {
            if low >= 30e6 {
                // 2 sporadic E within reach, 1 local and tropo only.
                let es = [900.0, 1500.0].iter().any(|&km| {
                    bearings.iter().any(|&b| {
                        let from = destination(me, b, km);
                        let src = chan::Source { freq_hz: low, power_w: 100.0, pos: from, antenna: Antenna::default(), height_m: 10.0 };
                        let site = Site { id: "", name: "", lat: s.lat_deg, lon: s.lon_deg, port: 0, geo: false };
                        chan::path(&src, &site, &env.space, unix).is_some_and(|p| p.fading.is_some_and(|f| f.doppler_spread_hz == 2.0))
                    })
                });
                return json!({"name": name, "lowHz": low, "highHz": high, "state": if es { 2 } else { 1 }});
            }
            let f = [(low + high) / 2e6];
            let p = targets
                .iter()
                .filter_map(|&to| planner.best_band_now(me, to, t.utc_hours, &f, ModeKind::Ssb, 100.0, s.rx_antenna, Antenna::default()))
                .fold(0.0f32, |m, (_, p)| m.max(p));
            json!({"name": name, "lowHz": low, "highHz": high, "state": band_state(p)})
        })
        .collect();
    let xray = ["B", "C", "M", "X"][usize::from(sky.flare.min(3))];
    json!({
        "type": "sky", "sfi": round1(sky.sfi), "kIndex": round1(sky.k_index), "aIndex": round1(sky.a_index),
        "mufHz": (muf.max(0.0) * 1e6).round(), "xray": xray, "bands": bands,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stations_carry_every_contract_field() {
        let site = crate::sites::find("europe");
        let s = crate::rx::settings_for(site, onair_skywave::noise::Environment::Rural, 7e6, 768_000.0);
        let tx = worldstations::active_at(1_795_000_000);
        let rows: Vec<StationRow> = tx.iter().map(|t| crate::data::station_rows::from_world(t).1).collect();
        let (st, pl) = stations_and_players(&s, site, &rows, &Air::default(), 1_795_000_000.0, &world_kinds());
        let list = st["list"].as_array().unwrap();
        assert!(list.len() > 2);
        for k in ["id", "name", "kind", "mode", "freqHz", "lat", "lon", "powerW", "signalDbm", "snrDb", "distanceKm", "bearingDeg", "onAir"] {
            assert!(list.iter().all(|e| !e[k].is_null()), "{k}");
        }
        assert_eq!(list.iter().filter(|e| e["kind"] == "satellite").count(), 2);
        assert!(!list.iter().any(|e| e["kind"] == "bot"));
        assert_eq!(pl["list"].as_array().unwrap().len(), 0);
    }

    #[test]
    fn sky_has_muf_and_every_band() {
        let sky = onair_skywave::sky_state::build(1_795_000_000.0, &SpaceWeather::default(), 1);
        let m = sky_message(&Settings::default(), &sky, 1_795_000_000.0);
        assert!(m["mufHz"].as_f64().unwrap() > 1e6);
        assert_eq!(m["bands"].as_array().unwrap().len(), 16);
        assert!(m["bands"].as_array().unwrap().iter().any(|b| b["state"] != 0));
        assert_eq!((band_state(0.9), band_state(0.2), band_state(0.0)), (2, 1, 0));
    }
}
