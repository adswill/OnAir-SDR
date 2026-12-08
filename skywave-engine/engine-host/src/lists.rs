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
use crate::chan::{self, GEO_LON, GEO_SHIFT_HZ, GEO_TV_UP, GEO_UP, LEO, LEO_DOWN_HZ, LEO_UP_HZ};
use crate::engine::world::{Net, NETS, NET_CONTROL_W};
use crate::repeaters::REPEATERS;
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

/// The two relays. Beside the station fields: the uplink, where each end (`me` transmitting,
/// the site receiving) sees them, and for the low orbit the next pass both ends share.
fn satellites(s: &Settings, site: &Site, me: LatLon, unix: f64) -> [Value; 3] {
    use onair_skywave::space::satellite::{doppler_hz, look_angles, path_loss_db, position};
    let rx = LatLon::new(site.lat, site.lon);
    let at = chan::leo_time(unix);
    let (lat, lon, _) = position(&LEO, at);
    let (el, _, km) = look_angles(&LEO, at, site.lat, site.lon);
    let down = (el > 0.0).then(|| 10.0 * LEO.eirp_w.log10() - path_loss_db(km, LEO.downlink_mhz));
    let geo_el = chan::geo_elevation_deg(rx);
    let mut geo = entry(s, "sat:geo".into(), "Geostationary relay (up 2400.000-2400.500 MHz)", "satellite", "linear",
        GEO_UP.0 + GEO_SHIFT_HZ, LatLon::new(0.0, GEO_LON), 10.0, (geo_el > 0.0).then_some(-130.0));
    let mut tv = entry(s, "sat:geotv".into(), "Geostationary TV transponder (up 2401.500-2409.500 MHz)", "satellite", "dvbs2",
        GEO_TV_UP.0 + GEO_SHIFT_HZ, LatLon::new(0.0, GEO_LON), 10.0, (geo_el > 0.0).then_some(-130.0));
    let mut leo = entry(s, "sat:leo".into(), "Low-orbit FM repeater (up 145.990 MHz)", "satellite", "fm", LEO_DOWN_HZ, LatLon::new(lat, lon), LEO.eirp_w, down);
    leo["dopplerHz"] = json!(doppler_hz(&LEO, at, site.lat, site.lon).round());
    for (v, up, down_el, up_el) in [
        (&mut geo, GEO_UP.0, geo_el, chan::geo_elevation_deg(me)),
        (&mut tv, GEO_TV_UP.0, geo_el, chan::geo_elevation_deg(me)),
        (&mut leo, LEO_UP_HZ, el, look_angles(&LEO, at, me.lat_deg, me.lon_deg).0),
    ] {
        v["uplinkHz"] = json!(up);
        v["elevationDeg"] = json!(round1(down_el));
        v["upElevationDeg"] = json!(round1(up_el));
    }
    if let Some((start, end)) = chan::leo_pass(me, rx, unix) {
        leo["passStartUnix"] = json!(start.round());
        leo["passEndUnix"] = json!(end.round());
        // Highest at the receive site; a running pass counts from its real start.
        let up = |t: f64| look_angles(&LEO, chan::leo_time(t), site.lat, site.lon).0;
        let before = (1..240).map(|i| start - f64::from(i) * 15.0).map(up).take_while(|e| *e > 0.0);
        let after = (0..).map(|i| start + f64::from(i) * 15.0).take_while(|t| *t <= end).map(up);
        leo["maxElevationDeg"] = json!(round1(before.chain(after).fold(0.0, f64::max)));
    }
    [geo, leo, tv]
}

/// The ground repeaters that reach the site; `upInRange`: the user's station reaches it.
fn repeaters(s: &Settings, site: &Site, me: LatLon) -> impl Iterator<Item = Value> {
    let rx = LatLon::new(site.lat, site.lon);
    let near: Vec<Value> = REPEATERS
        .iter()
        .filter(|r| r.in_range(rx))
        .map(|r| {
            let name = format!("{} (up {:.3} MHz)", r.name, r.uplink_hz / 1e6);
            let level = Some(chan::repeater_dbw(r, rx));
            let mut e = entry(s, r.id.into(), &name, "repeater", "fm", r.downlink_hz, r.pos(), crate::repeaters::POWER_W, level);
            e["uplinkHz"] = json!(r.uplink_hz);
            e["rangeKm"] = json!(r.range_km);
            e["upInRange"] = json!(r.in_range(me));
            e
        })
        .collect();
    near.into_iter()
}

fn in_net(n: &Net, call: &str) -> bool {
    n.members.iter().any(|m| m.0 == call)
}

/// One row per scheduled net, on air with the level of whoever is sending.
fn nets<'a>(s: &'a Settings, rows: &'a [StationRow], unix: f64) -> impl Iterator<Item = Value> + 'a {
    NETS.iter().map(move |n| {
        let next = n.next_unix(unix);
        let heard = rows.iter().find(|r| next == 0 && in_net(n, &r.call));
        let (pos, power_w) = heard.map_or((LatLon::new(n.members[0].1, n.members[0].2), NET_CONTROL_W), |r| (r.pos(), r.power_w));
        let mut e = entry(s, n.id.into(), n.name, "net", "cw", n.freq_hz, pos, power_w, heard.map(|r| r.snr_db - 130.0));
        e["nextUnix"] = json!(next);
        e
    })
}

/// The catalogue stations: `gen`, `params` and `bandwidthHz` tell OnAir what to make.
fn catalogue_stations(s: &Settings, site: &Site, space: &SpaceWeather, unix: f64) -> Vec<Value> {
    crate::catalogue::entries()
        .iter()
        .map(|c| {
            let text = |k: &str| c[k].as_str().unwrap_or_default();
            let n = |k: &str| c[k].as_f64().unwrap_or(0.0);
            let pos = destination(LatLon::new(site.lat, site.lon), n("bearingDeg"), n("km"));
            let level = crate::catalogue::heard(c, pos, site, space, unix);
            let mut e = entry(s, text("id").into(), text("name"), text("kind"), text("modeId"), n("freqHz"), pos, n("powerW"), level);
            e["gen"] = json!(text("modeId"));
            e["params"] = json!(c["params"].to_string());
            e["bandwidthHz"] = json!(n("bandwidthHz"));
            e
        })
        .collect()
}

/// `stations` (strongest first) as heard at the site, and `players`, which stays empty: the
/// players are among the stations, and OnAir would show anyone in both lists twice.
pub fn stations_and_players(
    s: &Settings,
    site: &Site,
    rows: &[StationRow],
    air: &Air,
    unix: f64,
    kinds: &HashMap<String, &'static str>,
    me: LatLon,
) -> (Value, Value) {
    // Net members are listed as their net, not one by one.
    let single = rows.iter().filter(|r| !NETS.iter().any(|n| in_net(n, &r.call)));
    let mut stations: Vec<Value> = single.map(|r| station(s, r, kinds)).collect();
    stations.extend(nets(s, rows, unix));
    stations.extend(satellites(s, site, me, unix));
    stations.extend(repeaters(s, site, me));
    stations.extend(catalogue_stations(s, site, &air.weather, unix));
    for (id, m) in air.on_air() {
        if *id == OWN_ID {
            continue;
        }
        let path = chan::path(&m.source, site, &air.weather, unix);
        let freq = path.map_or(m.source.freq_hz, |p| p.freq_hz);
        let mut e = entry(s, format!("player:{id}"), &m.from, "player", &m.mode_id, freq, m.source.pos, m.source.power_w, path.map(|p| p.rx_dbw));
        e["grid"] = json!(grid_square(m.source.pos));
        stations.push(e);
    }
    let level = |v: &Value| v["signalDbm"].as_f64().unwrap_or(-200.0);
    stations.sort_by(|a, b| level(b).total_cmp(&level(a)));
    // The relays, the nets and the players are always listed, however weak.
    let always = |v: &Value| ["satellite", "repeater", "net", "player"].iter().any(|k| v["kind"] == *k) || v.get("gen").is_some();
    let (mut kept, mut rest): (Vec<Value>, Vec<Value>) = stations.into_iter().partition(always);
    rest.truncate(MAX_STATIONS.saturating_sub(kept.len()));
    rest.append(&mut kept);
    rest.sort_by(|a, b| level(b).total_cmp(&level(a)));
    let stations = rest;
    (json!({"type": "stations", "list": stations}), json!({"type": "players", "list": []}))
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
                        let site = Site { id: "", name: "", lat: s.lat_deg, lon: s.lon_deg, port: 0 };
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
    use crate::engine::world::WorldHost;

    #[test]
    fn stations_carry_every_contract_field() {
        let site = crate::sites::find("europe");
        let s = crate::rx::settings_for(site, onair_skywave::noise::Environment::Rural, 7e6, 768_000.0);
        let tx = worldstations::active_at(1_795_000_000);
        let rows: Vec<StationRow> = tx.iter().map(|t| crate::data::station_rows::from_world(t).1).collect();
        let (st, pl) = stations_and_players(&s, site, &rows, &Air::default(), 1_795_000_000.0, &world_kinds(), LatLon::new(site.lat, site.lon));
        let list = st["list"].as_array().unwrap();
        assert!(list.len() > 2);
        for k in ["id", "name", "kind", "mode", "freqHz", "lat", "lon", "powerW", "signalDbm", "snrDb", "distanceKm", "bearingDeg", "onAir"] {
            assert!(list.iter().all(|e| !e[k].is_null()), "{k}");
        }
        let sats: Vec<&Value> = list.iter().filter(|e| e["kind"] == "satellite").collect();
        assert_eq!(sats.len(), 3);
        assert!(sats.iter().any(|e| e["id"] == "sat:geotv" && e["uplinkHz"] == 2_401.5e6));
        assert!(sats.iter().all(|e| e["uplinkHz"].is_number() && e["elevationDeg"].is_number() && e["upElevationDeg"].is_number()));
        assert!(sats.iter().any(|e| e["passStartUnix"].is_number()));
        let rpts: Vec<&Value> = list.iter().filter(|e| e["kind"] == "repeater").collect();
        assert_eq!(rpts.len(), 2);
        assert!(rpts.iter().all(|e| e["uplinkHz"].is_number() && e["upInRange"] == true && e["onAir"] == true));
        assert!(!list.iter().any(|e| e["kind"] == "bot"));
        assert_eq!(pl["list"].as_array().unwrap().len(), 0);
    }

    #[test]
    fn a_player_is_listed_once_with_the_level_at_the_site() {
        let (site, unix) = (crate::sites::find("europe"), 1_795_000_000.0);
        let s = crate::rx::settings_for(site, onair_skywave::noise::Environment::Rural, 433e6, 768_000.0);
        let st = crate::control::Station::default();
        let at = json!({"freqHz": 433.0e6, "lat": site.lat + 0.05, "lon": site.lon, "modeId": "fm"});
        let mut air = Air::default();
        air.begin(7, crate::control::tx_meta(&at, "T1AAA", &st).unwrap());
        let (stations, players) = stations_and_players(&s, site, &[], &air, unix, &world_kinds(), st.pos);
        let shown: Vec<&Value> = [&stations, &players]
            .iter()
            .flat_map(|m| m["list"].as_array().unwrap())
            .filter(|e| e["name"] == "T1AAA" || e["callsign"] == "T1AAA")
            .collect();
        assert_eq!(shown.len(), 1, "{shown:?}");
        let rx_dbw = chan::path(&air.on_air().next().unwrap().1.source, site, &air.weather, unix).unwrap().rx_dbw;
        assert_eq!(shown[0]["signalDbm"], json!(round1(rx_dbw + 30.0)));
        assert_eq!(shown[0]["snrDb"], json!(round1(rx_dbw + 30.0 - noise_dbm(&s, 433e6))));
        assert_eq!((&shown[0]["kind"], &shown[0]["grid"]), (&json!("player"), &json!(grid_square(LatLon::new(site.lat + 0.05, site.lon)))));
    }

    #[test]
    fn nets_are_on_air_only_in_their_schedule_and_listed_once() {
        let site = crate::sites::find("europe");
        let s = crate::rx::settings_for(site, onair_skywave::noise::Environment::Rural, 3.56e6, 768_000.0);
        let me = LatLon::new(site.lat, site.lon);
        let hour = 1_795_000_000 / 3600 * 3600;
        let net = &NETS[0];
        let rx = crate::data::settings::Settings::default();
        let ep = Endpoint { pos: me, power_w: 100.0, antenna: rx.rx_antenna, site: None };
        let mut host = WorldHost::new();
        // Before, first second, last second, just after.
        for (at, next) in [(-1, hour), (0, 0), (719, 0), (720, hour + 3600)] {
            let unix = f64::from(hour + at);
            let env = Env { time: SimTime::from_unix_secs(unix), sfi: 100.0, k_index: 2.0, space: SpaceWeather::default(), seed: 1, unix_secs: unix };
            let on = host.tick(unix, &ep, &env);
            assert_eq!(on.iter().filter(|t| in_net(net, &t.name)).count(), usize::from(next == 0), "{at}");
            if next == 0 {
                assert!(in_net(net, &on.last().unwrap().name));
            }
            let rows: Vec<StationRow> = on.iter().map(|t| crate::data::station_rows::from_station(t, Some(-100.0))).collect();
            let (st, _) = stations_and_players(&s, site, &rows, &Air::default(), unix, &world_kinds(), me);
            let list = st["list"].as_array().unwrap();
            assert!(!list.iter().any(|e| NETS.iter().any(|n| in_net(n, e["name"].as_str().unwrap()))));
            let row: Vec<&Value> = list.iter().filter(|e| e["id"] == net.id).collect();
            assert_eq!(row.len(), 1);
            let r = row[0];
            assert_eq!((&r["kind"], &r["mode"], &r["name"], &r["freqHz"]), (&json!("net"), &json!("cw"), &json!(net.name), &json!(net.freq_hz)));
            assert_eq!((&r["nextUnix"], &r["onAir"]), (&json!(next), &json!(next == 0)), "{at}");
        }
    }

    #[test]
    fn a_net_is_always_near_and_control_takes_every_other_turn() {
        for unix in (0..3600).step_by(10).map(f64::from) {
            assert!(NETS.iter().any(|n| n.next_unix(unix) == 0 || n.next_unix(unix) - unix as i64 <= 900), "{unix}");
        }
        let calls: Vec<String> = (0..8).map(|t| NETS[0].speaker(f64::from(t * 30)).unwrap().name).collect();
        assert_eq!(calls, ["Q1HB", "Q2HB", "Q1HB", "Q3HB", "Q1HB", "Q4HB", "Q1HB", "Q2HB"]);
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

    #[test]
    fn the_low_orbit_carries_its_doppler_and_peak_elevation() {
        let site = crate::sites::find("europe");
        let me = LatLon::new(site.lat, site.lon);
        let (start, end) = chan::leo_pass(me, me, 1_795_000_000.0).unwrap();
        let at = |t: f64| {
            let s = crate::rx::settings_for(site, onair_skywave::noise::Environment::Rural, 437.8e6, 768_000.0);
            satellites(&s, site, me, t)[1].clone()
        };
        let (early, late) = (at(start), at(end - 15.0));
        assert!(early["dopplerHz"].as_f64().unwrap() > 1000.0 && late["dopplerHz"].as_f64().unwrap() < -1000.0);
        let peak = early["maxElevationDeg"].as_f64().unwrap();
        assert!(peak > 0.0 && peak >= early["elevationDeg"].as_f64().unwrap());
        // The same pass, asked about when it is nearly over.
        assert!((late["maxElevationDeg"].as_f64().unwrap() - peak).abs() < 1.0);
    }
}
