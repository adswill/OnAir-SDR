// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Server side: the shared band. Holds the transmitters, solar flux and clock,
//! and works out what a listener at any place can hear.

use crate::geo::LatLon;
use crate::link::{Link, LinkEx};
use crate::path_model::{self, Endpoint, Env};
use crate::spaceweather::SpaceWeather;
use crate::propagation::{self, Conditions, PathResult};
use crate::solar::SimTime;
use crate::stations::Station;

/// Seed of the shared ionosphere state (wander and sporadic-E clouds) used by every path.
pub const IONOSPHERE_SEED: u64 = 1;

/// Id of a station that stays the same while stations come and go: a hash of its name
/// and frequency. The band synthesiser keeps each signal's phase and fading by this id.
pub fn stable_station_id(name: &str, freq_hz: f64) -> u32 {
    let mut h: u32 = 0x811C_9DC5;
    for b in name.bytes().chain((freq_hz.round() as i64).to_le_bytes()) {
        h = (h ^ u32::from(b)).wrapping_mul(0x0100_0193);
    }
    // The top bit is kept clear: ids with it set belong to other players.
    h & 0x7FFF_FFFF
}

pub struct Band {
    stations: Vec<Station>,
    sfi: f64,
    time: SimTime,
    space: SpaceWeather,
}

impl Band {
    pub fn new(stations: Vec<Station>, sfi: f64, time: SimTime) -> Band {
        Band {
            stations,
            sfi,
            time,
            space: SpaceWeather::default(),
        }
    }

    pub fn time(&self) -> SimTime {
        self.time
    }

    pub fn advance(&mut self, secs: f64) {
        self.time = self.time.advanced(secs);
    }

    pub fn set_sfi(&mut self, sfi: f64) {
        self.sfi = sfi;
    }

    /// Replace the whole station set (shared world, fixed stations, replies).
    pub fn set_stations(&mut self, stations: Vec<Station>) {
        self.stations = stations;
    }

    /// The stations on the band, in the order `links_ex_for` reports them.
    pub fn stations(&self) -> &[Station] {
        &self.stations
    }

    pub fn station_count(&self) -> usize {
        self.stations.len()
    }

    pub fn set_space_weather(&mut self, s: SpaceWeather) {
        self.space = s;
    }

    /// Approximate Unix time of the band clock. Uses a fixed year: day 1 is
    /// 2026-01-01 00:00 UTC (1_767_225_600 s), so the year never rolls over.
    pub fn unix_secs(&self) -> f64 {
        const EPOCH_2026: f64 = 1_767_225_600.0;
        EPOCH_2026
            + (self.time.day_of_year as f64 - 1.0) * 86_400.0
            + self.time.utc_hours * 3_600.0
    }

    /// Like `links_for`, but through the end-to-end path model: antennas,
    /// fading profile, local noise excess and usability per station.
    pub fn links_ex_for(
        &self,
        rx: &Endpoint,
        env_kind: crate::noise::Environment,
        space: &SpaceWeather,
    ) -> Vec<LinkEx> {
        self.stations
            .iter()
            .enumerate()
            .map(|(i, st)| {
                let tx = Endpoint {
                    pos: st.pos,
                    power_w: st.power_w,
                    antenna: Default::default(),
                    site: None,
                };
                let env = Env {
                    time: self.time,
                    sfi: self.sfi,
                    k_index: space.k_index,
                    space: *space,
                    // One ionosphere for every path: its slow wander and the sporadic-E
                    // clouds are the same for all stations and change smoothly with time.
                    seed: IONOSPHERE_SEED,
                    unix_secs: self.unix_secs(),
                };
                let f_mhz = st.freq_hz / 1e6;
                let out = path_model::compute(&tx, rx, f_mhz, &env);
                let power = (10.0 * st.power_w.log10() - out.loss_db).max(-300.0);
                let power = if power.is_finite() { power } else { -300.0 };
                let noise = path_model::receiver_noise_db(rx, f_mhz, env_kind, &env)
                    - crate::noise::combined_fam_db(env_kind, f_mhz);
                let extra = if noise.is_finite() { noise.clamp(0.0, 40.0) } else { 0.0 };
                LinkEx {
                    link: Link {
                        station_id: stable_station_id(&st.name, st.freq_hz),
                        name: st.name.clone(),
                        freq_hz: st.freq_hz,
                        rx_power_dbw: power as f32,
                        fade_seed: (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15),
                        modulation: st.modulation.clone(),
                    },
                    fading: out.fading,
                    extra_noise_db: extra,
                    usable: out.usable,
                }
            })
            .collect()
    }

    /// What a listener at `rx` can hear right now, one Link per station.
    /// Stations are never skipped; the listener's bridge decides what is in band.
    pub fn links_for(&self, rx: LatLon) -> Vec<Link> {
        self.stations
            .iter()
            .enumerate()
            .map(|(i, st)| {
                let path = self.path_for(i, rx);
                Link {
                    station_id: i as u32,
                    name: st.name.clone(),
                    freq_hz: st.freq_hz,
                    rx_power_dbw: (10.0 * st.power_w.log10() - path.loss_db) as f32,
                    fade_seed: (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15),
                    modulation: st.modulation.clone(),
                }
            })
            .collect()
    }

    /// The full path result for one station, for tests and tools.
    pub fn path_for(&self, index: usize, rx: LatLon) -> PathResult {
        let st = &self.stations[index];
        propagation::path(
            st.pos,
            rx,
            st.freq_hz / 1e6,
            Conditions {
                sfi: self.sfi,
                time: self.time,
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stations::{default_stations, Modulation};

    fn station(pos: LatLon, freq_hz: f64, power_w: f64) -> Station {
        Station {
            name: "T".into(),
            pos,
            freq_hz,
            power_w,
            modulation: Modulation::Carrier,
        }
    }

    fn london() -> LatLon {
        LatLon::new(51.5074, -0.1278)
    }

    fn new_york() -> LatLon {
        LatLon::new(40.7128, -74.0060)
    }

    #[test]
    fn one_link_per_station_with_distinct_seeds() {
        let band = Band::new(default_stations(), 120.0, SimTime::new(80, 12.0));
        let links = band.links_for(LatLon::new(52.0, 5.0));
        assert_eq!(links.len(), band.station_count());
        for (i, l) in links.iter().enumerate() {
            assert_eq!(l.station_id, i as u32);
        }
        for i in 0..links.len() {
            for j in (i + 1)..links.len() {
                assert_ne!(links[i].fade_seed, links[j].fade_seed);
            }
        }
    }

    #[test]
    fn day_20m_is_stronger_than_night_20m() {
        let st = || vec![station(london(), 14_100_000.0, 1000.0)];
        let day = Band::new(st(), 150.0, SimTime::new(80, 14.5));
        let night = Band::new(st(), 70.0, SimTime::new(80, 2.5));
        let d = day.links_for(new_york())[0].rx_power_dbw;
        let n = night.links_for(new_york())[0].rx_power_dbw;
        assert!(d > n, "day {d} vs night {n}");
    }

    #[test]
    fn advance_moves_clock_one_hour() {
        let mut band = Band::new(Vec::new(), 100.0, SimTime::new(80, 5.0));
        band.advance(3600.0);
        assert_eq!(band.time().day_of_year, 80);
        assert!((band.time().utc_hours - 6.0).abs() < 1e-9);
    }

    #[test]
    fn rx_power_matches_path_loss() {
        let band = Band::new(
            vec![station(london(), 14_100_000.0, 250.0)],
            100.0,
            SimTime::new(80, 12.0),
        );
        let rx = new_york();
        let p = band.path_for(0, rx);
        let expect = 10.0 * 250.0_f64.log10() - p.loss_db;
        let got = band.links_for(rx)[0].rx_power_dbw as f64;
        assert!((got - expect).abs() < 1e-4, "{got} vs {expect}");
    }

    #[test]
    fn nearby_station_uses_ground_wave_and_beats_far_one() {
        let rx = LatLon::new(0.0, 0.0);
        // About 50 km north, and about 3000 km east, on the equator.
        let near = station(LatLon::new(0.45, 0.0), 7_000_000.0, 1000.0);
        let far = station(LatLon::new(0.0, 27.0), 7_000_000.0, 1000.0);
        let band = Band::new(vec![near, far], 100.0, SimTime::new(80, 12.0));
        assert_eq!(band.path_for(0, rx).hops, 0);
        let links = band.links_for(rx);
        assert!(
            links[0].rx_power_dbw > links[1].rx_power_dbw,
            "{} vs {}",
            links[0].rx_power_dbw,
            links[1].rx_power_dbw
        );
    }

    fn rx_ep(pos: LatLon) -> Endpoint {
        Endpoint { pos, power_w: 0.0, antenna: Default::default(), site: None }
    }

    #[test]
    fn links_ex_basic_properties() {
        let rx = LatLon::new(0.0, 0.0);
        let near = station(LatLon::new(0.45, 0.0), 7_000_000.0, 1000.0);
        let far = station(LatLon::new(0.0, 27.0), 7_000_000.0, 1000.0);
        let band = Band::new(vec![near, far], 100.0, SimTime::new(80, 12.0));
        let sw = SpaceWeather::default();
        let env = crate::noise::Environment::Residential;
        let a = band.links_ex_for(&rx_ep(rx), env, &sw);
        assert_eq!(a.len(), band.station_count());
        for l in &a {
            assert!(l.link.rx_power_dbw.is_finite());
            assert!((0.0..=40.0).contains(&l.extra_noise_db), "{}", l.extra_noise_db);
        }
        assert!(a[0].link.rx_power_dbw > a[1].link.rx_power_dbw);
        let b = band.links_ex_for(&rx_ep(rx), env, &sw);
        assert_eq!(a, b);
    }

    #[test]
    fn links_ex_14mhz_night_low_sfi_unusable() {
        let band = Band::new(
            vec![station(london(), 14_100_000.0, 1000.0)],
            70.0,
            SimTime::new(80, 2.5),
        );
        let sw = SpaceWeather { sfi: 70.0, ..SpaceWeather::default() };
        let out = band.links_ex_for(&rx_ep(new_york()), crate::noise::Environment::Rural, &sw);
        assert!(!out[0].usable);
    }
}
