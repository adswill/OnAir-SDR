// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! One pure, single-threaded simulated world as a single listener sees it.
//! The desktop engine, the headless bridge and the tests all drive this.
//!
//! Analogue stations (the fixed defaults and the CW bots) go through the
//! `Synth`, which only produces bytes. Digital bots (FT8, PSK31, RTTY) are
//! pre-rendered as low-rate baseband bursts and added by the session on top
//! of the synth bytes (decode, add, requantise), so a block with an audible
//! digital voice picks up one extra 8-bit rounding (about 0.29 counts rms).
//! When no digital voice is in band the synth bytes pass through untouched.
//! Digital voices are not faded and bypass the dongle front end.

use crate::ai::world::{BotRow, ContactNote, PlayerSignal, World};
use crate::ai::hearing::Mode;
use crate::antenna::Antenna;
use crate::band::Band;
use crate::cplx::C;
use crate::geo::LatLon;
use crate::link::LinkEx;
use crate::live::LiveWeather;
use crate::noise::{combined_fam_db, noise_power_dbw, Environment};
use crate::path_model::{self, Endpoint};
use crate::real::{dongle::DongleModel, lightning, weather};
use crate::render::amplitude_from_snr_db;
use crate::sky_state::{self, SkyState};
use crate::solar::SimTime;
#[cfg(test)]
use crate::spaceweather::SpaceWeather;
#[cfg(test)]
use crate::stations::default_stations;
use crate::stations::Station;
use crate::synth::{Synth, SynthConfig};
use crate::tx::{ft8, psk31, rtty};

const VOICE_RATE: f64 = 8000.0;
const SKY_PERIOD_SECS: f64 = 60.0;
const NOISE_SIGMA: f64 = 12.0;
const MAX_CONTACTS: usize = 200;

#[derive(Clone, Debug)]
pub struct SessionConfig {
    pub rx: Endpoint,
    pub env_kind: Environment,
    pub rate_hz: f64,
    pub center_hz: f64,
    pub seed: u64,
    pub max_bots: usize,
    pub humans: usize,
    pub use_dongle: bool,
    pub time_scale: f64,
    pub start_unix: f64,
}

impl Default for SessionConfig {
    fn default() -> Self {
        SessionConfig {
            rx: Endpoint {
                pos: LatLon::new(51.5, -0.1),
                power_w: 0.0,
                antenna: Antenna::default(),
                site: None,
            },
            env_kind: Environment::Residential,
            rate_hz: 250_000.0,
            center_hz: 7_100_000.0,
            seed: 1,
            max_bots: 30,
            humans: 0,
            use_dongle: false,
            // Real current time, floored to the minute.
            start_unix: std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| (d.as_secs() / 60 * 60) as f64)
                .unwrap_or(1_767_225_600.0 + 20.0 * 3600.0),
            time_scale: 1.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SessionStatus {
    pub sim_unix: f64,
    pub links: Vec<LinkEx>,
    pub bot_rows: Vec<BotRow>,
    pub contacts: Vec<ContactNote>,
    pub sky_age_secs: f64,
    pub noise_excess_db: f64,
}

/// A digital bot's burst, streamed as baseband from a pre-rendered buffer.
struct DigitalVoice {
    call: String,
    mode: Mode,
    text: String,
    start_unix: f64,
    /// Baseband at `VOICE_RATE`, carrier at 0 Hz.
    buf: Vec<C>,
    /// Repeat period in seconds.
    period: f64,
    /// Offset from the tuned centre (Hz).
    offset_hz: f64,
    amp: f64,
    osc: C,
}

impl DigitalVoice {
    fn render(call: &str, mode: Mode, text: &str, start_unix: f64) -> Option<DigitalVoice> {
        let mut buf: Vec<C> = Vec::new();
        let period = match mode {
            Mode::Ft8 => {
                buf = ft8::encode_to_baseband(text, 0.0, VOICE_RATE).ok()?;
                15.0
            }
            Mode::Psk31 => {
                psk31::Psk31Mod::new(VOICE_RATE, 0.0, false).modulate_text(text, &mut buf);
                buf.len() as f64 / VOICE_RATE + 2.0
            }
            Mode::Rtty => {
                rtty::RttyMod::new(VOICE_RATE, 45.45, 170.0, 0.0).modulate_text(text, &mut buf);
                buf.len() as f64 / VOICE_RATE + 2.0
            }
            _ => return None,
        };
        if buf.is_empty() {
            return None;
        }
        Some(DigitalVoice {
            call: call.to_string(),
            mode,
            text: text.to_string(),
            start_unix,
            buf,
            period,
            offset_hz: 0.0,
            amp: 0.0,
            osc: C::ONE,
        })
    }

    /// Add `n` samples at `rate` into `acc`, starting at sim time `t0`.
    fn mix(&mut self, t0: f64, rate: f64, accr: &mut [f64], acci: &mut [f64]) {
        if self.amp <= 0.0 {
            return;
        }
        let rot = C::cis(std::f64::consts::TAU * self.offset_hz / rate);
        let dt = t0 - self.start_unix;
        if dt < 0.0 {
            return;
        }
        let ph = dt.rem_euclid(self.period);
        let mut pos = ph * VOICE_RATE;
        let step = VOICE_RATE / rate;
        let len = self.buf.len();
        let last = (len - 1) as f64;
        for i in 0..accr.len() {
            if pos < last {
                let i0 = pos as usize;
                let f = pos - i0 as f64;
                let a = self.buf[i0];
                let b = self.buf[i0 + 1];
                let s = C::new(a.re + (b.re - a.re) * f, a.im + (b.im - a.im) * f);
                let x = self.osc * s;
                accr[i] += x.re * self.amp;
                acci[i] += x.im * self.amp;
            }
            self.osc = self.osc * rot;
            pos += step;
            if pos >= self.period * VOICE_RATE {
                pos -= self.period * VOICE_RATE;
            }
        }
        let m = self.osc.norm_sqr().sqrt();
        if m > 0.0 {
            self.osc = self.osc * (1.0 / m);
        }
    }
}

pub struct Session {
    cfg: SessionConfig,
    synth: Synth,
    world: World,
    center_hz: f64,
    rate_hz: f64,
    humans: usize,
    sim_unix: f64,
    last_tick: f64,
    sky_a: SkyState,
    sky_b: SkyState,
    sky: SkyState,
    pending_players: Vec<PlayerSignal>,
    voices: Vec<DigitalVoice>,
    status: SessionStatus,
    contacts: Vec<ContactNote>,
    accr: Vec<f64>,
    acci: Vec<f64>,
    live: Option<LiveWeather>,
}

impl Session {
    pub fn new(cfg: SessionConfig) -> Session {
        let rate = cfg.rate_hz;
        let center = cfg.center_hz;
        let mut synth = Synth::new(
            SynthConfig {
                env: cfg.env_kind,
                noise_sigma: NOISE_SIGMA,
                seed: cfg.seed,
                ..Default::default()
            },
            rate,
            center,
        );
        if cfg.use_dongle {
            synth.set_dongle(Some(DongleModel::default()));
        }
        let a = Self::build_sky(None, cfg.start_unix, cfg.seed);
        let b = Self::build_sky(None, cfg.start_unix + SKY_PERIOD_SECS, cfg.seed);
        let mut s = Session {
            synth,
            world: World::new(cfg.seed, cfg.max_bots),
            center_hz: center,
            rate_hz: rate,
            humans: cfg.humans,
            sim_unix: cfg.start_unix,
            last_tick: f64::NEG_INFINITY,
            sky: a.clone(),
            sky_a: a,
            sky_b: b,
            pending_players: Vec::new(),
            voices: Vec::new(),
            status: SessionStatus {
                sim_unix: cfg.start_unix,
                links: Vec::new(),
                bot_rows: Vec::new(),
                contacts: Vec::new(),
                sky_age_secs: 0.0,
                noise_excess_db: 0.0,
            },
            contacts: Vec::new(),
            accr: Vec::new(),
            acci: Vec::new(),
            live: None,
            cfg,
        };
        s.refresh();
        s
    }

    pub fn center_hz(&self) -> f64 {
        self.center_hz
    }

    pub fn rate_hz(&self) -> f64 {
        self.rate_hz
    }

    pub fn sim_unix(&self) -> f64 {
        self.sim_unix
    }

    /// Number of stations (analogue links) currently inside the tuned band.
    pub fn in_band_count(&self) -> usize {
        self.status
            .links
            .iter()
            .filter(|l| (l.link.freq_hz - self.center_hz).abs() < 0.45 * self.rate_hz)
            .count()
    }

    pub fn retune(&mut self, center_hz: f64, rate_hz: f64) {
        self.center_hz = center_hz;
        self.rate_hz = rate_hz;
        self.synth.retune(center_hz, rate_hz);
        self.refresh();
    }

    /// Move or re-equip the listener without rebuilding the session: position,
    /// antenna, site and noise environment all take effect immediately.
    pub fn set_rx_endpoint(&mut self, ep: Endpoint, env_kind: Environment) {
        let env_changed = env_kind != self.cfg.env_kind;
        self.cfg.rx = ep;
        self.cfg.env_kind = env_kind;
        if env_changed {
            // The synth bakes the man-made noise floor in at construction.
            let mut synth = Synth::new(
                SynthConfig {
                    env: env_kind,
                    noise_sigma: NOISE_SIGMA,
                    seed: self.cfg.seed,
                    ..Default::default()
                },
                self.rate_hz,
                self.center_hz,
            );
            if self.cfg.use_dongle {
                synth.set_dongle(Some(DongleModel::default()));
            }
            self.synth = synth;
        }
        self.refresh();
    }

    pub fn set_humans(&mut self, n: usize) {
        self.humans = n;
    }

    pub fn hear_player(&mut self, sig: PlayerSignal) {
        self.pending_players.push(sig);
    }

    pub fn status(&self) -> SessionStatus {
        self.status.clone()
    }

    fn build_sky(live: Option<&LiveWeather>, t: f64, seed: u64) -> SkyState {
        let w = match live {
            Some(w) => *w,
            None => LiveWeather::climatology(t),
        };
        let proton = if w.proton_pfu.is_finite() { w.proton_pfu as f32 } else { 0.0 };
        sky_state::build_with_proton(t, &w.to_space_weather(t), proton, seed)
    }

    /// Feed live space weather into the sky; until called, the sky follows
    /// climatology for the current date.
    pub fn set_live_weather(&mut self, w: LiveWeather) {
        self.live = Some(w);
        let now = self.sim_unix;
        self.sky_a = Self::build_sky(self.live.as_ref(), now, self.cfg.seed);
        self.sky_b = Self::build_sky(self.live.as_ref(), now + SKY_PERIOD_SECS, self.cfg.seed);
        self.refresh();
    }

    /// Advance sim time by `dt_secs * time_scale`; refresh the world when a
    /// whole sim second has passed since the last refresh.
    pub fn tick_world(&mut self, dt_secs: f64) {
        if dt_secs.is_finite() && dt_secs > 0.0 {
            self.sim_unix += dt_secs * self.cfg.time_scale.max(0.0);
        }
        if self.sim_unix - self.last_tick >= 1.0 {
            self.refresh();
        }
    }

    fn refresh(&mut self) {
        let now = self.sim_unix;
        self.last_tick = now;
        // Sky: rebuild every 60 s, interpolate in between.
        while now >= self.sky_b.unix_secs {
            let next = self.sky_b.unix_secs + SKY_PERIOD_SECS;
            let nb = Self::build_sky(self.live.as_ref(), next, self.cfg.seed);
            self.sky_a = std::mem::replace(&mut self.sky_b, nb);
            if self.sky_b.unix_secs <= self.sky_a.unix_secs {
                break;
            }
        }
        self.sky = sky_state::interpolate(&self.sky_a, &self.sky_b, now);
        let env = self.sky.to_env();

        let heard = std::mem::take(&mut self.pending_players);
        let out = self
            .world
            .tick(now, self.humans, &self.cfg.rx, &env, &heard);

        // Analogue stations: the real-world network plus the CW bots. Tests
        // keep the old invented set so their expectations stay stable.
        #[cfg(test)]
        let mut stations: Vec<Station> = default_stations();
        #[cfg(not(test))]
        let mut stations: Vec<Station> = crate::worldstations::stations_at(now as i64);
        stations.extend(out.stations.iter().cloned());
        let mut band = Band::new(stations, env.sfi, SimTime::from_unix_secs(now));
        band.set_space_weather(env.space);
        let links = band.links_ex_for(&self.cfg.rx, self.cfg.env_kind, &env.space);
        self.synth.set_links_ex(&links);

        // Receiver noise.
        let f_mhz = self.center_hz / 1e6;
        let st = SimTime::from_unix_secs(now);
        let rx_noise = path_model::receiver_noise_db(&self.cfg.rx, f_mhz, self.cfg.env_kind, &env)
            - combined_fam_db(self.cfg.env_kind, f_mhz);
        let rx_noise = if rx_noise.is_finite() { rx_noise.clamp(0.0, 40.0) } else { 0.0 };
        let cond = weather::condition_for(
            self.cfg.rx.pos.lat_deg,
            st.day_of_year,
            (now / 3600.0).floor().max(0.0) as u32,
            self.cfg.seed,
        );
        let excess = (rx_noise + weather::static_noise_db(cond, false)).clamp(0.0, 40.0);
        self.synth.set_extra_noise_db(excess);
        let lx = lightning::noise_excess_db(
            self.cfg.rx.pos.lat_deg,
            self.cfg.rx.pos.lon_deg,
            f_mhz,
            st.day_of_year,
            st.utc_hours,
        );
        let (ls, lr) = lightning::crackle_params(lx);
        let ws = weather::crackle_level(cond);
        let wr = weather::crackle_rate_per_sec(cond);
        self.synth.set_crackle(ls.max(ws), lr.max(wr));

        // Digital bots: keep voices that are still on air, render new ones.
        let fam = combined_fam_db(self.cfg.env_kind, f_mhz);
        let pn = noise_power_dbw(fam, self.rate_hz);
        let old = std::mem::take(&mut self.voices);
        let mut old: Vec<Option<DigitalVoice>> = old.into_iter().map(Some).collect();
        for d in &out.digital {
            let offset = d.freq_hz - self.center_hz;
            if offset.abs() >= 0.45 * self.rate_hz {
                continue;
            }
            let idx = old.iter().position(|v| {
                v.as_ref()
                    .map_or(false, |v| v.call == d.call && v.mode == d.mode && v.text == d.text)
            });
            let mut v = match idx.and_then(|i| old[i].take()) {
                Some(v) => v,
                None => match DigitalVoice::render(&d.call, d.mode, &d.text, d.start_unix) {
                    Some(v) => v,
                    None => continue,
                },
            };
            let tx = Endpoint {
                pos: d.pos,
                power_w: d.power_w,
                antenna: Antenna::default(),
                site: None,
            };
            let p = path_model::compute(&tx, &self.cfg.rx, d.freq_hz / 1e6, &env);
            let dbw = 10.0 * d.power_w.max(1e-9).log10() - p.loss_db;
            v.offset_hz = offset;
            v.amp = if dbw.is_finite() { amplitude_from_snr_db(dbw - pn, NOISE_SIGMA) } else { 0.0 };
            v.start_unix = d.start_unix;
            self.voices.push(v);
        }

        self.contacts.extend(out.contacts.iter().cloned());
        if self.contacts.len() > MAX_CONTACTS {
            let drop = self.contacts.len() - MAX_CONTACTS;
            self.contacts.drain(..drop);
        }
        self.status = SessionStatus {
            sim_unix: now,
            links,
            bot_rows: out.rows,
            contacts: self.contacts.clone(),
            sky_age_secs: self.sky.age_secs(now).max(now - self.sky_a.unix_secs),
            noise_excess_db: excess,
        };
    }

    /// Fill `out` with interleaved u8 I/Q. Advances the world by the time the
    /// block represents.
    pub fn render(&mut self, out: &mut [u8]) {
        let n = out.len() / 2;
        if n == 0 {
            return;
        }
        let dt = n as f64 / self.rate_hz;
        let t0 = self.sim_unix;
        self.tick_world(dt);
        self.synth.render(out);
        let active = self.voices.iter().any(|v| v.amp > 0.0);
        if !active {
            return;
        }
        if self.accr.len() < n {
            self.accr.resize(n, 0.0);
            self.acci.resize(n, 0.0);
        }
        self.accr[..n].fill(0.0);
        self.acci[..n].fill(0.0);
        let rate = self.rate_hz;
        // Voices play in sim time; with time_scale > 1 the block covers more
        // sim time than its length, so run them at real block speed from t0.
        for v in self.voices.iter_mut() {
            v.mix(t0, rate, &mut self.accr[..n], &mut self.acci[..n]);
        }
        for i in 0..n {
            let re = out[2 * i] as f64 + self.accr[i];
            let im = out[2 * i + 1] as f64 + self.acci[i];
            out[2 * i] = re.round().clamp(0.0, 255.0) as u8;
            out[2 * i + 1] = im.round().clamp(0.0, 255.0) as u8;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 21 March 2026, 14:30 UTC: London - New York is open on 14 MHz. Tests must not
    /// take their conditions from the clock.
    const TEST_UNIX: f64 = 1_767_225_600.0 + 79.0 * 86_400.0 + 14.5 * 3600.0;

    fn cfg() -> SessionConfig {
        SessionConfig { start_unix: TEST_UNIX, ..Default::default() }
    }

    fn stats(b: &[u8]) -> (f64, f64) {
        let n = b.len() as f64;
        let m = b.iter().map(|&x| x as f64).sum::<f64>() / n;
        let v = b.iter().map(|&x| (x as f64 - m).powi(2)).sum::<f64>() / n;
        (m, v.sqrt())
    }

    #[test]
    fn renders_sane_samples() {
        let mut s = Session::new(cfg());
        let mut buf = vec![0u8; 250_000]; // 0.5 s of IQ
        s.render(&mut buf);
        let (m, sd) = stats(&buf);
        assert!((m - 127.5).abs() < 2.0, "mean {m}");
        assert!(sd > 5.0, "std {sd}");
    }

    #[test]
    fn retune_changes_band() {
        let mut s = Session::new(SessionConfig { center_hz: 6_000_000.0, ..cfg() });
        let a = s.in_band_count();
        assert!(a >= 1);
        s.retune(14_100_000.0, 250_000.0);
        let b = s.in_band_count();
        assert!(b >= 1);
        let ids = |s: &Session| -> Vec<u32> {
            s.status
                .links
                .iter()
                .filter(|l| (l.link.freq_hz - s.center_hz).abs() < 0.45 * s.rate_hz)
                .map(|l| l.link.station_id)
                .collect()
        };
        s.retune(6_000_000.0, 250_000.0);
        let first = ids(&s);
        s.retune(14_100_000.0, 250_000.0);
        assert_ne!(first, ids(&s));
    }

    #[test]
    fn status_lists_defaults_and_bots() {
        let mut s = Session::new(SessionConfig { max_bots: 30, ..cfg() });
        for _ in 0..70 {
            s.tick_world(1.0);
        }
        let st = s.status();
        assert!(st.links.len() >= 4, "{}", st.links.len());
        assert!(!st.bot_rows.is_empty());
        assert!(st.sim_unix >= cfg().start_unix + 60.0);
    }

    #[test]
    fn humans_lower_active_bots() {
        let count = |humans: usize| {
            let mut s = Session::new(SessionConfig { max_bots: 30, ..cfg() });
            s.set_humans(humans);
            for _ in 0..200 {
                s.tick_world(1.0);
            }
            s.status().bot_rows.len()
        };
        let few = count(0);
        let many = count(200);
        assert!(many <= few, "{many} > {few}");
        assert!(many < few || few == 0, "no reduction: {many} vs {few}");
    }

    #[test]
    fn deterministic() {
        let mk = || {
            let mut s = Session::new(cfg());
            let mut b = vec![0u8; 20_000];
            s.render(&mut b);
            b
        };
        assert_eq!(mk(), mk());
    }

    #[test]
    fn time_scale_advances() {
        let mut s = Session::new(SessionConfig { time_scale: 60.0, ..cfg() });
        let t0 = s.sim_unix();
        s.tick_world(1.0);
        assert!((s.sim_unix() - t0 - 60.0).abs() < 1e-9);
    }

    fn far_rx(kind: crate::antenna::AntennaKind, site: Option<crate::real::site::Site>) -> Endpoint {
        Endpoint {
            pos: LatLon::new(51.5, -0.1),
            power_w: 0.0,
            antenna: Antenna { kind, height_wavelengths: 0.5, azimuth_deg: 0.0 },
            site,
        }
    }

    #[test]
    fn yagi_at_receiver_raises_far_station_power() {
        use crate::antenna::AntennaKind;
        let space = SpaceWeather { sfi: 150.0, ..Default::default() };
        let env = sky_state::build(TEST_UNIX, &space, 1).to_env();
        let tx = Endpoint {
            pos: LatLon::new(40.7, -74.0),
            power_w: 100.0,
            antenna: Antenna::default(),
            site: None,
        };
        // Aim both along the path: NY is ~288 deg from London, so the default
        // boresight 0 puts the yagi 72 deg off (-17 dB beam skirt) and the
        // dipole 72 deg off broadside (-10 dB), where the yagi loses.
        let aimed = |kind| {
            let mut rx = far_rx(kind, None);
            rx.antenna.azimuth_deg = crate::longpath::short_path_bearing_deg(rx.pos, tx.pos);
            rx
        };
        let dip = path_model::compute(&tx, &aimed(AntennaKind::HalfWaveDipole), 14.1, &env);
        let yag = path_model::compute(&tx, &aimed(AntennaKind::Yagi3El), 14.1, &env);
        assert!(dip.usable, "path closed: {dip:?}");
        assert!(yag.loss_db < dip.loss_db - 1.0, "yagi {} dipole {}", yag.loss_db, dip.loss_db);
    }

    #[test]
    fn clutter_raises_noise_excess() {
        use crate::real::site::{build, Clutter};
        use crate::antenna::AntennaKind;
        let pos = LatLon::new(51.5, -0.1);
        let open = far_rx(AntennaKind::HalfWaveDipole, Some(build(pos, 10.0, Clutter::OpenField)));
        let urban = far_rx(AntennaKind::HalfWaveDipole, Some(build(pos, 10.0, Clutter::Urban)));
        let mut s = Session::new(SessionConfig { rx: open.clone(), ..cfg() });
        let a = s.status().noise_excess_db;
        s.set_rx_endpoint(urban, Environment::Residential);
        let b = s.status().noise_excess_db;
        assert!(b > a + 5.0, "open {a} urban {b}");
    }

    #[test]
    fn live_storm_lowers_high_latitude_muf() {
        let ep = |lat, lon| Endpoint {
            pos: LatLon::new(lat, lon),
            power_w: 100.0,
            antenna: Antenna::default(),
            site: None,
        };
        let muf = |k: f64| {
            let mut s = Session::new(cfg());
            let mut w = LiveWeather::climatology(s.sim_unix());
            w.k_index = k;
            w.a_index = crate::spaceweather::k_to_a(k);
            w.xray_flux_wm2 = 1e-7;
            s.set_live_weather(w);
            let env = s.sky.to_env();
            path_model::compute(&ep(64.0, -20.0), &ep(66.0, 25.0), 14.1, &env).muf_mhz
        };
        let (quiet, storm) = (muf(1.0), muf(7.0));
        assert!(storm < quiet, "storm {storm} quiet {quiet}");
    }

    #[test]
    fn default_start_is_real_time() {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_secs() as f64;
        let c = SessionConfig::default();
        assert!((c.start_unix - now).abs() < 120.0);
        assert_eq!(c.time_scale, 1.0);
    }

    #[test]
    fn set_rx_endpoint_changes_links_and_env() {
        use crate::antenna::AntennaKind;
        let mut s = Session::new(cfg());
        let before: Vec<f32> = s.status().links.iter().map(|l| l.link.rx_power_dbw).collect();
        s.set_rx_endpoint(far_rx(AntennaKind::Yagi3El, None), Environment::Residential);
        let after: Vec<f32> = s.status().links.iter().map(|l| l.link.rx_power_dbw).collect();
        assert_eq!(before.len(), after.len());
        assert!(before.iter().zip(&after).any(|(a, b)| (a - b).abs() > 0.1_f32));
        assert_eq!(s.cfg.env_kind, Environment::Residential);
        let mut buf = vec![0u8; 20_000];
        s.set_rx_endpoint(far_rx(AntennaKind::Yagi3El, None), Environment::QuietRural);
        s.render(&mut buf);
        assert_eq!(s.cfg.env_kind, Environment::QuietRural);
    }
}
