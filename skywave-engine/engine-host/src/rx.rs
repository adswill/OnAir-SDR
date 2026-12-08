// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! One receiver at one site: the band synthesiser with the pre-made and computer-run
//! stations, plus the players. Used for OnAir's stream and for each rtl_tcp client.

use std::sync::Arc;
use std::time::Instant;

use onair_skywave::ai::world::PlayerContact;
use onair_skywave::link::{Link, LinkEx};
#[cfg(test)]
use onair_skywave::path_model::Endpoint;
#[cfg(test)]
use onair_skywave::protocol::ClientMsg;
use onair_skywave::noise::Environment;
use onair_skywave::synth::{Synth, SynthConfig};

use crate::air::{Mixer, SharedAir};
use crate::data::settings::Settings;
use crate::data::station_rows::StationRow;
use crate::engine::iq::TICKS_PER_SEC;
use crate::engine::world_thread::{unix_now, WorldCmd, WorldThread};
use crate::sites::Site;

pub const DEFAULT_RATE_HZ: f64 = 768_000.0;
pub const MIN_CENTRE_HZ: f64 = 100_000.0;
pub const MAX_CENTRE_HZ: f64 = 11_000_000_000.0;

/// Settings of a receiver at `site`.
pub fn settings_for(site: &Site, env: Environment, centre_hz: f64, rate_hz: f64) -> Settings {
    let centre = if centre_hz.is_finite() { centre_hz.clamp(MIN_CENTRE_HZ, MAX_CENTRE_HZ) } else { 7e6 };
    let mut s = Settings { lat_deg: site.lat, lon_deg: site.lon, env, rate_hz, ..Settings::default() }.sanitized();
    // The shared settings stop at 30 MHz; this engine goes on to microwaves.
    s.center_hz = centre;
    s
}

/// Noise in a 2.4 kHz passband at the antenna terminals at `freq_hz`, dBm.
pub fn noise_dbm(s: &Settings, freq_hz: f64) -> f64 {
    let mhz = freq_hz / 1e6;
    // Above HF the receiver's own noise figure sets the floor.
    let fam = onair_skywave::noise::combined_fam_db(s.env, mhz.min(1000.0)).max(4.0);
    let coup = onair_skywave::calib::noise_coupling_db(s.rx_antenna.kind, mhz.min(30.0));
    onair_skywave::calib::terminal_noise_dbm(fam, coup, 2400.0)
}

/// Samples in each successive block, so that the long-term rate is exact.
#[derive(Default)]
pub struct Pacer {
    carry: f64,
}

impl Pacer {
    pub fn next(&mut self, rate_hz: f64) -> usize {
        self.carry += rate_hz / TICKS_PER_SEC;
        let n = self.carry.floor();
        self.carry -= n;
        n as usize
    }
}

/// Largest I or Q of a block, in counts, when the level is turned down (full scale is 127.5).
const PEAK_COUNTS: f32 = 120.0;
/// Share of the way back up per block once a strong signal has gone (about 1 s).
const RELEASE: f32 = 0.025;

/// Level control over the whole receiver. The synth's own one does not see the players, who
/// are mixed in after it and can be thousands of times full scale: clipped, one carrier
/// turns into a comb of harmonics across the window.
struct Level {
    gain: f32,
}

impl Level {
    /// Scale the block to fit: down at once, back up slowly.
    fn apply(&mut self, buf: &mut [f32]) {
        let peak = buf.iter().fold(0.0f32, |m, v| m.max(v.abs()));
        let want = (PEAK_COUNTS / peak).min(1.0);
        let (from, to) = if want < self.gain { (want, want) } else { (self.gain, self.gain + (want - self.gain) * RELEASE) };
        let step = (to - from) / buf.len() as f32;
        for (i, v) in buf.iter_mut().enumerate() {
            *v *= from + step * i as f32;
        }
        self.gain = to;
    }
}

fn make_synth(s: &Settings) -> Synth {
    let cfg = SynthConfig { env: s.env, fading: s.fading, ..SynthConfig::default() };
    let mut synth = Synth::new(cfg, s.rate_hz, s.center_hz);
    synth.set_calibrated(true);
    synth.set_rx_coupling_db(Some(onair_skywave::calib::noise_coupling_db(s.rx_antenna.kind, (s.center_hz / 1e6).min(30.0))));
    synth
}

pub struct Rx {
    pub settings: Settings,
    pub site: &'static Site,
    air: SharedAir,
    synth: Synth,
    world: WorldThread,
    mixer: Mixer,
    level: Level,
    links: Vec<LinkEx>,
    all_links: Vec<Link>,
    /// Every station heard at the site, in the window or not.
    pub rows: Arc<Vec<StationRow>>,
    pacer: Pacer,
    bytes: Vec<u8>,
    /// Contacts the computer-run stations made with the user, not yet told to OnAir.
    pub contacts: Vec<PlayerContact>,
    /// The user's transmissions handed to the world.
    #[cfg(test)]
    pub own_tx: std::cell::RefCell<Vec<(Vec<ClientMsg>, String, Endpoint)>>,
}

impl Rx {
    pub fn new(site: &'static Site, env: Environment, centre_hz: f64, rate_hz: f64, air: SharedAir) -> Rx {
        let settings = settings_for(site, env, centre_hz, rate_hz);
        Rx {
            synth: make_synth(&settings),
            world: WorldThread::start(settings.clone()),
            mixer: Mixer::default(),
            level: Level { gain: 1.0 },
            links: Vec::new(),
            all_links: Vec::new(),
            rows: Arc::default(),
            pacer: Pacer::default(),
            bytes: Vec::new(),
            contacts: Vec::new(),
            #[cfg(test)]
            own_tx: Default::default(),
            settings,
            site,
            air,
        }
    }

    pub fn world(&self, cmd: WorldCmd) {
        #[cfg(test)]
        if let WorldCmd::OwnTx { msgs, call, from } = &cmd {
            self.own_tx.borrow_mut().push((msgs.clone(), call.clone(), from.clone()));
        }
        self.world.send(cmd);
    }

    /// New site, noise, frequency or rate.
    pub fn set(&mut self, site: &'static Site, env: Environment, centre_hz: f64, rate_hz: f64) {
        let s = settings_for(site, env, centre_hz, rate_hz);
        if s == self.settings {
            return;
        }
        if site.id != self.site.id || env != self.settings.env {
            self.synth = make_synth(&s);
            self.synth.set_links_ex(&self.links);
            self.mixer = Mixer::default();
        } else {
            self.synth.retune(s.center_hz, s.rate_hz);
        }
        self.site = site;
        self.settings = s.clone();
        self.world.send(WorldCmd::Settings(s));
    }

    pub fn smeter_dbm(&self) -> f32 {
        let centre = self.settings.center_hz;
        let mut mw = 10f64.powf(noise_dbm(&self.settings, centre) / 10.0);
        for l in self.all_links.iter().filter(|l| (l.freq_hz - centre).abs() < 1200.0) {
            mw += 10f64.powf((f64::from(l.rx_power_dbw) + 30.0) / 10.0);
        }
        let air = self.air.lock().unwrap();
        for (_, m) in air.on_air() {
            if let Some(p) = crate::chan::path(&m.source, self.site, &air.weather, unix_now()) {
                if (p.freq_hz - centre).abs() < 1200.0 + m.bandwidth_hz / 2.0 {
                    mw += 10f64.powf((p.rx_dbw + 30.0) / 10.0);
                }
            }
        }
        (10.0 * mw.log10()) as f32
    }

    /// The next 25 ms into `out`: interleaved I,Q in 8-bit counts around zero.
    pub fn block(&mut self, out: &mut Vec<f32>) {
        let _now = Instant::now();
        if let Some(u) = self.world.latest() {
            self.synth.set_links_ex(&u.links);
            self.links = u.links;
            self.all_links = u.all_links;
            self.rows = Arc::new(u.every_row);
            self.contacts.extend(u.contacts);
        }
        let n = self.pacer.next(self.settings.rate_hz);
        self.bytes.resize(n * 2, 0);
        self.synth.render(&mut self.bytes);
        out.clear();
        out.extend(self.bytes.iter().map(|&b| f32::from(b) - 127.5));
        let synth = &self.synth;
        let gain = synth.stream_gain();
        let air = self.air.lock().unwrap();
        self.mixer.mix(&air, out, self.settings.rate_hz, self.settings.center_hz, self.site, unix_now(), |dbw| synth.signal_amplitude(dbw) * gain);
        self.level.apply(out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pacer_keeps_the_exact_rate() {
        for rate in [768_000.0, 250_001.0, 100_000.0, 2_048_000.0] {
            let mut p = Pacer::default();
            let total: usize = (0..400).map(|_| p.next(rate)).sum();
            assert!((total as f64 - rate * 10.0).abs() <= 1.0, "{rate}: {total}");
        }
    }

    #[test]
    fn a_strong_player_is_one_line_not_a_comb() {
        use crate::air::Meta;
        use crate::chan::{self, Source};
        use onair_skywave::cplx::C;
        use std::f64::consts::TAU;
        let site = crate::sites::find("europe");
        let air = SharedAir::default();
        let source = Source { freq_hz: 145.0e6, power_w: 100.0, pos: onair_skywave::geo::LatLon::new(site.lat, site.lon + 0.05), antenna: Default::default(), height_m: 10.0 };
        let path = chan::path(&source, site, &Default::default(), unix_now()).unwrap();
        {
            let mut a = air.lock().unwrap();
            a.begin(1, Meta { from: "A".into(), mode_id: "x".into(), params: "{}".into(), bandwidth_hz: 3000.0, sample_rate: 48_000.0, wide: false, source });
            let tone: Vec<C> = (0..48_000).map(|i| C::cis(TAU * 1000.0 * f64::from(i) / 48_000.0)).collect();
            a.push(1, &tone);
        }
        let mut rx = Rx::new(site, Environment::Rural, 145.25e6, DEFAULT_RATE_HZ, air);
        let (mut out, mut x) = (Vec::new(), Vec::new());
        for block in 0..20 {
            rx.block(&mut out);
            // Past the jitter buffer; the samples as OnAir gets them.
            if block >= 10 {
                let p = crate::frame::iq_payload(145.25e6, 768_000, &out);
                x.extend(p[12..].chunks_exact(4).map(|c| C::new(f64::from(i16::from_le_bytes([c[0], c[1]])), f64::from(i16::from_le_bytes([c[2], c[3]])))));
            }
        }
        let hz = path.freq_hz + path.shift_hz - 145.25e6 + 1000.0;
        // The path fades: the tone is fitted in 4 ms pieces; all else more than 250 Hz off counts.
        let (mut tone, mut rest) = (0.0, 0.0);
        for (k, piece) in x.chunks_exact(3072).enumerate() {
            let wave: Vec<C> = (0..piece.len()).map(|i| C::cis(TAU * hz * (k * 3072 + i) as f64 / DEFAULT_RATE_HZ)).collect();
            let mut sum = C::ZERO;
            for (v, w) in piece.iter().zip(&wave) {
                sum += *v * C::new(w.re, -w.im);
            }
            let a = sum * (1.0 / piece.len() as f64);
            tone += a.norm_sqr() * piece.len() as f64;
            rest += piece.iter().zip(&wave).map(|(v, w)| { let m = a * *w; (v.re - m.re).powi(2) + (v.im - m.im).powi(2) }).sum::<f64>();
        }
        let db = 10.0 * (tone / rest).log10();
        assert!(db > 40.0, "everything but the tone is only {db:.1} dB down");
        let level = (tone / x.len() as f64).sqrt() / 32_768.0;
        assert!(level > 0.5, "the tone should be near full scale, not {level:.3}");
    }

    #[test]
    fn a_receiver_reaches_microwaves() {
        let s = settings_for(crate::sites::find("europe"), Environment::Rural, 10_489.75e6, DEFAULT_RATE_HZ);
        assert_eq!((s.center_hz, s.rate_hz, s.lat_deg), (10_489.75e6, DEFAULT_RATE_HZ, 52.22));
    }
}
