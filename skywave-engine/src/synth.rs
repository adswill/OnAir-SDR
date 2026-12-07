// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Bridge side: makes I/Q samples from links. It does no propagation; each
//! `Link` already carries the final received power.

use crate::cplx::C;
use crate::fading::{Profile, Watterson};
use crate::atmos::Crackle;
use crate::link::{Link, LinkEx};
use crate::real::dongle::{DongleModel, Frontend};
use crate::real::qrn::LocalNoise;
use crate::noise::{combined_fam_db, noise_power_dbw, Environment};
use crate::render::amplitude_from_snr_db;
use crate::rng::Rng;
use crate::stations::{Modulation, MorseKeyer};

#[derive(Clone, Debug)]
pub struct SynthConfig {
    pub env: Environment,
    /// `None` switches fading off.
    pub fading: Option<Profile>,
    /// Noise standard deviation per component, in counts.
    pub noise_sigma: f64,
    pub seed: u64,
}

impl Default for SynthConfig {
    fn default() -> Self {
        SynthConfig {
            env: Environment::Residential,
            fading: Some(Profile::MODERATE),
            noise_sigma: 12.0,
            seed: 1,
        }
    }
}

enum Kind {
    Carrier,
    Am { phase: f64, step: f64, depth: f64 },
    Cw { keyer: MorseKeyer, level: f64 },
}

struct Entry {
    id: u32,
    freq_hz: f64,
    rx_power_dbw: f32,
    fade_seed: u64,
    modulation: Modulation,
    in_band: bool,
    amp: f64,
    osc: C,
    rot: C,
    fader: Option<Watterson>,
    kind: Kind,
    profile: Option<Profile>,
    extra_noise_db: f64,
    /// Fader being faded out after a profile change: (old fader, samples left).
    xfade: Option<(Option<Watterson>, u32)>,
}

/// Length of the crossfade between old and new fader, seconds.
const XFADE_S: f64 = 0.1;

pub struct Synth {
    cfg: SynthConfig,
    links: Vec<Entry>,
    rng: Rng,
    center_hz: f64,
    rate_hz: f64,
    samples_done: u64,
    extra_target: f64,
    extra_mult: f64,
    extra_step: f64,
    crackle: Option<Crackle>,
    dongle: Option<(DongleModel, Frontend)>,
    local: Option<LocalNoise>,
    /// Antenna noise coupling in dB; `None` keeps the legacy lossless-antenna scale.
    rx_coupling_db: Option<f64>,
    /// Calibrated mode: raw amplitudes (no knee) and a receiver AGC.
    calibrated: bool,
    agc_gain: f64,
    /// Amplitude of signals added outside (other players), counted by the level control.
    ext_amp: f64,
}

/// Sum of in-band carrier amplitudes the AGC aims at, counts.
const AGC_TARGET: f64 = 100.0;
/// Lowest AGC gain (about -14 dB) so weak signals stay above 8-bit quantisation.
const AGC_MIN: f64 = 0.2;

fn make_kind(m: &Modulation, rate_hz: f64) -> Kind {
    match m {
        Modulation::Carrier => Kind::Carrier,
        Modulation::Am { tone_hz, depth } => Kind::Am {
            phase: 0.0,
            step: std::f64::consts::TAU * tone_hz / rate_hz,
            depth: *depth,
        },
        Modulation::Cw { text, wpm } => Kind::Cw {
            keyer: MorseKeyer::new(text, *wpm),
            level: 0.0,
        },
    }
}

impl Synth {
    pub fn new(cfg: SynthConfig, rate_hz: f64, center_hz: f64) -> Synth {
        let rng = Rng::new(cfg.seed);
        Synth {
            cfg,
            links: Vec::new(),
            rng,
            center_hz,
            rate_hz,
            samples_done: 0,
            extra_target: 1.0,
            extra_mult: 1.0,
            extra_step: 0.0,
            crackle: None,
            dongle: None,
            local: None,
            rx_coupling_db: None,
            calibrated: false,
            agc_gain: 1.0,
            ext_amp: 0.0,
        }
    }

    /// Antenna noise coupling (see `calib::noise_coupling_db`); also adds the
    /// receiver's own noise. Rebuilds amplitudes.
    pub fn set_rx_coupling_db(&mut self, coupling: Option<f64>) {
        self.rx_coupling_db = coupling;
        self.refresh_amps();
    }

    /// Calibrated mode: no amplitude knee, an AGC keeps the sum of carriers
    /// near 100 counts by lowering the whole stream (noise included).
    pub fn set_calibrated(&mut self, on: bool) {
        self.calibrated = on;
        self.refresh_amps();
    }

    fn refresh_amps(&mut self) {
        let amps: Vec<f64> = self.links.iter().map(|e| self.amplitude(e.rx_power_dbw)).collect();
        for (e, a) in self.links.iter_mut().zip(amps) {
            e.amp = a;
        }
    }

    /// Noise power at the antenna terminals in dBm, full sample bandwidth,
    /// before extra noise.
    pub fn base_noise_dbm(&self) -> f64 {
        let fam = combined_fam_db(self.cfg.env, self.center_hz / 1e6);
        match self.rx_coupling_db {
            Some(c) => crate::calib::terminal_noise_dbm(fam, c, self.rate_hz),
            None => noise_power_dbw(fam, self.rate_hz) + 30.0,
        }
    }

    /// Counts-to-dBm map for the block just rendered (includes extra noise
    /// and the AGC gain).
    pub fn calibration(&self) -> crate::calib::Calibration {
        crate::calib::Calibration {
            noise_dbm: self.base_noise_dbm() + 20.0 * self.extra_mult.log10(),
            sigma: self.cfg.noise_sigma * self.agc_gain,
        }
    }

    /// Amplitude (counts, before the stream gain) of a signal with this received power.
    /// Signals mixed in after `render` use this with [`Synth::stream_gain`].
    pub fn signal_amplitude(&self, rx_power_dbw: f64) -> f64 {
        self.amplitude(rx_power_dbw as f32)
    }

    /// Gain `render` applies to every signal right now (level control and extra noise).
    pub fn stream_gain(&self) -> f64 {
        self.agc_gain / self.extra_mult.max(1e-9)
    }

    /// Sum of the amplitudes (from [`Synth::signal_amplitude`]) of signals that are mixed
    /// in after `render`, so the level control leaves room for them in the 8-bit stream.
    pub fn set_external_amplitude(&mut self, sum: f64) {
        self.ext_amp = if sum.is_finite() { sum.max(0.0) } else { 0.0 };
    }

    fn amplitude(&self, rx_power_dbw: f32) -> f64 {
        let pn = self.base_noise_dbm() - 30.0;
        let snr = rx_power_dbw as f64 - pn;
        if self.calibrated {
            return self.cfg.noise_sigma * (2.0 * 10f64.powf(snr / 10.0)).sqrt();
        }
        amplitude_from_snr_db(snr, self.cfg.noise_sigma)
    }

    fn new_entry(&self, l: &Link) -> Entry {
        let offset = l.freq_hz - self.center_hz;
        Entry {
            id: l.station_id,
            freq_hz: l.freq_hz,
            rx_power_dbw: l.rx_power_dbw,
            fade_seed: l.fade_seed,
            modulation: l.modulation.clone(),
            in_band: offset.abs() < 0.45 * self.rate_hz,
            amp: self.amplitude(l.rx_power_dbw),
            osc: C::ONE,
            rot: C::cis(std::f64::consts::TAU * offset / self.rate_hz),
            fader: self
                .cfg
                .fading
                .map(|p| Watterson::new(p, self.rate_hz, l.fade_seed)),
            kind: make_kind(&l.modulation, self.rate_hz),
            profile: self.cfg.fading,
            extra_noise_db: 0.0,
            xfade: None,
        }
    }

    /// Like `set_links`, but also applies each link's fading profile (the
    /// fader is rebuilt, and crossfaded over 100 ms, only when the profile
    /// changed) and stores its extra noise. Unusable links are kept; their
    /// amplitude simply follows their received power.
    pub fn set_links_ex(&mut self, links: &[LinkEx]) {
        let plain: Vec<Link> = links.iter().map(|x| x.link.clone()).collect();
        self.set_links(&plain);
        let rate = self.rate_hz;
        let mut seen: Vec<u32> = Vec::new();
        for x in links {
            let id = x.link.station_id;
            if seen.contains(&id) {
                continue;
            }
            seen.push(id);
            if let Some(e) = self.links.iter_mut().find(|e| e.id == id) {
                e.extra_noise_db = x.extra_noise_db;
                if e.profile != Some(x.fading) {
                    let old = e.fader.take();
                    e.fader = Some(Watterson::new(x.fading, rate, e.fade_seed));
                    e.profile = Some(x.fading);
                    e.xfade = Some((old, (XFADE_S * rate).max(1.0) as u32));
                }
            }
        }
    }

    /// Extra noise (dB) stored for a link by `set_links_ex`.
    pub fn link_extra_noise_db(&self, station_id: u32) -> Option<f64> {
        self.links
            .iter()
            .find(|e| e.id == station_id)
            .map(|e| e.extra_noise_db)
    }

    /// Raise the white noise sigma by `db` (clamped 0..40), ramped over 1 s.
    pub fn set_extra_noise_db(&mut self, db: f64) {
        self.extra_target = 10f64.powf(db.clamp(0.0, 40.0) / 20.0);
        self.extra_step = (self.extra_target - self.extra_mult).abs() / self.rate_hz.max(1.0);
    }

    /// Impulsive crackle scaled by the noise sigma; strength 0 switches it off.
    pub fn set_crackle(&mut self, strength: f64, bursts_per_sec: f64) {
        if strength > 0.0 && bursts_per_sec > 0.0 {
            let rate = self.rate_hz;
            let seed = self.cfg.seed ^ 0xC4AC;
            let c = self.crackle.get_or_insert_with(|| Crackle::new(rate, seed));
            c.set_level(strength, bursts_per_sec);
        } else {
            self.crackle = None;
        }
    }

    /// Run the output through a dongle model. The block is fed to the front
    /// end in counts / 127.5, so `dc_offset_i` appears 1:1 as counts in the
    /// mean of I.
    pub fn set_dongle(&mut self, model: Option<DongleModel>) {
        let fe_seed = self.cfg.seed ^ 0xD0_661E;
        self.dongle = model.map(|m| {
            let fe = Frontend::new(m.clone(), self.rate_hz, fe_seed);
            (m, fe)
        });
    }

    /// Local noise added (in counts) to each block before the dongle stage.
    pub fn set_local_noise(&mut self, l: Option<LocalNoise>) {
        self.local = l;
    }

    /// Replace the set of links, keyed by `station_id`. Links already present
    /// keep their oscillator phase, fader and modulation state.
    pub fn set_links(&mut self, links: &[Link]) {
        let mut old = std::mem::take(&mut self.links);
        let mut next: Vec<Entry> = Vec::with_capacity(links.len());
        for l in links {
            if next.iter().any(|e| e.id == l.station_id) {
                continue; // duplicate id in the input: first one wins
            }
            match old.iter().position(|e| e.id == l.station_id) {
                Some(pos) => {
                    let mut e = old.swap_remove(pos);
                    let offset = l.freq_hz - self.center_hz;
                    e.freq_hz = l.freq_hz;
                    e.rx_power_dbw = l.rx_power_dbw;
                    e.fade_seed = l.fade_seed;
                    e.in_band = offset.abs() < 0.45 * self.rate_hz;
                    e.rot = C::cis(std::f64::consts::TAU * offset / self.rate_hz);
                    e.amp = self.amplitude(l.rx_power_dbw);
                    if e.modulation != l.modulation {
                        match (&mut e.kind, &l.modulation) {
                            (Kind::Carrier, Modulation::Carrier) => {}
                            (
                                Kind::Am { step, depth, .. },
                                Modulation::Am { tone_hz, depth: d },
                            ) => {
                                *step = std::f64::consts::TAU * tone_hz / self.rate_hz;
                                *depth = *d;
                            }
                            (Kind::Cw { keyer, .. }, Modulation::Cw { text, wpm }) => {
                                *keyer = MorseKeyer::new(text, *wpm);
                            }
                            _ => e.kind = make_kind(&l.modulation, self.rate_hz),
                        }
                        e.modulation = l.modulation.clone();
                    }
                    next.push(e);
                }
                None => next.push(self.new_entry(l)),
            }
        }
        self.links = next;
    }

    /// Change the tuned centre frequency and/or sample rate. Rebuilds
    /// offsets, rotations, faders and amplitudes for the current links.
    pub fn retune(&mut self, center_hz: f64, rate_hz: f64) {
        self.center_hz = center_hz;
        self.rate_hz = rate_hz;
        let old = std::mem::take(&mut self.links);
        let rebuilt: Vec<Entry> = old
            .iter()
            .map(|e| {
                self.new_entry(&Link {
                    station_id: e.id,
                    name: String::new(),
                    freq_hz: e.freq_hz,
                    rx_power_dbw: e.rx_power_dbw,
                    fade_seed: e.fade_seed,
                    modulation: e.modulation.clone(),
                })
            })
            .collect();
        self.links = rebuilt;
        if let Some((m, _)) = self.dongle.take() {
            self.set_dongle(Some(m));
        }
        self.crackle = None;
    }

    pub fn link_amplitude(&self, station_id: u32) -> Option<f64> {
        self.links
            .iter()
            .find(|e| e.id == station_id)
            .map(|e| e.amp)
    }

    /// Fill `out` with interleaved unsigned 8-bit I and Q samples.
    pub fn render(&mut self, out: &mut [u8]) {
        let n = out.len() / 2;
        let sigma = self.cfg.noise_sigma;
        let rate = self.rate_hz;
        let attack = 1.0 - (-1.0 / (rate * 0.004)).exp();
        if self.calibrated {
            let sum: f64 = (self.links.iter().filter(|e| e.in_band).map(|e| e.amp).sum::<f64>() + self.ext_amp)
                / self.extra_mult.max(1.0);
            let want = (AGC_TARGET / sum.max(1e-9)).clamp(AGC_MIN, 1.0);
            self.agc_gain = if want < self.agc_gain { want } else { self.agc_gain + (want - self.agc_gain) * 0.2 };
        } else {
            self.agc_gain = 1.0;
        }
        let gain = self.agc_gain;
        let buffered = self.dongle.is_some() || self.local.is_some();
        let mut blk: Vec<C> = if buffered {
            Vec::with_capacity(n)
        } else {
            Vec::new()
        };
        for i in 0..n {
            if self.extra_mult != self.extra_target {
                let d = self.extra_target - self.extra_mult;
                self.extra_mult = if d.abs() <= self.extra_step {
                    self.extra_target
                } else {
                    self.extra_mult + self.extra_step * d.signum()
                };
            }
            // Extra noise lowers every signal instead of raising sigma (AGC), so the
            // 8-bit stream never clips; the noise floor stays at sigma.
            let inv = gain / self.extra_mult;
            let sg = sigma * gain;
            let (g1, g2) = self.rng.gaussian_pair();
            let mut re = g1 * sg;
            let mut im = g2 * sg;
            if let Some(c) = self.crackle.as_mut() {
                re += c.next() * sg;
                im += c.next() * sg;
            }
            let t = (self.samples_done + i as u64) as f64 / rate;
            for a in self.links.iter_mut() {
                if !a.in_band {
                    continue;
                }
                let env = match &mut a.kind {
                    Kind::Carrier => 1.0,
                    Kind::Am { phase, step, depth } => {
                        let e = 1.0 + *depth * phase.sin();
                        *phase += *step;
                        if *phase > std::f64::consts::TAU {
                            *phase -= std::f64::consts::TAU;
                        }
                        e
                    }
                    Kind::Cw { keyer, level } => {
                        let target = if keyer.keyed(t) { 1.0 } else { 0.0 };
                        *level += (target - *level) * attack;
                        *level
                    }
                };
                let mut x = a.osc * (a.amp * env);
                a.osc = a.osc * a.rot;
                let raw = x;
                if let Some(f) = a.fader.as_mut() {
                    x = f.process(x);
                }
                if let Some((old, left)) = a.xfade.as_mut() {
                    let total = (XFADE_S * rate).max(1.0);
                    let w = 1.0 - *left as f64 / total;
                    let o = match old.as_mut() {
                        Some(f) => f.process(raw),
                        None => raw,
                    };
                    x = C::new(o.re * (1.0 - w) + x.re * w, o.im * (1.0 - w) + x.im * w);
                    *left -= 1;
                    if *left == 0 {
                        a.xfade = None;
                    }
                }
                re += x.re * inv;
                im += x.im * inv;
            }
            if buffered {
                blk.push(C::new(re, im));
            } else {
                out[2 * i] = to_byte(re);
                out[2 * i + 1] = to_byte(im);
            }
        }
        if buffered {
            if let Some(l) = self.local.as_mut() {
                l.render(&mut blk);
            }
            if let Some((_, fe)) = self.dongle.as_mut() {
                for s in blk.iter_mut() {
                    *s = C::new(s.re / 127.5, s.im / 127.5);
                }
                fe.process(&mut blk);
                fe.to_u8(&blk, out);
            } else {
                for (k, s) in blk.iter().enumerate() {
                    out[2 * k] = to_byte(s.re);
                    out[2 * k + 1] = to_byte(s.im);
                }
            }
        }
        // Keep the oscillators at unit length.
        for a in self.links.iter_mut() {
            let m = a.osc.norm_sqr().sqrt();
            if m > 0.0 {
                a.osc = a.osc * (1.0 / m);
            }
        }
        self.samples_done += n as u64;
    }
}

fn to_byte(v: f64) -> u8 {
    (127.5 + v).round().clamp(0.0, 255.0) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 250_000.0;

    fn cfg() -> SynthConfig {
        SynthConfig {
            fading: None,
            noise_sigma: 10.0,
            ..Default::default()
        }
    }

    /// rx power in dBW that gives carrier amplitude 30 at `center_mhz`.
    fn power_for_amp30(center_mhz: f64) -> f32 {
        let pn = noise_power_dbw(combined_fam_db(Environment::Residential, center_mhz), RATE);
        (pn + 10.0 * ((30.0f64 / 10.0).powi(2) / 2.0).log10()) as f32
    }

    fn link(id: u32, freq_hz: f64, rx_power_dbw: f32) -> Link {
        Link {
            station_id: id,
            name: format!("L{id}"),
            freq_hz,
            rx_power_dbw,
            fade_seed: 5,
            modulation: Modulation::Carrier,
        }
    }

    fn stats(buf: &[u8]) -> (f64, f64, f64) {
        let n = buf.len() / 2;
        let (mut s, mut s2, mut p) = (0.0, 0.0, 0.0);
        for ch in buf.chunks(2) {
            let i = ch[0] as f64 - 127.5;
            let q = ch[1] as f64 - 127.5;
            s += i;
            s2 += i * i;
            p += i * i + q * q;
        }
        let mean = s / n as f64;
        (mean, (s2 / n as f64 - mean * mean).sqrt(), p / n as f64)
    }

    #[test]
    fn noise_only_has_the_set_level() {
        let mut s = Synth::new(cfg(), RATE, 6e6);
        let mut buf = vec![0u8; 2 * 200_000];
        s.render(&mut buf);
        let (mean, std, _) = stats(&buf);
        assert!(mean.abs() < 0.3, "mean {mean}");
        assert!((std - 10.0).abs() < 0.3, "std {std}");
    }

    #[test]
    fn carrier_power_matches_the_level() {
        let mut s = Synth::new(cfg(), RATE, 6e6);
        s.set_links(&[link(1, 6e6, power_for_amp30(6.0))]);
        let amp = s.link_amplitude(1).unwrap();
        assert!((amp - 30.0).abs() < 0.5, "amp {amp}");
        let mut buf = vec![0u8; 2 * 200_000];
        s.render(&mut buf);
        let (_, _, power) = stats(&buf);
        let expect = amp * amp + 2.0 * 10.0 * 10.0;
        assert!((power - expect).abs() / expect < 0.03, "{power} vs {expect}");
    }

    #[test]
    fn out_of_band_link_adds_nothing() {
        let mut s = Synth::new(cfg(), RATE, 6e6);
        s.set_links(&[link(1, 7e6, power_for_amp30(6.0))]);
        let mut buf = vec![0u8; 2 * 100_000];
        s.render(&mut buf);
        let (_, _, power) = stats(&buf);
        assert!((power - 200.0).abs() / 200.0 < 0.03, "{power}");
    }

    #[test]
    fn set_links_updates_in_place_and_removes() {
        let mut s = Synth::new(cfg(), RATE, 6e6);
        s.set_links(&[link(1, 6e6, power_for_amp30(6.0))]);
        let a1 = s.link_amplitude(1).unwrap();
        s.set_links(&[link(1, 6e6, power_for_amp30(6.0) - 6.0)]);
        assert_eq!(s.links.len(), 1);
        let a2 = s.link_amplitude(1).unwrap();
        assert!(a2 < a1 * 0.6, "{a1} -> {a2}");
        s.set_links(&[]);
        assert_eq!(s.link_amplitude(1), None);
    }

    #[test]
    fn retune_brings_a_link_into_band() {
        let mut s = Synth::new(cfg(), RATE, 6e6);
        s.set_links(&[link(1, 7e6, power_for_amp30(7.0))]);
        let mut buf = vec![0u8; 2 * 50_000];
        s.render(&mut buf);
        let (_, _, before) = stats(&buf);
        s.retune(7e6, RATE);
        s.render(&mut buf);
        let (_, _, after) = stats(&buf);
        assert!(before < 210.0, "{before}");
        assert!(after > 250.0, "{after}");
    }

    fn render_n(s: &mut Synth, n: usize) -> Vec<u8> {
        let mut b = vec![0u8; 2 * n];
        s.render(&mut b);
        b
    }

    #[test]
    fn new_features_off_is_bit_identical() {
        let mut a = Synth::new(SynthConfig::default(), RATE, 6e6);
        let mut b = Synth::new(SynthConfig::default(), RATE, 6e6);
        a.set_links(&[link(1, 6e6, power_for_amp30(6.0))]);
        b.set_links(&[link(1, 6e6, power_for_amp30(6.0))]);
        b.set_crackle(0.0, 100.0);
        b.set_extra_noise_db(0.0);
        b.set_dongle(None);
        b.set_local_noise(None);
        assert_eq!(render_n(&mut a, 50_000), render_n(&mut b, 50_000));
    }

    #[test]
    fn extra_noise_scales_signals_down_and_keeps_sigma() {
        let mut s = Synth::new(cfg(), RATE, 6e6);
        s.set_extra_noise_db(30.0);
        render_n(&mut s, 300_000);
        let (_, std, _) = stats(&render_n(&mut s, 200_000));
        assert!((std / 10.0 - 1.0).abs() < 0.1, "std {std}");
        let pw = power_for_amp30(6.0);
        let mut c = Synth::new(cfg(), RATE, 6e6);
        c.set_links(&[link(1, 6e6, pw)]);
        let (_, _, p0) = stats(&render_n(&mut c, 200_000));
        c.set_extra_noise_db(30.0);
        render_n(&mut c, 300_000);
        let (_, _, p1) = stats(&render_n(&mut c, 200_000));
        // Carrier power over noise power drops by the extra noise (30 dB).
        let carrier0 = p0 - 200.0;
        let carrier1 = p1 - 200.0;
        assert!(carrier0 > 100.0 * carrier1.max(1e-3), "{carrier0} vs {carrier1}");
    }

    #[test]
    fn calibration_reports_strong_and_weak_signals_in_dbm() {
        let mut s = Synth::new(cfg(), RATE, 7e6);
        s.set_calibrated(true);
        s.set_rx_coupling_db(Some(0.0));
        let big = (50.0 - 130.0) as f32; // 100 kW, 5000 km: dBW
        let qrp = (10.0 * 5f64.log10() - 150.0) as f32;
        s.set_links(&[link(1, 7.0e6, big), link(2, 7.05e6, qrp)]);
        let a1 = s.link_amplitude(1).unwrap();
        let a2 = s.link_amplitude(2).unwrap();
        assert!(a1 > a2 * 30.0, "{a1} vs {a2}");
        render_n(&mut s, 50_000);
        let cal = s.calibration();
        assert!((cal.amp_to_dbm(a1 * s.agc_gain) - (big as f64 + 30.0)).abs() < 0.5);
        assert!((cal.amp_to_dbm(a2 * s.agc_gain) - (qrp as f64 + 30.0)).abs() < 0.5);
    }

    fn beyond4(buf: &[u8]) -> usize {
        buf.iter().filter(|&&v| (v as f64 - 127.5).abs() > 40.0).count()
    }

    #[test]
    fn crackle_adds_peaks() {
        let mut a = Synth::new(cfg(), RATE, 6e6);
        let mut b = Synth::new(cfg(), RATE, 6e6);
        b.set_crackle(1.0, 500.0);
        let (pa, pb) = (beyond4(&render_n(&mut a, 500_000)), beyond4(&render_n(&mut b, 500_000)));
        assert!(pb > pa, "{pa} vs {pb}");
    }

    #[test]
    fn dongle_dc_offset_shows_in_mean() {
        // Scale: synth counts enter the front end as counts / 127.5, so the
        // model's dc_offset_i (counts) is the expected mean shift in counts.
        let model = DongleModel {
            dc_offset_i: 6.0,
            dc_offset_q: 0.0,
            iq_gain_imbalance_db: 0.0,
            iq_phase_error_deg: 0.0,
            ..DongleModel::default()
        };
        let mut s = Synth::new(cfg(), RATE, 6e6);
        s.set_dongle(Some(model));
        let (mean, _, _) = stats(&render_n(&mut s, 200_000));
        assert!((mean - 6.0).abs() < 0.5, "mean {mean}");
    }

    #[test]
    fn profile_change_keeps_amplitude_continuous() {
        let c = SynthConfig {
            noise_sigma: 0.2,
            ..cfg()
        };
        let mut s = Synth::new(c, RATE, 6e6);
        let ex = |p| LinkEx {
            link: link(1, 6e6, power_for_amp30(6.0)),
            fading: p,
            extra_noise_db: 3.0,
            usable: true,
        };
        s.set_links_ex(&[ex(Profile::GOOD)]);
        let mut env = Vec::new();
        let win = |s: &mut Synth, env: &mut Vec<f64>, ms: usize| {
            for _ in 0..ms {
                let b = render_n(s, 250);
                let p: f64 = b
                    .chunks(2)
                    .map(|c| {
                        let i = c[0] as f64 - 127.5;
                        let q = c[1] as f64 - 127.5;
                        i * i + q * q
                    })
                    .sum::<f64>()
                    / 250.0;
                env.push(p.sqrt());
            }
        };
        win(&mut s, &mut env, 100);
        s.set_links_ex(&[ex(Profile::POOR)]);
        assert_eq!(s.link_extra_noise_db(1), Some(3.0));
        win(&mut s, &mut env, 300);
        let m = env.iter().cloned().fold(0.0, f64::max);
        for w in env.windows(2) {
            assert!((w[1] - w[0]).abs() <= 0.2 * m, "{w:?}");
        }
    }
}
