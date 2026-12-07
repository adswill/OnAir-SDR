// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Turns stations, sky and noise into the raw 8-bit I/Q bytes an RTL-SDR gives.
//!
//! Level of the signal: noise in the whole sample-rate bandwidth has a standard
//! deviation of `noise_sigma` counts per component. A station that arrives with
//! signal-to-noise ratio S/N (power ratio over the full sample bandwidth) gets
//! a carrier amplitude of `sigma * sqrt(2 * S/N)` counts.

use crate::cplx::C;
use crate::fading::{Profile, Watterson};
use crate::geo::LatLon;
use crate::noise::{combined_fam_db, noise_power_dbw, Environment};
use crate::propagation::{path, Conditions, PathResult};
use crate::rng::Rng;
use crate::solar::SimTime;
use crate::stations::{Modulation, MorseKeyer, Station};

/// Largest carrier amplitude in counts, to leave room for modulation and noise.
pub const MAX_AMPLITUDE: f64 = 60.0;
/// Hard ceiling after soft compression, counts. Noise (sigma 12) plus this
/// still fits the 8-bit range in all but rare peaks.
pub const SOFT_CEILING: f64 = 90.0;

#[derive(Clone, Debug)]
pub struct RenderConfig {
    /// Where the (virtual) receiver is.
    pub rx: LatLon,
    pub env: Environment,
    /// 10.7 cm solar flux.
    pub sfi: f64,
    /// `None` switches fading off.
    pub fading: Option<Profile>,
    /// Noise standard deviation per component, in counts (bytes around 127.5).
    pub noise_sigma: f64,
    pub seed: u64,
    /// Simulated seconds per real second.
    pub time_scale: f64,
}

impl Default for RenderConfig {
    fn default() -> Self {
        RenderConfig {
            rx: LatLon::new(51.5, -0.1),
            env: Environment::Residential,
            sfi: 120.0,
            fading: Some(Profile::MODERATE),
            noise_sigma: 12.0,
            seed: 1,
            time_scale: 1.0,
        }
    }
}

/// Carrier amplitude in counts for a signal-to-noise ratio (full bandwidth).
pub fn amplitude_from_snr_db(snr_db: f64, sigma: f64) -> f64 {
    let a = sigma * (2.0 * 10f64.powf(snr_db / 10.0)).sqrt();
    if a <= MAX_AMPLITUDE {
        return a;
    }
    // Soft knee: a 100 kW local broadcaster must still read stronger than a
    // 1 kW DX station, as on a real receiver, instead of both being flat-topped.
    let room = SOFT_CEILING - MAX_AMPLITUDE;
    MAX_AMPLITUDE + room * ((a - MAX_AMPLITUDE) / room).tanh()
}

enum Kind {
    Carrier,
    Am { phase: f64, step: f64, depth: f64 },
    Cw { keyer: MorseKeyer, level: f64 },
}

struct Active {
    station: Station,
    in_band: bool,
    amp: f64,
    osc: C,
    rot: C,
    fader: Option<Watterson>,
    kind: Kind,
    path: PathResult,
}

pub struct Renderer {
    cfg: RenderConfig,
    active: Vec<Active>,
    rng: Rng,
    center_hz: f64,
    rate_hz: f64,
    time: SimTime,
    samples_done: u64,
    samples_since_refresh: u64,
}

impl Renderer {
    pub fn new(
        cfg: RenderConfig,
        stations: Vec<Station>,
        time: SimTime,
        rate_hz: f64,
        center_hz: f64,
    ) -> Renderer {
        let rng = Rng::new(cfg.seed);
        let mut r = Renderer {
            cfg,
            active: Vec::new(),
            rng,
            center_hz,
            rate_hz,
            time,
            samples_done: 0,
            samples_since_refresh: 0,
        };
        r.build(stations);
        r
    }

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

    fn build(&mut self, stations: Vec<Station>) {
        let rate = self.rate_hz;
        let center = self.center_hz;
        let fading = self.cfg.fading;
        let seed = self.cfg.seed;
        self.active = stations
            .into_iter()
            .enumerate()
            .map(|(i, st)| {
                let offset = st.freq_hz - center;
                let kind = Self::make_kind(&st.modulation, rate);
                Active {
                    in_band: offset.abs() < 0.45 * rate,
                    amp: 0.0,
                    osc: C::ONE,
                    rot: C::cis(std::f64::consts::TAU * offset / rate),
                    fader: fading
                        .map(|p| Watterson::new(p, rate, seed.wrapping_mul(7919).wrapping_add(i as u64 + 1))),
                    kind,
                    path: path(
                        st.pos,
                        self.cfg.rx,
                        st.freq_hz / 1e6,
                        Conditions {
                            sfi: self.cfg.sfi,
                            time: self.time,
                        },
                    ),
                    station: st,
                }
            })
            .collect();
        self.refresh();
    }

    /// Recompute path loss and signal level for the current simulated time.
    fn refresh(&mut self) {
        let cond = Conditions {
            sfi: self.cfg.sfi,
            time: self.time,
        };
        let fam = combined_fam_db(self.cfg.env, self.center_hz / 1e6);
        let pn = noise_power_dbw(fam, self.rate_hz);
        let rx = self.cfg.rx;
        let sigma = self.cfg.noise_sigma;
        for a in self.active.iter_mut() {
            a.path = path(a.station.pos, rx, a.station.freq_hz / 1e6, cond);
            let pr = 10.0 * a.station.power_w.log10() - a.path.loss_db;
            a.amp = amplitude_from_snr_db(pr - pn, sigma);
        }
        self.samples_since_refresh = 0;
    }

    /// Change the tuned centre frequency and/or sample rate.
    pub fn retune(&mut self, center_hz: f64, rate_hz: f64) {
        let stations: Vec<Station> = self.active.iter().map(|a| a.station.clone()).collect();
        self.center_hz = center_hz;
        self.rate_hz = rate_hz;
        self.build(stations);
    }

    pub fn station_amplitude(&self, index: usize) -> f64 {
        self.active[index].amp
    }

    pub fn station_path(&self, index: usize) -> PathResult {
        self.active[index].path
    }

    pub fn time(&self) -> SimTime {
        self.time
    }

    /// Fill `out` with interleaved unsigned 8-bit I and Q samples.
    pub fn render(&mut self, out: &mut [u8]) {
        let n = out.len() / 2;
        let sigma = self.cfg.noise_sigma;
        let rate = self.rate_hz;
        let attack = 1.0 - (-1.0 / (rate * 0.004)).exp();
        for i in 0..n {
            let (g1, g2) = self.rng.gaussian_pair();
            let mut re = g1 * sigma;
            let mut im = g2 * sigma;
            let t = (self.samples_done + i as u64) as f64 / rate;
            for a in self.active.iter_mut() {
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
                if let Some(f) = a.fader.as_mut() {
                    x = f.process(x);
                }
                re += x.re;
                im += x.im;
            }
            out[2 * i] = to_byte(re);
            out[2 * i + 1] = to_byte(im);
        }
        // Keep the oscillators at unit length.
        for a in self.active.iter_mut() {
            let m = a.osc.norm_sqr().sqrt();
            if m > 0.0 {
                a.osc = a.osc * (1.0 / m);
            }
        }
        self.samples_done += n as u64;
        self.samples_since_refresh += n as u64;
        self.time = self.time.advanced(n as f64 / rate * self.cfg.time_scale);
        if self.samples_since_refresh as f64 >= rate {
            self.refresh();
        }
    }
}

fn to_byte(v: f64) -> u8 {
    (127.5 + v).round().clamp(0.0, 255.0) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stats(buf: &[u8]) -> (f64, f64, f64) {
        // mean of I, std of I, mean power (I^2 + Q^2) around 127.5
        let n = buf.len() / 2;
        let mut s = 0.0;
        let mut s2 = 0.0;
        let mut p = 0.0;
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
    fn amplitude_formula_at_zero_db() {
        // S/N = 1 (0 dB): amplitude = sigma * sqrt(2).
        let a = amplitude_from_snr_db(0.0, 10.0);
        assert!((a - 14.142).abs() < 0.01);
        // 20 dB stronger: ten times the amplitude (unless capped).
        assert!((amplitude_from_snr_db(20.0, 1.0) - 14.142).abs() < 0.01);
        assert!((amplitude_from_snr_db(80.0, 10.0) - SOFT_CEILING).abs() < 0.01);
        assert!(amplitude_from_snr_db(40.0, 10.0) > amplitude_from_snr_db(30.0, 10.0));
    }

    #[test]
    fn noise_only_has_the_set_level() {
        let cfg = RenderConfig {
            noise_sigma: 10.0,
            ..Default::default()
        };
        let mut r = Renderer::new(cfg, vec![], SimTime::new(80, 12.0), 250_000.0, 6e6);
        let mut buf = vec![0u8; 2 * 200_000];
        r.render(&mut buf);
        let (mean, std, _) = stats(&buf);
        assert!(mean.abs() < 0.3, "mean {mean}");
        assert!((std - 10.0).abs() < 0.3, "std {std}");
    }

    #[test]
    fn carrier_power_matches_the_planned_level() {
        let rx = LatLon::new(51.5, -0.1);
        let station = Station {
            name: "TEST".into(),
            pos: LatLon::new(51.95, -0.1), // about 50 km north: ground wave
            freq_hz: 6e6,
            power_w: 0.5,
            modulation: Modulation::Carrier,
        };
        let cfg = RenderConfig {
            rx,
            fading: None,
            noise_sigma: 10.0,
            ..Default::default()
        };
        let mut r = Renderer::new(cfg, vec![station], SimTime::new(80, 12.0), 250_000.0, 6e6);
        let amp = r.station_amplitude(0);
        assert!(amp > 10.0 && amp < MAX_AMPLITUDE, "amp {amp}");
        let mut buf = vec![0u8; 2 * 200_000];
        r.render(&mut buf);
        let (_, _, power) = stats(&buf);
        let expect = amp * amp + 2.0 * 10.0 * 10.0;
        assert!((power - expect).abs() / expect < 0.03, "{power} vs {expect}");
    }

    #[test]
    fn out_of_band_station_adds_nothing() {
        let station = Station {
            name: "FAR".into(),
            pos: LatLon::new(51.95, -0.1),
            freq_hz: 7e6, // 1 MHz away from the centre, outside 250 kHz
            power_w: 1000.0,
            modulation: Modulation::Carrier,
        };
        let cfg = RenderConfig {
            fading: None,
            noise_sigma: 10.0,
            ..Default::default()
        };
        let mut r = Renderer::new(cfg, vec![station], SimTime::new(80, 12.0), 250_000.0, 6e6);
        let mut buf = vec![0u8; 2 * 100_000];
        r.render(&mut buf);
        let (_, _, power) = stats(&buf);
        assert!((power - 200.0).abs() / 200.0 < 0.03, "{power}");
    }

    #[test]
    fn retune_brings_a_station_into_band() {
        let station = Station {
            name: "X".into(),
            pos: LatLon::new(51.95, -0.1),
            freq_hz: 7e6,
            power_w: 0.5,
            modulation: Modulation::Carrier,
        };
        let cfg = RenderConfig {
            fading: None,
            noise_sigma: 10.0,
            ..Default::default()
        };
        let mut r = Renderer::new(cfg, vec![station], SimTime::new(80, 12.0), 250_000.0, 6e6);
        r.retune(7e6, 250_000.0);
        let mut buf = vec![0u8; 2 * 50_000];
        r.render(&mut buf);
        let (_, _, power) = stats(&buf);
        assert!(power > 250.0, "{power}");
    }

    #[test]
    fn simulated_time_runs_faster_with_time_scale() {
        let cfg = RenderConfig {
            time_scale: 3600.0,
            ..Default::default()
        };
        let mut r = Renderer::new(cfg, vec![], SimTime::new(80, 0.0), 250_000.0, 6e6);
        let mut buf = vec![0u8; 2 * 250_000]; // exactly one real second of samples
        r.render(&mut buf);
        assert!((r.time().utc_hours - 1.0).abs() < 1e-6, "{:?}", r.time());
    }
}
