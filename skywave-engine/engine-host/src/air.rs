// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Every transmission on the air (the own one and the others from the relay), and how one
//! receiver hears them. Each receiver keeps its own place in the shared sample logs.

use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use onair_skywave::cplx::C;
use onair_skywave::fading::Watterson;
use onair_skywave::spaceweather::SpaceWeather;

use crate::chan::{self, Path, Source};
use crate::sites::Site;
use crate::tx::chunk_len;

/// Id of the player's own transmission; the server's ids are 32-bit.
pub const OWN_ID: u64 = 1 << 32;
/// Samples kept per transmission, seconds.
const KEEP_SECS: f64 = 3.0;
/// Buffered before a receiver starts to play, seconds.
const JITTER_SECS: f64 = 0.15;
/// The same for relayed transmissions: their 200 ms chunks may come this late.
const RELAY_JITTER_SECS: f64 = 0.4;
/// More than this ahead of its place, a relayed receiver jumps forward.
const MAX_AHEAD_SECS: f64 = 1.0;
/// A quiet transmission sends nothing, so only the end of the server's 10 minute limit
/// (and a margin) removes one whose `txEnd` never came.
const STALE: Duration = Duration::from_secs(11 * 60);
/// Interpolator: taps per output sample and fractional positions. Images stay 50 dB down
/// for signals up to 0.4 of the source rate.
const TAPS: usize = 24;
const PHASES: usize = 1024;

#[derive(Clone, Debug)]
pub struct Meta {
    pub from: String,
    pub mode_id: String,
    /// The mode settings, as JSON text.
    pub params: String,
    pub bandwidth_hz: f64,
    pub sample_rate: f64,
    pub wide: bool,
    pub source: Source,
}

#[derive(Clone)]
pub struct Tx {
    pub meta: Meta,
    log: VecDeque<C>,
    /// Absolute index of `log[0]`.
    base: u64,
    ended: bool,
    last: Instant,
    /// Where each held chunk of a relayed transmission begins; empty for the own one.
    starts: VecDeque<u64>,
    /// `seq` position of absolute index 0, set by the first chunk.
    origin: Option<i64>,
}

#[derive(Default)]
pub struct Air {
    pub txs: HashMap<u64, Tx>,
    pub weather: SpaceWeather,
    /// [centre, rate] of each connected rtl_tcp program, by port.
    pub rtl: HashMap<u16, (f64, f64)>,
    /// Callsigns of the players the user has silenced.
    pub muted: HashSet<String>,
}

pub type SharedAir = Arc<Mutex<Air>>;

impl Air {
    /// Whether a transmission is from a silenced player. The own one never is.
    pub fn silenced(&self, id: u64, meta: &Meta) -> bool {
        id != OWN_ID && self.muted.contains(&meta.from)
    }

    pub fn begin(&mut self, id: u64, meta: Meta) {
        self.txs.insert(id, Tx { meta, log: VecDeque::new(), base: 0, ended: false, last: Instant::now(), starts: VecDeque::new(), origin: None });
    }

    pub fn push(&mut self, id: u64, samples: &[C]) {
        let Some(t) = self.txs.get_mut(&id) else { return };
        t.last = Instant::now();
        t.append(samples);
    }

    /// A relayed chunk. Chunks not sent (silence) keep their time, taken from `seq`.
    pub fn push_at(&mut self, id: u64, seq: u32, samples: &[C]) {
        let Some(t) = self.txs.get_mut(&id) else { return };
        t.last = Instant::now();
        let at = i64::from(seq) * chunk_len(t.meta.sample_rate) as i64;
        let end = t.base + t.log.len() as u64;
        let origin = *t.origin.get_or_insert(at - end as i64);
        // Behind what is held: a repeat or out of order.
        let Some(gap) = u64::try_from(at - origin).ok().and_then(|p| p.checked_sub(end)) else { return };
        if gap > (t.meta.sample_rate * KEEP_SECS) as u64 {
            t.log.clear();
            t.base = end + gap;
        } else {
            t.log.extend(std::iter::repeat(C::ZERO).take(gap as usize));
        }
        t.starts.push_back(end + gap);
        t.append(samples);
    }

    /// The tail still plays; the entry goes shortly after.
    pub fn end(&mut self, id: u64) {
        if let Some(t) = self.txs.get_mut(&id) {
            t.ended = true;
            t.last = Instant::now();
        }
    }

    pub fn clear_others(&mut self) {
        self.txs.retain(|id, _| *id == OWN_ID);
    }

    pub fn prune(&mut self) {
        self.txs.retain(|_, t| {
            let age = t.last.elapsed();
            if t.ended {
                age < Duration::from_millis(1500)
            } else {
                t.meta.wide || age < STALE
            }
        });
    }

    pub fn on_air(&self) -> impl Iterator<Item = (&u64, &Meta)> {
        self.txs.iter().filter(|(_, t)| !t.ended).map(|(i, t)| (i, &t.meta))
    }
}

impl Tx {
    fn append(&mut self, samples: &[C]) {
        self.log.extend(samples);
        let keep = (self.meta.sample_rate * KEEP_SECS) as usize;
        if self.log.len() > keep {
            let n = self.log.len() - keep;
            self.log.drain(..n);
            self.base += n as u64;
        }
        while self.starts.front().is_some_and(|s| *s < self.base) {
            self.starts.pop_front();
        }
    }
}

/// Windowed-sinc interpolator, `PHASES + 1` rows of `TAPS`, oldest sample first.
fn kernel() -> &'static [[f64; TAPS]] {
    static K: OnceLock<Vec<[f64; TAPS]>> = OnceLock::new();
    K.get_or_init(|| {
        use std::f64::consts::{PI, TAU};
        (0..=PHASES)
            .map(|p| {
                let mu = p as f64 / PHASES as f64;
                let mut row = [0.0; TAPS];
                for (i, t) in row.iter_mut().enumerate() {
                    let x = i as f64 - (TAPS / 2 - 1) as f64 - mu;
                    let sinc = if x == 0.0 { 1.0 } else { (PI * x).sin() / (PI * x) };
                    *t = sinc * (0.54 + 0.46 * (TAU * x / TAPS as f64).cos());
                }
                let sum: f64 = row.iter().sum();
                row.iter_mut().for_each(|t| *t /= sum);
                row
            })
            .collect()
    })
}

struct Voice {
    path: Option<Path>,
    path_at: Instant,
    fader: Option<Watterson>,
    /// Next sample of the log to read, absolute.
    next: u64,
    playing: bool,
    /// Silent samples still to play before reading on (the jitter buffer of a relayed one).
    hold: u64,
    /// End of the log at the last call.
    seen: u64,
    /// The last `TAPS` samples, each twice so that they are always contiguous.
    ring: [C; 2 * TAPS],
    at: usize,
    frac: f64,
    phase: f64,
}

/// One receiver's view of the air.
#[derive(Default)]
pub struct Mixer {
    voices: HashMap<u64, Voice>,
}

impl Mixer {
    /// Add every transmission to `buf` (interleaved I,Q). `counts` turns a received power
    /// in dBW into the amplitude of a full-scale signal.
    pub fn mix(&mut self, air: &Air, buf: &mut [f32], rate_hz: f64, centre_hz: f64, site: &Site, unix: f64, counts: impl Fn(f64) -> f64) {
        self.voices.retain(|id, _| air.txs.contains_key(id));
        let kernel = kernel();
        for (id, t) in &air.txs {
            let m = &t.meta;
            if m.wide {
                continue;
            }
            let end = t.base + t.log.len() as u64;
            let v = self.voices.entry(*id).or_insert_with(|| Voice {
                path: chan::path(&m.source, site, &air.weather, unix),
                path_at: Instant::now(),
                fader: None,
                next: t.base,
                playing: false,
                hold: 0,
                seen: 0,
                ring: [C::ZERO; 2 * TAPS],
                at: 0,
                frac: 0.0,
                phase: 0.0,
            });
            if v.path_at.elapsed() >= Duration::from_secs(1) {
                v.path = chan::path(&m.source, site, &air.weather, unix);
                v.path_at = Instant::now();
            }
            let Some(p) = v.path else {
                // Nothing arrives: stay at the live end, so an opening path starts now.
                v.next = end;
                v.playing = false;
                continue;
            };
            let timed = t.origin.is_some();
            let lead = ((if timed { RELAY_JITTER_SECS } else { JITTER_SECS } + p.delay_s) * m.sample_rate) as u64;
            if timed {
                // A relayed one runs on the clock; what has not arrived is silence.
                if !v.playing {
                    if end <= v.next {
                        continue;
                    }
                    let Some(&s) = t.starts.back() else { continue };
                    (v.next, v.hold, v.playing) = (s, lead, true);
                } else if end > v.seen {
                    // Rebuffer if the new data is late, jump if the clocks drifted apart.
                    if let Some(&s) = t.starts.iter().find(|s| **s >= v.seen) {
                        if s < v.next || end > v.next + lead + (MAX_AHEAD_SECS * m.sample_rate) as u64 {
                            let s = if s < v.next { s } else { *t.starts.back().unwrap_or(&s) };
                            (v.next, v.hold) = (s, lead);
                        }
                    }
                }
                v.seen = end;
            } else {
                v.next = v.next.max(t.base);
                if !v.playing {
                    if end.saturating_sub(v.next) < lead && !(t.ended && end > v.next) {
                        continue;
                    }
                    v.playing = true;
                }
            }
            if v.fader.is_none() {
                v.fader = p.fading.map(|f| Watterson::new(f, m.sample_rate, *id ^ 0x5157));
            }
            let offset = p.freq_hz + p.shift_hz - centre_hz;
            // Outside the window, or silenced, it only keeps time.
            let heard = offset.abs() < rate_hz / 2.0 && !air.silenced(*id, m);
            let amp = if heard { counts(p.rx_dbw) } else { 0.0 };
            let step = m.sample_rate / rate_hz;
            let w = std::f64::consts::TAU * offset / rate_hz;
            let (mut rot, turn) = (C::cis(v.phase), C::cis(w));
            let mut done = 0;
            for pair in buf.chunks_exact_mut(2) {
                v.frac += step;
                while v.frac >= 1.0 {
                    let x = if v.hold > 0 {
                        v.hold -= 1;
                        C::ZERO
                    } else {
                        if !timed && v.next >= end {
                            v.playing = false;
                            break;
                        }
                        let x = v.next.checked_sub(t.base).and_then(|i| t.log.get(i as usize));
                        v.next += 1;
                        x.copied().unwrap_or(C::ZERO)
                    };
                    let y = match v.fader.as_mut() {
                        Some(f) => f.process(x),
                        None => x,
                    };
                    v.ring[v.at] = y;
                    v.ring[v.at + TAPS] = y;
                    v.at = (v.at + 1) % TAPS;
                    v.frac -= 1.0;
                }
                if !v.playing {
                    break;
                }
                if heard {
                    let row = &kernel[(v.frac * PHASES as f64 + 0.5) as usize];
                    let mut s = C::ZERO;
                    for (x, h) in v.ring[v.at..v.at + TAPS].iter().zip(row) {
                        s.re += x.re * h;
                        s.im += x.im * h;
                    }
                    let s = s * rot;
                    pair[0] += (s.re * amp) as f32;
                    pair[1] += (s.im * amp) as f32;
                }
                rot = rot * turn;
                done += 1;
            }
            v.phase = (v.phase + w * f64::from(done)) % std::f64::consts::TAU;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sites::find;
    use onair_skywave::geo::LatLon;

    fn power_at(iq: &[f32], rate: f64, hz: f64) -> f64 {
        let n = iq.len() / 2;
        let mut sum = C::ZERO;
        for (i, p) in iq.chunks_exact(2).enumerate() {
            sum += C::new(f64::from(p[0]), f64::from(p[1])) * C::cis(-std::f64::consts::TAU * hz * i as f64 / rate);
        }
        sum.norm_sqr() / (n * n) as f64
    }

    #[test]
    fn a_tone_lands_on_its_frequency() {
        let site = find("europe");
        let mut air = Air::default();
        let source = Source { freq_hz: 145.5e6, power_w: 50.0, pos: LatLon::new(site.lat, site.lon + 0.05), antenna: Default::default(), height_m: 10.0 };
        air.begin(1, Meta { from: "A".into(), mode_id: "x".into(), params: "{}".into(), bandwidth_hz: 3000.0, sample_rate: 48_000.0, wide: false, source });
        let tone: Vec<C> = (0..48_000).map(|i| C::cis(std::f64::consts::TAU * 1000.0 * f64::from(i) / 48_000.0)).collect();
        air.push(1, &tone);
        let mut m = Mixer::default();
        let mut buf = vec![0.0f32; 2 * 76_800];
        m.mix(&air, &mut buf, 768_000.0, 145.49e6, site, 1_795_000_000.0, |_| 50.0);
        let on = power_at(&buf, 768_000.0, 11_000.0);
        assert!(on > 100.0 * power_at(&buf, 768_000.0, 9_000.0), "{on}");
        assert!(on > 100.0);
    }

    fn relayed(rate: f64) -> (Air, &'static Site) {
        let site = find("europe");
        let mut air = Air::default();
        let source = Source { freq_hz: 145.5e6, power_w: 50.0, pos: LatLon::new(site.lat, site.lon + 0.05), antenna: Default::default(), height_m: 10.0 };
        air.begin(1, Meta { from: "A".into(), mode_id: "x".into(), params: "{}".into(), bandwidth_hz: rate * 0.4, sample_rate: rate, wide: false, source });
        (air, site)
    }

    /// 100 ms of receiver output; true if the signal is in it.
    fn step(m: &mut Mixer, air: &Air, site: &Site) -> bool {
        let mut buf = vec![0.0f32; 2 * 9600];
        m.mix(air, &mut buf, 96_000.0, 145.5e6, site, 1_795_000_000.0, |_| 1.0);
        // The middle, clear of the interpolator's edges.
        buf[9500..9700].iter().any(|x| x.abs() > 0.1)
    }

    /// Chunks of an 8 kS/s transmission, by the 100 ms step they arrive at; the steps heard.
    fn play(arrivals: &[(usize, u32)], steps: usize) -> Vec<usize> {
        let (mut air, site) = relayed(8000.0);
        let mut m = Mixer::default();
        let loud = vec![C::new(1.0, 0.0); 1600];
        (0..steps)
            .filter(|i| {
                for (_, seq) in arrivals.iter().filter(|a| a.0 == *i) {
                    air.push_at(1, *seq, &loud);
                }
                step(&mut m, &air, site)
            })
            .collect()
    }

    #[test]
    fn skipped_chunks_keep_their_time() {
        // Chunk 10 only, then chunk 15: 800 ms of silence lies between them.
        assert_eq!(play(&[(0, 10), (10, 15)], 20), [4, 5, 14, 15]);
    }

    #[test]
    fn late_chunks_within_the_buffer_leave_no_hole() {
        // Due at 0, 2, 4, 6; the third comes 300 ms late.
        assert_eq!(play(&[(0, 0), (2, 1), (7, 2), (7, 3)], 16), [4, 5, 6, 7, 8, 9, 10, 11]);
    }

    #[test]
    fn a_quiet_transmission_stays() {
        let (mut air, _) = relayed(8000.0);
        air.txs.get_mut(&1).unwrap().last = Instant::now().checked_sub(Duration::from_secs(120)).unwrap();
        air.prune();
        assert!(air.txs.contains_key(&1));
    }

    #[test]
    fn interpolation_images_are_40_db_down() {
        for rate in [1000.0, 8000.0] {
            for part in [0.1, 0.25, 0.4, -0.4] {
                let (mut air, site) = relayed(rate);
                let hz = part * rate;
                let tone: Vec<C> = (0..rate as usize).map(|i| C::cis(std::f64::consts::TAU * hz * i as f64 / rate)).collect();
                air.push(1, &tone);
                let mut buf = vec![0.0f32; 2 * 76_800];
                Mixer::default().mix(&air, &mut buf, 96_000.0, 145.5e6, site, 1_795_000_000.0, |_| 1.0);
                // 0.5 s past the start; bins of 2 Hz.
                let buf = &buf[19_200..19_200 + 2 * 48_000];
                let shift = chan::path(&air.txs[&1].meta.source, site, &air.weather, 1_795_000_000.0).map(|p| p.freq_hz + p.shift_hz - 145.5e6).unwrap();
                let at = |f: f64| power_at(buf, 96_000.0, f + shift);
                let wanted = at(hz);
                for image in [hz - rate, hz + rate, hz - 2.0 * rate, hz + 2.0 * rate] {
                    let db = 10.0 * (wanted / at(image)).log10();
                    assert!(db > 40.0, "rate {rate}, tone {hz}, image {image}: {db:.1} dB");
                }
            }
        }
    }

    #[test]
    fn a_repeater_sends_its_uplink_out_on_the_downlink_in_range_only() {
        let site = find("europe");
        let r = &crate::repeaters::REPEATERS[4];
        // Level of the 1 kHz tone on the downlink and on the uplink.
        let heard = |from: LatLon, listener: &Site| {
            let source = Source { freq_hz: r.uplink_hz, power_w: 5.0, pos: from, antenna: Default::default(), height_m: 2.0 };
            let mut air = Air::default();
            air.begin(1, Meta { from: "A".into(), mode_id: "fm".into(), params: "{}".into(), bandwidth_hz: 8000.0, sample_rate: 8000.0, wide: false, source });
            let tone: Vec<C> = (0..8000).map(|i| C::cis(std::f64::consts::TAU * 1000.0 * f64::from(i) / 8000.0)).collect();
            air.push(1, &tone);
            [r.downlink_hz, r.uplink_hz].map(|centre| {
                let mut buf = vec![0.0f32; 2 * 48_000];
                Mixer::default().mix(&air, &mut buf, 96_000.0, centre, listener, 1_795_000_000.0, |_| 100.0);
                power_at(&buf[2 * 38_400..], 96_000.0, 1000.0).sqrt()
            })
        };
        let near = LatLon::new(site.lat, site.lon);
        let [down, up] = heard(near, site);
        assert!(down > 50.0 && up < 1.0, "{down} {up}");
        // The sender out of the repeater's range, then the listener.
        let [down, _] = heard(LatLon::new(site.lat + 2.0, site.lon), site);
        assert!(down < 1.0, "{down}");
        let [down, _] = heard(near, find("africa"));
        assert!(down < 1.0, "{down}");
    }

    #[test]
    fn a_low_orbit_pass_carries_the_uplink_down_with_doppler() {
        let site = crate::sites::find("europe");
        let pos = onair_skywave::geo::LatLon::new(site.lat, site.lon);
        let (start, end) = chan::leo_pass(pos, pos, 1_795_000_000.0).unwrap();
        // Early in the pass, where the Doppler shift is large.
        let unix = start + (end - start) * 0.2;
        let source = chan::Source { freq_hz: chan::LEO_UP_HZ, power_w: 5.0, pos, antenna: Default::default(), height_m: 2.0 };
        let path = chan::path(&source, site, &Default::default(), unix).unwrap();
        assert!(path.shift_hz > 1000.0, "{}", path.shift_hz);
        let mut air = Air::default();
        air.begin(1, Meta { from: "A".into(), mode_id: "fm".into(), params: "{}".into(), bandwidth_hz: 8000.0, sample_rate: 8000.0, wide: false, source });
        let tone: Vec<C> = (0..8000).map(|i| C::cis(std::f64::consts::TAU * 1000.0 * f64::from(i) / 8000.0)).collect();
        air.push(1, &tone);
        let (rate, centre) = (96_000.0, chan::LEO_DOWN_HZ);
        let mut mixer = Mixer::default();
        let mut buf = vec![0.0f32; 2 * 48_000];
        mixer.mix(&air, &mut buf, rate, centre, site, unix, |_| 100.0);
        // The last 100 ms, long past the jitter buffer, against the tone where it should be.
        let hz = path.shift_hz + 1000.0;
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (i, p) in buf.chunks_exact(2).enumerate().skip(38_400) {
            let (sin, cos) = (std::f64::consts::TAU * hz * i as f64 / rate).sin_cos();
            re += f64::from(p[0]) * cos + f64::from(p[1]) * sin;
            im += f64::from(p[1]) * cos - f64::from(p[0]) * sin;
        }
        let level = re.hypot(im) / 9600.0;
        assert!(level > 50.0, "{level}");
    }

    #[test]
    fn a_silenced_player_is_not_mixed_in() {
        let mut air = Air::default();
        let source = Source { freq_hz: 7.1e6, power_w: 100.0, pos: Default::default(), antenna: Default::default(), height_m: 10.0 };
        let meta = Meta { from: "A".into(), mode_id: "x".into(), params: "{}".into(), bandwidth_hz: 3000.0, sample_rate: 48_000.0, wide: false, source };
        assert!(!air.silenced(1, &meta));
        air.muted.insert("A".into());
        assert!(air.silenced(1, &meta) && !air.silenced(OWN_ID, &meta));
    }
}
