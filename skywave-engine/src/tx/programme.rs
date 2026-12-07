// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Procedurally generated broadcast programme audio (all content invented and
//! synthesised here: no samples, no existing tunes), so the band sounds alive.
//! - [`Format`]: `MusicPop`, `MusicClassical`, `SpeechBabble`, `ReligiousChant`,
//!   `NewsTones`, `Interval`.
//! - [`Programme::new`]`(format, rate_hz, seed)` builds a programme generator.
//! - [`Programme::audio_at`]`(utc_secs, n)` returns `n` mono samples (within -1..1)
//!   starting at absolute UTC second `utc_secs`. It is stateless in time: every
//!   sample is a pure function of the absolute sample index and the seed
//!   (structure comes from hashed block, bar and slot numbers), so the same
//!   `utc_secs` and seed always give the same samples, and `audio_at(t, n)` equals
//!   `audio_at(t, n/2)` followed by `audio_at(t + n/2/rate, n/2)`. The only
//!   internal state is a cache of derived structure that never changes results.
//! - [`Programme::pop_tempo_bpm`]`(utc_secs)`: tempo of the pop song playing then.
//! - [`default_station_formats`]: `(name, Format)` list for the default stations.
//! - [`rms_dbfs`]`(samples)`: RMS level in dB relative to full scale (floor -120).
//! - [`limit`]`(samples, ceiling)`: soft limiter keeping `|x| <= ceiling`.
//!
//! Band limiting (about 50..5000 Hz) is by construction: every voice is an additive
//! sum of partials between 55 Hz and 4.8 kHz, so no filter state is needed and
//! time-addressability is exact. Formats: pop is a seeded tune (90..130 bpm,
//! kick, bass, detuned saw/square chord triads, lead, hi-hat clusters, new song
//! every 3 minutes); classical is slow arpeggios on a soft additive timbre;
//! speech is a 100..180 Hz buzz with moving formants, 4 Hz syllables and pauses
//! at sentence rate (4 s); chant is slow vowel-like monophonic tones; news tones
//! are six 1 kHz pips (seconds 55..59 and a long one at second 0 of each minute),
//! a bell jingle at the top of the hour, then babble; interval is a repeating
//! eight-note bell melody.

use crate::rng::Rng;
use std::f64::consts::TAU;

/// Structure block length in seconds (a new song / structure seed every block).
const BLOCK_SECS: f64 = 180.0;
/// Highest partial frequency generated (Hz).
const MAX_HZ: f64 = 4800.0;

const TAG_SONG: u64 = 0x50_4f_50;
const TAG_SPEECH: u64 = 0x53_50_45;
const TAG_CHANT: u64 = 0x43_48_41;
const TAG_NEWS: u64 = 0x4e_45_57;
const TAG_INTERVAL: u64 = 0x49_4e_54;
const TAG_JINGLE: u64 = 0x4a_49_4e;

const MAJOR: [i32; 7] = [0, 2, 4, 5, 7, 9, 11];
const MINOR: [i32; 7] = [0, 2, 3, 5, 7, 8, 10];
const MAJOR_PROG: [[i32; 4]; 4] = [[0, 4, 5, 3], [0, 5, 3, 4], [5, 3, 0, 4], [0, 3, 4, 0]];
const MINOR_PROG: [[i32; 4]; 4] = [[0, 5, 2, 6], [0, 3, 6, 4], [0, 6, 5, 4], [0, 3, 0, 4]];
const ARP: [[usize; 8]; 3] = [
    [0, 1, 2, 3, 2, 1, 2, 1],
    [0, 2, 1, 3, 1, 2, 0, 2],
    [0, 1, 2, 1, 3, 2, 1, 2],
];
/// Vowel formants (F1, F2, F3 in Hz): a, e, i, o, u.
const VOWELS: [[f64; 3]; 5] = [
    [730.0, 1090.0, 2440.0],
    [530.0, 1840.0, 2480.0],
    [270.0, 2290.0, 3010.0],
    [570.0, 840.0, 2410.0],
    [300.0, 870.0, 2240.0],
];
const HAT_F: [f64; 8] = [3120.0, 3480.0, 3860.0, 4150.0, 4410.0, 4650.0, 3290.0, 3710.0];
const FRIC_F: [f64; 6] = [2900.0, 3350.0, 3770.0, 4130.0, 4490.0, 3090.0];

/// Kind of programme a station carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    MusicPop,
    MusicClassical,
    SpeechBabble,
    ReligiousChant,
    NewsTones,
    Interval,
}

fn mix(seed: u64, a: u64) -> u64 {
    let mut z = seed ^ a.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(0xD1B5_4A32_D192_ED03);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

fn sub_rng(seed: u64, tag: u64, key: i64) -> Rng {
    Rng::new(mix(mix(seed, tag), key as u64))
}

fn smoothstep(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

fn midi_hz(m: f64) -> f64 {
    440.0 * ((m - 69.0) / 12.0).exp2()
}

fn scale_semi(minor: bool, deg: i32) -> i32 {
    let sc = if minor { &MINOR } else { &MAJOR };
    sc[deg.rem_euclid(7) as usize] + 12 * deg.div_euclid(7)
}

/// Sum of harmonics 1/h of `f`, up to `nmax` partials, none above `MAX_HZ`.
fn harm_sum(f: f64, ts: f64, nmax: usize, odd_only: bool) -> f64 {
    let w = TAU * f * ts;
    let mut s = 0.0;
    for h in 1..=nmax {
        if odd_only && h % 2 == 0 {
            continue;
        }
        let hf = h as f64;
        if f * hf > MAX_HZ {
            break;
        }
        s += (w * hf).sin() / hf;
    }
    s
}

fn soft_clip(x: f64) -> f64 {
    if !x.is_finite() {
        return 0.0;
    }
    let a = x.abs();
    let knee = 0.8;
    let y = if a <= knee { a } else { knee + (1.0 - knee) * ((a - knee) / (1.0 - knee)).tanh() };
    (y * x.signum()).clamp(-1.0, 1.0)
}

/// Voiced buzz shaped by three formants, scaled to `target_rms`.
/// `phase` is the fundamental phase in radians.
fn voice(phase: f64, f0: f64, formants: [f64; 3], target_rms: f64) -> f64 {
    let bw = [90.0, 140.0, 200.0];
    let wt = [1.0, 0.55, 0.3];
    let nh = ((MAX_HZ / f0).floor() as usize).max(1);
    let mut sum = 0.0;
    let mut pw = 1e-9;
    for h in 1..=nh {
        let hf = h as f64;
        let f = hf * f0;
        let mut g = 0.02;
        for j in 0..3 {
            let d = (f - formants[j]) / bw[j];
            g += wt[j] / (1.0 + d * d);
        }
        g /= 1.0 + f / 1500.0;
        sum += g * (hf * phase).sin();
        pw += 0.5 * g * g;
    }
    target_rms * sum / pw.sqrt()
}

fn bell(t_since: f64, f: f64, ts: f64) -> f64 {
    if t_since < 0.0 {
        return 0.0;
    }
    const R: [f64; 5] = [1.0, 2.0, 2.76, 5.4, 8.93];
    const A: [f64; 5] = [1.0, 0.6, 0.45, 0.25, 0.12];
    const D: [f64; 5] = [2.5, 3.5, 4.5, 6.0, 8.0];
    let mut s = 0.0;
    for j in 0..5 {
        let fr = f * R[j];
        if fr > MAX_HZ {
            continue;
        }
        s += A[j] * (-D[j] * t_since).exp() * (TAU * fr * ts).sin();
    }
    s * (1.0 - (-t_since * 400.0).exp())
}

fn kick(t: f64) -> f64 {
    let ph = TAU * (55.0 * t + 80.0 * (1.0 - (-25.0 * t).exp()) / 25.0);
    ph.sin() * (-9.0 * t).exp() * (1.0 - (-t * 900.0).exp())
}

/// Derived structure of one song (pop or classical).
#[derive(Clone)]
struct Song {
    bpm: f64,
    root: i32,
    minor: bool,
    square: bool,
    prog: [i32; 4],
    bass_mask: [u8; 2],
    lead_mask: [u16; 8],
    melody: [[i32; 16]; 8],
    arp: [usize; 8],
}

impl Song {
    fn new(seed: u64, key: i64, classical: bool) -> Song {
        let mut r = sub_rng(seed, TAG_SONG + classical as u64, key);
        let bpm = if classical {
            50.0 + (r.next_u64() % 21) as f64
        } else {
            90.0 + (r.next_u64() % 41) as f64
        };
        let root = (r.next_u64() % 12) as i32;
        let minor = r.next_u64() % 2 == 0;
        let t = (r.next_u64() % 4) as usize;
        let prog = if minor { MINOR_PROG[t] } else { MAJOR_PROG[t] };
        let mut bass_mask = [1u8; 2];
        for m in bass_mask.iter_mut() {
            for e in 1..8 {
                if r.uniform() < 0.65 {
                    *m |= 1 << e;
                }
            }
        }
        let density = 0.3 + 0.3 * r.uniform();
        let mut lead_mask = [1u16; 8];
        for m in lead_mask.iter_mut() {
            for s in 1..16 {
                if s % 8 == 0 || r.uniform() < density {
                    *m |= 1 << s;
                }
            }
        }
        let mut melody = [[0i32; 16]; 8];
        for (bar, row) in melody.iter_mut().enumerate() {
            let cd = prog[bar % 4];
            let mut cur = cd + 7;
            for (s, slot) in row.iter_mut().enumerate() {
                if s % 4 == 0 {
                    cur = cd + 7 + [0, 2, 4, 7][(r.next_u64() % 4) as usize];
                } else {
                    cur += (r.next_u64() % 3) as i32 - 1;
                    cur = cur.clamp(5, 14);
                }
                *slot = cur;
            }
        }
        let square = r.next_u64() % 2 == 0;
        let arp = ARP[(r.next_u64() % 3) as usize];
        Song { bpm, root, minor, square, prog, bass_mask, lead_mask, melody, arp }
    }
}

fn pop_sample(s: &Song, ts: f64) -> f64 {
    let beat = 60.0 / s.bpm;
    let bi = (ts / beat).floor() as i64;
    let tb = ts - bi as f64 * beat;
    let bar = bi.div_euclid(4) as usize;
    let beat_in_bar = bi.rem_euclid(4) as usize;
    let tbar = tb + beat_in_bar as f64 * beat;
    let deg = s.prog[bar % 4];
    let rootf = s.root as f64;
    let half = beat / 2.0;
    let second_half = tb >= half;
    let te = if second_half { tb - half } else { tb };
    let mut v = 0.0;

    v += 0.5 * kick(tb);

    // Bass: eighth-note pattern, root with occasional fifth.
    let e = beat_in_bar * 2 + second_half as usize;
    if (s.bass_mask[bar % 2] >> e) & 1 == 1 {
        let bd = if e == 3 || e == 7 { deg + 4 } else { deg };
        let f = midi_hz(36.0 + rootf + scale_semi(s.minor, bd) as f64);
        let env = (1.0 - (-te * 600.0).exp()) * (0.6 + 0.4 * (-te * 6.0).exp());
        v += 0.22 * env * harm_sum(f, ts, 8, false);
    }

    // Chords: detuned saw plus square on each triad tone.
    let pad = (1.0 - (-tbar * 30.0).exp())
        * (0.65 + 0.35 * (-tb * 5.0).exp())
        * ((4.0 * beat - tbar) / 0.03).clamp(0.0, 1.0);
    for ci in 0..3 {
        let f = midi_hz(60.0 + rootf + scale_semi(s.minor, deg + 2 * ci) as f64);
        v += 0.05 * pad * (harm_sum(f * 1.004, ts, 6, false) + harm_sum(f * 0.996, ts, 7, true));
    }

    // Lead melody on a sixteenth grid.
    let sx = beat / 4.0;
    let st = ((tbar / sx).floor() as usize).min(15);
    let mask = s.lead_mask[bar % 8];
    let mut ns = st;
    while ns > 0 && (mask >> ns) & 1 == 0 {
        ns -= 1;
    }
    let el = tbar - ns as f64 * sx;
    let ld = s.melody[bar % 8][ns];
    let f = midi_hz(60.0 + rootf + scale_semi(s.minor, ld) as f64);
    let env = (1.0 - (-el * 400.0).exp()) * (-el * 4.0).exp();
    v += 0.16 * env * harm_sum(f, ts, 12, s.square);

    // Hi-hat: inharmonic high partial cluster on every eighth, louder off-beat.
    let acc = if second_half { 1.0 } else { 0.45 };
    let henv = (-te * 45.0).exp();
    if henv > 1e-3 {
        let mut h = 0.0;
        for (j, hf) in HAT_F.iter().enumerate() {
            h += (TAU * hf * ts + j as f64 * 1.7).sin();
        }
        v += 0.025 * acc * henv * h;
    }

    0.55 * v
}

fn classical_sample(s: &Song, ts: f64) -> f64 {
    let eighth = 60.0 / s.bpm / 2.0;
    let n = (ts / eighth).floor() as i64;
    let rootf = s.root as f64;
    let mut v = 0.0;
    for k in 0..4 {
        let m = n - k;
        if m < 0 {
            continue;
        }
        let bar = (m / 8) as usize;
        let step = (m % 8) as usize;
        let deg = s.prog[bar % 4];
        let tones = [deg, deg + 2, deg + 4, deg + 7];
        let d = tones[s.arp[step]];
        let f = midi_hz(52.0 + rootf + scale_semi(s.minor, d) as f64);
        let t = ts - m as f64 * eighth;
        let env = (1.0 - (-t * 80.0).exp()) * (-t * 1.6).exp();
        let p = TAU * f * ts;
        let mut x = p.sin() + 0.35 * (2.0 * p).sin() + 0.12 * (3.0 * p).sin();
        if f * 4.0 <= MAX_HZ {
            x += 0.05 * (4.0 * p).sin();
        }
        v += 0.2 * env * x;
    }
    // Soft bass drone once per bar.
    let bar_i = n.div_euclid(8);
    let tbar = ts - (bar_i * 8) as f64 * eighth;
    let deg = s.prog[(bar_i.max(0) as usize) % 4];
    let f = midi_hz(40.0 + rootf + scale_semi(s.minor, deg) as f64);
    let p = TAU * f * ts;
    v += 0.15 * (1.0 - (-tbar * 20.0).exp()) * (-tbar * 0.4).exp() * (p.sin() + 0.3 * (2.0 * p).sin());
    v
}

/// One sentence (speech) or one chanted note.
#[derive(Clone)]
struct Sentence {
    f0: f64,
    dur: f64,
    vowels: [usize; 17],
    amps: [f64; 16],
    fric: [bool; 16],
}

impl Sentence {
    fn speech(seed: u64, tag: u64, key: i64) -> Sentence {
        let mut r = sub_rng(seed, tag, key);
        let f0 = 100.0 + 80.0 * r.uniform();
        let dur = 3.3 + 0.4 * r.uniform();
        let mut vowels = [0usize; 17];
        for v in vowels.iter_mut() {
            *v = (r.next_u64() % 5) as usize;
        }
        let mut amps = [0.0; 16];
        let mut fric = [false; 16];
        for i in 0..16 {
            amps[i] = 0.7 + 0.3 * r.uniform();
            fric[i] = r.uniform() < 0.3;
        }
        Sentence { f0, dur, vowels, amps, fric }
    }

    fn chant(seed: u64, key: i64) -> Sentence {
        let mut r = sub_rng(seed, TAG_CHANT, key);
        const NOTES: [f64; 5] = [130.8, 146.8, 164.8, 174.6, 196.0];
        let f0 = NOTES[(r.next_u64() % 5) as usize];
        let dur = 2.5 + 0.3 * r.uniform();
        let mut vowels = [0usize; 17];
        for v in vowels.iter_mut() {
            *v = (r.next_u64() % 5) as usize;
        }
        Sentence { f0, dur, vowels, amps: [1.0; 16], fric: [false; 16] }
    }
}

fn speech_sample(s: &Sentence, tl: f64) -> f64 {
    if tl >= s.dur + 0.03 {
        return 0.0;
    }
    let syl = ((tl / 0.25) as usize).min(15);
    let u = (tl - syl as f64 * 0.25) / 0.25;
    let sn = (std::f64::consts::PI * u).sin();
    let env = (0.1 + 0.9 * sn * sn) * s.amps[syl];
    let gate = smoothstep(tl / 0.04) * smoothstep((s.dur - tl) / 0.04);
    if gate <= 0.0 {
        return 0.0;
    }
    let a = VOWELS[s.vowels[syl]];
    let b = VOWELS[s.vowels[syl + 1]];
    let m = smoothstep(u);
    let fm = [
        a[0] + (b[0] - a[0]) * m,
        a[1] + (b[1] - a[1]) * m,
        a[2] + (b[2] - a[2]) * m,
    ];
    let phase = TAU * s.f0 * (1.08 * tl - 0.08 * tl * tl / 8.0);
    let mut v = voice(phase, s.f0 * 1.08, fm, 0.22) * env;
    if s.fric[syl] && u < 0.2 {
        let mut h = 0.0;
        for (j, f) in FRIC_F.iter().enumerate() {
            h += (TAU * f * tl + j as f64 * 2.3).sin();
        }
        v += 0.04 * (1.0 - u / 0.2) * h;
    }
    v * gate
}

fn chant_sample(s: &Sentence, tl: f64) -> f64 {
    let gate = smoothstep(tl / 0.25) * smoothstep((s.dur + 0.15 - tl) / 0.35);
    if gate <= 0.0 {
        return 0.0;
    }
    let a = VOWELS[s.vowels[0]];
    let b = VOWELS[s.vowels[1]];
    let m = smoothstep(tl / s.dur);
    let fm = [
        a[0] + (b[0] - a[0]) * m,
        a[1] + (b[1] - a[1]) * m,
        a[2] + (b[2] - a[2]) * m,
    ];
    let w = TAU * 5.0;
    let phase = TAU * s.f0 * (tl + 0.012 * (1.0 - (w * tl).cos()) / w);
    voice(phase, s.f0 * 1.02, fm, 0.17) * gate
}

fn interval_sample(notes: &[f64; 8], ts: f64) -> f64 {
    let n = (ts / 0.5).floor() as i64;
    let mut v = 0.0;
    for k in 0..3 {
        let m = n - k;
        if m < 0 {
            continue;
        }
        v += 0.3 * bell(ts - m as f64 * 0.5, notes[(m % 8) as usize], ts);
    }
    v
}

fn pentatonic_notes(seed: u64, tag: u64) -> [f64; 8] {
    let mut r = sub_rng(seed, tag, 0);
    const SEMI: [f64; 5] = [0.0, 2.0, 4.0, 7.0, 9.0];
    let mut out = [0.0; 8];
    for o in out.iter_mut() {
        let s = SEMI[(r.next_u64() % 5) as usize];
        let oct = (r.next_u64() % 2) as f64 * 12.0;
        *o = 392.0 * ((s + oct) / 12.0).exp2();
    }
    out
}

fn pip(sf: f64, len: f64) -> f64 {
    0.4 * smoothstep(sf / 0.005) * smoothstep((len - sf) / 0.005) * (TAU * 1000.0 * sf).sin()
}

/// A programme generator for one station.
pub struct Programme {
    format: Format,
    rate_hz: f64,
    seed: u64,
    song: Option<(i64, Song)>,
    sent: Option<(i64, Sentence)>,
    interval_notes: [f64; 8],
    jingle_notes: [f64; 8],
}

impl Programme {
    pub fn new(format: Format, rate_hz: f64, seed: u64) -> Programme {
        Programme {
            format,
            rate_hz: if rate_hz > 0.0 { rate_hz } else { 8000.0 },
            seed,
            song: None,
            sent: None,
            interval_notes: pentatonic_notes(seed, TAG_INTERVAL),
            jingle_notes: pentatonic_notes(seed, TAG_JINGLE),
        }
    }

    fn block_len(&self) -> i64 {
        ((BLOCK_SECS * self.rate_hz).round() as i64).max(1)
    }

    /// Tempo (bpm) of the pop song that plays at `utc_secs`.
    pub fn pop_tempo_bpm(&self, utc_secs: f64) -> f64 {
        let idx = (utc_secs * self.rate_hz).round() as i64;
        let block = idx.div_euclid(self.block_len());
        Song::new(self.seed, block, false).bpm
    }

    fn ensure_song(&mut self, block: i64, classical: bool) {
        if !matches!(self.song, Some((k, _)) if k == block) {
            self.song = Some((block, Song::new(self.seed, block, classical)));
        }
    }

    fn ensure_sent(&mut self, key: i64, tag: u64, chant: bool) {
        if !matches!(self.sent, Some((k, _)) if k == key) {
            let s = if chant { Sentence::chant(self.seed, key) } else { Sentence::speech(self.seed, tag, key) };
            self.sent = Some((key, s));
        }
    }

    fn babble(&mut self, tag: u64, block: i64, ts: f64) -> f64 {
        let slot = (ts / 4.0).floor() as i64;
        let tl = ts - slot as f64 * 4.0;
        self.ensure_sent(block * 45 + slot, tag, false);
        speech_sample(&self.sent.as_ref().unwrap().1, tl)
    }

    /// `n` mono samples starting at absolute UTC second `utc_secs`.
    pub fn audio_at(&mut self, utc_secs: f64, n: usize) -> Vec<f32> {
        let rate = self.rate_hz;
        let base = (utc_secs * rate).round() as i64;
        let blen = self.block_len();
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let idx = base + i as i64;
            let block = idx.div_euclid(blen);
            let ts = (idx - block * blen) as f64 / rate;
            let ut = idx as f64 / rate;
            let mut v = match self.format {
                Format::MusicPop => {
                    self.ensure_song(block, false);
                    pop_sample(&self.song.as_ref().unwrap().1, ts)
                }
                Format::MusicClassical => {
                    self.ensure_song(block, true);
                    classical_sample(&self.song.as_ref().unwrap().1, ts)
                }
                Format::SpeechBabble => self.babble(TAG_SPEECH, block, ts),
                Format::ReligiousChant => {
                    let slot = (ts / 3.0).floor() as i64;
                    let tl = ts - slot as f64 * 3.0;
                    self.ensure_sent(block * 60 + slot, TAG_CHANT, true);
                    chant_sample(&self.sent.as_ref().unwrap().1, tl)
                }
                Format::Interval => interval_sample(&self.interval_notes, ts),
                Format::NewsTones => {
                    let sm = ut.rem_euclid(60.0);
                    let minute = (ut / 60.0).floor().rem_euclid(60.0) as i64;
                    let sec = sm.floor();
                    let sf = sm - sec;
                    let mut x = 0.0;
                    if sec >= 55.0 {
                        if sf < 0.1 {
                            x += pip(sf, 0.1);
                        }
                    } else if sec < 1.0 && sf < 0.5 {
                        x += pip(sf, 0.5);
                    }
                    if minute == 0 && (1.0..5.5).contains(&sm) {
                        let j = sm - 1.0;
                        let nn = (j / 0.5).floor() as i64;
                        for k in 0..3 {
                            let m = nn - k;
                            if m >= 0 {
                                x += 0.3 * bell(j - m as f64 * 0.5, self.jingle_notes[(m % 8) as usize], ts);
                            }
                        }
                    }
                    let quiet = sm >= 54.9 || sm < 0.6 || (minute == 0 && sm < 5.6);
                    if !quiet {
                        x += self.babble(TAG_NEWS, block, ts);
                    }
                    x
                }
            };
            let total = BLOCK_SECS;
            v *= (ts / 0.02).min(1.0).min(((total - ts) / 0.02).max(0.0));
            out.push(soft_clip(v) as f32);
        }
        out
    }
}

/// Default station programme types, by invented station name.
pub fn default_station_formats() -> Vec<(&'static str, Format)> {
    vec![
        ("Radio Meridian Pop", Format::MusicPop),
        ("Concert Hall Service", Format::MusicClassical),
        ("Voice of the Steppe", Format::SpeechBabble),
        ("Evensong Relay", Format::ReligiousChant),
        ("World News Tones", Format::NewsTones),
        ("Interval Signal", Format::Interval),
    ]
}

/// RMS level in dB relative to full scale (1.0), floored at -120 dBFS.
pub fn rms_dbfs(samples: &[f32]) -> f32 {
    if samples.is_empty() {
        return -120.0;
    }
    let ms = samples.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>() / samples.len() as f64;
    ((10.0 * ms.max(1e-12).log10()) as f32).max(-120.0)
}

/// Soft limiter: leaves small samples alone and bends large ones so `|x| <= ceiling`.
pub fn limit(samples: &mut [f32], ceiling: f32) {
    let c = ceiling.abs();
    if !c.is_finite() {
        return;
    }
    let knee = 0.7 * c;
    let room = c - knee;
    for s in samples.iter_mut() {
        let a = s.abs();
        if !a.is_finite() {
            *s = 0.0;
        } else if a > knee {
            let y = if room > 0.0 { knee + room * ((a - knee) / room).tanh() } else { c };
            *s = y.min(c) * s.signum();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 8000.0;

    const ALL: [Format; 6] = [
        Format::MusicPop,
        Format::MusicClassical,
        Format::SpeechBabble,
        Format::ReligiousChant,
        Format::NewsTones,
        Format::Interval,
    ];

    fn envelope(x: &[f32], out_hz: f64) -> Vec<f64> {
        let win = (RATE / out_hz) as usize;
        x.chunks(win)
            .map(|c| c.iter().map(|v| v.abs() as f64).sum::<f64>() / c.len() as f64)
            .collect()
    }

    fn best_lag(env: &[f64], env_hz: f64, lo: f64, hi: f64) -> f64 {
        let mean = env.iter().sum::<f64>() / env.len() as f64;
        let e: Vec<f64> = env.iter().map(|v| v - mean).collect();
        let mut best = (f64::MIN, 0.0);
        let mut lag = (lo * env_hz).round() as usize;
        while (lag as f64) <= hi * env_hz && lag < e.len() / 2 {
            let r: f64 = (0..e.len() - lag).map(|i| e[i] * e[i + lag]).sum::<f64>() / (e.len() - lag) as f64;
            if r > best.0 {
                best = (r, lag as f64 / env_hz);
            }
            lag += 1;
        }
        best.1
    }

    fn tone_power(x: &[f32], freq: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, &v) in x.iter().enumerate() {
            let p = TAU * freq * i as f64 / RATE;
            re += v as f64 * p.cos();
            im += v as f64 * p.sin();
        }
        (re * re + im * im) / (x.len() as f64 * x.len() as f64)
    }

    #[test]
    fn deterministic_and_time_addressable() {
        for f in ALL {
            let mut a = Programme::new(f, RATE, 7);
            let mut b = Programme::new(f, RATE, 7);
            let n = 2000;
            let t = 123.5;
            let whole = a.audio_at(t, n);
            assert_eq!(whole, b.audio_at(t, n));
            let mut c = Programme::new(f, RATE, 7);
            let mut first = c.audio_at(t, n / 2);
            first.extend(c.audio_at(t + (n / 2) as f64 / RATE, n / 2));
            for (x, y) in whole.iter().zip(first.iter()) {
                assert!((x - y).abs() < 1e-4, "{f:?}");
            }
        }
    }

    #[test]
    fn different_seeds_differ() {
        for f in ALL {
            let a = Programme::new(f, RATE, 1).audio_at(1000.0, 4000);
            let b = Programme::new(f, RATE, 2).audio_at(1000.0, 4000);
            let d = a.iter().zip(&b).map(|(x, y)| (x - y).abs() as f64).sum::<f64>() / 4000.0;
            assert!(d > 1e-3, "{f:?} {d}");
        }
    }

    #[test]
    fn levels_and_peaks() {
        for f in ALL {
            for t in [1000.0, 1003.5] {
                let x = Programme::new(f, RATE, 99).audio_at(t, 16000);
                let r = rms_dbfs(&x);
                assert!(r > -30.0 && r < -10.0, "{f:?} at {t}: {r}");
                assert!(x.iter().all(|v| v.is_finite() && v.abs() <= 1.0));
            }
        }
    }

    #[test]
    fn speech_has_syllable_rate_modulation() {
        let x = Programme::new(Format::SpeechBabble, RATE, 5).audio_at(1200.0, 12 * 8000);
        let env = envelope(&x, 100.0);
        let lag = best_lag(&env, 100.0, 0.15, 0.4);
        assert!((lag - 0.25).abs() < 0.03, "lag {lag}");
    }

    #[test]
    fn pop_has_energy_at_tempo() {
        let mut p = Programme::new(Format::MusicPop, RATE, 11);
        let bpm = p.pop_tempo_bpm(600.0);
        assert!((90.0..=130.0).contains(&bpm));
        let x = p.audio_at(600.0, 12 * 8000);
        let env = envelope(&x, 100.0);
        let lag = best_lag(&env, 100.0, 0.4, 0.72);
        assert!((lag - 60.0 / bpm).abs() < 0.05, "lag {lag} bpm {bpm}");
    }

    #[test]
    fn news_pips_at_55_to_59_not_at_30() {
        let mut p = Programme::new(Format::NewsTones, RATE, 3);
        for s in 55..60 {
            let x = p.audio_at(s as f64 + 3600.0, 800);
            assert!(tone_power(&x, 1000.0) > 0.005, "pip at {s}");
        }
        let x = p.audio_at(3600.0 + 30.0, 800);
        assert!(tone_power(&x, 1000.0) < 0.001);
    }

    #[test]
    fn helpers_behave() {
        let mut v = vec![0.1f32, 2.0, -3.0];
        limit(&mut v, 0.9);
        assert!(v.iter().all(|x| x.abs() <= 0.9));
        assert!((v[0] - 0.1).abs() < 1e-6);
        assert!(rms_dbfs(&[]) <= -100.0);
        assert!((rms_dbfs(&[1.0, -1.0]) - 0.0).abs() < 1e-4);
        assert_eq!(default_station_formats().len(), 6);
    }
}
