// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! A small formant speech synthesiser so computer-run stations can talk on SSB and AM.
//!
//! * `synth_text(text, rate_hz, seed) -> Vec<f32>`: text to audio, band-limited to
//!   300..3000 Hz, peak normalised to 0.8. Empty (or unrecognisable) text gives an empty
//!   vector, as does a sample rate below 4 kHz.
//! * `phonemes_for(text) -> Vec<Phoneme>`: the intermediate phoneme string.
//! * `render_phonemes(&[Phoneme], rate_hz, seed) -> Vec<f32>`: the renderer on its own.
//! * `speak_callsign(call, rate_hz, seed) -> Vec<f32>`: a callsign in the ICAO alphabet.
//! * `duration_secs(text) -> f64`: duration estimate (exact for the phoneme timings used).
//! * `cq_phrase(call) -> String`: "CQ CQ this is ... over" with the callsign spelled out.
//!
//! Honest limits: this is a small formant synthesiser, not a text-to-speech engine.
//! It is intelligible for short operating phrases (letters, digits, the ICAO phonetic
//! alphabet and a few dozen ham words; anything else is spelled letter by letter) and
//! robotic by design. There is no prosody beyond a slow pitch fall over the phrase.
//!
//! Method (public DSP only): a source-filter model. A glottal pulse train (Rosenberg-style
//! pulse, differentiated for lip radiation, pitch 100..130 Hz falling over the phrase, with
//! slight jitter) or noise drives a Klatt-style cascade of second-order resonators (F1..F3
//! per phoneme plus a fixed F4). Vowel targets are the published average adult male
//! formant values (Peterson and Barney, 1952). Fricatives are noise through one-pole
//! high-pass and low-pass filters, plosives are closure silence plus a decaying noise burst,
//! nasals and glides use their own formant sets. Phonemes last 60..90 ms with formants
//! interpolated linearly into each target; words are separated by 150 ms. The final
//! 300..3000 Hz band limit means fricatives keep only the part of their noise below 3 kHz,
//! so "s" is weak on air; the unfiltered render (high-pass 4..8 kHz) is used in tests.

use crate::rng::Rng;
use std::f64::consts::{PI, TAU};

/// One speech sound. Vowels first, then consonants, then the inter-word gap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phoneme {
    /// "ee" as in "see"
    Ee,
    /// "ih" as in "sit"
    Ih,
    /// "eh" as in "set"
    Eh,
    /// "ae" as in "cat"
    Ae,
    /// "ah" as in "father"
    Ah,
    /// "aw" as in "saw" (also the start of "oh")
    Aw,
    /// "uh" as in "cup" or the final "a" of "alpha"
    Uh,
    /// "oo" as in "too"
    Oo,
    /// "uu" as in "foot"
    Uu,
    /// "er" as in "bird"
    Er,
    P,
    B,
    T,
    D,
    K,
    G,
    F,
    V,
    S,
    Z,
    /// "sh"
    Sh,
    H,
    /// unvoiced "th" as in "thin"
    Th,
    /// voiced "th" as in "this"
    Dh,
    M,
    N,
    /// "ng" as in "sing"
    Ng,
    L,
    R,
    W,
    Y,
    /// "ch" as in "chat"
    Ch,
    /// "j" as in "jam"
    Jh,
    /// 150 ms gap between words
    Pause,
}

/// The 26 ICAO phonetic alphabet words, A to Z.
pub const ICAO: [&str; 26] = [
    "alpha", "bravo", "charlie", "delta", "echo", "foxtrot", "golf", "hotel", "india", "juliett",
    "kilo", "lima", "mike", "november", "oscar", "papa", "quebec", "romeo", "sierra", "tango",
    "uniform", "victor", "whiskey", "x-ray", "yankee", "zulu",
];

const DIGIT_WORDS: [&str; 10] = [
    "zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine",
];

/// Letter names, A to Z, in the phoneme notation of `code`.
const LETTERS: [&str; 26] = [
    "eh ih", "b ee", "s ee", "d ee", "ee", "eh f", "j ee", "eh ih ch", "ah ih", "j eh ih",
    "k eh ih", "eh l", "eh m", "eh n", "aw oo", "p ee", "k y oo", "ah r", "eh s", "t ee", "y oo",
    "v ee", "d uh b l y oo", "eh k s", "w ah ih", "z ee",
];

/// Word dictionary: lower case word, phonemes in the notation of `code`.
const WORDS: &[(&str, &str)] = &[
    // ICAO alphabet (and common spelling variants)
    ("alpha", "ae l f uh"),
    ("bravo", "b r ah v aw oo"),
    ("charlie", "ch ah r l ee"),
    ("delta", "d eh l t uh"),
    ("echo", "eh k aw oo"),
    ("foxtrot", "f ah k s t r ah t"),
    ("golf", "g ah l f"),
    ("hotel", "h aw oo t eh l"),
    ("india", "ih n d ee uh"),
    ("juliett", "j uu l y eh t"),
    ("juliet", "j uu l y eh t"),
    ("kilo", "k ee l aw oo"),
    ("lima", "l ee m uh"),
    ("mike", "m ah ih k"),
    ("november", "n aw oo v eh m b er"),
    ("oscar", "ah s k er"),
    ("papa", "p ah p uh"),
    ("quebec", "k w eh b eh k"),
    ("romeo", "r aw oo m ee aw oo"),
    ("sierra", "s ee eh r uh"),
    ("tango", "t ae ng g aw oo"),
    ("uniform", "y oo n ih f aw r m"),
    ("victor", "v ih k t er"),
    ("whiskey", "w ih s k ee"),
    ("whisky", "w ih s k ee"),
    ("x-ray", "eh k s r eh ih"),
    ("xray", "eh k s r eh ih"),
    ("yankee", "y ae ng k ee"),
    ("zulu", "z oo l oo"),
    // digits
    ("zero", "z ee r aw oo"),
    ("one", "w uh n"),
    ("two", "t oo"),
    ("three", "th r ee"),
    ("four", "f aw r"),
    ("five", "f ah ih v"),
    ("six", "s ih k s"),
    ("seven", "s eh v eh n"),
    ("eight", "eh ih t"),
    ("nine", "n ah ih n"),
    ("niner", "n ah ih n er"),
    ("seventy", "s eh v eh n t ee"),
    // ham words
    ("cq", "s ee k y oo"),
    ("qth", "k y oo t ee eh ih ch"),
    ("this", "dh ih s"),
    ("is", "ih z"),
    ("over", "aw oo v er"),
    ("roger", "r ah j er"),
    ("thank", "th ae ng k"),
    ("you", "y oo"),
    ("copy", "k ah p ee"),
    ("name", "n eh ih m"),
    ("grid", "g r ih d"),
    ("de", "d ee"),
    ("my", "m ah ih"),
    ("the", "dh uh"),
    ("and", "ae n d"),
    ("here", "h ee r"),
    ("good", "g uu d"),
    ("stroke", "s t r aw oo k"),
];

/// Parse one phoneme code of the hand-written notation.
fn code(s: &str) -> Option<Phoneme> {
    use Phoneme::*;
    Some(match s {
        "ee" => Ee,
        "ih" => Ih,
        "eh" => Eh,
        "ae" => Ae,
        "ah" => Ah,
        "aw" => Aw,
        "uh" => Uh,
        "oo" => Oo,
        "uu" => Uu,
        "er" => Er,
        "p" => P,
        "b" => B,
        "t" => T,
        "d" => D,
        "k" => K,
        "g" => G,
        "f" => F,
        "v" => V,
        "s" => S,
        "z" => Z,
        "sh" => Sh,
        "h" => H,
        "th" => Th,
        "dh" => Dh,
        "m" => M,
        "n" => N,
        "ng" => Ng,
        "l" => L,
        "r" => R,
        "w" => W,
        "y" => Y,
        "ch" => Ch,
        "j" => Jh,
        "|" => Pause,
        _ => return None,
    })
}

fn parse(s: &str) -> Vec<Phoneme> {
    s.split_whitespace().filter_map(code).collect()
}

fn lookup(word: &str) -> Option<&'static str> {
    WORDS.iter().find(|(w, _)| *w == word).map(|(_, c)| *c)
}

/// Phonemes of one lower-case word: dictionary entry, else spelled letter by letter.
fn word_phonemes(word: &str) -> Vec<Phoneme> {
    if let Some(c) = lookup(word) {
        return parse(c);
    }
    let mut out = Vec::new();
    for ch in word.chars() {
        if ch.is_ascii_lowercase() {
            out.extend(parse(LETTERS[(ch as u8 - b'a') as usize]));
        } else if let Some(d) = ch.to_digit(10).filter(|_| ch.is_ascii_digit()) {
            if let Some(c) = lookup(DIGIT_WORDS[d as usize]) {
                out.extend(parse(c));
            }
        }
    }
    out
}

/// Split a lower-case token into dictionary words ("73" is spoken "seventy three").
fn expand(tok: &str) -> Vec<String> {
    if tok == "73" {
        return vec!["seventy".to_string(), "three".to_string()];
    }
    if lookup(tok).is_none() && tok.contains('-') {
        return tok
            .split('-')
            .filter(|s| !s.is_empty())
            .map(String::from)
            .collect();
    }
    vec![tok.to_string()]
}

fn words_for(text: &str) -> Vec<Vec<Phoneme>> {
    let mut out = Vec::new();
    for raw in text.split_whitespace() {
        let tok = raw
            .trim_matches(|c: char| !c.is_alphanumeric())
            .to_lowercase();
        if tok.is_empty() {
            continue;
        }
        for w in expand(&tok) {
            let p = word_phonemes(&w);
            if !p.is_empty() {
                out.push(p);
            }
        }
    }
    out
}

/// Convert text to phonemes. Words are separated by `Phoneme::Pause`. Letters and digits
/// are spoken as their names; unknown words are spelled out.
pub fn phonemes_for(text: &str) -> Vec<Phoneme> {
    let mut out = Vec::new();
    for (i, w) in words_for(text).into_iter().enumerate() {
        if i > 0 {
            out.push(Phoneme::Pause);
        }
        out.extend(w);
    }
    out
}

fn callsign_words(call: &str) -> Vec<&'static str> {
    let mut out = Vec::new();
    for ch in call.chars() {
        let c = ch.to_ascii_lowercase();
        if c.is_ascii_lowercase() {
            out.push(ICAO[(c as u8 - b'a') as usize]);
        } else if c.is_ascii_digit() {
            out.push(DIGIT_WORDS[(c as u8 - b'0') as usize]);
        } else if c == '/' {
            out.push("stroke");
        }
    }
    out
}

/// Standard CQ call with the callsign spelled phonetically, said twice, e.g.
/// `CQ CQ this is WHISKEY ONE ALPHA WHISKEY WHISKEY ONE ALPHA WHISKEY over`.
pub fn cq_phrase(call: &str) -> String {
    let words = callsign_words(call).join(" ").to_uppercase();
    if words.is_empty() {
        "CQ CQ over".to_string()
    } else {
        format!("CQ CQ this is {w} {w} over", w = words)
    }
}

/// Speak a callsign using the ICAO phonetic alphabet (digits by name).
pub fn speak_callsign(call: &str, rate_hz: f64, seed: u64) -> Vec<f32> {
    synth_text(&callsign_words(call).join(" "), rate_hz, seed)
}

/// Estimated duration in seconds of `synth_text(text, ..)`.
pub fn duration_secs(text: &str) -> f64 {
    phonemes_for(text).iter().map(|&p| spec(p).dur).sum()
}

/// Text to speech audio at `rate_hz`: band-limited to 300..3000 Hz, peak 0.8.
pub fn synth_text(text: &str, rate_hz: f64, seed: u64) -> Vec<f32> {
    render_phonemes(&phonemes_for(text), rate_hz, seed)
}

/// Render a phoneme string: synthesis, 300..3000 Hz band limit, peak normalised to 0.8.
pub fn render_phonemes(ph: &[Phoneme], rate_hz: f64, seed: u64) -> Vec<f32> {
    if ph.is_empty() || !(rate_hz >= 4000.0) {
        return Vec::new();
    }
    let raw = render_raw(ph, rate_hz, seed);
    let mut x: Vec<f64> = raw.iter().map(|&v| v as f64).collect();
    band_limit(&mut x, rate_hz);
    let peak = x.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let g = if peak > 0.0 { 0.8 / peak } else { 0.0 };
    x.iter().map(|v| (v * g) as f32).collect()
}

// ---------------------------------------------------------------- phoneme table

/// Acoustic description of one phoneme.
#[derive(Clone, Copy)]
struct Spec {
    /// duration in seconds
    dur: f64,
    /// formant targets F1..F3 in Hz; F1 = 0 means "hold the previous formants"
    f: [f64; 3],
    /// voicing amplitude
    av: f64,
    /// aspiration noise (through the formant cascade) amplitude
    ah: f64,
    /// frication noise band (high-pass, low-pass in Hz) and gain
    fr_lo: f64,
    fr_hi: f64,
    fr_g: f64,
    /// plosive: closure silence for 60 percent, then a decaying burst
    burst: bool,
}

fn base(dur: f64, f: [f64; 3]) -> Spec {
    Spec {
        dur,
        f,
        av: 0.0,
        ah: 0.0,
        fr_lo: 0.0,
        fr_hi: 0.0,
        fr_g: 0.0,
        burst: false,
    }
}

fn vowel(f: [f64; 3]) -> Spec {
    Spec {
        av: 1.0,
        ..base(0.09, f)
    }
}

fn voiced(dur: f64, f: [f64; 3], av: f64) -> Spec {
    Spec { av, ..base(dur, f) }
}

fn fricative(dur: f64, av: f64, lo: f64, hi: f64, g: f64) -> Spec {
    Spec {
        av,
        fr_lo: lo,
        fr_hi: hi,
        fr_g: g,
        ..base(dur, [0.0; 3])
    }
}

fn plosive(f: [f64; 3], av: f64, lo: f64, hi: f64, g: f64) -> Spec {
    Spec {
        av,
        ah: if av > 0.0 { 0.0 } else { 0.25 },
        fr_lo: lo,
        fr_hi: hi,
        fr_g: g,
        burst: true,
        ..base(0.07, f)
    }
}

fn spec(p: Phoneme) -> Spec {
    use Phoneme::*;
    match p {
        // average male vowel formants, Peterson and Barney 1952
        Ee => vowel([270.0, 2290.0, 3010.0]),
        Ih => vowel([390.0, 1990.0, 2550.0]),
        Eh => vowel([530.0, 1840.0, 2480.0]),
        Ae => vowel([660.0, 1720.0, 2410.0]),
        Ah => vowel([730.0, 1090.0, 2440.0]),
        Aw => vowel([570.0, 840.0, 2410.0]),
        Uh => vowel([640.0, 1190.0, 2390.0]),
        Oo => vowel([300.0, 870.0, 2240.0]),
        Uu => vowel([440.0, 1020.0, 2240.0]),
        Er => vowel([490.0, 1350.0, 1690.0]),
        // glides and liquids
        L => voiced(0.075, [360.0, 1300.0, 2400.0], 0.8),
        R => voiced(0.075, [310.0, 1060.0, 1380.0], 0.8),
        W => voiced(0.075, [290.0, 610.0, 2150.0], 0.8),
        Y => voiced(0.075, [270.0, 2200.0, 2950.0], 0.8),
        // nasals: low first formant, weak voicing
        M => voiced(0.075, [250.0, 1200.0, 2200.0], 0.55),
        N => voiced(0.075, [250.0, 1500.0, 2500.0], 0.55),
        Ng => voiced(0.075, [250.0, 1800.0, 2400.0], 0.55),
        // fricatives
        S => fricative(0.09, 0.0, 4000.0, 8000.0, 3.0),
        Sh => fricative(0.09, 0.0, 2000.0, 7000.0, 3.0),
        F => fricative(0.08, 0.0, 1500.0, 8000.0, 1.0),
        Th => fricative(0.08, 0.0, 1800.0, 8000.0, 0.8),
        Z => fricative(0.075, 0.4, 4000.0, 8000.0, 1.5),
        V => fricative(0.07, 0.4, 1500.0, 8000.0, 0.5),
        Dh => fricative(0.065, 0.4, 1800.0, 8000.0, 0.4),
        H => Spec {
            ah: 0.5,
            ..base(0.07, [0.0; 3])
        },
        // plosives: formant locus, closure, burst
        P => plosive([400.0, 1000.0, 2200.0], 0.0, 500.0, 2500.0, 2.0),
        B => plosive([400.0, 1000.0, 2200.0], 0.25, 500.0, 2500.0, 1.2),
        T => plosive([400.0, 1800.0, 2600.0], 0.0, 3000.0, 7500.0, 2.5),
        D => plosive([400.0, 1800.0, 2600.0], 0.25, 3000.0, 7500.0, 1.5),
        K => plosive([400.0, 1500.0, 2300.0], 0.0, 1200.0, 4500.0, 2.5),
        G => plosive([400.0, 1500.0, 2300.0], 0.25, 1200.0, 4500.0, 1.5),
        Ch => Spec {
            dur: 0.09,
            ..plosive([400.0, 1800.0, 2600.0], 0.0, 2000.0, 7000.0, 2.5)
        },
        Jh => Spec {
            dur: 0.09,
            ..plosive([400.0, 1800.0, 2600.0], 0.25, 2000.0, 7000.0, 1.8)
        },
        Pause => base(0.15, [0.0; 3]),
    }
}

// ---------------------------------------------------------------- DSP pieces

/// Klatt-style second-order digital resonator with unity gain at DC.
#[derive(Clone, Copy)]
struct Res {
    a: f64,
    b: f64,
    c: f64,
    y1: f64,
    y2: f64,
}

impl Res {
    fn new() -> Res {
        // pass-through until configured
        Res {
            a: 1.0,
            b: 0.0,
            c: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }
    fn set(&mut self, f: f64, bw: f64, rate: f64) {
        let f = f.min(0.45 * rate);
        let c = -(-TAU * bw / rate).exp();
        let b = 2.0 * (-PI * bw / rate).exp() * (TAU * f / rate).cos();
        self.a = 1.0 - b - c;
        self.b = b;
        self.c = c;
    }
    fn tick(&mut self, x: f64) -> f64 {
        let y = self.a * x + self.b * self.y1 + self.c * self.y2;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// Frication filter: two one-pole high-passes then one one-pole low-pass.
struct Fric {
    ahp: f64,
    alp: f64,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    l: f64,
}

impl Fric {
    fn new() -> Fric {
        Fric {
            ahp: 0.0,
            alp: 0.0,
            x1: 0.0,
            y1: 0.0,
            x2: 0.0,
            y2: 0.0,
            l: 0.0,
        }
    }
    fn set(&mut self, lo: f64, hi: f64, rate: f64) {
        let lo = lo.min(0.4 * rate);
        let hi = hi.min(0.45 * rate);
        self.ahp = (-TAU * lo / rate).exp();
        self.alp = (-TAU * hi / rate).exp();
    }
    fn tick(&mut self, x: f64) -> f64 {
        let y1 = self.ahp * (self.y1 + x - self.x1);
        self.x1 = x;
        self.y1 = y1;
        let y2 = self.ahp * (self.y2 + y1 - self.x2);
        self.x2 = y1;
        self.y2 = y2;
        self.l += (1.0 - self.alp) * (y2 - self.l);
        self.l
    }
}

/// Direct form I biquad (RBJ cookbook).
struct Bq {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    x1: f64,
    x2: f64,
    y1: f64,
    y2: f64,
}

impl Bq {
    fn new(b: [f64; 3], a: [f64; 3]) -> Bq {
        Bq {
            b0: b[0] / a[0],
            b1: b[1] / a[0],
            b2: b[2] / a[0],
            a1: a[1] / a[0],
            a2: a[2] / a[0],
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }
    fn lowpass(fc: f64, q: f64, rate: f64) -> Bq {
        let w = TAU * fc / rate;
        let (s, c) = (w.sin(), w.cos());
        let al = s / (2.0 * q);
        Bq::new(
            [(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0],
            [1.0 + al, -2.0 * c, 1.0 - al],
        )
    }
    fn highpass(fc: f64, q: f64, rate: f64) -> Bq {
        let w = TAU * fc / rate;
        let (s, c) = (w.sin(), w.cos());
        let al = s / (2.0 * q);
        Bq::new(
            [(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0],
            [1.0 + al, -2.0 * c, 1.0 - al],
        )
    }
    fn tick(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// 6th order Butterworth high-pass at 300 Hz, 4th order low-pass at 3000 Hz.
fn band_limit(x: &mut [f64], rate: f64) {
    let mut stages: Vec<Bq> = [0.5176, std::f64::consts::FRAC_1_SQRT_2, 1.9319]
        .iter()
        .map(|&q| Bq::highpass(300.0, q, rate))
        .collect();
    if 3000.0 < 0.45 * rate {
        for &q in &[0.5412, 1.3066] {
            stages.push(Bq::lowpass(3000.0, q, rate));
        }
    }
    for v in x.iter_mut() {
        let mut y = *v;
        for s in stages.iter_mut() {
            y = s.tick(y);
        }
        *v = y;
    }
}

/// Rosenberg-style glottal flow pulse, phase in [0, 1).
fn glottal(phase: f64) -> f64 {
    let (tp, tn) = (0.4, 0.16);
    if phase < tp {
        0.5 * (1.0 - (PI * phase / tp).cos())
    } else if phase < tp + tn {
        ((phase - tp) / tn * PI / 2.0).cos()
    } else {
        0.0
    }
}

/// (voicing, aspiration, frication) targets at time `t` seconds into the phoneme.
fn targets(s: &Spec, t: f64) -> (f64, f64, f64) {
    if s.burst {
        let tc = 0.6 * s.dur;
        if t < tc {
            (s.av, 0.0, 0.0)
        } else {
            let e = (-(t - tc) / 0.010).exp();
            (s.av, s.ah * e, s.fr_g * e)
        }
    } else {
        (s.av, s.ah, s.fr_g)
    }
}

/// Synthesis without band limit or normalisation.
fn render_raw(ph: &[Phoneme], rate: f64, seed: u64) -> Vec<f32> {
    let mut rng = Rng::new(seed);
    let specs: Vec<Spec> = ph.iter().map(|&p| spec(p)).collect();
    let counts: Vec<usize> = specs.iter().map(|s| (s.dur * rate).round() as usize).collect();
    let total: usize = counts.iter().sum();
    let f0_start = 122.0 + 8.0 * rng.uniform(); // 122..130 Hz
    let f0_end = 100.0 + 6.0 * rng.uniform(); // 100..106 Hz
    let k_smooth = 1.0 - (-1.0 / (0.003 * rate)).exp();

    let mut out: Vec<f32> = Vec::with_capacity(total);
    let mut cur_f = [500.0, 1500.0, 2500.0];
    let (mut av_s, mut ah_s, mut fr_s) = (0.0f64, 0.0f64, 0.0f64);
    let (mut phase, mut jit, mut g_prev) = (0.0f64, 1.0f64, 0.0f64);
    let mut res = [Res::new(); 3];
    let mut r4 = Res::new();
    if 3300.0 < 0.45 * rate {
        r4.set(3300.0, 250.0, rate);
    }
    let bws = [60.0, 90.0, 150.0];
    let mut fric = Fric::new();
    let mut pre_x = 0.0f64;
    let mut idx = 0usize;

    for (s, &n) in specs.iter().zip(counts.iter()) {
        let from = cur_f;
        let to = if s.f[0] > 0.0 { s.f } else { from };
        if s.fr_g > 0.0 {
            fric.set(s.fr_lo, s.fr_hi, rate);
        }
        for i in 0..n {
            let t = i as f64 / rate;
            let alpha = ((i as f64) / (0.5 * n as f64)).min(1.0);
            let mut f = [0.0f64; 3];
            for k in 0..3 {
                f[k] = from[k] + (to[k] - from[k]) * alpha;
            }
            if idx % 8 == 0 {
                for k in 0..3 {
                    res[k].set(f[k], bws[k], rate);
                }
            }
            let (av_t, ah_t, fr_t) = targets(s, t);
            av_s += k_smooth * (av_t - av_s);
            ah_s += k_smooth * (ah_t - ah_s);
            fr_s += k_smooth * (fr_t - fr_s);

            let frac = idx as f64 / total as f64;
            let f0 = (f0_start + (f0_end - f0_start) * frac) * jit;
            phase += f0 / rate;
            if phase >= 1.0 {
                phase -= 1.0;
                jit = 1.0 + 0.01 * rng.gaussian();
            }
            let g = glottal(phase);
            let src = (g - g_prev) * (rate / f0) * 0.12;
            g_prev = g;

            let mut y = av_s * src + ah_s * rng.gaussian() + 0.01 * av_s * rng.gaussian();
            for r in res.iter_mut() {
                y = r.tick(y);
            }
            y = r4.tick(y);
            let e = y - 0.7 * pre_x; // pre-emphasis
            pre_x = y;
            let nz = fric.tick(rng.gaussian()) * fr_s;
            out.push((e + nz) as f32);
            idx += 1;
        }
        cur_f = to;
    }

    // short fade in and out so the audio never starts or stops with a click
    let nf = ((0.005 * rate) as usize).min(out.len() / 2);
    for i in 0..nf {
        let w = i as f32 / nf as f32;
        out[i] *= w;
        let l = out.len();
        out[l - 1 - i] *= w;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 16000.0;

    /// Windowed DFT power summed over bins every 10 Hz in [lo, hi].
    fn band_energy(x: &[f32], rate: f64, lo: f64, hi: f64) -> f64 {
        let n = x.len();
        let w: Vec<f64> = (0..n)
            .map(|i| {
                x[i] as f64 * (0.5 - 0.5 * (TAU * i as f64 / (n as f64 - 1.0)).cos())
            })
            .collect();
        let mut total = 0.0;
        let mut f = lo;
        while f <= hi {
            let (mut re, mut im) = (0.0, 0.0);
            for (i, v) in w.iter().enumerate() {
                let a = TAU * f * i as f64 / rate;
                re += v * a.cos();
                im += v * a.sin();
            }
            total += re * re + im * im;
            f += 10.0;
        }
        total
    }

    #[test]
    fn length_matches_estimate() {
        for text in ["cq cq this is whiskey one", "five nine", "73", "roger thank you over"] {
            let y = synth_text(text, RATE, 1);
            let est = duration_secs(text) * RATE;
            let ratio = y.len() as f64 / est;
            assert!((0.8..=1.2).contains(&ratio), "{text}: ratio {ratio}");
        }
    }

    #[test]
    fn peak_is_normalised() {
        let y = synth_text("cq cq this is w one a w over", RATE, 3);
        let peak = y.iter().fold(0.0f32, |m, v| m.max(v.abs()));
        assert!(peak <= 0.8 + 1e-4, "peak {peak}");
        assert!(peak > 0.3, "peak {peak}");
        assert!(y.iter().all(|v| v.is_finite()));
    }

    #[test]
    fn deterministic() {
        let a = synth_text("copy name grid", RATE, 7);
        let b = synth_text("copy name grid", RATE, 7);
        assert_eq!(a, b);
        let c = synth_text("copy name grid", RATE, 8);
        assert_ne!(a, c);
    }

    #[test]
    fn empty_text_is_empty() {
        assert!(synth_text("", RATE, 1).is_empty());
        assert!(synth_text("   ", RATE, 1).is_empty());
        assert!(synth_text("!? ,", RATE, 1).is_empty());
        assert!(phonemes_for("").is_empty());
        assert_eq!(duration_secs(""), 0.0);
    }

    #[test]
    fn ee_has_more_energy_near_f2_than_ah() {
        let ee = render_phonemes(&[Phoneme::Ee; 3], RATE, 5);
        let hi = band_energy(&ee, RATE, 2100.0, 2500.0);
        let lo = band_energy(&ee, RATE, 800.0, 1200.0);
        assert!(hi > lo, "ee: 2300 Hz {hi:e} vs 1000 Hz {lo:e}");

        let ah = render_phonemes(&[Phoneme::Ah; 3], RATE, 5);
        let hi = band_energy(&ah, RATE, 2100.0, 2500.0);
        let lo = band_energy(&ah, RATE, 800.0, 1200.0);
        assert!(lo > hi, "ah: 1000 Hz {lo:e} vs 2300 Hz {hi:e}");
    }

    #[test]
    fn s_sound_is_high_frequency_noise() {
        // the unfiltered render: the 300..3000 Hz band limit removes most of an "s"
        let s = render_raw(&[Phoneme::S, Phoneme::S], RATE, 9);
        let hi = band_energy(&s, RATE, 4000.0, 7500.0);
        let lo = band_energy(&s, RATE, 100.0, 1000.0);
        assert!(hi > lo, "s: above 4 kHz {hi:e} vs below 1 kHz {lo:e}");
    }

    #[test]
    fn band_limited_to_300_3000() {
        let y = synth_text("seventy three over", RATE, 2);
        let low = band_energy(&y, RATE, 10.0, 300.0);
        let mut peak_band = 0.0f64;
        let mut f = 300.0;
        while f < 3000.0 {
            peak_band = peak_band.max(band_energy(&y, RATE, f, f + 300.0));
            f += 300.0;
        }
        let db = 10.0 * (peak_band / low).log10();
        assert!(db >= 10.0, "only {db} dB under the peak band");
    }

    #[test]
    fn seventy_three_phoneme_count() {
        assert!(phonemes_for("73").len() > 8);
    }

    #[test]
    fn every_icao_word_is_recognised() {
        for w in ICAO.iter() {
            let p = phonemes_for(w);
            assert!(!p.is_empty(), "{w}");
            // a dictionary entry, not letter-by-letter spelling
            assert!(p.len() >= 3, "{w}");
            assert!(lookup(w).is_some(), "{w}");
            assert!(!p.contains(&Phoneme::Pause), "{w}");
        }
        // upper case and punctuation are fine
        assert_eq!(phonemes_for("X-RAY,"), phonemes_for("x-ray"));
    }

    #[test]
    fn notation_is_valid() {
        for (w, c) in WORDS.iter() {
            for t in c.split_whitespace() {
                assert!(code(t).is_some(), "{w}: bad code {t}");
            }
        }
        for c in LETTERS.iter() {
            for t in c.split_whitespace() {
                assert!(code(t).is_some(), "letter: bad code {t}");
            }
        }
    }

    #[test]
    fn callsign_and_cq() {
        let y = speak_callsign("W1AW", RATE, 4);
        assert!(!y.is_empty());
        let p = cq_phrase("W1AW");
        assert!(p.starts_with("CQ CQ this is WHISKEY ONE ALPHA WHISKEY"));
        assert!(p.ends_with("over"));
        assert!(cq_phrase("N0X").contains("X-RAY"));
        assert!(!phonemes_for(&p).is_empty());
    }

    #[test]
    fn spelled_and_unknown_words() {
        // unknown word: spelled letter by letter, no pauses inside
        let p = phonemes_for("xyz");
        assert!(p.len() > 6);
        assert!(!p.contains(&Phoneme::Pause));
        // two words get one pause
        let q = phonemes_for("thank you");
        assert_eq!(q.iter().filter(|&&x| x == Phoneme::Pause).count(), 1);
    }
}
