// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Transmit pipeline as pure state machines, in both directions.
//!
//! * [`Transmitter`] is the sender: it turns microphone audio or text into
//!   protocol v2/v3 client messages (TransmitStart, TransmitFrameBatch,
//!   KeyEvents, TransmitStop).
//! * [`RemoteVoice`] is what a listener's bridge does with the SliceItems it
//!   receives for one remote transmission: it renders them to complex
//!   baseband at the listener's sample rate with the matching modulator.
//!
//! Voice travels as 8 kHz mu-law in 20 ms (160 byte) frames.

use std::collections::VecDeque;
use std::f64::consts::PI;

use crate::cplx::C;
use crate::keyer;
use crate::protocol::{ClientMsg, SliceItem, MAX_BATCH_FRAMES, MAX_KEY_EVENTS};
use crate::real::txchain::TxChain;
use crate::slots::{Scheduler, SlotMode};
use crate::tx::ssb::Sideband;
use crate::tx::{am, cw, fm, ft8, psk31, rtty, ssb, sstv, wspr};

/// Wire audio rate.
const WIRE_HZ: f64 = 8000.0;
/// Samples in one 20 ms frame at 8 kHz.
const FRAME_SAMPLES: usize = 160;
/// Receiver jitter buffer.
const JITTER_SECS: f64 = 0.150;
/// CW speed used for text keying.
const CW_WPM: f64 = 20.0;
/// Longest TransmitStart text.
const MAX_TEXT: usize = 255;

/// Transmit mode, with the protocol v2 TransmitStart mode codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxMode {
    Cw,
    Am,
    Usb,
    Lsb,
    Nfm,
    Wfm,
    Ft8,
    Wspr,
    Rtty,
    Psk31,
    Sstv,
}

impl TxMode {
    pub fn code(self) -> u8 {
        match self {
            TxMode::Cw => 0,
            TxMode::Am => 1,
            TxMode::Usb => 2,
            TxMode::Lsb => 3,
            TxMode::Nfm => 4,
            TxMode::Wfm => 5,
            TxMode::Ft8 => 6,
            TxMode::Wspr => 7,
            TxMode::Rtty => 8,
            TxMode::Psk31 => 9,
            TxMode::Sstv => 10,
        }
    }

    fn is_voice(self) -> bool {
        matches!(self, TxMode::Am | TxMode::Usb | TxMode::Lsb | TxMode::Nfm | TxMode::Wfm)
    }
}

pub fn mode_from_code(code: u8) -> Option<TxMode> {
    Some(match code {
        0 => TxMode::Cw,
        1 => TxMode::Am,
        2 => TxMode::Usb,
        3 => TxMode::Lsb,
        4 => TxMode::Nfm,
        5 => TxMode::Wfm,
        6 => TxMode::Ft8,
        7 => TxMode::Wspr,
        8 => TxMode::Rtty,
        9 => TxMode::Psk31,
        10 => TxMode::Sstv,
        _ => return None,
    })
}

// ---------------------------------------------------------------------------
// Private codec fallbacks (G.711 mu-law, 6:1 decimation).

fn mulaw_byte(x: f32) -> u8 {
    let mut s = (x.clamp(-1.0, 1.0) * 32767.0) as i32;
    let sign = if s < 0 {
        s = -s;
        0x80u8
    } else {
        0
    };
    let s = (s.min(32635) + 0x84) as u32;
    let exp = (31 - s.leading_zeros()).saturating_sub(7).min(7);
    let mant = ((s >> (exp + 3)) & 0x0f) as u8;
    !(sign | ((exp as u8) << 4) | mant)
}

fn mulaw_block(x: &[f32]) -> Vec<u8> {
    x.iter().map(|&v| mulaw_byte(v)).collect()
}

fn mulaw_decode(b: &[u8]) -> Vec<f32> {
    b.iter()
        .map(|&u| {
            let u = !u;
            let t = (((u & 0x0f) as i32) << 3) + 0x84;
            let t = t << ((u & 0x70) >> 4);
            let v = if u & 0x80 != 0 { 0x84 - t } else { t - 0x84 };
            v as f32 / 32768.0
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Sender

/// The sending side of one station's transmissions.
pub struct Transmitter {
    mode: TxMode,
    call: String,
    freq_hz: f64,
    power_w: f32,
    chain: Option<TxChain>,
    /// 48 kHz samples not yet decimated (fewer than 6).
    dec_carry: Vec<f32>,
    /// 8 kHz samples not yet in a full frame.
    pcm8: Vec<f32>,
    seq: u32,
    cw_clock_ms: u32,
    wpm: f64,
    sched: Option<Scheduler>,
    #[allow(dead_code)]
    seed: u64,
}

impl Transmitter {
    pub fn new(mode: TxMode, call: &str, freq_hz: f64, power_w: f32, seed: u64) -> Transmitter {
        let sched = match mode {
            TxMode::Ft8 => Some(Scheduler::new(SlotMode::Ft8)),
            TxMode::Wspr => Some(Scheduler::new(SlotMode::Wspr)),
            _ => None,
        };
        Transmitter {
            mode,
            call: call.to_string(),
            freq_hz,
            power_w,
            chain: if mode.is_voice() { TxChain::preset("clean", 48_000.0) } else { None },
            dec_carry: Vec::new(),
            pcm8: Vec::new(),
            seq: 0,
            cw_clock_ms: 0,
            wpm: CW_WPM,
            sched,
            seed,
        }
    }

    /// Speed for typed CW text, clamped to 5..60 WPM.
    pub fn set_wpm(&mut self, wpm: f64) {
        self.wpm = wpm.clamp(5.0, 60.0);
    }

    pub fn mode(&self) -> TxMode {
        self.mode
    }

    pub fn call(&self) -> &str {
        &self.call
    }

    fn start_with(&self, text: &str, freq_hz: f64) -> ClientMsg {
        ClientMsg::TransmitStart {
            mode: self.mode.code(),
            freq_hz,
            power_w: self.power_w,
            text: truncate_utf8(text, MAX_TEXT),
        }
    }

    /// TransmitStart with empty text (voice modes, CW).
    pub fn start_message(&self) -> ClientMsg {
        self.start_with("", self.freq_hz)
    }

    pub fn stop_message(&self) -> ClientMsg {
        ClientMsg::TransmitStop
    }

    /// Voice modes: 48 kHz mono microphone audio in, batched frames out.
    pub fn push_audio(&mut self, audio_48k: &[f32]) -> Vec<ClientMsg> {
        if !self.mode.is_voice() {
            return Vec::new();
        }
        let mut block: Vec<f32> = audio_48k.to_vec();
        if let Some(ch) = self.chain.as_mut() {
            ch.process(&mut block);
        }
        // 6:1 boxcar decimation to 8 kHz.
        self.dec_carry.extend_from_slice(&block);
        let n = self.dec_carry.len() / 6;
        for i in 0..n {
            let s: f32 = self.dec_carry[i * 6..i * 6 + 6].iter().sum::<f32>() / 6.0;
            self.pcm8.push(s);
        }
        self.dec_carry.drain(..n * 6);
        self.frame_pcm8()
    }

    /// Ready-made 8 kHz mono audio (a data mode from an encoder) in, batched
    /// frames out. No voice chain, so tone amplitudes stay as generated; it
    /// travels as USB audio, which puts a tone of `hz` at dial + `hz`.
    pub fn push_pcm8(&mut self, audio_8k: &[f32]) -> Vec<ClientMsg> {
        self.pcm8.extend_from_slice(audio_8k);
        self.frame_pcm8()
    }

    fn frame_pcm8(&mut self) -> Vec<ClientMsg> {
        let mut frames: Vec<(u32, Vec<u8>)> = Vec::new();
        while self.pcm8.len() >= FRAME_SAMPLES {
            let bytes = mulaw_block(&self.pcm8[..FRAME_SAMPLES]);
            self.pcm8.drain(..FRAME_SAMPLES);
            frames.push((self.seq, bytes));
            self.seq = self.seq.wrapping_add(1);
        }
        let mut out = Vec::new();
        let mut it = frames.into_iter().peekable();
        while it.peek().is_some() {
            let chunk: Vec<(u32, Vec<u8>)> =
                it.by_ref().take(MAX_BATCH_FRAMES as usize).collect();
            out.push(ClientMsg::TransmitFrameBatch { frames: chunk });
        }
        out
    }

    /// Text modes. CW yields KeyEvents; FT8/WSPR are queued for the next slot
    /// and released by [`Transmitter::poll`]; RTTY/PSK31/SSTV start at once.
    pub fn push_text(&mut self, text: &str, now_unix: f64) -> Vec<ClientMsg> {
        match self.mode {
            TxMode::Cw => self.cw_events(text),
            TxMode::Ft8 | TxMode::Wspr => {
                if let Some(s) = self.sched.as_mut() {
                    s.queue(text, self.freq_hz);
                }
                self.poll(now_unix)
            }
            TxMode::Rtty | TxMode::Psk31 => vec![self.start_with(text, self.freq_hz)],
            TxMode::Sstv => vec![self.start_with("", self.freq_hz)],
            _ => Vec::new(),
        }
    }

    /// Releases a queued FT8/WSPR message when its slot opens.
    pub fn poll(&mut self, now_unix: f64) -> Vec<ClientMsg> {
        let Some(s) = self.sched.as_mut() else {
            return Vec::new();
        };
        match s.poll(now_unix) {
            Some(tx) => vec![self.start_with(&tx.text, tx.base_hz)],
            None => Vec::new(),
        }
    }

    fn cw_events(&mut self, text: &str) -> Vec<ClientMsg> {
        let runs = keyer::text_to_keying_events(text, self.wpm);
        let mut events: Vec<(u32, bool)> = Vec::new();
        let mut t = self.cw_clock_ms as f64;
        let mut last_on = false;
        for (on, dur) in runs {
            events.push((t.round() as u32, on));
            t += dur * 1000.0;
            last_on = on;
        }
        if last_on {
            events.push((t.round() as u32, false));
        }
        self.cw_clock_ms = t.round() as u32;
        events
            .chunks(MAX_KEY_EVENTS as usize)
            .map(|c| ClientMsg::KeyEvents { events: c.to_vec() })
            .collect()
    }
}

fn truncate_utf8(s: &str, max: usize) -> String {
    if s.len() <= max {
        return s.to_string();
    }
    let mut n = max;
    while !s.is_char_boundary(n) {
        n -= 1;
    }
    s[..n].to_string()
}

// ---------------------------------------------------------------------------
// Receiver

enum Mod {
    Am(am::AmMod),
    Ssb(ssb::SsbMod),
    Fm(fm::FmMod),
    None,
}

/// Internal synthesis rate for a mode. Modulators and encoders run here, never at the
/// listener's multi-MS/s band rate. Wideband FM needs 192 kHz and the voice modulators run
/// at 48 kHz; CW and the text and picture modes are all under 3 kHz wide, so 12 kHz holds
/// them with room to spare (and a 13 s FT8 message encodes in a few milliseconds).
fn synth_rate(mode: TxMode, out_hz: f64) -> f64 {
    let want = match mode {
        TxMode::Wfm => 192_000.0,
        TxMode::Am | TxMode::Usb | TxMode::Lsb | TxMode::Nfm => 48_000.0,
        _ => 12_000.0,
    };
    out_hz.min(want)
}

/// Renders one remote transmission to baseband at the listener's rate.
///
/// The signal is built at a low synthesis rate, then interpolated up to the listener's rate
/// and shifted to its place in the band by a rotating phasor.
pub struct RemoteVoice {
    mode: TxMode,
    freq_hz: f64,
    /// Synthesis rate (at most `out_hz`).
    rate_hz: f64,
    /// The listener's sample rate.
    out_hz: f64,
    centre_hz: f64,
    modu: Mod,
    cw: cw::CwMod,
    /// Baseband at the synthesis rate, waiting to play.
    queue: VecDeque<C>,
    playing: bool,
    last_seq: Option<u32>,
    /// CW key flags, one per synthesis sample.
    keys: VecDeque<bool>,
    key_last_ms: u32,
    key_state: bool,
    started: bool,
    level: f32,
    /// Last synthesis sample of the previous render (start of the next interpolation).
    prev: C,
    /// A synthesis sample already produced but not yet reached by the interpolation.
    ahead: Option<C>,
    /// Position between `prev` and the next synthesis sample, 0..1.
    frac: f64,
    /// Frequency-shift phasor and its step per output sample.
    rot: C,
    step: C,
    /// Ionospheric fading of this path, applied at the synthesis rate.
    fader: Option<crate::fading::Watterson>,
    // Scratch buffers reused by every render.
    syn: Vec<C>,
    flags: Vec<bool>,
    pcm_bb: Vec<C>,
}

fn make_mod(mode: TxMode, rate_hz: f64) -> Mod {
    match mode {
        TxMode::Am => Mod::Am(am::AmMod::new(rate_hz, WIRE_HZ, 0.8, 3000.0)),
        TxMode::Usb => Mod::Ssb(ssb::SsbMod::new(rate_hz, WIRE_HZ, Sideband::Upper)),
        TxMode::Lsb => Mod::Ssb(ssb::SsbMod::new(rate_hz, WIRE_HZ, Sideband::Lower)),
        TxMode::Nfm => Mod::Fm(fm::FmMod::nfm(rate_hz, WIRE_HZ, 2500.0)),
        // Mono voice over wideband FM: the wire audio is 8 kHz either way.
        TxMode::Wfm => Mod::Fm(fm::FmMod::nfm(rate_hz, WIRE_HZ, 5000.0)),
        _ => Mod::None,
    }
}

impl RemoteVoice {
    pub fn new(mode: TxMode, freq_hz: f64, out_rate_hz: f64, centre_hz: f64) -> RemoteVoice {
        let out_hz = out_rate_hz.max(1.0);
        let rate_hz = synth_rate(mode, out_hz);
        RemoteVoice {
            mode,
            freq_hz,
            rate_hz,
            out_hz,
            centre_hz,
            modu: make_mod(mode, rate_hz),
            cw: cw::CwMod::new(rate_hz, 0.0, 5.0),
            queue: VecDeque::new(),
            playing: false,
            last_seq: None,
            keys: VecDeque::new(),
            key_last_ms: 0,
            key_state: false,
            started: false,
            level: -120.0,
            prev: C::ZERO,
            ahead: None,
            frac: 0.0,
            rot: C::ONE,
            step: C::cis(2.0 * PI * (freq_hz - centre_hz) / out_hz),
            fader: None,
            syn: Vec::new(),
            flags: Vec::new(),
            pcm_bb: Vec::new(),
        }
    }

    /// Fading of the path to this listener (`None` for a steady signal). The seed makes
    /// it repeatable per transmitter.
    pub fn set_fading(&mut self, profile: Option<crate::fading::Profile>, seed: u64) {
        self.fader = profile.map(|p| crate::fading::Watterson::new(p, self.rate_hz, seed));
    }

    /// The carrier (dial) frequency of this transmission.
    pub fn freq_hz(&self) -> f64 {
        self.freq_hz
    }

    pub fn mode(&self) -> TxMode {
        self.mode
    }

    /// Follow a change of the listener's sample rate or centre frequency. Queued audio and
    /// keying are kept unless the synthesis rate itself has to change.
    pub fn retune(&mut self, out_rate_hz: f64, centre_hz: f64) {
        let out_hz = out_rate_hz.max(1.0);
        if synth_rate(self.mode, out_hz) != self.rate_hz {
            let (started, mode, freq) = (self.started, self.mode, self.freq_hz);
            *self = RemoteVoice::new(mode, freq, out_hz, centre_hz);
            self.started = started;
            return;
        }
        self.out_hz = out_hz;
        self.centre_hz = centre_hz;
        self.step = C::cis(2.0 * PI * (self.freq_hz - centre_hz) / out_hz);
    }

    fn max_queue(&self) -> usize {
        (self.rate_hz * 10.0) as usize
    }

    fn push_audio_frame(&mut self, bytes: &[u8]) {
        let pcm = mulaw_decode(bytes);
        self.pcm_bb.clear();
        match &mut self.modu {
            Mod::Am(m) => m.process(&pcm, &mut self.pcm_bb),
            Mod::Ssb(m) => m.process(&pcm, &mut self.pcm_bb),
            Mod::Fm(m) => m.process_mono(&pcm, &mut self.pcm_bb),
            Mod::None => return,
        }
        // Live voice must stay close to real time: when the sender's clock runs ahead and
        // more than a second is waiting, skip to a short backlog instead of lagging for good.
        let cap = self.rate_hz as usize;
        if self.queue.len() > cap {
            let keep = (JITTER_SECS * 2.0 * self.rate_hz) as usize;
            let drop = self.queue.len() - keep;
            self.queue.drain(..drop);
        }
        self.queue.extend(self.pcm_bb.iter().copied());
    }

    fn push_text(&mut self, text: &str) {
        let fs = self.rate_hz;
        let mut bb: Vec<C> = Vec::new();
        match self.mode {
            TxMode::Ft8 => {
                if let Ok(v) = ft8::encode_to_baseband(text, 0.0, fs) {
                    bb = v;
                }
            }
            TxMode::Wspr => {
                let p: Vec<&str> = text.split_whitespace().collect();
                if p.len() == 3 {
                    if let Ok(dbm) = p[2].parse::<u8>() {
                        if let Ok(v) = wspr::encode_to_baseband(p[0], p[1], dbm, 0.0, fs) {
                            bb = v;
                        }
                    }
                }
            }
            TxMode::Rtty => {
                rtty::RttyMod::new(fs, 45.45, 170.0, 0.0).modulate_text(text, &mut bb);
            }
            TxMode::Psk31 => {
                psk31::Psk31Mod::new(fs, 0.0, false).modulate_text(text, &mut bb);
            }
            TxMode::Sstv => {
                let tones = sstv::encode_tones(&sstv::test_pattern(), sstv::SstvMode::MartinM1);
                sstv::synthesize(&tones, fs, 0.0, &mut bb);
            }
            TxMode::Cw => {
                let flags = cw::keying_from_text(text, CW_WPM, fs);
                self.keys.extend(flags);
                return;
            }
            _ => {}
        }
        if self.queue.len() + bb.len() <= self.max_queue().max(bb.len()) {
            self.queue.extend(bb);
        }
        self.playing = true;
    }

    fn push_keys(&mut self, events: &[(u32, bool)]) {
        for &(ms, on) in events {
            let gap_ms = ms.saturating_sub(self.key_last_ms);
            let n = (gap_ms as f64 * self.rate_hz / 1000.0).round() as usize;
            if n > 0 && self.keys.len() + n <= self.max_queue() {
                self.keys.extend(std::iter::repeat(self.key_state).take(n));
            }
            self.key_last_ms = self.key_last_ms.max(ms);
            self.key_state = on;
        }
    }

    pub fn feed(&mut self, item: &SliceItem) {
        match item {
            SliceItem::TxStart { mode, freq_hz, .. } => {
                if let Some(m) = mode_from_code(*mode) {
                    *self = RemoteVoice::new(m, *freq_hz, self.out_hz, self.centre_hz);
                }
                self.started = true;
            }
            SliceItem::TxStop { .. } => {
                self.started = false;
                self.key_state = false;
                // Play out a tail shorter than the jitter buffer instead of holding it.
                if !self.queue.is_empty() {
                    self.playing = true;
                }
            }
            SliceItem::Audio { seq, samples, .. } => {
                if !self.mode.is_voice() {
                    return;
                }
                if let Some(l) = self.last_seq {
                    if (*seq).wrapping_sub(l) > u32::MAX / 2 || *seq == l {
                        return; // late or duplicate
                    }
                }
                self.last_seq = Some(*seq);
                self.started = true;
                self.push_audio_frame(samples);
                if !self.playing && self.queue.len() as f64 >= JITTER_SECS * self.rate_hz {
                    self.playing = true;
                }
            }
            SliceItem::Key { events, .. } => {
                self.started = true;
                self.push_keys(events);
            }
            SliceItem::Text { text, .. } => {
                self.started = true;
                self.push_text(text);
            }
        }
    }

    /// Fill `self.syn[1..=need]` with the next `need` synthesis-rate samples; `syn[0]` is
    /// the sample carried over from the previous render. Returns false when all are silent.
    fn synthesise(&mut self, need: usize) -> bool {
        self.syn.clear();
        self.syn.push(self.prev);
        let mut any = self.prev.norm_sqr() > 0.0;
        let mut need = need;
        if let Some(c) = self.ahead.take() {
            any = any || c.norm_sqr() > 0.0;
            self.syn.push(c);
            need = need.saturating_sub(1);
        }
        let first_new = self.syn.len();
        if self.mode == TxMode::Cw {
            self.flags.clear();
            for _ in 0..need {
                self.flags.push(self.keys.pop_front().unwrap_or(false));
            }
            self.cw.process_keys(&self.flags, &mut self.syn);
            any = any || self.syn.iter().any(|c| c.norm_sqr() > 0.0);
        } else {
            if self.playing && self.queue.is_empty() {
                self.playing = false; // underrun: wait for the jitter buffer to refill
            }
            for _ in 0..need {
                let c = if self.playing {
                    match self.queue.pop_front() {
                        Some(c) => c,
                        None => {
                            self.playing = false;
                            C::ZERO
                        }
                    }
                } else {
                    C::ZERO
                };
                any = any || c.re != 0.0 || c.im != 0.0;
                self.syn.push(c);
            }
        }
        if let Some(f) = self.fader.as_mut() {
            for c in self.syn[first_new..].iter_mut() {
                *c = f.process(*c);
            }
        }
        any
    }

    /// Append `n` baseband samples at the listener's rate.
    pub fn render(&mut self, out: &mut Vec<C>, n: usize) {
        if n == 0 {
            return;
        }
        let ratio = self.rate_hz / self.out_hz;
        // Highest synthesis index any output sample interpolates towards.
        let need = (self.frac + (n - 1) as f64 * ratio).floor() as usize + 1;
        let any = self.synthesise(need);
        out.reserve(n);
        let mut e = 0.0f64;
        if any {
            let (mut rot, step) = (self.rot, self.step);
            let mut pos = self.frac;
            for _ in 0..n {
                let i = pos as usize;
                let t = pos - i as f64;
                let (a, b) = (self.syn[i], self.syn[i + 1]);
                let c = C::new(a.re + (b.re - a.re) * t, a.im + (b.im - a.im) * t) * rot;
                rot = rot * step;
                e += c.norm_sqr();
                out.push(c);
                pos += ratio;
            }
            // Keep the phasor on the unit circle.
            let m = rot.norm_sqr().sqrt();
            self.rot = if m > 0.0 { rot * (1.0 / m) } else { C::ONE };
        } else {
            out.resize(out.len() + n, C::ZERO);
            // Advance the phasor so the phase stays continuous across silent blocks.
            let w = 2.0 * PI * (self.freq_hz - self.centre_hz) / self.out_hz * n as f64;
            self.rot = self.rot * C::cis(w % (2.0 * PI));
        }
        let end = self.frac + n as f64 * ratio;
        let used = end.floor() as usize;
        self.prev = self.syn[used];
        self.ahead = if used < need { Some(self.syn[need]) } else { None };
        self.frac = end - used as f64;
        let p = e / n as f64;
        self.level = if p > 1e-12 { (10.0 * p.log10()) as f32 } else { -120.0 };
    }

    /// The transmitter has started and has not said stop.
    pub fn is_started(&self) -> bool {
        self.started
    }

    /// Audio or keying is still queued to play.
    pub fn has_pending(&self) -> bool {
        (self.playing && !self.queue.is_empty()) || !self.keys.is_empty()
    }

    pub fn is_active(&self) -> bool {
        self.started || self.playing || !self.queue.is_empty() || !self.keys.is_empty()
    }

    pub fn level_dbfs(&self) -> f32 {
        self.level
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// TxStart plus `secs` of a 1 kHz tone as wire audio frames.
    fn feed_tone(v: &mut RemoteVoice, mode: TxMode, freq_hz: f64, secs: f64) {
        v.feed(&SliceItem::TxStart { tx_id: 1, call: "T".into(), mode: mode.code(), freq_hz, power_w: 100.0, lat_e4: 0, lon_e4: 0 });
        let mut tx = Transmitter::new(mode, "T", freq_hz, 100.0, 1);
        let mut seq = 0u32;
        for m in tx.push_audio(&tone48(secs, 1000.0)) {
            for item in slice_items_of(&m, &mut seq) {
                v.feed(&item);
            }
        }
    }

    fn slice_items_of(m: &ClientMsg, seq: &mut u32) -> Vec<SliceItem> {
        match m {
            ClientMsg::TransmitFrameBatch { frames } => frames.iter().map(|(s, b)| SliceItem::Audio { tx_id: 1, seq: *s, samples: b.clone() }).collect(),
            ClientMsg::TransmitAudio { samples, seq: n } => {
                *seq = *n;
                vec![SliceItem::Audio { tx_id: 1, seq: *n, samples: samples.clone() }]
            }
            _ => Vec::new(),
        }
    }

    /// Power at `hz` in a block of baseband at `rate` (single-bin DFT, relative units).
    fn power_at(bb: &[C], rate: f64, hz: f64) -> f64 {
        let mut acc = C::ZERO;
        for (i, c) in bb.iter().enumerate() {
            acc += *c * C::cis(-2.0 * PI * hz * i as f64 / rate);
        }
        acc.norm_sqr() / (bb.len() as f64 * bb.len() as f64)
    }

    #[test]
    fn render_cost_does_not_scale_with_band_rate() {
        let rate = 2_048_000.0;
        let mut v = RemoteVoice::new(TxMode::Usb, 7_100_000.0, rate, 7_000_000.0);
        feed_tone(&mut v, TxMode::Usb, 7_100_000.0, 1.0);
        let t = std::time::Instant::now();
        let mut out = Vec::new();
        for _ in 0..40 {
            out.clear();
            v.render(&mut out, 51_200);
        }
        assert!(t.elapsed().as_secs_f64() < 0.5, "took {:?}", t.elapsed());
    }

    #[test]
    fn tone_lands_at_the_right_offset() {
        // USB dial 7.100 MHz, 1 kHz tone, view centred 7.000 MHz: energy at +101 kHz.
        let rate = 2_048_000.0;
        let mut v = RemoteVoice::new(TxMode::Usb, 7_100_000.0, rate, 7_000_000.0);
        feed_tone(&mut v, TxMode::Usb, 7_100_000.0, 1.0);
        let mut out = Vec::new();
        v.render(&mut out, (0.4 * rate) as usize); // let the jitter buffer and filters settle
        out.clear();
        v.render(&mut out, (0.2 * rate) as usize);
        let want = power_at(&out, rate, 101_000.0);
        let image = power_at(&out, rate, 99_000.0);
        let far = power_at(&out, rate, 150_000.0);
        assert!(want > 1e-4, "tone power {want}");
        assert!(want > image * 1000.0, "sideband image {image} vs {want}");
        assert!(want > far * 1000.0, "far-off energy {far} vs {want}");
    }

    #[test]
    fn retune_keeps_state() {
        let mut v = RemoteVoice::new(TxMode::Usb, 7_100_000.0, 2_048_000.0, 7_000_000.0);
        feed_tone(&mut v, TxMode::Usb, 7_100_000.0, 0.5);
        v.retune(2_048_000.0, 7_050_000.0);
        assert!(v.is_active());
        let mut out = Vec::new();
        v.render(&mut out, 409_600);
        out.clear();
        v.render(&mut out, 409_600);
        assert!(power_at(&out, 2_048_000.0, 51_000.0) > 1e-4);
    }

    #[test]
    fn no_sample_is_lost_between_renders() {
        // A CW mark of 100 ms must give 100 ms of carrier at the output rate (25 000 samples),
        // however the renders are sliced.
        let rate = 250_000.0;
        let mut v = RemoteVoice::new(TxMode::Cw, 7_030_000.0, rate, 7_030_000.0);
        v.feed(&SliceItem::TxStart { tx_id: 1, call: "T".into(), mode: TxMode::Cw.code(), freq_hz: 7_030_000.0, power_w: 5.0, lat_e4: 0, lon_e4: 0 });
        v.feed(&SliceItem::Key { tx_id: 1, events: vec![(0, true), (100, false), (200, false)] });
        let mut out = Vec::new();
        for n in [7usize, 1001, 13, 40_000, 3, 20_000] {
            v.render(&mut out, n);
        }
        let on = out.iter().filter(|c| c.norm_sqr() > 0.25).count() as f64;
        assert!((on - 25_000.0).abs() < 400.0, "carrier samples {on}");
    }

    fn tone48(secs: f64, hz: f64) -> Vec<f32> {
        (0..(48_000.0 * secs) as usize)
            .map(|i| (0.5 * (2.0 * PI * hz * i as f64 / 48_000.0).sin()) as f32)
            .collect()
    }

    fn frames_of(msgs: &[ClientMsg]) -> Vec<(u32, Vec<u8>)> {
        let mut v = Vec::new();
        for m in msgs {
            if let ClientMsg::TransmitFrameBatch { frames } = m {
                v.extend(frames.iter().cloned());
            }
        }
        v
    }

    #[test]
    fn mode_codes_round_trip() {
        for c in 0..=10u8 {
            assert_eq!(mode_from_code(c).unwrap().code(), c);
        }
        assert!(mode_from_code(11).is_none());
        assert_eq!(TxMode::Ft8.code(), 6);
        assert_eq!(TxMode::Sstv.code(), 10);
    }

    #[test]
    fn push_audio_frames_and_batches() {
        let mut t = Transmitter::new(TxMode::Usb, "K1ABC", 14_200_000.0, 100.0, 1);
        let msgs = t.push_audio(&tone48(1.0, 1000.0));
        let frames = frames_of(&msgs);
        assert_eq!(frames.len(), 50);
        for (i, (seq, b)) in frames.iter().enumerate() {
            assert_eq!(*seq as usize, i);
            assert_eq!(b.len(), 160);
        }
        for m in &msgs {
            if let ClientMsg::TransmitFrameBatch { frames } = m {
                assert!(frames.len() <= 8);
            }
        }
        assert_eq!(msgs.len(), 7);
    }

    #[test]
    fn start_message_fields() {
        let t = Transmitter::new(TxMode::Lsb, "K1ABC", 7_150_000.0, 50.0, 1);
        match t.start_message() {
            ClientMsg::TransmitStart { mode, freq_hz, power_w, text } => {
                assert_eq!(mode, 3);
                assert_eq!(freq_hz, 7_150_000.0);
                assert_eq!(power_w, 50.0);
                assert!(text.is_empty());
            }
            _ => panic!("not a TransmitStart"),
        }
        assert_eq!(t.stop_message(), ClientMsg::TransmitStop);
    }

    #[test]
    fn cw_text_e() {
        let mut t = Transmitter::new(TxMode::Cw, "K1ABC", 7_030_000.0, 5.0, 1);
        let m = t.push_text("E", 0.0);
        assert_eq!(m.len(), 1);
        match &m[0] {
            ClientMsg::KeyEvents { events } => {
                assert_eq!(events.len(), 2);
                assert_eq!(events[0], (0, true));
                assert_eq!(events[1], (60, false));
            }
            _ => panic!("not KeyEvents"),
        }
    }

    #[test]
    fn ft8_waits_for_slot_and_fires_once() {
        let mut t = Transmitter::new(TxMode::Ft8, "K1ABC", 1500.0, 10.0, 1);
        // Slot starts at 15 s multiples; window opens at +0.5 s.
        let base = 1_700_000_010.0 - (1_700_000_010.0f64 % 15.0);
        assert!(t.push_text("CQ K1ABC FN42", base + 5.0).is_empty());
        assert!(t.poll(base + 14.0).is_empty());
        assert!(t.poll(base + 15.2).is_empty()); // before +0.5 s
        let m = t.poll(base + 15.6);
        assert_eq!(m.len(), 1);
        match &m[0] {
            ClientMsg::TransmitStart { mode, text, .. } => {
                assert_eq!(*mode, 6);
                assert_eq!(text, "CQ K1ABC FN42");
            }
            _ => panic!(),
        }
        assert!(t.poll(base + 15.7).is_empty());
    }

    fn envelope_1k(bb: &[C], rate: f64) -> (f64, f64) {
        let env: Vec<f64> = bb.iter().map(|c| c.norm_sqr().sqrt()).collect();
        let mean = env.iter().sum::<f64>() / env.len() as f64;
        let (mut s, mut c) = (0.0, 0.0);
        for (i, e) in env.iter().enumerate() {
            let w = 2.0 * PI * 1000.0 * i as f64 / rate;
            s += (e - mean) * w.sin();
            c += (e - mean) * w.cos();
        }
        let amp = 2.0 * (s * s + c * c).sqrt() / env.len() as f64;
        (amp, mean)
    }

    #[test]
    fn remote_am_round_trip() {
        let rate = 48_000.0;
        let mut tx = Transmitter::new(TxMode::Am, "K1ABC", 7_100_000.0, 100.0, 1);
        let msgs = tx.push_audio(&tone48(1.0, 1000.0));
        let mut rv = RemoteVoice::new(TxMode::Am, 7_100_000.0, rate, 7_100_000.0);
        for (id, (seq, bytes)) in frames_of(&msgs).into_iter().enumerate() {
            let _ = id;
            rv.feed(&SliceItem::Audio { tx_id: 1, seq, samples: bytes });
        }
        assert!(rv.is_active());
        let mut out = Vec::new();
        rv.render(&mut out, 24_000);
        // Skip the first 0.1 s of filter settling.
        let (amp, mean) = envelope_1k(&out[4800..], rate);
        assert!(mean > 0.1, "mean {mean}");
        assert!(amp > 0.2 * mean, "modulation {amp} vs carrier {mean}");
        assert!(rv.level_dbfs() > -60.0);
    }

    #[test]
    fn remote_cw_on_off() {
        let rate = 8000.0;
        let mut rv = RemoteVoice::new(TxMode::Cw, 7_030_000.0, rate, 7_030_000.0);
        rv.feed(&SliceItem::Key { tx_id: 1, events: vec![(100, true), (200, false), (300, false)] });
        let mut out = Vec::new();
        rv.render(&mut out, 2400);
        let amp = |a: usize, b: usize| {
            out[a..b].iter().map(|c| c.norm_sqr().sqrt()).sum::<f64>() / (b - a) as f64
        };
        assert!(amp(0, 600) < 0.01, "before on");
        assert!(amp(1000, 1500) > 0.9, "key down");
        assert!(amp(2000, 2400) < 0.01, "key up");
    }

    #[test]
    fn underrun_is_silence() {
        let mut rv = RemoteVoice::new(TxMode::Usb, 14_200_000.0, 48_000.0, 14_200_000.0);
        let mut out = Vec::new();
        rv.render(&mut out, 1000);
        assert_eq!(out.len(), 1000);
        assert!(out.iter().all(|c| c.norm_sqr() == 0.0));
        // One short frame then starve.
        rv.feed(&SliceItem::Audio { tx_id: 1, seq: 0, samples: vec![0xff; 160] });
        rv.render(&mut out, 5000);
        assert_eq!(out.len(), 6000);
    }
}
