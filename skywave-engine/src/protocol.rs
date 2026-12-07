// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Our own binary message format between the bridge (client) and the server.
//!
//! Layout of every message: one tag byte, then the payload. All numbers are
//! big-endian; f32/f64 are sent as their IEEE 754 bit patterns. A string is a
//! u16 byte length followed by UTF-8 bytes (at most 255 bytes).
//!
//! Client tags: 1 Hello, 2 SetPosition, 3 Tune.
//! Server tags: 1 Welcome, 2 BandState.
//! Modulation tags inside a link: 0 Carrier, 1 Am, 2 Cw.
//!
//! Version 2 additions (new tags, version 1 messages are unchanged; a server
//! sends these only to clients that announced version 2 with HelloV2):
//! Client tags: 16 HelloV2, 17 Chat, 18 TransmitStart, 19 TransmitAudio,
//! 20 TransmitStop, 21 ReportSpot, 22 Ping.
//! Server tags: 16 ChatBroadcast, 17 Transmitters, 18 AudioFrame, 19 Spot,
//! 20 Pong, 21 Notice, 22 Players.

use crate::link::Link;
use crate::stations::Modulation;

/// Version of this wire format.
pub const PROTOCOL_VERSION: u16 = 1;
/// Highest version of this wire format that this code speaks.
pub const PROTOCOL_VERSION_MAX: u16 = 3;

/// Longest string, in bytes, that goes on the wire.
const MAX_STR: usize = 255;
/// Most links accepted in one BandState.
const MAX_LINKS: u32 = 4096;
/// Longest chat text, in bytes.
pub const MAX_CHAT: usize = 200;
/// Longest audio payload (one message), in bytes.
pub const MAX_AUDIO: usize = 2048;
/// Most entries in one Transmitters message.
pub const MAX_TRANSMITTERS: u16 = 256;
/// Longest encoded report inside a Spot message, in bytes.
pub const MAX_REPORT: usize = 1024;
/// Most slices in one Subscribe (version 3).
pub const MAX_SUB_SLICES: u16 = 64;
/// Most slices in one SubscribeSummary.
pub const MAX_SUMMARY_SLICES: u16 = 128;
/// Most frames in one TransmitFrameBatch.
pub const MAX_BATCH_FRAMES: u16 = 8;
/// Longest audio frame inside a batch or SliceItem, in bytes.
pub const MAX_FRAME: usize = 512;
/// Most key events in one KeyEvents message or Key item.
pub const MAX_KEY_EVENTS: u16 = 64;
/// Longest SkyState snapshot, in bytes.
pub const MAX_SKY_STATE: usize = 1024;
/// Most items in one SliceBatch.
pub const MAX_SLICE_ITEMS: u16 = 64;
/// Most entries in one SummaryBatch.
pub const MAX_SUMMARY_ITEMS: u16 = 256;

/// Transmit mode codes: 0 CW, 1 AM, 2 USB, 3 LSB, 4 NFM, 5 WFM, 6 FT8,
/// 7 WSPR, 8 RTTY, 9 PSK31, 10 SSTV.
pub const MODE_CW: u8 = 0;
pub const MODE_AM: u8 = 1;
pub const MODE_USB: u8 = 2;
pub const MODE_LSB: u8 = 3;
pub const MODE_NFM: u8 = 4;
pub const MODE_WFM: u8 = 5;
pub const MODE_FT8: u8 = 6;
pub const MODE_WSPR: u8 = 7;
pub const MODE_RTTY: u8 = 8;
pub const MODE_PSK31: u8 = 9;
pub const MODE_SSTV: u8 = 10;

/// Notice codes: 1 rate_limited, 2 banned, 3 not_allowed, 4 server_full,
/// 5 bad_message.
pub const NOTICE_RATE_LIMITED: u16 = 1;
pub const NOTICE_BANNED: u16 = 2;
pub const NOTICE_NOT_ALLOWED: u16 = 3;
pub const NOTICE_SERVER_FULL: u16 = 4;
pub const NOTICE_BAD_MESSAGE: u16 = 5;

/// One player who is transmitting, as a listener hears them.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveTx {
    pub id: u32,
    pub call: String,
    pub mode: u8,
    pub freq_hz: f64,
    pub rx_power_dbw: f32,
    pub text: String,
}

/// One item inside a SliceBatch (version 3). Wire tags 0..=4.
#[derive(Clone, Debug, PartialEq)]
pub enum SliceItem {
    Audio {
        tx_id: u32,
        seq: u32,
        samples: Vec<u8>,
    },
    Key {
        tx_id: u32,
        events: Vec<(u32, bool)>,
    },
    Text {
        tx_id: u32,
        text: String,
    },
    TxStart {
        tx_id: u32,
        call: String,
        mode: u8,
        freq_hz: f64,
        power_w: f32,
        lat_e4: i32,
        lon_e4: i32,
    },
    TxStop {
        tx_id: u32,
    },
}

/// Messages sent from the bridge to the server.
#[derive(Clone, Debug, PartialEq)]
pub enum ClientMsg {
    Hello { version: u16, callsign: String },
    SetPosition { lat_deg: f64, lon_deg: f64 },
    Tune { center_hz: f64, rate_hz: f64 },
    /// Version 2 hello. Token is at most 255 bytes.
    HelloV2 {
        version: u16,
        callsign: String,
        token: String,
    },
    /// Chat text, at most 200 bytes.
    Chat { channel: u8, text: String },
    /// Start transmitting. Text is at most 255 bytes, empty for voice modes.
    TransmitStart {
        mode: u8,
        freq_hz: f64,
        power_w: f32,
        text: String,
    },
    /// 8 kHz mu-law audio, at most 2048 bytes.
    TransmitAudio { seq: u32, samples: Vec<u8> },
    TransmitStop,
    /// A player's decode of someone else.
    ReportSpot {
        tx_call: String,
        snr_db: f32,
        freq_hz: f64,
        mode: u8,
    },
    Ping { nonce: u32 },
    /// Version 3. Replaces the subscription set. Slice = floor(freq_hz / 50_000).
    /// At most 64 entries.
    Subscribe { slices: Vec<u16> },
    /// Version 3. Summaries only. At most 128 entries.
    SubscribeSummary { slices: Vec<u16> },
    /// Version 3. Up to 8 frames of at most 512 bytes each.
    TransmitFrameBatch { frames: Vec<(u32, Vec<u8>)> },
    /// Version 3. CW keying (ms since tx start, on). At most 64.
    KeyEvents { events: Vec<(u32, bool)> },
    /// Version 3.
    SkyAck { unix_secs: u32 },
}

/// Messages sent from the server to the bridge.
#[derive(Clone, Debug, PartialEq)]
pub enum ServerMsg {
    Welcome { version: u16, station_count: u32 },
    BandState { sim_utc_hours: f64, links: Vec<Link> },
    ChatBroadcast {
        channel: u8,
        from: String,
        text: String,
        utc_secs: u32,
    },
    /// At most 256 entries.
    Transmitters { list: Vec<ActiveTx> },
    AudioFrame {
        tx_id: u32,
        seq: u32,
        samples: Vec<u8>,
    },
    /// An encoded `reports::Report`.
    Spot { report: Vec<u8> },
    Pong { nonce: u32 },
    Notice { code: u16, text: String },
    Players { count: u32 },
    /// Version 3. Opaque `sky_state` snapshot, at most 1024 bytes.
    SkyState { bytes: Vec<u8> },
    /// Version 3. At most 64 items.
    SliceBatch { slice: u16, items: Vec<SliceItem> },
    /// Version 3.
    Summary {
        slice: u16,
        active_tx: u16,
        peak_dbfs: i8,
    },
    /// Version 3. Items are (slice, active_tx, peak_dbfs), at most 256.
    SummaryBatch { items: Vec<(u16, u16, i8)> },
    /// Version 3. Frames dropped for back-pressure.
    Dropped { slice: u16, count: u16 },
    /// Version 3. Ticket to open `path` (a wss path, no query) as a slice socket:
    /// `path?ticket=<ticket>`. `role` 0 listen, 1 transmit. `expiry` is unix seconds.
    SliceTicket {
        slice: u16,
        role: u8,
        expiry: u32,
        ticket: String,
        path: String,
    },
}

/// Why a buffer could not be turned into a message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// The buffer ended before the message did.
    Truncated,
    /// A tag byte that no message or modulation uses.
    UnknownTag(u8),
    /// A string was not valid UTF-8.
    BadUtf8,
    /// A string or list is longer than allowed.
    TooLong,
    /// Bytes remain after the message ended.
    TrailingBytes,
}

// ---------- private byte helpers ----------

struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    fn new(tag: u8) -> Self {
        Writer { buf: vec![tag] }
    }
    fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    fn u16(&mut self, v: u16) {
        self.buf.extend_from_slice(&v.to_be_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_be_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_be_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }
    fn f64(&mut self, v: f64) {
        self.u64(v.to_bits());
    }
    fn str(&mut self, s: &str) {
        self.str_max(s, MAX_STR);
    }
    fn str_max(&mut self, s: &str, max: usize) {
        let mut end = s.len().min(max);
        while !s.is_char_boundary(end) {
            end -= 1;
        }
        self.u16(end as u16);
        self.buf.extend_from_slice(&s.as_bytes()[..end]);
    }
    fn bytes_max(&mut self, b: &[u8], max: usize) {
        let n = b.len().min(max);
        self.u16(n as u16);
        self.buf.extend_from_slice(&b[..n]);
    }
    fn i8(&mut self, v: i8) {
        self.buf.push(v as u8);
    }
    fn i32(&mut self, v: i32) {
        self.buf.extend_from_slice(&v.to_be_bytes());
    }
    fn slices(&mut self, s: &[u16], max: u16) {
        let n = s.len().min(max as usize);
        self.u16(n as u16);
        for x in &s[..n] {
            self.u16(*x);
        }
    }
    fn key_events(&mut self, e: &[(u32, bool)]) {
        let n = e.len().min(MAX_KEY_EVENTS as usize);
        self.u16(n as u16);
        for (ms, on) in &e[..n] {
            self.u32(*ms);
            self.u8(*on as u8);
        }
    }
    fn slice_item(&mut self, it: &SliceItem) {
        match it {
            SliceItem::Audio {
                tx_id,
                seq,
                samples,
            } => {
                self.u8(0);
                self.u32(*tx_id);
                self.u32(*seq);
                self.bytes_max(samples, MAX_FRAME);
            }
            SliceItem::Key { tx_id, events } => {
                self.u8(1);
                self.u32(*tx_id);
                self.key_events(events);
            }
            SliceItem::Text { tx_id, text } => {
                self.u8(2);
                self.u32(*tx_id);
                self.str(text);
            }
            SliceItem::TxStart {
                tx_id,
                call,
                mode,
                freq_hz,
                power_w,
                lat_e4,
                lon_e4,
            } => {
                self.u8(3);
                self.u32(*tx_id);
                self.str(call);
                self.u8(*mode);
                self.f64(*freq_hz);
                self.f32(*power_w);
                self.i32(*lat_e4);
                self.i32(*lon_e4);
            }
            SliceItem::TxStop { tx_id } => {
                self.u8(4);
                self.u32(*tx_id);
            }
        }
    }
    fn active_tx(&mut self, t: &ActiveTx) {
        self.u32(t.id);
        self.str(&t.call);
        self.u8(t.mode);
        self.f64(t.freq_hz);
        self.f32(t.rx_power_dbw);
        self.str(&t.text);
    }
    fn modulation(&mut self, m: &Modulation) {
        match m {
            Modulation::Carrier => self.u8(0),
            Modulation::Am { tone_hz, depth } => {
                self.u8(1);
                self.f64(*tone_hz);
                self.f64(*depth);
            }
            Modulation::Cw { text, wpm } => {
                self.u8(2);
                self.str(text);
                self.f64(*wpm);
            }
        }
    }
    fn link(&mut self, l: &Link) {
        self.u32(l.station_id);
        self.str(&l.name);
        self.f64(l.freq_hz);
        self.f32(l.rx_power_dbw);
        self.u64(l.fade_seed);
        self.modulation(&l.modulation);
    }
}

struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Reader { buf, pos: 0 }
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8], DecodeError> {
        let end = self.pos.checked_add(n).ok_or(DecodeError::Truncated)?;
        if end > self.buf.len() {
            return Err(DecodeError::Truncated);
        }
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    fn u8(&mut self) -> Result<u8, DecodeError> {
        Ok(self.take(1)?[0])
    }
    fn u16(&mut self) -> Result<u16, DecodeError> {
        let b = self.take(2)?;
        Ok(u16::from_be_bytes([b[0], b[1]]))
    }
    fn u32(&mut self) -> Result<u32, DecodeError> {
        let b = self.take(4)?;
        Ok(u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn u64(&mut self) -> Result<u64, DecodeError> {
        let b = self.take(8)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(b);
        Ok(u64::from_be_bytes(a))
    }
    fn f32(&mut self) -> Result<f32, DecodeError> {
        Ok(f32::from_bits(self.u32()?))
    }
    fn f64(&mut self) -> Result<f64, DecodeError> {
        Ok(f64::from_bits(self.u64()?))
    }
    fn str(&mut self) -> Result<String, DecodeError> {
        self.str_max(MAX_STR)
    }
    fn str_max(&mut self, max: usize) -> Result<String, DecodeError> {
        let len = self.u16()? as usize;
        if len > max {
            return Err(DecodeError::TooLong);
        }
        let bytes = self.take(len)?;
        String::from_utf8(bytes.to_vec()).map_err(|_| DecodeError::BadUtf8)
    }
    fn bytes_max(&mut self, max: usize) -> Result<Vec<u8>, DecodeError> {
        let len = self.u16()? as usize;
        if len > max {
            return Err(DecodeError::TooLong);
        }
        Ok(self.take(len)?.to_vec())
    }
    fn i8(&mut self) -> Result<i8, DecodeError> {
        Ok(self.u8()? as i8)
    }
    fn i32(&mut self) -> Result<i32, DecodeError> {
        Ok(self.u32()? as i32)
    }
    fn slices(&mut self, max: u16) -> Result<Vec<u16>, DecodeError> {
        let n = self.u16()?;
        if n > max {
            return Err(DecodeError::TooLong);
        }
        let mut v = Vec::new();
        for _ in 0..n {
            v.push(self.u16()?);
        }
        Ok(v)
    }
    fn key_events(&mut self) -> Result<Vec<(u32, bool)>, DecodeError> {
        let n = self.u16()?;
        if n > MAX_KEY_EVENTS {
            return Err(DecodeError::TooLong);
        }
        let mut v = Vec::new();
        for _ in 0..n {
            let ms = self.u32()?;
            let on = self.u8()? != 0;
            v.push((ms, on));
        }
        Ok(v)
    }
    fn slice_item(&mut self) -> Result<SliceItem, DecodeError> {
        match self.u8()? {
            0 => {
                let tx_id = self.u32()?;
                let seq = self.u32()?;
                let samples = self.bytes_max(MAX_FRAME)?;
                Ok(SliceItem::Audio {
                    tx_id,
                    seq,
                    samples,
                })
            }
            1 => {
                let tx_id = self.u32()?;
                let events = self.key_events()?;
                Ok(SliceItem::Key { tx_id, events })
            }
            2 => {
                let tx_id = self.u32()?;
                let text = self.str()?;
                Ok(SliceItem::Text { tx_id, text })
            }
            3 => {
                let tx_id = self.u32()?;
                let call = self.str()?;
                let mode = self.u8()?;
                let freq_hz = self.f64()?;
                let power_w = self.f32()?;
                let lat_e4 = self.i32()?;
                let lon_e4 = self.i32()?;
                Ok(SliceItem::TxStart {
                    tx_id,
                    call,
                    mode,
                    freq_hz,
                    power_w,
                    lat_e4,
                    lon_e4,
                })
            }
            4 => Ok(SliceItem::TxStop { tx_id: self.u32()? }),
            t => Err(DecodeError::UnknownTag(t)),
        }
    }
    fn active_tx(&mut self) -> Result<ActiveTx, DecodeError> {
        let id = self.u32()?;
        let call = self.str()?;
        let mode = self.u8()?;
        let freq_hz = self.f64()?;
        let rx_power_dbw = self.f32()?;
        let text = self.str()?;
        Ok(ActiveTx {
            id,
            call,
            mode,
            freq_hz,
            rx_power_dbw,
            text,
        })
    }
    fn modulation(&mut self) -> Result<Modulation, DecodeError> {
        match self.u8()? {
            0 => Ok(Modulation::Carrier),
            1 => {
                let tone_hz = self.f64()?;
                let depth = self.f64()?;
                Ok(Modulation::Am { tone_hz, depth })
            }
            2 => {
                let text = self.str()?;
                let wpm = self.f64()?;
                Ok(Modulation::Cw { text, wpm })
            }
            t => Err(DecodeError::UnknownTag(t)),
        }
    }
    fn link(&mut self) -> Result<Link, DecodeError> {
        let station_id = self.u32()?;
        let name = self.str()?;
        let freq_hz = self.f64()?;
        let rx_power_dbw = self.f32()?;
        let fade_seed = self.u64()?;
        let modulation = self.modulation()?;
        Ok(Link {
            station_id,
            name,
            freq_hz,
            rx_power_dbw,
            fade_seed,
            modulation,
        })
    }
    fn finish(&self) -> Result<(), DecodeError> {
        if self.pos == self.buf.len() {
            Ok(())
        } else {
            Err(DecodeError::TrailingBytes)
        }
    }
}

// ---------- messages ----------

impl ClientMsg {
    pub fn encode(&self) -> Vec<u8> {
        match self {
            ClientMsg::Hello { version, callsign } => {
                let mut w = Writer::new(1);
                w.u16(*version);
                w.str(callsign);
                w.buf
            }
            ClientMsg::SetPosition { lat_deg, lon_deg } => {
                let mut w = Writer::new(2);
                w.f64(*lat_deg);
                w.f64(*lon_deg);
                w.buf
            }
            ClientMsg::Tune { center_hz, rate_hz } => {
                let mut w = Writer::new(3);
                w.f64(*center_hz);
                w.f64(*rate_hz);
                w.buf
            }
            ClientMsg::HelloV2 {
                version,
                callsign,
                token,
            } => {
                let mut w = Writer::new(16);
                w.u16(*version);
                w.str(callsign);
                w.str(token);
                w.buf
            }
            ClientMsg::Chat { channel, text } => {
                let mut w = Writer::new(17);
                w.u8(*channel);
                w.str_max(text, MAX_CHAT);
                w.buf
            }
            ClientMsg::TransmitStart {
                mode,
                freq_hz,
                power_w,
                text,
            } => {
                let mut w = Writer::new(18);
                w.u8(*mode);
                w.f64(*freq_hz);
                w.f32(*power_w);
                w.str(text);
                w.buf
            }
            ClientMsg::TransmitAudio { seq, samples } => {
                let mut w = Writer::new(19);
                w.u32(*seq);
                w.bytes_max(samples, MAX_AUDIO);
                w.buf
            }
            ClientMsg::TransmitStop => Writer::new(20).buf,
            ClientMsg::ReportSpot {
                tx_call,
                snr_db,
                freq_hz,
                mode,
            } => {
                let mut w = Writer::new(21);
                w.str(tx_call);
                w.f32(*snr_db);
                w.f64(*freq_hz);
                w.u8(*mode);
                w.buf
            }
            ClientMsg::Ping { nonce } => {
                let mut w = Writer::new(22);
                w.u32(*nonce);
                w.buf
            }
            ClientMsg::Subscribe { slices } => {
                let mut w = Writer::new(23);
                w.slices(slices, MAX_SUB_SLICES);
                w.buf
            }
            ClientMsg::SubscribeSummary { slices } => {
                let mut w = Writer::new(24);
                w.slices(slices, MAX_SUMMARY_SLICES);
                w.buf
            }
            ClientMsg::TransmitFrameBatch { frames } => {
                let mut w = Writer::new(25);
                let n = frames.len().min(MAX_BATCH_FRAMES as usize);
                w.u16(n as u16);
                for (seq, f) in &frames[..n] {
                    w.u32(*seq);
                    w.bytes_max(f, MAX_FRAME);
                }
                w.buf
            }
            ClientMsg::KeyEvents { events } => {
                let mut w = Writer::new(26);
                w.key_events(events);
                w.buf
            }
            ClientMsg::SkyAck { unix_secs } => {
                let mut w = Writer::new(27);
                w.u32(*unix_secs);
                w.buf
            }
        }
    }

    pub fn decode(buf: &[u8]) -> Result<Self, DecodeError> {
        let mut r = Reader::new(buf);
        let msg = match r.u8()? {
            1 => {
                let version = r.u16()?;
                let callsign = r.str()?;
                ClientMsg::Hello { version, callsign }
            }
            2 => {
                let lat_deg = r.f64()?;
                let lon_deg = r.f64()?;
                ClientMsg::SetPosition { lat_deg, lon_deg }
            }
            3 => {
                let center_hz = r.f64()?;
                let rate_hz = r.f64()?;
                ClientMsg::Tune { center_hz, rate_hz }
            }
            16 => {
                let version = r.u16()?;
                let callsign = r.str()?;
                let token = r.str()?;
                ClientMsg::HelloV2 {
                    version,
                    callsign,
                    token,
                }
            }
            17 => {
                let channel = r.u8()?;
                let text = r.str_max(MAX_CHAT)?;
                ClientMsg::Chat { channel, text }
            }
            18 => {
                let mode = r.u8()?;
                let freq_hz = r.f64()?;
                let power_w = r.f32()?;
                let text = r.str()?;
                ClientMsg::TransmitStart {
                    mode,
                    freq_hz,
                    power_w,
                    text,
                }
            }
            19 => {
                let seq = r.u32()?;
                let samples = r.bytes_max(MAX_AUDIO)?;
                ClientMsg::TransmitAudio { seq, samples }
            }
            20 => ClientMsg::TransmitStop,
            21 => {
                let tx_call = r.str()?;
                let snr_db = r.f32()?;
                let freq_hz = r.f64()?;
                let mode = r.u8()?;
                ClientMsg::ReportSpot {
                    tx_call,
                    snr_db,
                    freq_hz,
                    mode,
                }
            }
            22 => {
                let nonce = r.u32()?;
                ClientMsg::Ping { nonce }
            }
            23 => ClientMsg::Subscribe {
                slices: r.slices(MAX_SUB_SLICES)?,
            },
            24 => ClientMsg::SubscribeSummary {
                slices: r.slices(MAX_SUMMARY_SLICES)?,
            },
            25 => {
                let n = r.u16()?;
                if n > MAX_BATCH_FRAMES {
                    return Err(DecodeError::TooLong);
                }
                let mut frames = Vec::new();
                for _ in 0..n {
                    let seq = r.u32()?;
                    let f = r.bytes_max(MAX_FRAME)?;
                    frames.push((seq, f));
                }
                ClientMsg::TransmitFrameBatch { frames }
            }
            26 => ClientMsg::KeyEvents {
                events: r.key_events()?,
            },
            27 => ClientMsg::SkyAck {
                unix_secs: r.u32()?,
            },
            t => return Err(DecodeError::UnknownTag(t)),
        };
        r.finish()?;
        Ok(msg)
    }
}

impl ServerMsg {
    pub fn encode(&self) -> Vec<u8> {
        match self {
            ServerMsg::Welcome {
                version,
                station_count,
            } => {
                let mut w = Writer::new(1);
                w.u16(*version);
                w.u32(*station_count);
                w.buf
            }
            ServerMsg::BandState {
                sim_utc_hours,
                links,
            } => {
                let mut w = Writer::new(2);
                w.f64(*sim_utc_hours);
                w.u32(links.len() as u32);
                for l in links {
                    w.link(l);
                }
                w.buf
            }
            ServerMsg::ChatBroadcast {
                channel,
                from,
                text,
                utc_secs,
            } => {
                let mut w = Writer::new(16);
                w.u8(*channel);
                w.str(from);
                w.str_max(text, MAX_CHAT);
                w.u32(*utc_secs);
                w.buf
            }
            ServerMsg::Transmitters { list } => {
                let mut w = Writer::new(17);
                let n = list.len().min(MAX_TRANSMITTERS as usize);
                w.u16(n as u16);
                for t in &list[..n] {
                    w.active_tx(t);
                }
                w.buf
            }
            ServerMsg::AudioFrame {
                tx_id,
                seq,
                samples,
            } => {
                let mut w = Writer::new(18);
                w.u32(*tx_id);
                w.u32(*seq);
                w.bytes_max(samples, MAX_AUDIO);
                w.buf
            }
            ServerMsg::Spot { report } => {
                let mut w = Writer::new(19);
                w.bytes_max(report, MAX_REPORT);
                w.buf
            }
            ServerMsg::Pong { nonce } => {
                let mut w = Writer::new(20);
                w.u32(*nonce);
                w.buf
            }
            ServerMsg::Notice { code, text } => {
                let mut w = Writer::new(21);
                w.u16(*code);
                w.str(text);
                w.buf
            }
            ServerMsg::Players { count } => {
                let mut w = Writer::new(22);
                w.u32(*count);
                w.buf
            }
            ServerMsg::SkyState { bytes } => {
                let mut w = Writer::new(23);
                w.bytes_max(bytes, MAX_SKY_STATE);
                w.buf
            }
            ServerMsg::SliceBatch { slice, items } => {
                let mut w = Writer::new(24);
                w.u16(*slice);
                let n = items.len().min(MAX_SLICE_ITEMS as usize);
                w.u16(n as u16);
                for it in &items[..n] {
                    w.slice_item(it);
                }
                w.buf
            }
            ServerMsg::Summary {
                slice,
                active_tx,
                peak_dbfs,
            } => {
                let mut w = Writer::new(25);
                w.u16(*slice);
                w.u16(*active_tx);
                w.i8(*peak_dbfs);
                w.buf
            }
            ServerMsg::SummaryBatch { items } => {
                let mut w = Writer::new(26);
                let n = items.len().min(MAX_SUMMARY_ITEMS as usize);
                w.u16(n as u16);
                for (s, a, p) in &items[..n] {
                    w.u16(*s);
                    w.u16(*a);
                    w.i8(*p);
                }
                w.buf
            }
            ServerMsg::Dropped { slice, count } => {
                let mut w = Writer::new(27);
                w.u16(*slice);
                w.u16(*count);
                w.buf
            }
            ServerMsg::SliceTicket {
                slice,
                role,
                expiry,
                ticket,
                path,
            } => {
                let mut w = Writer::new(28);
                w.u16(*slice);
                w.u8(*role);
                w.u32(*expiry);
                w.str(ticket);
                w.str(path);
                w.buf
            }
        }
    }

    pub fn decode(buf: &[u8]) -> Result<Self, DecodeError> {
        let mut r = Reader::new(buf);
        let msg = match r.u8()? {
            1 => {
                let version = r.u16()?;
                let station_count = r.u32()?;
                ServerMsg::Welcome {
                    version,
                    station_count,
                }
            }
            2 => {
                let sim_utc_hours = r.f64()?;
                let count = r.u32()?;
                if count > MAX_LINKS {
                    return Err(DecodeError::TooLong);
                }
                let mut links = Vec::new();
                for _ in 0..count {
                    links.push(r.link()?);
                }
                ServerMsg::BandState {
                    sim_utc_hours,
                    links,
                }
            }
            16 => {
                let channel = r.u8()?;
                let from = r.str()?;
                let text = r.str_max(MAX_CHAT)?;
                let utc_secs = r.u32()?;
                ServerMsg::ChatBroadcast {
                    channel,
                    from,
                    text,
                    utc_secs,
                }
            }
            17 => {
                let count = r.u16()?;
                if count > MAX_TRANSMITTERS {
                    return Err(DecodeError::TooLong);
                }
                let mut list = Vec::new();
                for _ in 0..count {
                    list.push(r.active_tx()?);
                }
                ServerMsg::Transmitters { list }
            }
            18 => {
                let tx_id = r.u32()?;
                let seq = r.u32()?;
                let samples = r.bytes_max(MAX_AUDIO)?;
                ServerMsg::AudioFrame {
                    tx_id,
                    seq,
                    samples,
                }
            }
            19 => {
                let report = r.bytes_max(MAX_REPORT)?;
                ServerMsg::Spot { report }
            }
            20 => {
                let nonce = r.u32()?;
                ServerMsg::Pong { nonce }
            }
            21 => {
                let code = r.u16()?;
                let text = r.str()?;
                ServerMsg::Notice { code, text }
            }
            22 => {
                let count = r.u32()?;
                ServerMsg::Players { count }
            }
            23 => ServerMsg::SkyState {
                bytes: r.bytes_max(MAX_SKY_STATE)?,
            },
            24 => {
                let slice = r.u16()?;
                let n = r.u16()?;
                if n > MAX_SLICE_ITEMS {
                    return Err(DecodeError::TooLong);
                }
                let mut items = Vec::new();
                for _ in 0..n {
                    items.push(r.slice_item()?);
                }
                ServerMsg::SliceBatch { slice, items }
            }
            25 => {
                let slice = r.u16()?;
                let active_tx = r.u16()?;
                let peak_dbfs = r.i8()?;
                ServerMsg::Summary {
                    slice,
                    active_tx,
                    peak_dbfs,
                }
            }
            26 => {
                let n = r.u16()?;
                if n > MAX_SUMMARY_ITEMS {
                    return Err(DecodeError::TooLong);
                }
                let mut items = Vec::new();
                for _ in 0..n {
                    let s = r.u16()?;
                    let a = r.u16()?;
                    let p = r.i8()?;
                    items.push((s, a, p));
                }
                ServerMsg::SummaryBatch { items }
            }
            27 => {
                let slice = r.u16()?;
                let count = r.u16()?;
                ServerMsg::Dropped { slice, count }
            }
            28 => {
                let slice = r.u16()?;
                let role = r.u8()?;
                let expiry = r.u32()?;
                let ticket = r.str()?;
                let path = r.str()?;
                ServerMsg::SliceTicket {
                    slice,
                    role,
                    expiry,
                    ticket,
                    path,
                }
            }
            t => return Err(DecodeError::UnknownTag(t)),
        };
        r.finish()?;
        Ok(msg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn link(id: u32, m: Modulation) -> Link {
        Link {
            station_id: id,
            name: format!("ST{id}"),
            freq_hz: 7_030_000.5,
            rx_power_dbw: -123.25,
            fade_seed: 0xDEAD_BEEF_0123_4567,
            modulation: m,
        }
    }

    fn all_mods() -> Vec<Modulation> {
        vec![
            Modulation::Carrier,
            Modulation::Am {
                tone_hz: 1000.0,
                depth: 0.8,
            },
            Modulation::Cw {
                text: "CQ DE TEST".to_string(),
                wpm: 15.5,
            },
        ]
    }

    #[test]
    fn client_round_trip() {
        let msgs = vec![
            ClientMsg::Hello {
                version: PROTOCOL_VERSION,
                callsign: "W1AW".to_string(),
            },
            ClientMsg::SetPosition {
                lat_deg: 48.86,
                lon_deg: -2.35,
            },
            ClientMsg::Tune {
                center_hz: 7_100_000.0,
                rate_hz: 48_000.0,
            },
        ];
        for m in msgs {
            assert_eq!(ClientMsg::decode(&m.encode()), Ok(m));
        }
    }

    #[test]
    fn server_round_trip_every_modulation() {
        let welcome = ServerMsg::Welcome {
            version: 1,
            station_count: 4,
        };
        assert_eq!(ServerMsg::decode(&welcome.encode()), Ok(welcome));

        let empty = ServerMsg::BandState {
            sim_utc_hours: 0.0,
            links: vec![],
        };
        assert_eq!(ServerMsg::decode(&empty.encode()), Ok(empty));

        let links: Vec<Link> = all_mods()
            .into_iter()
            .enumerate()
            .map(|(i, m)| link(i as u32, m))
            .collect();
        let band = ServerMsg::BandState {
            sim_utc_hours: 13.75,
            links,
        };
        assert_eq!(ServerMsg::decode(&band.encode()), Ok(band));
    }

    #[test]
    fn every_truncated_prefix_is_an_error() {
        let links: Vec<Link> = all_mods()
            .into_iter()
            .enumerate()
            .map(|(i, m)| link(i as u32, m))
            .collect();
        let bytes = ServerMsg::BandState {
            sim_utc_hours: 1.5,
            links,
        }
        .encode();
        for n in 0..bytes.len() {
            assert!(
                ServerMsg::decode(&bytes[..n]).is_err(),
                "prefix of {n} bytes decoded"
            );
        }
        assert!(ServerMsg::decode(&bytes).is_ok());

        let hello = ClientMsg::Hello {
            version: 1,
            callsign: "AB".to_string(),
        }
        .encode();
        for n in 0..hello.len() {
            assert_eq!(ClientMsg::decode(&hello[..n]), Err(DecodeError::Truncated));
        }
    }

    #[test]
    fn unknown_tags() {
        assert_eq!(ClientMsg::decode(&[9]), Err(DecodeError::UnknownTag(9)));
        assert_eq!(ServerMsg::decode(&[0]), Err(DecodeError::UnknownTag(0)));
        // BandState with one link whose modulation tag is 7.
        let mut b = ServerMsg::BandState {
            sim_utc_hours: 0.0,
            links: vec![link(1, Modulation::Carrier)],
        }
        .encode();
        let last = b.len() - 1;
        b[last] = 7;
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::UnknownTag(7)));
    }

    #[test]
    fn bad_utf8() {
        // Hello, version 1, callsign of one byte 0xFF.
        let b = [1u8, 0, 1, 0, 1, 0xFF];
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::BadUtf8));
    }

    #[test]
    fn too_long_string_and_list() {
        // Declared string length 256 is rejected before reading the body.
        let b = [1u8, 0, 1, 1, 0];
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));

        // 4097 links declared.
        let mut c = vec![2u8];
        c.extend_from_slice(&0f64.to_bits().to_be_bytes());
        c.extend_from_slice(&4097u32.to_be_bytes());
        assert_eq!(ServerMsg::decode(&c), Err(DecodeError::TooLong));
    }

    #[test]
    fn encode_truncates_long_strings_at_char_boundary() {
        // 'é' is 2 bytes; 128 of them is 256 bytes, so 127 fit (254 bytes).
        let s: String = std::iter::repeat_n('é', 128).collect();
        let bytes = ClientMsg::Hello {
            version: 1,
            callsign: s,
        }
        .encode();
        match ClientMsg::decode(&bytes) {
            Ok(ClientMsg::Hello { callsign, .. }) => {
                assert_eq!(callsign.chars().count(), 127);
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn trailing_bytes() {
        let mut b = ClientMsg::Tune {
            center_hz: 1.0,
            rate_hz: 2.0,
        }
        .encode();
        b.push(0);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TrailingBytes));
        let mut w = ServerMsg::Welcome {
            version: 1,
            station_count: 0,
        }
        .encode();
        w.push(0);
        assert_eq!(ServerMsg::decode(&w), Err(DecodeError::TrailingBytes));
    }

    #[test]
    fn hello_known_bytes() {
        // Hello { version: 1, callsign: "AB" }:
        //   01        tag Hello
        //   00 01     version = 1
        //   00 02     string length = 2
        //   41 42     'A' 'B'
        let m = ClientMsg::Hello {
            version: 1,
            callsign: "AB".to_string(),
        };
        assert_eq!(m.encode(), vec![0x01, 0x00, 0x01, 0x00, 0x02, 0x41, 0x42]);
    }

    // ---------- version 2 ----------

    fn v2_client_msgs() -> Vec<ClientMsg> {
        vec![
            ClientMsg::HelloV2 {
                version: 2,
                callsign: "W1AW".to_string(),
                token: "secret-token".to_string(),
            },
            ClientMsg::Chat {
                channel: 3,
                text: "hello 73".to_string(),
            },
            ClientMsg::TransmitStart {
                mode: MODE_FT8,
                freq_hz: 14_074_000.0,
                power_w: 5.0,
                text: "CQ DE W1AW".to_string(),
            },
            ClientMsg::TransmitAudio {
                seq: 77,
                samples: vec![0, 1, 2, 0xFF, 0x80],
            },
            ClientMsg::TransmitStop,
            ClientMsg::ReportSpot {
                tx_call: "DL1ABC".to_string(),
                snr_db: -17.5,
                freq_hz: 7_040_000.0,
                mode: MODE_CW,
            },
            ClientMsg::Ping { nonce: 0xCAFE_F00D },
        ]
    }

    fn v2_server_msgs() -> Vec<ServerMsg> {
        vec![
            ServerMsg::ChatBroadcast {
                channel: 1,
                from: "AB".to_string(),
                text: "HI".to_string(),
                utc_secs: 0x0102_0304,
            },
            ServerMsg::Transmitters { list: vec![] },
            ServerMsg::Transmitters {
                list: vec![
                    ActiveTx {
                        id: 5,
                        call: "K1ABC".to_string(),
                        mode: MODE_USB,
                        freq_hz: 14_250_000.0,
                        rx_power_dbw: -131.5,
                        text: String::new(),
                    },
                    ActiveTx {
                        id: 6,
                        call: "G4XYZ".to_string(),
                        mode: MODE_RTTY,
                        freq_hz: 14_085_000.0,
                        rx_power_dbw: -140.25,
                        text: "RYRYRY".to_string(),
                    },
                ],
            },
            ServerMsg::AudioFrame {
                tx_id: 9,
                seq: 1000,
                samples: vec![1, 2, 3, 4],
            },
            ServerMsg::Spot {
                report: vec![9, 8, 7, 6, 5],
            },
            ServerMsg::Pong { nonce: 42 },
            ServerMsg::Notice {
                code: NOTICE_RATE_LIMITED,
                text: "slow down".to_string(),
            },
            ServerMsg::Players { count: 1234 },
        ]
    }

    #[test]
    fn v2_round_trip() {
        for m in v2_client_msgs() {
            assert_eq!(ClientMsg::decode(&m.encode()), Ok(m));
        }
        for m in v2_server_msgs() {
            assert_eq!(ServerMsg::decode(&m.encode()), Ok(m));
        }
    }

    #[test]
    fn v2_every_truncated_prefix_is_an_error() {
        for m in v2_client_msgs() {
            let b = m.encode();
            for n in 0..b.len() {
                assert!(
                    ClientMsg::decode(&b[..n]).is_err(),
                    "client prefix of {n} bytes decoded for {m:?}"
                );
            }
        }
        for m in v2_server_msgs() {
            let b = m.encode();
            for n in 0..b.len() {
                assert!(
                    ServerMsg::decode(&b[..n]).is_err(),
                    "server prefix of {n} bytes decoded for {m:?}"
                );
            }
        }
    }

    #[test]
    fn v2_trailing_bytes() {
        for m in v2_client_msgs() {
            let mut b = m.encode();
            b.push(0);
            assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TrailingBytes));
        }
        for m in v2_server_msgs() {
            let mut b = m.encode();
            b.push(0);
            assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TrailingBytes));
        }
    }

    #[test]
    fn chat_broadcast_known_bytes() {
        // ChatBroadcast { channel: 1, from: "AB", text: "HI", utc_secs: 0x01020304 }
        let m = ServerMsg::ChatBroadcast {
            channel: 1,
            from: "AB".to_string(),
            text: "HI".to_string(),
            utc_secs: 0x0102_0304,
        };
        let bytes = vec![
            0x10, // tag 16
            0x01, // channel
            0x00, 0x02, 0x41, 0x42, // from "AB"
            0x00, 0x02, 0x48, 0x49, // text "HI"
            0x01, 0x02, 0x03, 0x04, // utc_secs
        ];
        assert_eq!(m.encode(), bytes);
        assert_eq!(ServerMsg::decode(&bytes), Ok(m));
    }

    #[test]
    fn transmit_start_known_bytes() {
        // TransmitStart { mode: 6, freq_hz: 1024.0, power_w: 1.5, text: "CQ" }
        let m = ClientMsg::TransmitStart {
            mode: 6,
            freq_hz: 1024.0,
            power_w: 1.5,
            text: "CQ".to_string(),
        };
        let bytes = vec![
            0x12, // tag 18
            0x06, // mode FT8
            0x40, 0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 1024.0 f64
            0x3F, 0xC0, 0x00, 0x00, // 1.5 f32
            0x00, 0x02, 0x43, 0x51, // text "CQ"
        ];
        assert_eq!(m.encode(), bytes);
        assert_eq!(ClientMsg::decode(&bytes), Ok(m));
    }

    #[test]
    fn v2_over_limit_rejected() {
        // Chat text length 201.
        let mut b = vec![17u8, 0, 0, 201];
        b.extend(std::iter::repeat_n(b'a', 201));
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        // ChatBroadcast text length 201.
        let mut b = vec![16u8, 0, 0, 0, 0, 201];
        b.extend(std::iter::repeat_n(b'a', 201));
        b.extend_from_slice(&[0, 0, 0, 0]);
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // HelloV2 token length 256.
        let b = [16u8, 0, 2, 0, 0, 1, 0];
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        // TransmitStart text length 256.
        let mut b = vec![18u8, 0];
        b.extend_from_slice(&0f64.to_bits().to_be_bytes());
        b.extend_from_slice(&0f32.to_bits().to_be_bytes());
        b.extend_from_slice(&[1, 0]);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        // TransmitAudio length 2049.
        let b = [19u8, 0, 0, 0, 0, 0x08, 0x01];
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        // AudioFrame length 2049.
        let b = [18u8, 0, 0, 0, 0, 0, 0, 0, 0, 0x08, 0x01];
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // Spot report of 1025 bytes.
        let b = [19u8, 0x04, 0x01];
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // 257 transmitters declared.
        let b = [17u8, 0x01, 0x01];
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // Notice text length 256.
        let b = [21u8, 0, 1, 1, 0];
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
    }

    #[test]
    fn v2_encode_truncates_to_limits() {
        let long = "a".repeat(300);
        match ClientMsg::decode(
            &ClientMsg::Chat {
                channel: 0,
                text: long,
            }
            .encode(),
        ) {
            Ok(ClientMsg::Chat { text, .. }) => assert_eq!(text.len(), MAX_CHAT),
            other => panic!("unexpected {other:?}"),
        }
        match ClientMsg::decode(
            &ClientMsg::TransmitAudio {
                seq: 1,
                samples: vec![7; 5000],
            }
            .encode(),
        ) {
            Ok(ClientMsg::TransmitAudio { samples, .. }) => assert_eq!(samples.len(), MAX_AUDIO),
            other => panic!("unexpected {other:?}"),
        }
        let tx = ActiveTx {
            id: 1,
            call: "A".to_string(),
            mode: 0,
            freq_hz: 1.0,
            rx_power_dbw: 0.0,
            text: String::new(),
        };
        let m = ServerMsg::Transmitters {
            list: vec![tx; 300],
        };
        match ServerMsg::decode(&m.encode()) {
            Ok(ServerMsg::Transmitters { list }) => assert_eq!(list.len(), 256),
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn v2_bad_utf8_and_unknown_tags() {
        // Chat with text byte 0xFF.
        assert_eq!(
            ClientMsg::decode(&[17, 0, 0, 1, 0xFF]),
            Err(DecodeError::BadUtf8)
        );
        // Tags just past the v3 range.
        assert_eq!(ClientMsg::decode(&[28]), Err(DecodeError::UnknownTag(28)));
        assert_eq!(ServerMsg::decode(&[29]), Err(DecodeError::UnknownTag(29)));
    }

    #[test]
    fn v2_garbage_never_panics() {
        let mut x: u32 = 12345;
        for _ in 0..2000 {
            let len = (x % 40) as usize;
            let mut b = Vec::new();
            for _ in 0..len {
                x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                b.push((x >> 24) as u8);
            }
            if let Some(t) = b.first_mut() {
                *t = 16 + (*t % 7);
            }
            let _ = ClientMsg::decode(&b);
            let _ = ServerMsg::decode(&b);
        }
    }

    // ---------- version 3 ----------

    fn v3_client() -> Vec<ClientMsg> {
        vec![
            ClientMsg::Subscribe {
                slices: vec![0, 140, 65535],
            },
            ClientMsg::SubscribeSummary { slices: vec![1, 2] },
            ClientMsg::TransmitFrameBatch {
                frames: vec![(7, vec![1, 2, 3]), (8, vec![])],
            },
            ClientMsg::KeyEvents {
                events: vec![(0, true), (60, false), (u32::MAX, true)],
            },
            ClientMsg::SkyAck {
                unix_secs: 1_700_000_000,
            },
        ]
    }

    fn v3_items() -> Vec<SliceItem> {
        vec![
            SliceItem::Audio {
                tx_id: 1,
                seq: 2,
                samples: vec![9, 8, 7],
            },
            SliceItem::Key {
                tx_id: 3,
                events: vec![(5, true), (10, false)],
            },
            SliceItem::Text {
                tx_id: 4,
                text: "CQ".to_string(),
            },
            SliceItem::TxStart {
                tx_id: 5,
                call: "W1AW".to_string(),
                mode: MODE_CW,
                freq_hz: 7_030_000.0,
                power_w: 100.0,
                lat_e4: -123_456,
                lon_e4: 1_800_000,
            },
            SliceItem::TxStop { tx_id: 6 },
        ]
    }

    fn v3_server() -> Vec<ServerMsg> {
        let mut v = vec![
            ServerMsg::SkyState {
                bytes: vec![1, 2, 3],
            },
            ServerMsg::SliceBatch {
                slice: 140,
                items: v3_items(),
            },
            ServerMsg::SliceBatch {
                slice: 0,
                items: vec![],
            },
            ServerMsg::Summary {
                slice: 9,
                active_tx: 3,
                peak_dbfs: -42,
            },
            ServerMsg::SummaryBatch {
                items: vec![(1, 2, -1), (3, 4, 127)],
            },
            ServerMsg::Dropped {
                slice: 5,
                count: 17,
            },
            ServerMsg::SliceTicket {
                slice: 280,
                role: 0,
                expiry: 1_700_000_000,
                ticket: "abc".into(),
                path: "/ws/slice/280".into(),
            },
        ];
        for it in v3_items() {
            v.push(ServerMsg::SliceBatch {
                slice: 1,
                items: vec![it],
            });
        }
        v
    }

    #[test]
    fn v3_version_max() {
        assert_eq!(PROTOCOL_VERSION_MAX, 3);
    }

    #[test]
    fn v3_known_bytes_subscribe() {
        let m = ClientMsg::Subscribe {
            slices: vec![1, 0x0102],
        };
        let b = vec![23, 0, 2, 0, 1, 1, 2];
        assert_eq!(m.encode(), b);
        assert_eq!(ClientMsg::decode(&b), Ok(m));
    }

    #[test]
    fn v3_known_bytes_slice_batch_audio() {
        let m = ServerMsg::SliceBatch {
            slice: 0x008C,
            items: vec![SliceItem::Audio {
                tx_id: 1,
                seq: 2,
                samples: vec![0xAA, 0xBB],
            }],
        };
        let b = vec![
            24, 0, 0x8C, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 2, 0, 2, 0xAA, 0xBB,
        ];
        assert_eq!(m.encode(), b);
        assert_eq!(ServerMsg::decode(&b), Ok(m));
    }

    #[test]
    fn v3_round_trip() {
        for m in v3_client() {
            assert_eq!(ClientMsg::decode(&m.encode()), Ok(m));
        }
        for m in v3_server() {
            assert_eq!(ServerMsg::decode(&m.encode()), Ok(m));
        }
    }

    #[test]
    fn v3_truncated_prefixes() {
        for m in v3_client() {
            let b = m.encode();
            for n in 0..b.len() {
                assert!(ClientMsg::decode(&b[..n]).is_err(), "{m:?} at {n}");
            }
        }
        for m in v3_server() {
            let b = m.encode();
            for n in 0..b.len() {
                assert!(ServerMsg::decode(&b[..n]).is_err(), "{m:?} at {n}");
            }
        }
    }

    #[test]
    fn v3_trailing_bytes_rejected() {
        for m in v3_client() {
            let mut b = m.encode();
            b.push(0);
            assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TrailingBytes));
        }
        for m in v3_server() {
            let mut b = m.encode();
            b.push(0);
            assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TrailingBytes));
        }
    }

    #[test]
    fn v3_over_limit_rejected() {
        let n = |c: u16| c.to_be_bytes().to_vec();
        let cat = |parts: Vec<Vec<u8>>| parts.concat();
        // counts over the limit
        let b = cat(vec![vec![23], n(65)]);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![vec![24], n(129)]);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![vec![25], n(9)]);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![vec![26], n(65)]);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![vec![24, 0, 1], n(65)]);
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![vec![26], n(257)]);
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // byte lengths over the limit
        let b = cat(vec![vec![25], n(1), vec![0, 0, 0, 1], n(513)]);
        assert_eq!(ClientMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![vec![23], n(1025)]);
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        let b = cat(vec![
            vec![24, 0, 1],
            n(1),
            vec![0, 0, 0, 0, 1, 0, 0, 0, 2],
            n(513),
        ]);
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // key events inside a SliceItem
        let b = cat(vec![vec![24, 0, 1], n(1), vec![1, 0, 0, 0, 1], n(65)]);
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::TooLong));
        // encoder clamps rather than emitting an over-limit message
        let m = ClientMsg::Subscribe {
            slices: vec![1; 100],
        };
        match ClientMsg::decode(&m.encode()) {
            Ok(ClientMsg::Subscribe { slices }) => assert_eq!(slices.len(), 64),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn v3_unknown_tags() {
        assert_eq!(ClientMsg::decode(&[28]), Err(DecodeError::UnknownTag(28)));
        assert_eq!(ServerMsg::decode(&[29]), Err(DecodeError::UnknownTag(29)));
        // unknown SliceItem tag
        let b = [24, 0, 1, 0, 1, 9];
        assert_eq!(ServerMsg::decode(&b), Err(DecodeError::UnknownTag(9)));
    }
}
