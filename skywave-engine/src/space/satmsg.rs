// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Packet frames for a satellite digipeater and store-and-forward mail
//! uploads. The frame format is an original, simple design.
//!
//! Frame layout (before byte stuffing of everything between the flags):
//!
//! | Field    | Size            | Notes                                       |
//! |----------|-----------------|---------------------------------------------|
//! | flag     | 1               | `0x7E`                                      |
//! | version  | 1               | `1`                                         |
//! | kind     | 1               | 1 Message, 2 Ack, 3 Beacon, 4 MailUpload, 5 MailRequest, 6 MailDelivery |
//! | seq      | 2               | `u16`, big-endian                           |
//! | from len | 1               | 3..=10                                      |
//! | from     | from len        | ASCII letters and digits                    |
//! | to len   | 1               | 3..=10                                      |
//! | to       | to len          | ASCII letters and digits                    |
//! | pay len  | 2               | `u16`, big-endian, at most 200              |
//! | payload  | pay len         | opaque bytes                                |
//! | crc      | 2               | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over version..payload, big-endian |
//! | flag     | 1               | `0x7E`                                      |
//!
//! Byte stuffing: in the body (version through crc) each `0x7E` or `0x7D`
//! is sent as `0x7D` followed by the byte XOR `0x20`, so neither value
//! appears raw between the two flags.
//!
//! - [`Kind`], [`Frame`], [`FrameError`]
//! - [`crc16`]: CRC-16/CCITT-FALSE, `crc16(b"123456789") == 0x29B1`
//! - [`encode`] / [`decode`]: frame to wire bytes and back
//! - [`corrupt`]: flip bits independently at a given bit error rate
//! - [`frame_success_probability`]: noncoherent FSK model,
//!   `BER = 0.5 * exp(-Eb/N0 / 2)`, `Eb/N0 = SNR * bandwidth / baud`
//!   (SNR linear, from dB), `P = (1 - BER)^(8 * len)`
//! - [`airtime_secs`]: `8 * len / baud`

use crate::rng::Rng;

const FLAG: u8 = 0x7E;
const ESC: u8 = 0x7D;
const VERSION: u8 = 1;
/// Maximum payload length in bytes.
pub const MAX_PAYLOAD: usize = 200;
const MIN_CALL: usize = 3;
const MAX_CALL: usize = 10;
/// Smallest possible body: header 4 + two 3-byte calls with lengths 8 + paylen 2 + crc 2.
const MIN_BODY: usize = 4 + 1 + MIN_CALL + 1 + MIN_CALL + 2 + 2;

/// Frame kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Message,
    Ack,
    Beacon,
    MailUpload,
    MailRequest,
    MailDelivery,
}

impl Kind {
    fn code(self) -> u8 {
        match self {
            Kind::Message => 1,
            Kind::Ack => 2,
            Kind::Beacon => 3,
            Kind::MailUpload => 4,
            Kind::MailRequest => 5,
            Kind::MailDelivery => 6,
        }
    }

    fn from_code(c: u8) -> Option<Kind> {
        Some(match c {
            1 => Kind::Message,
            2 => Kind::Ack,
            3 => Kind::Beacon,
            4 => Kind::MailUpload,
            5 => Kind::MailRequest,
            6 => Kind::MailDelivery,
            _ => return None,
        })
    }
}

/// A decoded packet frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub kind: Kind,
    pub seq: u16,
    pub from: String,
    pub to: String,
    pub payload: Vec<u8>,
}

/// Frame encode/decode errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    TooShort,
    BadFlag,
    BadCrc,
    BadLength,
    BadCall,
    BadKind,
    BadVersion,
    PayloadTooLong,
}

/// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

fn call_ok(s: &str) -> bool {
    let n = s.len();
    (MIN_CALL..=MAX_CALL).contains(&n) && s.bytes().all(|b| b.is_ascii_alphanumeric())
}

/// Encode a frame to wire bytes (flags, stuffed body).
pub fn encode(f: &Frame) -> Result<Vec<u8>, FrameError> {
    if f.payload.len() > MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLong);
    }
    if !call_ok(&f.from) || !call_ok(&f.to) {
        return Err(FrameError::BadCall);
    }
    let mut body = Vec::with_capacity(MIN_BODY + 20 + f.payload.len());
    body.push(VERSION);
    body.push(f.kind.code());
    body.extend_from_slice(&f.seq.to_be_bytes());
    body.push(f.from.len() as u8);
    body.extend_from_slice(f.from.as_bytes());
    body.push(f.to.len() as u8);
    body.extend_from_slice(f.to.as_bytes());
    body.extend_from_slice(&(f.payload.len() as u16).to_be_bytes());
    body.extend_from_slice(&f.payload);
    let crc = crc16(&body);
    body.extend_from_slice(&crc.to_be_bytes());

    let mut out = Vec::with_capacity(body.len() + 8);
    out.push(FLAG);
    for &b in &body {
        if b == FLAG || b == ESC {
            out.push(ESC);
            out.push(b ^ 0x20);
        } else {
            out.push(b);
        }
    }
    out.push(FLAG);
    Ok(out)
}

/// Decode wire bytes into a frame, verifying flags, stuffing, CRC and fields.
pub fn decode(bytes: &[u8]) -> Result<Frame, FrameError> {
    if bytes.len() < MIN_BODY + 2 {
        return Err(FrameError::TooShort);
    }
    if bytes[0] != FLAG || bytes[bytes.len() - 1] != FLAG {
        return Err(FrameError::BadFlag);
    }
    let inner = &bytes[1..bytes.len() - 1];
    let mut body = Vec::with_capacity(inner.len());
    let mut i = 0;
    while i < inner.len() {
        let b = inner[i];
        if b == FLAG {
            return Err(FrameError::BadFlag);
        }
        if b == ESC {
            i += 1;
            if i >= inner.len() {
                return Err(FrameError::BadLength);
            }
            body.push(inner[i] ^ 0x20);
        } else {
            body.push(b);
        }
        i += 1;
    }
    if body.len() < MIN_BODY {
        return Err(FrameError::TooShort);
    }
    let (data, crc_bytes) = body.split_at(body.len() - 2);
    if crc16(data) != u16::from_be_bytes([crc_bytes[0], crc_bytes[1]]) {
        return Err(FrameError::BadCrc);
    }
    if data[0] != VERSION {
        return Err(FrameError::BadVersion);
    }
    let kind = Kind::from_code(data[1]).ok_or(FrameError::BadKind)?;
    let seq = u16::from_be_bytes([data[2], data[3]]);
    let mut p = 4;
    let mut read_call = |p: &mut usize| -> Result<String, FrameError> {
        let n = *data.get(*p).ok_or(FrameError::BadLength)? as usize;
        if !(MIN_CALL..=MAX_CALL).contains(&n) {
            return Err(FrameError::BadCall);
        }
        let s = data.get(*p + 1..*p + 1 + n).ok_or(FrameError::BadLength)?;
        if !s.iter().all(|b| b.is_ascii_alphanumeric()) {
            return Err(FrameError::BadCall);
        }
        *p += 1 + n;
        Ok(String::from_utf8_lossy(s).into_owned())
    };
    let from = read_call(&mut p)?;
    let to = read_call(&mut p)?;
    let lb = data.get(p..p + 2).ok_or(FrameError::BadLength)?;
    let plen = u16::from_be_bytes([lb[0], lb[1]]) as usize;
    p += 2;
    if plen > MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLong);
    }
    if data.len() != p + plen {
        return Err(FrameError::BadLength);
    }
    Ok(Frame { kind, seq, from, to, payload: data[p..].to_vec() })
}

/// Flip each bit independently with probability `bit_error_rate`.
pub fn corrupt(bytes: &mut [u8], bit_error_rate: f64, rng: &mut Rng) {
    if bit_error_rate <= 0.0 {
        return;
    }
    for b in bytes.iter_mut() {
        for bit in 0..8 {
            if rng.uniform() < bit_error_rate {
                *b ^= 1 << bit;
            }
        }
    }
}

/// Probability that a frame of `frame_len_bytes` arrives with no bit errors.
///
/// Noncoherent FSK: `BER = 0.5 * exp(-Eb/N0 / 2)`, `Eb/N0 = SNR * bandwidth / baud`
/// where SNR is linear (from dB) in the given noise bandwidth.
pub fn frame_success_probability(frame_len_bytes: usize, snr_db: f64, baud: u32, bandwidth_hz: f64) -> f64 {
    if baud == 0 || bandwidth_hz <= 0.0 {
        return 0.0;
    }
    let snr = 10f64.powf(snr_db / 10.0);
    let ebn0 = snr * bandwidth_hz / baud as f64;
    let ber = (0.5 * (-ebn0 / 2.0).exp()).clamp(0.0, 0.5);
    (1.0 - ber).powf(8.0 * frame_len_bytes as f64)
}

/// Time on air in seconds: `8 * len / baud`.
pub fn airtime_secs(frame_len_bytes: usize, baud: u32) -> f64 {
    if baud == 0 {
        return f64::INFINITY;
    }
    8.0 * frame_len_bytes as f64 / baud as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    const KINDS: [Kind; 6] =
        [Kind::Message, Kind::Ack, Kind::Beacon, Kind::MailUpload, Kind::MailRequest, Kind::MailDelivery];

    fn frame(kind: Kind, payload: Vec<u8>) -> Frame {
        Frame { kind, seq: 0x7E7D, from: "SAT1".into(), to: "N0CALL".into(), payload }
    }

    #[test]
    fn crc_check_value() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn round_trip_all_kinds_and_payloads() {
        let tricky: Vec<u8> = (0..200).map(|i| match i % 4 { 0 => 0x7E, 1 => 0x7D, _ => i as u8 }).collect();
        for k in KINDS {
            for payload in [Vec::new(), vec![0x7E, 0x7D, 0x00, 0xFF], tricky.clone(), vec![0xAA; 200]] {
                let f = frame(k, payload);
                let w = encode(&f).unwrap();
                assert_eq!(decode(&w).unwrap(), f);
            }
        }
    }

    #[test]
    fn stuffing_hides_flag_and_escape() {
        let f = frame(Kind::Message, vec![0x7E; 50]);
        let w = encode(&f).unwrap();
        assert_eq!(w[0], FLAG);
        assert_eq!(*w.last().unwrap(), FLAG);
        assert!(!w[1..w.len() - 1].contains(&FLAG));
        for (i, &b) in w[1..w.len() - 1].iter().enumerate() {
            if b == ESC {
                let n = w[1 + i + 1];
                assert!(n == 0x5E || n == 0x5D);
            }
        }
    }

    #[test]
    fn single_bit_flip_detected_everywhere() {
        let w = encode(&frame(Kind::MailUpload, b"hello mail 123".to_vec())).unwrap();
        for bit in 0..w.len() * 8 {
            let mut c = w.clone();
            c[bit / 8] ^= 1 << (bit % 8);
            assert!(decode(&c).is_err(), "bit {} undetected", bit);
        }
    }

    #[test]
    fn truncated_prefixes_never_panic() {
        let w = encode(&frame(Kind::Beacon, vec![0x7E, 1, 2, 3])).unwrap();
        for n in 0..w.len() {
            assert!(decode(&w[..n]).is_err());
        }
    }

    #[test]
    fn overlong_payload_rejected() {
        let f = frame(Kind::Message, vec![0; 201]);
        assert_eq!(encode(&f), Err(FrameError::PayloadTooLong));
    }

    #[test]
    fn bad_calls_rejected() {
        let mut f = frame(Kind::Message, vec![]);
        f.from = "AB".into();
        assert_eq!(encode(&f), Err(FrameError::BadCall));
        f.from = "AB-1".into();
        assert_eq!(encode(&f), Err(FrameError::BadCall));
        f.from = "SAT1".into();
        f.to = "ABCDEFGHIJK".into();
        assert_eq!(encode(&f), Err(FrameError::BadCall));
        f.to = "N0 CALL".into();
        assert_eq!(encode(&f), Err(FrameError::BadCall));
    }

    #[test]
    fn success_probability_monotone_and_saturates() {
        let mut last = 0.0;
        for snr in (-10..40).step_by(2) {
            let p = frame_success_probability(60, snr as f64, 1200, 2400.0);
            assert!(p >= last);
            assert!((0.0..=1.0).contains(&p));
            last = p;
        }
        assert!(frame_success_probability(60, 60.0, 1200, 2400.0) > 0.999_999);
    }

    #[test]
    fn airtime_1200_baud() {
        let t = airtime_secs(60, 1200);
        assert!((t - 0.4).abs() < 1e-12);
    }

    #[test]
    fn corrupt_rate_zero_is_identity() {
        let w = encode(&frame(Kind::Ack, vec![1, 2, 3])).unwrap();
        let mut c = w.clone();
        let mut rng = Rng::new(7);
        corrupt(&mut c, 0.0, &mut rng);
        assert_eq!(c, w);
        corrupt(&mut c, 0.5, &mut rng);
        assert_ne!(c, w);
    }
}
