// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Frames on the OnAir link: `u32 length LE (payload bytes) | u8 kind | payload`.

use std::io::{self, Read, Write};

use onair_skywave::cplx::C;

pub const KIND_JSON: u8 = 0;
pub const KIND_IQ: u8 = 1;
pub const KIND_TX_IQ: u8 = 3;
/// Largest payload either side sends.
pub const MAX_PAYLOAD: usize = 1 << 20;

pub fn write_frame(w: &mut impl Write, kind: u8, payload: &[u8]) -> io::Result<()> {
    if payload.len() > MAX_PAYLOAD {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "frame too large"));
    }
    let mut head = [0u8; 5];
    head[..4].copy_from_slice(&(payload.len() as u32).to_le_bytes());
    head[4] = kind;
    w.write_all(&head)?;
    w.write_all(payload)
}

pub fn read_frame(r: &mut impl Read) -> io::Result<(u8, Vec<u8>)> {
    let mut head = [0u8; 5];
    r.read_exact(&mut head)?;
    let len = u32::from_le_bytes([head[0], head[1], head[2], head[3]]) as usize;
    if len > MAX_PAYLOAD {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "frame too large"));
    }
    let mut payload = vec![0u8; len];
    r.read_exact(&mut payload)?;
    Ok((head[4], payload))
}

/// Kind 1 payload: `f64 centre Hz, u32 rate Hz, int16 LE I,Q pairs`. `iq` is interleaved,
/// in the simulator's 8-bit counts around zero (+-127.5 is full scale).
pub fn iq_payload(centre_hz: f64, rate_hz: u32, iq: &[f32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(12 + iq.len() * 2);
    out.extend_from_slice(&centre_hz.to_le_bytes());
    out.extend_from_slice(&rate_hz.to_le_bytes());
    for &v in iq {
        out.extend_from_slice(&((v * 256.0).round().clamp(-32_768.0, 32_767.0) as i16).to_le_bytes());
    }
    out
}

/// Kind 3 payload (int16 LE I,Q) as complex samples, full scale 1.0.
pub fn tx_iq_from_payload(p: &[u8]) -> Vec<C> {
    let v = |a: u8, b: u8| f64::from(i16::from_le_bytes([a, b])) / 32_768.0;
    p.chunks_exact(4).map(|c| C::new(v(c[0], c[1]), v(c[2], c[3]))).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_round_trip() {
        let mut buf = Vec::new();
        write_frame(&mut buf, KIND_JSON, b"{}").unwrap();
        write_frame(&mut buf, KIND_TX_IQ, &[]).unwrap();
        assert_eq!(&buf[..5], &[2, 0, 0, 0, 0]);
        let mut r = &buf[..];
        assert_eq!(read_frame(&mut r).unwrap(), (KIND_JSON, b"{}".to_vec()));
        assert_eq!(read_frame(&mut r).unwrap(), (KIND_TX_IQ, Vec::new()));
        assert!(read_frame(&mut r).is_err());
    }

    #[test]
    fn oversize_frames_are_refused_both_ways() {
        let big = vec![0u8; MAX_PAYLOAD + 1];
        assert!(write_frame(&mut Vec::new(), KIND_IQ, &big).is_err());
        let mut head = ((MAX_PAYLOAD + 1) as u32).to_le_bytes().to_vec();
        head.push(0);
        assert!(read_frame(&mut &head[..]).is_err());
    }

    #[test]
    fn iq_payload_layout_and_scale() {
        let p = iq_payload(7_100_000.0, 768_000, &[-127.5, 127.5, 0.01, 999.0]);
        assert_eq!(f64::from_le_bytes(p[..8].try_into().unwrap()), 7_100_000.0);
        assert_eq!(u32::from_le_bytes(p[8..12].try_into().unwrap()), 768_000);
        let v: Vec<i16> = p[12..].chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]])).collect();
        assert_eq!(v, vec![-32_640, 32_640, 3, 32_767]);
    }

    #[test]
    fn tx_iq_is_signed_16_bit_pairs() {
        assert_eq!(tx_iq_from_payload(&[0, 0x80, 0, 0x40, 7]), vec![C::new(-1.0, 0.5)]);
    }
}
