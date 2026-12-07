// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Length-prefixed frames over a byte stream: a u32 big-endian length, then
//! the payload. A stand-in for WebSocket messages; the payloads stay the same.

use std::io::{self, Read, Write};

/// Largest payload, in bytes, that a frame may carry.
pub const MAX_FRAME: usize = 1 << 20;

pub fn write_frame<W: Write>(w: &mut W, payload: &[u8]) -> io::Result<()> {
    if payload.len() > MAX_FRAME {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "frame payload too large",
        ));
    }
    w.write_all(&(payload.len() as u32).to_be_bytes())?;
    w.write_all(payload)?;
    w.flush()
}

/// Largest frame a client may send to the server. Client messages are tiny
/// (Hello, SetPosition, Tune), so the server accepts far less than `MAX_FRAME`.
pub const MAX_CLIENT_FRAME: usize = 1024;

pub fn read_frame<R: Read>(r: &mut R) -> io::Result<Vec<u8>> {
    read_frame_max(r, MAX_FRAME)
}

/// Read one frame whose declared length must not exceed `max`. The buffer
/// grows only as bytes actually arrive, so a bogus length costs nothing.
pub fn read_frame_max<R: Read>(r: &mut R, max: usize) -> io::Result<Vec<u8>> {
    let mut len_buf = [0u8; 4];
    r.read_exact(&mut len_buf)?;
    let len = u32::from_be_bytes(len_buf) as usize;
    if len > max {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "declared frame length too large",
        ));
    }
    let mut buf = Vec::new();
    r.take(len as u64).read_to_end(&mut buf)?;
    if buf.len() != len {
        return Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "frame truncated",
        ));
    }
    Ok(buf)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn round_trip() {
        let mut v = Vec::new();
        write_frame(&mut v, b"hello").unwrap();
        assert_eq!(v.len(), 9);
        assert_eq!(read_frame(&mut Cursor::new(v)).unwrap(), b"hello");
    }

    #[test]
    fn empty_payload() {
        let mut v = Vec::new();
        write_frame(&mut v, &[]).unwrap();
        assert_eq!(v, vec![0, 0, 0, 0]);
        assert!(read_frame(&mut Cursor::new(v)).unwrap().is_empty());
    }

    #[test]
    fn oversize_write_rejected() {
        let mut v = Vec::new();
        let big = vec![0u8; MAX_FRAME + 1];
        let e = write_frame(&mut v, &big).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::InvalidInput);
        assert!(v.is_empty());
    }

    #[test]
    fn oversize_read_rejected() {
        let hdr = ((MAX_FRAME as u32) + 1).to_be_bytes().to_vec();
        let e = read_frame(&mut Cursor::new(hdr)).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::InvalidData);
    }

    #[test]
    fn max_size_ok() {
        let mut v = Vec::new();
        write_frame(&mut v, &vec![7u8; MAX_FRAME]).unwrap();
        assert_eq!(read_frame(&mut Cursor::new(v)).unwrap().len(), MAX_FRAME);
    }

    #[test]
    fn truncated_stream() {
        let e = read_frame(&mut Cursor::new(vec![0, 0])).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::UnexpectedEof);
        let e = read_frame(&mut Cursor::new(vec![0, 0, 0, 5, 1, 2])).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::UnexpectedEof);
    }

    #[test]
    fn client_limit_rejects_before_reading_payload() {
        let hdr = ((MAX_CLIENT_FRAME as u32) + 1).to_be_bytes().to_vec();
        let e = read_frame_max(&mut Cursor::new(hdr), MAX_CLIENT_FRAME).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::InvalidData);
    }

    #[test]
    fn huge_declared_length_with_short_body_is_eof() {
        let mut v = (MAX_FRAME as u32).to_be_bytes().to_vec();
        v.extend_from_slice(&[1, 2, 3]);
        let e = read_frame(&mut Cursor::new(v)).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::UnexpectedEof);
    }

    #[test]
    fn two_frames_back_to_back() {
        let mut v = Vec::new();
        write_frame(&mut v, b"one").unwrap();
        write_frame(&mut v, b"three").unwrap();
        let mut c = Cursor::new(v);
        assert_eq!(read_frame(&mut c).unwrap(), b"one");
        assert_eq!(read_frame(&mut c).unwrap(), b"three");
        assert!(read_frame(&mut c).is_err());
    }
}
