// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The upload of one own transmission, kept small for the server: downsampled, in 200 ms
//! chunks, sent only while somebody listens. Silent chunks are not sent. `seq` counts every
//! chunk, sent or not, so the gaps keep their length.

use onair_skywave::cplx::C;

use crate::relay::encode_chunk;

const CHUNK_SECS: f64 = 0.2;
/// The server's 64 KiB message limit.
const MAX_CHUNK: usize = 31_250;
/// Below this peak (-80 dBFS) a chunk is silence.
const SILENT: f64 = 1e-4;
const MIN_RATE: f64 = 1000.0;
/// Chunks (2 s) sent before the server has said whether anybody listens, so that the start of a
/// short burst is not lost to the round trip.
const UNCOUNTED: u32 = 10;

/// Samples per chunk at the upload rate; `seq * chunk_len` is a chunk's place in time.
pub fn chunk_len(rate: f64) -> usize {
    ((rate * CHUNK_SECS).round() as usize).clamp(1, MAX_CHUNK)
}

pub struct Upload {
    /// Sample rate of what is sent; goes into `txBegin`.
    pub rate: f64,
    /// Listeners, from the server's `audience` message; `None` until the first one.
    pub audience: Option<u64>,
    step: usize,
    taps: Vec<f64>,
    /// Input not yet consumed by the filter.
    hist: Vec<C>,
    pending: Vec<C>,
    chunk: usize,
    seq: u32,
}

impl Upload {
    pub fn new(sample_rate: f64, bandwidth_hz: f64) -> Upload {
        // The signal may lie on one side of 0 Hz (USB), so half the rate must exceed the bandwidth.
        let step = ((sample_rate / (2.5 * bandwidth_hz).max(MIN_RATE)) as usize).max(1);
        let rate = sample_rate / step as f64;
        // Hamming-windowed sinc, cut off at half the new rate.
        let n = if step == 1 { 1 } else { 16 * step + 1 };
        let mid = (n / 2) as f64;
        let mut taps: Vec<f64> = (0..n)
            .map(|i| {
                let x = std::f64::consts::PI * (i as f64 - mid) / step as f64;
                let sinc = if x == 0.0 { 1.0 } else { x.sin() / x };
                let window = if n == 1 { 1.0 } else { 0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (n - 1) as f64).cos() };
                sinc * window
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        taps.iter_mut().for_each(|t| *t /= sum);
        let chunk = chunk_len(rate);
        Upload { rate, audience: None, step, hist: vec![C::ZERO; n / 2], taps, pending: Vec::new(), chunk, seq: 0 }
    }

    /// The messages to send now.
    pub fn push(&mut self, samples: &[C]) -> Vec<Vec<u8>> {
        self.hist.extend_from_slice(samples);
        let mut at = 0;
        while at + self.taps.len() <= self.hist.len() {
            let mut sum = C::ZERO;
            for (s, t) in self.hist[at..].iter().zip(&self.taps) {
                sum.re += s.re * t;
                sum.im += s.im * t;
            }
            self.pending.push(sum);
            at += self.step;
        }
        self.hist.drain(..at.min(self.hist.len()));
        let mut out = Vec::new();
        while self.pending.len() >= self.chunk {
            out.extend(self.take(self.chunk));
        }
        out
    }

    /// The last, short chunk.
    pub fn finish(&mut self) -> Option<Vec<u8>> {
        let n = self.pending.len();
        (n > 0).then(|| self.take(n)).flatten()
    }

    fn take(&mut self, n: usize) -> Option<Vec<u8>> {
        let listened = self.audience.map_or(self.seq < UNCOUNTED, |n| n > 0);
        let heard = listened && self.pending[..n].iter().any(|c| c.re.abs() > SILENT || c.im.abs() > SILENT);
        let msg = heard.then(|| encode_chunk(self.seq, &self.pending[..n]));
        self.pending.drain(..n);
        self.seq = self.seq.wrapping_add(1);
        msg
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(n: usize, rate: f64, hz: f64) -> Vec<C> {
        (0..n).map(|i| C::cis(std::f64::consts::TAU * hz * i as f64 / rate)).collect()
    }

    fn seq(m: &[u8]) -> u32 {
        u32::from_le_bytes(m[..4].try_into().unwrap())
    }

    #[test]
    fn rate_is_the_lowest_that_holds_the_signal() {
        assert_eq!(Upload::new(48_000.0, 3000.0).rate, 8000.0);
        assert_eq!(Upload::new(48_000.0, 200.0).rate, 1000.0);
        assert_eq!(Upload::new(48_000.0, 30_000.0).rate, 48_000.0);
        // 200 ms, but never over the server's limit.
        assert_eq!(Upload::new(48_000.0, 3000.0).chunk, 1600);
        assert_eq!(Upload::new(625_000.0, 250_000.0).chunk, MAX_CHUNK);
    }

    #[test]
    fn sends_only_heard_and_audible_chunks_and_counts_all() {
        let mut u = Upload::new(48_000.0, 3000.0);
        let loud = tone(9600, 48_000.0, 1000.0);
        u.push(&loud[..48]); // the filter's delay
        u.audience = Some(0);
        assert!(u.push(&loud).is_empty() && u.push(&loud).is_empty(), "nobody listens");
        u.audience = Some(1);
        let got = u.push(&loud);
        assert_eq!(got.len(), 1);
        assert_eq!((got[0].len(), seq(&got[0])), (8 + 3200, 2));
        u.push(&vec![C::ZERO; 9600]); // the filter's tail
        assert!(u.push(&vec![C::ZERO; 9600]).is_empty(), "silence");
        let got = u.push(&[loud.as_slice(), &loud].concat());
        assert!(seq(got.last().unwrap()) >= 5);
        assert!(u.finish().map_or(true, |m| m.len() < 8 + 3200));
    }

    #[test]
    fn the_start_is_sent_before_the_listeners_are_counted() {
        let mut u = Upload::new(48_000.0, 3000.0);
        let sent: Vec<u32> = u.push(&tone(48_000 * 3, 48_000.0, 1000.0)).iter().map(|m| seq(m)).collect();
        assert_eq!(sent, (0..UNCOUNTED).collect::<Vec<_>>());
    }

    #[test]
    fn downsampling_keeps_the_signal_and_removes_what_would_alias() {
        let level = |hz| {
            let mut u = Upload::new(48_000.0, 3000.0);
            u.push(&tone(1200, 48_000.0, hz));
            let p = &u.pending[20..];
            p.iter().map(|c| c.re * c.re + c.im * c.im).sum::<f64>() / p.len() as f64
        };
        assert!((level(3000.0) - 1.0).abs() < 0.05 && (level(-3000.0) - 1.0).abs() < 0.05);
        assert!(level(6000.0) < 1e-4 && level(-7000.0) < 1e-4);
    }
}
