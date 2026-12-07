// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The CW carrier: OnAir sends only key up and down, so the samples are made here. The
//! carrier sits on the transmit frequency (0 Hz in baseband) with raised-cosine edges.

use std::time::Duration;

use onair_skywave::cplx::C;

const EDGE_SECS: f64 = 0.005;
/// After a stall longer than this the missed time is skipped, not sent in a burst.
const MAX_CATCH_UP_SECS: f64 = 1.0;

pub struct Keyer {
    rate: f64,
    pub down: bool,
    /// Place on the edge: 0 is off, 1 is full carrier.
    level: f64,
    made: u64,
}

impl Keyer {
    pub fn new(rate: f64) -> Keyer {
        Keyer { rate, down: false, level: 0.0, made: 0 }
    }

    /// The samples due `elapsed` after the start of the transmission.
    pub fn until(&mut self, elapsed: Duration) -> Vec<C> {
        let due = (elapsed.as_secs_f64() * self.rate) as u64;
        let n = due.saturating_sub(self.made).min((MAX_CATCH_UP_SECS * self.rate) as u64);
        self.made = self.made.max(due);
        let step = 1.0 / (EDGE_SECS * self.rate);
        (0..n)
            .map(|_| {
                self.level = if self.down { (self.level + step).min(1.0) } else { (self.level - step).max(0.0) };
                C::new(0.5 - 0.5 * (std::f64::consts::PI * self.level).cos(), 0.0)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_a_carrier_with_soft_edges_in_real_time() {
        let mut k = Keyer::new(48_000.0);
        assert!(k.until(Duration::from_millis(10)).iter().all(|c| c.re == 0.0));
        k.down = true;
        let on = k.until(Duration::from_millis(30));
        assert_eq!(on.len(), 960);
        // 5 ms is 240 samples: rising, half way at 120, full after.
        assert!(on[0].re < 0.001 && (on[119].re - 0.5).abs() < 0.01 && on[239].re > 0.999);
        assert!(on[240..].iter().all(|c| c.re == 1.0 && c.im == 0.0));
        assert!(on.windows(2).all(|w| (w[1].re - w[0].re).abs() < 0.01));
        k.down = false;
        let off = k.until(Duration::from_millis(40));
        assert!(off[0].re > 0.999 && off[300..].iter().all(|c| c.re < 1e-9));
        assert!(k.until(Duration::from_secs(60)).len() == 48_000);
        assert!(k.until(Duration::from_secs(60)).is_empty());
    }
}
