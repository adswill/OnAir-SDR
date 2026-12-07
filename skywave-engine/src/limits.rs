// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Pure, clock-injected rate limiting: token buckets, keyed limiters with
//! bounded memory, ban lists and per-key connection caps. Callers pass the
//! current time in seconds, so nothing here reads a clock.

use std::collections::HashMap;
use std::hash::Hash;

/// Sensible default limits for the server.
pub mod defaults {
    /// Sign-ups allowed per window, per IP.
    pub const SIGNUP_PER_IP: f64 = 3.0;
    /// Sign-up window in seconds (one hour).
    pub const SIGNUP_WINDOW_SECS: f64 = 3600.0;
    /// Sign-up refill rate (tokens per second): 3 per hour.
    pub const SIGNUP_REFILL_PER_SEC: f64 = SIGNUP_PER_IP / SIGNUP_WINDOW_SECS;

    /// Messages per second per connection (also the burst capacity).
    pub const MESSAGES_PER_SEC: f64 = 20.0;

    /// Transmit starts per minute per account (also the burst capacity).
    pub const TRANSMIT_STARTS_PER_MIN: f64 = 6.0;
    /// Transmit start refill rate (tokens per second): 6 per minute.
    pub const TRANSMIT_REFILL_PER_SEC: f64 = TRANSMIT_STARTS_PER_MIN / 60.0;

    /// Simultaneous connections per IP.
    pub const CONNECTIONS_PER_IP: usize = 5;

    /// Default bound on tracked keys in a `KeyedLimiter`.
    pub const MAX_KEYS: usize = 10_000;
}

/// A token bucket. Starts full; time never goes backwards.
#[derive(Debug, Clone)]
pub struct TokenBucket {
    capacity: f64,
    refill_per_sec: f64,
    tokens: f64,
    last: Option<f64>,
}

impl TokenBucket {
    pub fn new(capacity: f64, refill_per_sec: f64) -> Self {
        let capacity = if capacity.is_finite() && capacity > 0.0 { capacity } else { 0.0 };
        let refill_per_sec =
            if refill_per_sec.is_finite() && refill_per_sec > 0.0 { refill_per_sec } else { 0.0 };
        TokenBucket { capacity, refill_per_sec, tokens: capacity, last: None }
    }

    /// Tokens available at `now_secs` as (tokens, effective time).
    fn projected(&self, now_secs: f64) -> (f64, f64) {
        match self.last {
            None => (self.tokens, now_secs),
            Some(last) => {
                let now = if now_secs > last { now_secs } else { last };
                let t = (self.tokens + (now - last) * self.refill_per_sec).min(self.capacity);
                (t, now)
            }
        }
    }

    /// Take `cost` tokens if available. A cost above capacity never succeeds.
    pub fn try_take(&mut self, now_secs: f64, cost: f64) -> bool {
        if !now_secs.is_finite() || cost.is_nan() {
            return false;
        }
        let (t, now) = self.projected(now_secs);
        self.tokens = t;
        self.last = Some(now);
        let cost = cost.max(0.0);
        if cost <= self.tokens {
            self.tokens -= cost;
            true
        } else {
            false
        }
    }

    /// Tokens available at `now_secs` (without taking any).
    pub fn tokens(&self, now_secs: f64) -> f64 {
        if !now_secs.is_finite() {
            return self.tokens;
        }
        self.projected(now_secs).0
    }

    fn last_seen(&self) -> f64 {
        self.last.unwrap_or(f64::NEG_INFINITY)
    }
}

/// A per-key token-bucket limiter with a bound on the number of tracked keys.
#[derive(Debug, Clone)]
pub struct KeyedLimiter<K: Eq + Hash + Clone> {
    capacity: f64,
    refill_per_sec: f64,
    max_keys: usize,
    buckets: HashMap<K, TokenBucket>,
}

impl<K: Eq + Hash + Clone> KeyedLimiter<K> {
    pub fn new(capacity: f64, refill_per_sec: f64, max_keys: usize) -> Self {
        KeyedLimiter {
            capacity,
            refill_per_sec,
            max_keys: max_keys.max(1),
            buckets: HashMap::new(),
        }
    }

    /// Number of keys currently tracked.
    pub fn len(&self) -> usize {
        self.buckets.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buckets.is_empty()
    }

    /// Make room for one new key: drop idle full buckets (equivalent to no
    /// entry), then the keys idle the longest.
    fn make_room(&mut self, now_secs: f64) {
        if self.buckets.len() < self.max_keys {
            return;
        }
        let cap = self.capacity;
        self.buckets.retain(|_, b| b.tokens(now_secs) < cap);
        if self.buckets.len() < self.max_keys {
            return;
        }
        let excess = self.buckets.len() - self.max_keys + 1;
        let mut order: Vec<(f64, K)> =
            self.buckets.iter().map(|(k, b)| (b.last_seen(), k.clone())).collect();
        order.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        for (_, k) in order.into_iter().take(excess) {
            self.buckets.remove(&k);
        }
    }

    pub fn allow(&mut self, key: &K, now_secs: f64, cost: f64) -> bool {
        if !self.buckets.contains_key(key) {
            self.make_room(now_secs);
            self.buckets
                .insert(key.clone(), TokenBucket::new(self.capacity, self.refill_per_sec));
        }
        match self.buckets.get_mut(key) {
            Some(b) => b.try_take(now_secs, cost),
            None => false,
        }
    }
}

/// Bans keyed by string (IP, account) until a given time.
#[derive(Debug, Clone, Default)]
pub struct BanList {
    bans: HashMap<String, f64>,
}

impl BanList {
    pub fn new() -> Self {
        Self::default()
    }

    /// Ban `key` until `until_secs`; a longer existing ban is kept.
    pub fn ban(&mut self, key: String, until_secs: f64) {
        let e = self.bans.entry(key).or_insert(until_secs);
        if until_secs > *e {
            *e = until_secs;
        }
    }

    pub fn is_banned(&self, key: &str, now_secs: f64) -> bool {
        self.bans.get(key).map_or(false, |&until| now_secs < until)
    }

    pub fn unban(&mut self, key: &str) {
        self.bans.remove(key);
    }

    /// Drop expired bans.
    pub fn prune(&mut self, now_secs: f64) {
        self.bans.retain(|_, &mut until| now_secs < until);
    }

    pub fn len(&self) -> usize {
        self.bans.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bans.is_empty()
    }
}

/// Caps simultaneous connections per key.
#[derive(Debug, Clone)]
pub struct ConnectionCap {
    max_per_key: usize,
    counts: HashMap<String, usize>,
}

impl ConnectionCap {
    pub fn new(max_per_key: usize) -> Self {
        ConnectionCap { max_per_key, counts: HashMap::new() }
    }

    pub fn try_acquire(&mut self, key: &str) -> bool {
        let n = self.counts.get(key).copied().unwrap_or(0);
        if n >= self.max_per_key {
            return false;
        }
        self.counts.insert(key.to_string(), n + 1);
        true
    }

    /// Release one slot; releasing an unheld key is a no-op.
    pub fn release(&mut self, key: &str) {
        if let Some(n) = self.counts.get_mut(key) {
            if *n <= 1 {
                self.counts.remove(key);
            } else {
                *n -= 1;
            }
        }
    }

    pub fn count(&self, key: &str) -> usize {
        self.counts.get(key).copied().unwrap_or(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bucket_empties_then_refills() {
        let mut b = TokenBucket::new(3.0, 1.0);
        assert!(b.try_take(0.0, 1.0));
        assert!(b.try_take(0.0, 1.0));
        assert!(b.try_take(0.0, 1.0));
        assert!(!b.try_take(0.0, 1.0));
        assert!(!b.try_take(0.5, 1.0));
        assert!(b.try_take(1.0, 1.0));
        assert!(!b.try_take(1.0, 1.0));
        assert!((b.tokens(2.5) - 1.5).abs() < 1e-9);
    }

    #[test]
    fn bucket_capped_at_capacity() {
        let mut b = TokenBucket::new(2.0, 10.0);
        assert!(b.try_take(0.0, 2.0));
        assert!((b.tokens(1000.0) - 2.0).abs() < 1e-9);
        assert!(b.try_take(1000.0, 2.0));
        assert!(!b.try_take(1000.0, 1.0));
    }

    #[test]
    fn cost_above_capacity_never_allowed() {
        let mut b = TokenBucket::new(2.0, 10.0);
        assert!(!b.try_take(0.0, 3.0));
        assert!(!b.try_take(1e6, 3.0));
        assert!(b.try_take(1e6, 2.0));
    }

    #[test]
    fn time_going_backwards_is_ignored() {
        let mut b = TokenBucket::new(2.0, 1.0);
        assert!(b.try_take(100.0, 2.0));
        assert!(!b.try_take(50.0, 1.0));
        assert!(b.tokens(0.0) < 1e-9);
        assert!(b.try_take(101.0, 1.0));
    }

    #[test]
    fn keyed_limiter_separates_keys() {
        let mut l: KeyedLimiter<String> = KeyedLimiter::new(1.0, 0.0, 10);
        let a = "a".to_string();
        let b = "b".to_string();
        assert!(l.allow(&a, 0.0, 1.0));
        assert!(!l.allow(&a, 0.0, 1.0));
        assert!(l.allow(&b, 0.0, 1.0));
    }

    #[test]
    fn keyed_limiter_eviction_bounds_memory() {
        let mut l: KeyedLimiter<u32> = KeyedLimiter::new(5.0, 0.1, 100);
        for i in 0..10_000u32 {
            assert!(l.allow(&i, i as f64 * 0.001, 1.0));
            assert!(l.len() <= 100);
        }
        assert!(l.len() <= 100);
        assert!(!l.is_empty());
    }

    #[test]
    fn keyed_limiter_drops_idle_full_buckets_first() {
        let mut l: KeyedLimiter<u32> = KeyedLimiter::new(2.0, 1.0, 2);
        assert!(l.allow(&1, 0.0, 1.0));
        assert!(l.allow(&2, 0.0, 1.0));
        // By t=100 both are full again; inserting 3 evicts them.
        assert!(l.allow(&3, 100.0, 1.0));
        assert_eq!(l.len(), 1);
    }

    #[test]
    fn ban_expires() {
        let mut b = BanList::new();
        b.ban("1.2.3.4".to_string(), 10.0);
        assert!(b.is_banned("1.2.3.4", 5.0));
        assert!(!b.is_banned("1.2.3.4", 10.0));
        assert!(!b.is_banned("other", 5.0));
        b.prune(11.0);
        assert!(b.is_empty());
        b.ban("x".to_string(), 100.0);
        b.ban("x".to_string(), 50.0);
        assert!(b.is_banned("x", 60.0));
        b.unban("x");
        assert!(!b.is_banned("x", 60.0));
    }

    #[test]
    fn connection_cap_acquire_release_underflow() {
        let mut c = ConnectionCap::new(2);
        assert!(c.try_acquire("ip"));
        assert!(c.try_acquire("ip"));
        assert!(!c.try_acquire("ip"));
        assert!(c.try_acquire("other"));
        c.release("ip");
        assert!(c.try_acquire("ip"));
        c.release("ip");
        c.release("ip");
        c.release("ip");
        c.release("never-seen");
        assert_eq!(c.count("ip"), 0);
        assert!(c.try_acquire("ip"));
        assert!(c.try_acquire("ip"));
        assert!(!c.try_acquire("ip"));
    }

    #[test]
    fn defaults_are_sane() {
        assert!((defaults::SIGNUP_REFILL_PER_SEC * 3600.0 - 3.0).abs() < 1e-9);
        assert!((defaults::TRANSMIT_REFILL_PER_SEC * 60.0 - 6.0).abs() < 1e-9);
        assert_eq!(defaults::CONNECTIONS_PER_IP, 5);
    }
}
