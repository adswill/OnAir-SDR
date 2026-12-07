// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Satellite health and the CW/digital beacon text it transmits.
//!
//! - `orbital_period_secs(alt_km)`: Kepler period of a circular orbit.
//! - `eclipse_fraction(alt_km, beta_deg)`: fraction of the orbit in Earth's
//!   shadow (cylindrical shadow model).
//! - `in_eclipse(alt_km, beta_deg, orbit_phase_deg)`: whether the satellite is
//!   in shadow at a given orbit phase (shadow centred on phase 180 deg).
//! - `Health` / `health(alt_km, beta_deg, unix, orbit_phase_deg, seed)`:
//!   battery voltage 6.8..8.4 V, temperature -5..+25 C, charge percent.
//! - `beacon_cw(call, &Health, uptime_hours)`: CW beacon text.
//! - `beacon_digital(call, &Health, uptime_hours)`: comma separated line for
//!   PSK31/RTTY style telemetry.
//! - `beacon_interval_secs(call_len, wpm)`: CW transmission time plus 20 s gap.
//! - `decode_beacon_cw(text)`: parse our own CW format back into `Health`.
//! - `special_message(day_of_year, seed)`: occasional greeting messages.

use crate::rng::Rng;

const MU_KM3_S2: f64 = 398_600.4418;
const R_EARTH_KM: f64 = 6378.137;

/// Orbital period in seconds of a circular orbit at `alt_km` (Kepler).
pub fn orbital_period_secs(alt_km: f64) -> f64 {
    let a = R_EARTH_KM + alt_km;
    2.0 * std::f64::consts::PI * (a * a * a / MU_KM3_S2).sqrt()
}

/// Fraction of the orbit spent in Earth's shadow, cylindrical shadow model.
///
/// With a = R + h and beta the angle between the orbit plane and the Sun
/// direction, the satellite is in shadow when it is behind Earth within a
/// cylinder of radius R. The fraction is
/// `acos(sqrt(h^2 + 2 R h) / (a cos beta)) / pi`, and it is 0 when
/// `|beta|` exceeds the critical angle `asin(R / a)`.
pub fn eclipse_fraction(alt_km: f64, beta_deg: f64) -> f64 {
    let h = alt_km.max(0.0);
    let a = R_EARTH_KM + h;
    let beta = beta_deg.to_radians();
    let crit = (R_EARTH_KM / a).asin();
    if beta.abs() >= crit {
        return 0.0;
    }
    let x = (h * h + 2.0 * R_EARTH_KM * h).sqrt() / (a * beta.cos());
    x.clamp(-1.0, 1.0).acos() / std::f64::consts::PI
}

fn wrap_phase(p: f64) -> f64 {
    p.rem_euclid(360.0)
}

/// True when the satellite is in Earth's shadow. The shadow is centred on
/// orbit phase 180 deg (phase 0 is the sub-solar point of the orbit).
pub fn in_eclipse(alt_km: f64, beta_deg: f64, orbit_phase_deg: f64) -> bool {
    let f = eclipse_fraction(alt_km, beta_deg);
    if f <= 0.0 {
        return false;
    }
    let p = wrap_phase(orbit_phase_deg);
    let e0 = 180.0 - 180.0 * f;
    let e1 = 180.0 + 180.0 * f;
    p >= e0 && p < e1
}

/// Satellite health snapshot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Health {
    pub battery_v: f64,
    pub temp_c: f64,
    pub solar_ok: bool,
    pub charge_pct: f64,
    pub eclipse: bool,
}

/// Returns (eclipse, progress 0..1 within the current eclipse or sunlit arc,
/// fraction of orbit in eclipse).
fn orbit_state(frac: f64, phase_deg: f64) -> (bool, f64) {
    let p = wrap_phase(phase_deg);
    if frac <= 0.0 {
        return (false, p / 360.0);
    }
    let e0 = 180.0 - 180.0 * frac;
    let e1 = 180.0 + 180.0 * frac;
    if p >= e0 && p < e1 {
        (true, ((p - e0) / (e1 - e0)).clamp(0.0, 1.0))
    } else {
        let t = if p >= e1 { p - e1 } else { p + 360.0 - e1 };
        let len = 360.0 - (e1 - e0);
        (false, (t / len).clamp(0.0, 1.0))
    }
}

/// Health at a given orbit phase. Battery charges in sunlight and discharges
/// during eclipse over the eclipse fraction of the orbit. The seed gives a
/// small fixed temperature offset and a rare solar panel degradation.
pub fn health(alt_km: f64, beta_deg: f64, unix: f64, orbit_phase_deg: f64, seed: u64) -> Health {
    let mut rng = Rng::new(seed ^ 0x5EED_7E1E_0000_0001);
    let offset = rng.uniform() * 4.0 - 2.0;
    let degraded = rng.uniform() < 0.02;

    let frac = eclipse_fraction(alt_km, beta_deg);
    let (ecl, progress) = orbit_state(frac, orbit_phase_deg);

    let peak = if degraded { 0.60 } else { 0.95 };
    let dod = (frac * 0.8).min(0.45);
    let low = peak - dod;
    let soc = if ecl {
        peak - dod * progress
    } else if frac <= 0.0 {
        peak
    } else {
        low + dod * progress
    };
    let soc = soc.clamp(0.0, 1.0);

    let drift = (unix / 86_400.0 * 2.0 * std::f64::consts::PI).sin() * 0.5;
    let t = if ecl {
        12.0 - 15.0 * progress
    } else {
        -3.0 + 25.0 * progress
    };
    let temp_c = (t + offset + drift).clamp(-5.0, 25.0);

    Health {
        battery_v: (6.8 + 1.6 * soc).clamp(6.8, 8.4),
        temp_c,
        solar_ok: !degraded,
        charge_pct: soc * 100.0,
        eclipse: ecl,
    }
}

/// CW beacon, e.g. `DE SKYSAT1 SKYSAT1 BAT 7.8V TMP 12C SUN 87PCT UP 123H K`.
/// The state token is `SUN` or `ECL`.
pub fn beacon_cw(call: &str, h: &Health, uptime_hours: u32) -> String {
    let call = call.to_uppercase();
    format!(
        "DE {c} {c} BAT {:.1}V TMP {:.0}C {} {:.0}PCT UP {}H K",
        h.battery_v,
        h.temp_c,
        if h.eclipse { "ECL" } else { "SUN" },
        h.charge_pct,
        uptime_hours,
        c = call
    )
}

/// Longer telemetry line for PSK31/RTTY style beacons, comma separated fields.
pub fn beacon_digital(call: &str, h: &Health, uptime_hours: u32) -> String {
    format!(
        "DE {},BAT={:.2}V,TMP={:.1}C,SOC={:.1}PCT,SOLAR={},ECL={},UP={}H,73",
        call.to_uppercase(),
        h.battery_v,
        h.temp_c,
        h.charge_pct,
        if h.solar_ok { "OK" } else { "FAULT" },
        if h.eclipse { 1 } else { 0 },
        uptime_hours
    )
}

/// Time to send the CW beacon at `wpm` plus a 20 s gap.
pub fn beacon_interval_secs(call_len: usize, wpm: f64) -> f64 {
    // "DE " + call + " " + call + fixed telemetry body of 37 characters.
    let chars = 3 + 2 * call_len + 1 + 37;
    // About 11 dot units per character on average, dot = 1.2 / wpm seconds.
    let wpm = wpm.max(1.0);
    chars as f64 * 11.0 * 1.2 / wpm + 20.0
}

/// Parse our own CW beacon format. Returns `None` when a field is missing.
/// `solar_ok` is not transmitted in CW and is reported as true.
pub fn decode_beacon_cw(text: &str) -> Option<Health> {
    let toks: Vec<&str> = text.split_whitespace().collect();
    let mut bat = None;
    let mut tmp = None;
    let mut state = None;
    let mut pct = None;
    let mut i = 0;
    while i < toks.len() {
        let t = toks[i].to_uppercase();
        if i + 1 < toks.len() {
            let next = toks[i + 1].to_uppercase();
            match t.as_str() {
                "BAT" => {
                    bat = next.trim_end_matches('V').parse::<f64>().ok();
                    i += 1;
                }
                "TMP" => {
                    tmp = next.trim_end_matches('C').parse::<f64>().ok();
                    i += 1;
                }
                "SUN" | "ECL" => {
                    if let Ok(v) = next.trim_end_matches("PCT").parse::<f64>() {
                        state = Some(t == "ECL");
                        pct = Some(v);
                        i += 1;
                    }
                }
                _ => {}
            }
        }
        i += 1;
    }
    Some(Health {
        battery_v: bat?,
        temp_c: tmp?,
        solar_ok: true,
        charge_pct: pct?,
        eclipse: state?,
    })
}

/// Occasional greeting message, chosen by day of year and seed.
pub fn special_message(day_of_year: u32, seed: u64) -> &'static str {
    const MSGS: [&str; 8] = [
        "HELLO FROM ORBIT",
        "73 TO ALL HAMS",
        "GREETINGS EARTHLINGS",
        "CQ CQ DE SPACE",
        "ALL SYSTEMS NOMINAL",
        "GOOD DX ES 73",
        "CLEAR SKIES BELOW",
        "BEEP BEEP",
    ];
    let mut rng = Rng::new(seed ^ (day_of_year as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
    MSGS[(rng.next_u64() % MSGS.len() as u64) as usize]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn period_iss_like() {
        // Kepler with R = 6378.137 km, mu = 398600.4418: a = 6798.137 km gives
        // T = 5578.2 s (92.97 min). The old 5553..5563 window was the period
        // of a ~408 km orbit, not 420 km.
        let p = orbital_period_secs(420.0);
        assert!(p > 5573.0 && p < 5583.0, "{p}");
    }

    #[test]
    fn eclipse_fraction_values() {
        let f = eclipse_fraction(420.0, 0.0);
        assert!(f > 0.33 && f < 0.40, "{f}");
        assert_eq!(eclipse_fraction(420.0, 75.0), 0.0);
        assert_eq!(eclipse_fraction(420.0, -75.0), 0.0);
        assert!(eclipse_fraction(420.0, 60.0) > 0.0);
    }

    #[test]
    fn in_eclipse_matches_fraction() {
        for &beta in &[0.0, 30.0, 55.0, 65.0, 80.0] {
            let f = eclipse_fraction(420.0, beta);
            let n = 3600;
            let c = (0..n)
                .filter(|i| in_eclipse(420.0, beta, *i as f64 * 360.0 / n as f64))
                .count();
            assert!((c as f64 / n as f64 - f).abs() < 0.02, "beta {beta}");
        }
    }

    #[test]
    fn battery_always_in_range() {
        let mut r = Rng::new(42);
        for _ in 0..5000 {
            let alt = 300.0 + r.uniform() * 1500.0;
            let beta = r.uniform() * 180.0 - 90.0;
            let unix = r.uniform() * 2.0e9;
            let ph = r.uniform() * 720.0 - 180.0;
            let h = health(alt, beta, unix, ph, r.next_u64());
            assert!(h.battery_v >= 6.8 && h.battery_v <= 8.4, "{h:?}");
            assert!(h.temp_c >= -5.0 && h.temp_c <= 25.0, "{h:?}");
            assert!(h.charge_pct >= 0.0 && h.charge_pct <= 100.0);
        }
    }

    #[test]
    fn charge_rises_in_sun_falls_in_eclipse() {
        let mut prev = health(420.0, 0.0, 0.0, 0.0, 7);
        for i in 1..360 {
            let h = health(420.0, 0.0, 0.0, i as f64, 7);
            if h.eclipse == prev.eclipse {
                if h.eclipse {
                    assert!(h.charge_pct < prev.charge_pct, "phase {i}");
                } else {
                    assert!(h.charge_pct > prev.charge_pct, "phase {i}");
                }
            }
            prev = h;
        }
    }

    #[test]
    fn cw_round_trip() {
        let h = health(420.0, 20.0, 1.0e9, 100.0, 3);
        let s = beacon_cw("SKYSAT1", &h, 123);
        assert!(s.starts_with("DE SKYSAT1 SKYSAT1 BAT "), "{s}");
        assert!(s.ends_with("UP 123H K"));
        let d = decode_beacon_cw(&s).unwrap();
        assert!((d.battery_v - h.battery_v).abs() <= 0.051);
        assert!((d.temp_c - h.temp_c).abs() <= 0.51);
        assert!((d.charge_pct - h.charge_pct).abs() <= 0.51);
        assert_eq!(d.eclipse, h.eclipse);
        let spaced = s.replace(' ', "   ");
        assert_eq!(decode_beacon_cw(&spaced).unwrap(), d);
        assert!(decode_beacon_cw("DE X X K").is_none());
    }

    #[test]
    fn cw_round_trip_eclipse_negative_temp() {
        let h = Health { battery_v: 7.1, temp_c: -3.0, solar_ok: true, charge_pct: 40.0, eclipse: true };
        let s = beacon_cw("AB1CD", &h, 5);
        assert!(s.contains("ECL 40PCT"));
        let d = decode_beacon_cw(&s).unwrap();
        assert!(d.eclipse && d.temp_c == -3.0);
    }

    #[test]
    fn digital_and_interval() {
        let h = health(420.0, 0.0, 0.0, 10.0, 1);
        let s = beacon_digital("skysat1", &h, 9);
        assert!(s.contains("SKYSAT1") && s.matches(',').count() >= 5);
        let a = beacon_interval_secs(7, 20.0);
        assert!(a > 20.0 && beacon_interval_secs(7, 10.0) > a);
    }

    #[test]
    fn deterministic_per_seed() {
        let a = health(500.0, 10.0, 5.0e8, 77.0, 9);
        let b = health(500.0, 10.0, 5.0e8, 77.0, 9);
        assert_eq!(a, b);
        assert_eq!(special_message(100, 5), special_message(100, 5));
        assert!(!special_message(100, 5).is_empty());
    }
}
