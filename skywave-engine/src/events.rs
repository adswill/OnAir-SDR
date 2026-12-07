// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Teachable, testable scenarios for the simulated world.
//!
//! API SUMMARY
//! - [`Scenario`]: name, description, [`SpaceWeatherTimeline`], bot activity
//!   scale, sporadic-E boost and free-form notes.
//! - [`all`]: the ten built-in scenarios. [`by_name`]: case-insensitive lookup.
//! - [`SpaceWeatherTimeline::at`]: piecewise-linear space weather at
//!   `t_secs_since_start`. Knots are documented at [`SpaceWeatherTimeline::geomagnetic_storm`]
//!   and [`SpaceWeatherTimeline::x_class_flare`].
//! - [`SpaceWeatherTimeline::real_time_for`]: solar cycle model for a date.
//! - [`Scenario::space_at`], [`Scenario::describe_for_learner`],
//!   [`Scenario::lesson_steps`] returning [`LessonStep`] (3 to 5 per scenario).

use crate::real::solar_cycle;
use crate::spaceweather::{k_to_a, FlareClass, SpaceWeather};

const HOUR: f64 = 3600.0;
const SEED: u64 = 0x0A1B_5C7E;

/// One point of a piecewise-linear space weather timeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Knot {
    /// Seconds since scenario start.
    pub t: f64,
    pub sfi: f64,
    pub k: f64,
    /// Flare class and hours until it ends, if a flare is in progress.
    pub flare: Option<(FlareClass, f64)>,
}

/// Solar-cycle driven (real calendar date) variant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RealDate {
    pub year: i32,
    pub day_of_year: u32,
    pub seed: u64,
}

/// Space weather over time. Either knots, or a real calendar date.
#[derive(Debug, Clone, PartialEq)]
pub struct SpaceWeatherTimeline {
    pub knots: Vec<Knot>,
    pub real: Option<RealDate>,
}

fn knot(t: f64, sfi: f64, k: f64) -> Knot {
    Knot { t, sfi, k, flare: None }
}

fn is_leap(y: i32) -> bool {
    (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
}

impl SpaceWeatherTimeline {
    /// Constant conditions.
    pub fn constant(sfi: f64, k: f64) -> Self {
        SpaceWeatherTimeline { knots: vec![knot(0.0, sfi, k)], real: None }
    }

    /// Solar cycle model for a given date (day-of-year, 1-based).
    pub fn real_time_for(year: i32, day_of_year: u32) -> Self {
        SpaceWeatherTimeline {
            knots: Vec::new(),
            real: Some(RealDate { year, day_of_year: day_of_year.max(1), seed: SEED }),
        }
    }

    /// Solar cycle model for today (UTC, from the system clock).
    pub fn real_time_now() -> Self {
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        let days = secs.div_euclid(86_400);
        // Civil-from-days (Howard Hinnant).
        let z = days + 719_468;
        let era = z.div_euclid(146_097);
        let doe = z.rem_euclid(146_097);
        let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
        let doy_mar = doe - (365 * yoe + yoe / 4 - yoe / 100);
        let mp = (5 * doy_mar + 2) / 153;
        let m = if mp < 10 { mp + 3 } else { mp - 9 };
        let mut y = (yoe + era * 400) as i32;
        if m <= 2 {
            y += 1;
        }
        const CUM: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
        let d = (doy_mar - (153 * mp + 2) / 5 + 1) as u32;
        let mut doy = CUM[(m - 1) as usize] + d;
        if m > 2 && is_leap(y) {
            doy += 1;
        }
        Self::real_time_for(y, doy)
    }

    /// Geomagnetic storm knots (hours since onset): K 3 at 0 h, ramps to K 8
    /// at 6 h, recovers linearly to K 2.5 at 24 h. SFI 140 throughout.
    pub fn geomagnetic_storm() -> Self {
        SpaceWeatherTimeline {
            knots: vec![
                knot(0.0, 140.0, 3.0),
                knot(6.0 * HOUR, 140.0, 8.0),
                knot(24.0 * HOUR, 140.0, 2.5),
            ],
            real: None,
        }
    }

    /// X-class flare knots: at 0 s an X flare with end 2.0 h, which maps to an
    /// absorption factor of 5.0 on the day side; end hours fall linearly to 0
    /// at 40 min (factor 3.0). At 40 min the flare ends (step to factor 1.0)
    /// and conditions are normal (SFI 150, K 2) afterwards.
    pub fn x_class_flare() -> Self {
        let flare = |h: f64| Some((FlareClass::X, h));
        SpaceWeatherTimeline {
            knots: vec![
                Knot { t: 0.0, sfi: 150.0, k: 2.0, flare: flare(2.0) },
                Knot { t: 2400.0, sfi: 150.0, k: 2.0, flare: flare(0.0) },
                Knot { t: 2400.0, sfi: 150.0, k: 2.0, flare: None },
            ],
            real: None,
        }
    }

    /// Space weather at `t_secs_since_start` (clamped to the first knot).
    pub fn at(&self, t_secs_since_start: f64) -> SpaceWeather {
        let t = if t_secs_since_start.is_finite() { t_secs_since_start } else { 0.0 };
        if let Some(r) = self.real {
            let mut doy = r.day_of_year;
            let mut year = r.year;
            doy += (t.max(0.0) / 86_400.0).floor() as u32;
            loop {
                let len = if is_leap(year) { 366 } else { 365 };
                if doy <= len {
                    break;
                }
                doy -= len;
                year += 1;
            }
            let k = solar_cycle::k_index_climatology(doy, r.seed);
            return SpaceWeather {
                sfi: solar_cycle::sfi_for(year, doy, r.seed),
                k_index: k,
                a_index: k_to_a(k),
                flare_class: None,
                flare_end_hours: 0.0,
            };
        }
        let ks = &self.knots;
        let Some(first) = ks.first() else {
            return SpaceWeather::default();
        };
        let idx = ks.iter().rposition(|n| n.t <= t).unwrap_or(0);
        let a = if t < first.t { first } else { &ks[idx] };
        let make = |sfi: f64, k: f64, flare: Option<(FlareClass, f64)>| SpaceWeather {
            sfi,
            k_index: k,
            a_index: k_to_a(k),
            flare_class: flare.map(|f| f.0),
            flare_end_hours: flare.map(|f| f.1).unwrap_or(0.0),
        };
        if idx + 1 >= ks.len() || t < first.t {
            return make(a.sfi, a.k, a.flare);
        }
        let b = &ks[idx + 1];
        let dt = b.t - a.t;
        let f = if dt > 0.0 { ((t - a.t) / dt).clamp(0.0, 1.0) } else { 0.0 };
        let lerp = |x: f64, y: f64| x + (y - x) * f;
        let flare = match (a.flare, b.flare) {
            (Some((c, ha)), Some((_, hb))) => Some((c, lerp(ha, hb))),
            (fa, _) => fa,
        };
        make(lerp(a.sfi, b.sfi), lerp(a.k, b.k), flare)
    }
}

/// One step of a guided lesson.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LessonStep {
    pub title: &'static str,
    pub instruction: &'static str,
    pub expected: &'static str,
}

fn step(title: &'static str, instruction: &'static str, expected: &'static str) -> LessonStep {
    LessonStep { title, instruction, expected }
}

/// A named scenario for teaching and testing.
#[derive(Debug, Clone, PartialEq)]
pub struct Scenario {
    pub name: &'static str,
    pub description: &'static str,
    pub space: SpaceWeatherTimeline,
    /// Multiplier on simulated station activity (1.0 = normal).
    pub bot_activity_scale: f64,
    /// Multiplier on sporadic-E cloud strength (1.0 = normal).
    pub es_boost: f64,
    pub notes: Vec<&'static str>,
}

fn sc(
    name: &'static str,
    description: &'static str,
    space: SpaceWeatherTimeline,
    bot_activity_scale: f64,
    es_boost: f64,
    notes: Vec<&'static str>,
) -> Scenario {
    Scenario { name, description, space, bot_activity_scale, es_boost, notes }
}

/// All built-in scenarios.
pub fn all() -> Vec<Scenario> {
    use SpaceWeatherTimeline as T;
    vec![
        sc(
            "Real time",
            "Solar cycle model for the current date.",
            T::real_time_now(),
            1.0,
            1.0,
            vec!["Conditions follow the smoothed sunspot cycle with 27-day recurrence."],
        ),
        sc(
            "Quiet sun",
            "Solar minimum: SFI 70, K 1. Only the low bands are reliable.",
            T::constant(70.0, 1.0),
            1.0,
            1.0,
            vec!["10 m and 12 m stay mostly closed.", "80 m and 40 m shine at night."],
        ),
        sc(
            "Solar maximum",
            "SFI 220, K 2. Strong day bands up to 28 MHz and beyond.",
            T::constant(220.0, 2.0),
            1.0,
            1.0,
            vec!["10 m and 6 m can open for worldwide DX.", "Low bands carry more absorption by day."],
        ),
        sc(
            "Geomagnetic storm",
            "K ramps from 3 to 8 over 6 hours and recovers over 18 hours.",
            T::geomagnetic_storm(),
            0.8,
            1.0,
            vec![
                "Polar absorption and aurora flutter rise with K.",
                "MUF is depressed at high and mid latitudes.",
            ],
        ),
        sc(
            "X-class flare",
            "Sudden blackout on the day side: absorption factor 5 decaying over 40 minutes.",
            T::x_class_flare(),
            1.0,
            1.0,
            vec!["Only the sunlit hemisphere is affected.", "After 40 minutes conditions are normal."],
        ),
        sc(
            "Summer sporadic E",
            "Es clouds are boosted: short-skip openings on 10 m, 6 m and 2 m.",
            T::constant(110.0, 2.0),
            1.0,
            3.0,
            vec!["Openings are patchy and can vanish in minutes."],
        ),
        sc(
            "Winter DX night",
            "Long winter night, quiet atmosphere: low band lore at its best.",
            T::constant(100.0, 0.5),
            1.0,
            0.3,
            vec!["160 m and 80 m DX with low static noise.", "Gray line paths are strongest at dawn and dusk."],
        ),
        sc(
            "Contest weekend",
            "Bot activity 2.5x on the contest bands, more CW and SSB.",
            T::constant(130.0, 2.0),
            2.5,
            1.0,
            vec!["The 80 m, 40 m, 20 m, 15 m and 10 m bands are crowded.", "Expect heavy QRM."],
        ),
        sc(
            "Field Day",
            "Many low-power portable stations operating from fields.",
            T::constant(120.0, 2.0),
            1.6,
            1.0,
            vec!["Most stations run 5 W to 100 W on battery or generator."],
        ),
        sc(
            "Meteor shower",
            "Geminids ZHR boost: brief meteor scatter pings on 6 m and 2 m.",
            T::constant(110.0, 2.0),
            1.0,
            1.0,
            vec!["Pings last fractions of a second to a few seconds.", "Best before dawn."],
        ),
    ]
}

/// Look up a scenario by name (case-insensitive, trimmed).
pub fn by_name(name: &str) -> Option<Scenario> {
    let n = name.trim().to_ascii_lowercase();
    all().into_iter().find(|s| s.name.to_ascii_lowercase() == n)
}

impl Scenario {
    /// Space weather at `t` seconds since the scenario started.
    pub fn space_at(&self, t: f64) -> SpaceWeather {
        self.space.at(t)
    }

    /// Plain-words "what to try" lesson.
    pub fn describe_for_learner(&self) -> String {
        let what = match self.name {
            "Geomagnetic storm" => {
                "Listen to the 20 m polar paths fade into noise as K climbs, and hear 10 m close completely. \
                 Signals on auroral paths warble. After about 6 hours the storm peaks, then slowly recovers."
            }
            "X-class flare" => {
                "Tune the 20 m beacon on the day side: it vanishes at flare onset and creeps back over about \
                 40 minutes. Night-side paths do not care."
            }
            "Quiet sun" => "Try 10 m and 15 m: silence. Move down to 40 m and 80 m for night DX.",
            "Solar maximum" => "Try 10 m by day: strong stations from across the world. Check 6 m too.",
            "Summer sporadic E" => "Scan 10 m and 6 m: short-skip signals pop up and vanish within minutes.",
            "Winter DX night" => "Tune 80 m and 160 m after dark: faint DX stands out over very low noise.",
            "Contest weekend" => "Tune the contest bands: dense CW and SSB, callers stacked on one another.",
            "Field Day" => "Tune 40 m and 20 m: many weak portable stations calling CQ.",
            "Meteor shower" => "Watch 6 m for brief pings of distant stations, strongest before dawn.",
            _ => "Explore the bands and compare what you hear with the day, night and season.",
        };
        format!("{}. {} {}", self.name, self.description, what)
    }

    /// Guided lesson, 3 to 5 steps.
    pub fn lesson_steps(&self) -> Vec<LessonStep> {
        match self.name {
            "Geomagnetic storm" => vec![
                step("Baseline", "Tune the 20 m polar path at storm onset (K 3).", "Signals are workable."),
                step("Watch it fade", "Keep listening for 6 simulated hours as K rises to 8.", "The polar path fades under noise and flutter."),
                step("Check 10 m", "Switch to 10 m at the peak.", "The band is closed: MUF is depressed."),
                step("Recovery", "Keep listening through hour 24.", "K falls below 3 and the paths return."),
            ],
            "X-class flare" => vec![
                step("Find the beacon", "Tune the 20 m beacon on the day side before the flare.", "A strong steady signal."),
                step("Blackout", "Start the flare and listen.", "The beacon vanishes at once (absorption factor 5)."),
                step("Night side", "Switch to a night-side path.", "Unaffected by the flare."),
                step("Recovery", "Wait 40 minutes.", "The beacon returns as absorption decays."),
            ],
            "Quiet sun" => vec![
                step("Try 10 m", "Tune 10 m by day.", "Only noise."),
                step("Go low", "Tune 40 m at night.", "Long-distance signals."),
                step("Compare", "Open the prediction chart.", "MUF stays low all day."),
            ],
            "Solar maximum" => vec![
                step("Open 10 m", "Tune 10 m at midday.", "Strong DX stations."),
                step("Try 6 m", "Scan the bottom of 6 m.", "Occasional F2 openings."),
                step("Compare", "Check the prediction chart.", "MUF above 28 MHz for hours."),
            ],
            "Summer sporadic E" => vec![
                step("Scan 10 m", "Slowly tune 10 m by day.", "Short-skip signals appear."),
                step("Move up", "Try 6 m and 2 m.", "Es clouds may carry them further."),
                step("Watch it vanish", "Stay tuned a few minutes.", "The opening drifts away."),
            ],
            "Winter DX night" => vec![
                step("Go low", "Tune 80 m after dark.", "Low noise floor."),
                step("Find DX", "Listen near the gray line.", "Faint long-haul signals."),
                step("Try 160 m", "Switch to 160 m.", "Rare DX, with patience."),
            ],
            "Contest weekend" => vec![
                step("Tune CW", "Tune 40 m CW.", "A dense wall of signals."),
                step("Tune SSB", "Tune 20 m SSB.", "Many callers stacked."),
                step("Compare", "Switch to a non-contest band.", "Much quieter."),
            ],
            "Field Day" => vec![
                step("Tune 40 m", "Tune 40 m SSB.", "Many portable stations."),
                step("Weak signals", "Listen for weak callers.", "Low power means low S-meter."),
                step("Work one", "Call a portable station.", "A short exchange."),
            ],
            "Meteor shower" => vec![
                step("Tune 6 m", "Tune 6 m before dawn.", "A quiet band."),
                step("Wait for pings", "Listen for 10 minutes.", "Brief bursts of distant stations."),
                step("Log them", "Note each ping's length.", "Most last under a second."),
            ],
            _ => vec![
                step("Day check", "Tune 20 m in daylight.", "Moderate DX."),
                step("Night check", "Tune 40 m at night.", "Longer paths."),
                step("Compare", "Open the prediction chart.", "MUF follows the sun."),
            ],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unique_names_and_lookup() {
        let all = all();
        assert_eq!(all.len(), 10);
        let mut names: Vec<_> = all.iter().map(|s| s.name).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), 10);
        assert!(by_name("  x-CLASS flare ").is_some());
        assert!(by_name("nope").is_none());
    }

    #[test]
    fn storm_peaks_and_recovers() {
        let s = by_name("Geomagnetic storm").unwrap();
        let mut peak = 0.0f64;
        let mut t = 0.0;
        while t <= 24.0 * HOUR {
            peak = peak.max(s.space_at(t).k_index);
            t += 60.0;
        }
        assert!((peak - 8.0).abs() < 1e-9);
        assert!(s.space_at(24.0 * HOUR).k_index < 3.0);
        assert!(s.space_at(48.0 * HOUR).k_index < 3.0);
    }

    #[test]
    fn flare_decays_monotonically() {
        let s = by_name("X-class flare").unwrap();
        let f0 = s.space_at(0.0).absorption_factor(true, 40.0);
        assert!((f0 - 5.0).abs() < 1e-9);
        let mut prev = f0;
        let mut t = 0.0;
        while t <= 3600.0 {
            let f = s.space_at(t).absorption_factor(true, 40.0);
            assert!(f <= prev + 1e-12, "t={t}");
            prev = f;
            t += 10.0;
        }
        assert_eq!(s.space_at(2400.0).absorption_factor(true, 40.0), 1.0);
        assert_eq!(s.space_at(1000.0).absorption_factor(false, 40.0), 1.0);
    }

    #[test]
    fn real_time_follows_solar_cycle() {
        let tl = SpaceWeatherTimeline::real_time_for(2026, 200);
        let w = tl.at(0.0);
        assert_eq!(w.sfi, solar_cycle::sfi_for(2026, 200, SEED));
        assert_eq!(w.k_index, solar_cycle::k_index_climatology(200, SEED));
        let next = tl.at(86_400.0);
        assert_eq!(next.sfi, solar_cycle::sfi_for(2026, 201, SEED));
        let now = by_name("Real time").unwrap().space_at(0.0);
        assert!((65.0..=300.0).contains(&now.sfi));
    }

    #[test]
    fn contest_scale_and_fixed_scenarios() {
        assert!(by_name("Contest weekend").unwrap().bot_activity_scale > 1.0);
        let q = by_name("Quiet sun").unwrap().space_at(5.0);
        assert_eq!((q.sfi, q.k_index), (70.0, 1.0));
        let m = by_name("Solar maximum").unwrap().space_at(5.0);
        assert_eq!((m.sfi, m.k_index), (220.0, 2.0));
        assert!(by_name("Summer sporadic E").unwrap().es_boost > 1.0);
    }

    #[test]
    fn lessons_have_3_to_5_steps() {
        for s in all() {
            let n = s.lesson_steps().len();
            assert!((3..=5).contains(&n), "{}", s.name);
            assert!(!s.describe_for_learner().is_empty());
        }
        assert!(by_name("Geomagnetic storm").unwrap().describe_for_learner().contains("20 m"));
    }

    #[test]
    fn timeline_is_continuous() {
        let tl = SpaceWeatherTimeline::geomagnetic_storm();
        let mut prev = tl.at(0.0);
        let mut t = 1.0;
        // Steepest ramp is K 3 -> 8 over 6 h = 0.00023 K/s, so a 60 s step
        // moves K by 0.0139, over the 0.01 bound; 10 s steps move it 0.0023.
        while t <= 25.0 * HOUR {
            let w = tl.at(t);
            assert!((w.k_index - prev.k_index).abs() < 0.01, "t={t}");
            assert!((w.sfi - prev.sfi).abs() < 0.01);
            prev = w;
            t += 10.0;
        }
        // Clamped before start.
        assert_eq!(tl.at(-5.0), tl.at(0.0));
    }
}
