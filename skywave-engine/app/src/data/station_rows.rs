// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Plain station rows for the Band activity panel, the Receiver panel and the
//! map, so every place a station appears can say where it is.
//!
//! - [`StationRow`]: call, name, city, country (code and name), grid, lat/lon,
//!   frequency, mode, SNR, power, plus operator, antenna and schedule text.
//! - [`PathInfo`] / [`path_info`]: distance (km), bearing (degrees) and
//!   short path or long path from the player's QTH to a row.
//! - [`place_of`]: nearest known city to a lat/lon, never "unknown".
//! - [`rows_for_links`]: builds rows from the stations the engine hears.
//! - [`nearest_in_passband`], [`now_receiving`]: receiver line text.
//! - [`s_meter`]: "S7", "S9+10" from an SNR.

use onair_skywave::geo::{great_circle_km, LatLon};
use onair_skywave::link::Link;
use onair_skywave::longpath::{long_path_bearing_deg, long_path_km, short_path_bearing_deg};
use onair_skywave::reports::grid_square;
use onair_skywave::stations::{default_stations, Modulation, Station};

/// Noise floor in a 2.5 kHz bandwidth at the antenna, dBW (about -174 dBW/Hz
/// plus 34 dB bandwidth plus 10 dB receiver and band noise). SNR = power - this.
const NOISE_FLOOR_DBW: f64 = -130.0;
/// Short path distance (km) beyond which the long path is shown.
const LONG_PATH_ABOVE_KM: f64 = 18_000.0;
/// A station farther than this from the nearest listed city is "near" it.
const NEAR_KM: f64 = 150.0;

/// One station with its real place.
#[derive(Clone, Debug, PartialEq)]
pub struct StationRow {
    pub call: String,
    pub name: String,
    pub city: String,
    pub country_code: String,
    pub country: String,
    pub grid: String,
    pub lat: f64,
    pub lon: f64,
    pub freq_hz: f64,
    pub mode: String,
    pub snr_db: f64,
    pub power_w: f64,
    pub operator: String,
    pub antenna: String,
    pub schedule: String,
}

impl StationRow {
    pub fn pos(&self) -> LatLon {
        LatLon::new(self.lat, self.lon)
    }

    /// "Paris, France (FR)".
    pub fn place_text(&self) -> String {
        format!("{}, {} ({})", self.city, self.country, self.country_code)
    }
}

/// Distance, bearing and path kind from the player to a station.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathInfo {
    pub distance_km: f64,
    pub bearing_deg: f64,
    pub long_path: bool,
}

impl PathInfo {
    pub fn path_name(&self) -> &'static str {
        if self.long_path {
            "long path"
        } else {
            "short path"
        }
    }

    /// "5214 km at 087° SP".
    pub fn text(&self) -> String {
        format!(
            "{:.0} km at {:03.0}\u{b0} {}",
            self.distance_km,
            self.bearing_deg,
            if self.long_path { "LP" } else { "SP" }
        )
    }
}

/// Distance, bearing and path kind from `me` to `row`. Beyond 18000 km the long
/// path is the one shown (its distance and bearing).
pub fn path_info(me: LatLon, row: &StationRow) -> PathInfo {
    let to = row.pos();
    let short = great_circle_km(me, to);
    if short > LONG_PATH_ABOVE_KM {
        PathInfo { distance_km: long_path_km(short), bearing_deg: long_path_bearing_deg(me, to), long_path: true }
    } else {
        PathInfo { distance_km: short, bearing_deg: short_path_bearing_deg(me, to), long_path: false }
    }
}

/// (city, country code, country, lat, lon)
const CITIES: &[(&str, &str, &str, f64, f64)] = &[
    ("London", "GB", "United Kingdom", 51.51, -0.13),
    ("Paris", "FR", "France", 48.86, 2.35),
    ("Berlin", "DE", "Germany", 52.52, 13.40),
    ("Frankfurt", "DE", "Germany", 50.11, 8.68),
    ("Madrid", "ES", "Spain", 40.42, -3.70),
    ("Rome", "IT", "Italy", 41.90, 12.50),
    ("Amsterdam", "NL", "Netherlands", 52.37, 4.90),
    ("Vienna", "AT", "Austria", 48.21, 16.37),
    ("Warsaw", "PL", "Poland", 52.23, 21.01),
    ("Stockholm", "SE", "Sweden", 59.33, 18.07),
    ("Oslo", "NO", "Norway", 59.91, 10.75),
    ("Helsinki", "FI", "Finland", 60.17, 24.94),
    ("Vilnius", "LT", "Lithuania", 54.69, 25.28),
    ("Moscow", "RU", "Russia", 55.75, 37.62),
    ("Novosibirsk", "RU", "Russia", 55.03, 82.92),
    ("Vladivostok", "RU", "Russia", 43.12, 131.89),
    ("Athens", "GR", "Greece", 37.98, 23.73),
    ("Istanbul", "TR", "Turkey", 41.01, 28.98),
    ("Cairo", "EG", "Egypt", 30.04, 31.24),
    ("Lagos", "NG", "Nigeria", 6.52, 3.38),
    ("Nairobi", "KE", "Kenya", -1.29, 36.82),
    ("Johannesburg", "ZA", "South Africa", -26.20, 28.05),
    ("Dubai", "AE", "United Arab Emirates", 25.20, 55.27),
    ("Delhi", "IN", "India", 28.61, 77.21),
    ("Mumbai", "IN", "India", 19.08, 72.88),
    ("Bangkok", "TH", "Thailand", 13.76, 100.50),
    ("Singapore", "SG", "Singapore", 1.35, 103.82),
    ("Beijing", "CN", "China", 39.90, 116.41),
    ("Shanghai", "CN", "China", 31.23, 121.47),
    ("Seoul", "KR", "South Korea", 37.57, 126.98),
    ("Tokyo", "JP", "Japan", 35.68, 139.69),
    ("Sydney", "AU", "Australia", -33.87, 151.21),
    ("Perth", "AU", "Australia", -31.95, 115.86),
    ("Auckland", "NZ", "New Zealand", -36.85, 174.76),
    ("Honolulu", "US", "United States", 21.31, -157.86),
    ("Anchorage", "US", "United States", 61.22, -149.90),
    ("Los Angeles", "US", "United States", 34.05, -118.24),
    ("Denver", "US", "United States", 39.74, -104.99),
    ("Chicago", "US", "United States", 41.88, -87.63),
    ("New York", "US", "United States", 40.71, -74.01),
    ("Miami", "US", "United States", 25.76, -80.19),
    ("Toronto", "CA", "Canada", 43.65, -79.38),
    ("Vancouver", "CA", "Canada", 49.28, -123.12),
    ("Mexico City", "MX", "Mexico", 19.43, -99.13),
    ("Havana", "CU", "Cuba", 23.11, -82.37),
    ("Bogota", "CO", "Colombia", 4.71, -74.07),
    ("Lima", "PE", "Peru", -12.05, -77.04),
    ("Sao Paulo", "BR", "Brazil", -23.55, -46.63),
    ("Buenos Aires", "AR", "Argentina", -34.60, -58.38),
    ("Santiago", "CL", "Chile", -33.45, -70.67),
];

/// Nearest listed city to `pos` as (city, code, country). Far from every city it
/// reads "near <city>". Never empty.
pub fn place_of(pos: LatLon) -> (String, String, String) {
    let mut best = &CITIES[0];
    let mut best_km = f64::MAX;
    for c in CITIES {
        let d = great_circle_km(pos, LatLon::new(c.3, c.4));
        if d < best_km {
            best_km = d;
            best = c;
        }
    }
    let city = if best_km > NEAR_KM { format!("near {}", best.0) } else { best.0.to_string() };
    (city, best.1.to_string(), best.2.to_string())
}

pub fn mode_name(m: &Modulation) -> &'static str {
    match m {
        Modulation::Am { .. } => "AM",
        Modulation::Cw { .. } => "CW",
        Modulation::Carrier => "Carrier",
    }
}

/// Row for one core station heard at `rx_power_dbw` (None: SNR 0 dB).
pub fn from_station(s: &Station, rx_power_dbw: Option<f64>) -> StationRow {
    let (city, cc, country) = place_of(s.pos);
    let mode = mode_name(&s.modulation);
    StationRow {
        call: s.name.clone(),
        name: format!("{} {} transmitter", city.trim_start_matches("near "), mode),
        city,
        country_code: cc,
        country,
        grid: grid_square(s.pos),
        lat: s.pos.lat_deg,
        lon: s.pos.lon_deg,
        freq_hz: s.freq_hz,
        mode: mode.to_string(),
        snr_db: rx_power_dbw.map_or(0.0, |p| p - NOISE_FLOOR_DBW),
        power_w: s.power_w,
        operator: "OnAir Skywave simulator".to_string(),
        antenna: "Isotropic (simulated)".to_string(),
        schedule: "On air continuously (simulated)".to_string(),
    }
}

/// SNR (dB) of a signal received at `rx_power_dbw`.
pub fn snr_for(rx_power_dbw: f64) -> f64 {
    rx_power_dbw - NOISE_FLOOR_DBW
}

/// The band station and its table row for one real transmission on air.
pub fn from_world(tx: &onair_skywave::worldstations::ActiveTx) -> (Station, StationRow) {
    let st = onair_skywave::worldstations::to_station(tx);
    let s = tx.station;
    let mut r = from_station(&st, None);
    r.call = s.id.to_string();
    r.name = s.name.to_string();
    r.city = s.city.to_string();
    r.country_code = s.country_iso.to_string();
    r.country = s.country.to_string();
    r.mode = format!("{:?}", tx.mode).to_uppercase();
    r.power_w = tx.power_kw * 1000.0;
    r.operator = s.operator.to_string();
    r.antenna = s.antenna.to_string();
    r.schedule = s.purpose.to_string();
    (st, r)
}

/// Row index of the station nearest `center_hz` within a passband of `passband_hz`.
pub fn nearest_in_passband(rows: &[StationRow], center_hz: f64, passband_hz: f64) -> Option<usize> {
    let half = passband_hz / 2.0;
    rows.iter()
        .enumerate()
        .filter(|(_, r)| (r.freq_hz - center_hz).abs() <= half)
        .min_by(|a, b| (a.1.freq_hz - center_hz).abs().total_cmp(&(b.1.freq_hz - center_hz).abs()))
        .map(|(i, _)| i)
}

/// "Now receiving: SKYWAVE-AM1, Paris, France, 5214 km at 087°" or "No station".
pub fn now_receiving(rows: &[StationRow], me: LatLon, center_hz: f64, passband_hz: f64) -> String {
    match nearest_in_passband(rows, center_hz, passband_hz) {
        None => "No station".to_string(),
        Some(i) => {
            let r = &rows[i];
            let p = path_info(me, r);
            format!(
                "Now receiving: {}, {}, {}, {:.0} km at {:03.0}\u{b0}{}",
                r.call,
                r.city,
                r.country,
                p.distance_km,
                p.bearing_deg,
                if p.long_path { " (long path)" } else { "" }
            )
        }
    }
}

/// S-meter text from an SNR: S9 at +20 dB, 4 dB per S-unit below, +10 dB steps above.
pub fn s_meter(snr_db: f64) -> String {
    if snr_db >= 20.0 {
        let over = (((snr_db - 20.0) / 10.0).round() * 10.0) as i32;
        if over == 0 {
            "S9".to_string()
        } else {
            format!("S9+{over}")
        }
    } else {
        let s = (9.0 - (20.0 - snr_db) / 4.0).round().clamp(1.0, 9.0) as i32;
        format!("S{s}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn paris() -> StationRow {
        from_station(&default_stations()[0], Some(-100.0))
    }

    #[test]
    fn known_stations_have_a_real_place() {
        for s in default_stations() {
            let r = from_station(&s, None);
            assert!(!r.city.is_empty() && !r.country.is_empty() && r.country_code.len() == 2);
            assert!(!r.city.to_lowercase().contains("unknown"));
            assert_eq!(r.grid.len(), 4);
        }
        let r = paris();
        assert_eq!((r.city.as_str(), r.country_code.as_str()), ("Paris", "FR"));
        assert_eq!(r.snr_db, 30.0);
    }

    #[test]
    fn far_places_read_near_a_city() {
        let (c, cc, _) = place_of(LatLon::new(-50.0, -160.0));
        assert!(c.starts_with("near "));
        assert_eq!(cc.len(), 2);
    }

    #[test]
    fn path_info_london_paris_and_antipode() {
        let r = paris();
        let p = path_info(LatLon::new(51.51, -0.13), &r);
        assert!((p.distance_km - 344.0).abs() < 10.0, "{}", p.distance_km);
        assert!(p.bearing_deg > 140.0 && p.bearing_deg < 160.0, "{}", p.bearing_deg);
        assert!(!p.long_path);
        let q = path_info(LatLon::new(-48.86, -177.65), &r);
        assert!(q.long_path);
        assert!(q.distance_km > 20_000.0);
    }

    #[test]
    fn passband_picks_nearest_or_none() {
        let mut a = paris();
        a.freq_hz = 7_000_000.0;
        let mut b = paris();
        b.call = "B".into();
        b.freq_hz = 7_001_000.0;
        let rows = vec![a, b];
        assert_eq!(nearest_in_passband(&rows, 7_000_900.0, 3000.0), Some(1));
        assert_eq!(nearest_in_passband(&rows, 7_003_000.0, 2400.0), None);
        let me = LatLon::new(52.5, 13.5);
        assert_eq!(now_receiving(&rows, me, 7_100_000.0, 2400.0), "No station");
        assert!(now_receiving(&rows, me, 7_000_000.0, 2400.0).starts_with("Now receiving: SKYWAVE-AM1, Paris, France,"));
    }

    #[test]
    fn s_meter_steps() {
        assert_eq!(s_meter(20.0), "S9");
        assert_eq!(s_meter(40.0), "S9+20");
        assert_eq!(s_meter(-30.0), "S1");
        assert_eq!(s_meter(0.0), "S4");
    }

}
