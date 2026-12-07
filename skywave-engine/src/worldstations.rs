// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! A static database of real, publicly known shortwave transmitters.
//!
//! Positions are the transmitter SITE (not the studio), good to roughly 0.1
//! degree. Broadcast schedules change every season, so broadcaster
//! frequencies and windows are marked `approx: true`; they describe a typical
//! pattern, not a current schedule. Time signals, the NCDXF/IARU beacons and
//! the published volmet and HFDL channels are fixed by their operators.
//!
//! Power is the transmitter output in kW; the conversion to [`Station`] uses
//! it as radiated power and ignores antenna gain. See docs/WORLD-STATIONS.md.

use crate::geo::{great_circle_km, LatLon};
use crate::stations::{Modulation, Station};

/// Transmission mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Am,
    Drm,
    Cw,
    Usb,
    Fsk,
    Ale,
    HfdlLink,
    Fax,
}

/// What a station is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Broadcast,
    TimeSignal,
    /// NCDXF/IARU beacon, follows the 3 minute rotation.
    Ncdxf,
    Hfdl,
    Volmet,
    Weather,
    Utility,
    Beacon,
    /// Clearly generic placeholder, not a specific real transmitter.
    Generic,
}

/// A UTC on/off window in minutes of the day. `on > off` wraps midnight;
/// (0, 1440) is continuous.
#[derive(Clone, Copy, Debug)]
pub struct Window {
    pub on_min: u16,
    pub off_min: u16,
}

#[derive(Clone, Copy, Debug)]
pub struct Freq {
    pub khz: f64,
    pub windows: &'static [Window],
    /// Frequency or schedule is typical rather than confirmed.
    pub approx: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct FixedStation {
    pub id: &'static str,
    pub name: &'static str,
    pub operator: &'static str,
    pub city: &'static str,
    pub country_iso: &'static str,
    pub country: &'static str,
    pub lat: f64,
    pub lon: f64,
    pub freqs: &'static [Freq],
    pub power_kw: f32,
    pub antenna: &'static str,
    pub azimuth_deg: Option<f32>,
    pub mode: Mode,
    pub purpose: &'static str,
    pub kind: Kind,
}

/// One transmission that is on air at a given moment.
#[derive(Clone, Debug)]
pub struct ActiveTx {
    pub station: &'static FixedStation,
    pub freq_khz: f64,
    pub power_kw: f64,
    pub mode: Mode,
    /// Keyed text for CW transmissions.
    pub cw_text: Option<String>,
    pub approx: bool,
}

const fn w(h1: u16, m1: u16, h2: u16, m2: u16) -> Window {
    Window { on_min: h1 * 60 + m1, off_min: h2 * 60 + m2 }
}
const fn fr(khz: f64, windows: &'static [Window]) -> Freq {
    Freq { khz, windows, approx: false }
}
const fn fa(khz: f64, windows: &'static [Window]) -> Freq {
    Freq { khz, windows, approx: true }
}
#[allow(clippy::too_many_arguments)]
const fn st(
    kind: Kind,
    id: &'static str,
    name: &'static str,
    operator: &'static str,
    city: &'static str,
    iso: &'static str,
    country: &'static str,
    lat: f64,
    lon: f64,
    freqs: &'static [Freq],
    power_kw: f32,
    antenna: &'static str,
    azimuth_deg: Option<f32>,
    mode: Mode,
    purpose: &'static str,
) -> FixedStation {
    FixedStation {
        id,
        name,
        operator,
        city,
        country_iso: iso,
        country,
        lat,
        lon,
        freqs,
        power_kw,
        antenna,
        azimuth_deg,
        mode,
        purpose,
        kind,
    }
}

const D24: &[Window] = &[w(0, 0, 24, 0)];
const DAY: &[Window] = &[w(6, 0, 18, 0)];
const NIGHT: &[Window] = &[w(18, 0, 6, 0)];
const EVE: &[Window] = &[w(16, 0, 23, 0)];
const MORN: &[Window] = &[w(4, 0, 9, 0)];
const AFTN: &[Window] = &[w(9, 0, 16, 0)];
const LATE: &[Window] = &[w(21, 0, 3, 0)];

use Kind::*;
use Mode::*;

/// NCDXF/IARU beacon frequencies in kHz.
pub const NCDXF_KHZ: [f64; 5] = [14_100.0, 18_110.0, 21_150.0, 24_930.0, 28_200.0];
const CURTAIN: &str = "Curtain array";
const DIP: &str = "Dipole";
const VERT: &str = "Vertical";

/// Beacons are listed in rotation order (slot 0 on 14.100 MHz first).
macro_rules! beacon {
    ($id:expr, $city:expr, $iso:expr, $country:expr, $lat:expr, $lon:expr) => {
        st(
            Ncdxf, $id, $id, "NCDXF/IARU International Beacon Project", $city, $iso, $country, $lat,
            $lon,
            &[fr(14_100.0, D24), fr(18_110.0, D24), fr(21_150.0, D24), fr(24_930.0, D24), fr(28_200.0, D24)],
            0.1, VERT, None, Cw, "Propagation beacon, 100 W then 10/1/0.1 W",
        )
    };
}

macro_rules! hfdl {
    ($id:expr, $city:expr, $iso:expr, $country:expr, $lat:expr, $lon:expr) => {
        st(
            Hfdl, $id, concat!("HFDL ", $city), "ARINC / aeronautical HF data link", $city, $iso,
            $country, $lat, $lon,
            &[fa(5_720.0, D24), fa(8_977.0, D24), fa(10_081.0, D24), fa(13_270.0, D24), fa(17_919.0, D24)],
            6.0, "Directional log-periodic", None, HfdlLink, "Aircraft data link ground station",
        )
    };
}

static ALL: &[FixedStation] = &[
    // ---- Time signals ----
    st(TimeSignal, "WWV", "WWV", "NIST", "Fort Collins", "US", "United States", 40.678, -105.047,
        &[fr(2_500.0, D24), fr(5_000.0, D24), fr(10_000.0, D24), fr(15_000.0, D24), fr(20_000.0, D24)],
        10.0, DIP, None, Am, "Standard time and frequency, voice announcements"),
    st(TimeSignal, "WWVH", "WWVH", "NIST", "Kekaha, Kauai", "US", "United States", 21.989, -159.764,
        &[fr(2_500.0, D24), fr(5_000.0, D24), fr(10_000.0, D24), fr(15_000.0, D24)],
        10.0, DIP, None, Am, "Standard time and frequency, Pacific"),
    st(TimeSignal, "CHU", "CHU", "National Research Council", "Ottawa", "CA", "Canada", 45.295, -75.757,
        &[fr(3_330.0, D24), fr(7_850.0, D24), fr(14_670.0, D24)],
        10.0, "Vertical monopole", None, Am, "Time signal, French/English voice"),
    st(TimeSignal, "BPM", "BPM", "National Time Service Center", "Pucheng", "CN", "China", 34.95, 109.55,
        &[fr(2_500.0, D24), fr(5_000.0, D24), fr(10_000.0, D24), fr(15_000.0, D24)],
        20.0, DIP, None, Am, "Time signal"),
    st(TimeSignal, "RWM", "RWM", "VNIIFTRI", "Moscow", "RU", "Russia", 55.75, 37.62,
        &[fr(4_996.0, D24), fr(9_996.0, D24), fr(14_996.0, D24)],
        5.0, DIP, None, Cw, "Time signal, CW and carrier"),
    st(TimeSignal, "HLA", "HLA", "KRISS", "Daejeon", "KR", "South Korea", 36.38, 127.37,
        &[fr(5_000.0, D24)],
        2.0, DIP, None, Am, "Standard time and frequency"),
    st(TimeSignal, "YVTO", "YVTO", "Observatorio Cagigal", "Caracas", "VE", "Venezuela", 10.5, -66.93,
        &[fr(5_000.0, D24)],
        1.0, DIP, None, Am, "Time signal"),
    st(TimeSignal, "LOL", "LOL", "Servicio de Hidrografia Naval", "Buenos Aires", "AR", "Argentina", -34.62, -58.37,
        &[fa(5_000.0, D24), fa(10_000.0, D24)],
        2.0, DIP, None, Am, "Time signal"),
    // ---- NCDXF/IARU beacons (rotation order) ----
    beacon!("4U1UN", "New York", "US", "United States", 40.75, -73.97),
    beacon!("VE8AT", "Inuvik", "CA", "Canada", 68.32, -133.62),
    beacon!("W6WX", "Mt Umunhum, California", "US", "United States", 37.16, -121.90),
    beacon!("KH6RS", "Maui, Hawaii", "US", "United States", 20.76, -156.46),
    beacon!("ZL6B", "Masterton", "NZ", "New Zealand", -40.95, 175.66),
    beacon!("VK6RBP", "Rolystone", "AU", "Australia", -32.11, 116.05),
    beacon!("JA2IGY", "Mt Asama, Mie", "JP", "Japan", 34.46, 136.78),
    beacon!("RR9O", "Novosibirsk", "RU", "Russia", 54.99, 82.90),
    beacon!("VR2B", "Hong Kong", "HK", "Hong Kong", 22.28, 114.15),
    beacon!("4S7B", "Colombo", "LK", "Sri Lanka", 6.93, 79.85),
    beacon!("ZS6DN", "Pretoria", "ZA", "South Africa", -25.75, 28.19),
    beacon!("5Z4B", "Kariobangi, Nairobi", "KE", "Kenya", -1.25, 36.89),
    beacon!("4X6TU", "Tel Aviv", "IL", "Israel", 32.08, 34.78),
    beacon!("OH2B", "Lohja", "FI", "Finland", 60.25, 24.05),
    beacon!("CS3B", "Madeira", "PT", "Portugal", 32.65, -16.91),
    beacon!("LU4AA", "Buenos Aires", "AR", "Argentina", -34.62, -58.37),
    beacon!("OA4B", "Lima", "PE", "Peru", -12.05, -77.04),
    beacon!("YV5B", "Caracas", "VE", "Venezuela", 10.49, -66.88),
    // ---- Other amateur beacon ----
    st(Beacon, "DK0WCY", "DK0WCY", "DARC", "Scheggerott", "DE", "Germany", 54.60, 9.97,
        &[fr(10_144.0, D24)], 0.02, DIP, None, Cw, "Propagation and space-weather beacon"),
    // ---- International broadcasters: Europe ----
    st(Broadcast, "BBC-WOO", "BBC Woofferton", "BBC World Service / Babcock", "Woofferton", "GB", "United Kingdom", 52.306, -2.721,
        &[fa(6_195.0, MORN), fa(9_410.0, DAY), fa(12_095.0, AFTN), fa(15_400.0, DAY)],
        300.0, CURTAIN, Some(90.0), Am, "English, news and features"),
    st(Broadcast, "BBC-ASC", "BBC Ascension", "BBC World Service", "Cotton Hill, Ascension Island", "SH", "Saint Helena, Ascension", -7.96, -14.40,
        &[fa(6_005.0, D24), fa(9_525.0, DAY), fa(13_820.0, AFTN)],
        250.0, CURTAIN, Some(135.0), Am, "English and Hausa for West and Central Africa"),
    st(Broadcast, "BBC-KRA", "BBC Kranji", "BBC World Service / Mediacorp", "Kranji", "SG", "Singapore", 1.43, 103.72,
        &[fa(9_740.0, DAY), fa(11_750.0, AFTN), fa(15_310.0, DAY)],
        250.0, CURTAIN, Some(30.0), Am, "East and South-East Asia relay"),
    st(Broadcast, "BBC-MAS", "BBC Masirah", "BBC World Service", "Masirah Island", "OM", "Oman", 20.67, 58.90,
        &[fa(11_760.0, MORN), fa(15_420.0, AFTN), fa(21_470.0, DAY)],
        250.0, CURTAIN, Some(240.0), Am, "Middle East and East Africa relay"),
    st(Broadcast, "RFI-ISS", "RFI Issoudun", "Radio France Internationale", "Issoudun", "FR", "France", 46.95, 2.00,
        &[fa(6_175.0, MORN), fa(9_790.0, DAY), fa(13_695.0, AFTN)],
        500.0, CURTAIN, Some(180.0), Am, "French, Africa-directed service"),
    st(Broadcast, "RRI-TIG", "Radio Romania Tiganesti", "Radio Romania International", "Tiganesti", "RO", "Romania", 44.68, 26.12,
        &[fa(5_990.0, EVE), fa(7_320.0, EVE), fa(9_700.0, DAY)],
        300.0, CURTAIN, Some(300.0), Am, "Romanian, English, European service"),
    st(Broadcast, "DW-NAU", "DW Nauen", "Deutsche Welle / Media Broadcast", "Nauen", "DE", "Germany", 52.65, 12.90,
        &[fa(6_075.0, MORN), fa(9_735.0, DAY), fa(13_780.0, AFTN)],
        100.0, CURTAIN, Some(60.0), Drm, "German, English; DRM trials"),
    st(Broadcast, "DW-JUL", "DW Julich", "Deutsche Welle / Media Broadcast", "Julich", "DE", "Germany", 50.92, 6.43,
        &[fa(6_140.0, MORN), fa(9_545.0, DAY)],
        100.0, CURTAIN, Some(20.0), Am, "German, English"),
    st(Broadcast, "DW-SIN", "DW Sines", "Deutsche Welle / MEO", "Sines", "PT", "Portugal", 37.95, -8.85,
        &[fa(9_535.0, DAY), fa(11_795.0, AFTN), fa(15_640.0, DAY)],
        250.0, CURTAIN, Some(180.0), Am, "Africa-directed relay"),
    st(Broadcast, "DW-KIG", "DW Kigali", "Deutsche Welle", "Kigali", "RW", "Rwanda", -1.97, 30.06,
        &[fa(9_800.0, DAY), fa(11_800.0, AFTN), fa(15_410.0, DAY)],
        250.0, CURTAIN, Some(300.0), Am, "Africa relay"),
    st(Broadcast, "DW-TRI", "DW Trincomalee", "Deutsche Welle", "Trincomalee", "LK", "Sri Lanka", 8.60, 81.20,
        &[fa(9_535.0, DAY), fa(15_105.0, AFTN)],
        250.0, CURTAIN, Some(30.0), Am, "South and East Asia relay"),
    st(Broadcast, "DW-TAL", "DW Talata-Volonondry", "Deutsche Welle", "Talata-Volonondry", "MG", "Madagascar", -18.77, 47.60,
        &[fa(11_795.0, DAY), fa(17_800.0, AFTN)],
        100.0, CURTAIN, Some(270.0), Am, "Africa relay"),
    st(Broadcast, "VAT-SMG", "Vatican Radio Santa Maria di Galeria", "Vatican Radio", "Santa Maria di Galeria", "VA", "Vatican City", 42.05, 12.31,
        &[fa(5_885.0, MORN), fa(7_360.0, EVE), fa(9_645.0, DAY)],
        100.0, CURTAIN, None, Am, "Religious and news service"),
    st(Broadcast, "REE-NOB", "Radio Exterior de Espana Noblejas", "RNE", "Noblejas", "ES", "Spain", 40.00, -3.42,
        &[fa(9_690.0, EVE), fa(11_940.0, NIGHT), fa(15_290.0, AFTN)],
        350.0, CURTAIN, Some(270.0), Am, "Spanish and Sephardic programmes for Americas and Africa"),
    st(Broadcast, "RUS-TAL", "Russian Taldom", "Russian state broadcaster", "Taldom", "RU", "Russia", 56.73, 37.53,
        &[fa(9_665.0, EVE), fa(12_050.0, DAY)],
        200.0, CURTAIN, None, Am, "Russian service"),
    st(Broadcast, "RUS-SAM", "Russian Samara", "Russian state broadcaster", "Samara", "RU", "Russia", 53.20, 50.10,
        &[fa(9_850.0, EVE), fa(11_600.0, DAY)],
        200.0, CURTAIN, None, Am, "Russian service"),
    st(Broadcast, "RUS-ARM", "Russian Armavir", "Russian state broadcaster", "Armavir", "RU", "Russia", 44.95, 41.10,
        &[fa(9_700.0, EVE), fa(12_060.0, DAY)],
        200.0, CURTAIN, None, Am, "Russian service"),
    st(Broadcast, "TRT-EMI", "TRT Emirler", "TRT Voice of Turkey", "Emirler, Ankara", "TR", "Turkey", 39.95, 32.60,
        &[fa(7_320.0, EVE), fa(9_785.0, DAY)],
        500.0, CURTAIN, None, Am, "Turkish and foreign-language services"),
    // ---- Africa and Middle East ----
    st(Broadcast, "VOA-BOT", "VOA Botswana", "Voice of America (USAGM)", "Moepeng Hill", "BW", "Botswana", -21.98, 27.85,
        &[fa(4_930.0, EVE), fa(9_885.0, DAY), fa(13_730.0, AFTN)],
        100.0, CURTAIN, Some(30.0), Am, "Africa relay"),
    st(Broadcast, "CHA-MEY", "Channel Africa Meyerton", "SABC Channel Africa", "Meyerton", "ZA", "South Africa", -26.10, 28.00,
        &[fa(3_345.0, NIGHT), fa(6_135.0, MORN), fa(9_525.0, DAY)],
        100.0, CURTAIN, None, Am, "Pan-African service"),
    st(Broadcast, "VON-ABU", "Voice of Nigeria Lugbe", "Voice of Nigeria", "Abuja", "NG", "Nigeria", 8.95, 7.40,
        &[fa(7_255.0, EVE), fa(15_120.0, DAY)],
        250.0, CURTAIN, None, Am, "English, Hausa, Arabic"),
    st(Broadcast, "RSD-OMD", "Radio Sudan Omdurman", "Sudan Radio", "Omdurman", "SD", "Sudan", 15.63, 32.45,
        &[fa(7_200.0, EVE), fa(9_800.0, DAY)],
        100.0, DIP, None, Am, "Domestic and external service"),
    st(Broadcast, "ERC-ABI", "Radio Cairo Abis", "Egyptian Radio", "Abis, Alexandria", "EG", "Egypt", 31.15, 30.05,
        &[fa(9_755.0, EVE), fa(12_050.0, DAY)],
        250.0, CURTAIN, None, Am, "Arabic and foreign languages"),
    st(Broadcast, "IRIB-SIR", "IRIB Sirjan", "IRIB World Service", "Sirjan", "IR", "Iran", 29.45, 55.68,
        &[fa(6_010.0, EVE), fa(9_575.0, DAY)],
        500.0, CURTAIN, None, Am, "Persian and foreign languages"),
    st(Broadcast, "OMN-SEE", "Radio Oman Seeb", "Radio Oman", "Seeb", "OM", "Oman", 23.60, 58.30,
        &[fa(15_140.0, DAY)],
        100.0, DIP, None, Am, "Domestic Arabic"),
    st(Broadcast, "KUW-KAB", "Radio Kuwait Kabd", "Radio Kuwait", "Kabd", "KW", "Kuwait", 29.30, 47.70,
        &[fa(11_990.0, EVE)],
        250.0, CURTAIN, None, Am, "Arabic external service"),
    // ---- Asia and Pacific ----
    st(Broadcast, "VOA-TIN", "VOA Tinang", "Voice of America (USAGM)", "Tinang, Tarlac", "PH", "Philippines", 15.46, 120.62,
        &[fa(9_760.0, MORN), fa(11_850.0, AFTN), fa(15_580.0, DAY)],
        250.0, CURTAIN, Some(330.0), Am, "East Asia service"),
    st(Broadcast, "VOA-GRE", "VOA Greenville", "Voice of America (USAGM)", "Greenville, North Carolina", "US", "United States", 35.47, -77.20,
        &[fa(7_555.0, NIGHT), fa(9_455.0, DAY), fa(13_740.0, AFTN)],
        250.0, CURTAIN, Some(135.0), Am, "Latin America and Africa relay"),
    st(Broadcast, "VOA-IRA", "VOA Iranawila", "Voice of America (USAGM)", "Iranawila", "LK", "Sri Lanka", 7.49, 79.87,
        &[fa(9_535.0, MORN), fa(11_870.0, AFTN)],
        250.0, CURTAIN, Some(15.0), Am, "South Asia relay"),
    st(Broadcast, "KBS-HWA", "KBS World Radio Hwaseong", "KBS", "Hwaseong", "KR", "South Korea", 37.15, 126.85,
        &[fa(6_015.0, MORN), fa(9_560.0, DAY), fa(13_670.0, AFTN)],
        250.0, CURTAIN, None, Am, "Korean and foreign languages"),
    st(Broadcast, "KBS-KIM", "KBS World Radio Kimjae", "KBS", "Kimjae", "KR", "South Korea", 35.80, 126.90,
        &[fa(5_975.0, MORN), fa(7_275.0, EVE)],
        100.0, CURTAIN, None, Am, "Korean domestic and external"),
    st(Broadcast, "NHK-YAM", "NHK World Radio Japan Yamata", "NHK", "Yamata, Ibaraki", "JP", "Japan", 36.20, 139.85,
        &[fa(6_035.0, MORN), fa(9_595.0, DAY), fa(11_730.0, AFTN)],
        300.0, CURTAIN, None, Am, "Japanese and foreign languages"),
    st(Broadcast, "NHK-NAG", "NHK World Radio Japan Nagara", "NHK", "Nagara, Chiba", "JP", "Japan", 35.40, 140.20,
        &[fa(5_975.0, MORN), fa(9_825.0, DAY)],
        300.0, CURTAIN, None, Am, "Japanese and foreign languages"),
    st(Broadcast, "CRI-XIA", "China Radio International Xi'an", "CRI", "Xi'an", "CN", "China", 34.20, 108.90,
        &[fa(6_090.0, MORN), fa(9_570.0, DAY), fa(11_900.0, AFTN)],
        500.0, CURTAIN, None, Am, "Multi-language"),
    st(Broadcast, "CRI-KAS", "China Radio International Kashi", "CRI", "Kashi", "CN", "China", 39.47, 76.00,
        &[fa(7_285.0, EVE), fa(9_760.0, DAY)],
        500.0, CURTAIN, Some(270.0), Am, "Multi-language, westward"),
    st(Broadcast, "CRI-HOH", "China Radio International Hohhot", "CRI", "Hohhot", "CN", "China", 40.82, 111.65,
        &[fa(9_450.0, DAY), fa(11_980.0, AFTN)],
        500.0, CURTAIN, None, Am, "Multi-language"),
    st(Broadcast, "CRI-URU", "China Radio International Urumqi", "CRI", "Urumqi", "CN", "China", 43.80, 87.60,
        &[fa(7_390.0, EVE), fa(9_800.0, DAY)],
        500.0, CURTAIN, None, Am, "Multi-language"),
    st(Broadcast, "CRI-KUN", "China Radio International Kunming", "CRI", "Kunming", "CN", "China", 25.03, 102.72,
        &[fa(5_960.0, MORN), fa(9_580.0, DAY)],
        500.0, CURTAIN, Some(200.0), Am, "Multi-language, South-East Asia"),
    st(Broadcast, "CRI-BEI", "China Radio International Beijing", "CRI", "Beijing", "CN", "China", 39.90, 116.90,
        &[fa(11_700.0, DAY), fa(15_350.0, AFTN)],
        500.0, CURTAIN, None, Am, "Multi-language"),
    st(Broadcast, "AIR-KHA", "All India Radio Khampur", "All India Radio", "Khampur, Delhi", "IN", "India", 28.80, 77.10,
        &[fa(4_760.0, NIGHT), fa(9_690.0, DAY), fa(11_620.0, AFTN)],
        250.0, CURTAIN, None, Am, "External services and domestic"),
    st(Broadcast, "AIR-ALI", "All India Radio Aligarh", "All India Radio", "Aligarh", "IN", "India", 27.90, 78.10,
        &[fa(7_380.0, EVE), fa(11_935.0, DAY)],
        250.0, CURTAIN, None, Am, "External service"),
    st(Broadcast, "AIR-BLR", "All India Radio Bengaluru", "All India Radio", "Doddaballapur", "IN", "India", 13.30, 77.50,
        &[fa(4_840.0, NIGHT), fa(9_445.0, DAY)],
        250.0, CURTAIN, None, Am, "Domestic and external"),
    st(Broadcast, "RPK-RAW", "Radio Pakistan Rawat", "Radio Pakistan", "Rawat", "PK", "Pakistan", 33.50, 73.10,
        &[fa(15_100.0, DAY), fa(11_570.0, EVE)],
        250.0, CURTAIN, None, Am, "External service"),
    st(Broadcast, "BET-SAV", "Bangladesh Betar Savar", "Bangladesh Betar", "Savar, Dhaka", "BD", "Bangladesh", 23.90, 90.25,
        &[fa(7_250.0, EVE)],
        100.0, DIP, None, Am, "Domestic service"),
    st(Broadcast, "VOV-SON", "Voice of Vietnam Son Tay", "Voice of Vietnam", "Son Tay", "VN", "Vietnam", 21.15, 105.50,
        &[fa(7_285.0, EVE), fa(9_730.0, DAY)],
        200.0, CURTAIN, None, Am, "Vietnamese and foreign languages"),
    st(Broadcast, "RTI-PAO", "Radio Taiwan International Paochung", "RTI", "Paochung", "TW", "Taiwan", 23.70, 120.30,
        &[fa(5_950.0, MORN), fa(9_680.0, DAY), fa(11_875.0, AFTN)],
        300.0, CURTAIN, None, Am, "Chinese and foreign languages"),
    st(Broadcast, "KCB-KUJ", "KCBS Kujang", "Korean Central Broadcasting", "Kujang", "KP", "North Korea", 39.70, 126.00,
        &[fa(3_560.0, NIGHT), fa(6_400.0, EVE)],
        200.0, CURTAIN, None, Am, "Korean external service"),
    st(Broadcast, "RFA-TIN", "Radio Free Asia Tinian", "Radio Free Asia", "Tinian", "MP", "Northern Mariana Islands", 15.00, 145.62,
        &[fa(9_355.0, NIGHT), fa(11_560.0, DAY), fa(15_430.0, AFTN)],
        100.0, CURTAIN, Some(300.0), Am, "East Asian languages"),
    st(Broadcast, "RFA-SAI", "Radio Free Asia Saipan", "Radio Free Asia", "Saipan", "MP", "Northern Mariana Islands", 15.20, 145.72,
        &[fa(9_500.0, NIGHT), fa(13_720.0, DAY)],
        100.0, CURTAIN, Some(300.0), Am, "East Asian languages"),
    st(Broadcast, "KTWR-GUM", "TWR Guam", "Trans World Radio", "Merizo, Guam", "GU", "Guam", 13.33, 144.66,
        &[fa(9_885.0, MORN), fa(11_995.0, AFTN)],
        100.0, CURTAIN, None, Am, "Religious, Asia-directed"),
    st(Broadcast, "ABC-SHE", "ABC Shepparton", "ABC International", "Shepparton, Victoria", "AU", "Australia", -36.40, 145.40,
        &[fa(5_995.0, MORN), fa(9_580.0, DAY), fa(11_650.0, AFTN)],
        100.0, CURTAIN, Some(30.0), Am, "Pacific service"),
    st(Broadcast, "RNZ-RAN", "RNZ Pacific Rangitaiki", "Radio New Zealand International", "Rangitaiki", "NZ", "New Zealand", -38.82, 176.42,
        &[fa(5_950.0, MORN), fa(9_700.0, DAY), fa(15_720.0, AFTN)],
        100.0, CURTAIN, Some(30.0), Am, "Pacific islands service"),
    // ---- Americas ----
    st(Broadcast, "WRMI-OKE", "WRMI Okeechobee", "Radio Miami International", "Okeechobee, Florida", "US", "United States", 27.24, -80.92,
        &[fa(5_950.0, NIGHT), fa(9_395.0, DAY), fa(11_580.0, AFTN)],
        100.0, CURTAIN, Some(180.0), Am, "Brokered programming, Latin America"),
    st(Broadcast, "WWCR-NAS", "WWCR Nashville", "WWCR", "Nashville, Tennessee", "US", "United States", 36.20, -86.80,
        &[fa(3_215.0, NIGHT), fa(6_070.0, EVE), fa(9_980.0, DAY), fa(15_825.0, AFTN)],
        100.0, CURTAIN, None, Am, "Brokered programming"),
    st(Broadcast, "WBCQ-MON", "WBCQ Monticello", "WBCQ The Planet", "Monticello, Maine", "US", "United States", 46.30, -67.88,
        &[fa(5_130.0, NIGHT), fa(7_490.0, EVE), fa(9_330.0, DAY)],
        50.0, DIP, None, Am, "Eclectic independent programming"),
    st(Broadcast, "WTWW-LEB", "WTWW Lebanon", "WTWW", "Lebanon, Tennessee", "US", "United States", 36.20, -86.30,
        &[fa(5_830.0, NIGHT), fa(9_475.0, DAY)],
        100.0, CURTAIN, None, Am, "Brokered programming"),
    st(Broadcast, "KVOH-SIM", "KVOH Rancho Simi", "Voice of Hope", "Rancho Simi, California", "US", "United States", 34.29, -118.70,
        &[fa(9_975.0, LATE), fa(17_775.0, DAY)],
        100.0, CURTAIN, Some(270.0), Am, "Religious"),
    st(Broadcast, "WINB-RED", "WINB Red Lion", "WINB", "Red Lion, Pennsylvania", "US", "United States", 39.90, -76.60,
        &[fa(9_265.0, DAY), fa(11_605.0, AFTN)],
        50.0, DIP, None, Am, "Religious"),
    st(Broadcast, "KNLS-ANC", "KNLS Anchor Point", "KNLS", "Anchor Point, Alaska", "US", "United States", 59.60, -151.80,
        &[fa(9_615.0, MORN), fa(11_870.0, DAY)],
        100.0, CURTAIN, Some(270.0), Am, "Russian, Chinese"),
    st(Broadcast, "RHC-BAU", "Radio Havana Cuba Bauta", "Radio Habana Cuba", "Bauta", "CU", "Cuba", 22.98, -82.55,
        &[fa(5_040.0, NIGHT), fa(9_550.0, DAY), fa(11_760.0, AFTN)],
        100.0, CURTAIN, None, Am, "Spanish and English external service"),
    st(Broadcast, "REB-HAV", "Radio Rebelde Havana", "Radio Rebelde", "Havana", "CU", "Cuba", 23.05, -82.35,
        &[fa(5_025.0, NIGHT)],
        50.0, DIP, None, Am, "Cuban domestic tropical band"),
    st(Broadcast, "TWR-BON", "TWR Bonaire", "Trans World Radio", "Kralendijk, Bonaire", "BQ", "Bonaire", 12.15, -68.28,
        &[fa(6_090.0, NIGHT), fa(9_535.0, DAY)],
        100.0, CURTAIN, None, Am, "Religious, Americas"),
    st(Broadcast, "TWR-SWZ", "TWR Swaziland", "Trans World Radio", "Manzini", "SZ", "Eswatini", -26.50, 31.40,
        &[fa(3_200.0, NIGHT), fa(9_500.0, DAY)],
        100.0, CURTAIN, None, Am, "Religious, Southern Africa"),
    // ---- Aeronautical: HFDL ground stations ----
    hfdl!("HFDL-SNN", "Shannon", "IE", "Ireland", 52.70, -8.90),
    hfdl!("HFDL-KEF", "Reykjavik", "IS", "Iceland", 64.00, -22.60),
    hfdl!("HFDL-YQX", "Gander", "CA", "Canada", 48.95, -54.60),
    hfdl!("HFDL-RIV", "Riverhead, New York", "US", "United States", 40.92, -72.66),
    hfdl!("HFDL-MKK", "Molokai", "US", "United States", 21.19, -157.19),
    hfdl!("HFDL-SFO", "San Francisco", "US", "United States", 38.08, -122.93),
    hfdl!("HFDL-SRZ", "Santa Cruz", "BO", "Bolivia", -17.75, -63.15),
    hfdl!("HFDL-JNB", "Johannesburg", "ZA", "South Africa", -26.10, 28.20),
    hfdl!("HFDL-HDY", "Hat Yai", "TH", "Thailand", 7.00, 100.40),
    hfdl!("HFDL-KJA", "Krasnoyarsk", "RU", "Russia", 56.00, 92.90),
    hfdl!("HFDL-AKL", "Auckland", "NZ", "New Zealand", -37.00, 174.80),
    hfdl!("HFDL-BAH", "Bahrain", "BH", "Bahrain", 26.20, 50.60),
    hfdl!("HFDL-GUM", "Agana", "GU", "Guam", 13.48, 144.80),
    hfdl!("HFDL-LPA", "Gran Canaria", "ES", "Spain", 27.93, -15.39),
    hfdl!("HFDL-MUA", "Muan", "KR", "South Korea", 34.99, 126.38),
    // ---- Aeronautical: VOLMET ----
    st(Volmet, "VOL-SHA", "Shannon VOLMET", "Irish Aviation Authority", "Ballygirreen", "IE", "Ireland", 52.82, -8.57,
        &[fr(3_413.0, D24), fr(5_505.0, D24), fr(8_957.0, D24), fr(13_264.0, D24)],
        5.0, DIP, None, Usb, "Aviation weather broadcasts, voice"),
    st(Volmet, "VOL-GAN", "Gander VOLMET", "NAV CANADA", "Gander", "CA", "Canada", 48.95, -54.55,
        &[fa(3_485.0, D24), fa(6_604.0, D24), fa(10_051.0, D24), fa(13_270.0, D24)],
        5.0, DIP, None, Usb, "Aviation weather broadcasts, voice"),
    st(Volmet, "VOL-NYC", "New York VOLMET", "FAA / ARINC", "Hicksville", "US", "United States", 40.77, -73.52,
        &[fa(3_456.0, D24), fa(6_604.0, D24), fa(10_051.0, D24)],
        5.0, DIP, None, Usb, "Aviation weather broadcasts, voice"),
    // ---- Weather fax ----
    st(Weather, "FAX-DDH", "Hamburg weather fax", "Deutscher Wetterdienst", "Pinneberg", "DE", "Germany", 53.66, 9.80,
        &[fr(3_855.0, D24), fr(7_880.0, D24), fr(13_882.5, D24)],
        20.0, DIP, None, Fax, "Radiofax weather charts, DDH/DDK"),
    st(Weather, "FAX-GYA", "Northwood weather fax", "UK Met Office / Royal Navy", "Northwood", "GB", "United Kingdom", 51.63, -0.42,
        &[fa(2_618.5, D24), fa(4_610.0, D24), fa(8_040.0, D24), fa(11_086.5, D24)],
        10.0, DIP, None, Fax, "Radiofax weather charts"),
    st(Weather, "FAX-NMF", "Boston weather fax", "US Coast Guard", "Marshfield, Massachusetts", "US", "United States", 42.08, -70.72,
        &[fr(4_235.0, D24), fr(6_340.5, D24), fr(9_110.0, D24), fr(12_750.0, D24)],
        4.0, DIP, None, Fax, "Radiofax weather charts, NMF"),
    st(Weather, "FAX-NMN", "Chesapeake weather fax", "US Coast Guard", "Chesapeake, Virginia", "US", "United States", 36.73, -76.01,
        &[fr(4_316.0, D24), fr(8_502.0, D24), fr(12_788.5, D24)],
        4.0, DIP, None, Fax, "Radiofax weather charts, NMN"),
    st(Weather, "FAX-NMC", "Point Reyes weather fax", "US Coast Guard", "Point Reyes, California", "US", "United States", 38.12, -122.73,
        &[fr(4_346.0, D24), fr(8_682.0, D24), fr(12_786.0, D24)],
        4.0, DIP, None, Fax, "Radiofax weather charts, NMC"),
    st(Weather, "FAX-NMG", "New Orleans weather fax", "US Coast Guard", "Belle Chasse, Louisiana", "US", "United States", 29.85, -89.98,
        &[fr(4_317.9, D24), fr(8_503.9, D24), fr(12_789.9, D24)],
        4.0, DIP, None, Fax, "Radiofax weather charts, NMG"),
    st(Weather, "FAX-JMH", "Japan weather fax", "Japan Meteorological Agency", "Kiyose, Tokyo", "JP", "Japan", 35.78, 139.53,
        &[fa(3_622.5, D24), fa(7_795.0, D24), fa(13_597.0, D24)],
        5.0, DIP, None, Fax, "Radiofax weather charts, JMH"),
    st(Weather, "FAX-AXM", "Charleville weather fax", "Bureau of Meteorology", "Charleville, Queensland", "AU", "Australia", -26.40, 146.25,
        &[fa(5_100.0, D24), fa(11_030.0, D24), fa(13_920.0, D24)],
        5.0, DIP, None, Fax, "Radiofax weather charts, Australia"),
    // ---- Utility, marine and military-style (generic where unsure) ----
    st(Utility, "ALE-USN", "US Navy ALE channel", "US military", "Chesapeake, Virginia", "US", "United States", 36.73, -76.01,
        &[fa(5_364.5, D24), fa(8_040.0, D24), fa(11_200.0, D24)],
        10.0, DIP, None, Ale, "Automatic link establishment sounding"),
    st(Utility, "ALE-EUR", "European ALE channel", "Generic military", "Brussels area", "BE", "Belgium", 50.85, 4.35,
        &[fa(6_950.0, D24), fa(10_200.0, D24)],
        1.0, DIP, None, Ale, "Generic ALE sounding"),
    st(Utility, "MIL-RUS", "Russian military-style RTTY", "Generic military", "Moscow area", "RU", "Russia", 55.75, 37.62,
        &[fa(5_154.0, D24), fa(8_190.0, D24)],
        5.0, DIP, None, Fsk, "Generic fixed-service FSK"),
    st(Utility, "MAR-CAP", "Cape Town coastal radio", "Telkom Maritime", "Cape Town", "ZA", "South Africa", -33.92, 18.42,
        &[fa(4_357.0, D24), fa(8_764.0, D24)],
        5.0, DIP, None, Usb, "Maritime coast station, DSC and voice"),
    st(Utility, "MAR-ISB", "Istanbul coastal radio", "Turk Telekom", "Istanbul", "TR", "Turkey", 41.01, 28.98,
        &[fa(4_125.0, D24), fa(8_291.0, D24)],
        5.0, DIP, None, Usb, "Maritime distress calling frequencies"),
    st(Utility, "USCG-NMN", "USCG Atlantic voice", "US Coast Guard", "Chesapeake, Virginia", "US", "United States", 36.73, -76.01,
        &[fa(4_125.0, D24), fa(6_215.0, D24), fa(8_291.0, D24)],
        5.0, DIP, None, Usb, "Search-and-rescue communications"),
    st(Utility, "SAH-FIX", "Sahara fixed service", "Generic", "Algiers", "DZ", "Algeria", 36.75, 3.06,
        &[fa(9_000.0, D24)],
        5.0, DIP, None, Fsk, "Generic fixed-service FSK"),
    st(Generic, "NUM-EU", "Generic numbers station EU", "Generic placeholder", "Central Europe", "DE", "Germany", 50.00, 10.00,
        &[fa(6_840.0, LATE)],
        10.0, DIP, None, Am, "Generic spoken-digit placeholder, not a real station"),
    st(Generic, "NUM-AS", "Generic numbers station Asia", "Generic placeholder", "Eastern Asia", "CN", "China", 36.00, 114.00,
        &[fa(7_345.0, LATE)],
        20.0, DIP, None, Am, "Generic spoken-digit placeholder, not a real station"),
];

/// Every station in the database.
pub fn all() -> &'static [FixedStation] {
    ALL
}

fn window_on(windows: &[Window], minute: u16) -> bool {
    windows.iter().any(|x| {
        if x.on_min <= x.off_min {
            minute >= x.on_min && minute < x.off_min
        } else {
            minute >= x.on_min || minute < x.off_min
        }
    })
}

fn ncdxf_freq_index(khz: f64) -> Option<usize> {
    NCDXF_KHZ.iter().position(|&f| (f - khz).abs() < 0.5)
}

/// Transmissions on air at `utc_unix` (seconds).
///
/// Time-of-day windows are applied to ordinary entries. NCDXF beacons follow
/// the 3 minute rotation: 18 slots of 10 s; the beacon on frequency index `f`
/// in slot `s` is `(s - f) mod 18`. Within a slot the callsign goes out at
/// 100 W, then four 1 s dashes at 100, 10, 1 and 0.1 W; the rest of the slot
/// is silent.
pub fn active_at(utc_unix: i64) -> Vec<ActiveTx> {
    let day_secs = utc_unix.rem_euclid(86_400);
    let minute = (day_secs / 60) as u16;
    let cycle = utc_unix.rem_euclid(180);
    let slot = (cycle / 10) as usize;
    let sec = (cycle % 10) as usize;
    let mut out = Vec::new();
    let mut beacon_no = 0usize;
    for s in ALL {
        if s.kind == Ncdxf {
            let me = beacon_no;
            beacon_no += 1;
            for f in s.freqs {
                let Some(fi) = ncdxf_freq_index(f.khz) else { continue };
                if (slot + 18 - fi % 18) % 18 != me {
                    continue;
                }
                let (pw, text) = match sec {
                    0..=2 => (0.1, s.id.to_string()),
                    3 => (0.1, "T".to_string()),
                    4 => (0.01, "T".to_string()),
                    5 => (0.001, "T".to_string()),
                    6 => (0.0001, "T".to_string()),
                    _ => continue,
                };
                out.push(ActiveTx {
                    station: s,
                    freq_khz: f.khz,
                    power_kw: pw,
                    mode: Cw,
                    cw_text: Some(text),
                    approx: false,
                });
            }
            continue;
        }
        for f in s.freqs {
            if window_on(f.windows, minute) {
                out.push(ActiveTx {
                    station: s,
                    freq_khz: f.khz,
                    power_kw: s.power_kw as f64,
                    mode: s.mode,
                    cw_text: if s.mode == Cw { Some(s.id.to_string()) } else { None },
                    approx: f.approx,
                });
            }
        }
    }
    out
}

/// The station whose site is nearest to the given position.
pub fn nearest_to(lat: f64, lon: f64) -> Option<&'static FixedStation> {
    let p = LatLon::new(lat, lon);
    ALL.iter().min_by(|a, b| {
        great_circle_km(p, LatLon::new(a.lat, a.lon))
            .partial_cmp(&great_circle_km(p, LatLon::new(b.lat, b.lon)))
            .unwrap_or(std::cmp::Ordering::Equal)
    })
}

/// Converts one active transmission to the simulator's analogue [`Station`].
/// AM and time signals carry a test tone; DRM, data and voice modes without a
/// tone model are rendered as a plain carrier.
pub fn to_station(tx: &ActiveTx) -> Station {
    let modulation = match tx.mode {
        Am => {
            let h = tx.station.id.bytes().fold(7u32, |a, b| a.wrapping_mul(31).wrapping_add(b as u32));
            Modulation::Am { tone_hz: 400.0 + (h % 1200) as f64, depth: 0.7 }
        }
        Cw => Modulation::Cw {
            text: tx.cw_text.clone().unwrap_or_else(|| tx.station.id.to_string()),
            wpm: if tx.station.kind == Ncdxf { 20.0 } else { 15.0 },
        },
        _ => Modulation::Carrier,
    };
    Station {
        name: format!("{} {:.1}", tx.station.name, tx.freq_khz),
        pos: LatLon::new(tx.station.lat, tx.station.lon),
        freq_hz: tx.freq_khz * 1000.0,
        power_w: tx.power_kw * 1000.0,
        modulation,
    }
}

/// All stations on air at `utc_unix`, ready for the band.
pub fn stations_at(utc_unix: i64) -> Vec<Station> {
    active_at(utc_unix).iter().map(to_station).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn has_at_least_120_entries_with_unique_ids() {
        assert!(all().len() >= 120, "only {}", all().len());
        let mut ids: Vec<_> = all().iter().map(|s| s.id).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), all().len());
    }

    #[test]
    fn coordinates_and_frequencies_are_sane() {
        for s in all() {
            assert!((-90.0..=90.0).contains(&s.lat), "{}", s.id);
            assert!((-180.0..=180.0).contains(&s.lon), "{}", s.id);
            assert!(!s.freqs.is_empty(), "{}", s.id);
            assert!(s.power_kw > 0.0, "{}", s.id);
            for f in s.freqs {
                assert!((1_600.0..=30_000.0).contains(&f.khz), "{} {}", s.id, f.khz);
                assert!(!f.windows.is_empty());
                for x in f.windows {
                    assert!(x.on_min <= 1440 && x.off_min <= 1440);
                }
            }
        }
    }

    #[test]
    fn ncdxf_has_18_beacons_on_5_frequencies() {
        let b: Vec<_> = all().iter().filter(|s| s.kind == Ncdxf).collect();
        assert_eq!(b.len(), 18);
        for s in &b {
            assert_eq!(s.freqs.len(), 5);
        }
        assert_eq!(b[0].id, "4U1UN");
    }

    #[test]
    fn ncdxf_rotation_follows_standard_schedule() {
        // Cycle start, second 0: 4U1UN on 14.100, YV5B (last) on 18.110.
        let t0 = 180 * 1000;
        let a = active_at(t0);
        let on = |khz: f64| {
            a.iter().find(|x| x.station.kind == Ncdxf && x.freq_khz == khz).map(|x| x.station.id)
        };
        assert_eq!(on(14_100.0), Some("4U1UN"));
        assert_eq!(on(18_110.0), Some("YV5B"));
        // Next slot: 4U1UN has moved to 18.110, VE8AT is on 14.100.
        let b = active_at(t0 + 10);
        let on = |khz: f64| {
            b.iter().find(|x| x.station.kind == Ncdxf && x.freq_khz == khz).map(|x| x.station.id)
        };
        assert_eq!(on(14_100.0), Some("VE8AT"));
        assert_eq!(on(18_110.0), Some("4U1UN"));
        // After 3 minutes the pattern repeats.
        let c = active_at(t0 + 180);
        assert_eq!(c.iter().filter(|x| x.station.kind == Ncdxf).count(), a.iter().filter(|x| x.station.kind == Ncdxf).count());
    }

    #[test]
    fn ncdxf_one_beacon_per_frequency_and_power_steps_down() {
        let a = active_at(180 * 7 + 3);
        for khz in NCDXF_KHZ {
            assert_eq!(a.iter().filter(|x| x.station.kind == Ncdxf && x.freq_khz == khz).count(), 1);
        }
        let p3 = active_at(180 * 7 + 3).iter().find(|x| x.station.kind == Ncdxf).unwrap().power_kw;
        let p6 = active_at(180 * 7 + 6).iter().find(|x| x.station.kind == Ncdxf).unwrap().power_kw;
        assert!(p6 < p3);
    }

    #[test]
    fn time_signals_are_continuous() {
        for t in [0_i64, 43_200, 86_399, 1_700_000_000] {
            let a = active_at(t);
            assert!(a.iter().any(|x| x.station.id == "WWV" && x.freq_khz == 10_000.0));
            assert!(a.iter().any(|x| x.station.id == "CHU" && x.freq_khz == 7_850.0));
        }
    }

    #[test]
    fn window_wraps_midnight() {
        let ws = [w(21, 0, 3, 0)];
        assert!(window_on(&ws, 22 * 60));
        assert!(window_on(&ws, 60));
        assert!(!window_on(&ws, 12 * 60));
    }

    #[test]
    fn schedule_is_applied() {
        // WRMI 9395 runs 06:00-18:00 in the typical pattern.
        let noon = active_at(12 * 3600);
        let night = active_at(2 * 3600);
        assert!(noon.iter().any(|x| x.station.id == "WRMI-OKE" && x.freq_khz == 9_395.0));
        assert!(!night.iter().any(|x| x.station.id == "WRMI-OKE" && x.freq_khz == 9_395.0));
    }

    #[test]
    fn nearest_finds_wwv_near_fort_collins() {
        assert_eq!(nearest_to(40.6, -105.0).unwrap().id, "WWV");
        assert_eq!(nearest_to(52.3, -2.7).unwrap().id, "BBC-WOO");
    }

    #[test]
    fn conversion_to_station() {
        let a = active_at(12 * 3600);
        let tx = a.iter().find(|x| x.station.id == "WWV" && x.freq_khz == 5_000.0).unwrap();
        let s = to_station(tx);
        assert_eq!(s.freq_hz, 5_000_000.0);
        assert_eq!(s.power_w, 10_000.0);
        assert!(matches!(s.modulation, Modulation::Am { .. }));
        let hfdl = a.iter().find(|x| x.station.kind == Hfdl).unwrap();
        assert_eq!(to_station(hfdl).modulation, Modulation::Carrier);
        assert!(!stations_at(12 * 3600).is_empty());
    }

    #[test]
    fn every_kind_is_represented() {
        for k in [Broadcast, TimeSignal, Ncdxf, Hfdl, Volmet, Weather, Utility, Beacon, Generic] {
            assert!(all().iter().any(|s| s.kind == k), "{k:?}");
        }
    }
}
