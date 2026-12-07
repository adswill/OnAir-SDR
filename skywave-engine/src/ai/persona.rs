// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! The people behind the computer-run stations.
//!
//! - [`Mode`]: `Cw`, `Ft8`, `Rtty`, `Psk31`.
//! - [`Persona`]: one computer-run operator (call, name, city, country, locator, position, power,
//!   antenna, CW speed, modes, favourite dial frequencies, hourly activity
//!   profile, talkativeness and sloppiness).
//! - [`generate`]`(seed, count)`: deterministic list of personas spread over
//!   ~300 real cities weighted roughly by amateur-radio density (Japan, USA,
//!   Germany, Russia, Italy, Brazil, UK, Spain, France ... heavy; Africa, the
//!   Pacific, remote islands and Antarctic bases sparse).
//! - [`local_hour`]`(utc_hours, lon_deg)`: local mean solar hour in `[0, 24)`.
//! - [`is_active_now`]`(p, utc_hours, rng)`: Bernoulli draw by the local hour.
//! - [`best_band`]`(p, score)`: the persona's dial frequency with the best score.
//!
//! Call signs use the real ITU prefix block of the city's country (US and
//! Japanese call areas follow the region); the suffix letters are random, so a
//! call may coincide with a real licence by chance. The Maidenhead locator is
//! computed from the real position, jittered a few km inside the city.

use std::collections::HashSet;

use crate::antenna::AntennaKind;
use crate::geo::LatLon;
use crate::rng::Rng;

/// Operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Cw,
    Ft8,
    Rtty,
    Psk31,
}

/// One computer-run operator living in a real city.
#[derive(Debug, Clone)]
pub struct Persona {
    pub id: u32,
    pub call: String,
    pub name: String,
    pub city: String,
    pub country: String,
    /// ISO 3166 alpha-2 code (e.g. "JP", "DE").
    pub country_code: String,
    pub grid: String,
    pub pos: LatLon,
    pub power_w: f64,
    pub antenna: AntennaKind,
    pub wpm: f64,
    pub modes: Vec<Mode>,
    /// Dial frequencies (Hz) he likes.
    pub bands_hz: Vec<f64>,
    /// Probability of being on air per LOCAL hour.
    pub hourly_activity: [f64; 24],
    pub talkative: f64,
    pub sloppy: f64,
}

/// One real city: name, ISO country code, lat, lon, weight, call area digit
/// (255 = random digit) and an optional prefix override ("" = country table).
type City = (&'static str, &'static str, f64, f64, f64, u8, &'static str);

/// Country table: ISO code, English name and the ITU prefixes of its call
/// sign blocks (the call is prefix + digit + 2-3 letters).
const COUNTRIES: &[(&str, &str, &[&str])] = &[
    ("US", "United States", &["W", "K", "N", "AA", "AB", "AC", "AD", "AE", "AF", "AG"]),
    ("CA", "Canada", &["VE", "VA"]),
    ("MX", "Mexico", &["XE", "XA"]),
    ("JP", "Japan", &["JA", "JE", "JF", "JG", "JH", "JI", "JJ", "JK", "JL", "JM", "JN", "JO", "JP", "JQ", "JR", "JS"]),
    ("DE", "Germany", &["DL", "DK", "DJ", "DF", "DH", "DD", "DG"]),
    ("GB", "United Kingdom", &["G", "M", "2E"]),
    ("FR", "France", &["F"]),
    ("IT", "Italy", &["I", "IK", "IZ", "IW", "IU"]),
    ("ES", "Spain", &["EA", "EC", "EB", "ED"]),
    ("PT", "Portugal", &["CT", "CS"]),
    ("NL", "Netherlands", &["PA", "PD", "PE", "PB"]),
    ("BE", "Belgium", &["ON", "OO", "OP", "OQ", "OR"]),
    ("LU", "Luxembourg", &["LX"]),
    ("CH", "Switzerland", &["HB"]),
    ("AT", "Austria", &["OE"]),
    ("PL", "Poland", &["SP", "SQ", "SO", "SN"]),
    ("CZ", "Czechia", &["OK", "OL"]),
    ("SK", "Slovakia", &["OM"]),
    ("HU", "Hungary", &["HA", "HG"]),
    ("RO", "Romania", &["YO", "YP", "YQ", "YR"]),
    ("BG", "Bulgaria", &["LZ"]),
    ("RS", "Serbia", &["YT", "YU"]),
    ("HR", "Croatia", &["9A"]),
    ("SI", "Slovenia", &["S5"]),
    ("BA", "Bosnia and Herzegovina", &["E7"]),
    ("GR", "Greece", &["SV", "SZ", "SW", "SX"]),
    ("TR", "Turkey", &["TA", "TB", "TC", "YM"]),
    ("UA", "Ukraine", &["UR", "US", "UT", "UX", "UY"]),
    ("BY", "Belarus", &["EW"]),
    ("LT", "Lithuania", &["LY"]),
    ("LV", "Latvia", &["YL"]),
    ("EE", "Estonia", &["ES"]),
    ("FI", "Finland", &["OH", "OF", "OG"]),
    ("SE", "Sweden", &["SM", "SA", "SK", "SL"]),
    ("NO", "Norway", &["LA", "LB", "LC", "LG", "LJ", "LN"]),
    ("DK", "Denmark", &["OZ", "OU", "OV"]),
    ("IS", "Iceland", &["TF"]),
    ("IE", "Ireland", &["EI", "EJ"]),
    ("RU", "Russia", &["UA", "RA", "RK", "RW", "RV", "RU", "RN", "RZ"]),
    ("KZ", "Kazakhstan", &["UN", "UP"]),
    ("UZ", "Uzbekistan", &["UK"]),
    ("GE", "Georgia", &["4L"]),
    ("AM", "Armenia", &["EK"]),
    ("AZ", "Azerbaijan", &["4K"]),
    ("IL", "Israel", &["4X", "4Z"]),
    ("JO", "Jordan", &["JY"]),
    ("LB", "Lebanon", &["OD"]),
    ("SA", "Saudi Arabia", &["HZ"]),
    ("AE", "United Arab Emirates", &["A6"]),
    ("IR", "Iran", &["EP"]),
    ("IN", "India", &["VU"]),
    ("PK", "Pakistan", &["AP"]),
    ("BD", "Bangladesh", &["S2"]),
    ("LK", "Sri Lanka", &["4S"]),
    ("NP", "Nepal", &["9N"]),
    ("CN", "China", &["BA", "BD", "BG", "BH", "BI", "BY"]),
    ("TW", "Taiwan", &["BV"]),
    ("HK", "Hong Kong", &["VR"]),
    ("KR", "South Korea", &["HL", "DS", "DT"]),
    ("MN", "Mongolia", &["JT"]),
    ("TH", "Thailand", &["HS", "E2"]),
    ("VN", "Vietnam", &["XV", "3W"]),
    ("MY", "Malaysia", &["9M"]),
    ("SG", "Singapore", &["9V"]),
    ("ID", "Indonesia", &["YB", "YC", "YD"]),
    ("PH", "Philippines", &["DU", "DV"]),
    ("AU", "Australia", &["VK"]),
    ("NZ", "New Zealand", &["ZL", "ZM"]),
    ("PG", "Papua New Guinea", &["P2"]),
    ("FJ", "Fiji", &["3D"]),
    ("PF", "French Polynesia", &["FO"]),
    ("NC", "New Caledonia", &["FK"]),
    ("WS", "Samoa", &["5W"]),
    ("TO", "Tonga", &["A3"]),
    ("VU", "Vanuatu", &["YJ"]),
    ("SB", "Solomon Islands", &["H4"]),
    ("KI", "Kiribati", &["T3"]),
    ("TV", "Tuvalu", &["T2"]),
    ("NR", "Nauru", &["C2"]),
    ("PW", "Palau", &["T8"]),
    ("MH", "Marshall Islands", &["V7"]),
    ("FM", "Micronesia", &["V6"]),
    ("CK", "Cook Islands", &["E5"]),
    ("NU", "Niue", &["E6"]),
    ("PN", "Pitcairn Islands", &["VP"]),
    ("GU", "Guam", &["KH"]),
    ("BR", "Brazil", &["PY", "PP", "PU", "PT", "PV", "PW", "ZV", "ZZ"]),
    ("AR", "Argentina", &["LU", "LW", "LO", "AY", "AZ"]),
    ("CL", "Chile", &["CE", "CA", "XQ", "XR"]),
    ("UY", "Uruguay", &["CX"]),
    ("PY", "Paraguay", &["ZP"]),
    ("BO", "Bolivia", &["CP"]),
    ("PE", "Peru", &["OA", "OB", "OC"]),
    ("EC", "Ecuador", &["HC"]),
    ("CO", "Colombia", &["HK", "HJ"]),
    ("VE", "Venezuela", &["YV", "YW", "YY"]),
    ("FK", "Falkland Islands", &["VP"]),
    ("CR", "Costa Rica", &["TI"]),
    ("PA", "Panama", &["HP"]),
    ("GT", "Guatemala", &["TG"]),
    ("CU", "Cuba", &["CO", "CM"]),
    ("DO", "Dominican Republic", &["HI"]),
    ("JM", "Jamaica", &["6Y"]),
    ("PR", "Puerto Rico", &["KP", "NP", "WP"]),
    ("BM", "Bermuda", &["VP"]),
    ("GL", "Greenland", &["OX"]),
    ("FO", "Faroe Islands", &["OY"]),
    ("SJ", "Svalbard", &["JW"]),
    ("ZA", "South Africa", &["ZS", "ZR", "ZU"]),
    ("EG", "Egypt", &["SU"]),
    ("MA", "Morocco", &["CN"]),
    ("DZ", "Algeria", &["7X"]),
    ("TN", "Tunisia", &["3V"]),
    ("SN", "Senegal", &["6W"]),
    ("GH", "Ghana", &["9G"]),
    ("NG", "Nigeria", &["5N"]),
    ("ET", "Ethiopia", &["ET"]),
    ("KE", "Kenya", &["5Z"]),
    ("TZ", "Tanzania", &["5H"]),
    ("MZ", "Mozambique", &["C9"]),
    ("ZW", "Zimbabwe", &["Z2"]),
    ("NA", "Namibia", &["V5"]),
    ("BW", "Botswana", &["A2"]),
    ("MG", "Madagascar", &["5R"]),
    ("MU", "Mauritius", &["3B"]),
    ("RE", "Reunion", &["FR"]),
    ("SC", "Seychelles", &["S7"]),
    ("CV", "Cape Verde", &["D4"]),
    ("SH", "Saint Helena", &["ZD"]),
    ("TF", "French Southern Territories", &["FT"]),
    ("CY", "Cyprus", &["5B"]),
    ("MT", "Malta", &["9H"]),
    ("MC", "Monaco", &["3A"]),
    ("AD", "Andorra", &["C3"]),
    ("AQ", "Antarctica", &["KC"]),
];

/// Real cities: (name, country, lat, lon, weight, call area, prefix override).
const CITIES: &[City] = &[
    // Japan (call areas 1 Kanto, 2 Tokai, 3 Kansai, 4 Chugoku, 5 Shikoku, 6 Kyushu, 7 Tohoku, 8 Hokkaido, 9 Hokuriku, 0 Shinetsu)
    ("Tokyo", "JP", 35.68, 139.69, 8.0, 1, ""),
    ("Yokohama", "JP", 35.44, 139.64, 4.0, 1, ""),
    ("Saitama", "JP", 35.86, 139.65, 2.0, 1, ""),
    ("Chiba", "JP", 35.61, 140.12, 1.5, 1, ""),
    ("Osaka", "JP", 34.69, 135.50, 5.0, 3, ""),
    ("Kyoto", "JP", 35.01, 135.77, 2.0, 3, ""),
    ("Kobe", "JP", 34.69, 135.20, 2.0, 3, ""),
    ("Nara", "JP", 34.69, 135.80, 1.0, 3, ""),
    ("Nagoya", "JP", 35.18, 136.91, 4.0, 2, ""),
    ("Shizuoka", "JP", 34.98, 138.38, 1.5, 2, ""),
    ("Hamamatsu", "JP", 34.71, 137.73, 1.0, 2, ""),
    ("Sapporo", "JP", 43.06, 141.35, 2.0, 8, ""),
    ("Sendai", "JP", 38.27, 140.87, 2.0, 7, ""),
    ("Aomori", "JP", 40.82, 140.74, 0.7, 7, ""),
    ("Hiroshima", "JP", 34.39, 132.46, 2.0, 4, ""),
    ("Okayama", "JP", 34.66, 133.93, 1.0, 4, ""),
    ("Matsuyama", "JP", 33.84, 132.77, 1.0, 5, ""),
    ("Fukuoka", "JP", 33.59, 130.40, 3.0, 6, ""),
    ("Kagoshima", "JP", 31.60, 130.56, 1.0, 6, ""),
    ("Naha", "JP", 26.21, 127.68, 1.0, 6, ""),
    ("Kanazawa", "JP", 36.56, 136.66, 1.0, 9, ""),
    ("Niigata", "JP", 37.92, 139.04, 1.0, 0, ""),
    ("Nagano", "JP", 36.65, 138.18, 0.8, 0, ""),
    // United States (call area = state)
    ("New York", "US", 40.71, -74.01, 6.0, 2, ""),
    ("Buffalo", "US", 42.89, -78.88, 1.2, 2, ""),
    ("Albany", "US", 42.65, -73.76, 1.0, 2, ""),
    ("Boston", "US", 42.36, -71.06, 4.0, 1, ""),
    ("Hartford", "US", 41.76, -72.68, 1.5, 1, ""),
    ("Portland ME", "US", 43.66, -70.26, 1.0, 1, ""),
    ("Burlington", "US", 44.48, -73.21, 0.8, 1, ""),
    ("Philadelphia", "US", 39.95, -75.17, 4.0, 3, ""),
    ("Pittsburgh", "US", 40.44, -80.00, 2.0, 3, ""),
    ("Baltimore", "US", 39.29, -76.61, 2.5, 3, ""),
    ("Washington", "US", 38.91, -77.04, 3.5, 3, ""),
    ("Richmond", "US", 37.54, -77.44, 1.5, 4, ""),
    ("Raleigh", "US", 35.78, -78.64, 2.0, 4, ""),
    ("Charlotte", "US", 35.23, -80.84, 2.5, 4, ""),
    ("Charleston", "US", 32.78, -79.93, 1.0, 4, ""),
    ("Atlanta", "US", 33.75, -84.39, 4.0, 4, ""),
    ("Miami", "US", 25.76, -80.19, 3.0, 4, ""),
    ("Orlando", "US", 28.54, -81.38, 2.5, 4, ""),
    ("Tampa", "US", 27.95, -82.46, 2.5, 4, ""),
    ("Nashville", "US", 36.16, -86.78, 2.0, 4, ""),
    ("Knoxville", "US", 35.96, -83.92, 1.5, 4, ""),
    ("Memphis", "US", 35.15, -90.05, 1.2, 4, ""),
    ("Louisville", "US", 38.25, -85.76, 1.5, 4, ""),
    ("Birmingham", "US", 33.52, -86.80, 1.5, 4, ""),
    ("Chicago", "US", 41.88, -87.63, 5.0, 9, ""),
    ("Indianapolis", "US", 39.77, -86.16, 2.0, 9, ""),
    ("Milwaukee", "US", 43.04, -87.91, 1.5, 9, ""),
    ("Detroit", "US", 42.33, -83.05, 3.0, 8, ""),
    ("Cleveland", "US", 41.50, -81.69, 2.0, 8, ""),
    ("Columbus", "US", 39.96, -83.00, 2.0, 8, ""),
    ("Cincinnati", "US", 39.10, -84.51, 1.5, 8, ""),
    ("Minneapolis", "US", 44.98, -93.27, 2.5, 0, ""),
    ("St. Louis", "US", 38.63, -90.20, 2.0, 0, ""),
    ("Kansas City", "US", 39.10, -94.58, 2.0, 0, ""),
    ("Omaha", "US", 41.26, -95.93, 1.0, 0, ""),
    ("Des Moines", "US", 41.59, -93.62, 1.0, 0, ""),
    ("Fargo", "US", 46.88, -96.79, 0.6, 0, ""),
    ("Denver", "US", 39.74, -104.99, 3.5, 0, ""),
    ("Colorado Springs", "US", 38.83, -104.82, 1.5, 0, ""),
    ("Dallas", "US", 32.78, -96.80, 3.5, 5, ""),
    ("Houston", "US", 29.76, -95.37, 3.5, 5, ""),
    ("San Antonio", "US", 29.42, -98.49, 2.0, 5, ""),
    ("Austin", "US", 30.27, -97.74, 2.0, 5, ""),
    ("Oklahoma City", "US", 35.47, -97.52, 1.5, 5, ""),
    ("New Orleans", "US", 29.95, -90.07, 1.5, 5, ""),
    ("Little Rock", "US", 34.75, -92.29, 1.0, 5, ""),
    ("Albuquerque", "US", 35.08, -106.65, 1.5, 5, ""),
    ("Phoenix", "US", 33.45, -112.07, 3.5, 7, ""),
    ("Tucson", "US", 32.22, -110.97, 1.5, 7, ""),
    ("Las Vegas", "US", 36.17, -115.14, 2.0, 7, ""),
    ("Salt Lake City", "US", 40.76, -111.89, 2.0, 7, ""),
    ("Boise", "US", 43.62, -116.20, 1.0, 7, ""),
    ("Billings", "US", 45.78, -108.50, 0.6, 7, ""),
    ("Seattle", "US", 47.61, -122.33, 3.5, 7, ""),
    ("Spokane", "US", 47.66, -117.43, 1.0, 7, ""),
    ("Portland OR", "US", 45.52, -122.68, 2.5, 7, ""),
    ("Los Angeles", "US", 34.05, -118.24, 5.0, 6, ""),
    ("San Diego", "US", 32.72, -117.16, 2.5, 6, ""),
    ("San Francisco", "US", 37.77, -122.42, 2.5, 6, ""),
    ("San Jose", "US", 37.34, -121.89, 2.5, 6, ""),
    ("Sacramento", "US", 38.58, -121.49, 1.5, 6, ""),
    ("Fresno", "US", 36.74, -119.79, 1.0, 6, ""),
    ("Honolulu", "US", 21.31, -157.86, 1.2, 6, "KH"),
    ("Anchorage", "US", 61.22, -149.90, 0.8, 7, "KL"),
    ("Fairbanks", "US", 64.84, -147.72, 0.4, 7, "KL"),
    // Canada
    ("Toronto", "CA", 43.65, -79.38, 3.0, 3, ""),
    ("Ottawa", "CA", 45.42, -75.70, 1.5, 3, ""),
    ("Montreal", "CA", 45.50, -73.57, 2.0, 2, ""),
    ("Quebec City", "CA", 46.81, -71.21, 0.8, 2, ""),
    ("Halifax", "CA", 44.65, -63.58, 0.7, 1, ""),
    ("Winnipeg", "CA", 49.90, -97.14, 0.8, 4, ""),
    ("Saskatoon", "CA", 52.13, -106.67, 0.5, 5, ""),
    ("Calgary", "CA", 51.05, -114.07, 1.2, 6, ""),
    ("Edmonton", "CA", 53.55, -113.49, 1.0, 6, ""),
    ("Vancouver", "CA", 49.28, -123.12, 2.0, 7, ""),
    ("Whitehorse", "CA", 60.72, -135.06, 0.2, 255, "VY"),
    // Mexico
    ("Mexico City", "MX", 19.43, -99.13, 1.5, 1, ""),
    ("Guadalajara", "MX", 20.67, -103.35, 0.6, 1, ""),
    ("Monterrey", "MX", 25.69, -100.32, 0.6, 3, ""),
    ("Merida", "MX", 20.97, -89.62, 0.3, 255, ""),
    // Germany
    ("Berlin", "DE", 52.52, 13.41, 5.0, 255, ""),
    ("Hamburg", "DE", 53.55, 9.99, 3.5, 255, ""),
    ("Munich", "DE", 48.14, 11.58, 4.0, 255, ""),
    ("Cologne", "DE", 50.94, 6.96, 3.0, 255, ""),
    ("Frankfurt", "DE", 50.11, 8.68, 3.0, 255, ""),
    ("Stuttgart", "DE", 48.78, 9.18, 3.0, 255, ""),
    ("Dusseldorf", "DE", 51.23, 6.78, 2.5, 255, ""),
    ("Dortmund", "DE", 51.51, 7.47, 2.0, 255, ""),
    ("Leipzig", "DE", 51.34, 12.37, 1.5, 255, ""),
    ("Dresden", "DE", 51.05, 13.74, 1.5, 255, ""),
    ("Hanover", "DE", 52.37, 9.74, 2.0, 255, ""),
    ("Nuremberg", "DE", 49.45, 11.08, 2.0, 255, ""),
    ("Bremen", "DE", 53.08, 8.80, 1.2, 255, ""),
    ("Kiel", "DE", 54.32, 10.14, 0.8, 255, ""),
    // United Kingdom
    ("London", "GB", 51.51, -0.13, 5.0, 255, ""),
    ("Birmingham UK", "GB", 52.49, -1.89, 2.5, 255, ""),
    ("Manchester", "GB", 53.48, -2.24, 2.5, 255, ""),
    ("Leeds", "GB", 53.80, -1.55, 1.5, 255, ""),
    ("Liverpool", "GB", 53.41, -2.99, 1.2, 255, ""),
    ("Bristol", "GB", 51.45, -2.59, 1.5, 255, ""),
    ("Newcastle", "GB", 54.98, -1.62, 1.0, 255, ""),
    ("Glasgow", "GB", 55.86, -4.25, 1.5, 255, ""),
    ("Edinburgh", "GB", 55.95, -3.19, 1.2, 255, ""),
    ("Cardiff", "GB", 51.48, -3.18, 0.8, 255, ""),
    ("Belfast", "GB", 54.60, -5.93, 0.7, 255, ""),
    ("Plymouth", "GB", 50.38, -4.14, 0.7, 255, ""),
    // France
    ("Paris", "FR", 48.86, 2.35, 3.0, 255, ""),
    ("Lyon", "FR", 45.76, 4.84, 1.5, 255, ""),
    ("Marseille", "FR", 43.30, 5.37, 1.5, 255, ""),
    ("Toulouse", "FR", 43.60, 1.44, 1.2, 255, ""),
    ("Bordeaux", "FR", 44.84, -0.58, 1.0, 255, ""),
    ("Nantes", "FR", 47.22, -1.55, 1.0, 255, ""),
    ("Lille", "FR", 50.63, 3.06, 1.0, 255, ""),
    ("Strasbourg", "FR", 48.57, 7.75, 0.8, 255, ""),
    ("Nice", "FR", 43.70, 7.27, 0.8, 255, ""),
    // Italy
    ("Rome", "IT", 41.90, 12.50, 3.0, 255, ""),
    ("Milan", "IT", 45.46, 9.19, 3.5, 255, ""),
    ("Turin", "IT", 45.07, 7.69, 2.0, 255, ""),
    ("Naples", "IT", 40.85, 14.27, 1.8, 255, ""),
    ("Bologna", "IT", 44.49, 11.34, 1.8, 255, ""),
    ("Florence", "IT", 43.77, 11.26, 1.5, 255, ""),
    ("Genoa", "IT", 44.41, 8.93, 1.2, 255, ""),
    ("Venice", "IT", 45.44, 12.32, 1.2, 255, ""),
    ("Palermo", "IT", 38.12, 13.36, 0.9, 255, ""),
    ("Bari", "IT", 41.12, 16.87, 0.8, 255, ""),
    ("Cagliari", "IT", 39.22, 9.12, 0.5, 255, ""),
    // Spain
    ("Madrid", "ES", 40.42, -3.70, 3.0, 4, ""),
    ("Barcelona", "ES", 41.39, 2.17, 2.5, 3, ""),
    ("Valencia", "ES", 39.47, -0.38, 1.5, 5, ""),
    ("Seville", "ES", 37.39, -5.99, 1.2, 7, ""),
    ("Bilbao", "ES", 43.26, -2.93, 1.0, 2, ""),
    ("Zaragoza", "ES", 41.65, -0.89, 0.8, 2, ""),
    ("Malaga", "ES", 36.72, -4.42, 0.8, 7, ""),
    ("Palma", "ES", 39.57, 2.65, 0.6, 6, ""),
    ("Las Palmas", "ES", 28.12, -15.43, 0.6, 8, ""),
    ("Santa Cruz de Tenerife", "ES", 28.47, -16.25, 0.5, 8, ""),
    // Portugal, Benelux, Alpine, Central Europe
    ("Lisbon", "PT", 38.72, -9.14, 1.5, 255, ""),
    ("Porto", "PT", 41.15, -8.61, 0.8, 255, ""),
    ("Funchal", "PT", 32.65, -16.91, 0.3, 3, ""),
    ("Ponta Delgada", "PT", 37.74, -25.67, 0.2, 2, "CU"),
    ("Amsterdam", "NL", 52.37, 4.90, 2.0, 255, ""),
    ("Rotterdam", "NL", 51.92, 4.48, 1.2, 255, ""),
    ("Eindhoven", "NL", 51.44, 5.48, 0.9, 255, ""),
    ("Groningen", "NL", 53.22, 6.57, 0.6, 255, ""),
    ("Brussels", "BE", 50.85, 4.35, 1.5, 255, ""),
    ("Antwerp", "BE", 51.22, 4.40, 1.0, 255, ""),
    ("Liege", "BE", 50.63, 5.57, 0.6, 255, ""),
    ("Luxembourg", "LU", 49.61, 6.13, 0.4, 255, ""),
    ("Zurich", "CH", 47.38, 8.54, 1.5, 9, ""),
    ("Geneva", "CH", 46.20, 6.14, 0.8, 9, ""),
    ("Bern", "CH", 46.95, 7.45, 0.7, 9, ""),
    ("Vienna", "AT", 48.21, 16.37, 2.0, 255, ""),
    ("Graz", "AT", 47.07, 15.44, 0.8, 255, ""),
    ("Innsbruck", "AT", 47.27, 11.39, 0.6, 255, ""),
    ("Warsaw", "PL", 52.23, 21.01, 2.5, 255, ""),
    ("Krakow", "PL", 50.06, 19.94, 1.5, 255, ""),
    ("Wroclaw", "PL", 51.11, 17.04, 1.2, 255, ""),
    ("Gdansk", "PL", 54.35, 18.65, 1.0, 255, ""),
    ("Poznan", "PL", 52.41, 16.93, 1.0, 255, ""),
    ("Prague", "CZ", 50.08, 14.44, 2.0, 255, ""),
    ("Brno", "CZ", 49.20, 16.61, 1.2, 255, ""),
    ("Ostrava", "CZ", 49.82, 18.26, 0.8, 255, ""),
    ("Bratislava", "SK", 48.15, 17.11, 1.0, 255, ""),
    ("Kosice", "SK", 48.72, 21.26, 0.4, 255, ""),
    ("Budapest", "HU", 47.50, 19.04, 2.0, 255, ""),
    ("Debrecen", "HU", 47.53, 21.63, 0.5, 255, ""),
    ("Bucharest", "RO", 44.43, 26.10, 1.5, 255, ""),
    ("Cluj-Napoca", "RO", 46.77, 23.59, 0.8, 255, ""),
    ("Sofia", "BG", 42.70, 23.32, 1.0, 255, ""),
    ("Varna", "BG", 43.21, 27.91, 0.4, 255, ""),
    ("Belgrade", "RS", 44.79, 20.45, 1.2, 255, ""),
    ("Novi Sad", "RS", 45.27, 19.83, 0.4, 255, ""),
    ("Zagreb", "HR", 45.81, 15.98, 1.0, 255, ""),
    ("Split", "HR", 43.51, 16.44, 0.4, 255, ""),
    ("Ljubljana", "SI", 46.06, 14.51, 0.9, 255, ""),
    ("Sarajevo", "BA", 43.86, 18.41, 0.4, 255, ""),
    ("Athens", "GR", 37.98, 23.73, 1.2, 255, ""),
    ("Thessaloniki", "GR", 40.64, 22.94, 0.6, 255, ""),
    ("Heraklion", "GR", 35.34, 25.14, 0.3, 9, ""),
    ("Istanbul", "TR", 41.01, 28.98, 1.0, 255, ""),
    ("Ankara", "TR", 39.93, 32.86, 0.7, 255, ""),
    ("Izmir", "TR", 38.42, 27.14, 0.4, 255, ""),
    // Eastern Europe / Baltics / Nordics
    ("Kyiv", "UA", 50.45, 30.52, 1.5, 255, ""),
    ("Kharkiv", "UA", 49.99, 36.23, 0.7, 255, ""),
    ("Lviv", "UA", 49.84, 24.03, 0.6, 255, ""),
    ("Odesa", "UA", 46.48, 30.73, 0.5, 255, ""),
    ("Minsk", "BY", 53.90, 27.57, 0.7, 255, ""),
    ("Vilnius", "LT", 54.69, 25.28, 0.7, 255, ""),
    ("Riga", "LV", 56.95, 24.11, 0.6, 255, ""),
    ("Tallinn", "EE", 59.44, 24.75, 0.6, 255, ""),
    ("Helsinki", "FI", 60.17, 24.94, 1.8, 255, ""),
    ("Tampere", "FI", 61.50, 23.76, 0.6, 255, ""),
    ("Oulu", "FI", 65.01, 25.47, 0.4, 255, ""),
    ("Stockholm", "SE", 59.33, 18.07, 1.8, 255, ""),
    ("Gothenburg", "SE", 57.71, 11.97, 1.0, 255, ""),
    ("Malmo", "SE", 55.60, 13.00, 0.8, 255, ""),
    ("Umea", "SE", 63.83, 20.26, 0.3, 255, ""),
    ("Oslo", "NO", 59.91, 10.75, 1.5, 255, ""),
    ("Bergen", "NO", 60.39, 5.32, 0.6, 255, ""),
    ("Tromso", "NO", 69.65, 18.96, 0.3, 255, ""),
    ("Copenhagen", "DK", 55.68, 12.57, 1.5, 255, ""),
    ("Aarhus", "DK", 56.16, 10.20, 0.6, 255, ""),
    ("Reykjavik", "IS", 64.15, -21.94, 0.4, 255, ""),
    ("Dublin", "IE", 53.35, -6.26, 1.2, 255, ""),
    ("Cork", "IE", 51.90, -8.47, 0.5, 255, ""),
    // Russia (call areas: 1 NW, 3 Moscow, 4 Volga/Centre, 6 South, 9 Urals/Siberia, 0 Far East/Siberia)
    ("Moscow", "RU", 55.76, 37.62, 4.0, 3, ""),
    ("Saint Petersburg", "RU", 59.93, 30.34, 2.5, 1, ""),
    ("Nizhny Novgorod", "RU", 56.33, 44.00, 1.0, 4, ""),
    ("Kazan", "RU", 55.79, 49.12, 1.0, 4, ""),
    ("Samara", "RU", 53.20, 50.15, 0.8, 4, ""),
    ("Rostov-on-Don", "RU", 47.22, 39.72, 1.0, 6, ""),
    ("Krasnodar", "RU", 45.04, 38.98, 1.0, 6, ""),
    ("Yekaterinburg", "RU", 56.84, 60.60, 1.2, 9, ""),
    ("Chelyabinsk", "RU", 55.16, 61.40, 0.8, 9, ""),
    ("Novosibirsk", "RU", 55.03, 82.92, 1.2, 9, ""),
    ("Omsk", "RU", 54.99, 73.37, 0.6, 9, ""),
    ("Krasnoyarsk", "RU", 56.01, 92.85, 0.8, 0, ""),
    ("Irkutsk", "RU", 52.29, 104.30, 0.6, 0, ""),
    ("Vladivostok", "RU", 43.12, 131.89, 0.8, 0, ""),
    ("Khabarovsk", "RU", 48.48, 135.08, 0.5, 0, ""),
    ("Yakutsk", "RU", 62.04, 129.74, 0.3, 0, ""),
    ("Kaliningrad", "RU", 54.71, 20.51, 0.6, 2, ""),
    ("Murmansk", "RU", 68.97, 33.09, 0.3, 1, ""),
    // Central Asia, Caucasus, Middle East
    ("Almaty", "KZ", 43.24, 76.89, 0.5, 255, ""),
    ("Astana", "KZ", 51.17, 71.43, 0.3, 255, ""),
    ("Tashkent", "UZ", 41.30, 69.24, 0.3, 255, ""),
    ("Tbilisi", "GE", 41.72, 44.79, 0.3, 255, ""),
    ("Yerevan", "AM", 40.18, 44.51, 0.3, 255, ""),
    ("Baku", "AZ", 40.41, 49.87, 0.3, 255, ""),
    ("Tel Aviv", "IL", 32.09, 34.78, 0.7, 255, ""),
    ("Haifa", "IL", 32.79, 34.99, 0.3, 255, ""),
    ("Amman", "JO", 31.95, 35.93, 0.2, 255, ""),
    ("Beirut", "LB", 33.89, 35.50, 0.2, 255, ""),
    ("Riyadh", "SA", 24.71, 46.68, 0.3, 255, ""),
    ("Dubai", "AE", 25.20, 55.27, 0.3, 255, ""),
    ("Tehran", "IR", 35.69, 51.39, 0.4, 255, ""),
    ("Nicosia", "CY", 35.19, 33.38, 0.3, 255, ""),
    ("Valletta", "MT", 35.90, 14.51, 0.3, 255, ""),
    ("Monaco", "MC", 43.74, 7.42, 0.2, 255, ""),
    ("Andorra la Vella", "AD", 42.51, 1.52, 0.2, 255, ""),
    // South and East Asia
    ("New Delhi", "IN", 28.61, 77.21, 1.2, 255, ""),
    ("Mumbai", "IN", 19.08, 72.88, 1.0, 255, ""),
    ("Bangalore", "IN", 12.97, 77.59, 0.9, 255, ""),
    ("Chennai", "IN", 13.08, 80.27, 0.7, 255, ""),
    ("Kolkata", "IN", 22.57, 88.36, 0.7, 255, ""),
    ("Karachi", "PK", 24.86, 67.01, 0.3, 255, ""),
    ("Dhaka", "BD", 23.81, 90.41, 0.2, 255, ""),
    ("Colombo", "LK", 6.93, 79.86, 0.2, 255, ""),
    ("Kathmandu", "NP", 27.72, 85.32, 0.1, 255, ""),
    ("Beijing", "CN", 39.90, 116.41, 1.2, 255, ""),
    ("Shanghai", "CN", 31.23, 121.47, 1.0, 255, ""),
    ("Guangzhou", "CN", 23.13, 113.26, 0.7, 255, ""),
    ("Chengdu", "CN", 30.57, 104.07, 0.5, 255, ""),
    ("Harbin", "CN", 45.80, 126.53, 0.4, 255, ""),
    ("Taipei", "TW", 25.03, 121.57, 1.2, 255, ""),
    ("Hong Kong", "HK", 22.32, 114.17, 0.7, 255, ""),
    ("Seoul", "KR", 37.57, 126.98, 2.5, 255, ""),
    ("Busan", "KR", 35.18, 129.08, 1.0, 255, ""),
    ("Daegu", "KR", 35.87, 128.60, 0.6, 255, ""),
    ("Ulaanbaatar", "MN", 47.89, 106.91, 0.1, 255, ""),
    ("Bangkok", "TH", 13.76, 100.50, 0.8, 255, ""),
    ("Chiang Mai", "TH", 18.79, 98.98, 0.2, 255, ""),
    ("Hanoi", "VN", 21.03, 105.85, 0.3, 255, ""),
    ("Ho Chi Minh City", "VN", 10.82, 106.63, 0.3, 255, ""),
    ("Kuala Lumpur", "MY", 3.139, 101.69, 0.4, 255, ""),
    ("Singapore", "SG", 1.35, 103.82, 0.4, 255, ""),
    ("Jakarta", "ID", -6.21, 106.85, 0.7, 255, ""),
    ("Surabaya", "ID", -7.25, 112.75, 0.3, 255, ""),
    ("Manila", "PH", 14.60, 120.98, 0.8, 255, ""),
    ("Cebu", "PH", 10.32, 123.89, 0.2, 255, ""),
    // Oceania and Pacific
    ("Sydney", "AU", -33.87, 151.21, 2.0, 2, ""),
    ("Melbourne", "AU", -37.81, 144.96, 2.0, 3, ""),
    ("Brisbane", "AU", -27.47, 153.03, 1.2, 4, ""),
    ("Adelaide", "AU", -34.93, 138.60, 0.9, 5, ""),
    ("Perth", "AU", -31.95, 115.86, 1.0, 6, ""),
    ("Hobart", "AU", -42.88, 147.33, 0.4, 7, ""),
    ("Darwin", "AU", -12.46, 130.84, 0.2, 8, ""),
    ("Canberra", "AU", -35.28, 149.13, 0.4, 1, ""),
    ("Auckland", "NZ", -36.85, 174.76, 1.0, 255, ""),
    ("Wellington", "NZ", -41.29, 174.78, 0.6, 255, ""),
    ("Christchurch", "NZ", -43.53, 172.64, 0.5, 255, ""),
    ("Port Moresby", "PG", -9.44, 147.18, 0.1, 2, ""),
    ("Suva", "FJ", -18.14, 178.44, 0.1, 2, ""),
    ("Papeete", "PF", -17.54, -149.57, 0.1, 255, ""),
    ("Noumea", "NC", -22.28, 166.46, 0.1, 255, ""),
    ("Apia", "WS", -13.83, -171.76, 0.05, 255, ""),
    ("Nuku'alofa", "TO", -21.14, -175.20, 0.05, 255, ""),
    ("Port Vila", "VU", -17.73, 168.32, 0.05, 255, ""),
    ("Honiara", "SB", -9.43, 159.95, 0.05, 255, ""),
    ("Tarawa", "KI", 1.33, 172.98, 0.05, 255, ""),
    ("Funafuti", "TV", -8.52, 179.20, 0.05, 2, ""),
    ("Yaren", "NR", -0.55, 166.92, 0.05, 255, ""),
    ("Koror", "PW", 7.34, 134.48, 0.05, 255, ""),
    ("Majuro", "MH", 7.09, 171.38, 0.05, 255, ""),
    ("Pohnpei", "FM", 6.96, 158.21, 0.05, 255, ""),
    ("Rarotonga", "CK", -21.21, -159.78, 0.05, 255, ""),
    ("Alofi", "NU", -19.06, -169.92, 0.05, 255, ""),
    ("Adamstown", "PN", -25.07, -130.10, 0.05, 6, ""),
    ("Hagatna", "GU", 13.48, 144.75, 0.1, 2, ""),
    ("Hilo", "US", 19.71, -155.09, 0.2, 6, "KH"),
    ("Midway Atoll", "US", 28.21, -177.38, 0.02, 4, "KH"),
    ("Wake Island", "US", 19.28, 166.65, 0.02, 9, "KH"),
    ("Easter Island", "CL", -27.11, -109.35, 0.05, 0, "CE"),
    // South America
    ("Sao Paulo", "BR", -23.55, -46.63, 3.5, 2, ""),
    ("Rio de Janeiro", "BR", -22.91, -43.17, 2.5, 1, ""),
    ("Belo Horizonte", "BR", -19.92, -43.94, 1.5, 4, ""),
    ("Brasilia", "BR", -15.79, -47.88, 1.2, 255, ""),
    ("Curitiba", "BR", -25.43, -49.27, 1.2, 5, ""),
    ("Porto Alegre", "BR", -30.03, -51.23, 1.2, 3, ""),
    ("Salvador", "BR", -12.97, -38.51, 0.8, 6, ""),
    ("Recife", "BR", -8.05, -34.88, 0.7, 7, ""),
    ("Fortaleza", "BR", -3.73, -38.52, 0.6, 8, ""),
    ("Manaus", "BR", -3.12, -60.02, 0.3, 8, ""),
    ("Buenos Aires", "AR", -34.60, -58.38, 2.0, 255, ""),
    ("Cordoba", "AR", -31.42, -64.18, 0.6, 255, ""),
    ("Mendoza", "AR", -32.89, -68.83, 0.4, 255, ""),
    ("Ushuaia", "AR", -54.80, -68.30, 0.1, 255, ""),
    ("Santiago", "CL", -33.45, -70.67, 0.9, 255, ""),
    ("Valparaiso", "CL", -33.05, -71.62, 0.3, 255, ""),
    ("Punta Arenas", "CL", -53.16, -70.91, 0.1, 255, ""),
    ("Montevideo", "UY", -34.90, -56.16, 0.5, 255, ""),
    ("Asuncion", "PY", -25.26, -57.58, 0.2, 255, ""),
    ("La Paz", "BO", -16.50, -68.15, 0.1, 255, ""),
    ("Lima", "PE", -12.05, -77.04, 0.4, 255, ""),
    ("Quito", "EC", -0.18, -78.47, 0.2, 255, ""),
    ("Bogota", "CO", 4.71, -74.07, 0.6, 255, ""),
    ("Caracas", "VE", 10.48, -66.90, 0.4, 255, ""),
    ("Stanley", "FK", -51.70, -57.85, 0.05, 8, ""),
    // Central America and Caribbean
    ("San Jose CR", "CR", 9.93, -84.08, 0.4, 255, ""),
    ("Panama City", "PA", 8.98, -79.52, 0.2, 255, ""),
    ("Guatemala City", "GT", 14.63, -90.51, 0.1, 255, ""),
    ("Havana", "CU", 23.11, -82.37, 0.5, 255, ""),
    ("Santo Domingo", "DO", 18.49, -69.93, 0.3, 255, ""),
    ("Kingston", "JM", 18.00, -76.79, 0.1, 255, ""),
    ("San Juan", "PR", 18.47, -66.11, 0.5, 4, ""),
    ("Hamilton", "BM", 32.29, -64.78, 0.1, 9, ""),
    // North Atlantic and Arctic DX
    ("Nuuk", "GL", 64.18, -51.72, 0.05, 255, ""),
    ("Torshavn", "FO", 62.01, -6.77, 0.05, 255, ""),
    ("Longyearbyen", "SJ", 78.22, 15.63, 0.05, 255, ""),
    // Africa
    ("Johannesburg", "ZA", -26.20, 28.05, 0.7, 255, ""),
    ("Cape Town", "ZA", -33.92, 18.42, 0.6, 255, ""),
    ("Durban", "ZA", -29.86, 31.02, 0.3, 255, ""),
    ("Cairo", "EG", 30.04, 31.24, 0.4, 255, ""),
    ("Casablanca", "MA", 33.57, -7.59, 0.2, 255, ""),
    ("Algiers", "DZ", 36.75, 3.06, 0.2, 255, ""),
    ("Tunis", "TN", 36.81, 10.18, 0.15, 255, ""),
    ("Dakar", "SN", 14.72, -17.47, 0.1, 255, ""),
    ("Accra", "GH", 5.60, -0.19, 0.1, 1, ""),
    ("Lagos", "NG", 6.52, 3.38, 0.15, 255, ""),
    ("Addis Ababa", "ET", 9.03, 38.74, 0.05, 255, ""),
    ("Nairobi", "KE", -1.29, 36.82, 0.15, 255, ""),
    ("Dar es Salaam", "TZ", -6.79, 39.21, 0.05, 255, ""),
    ("Maputo", "MZ", -25.97, 32.57, 0.05, 255, ""),
    ("Harare", "ZW", -17.83, 31.05, 0.05, 255, ""),
    ("Windhoek", "NA", -22.56, 17.08, 0.05, 255, ""),
    ("Gaborone", "BW", -24.65, 25.91, 0.05, 255, ""),
    ("Antananarivo", "MG", -18.88, 47.51, 0.05, 255, ""),
    ("Port Louis", "MU", -20.16, 57.50, 0.1, 8, ""),
    ("Saint-Denis", "RE", -20.88, 55.45, 0.1, 255, ""),
    ("Victoria", "SC", -4.62, 55.45, 0.05, 255, ""),
    ("Praia", "CV", 14.93, -23.51, 0.05, 255, ""),
    ("Jamestown", "SH", -15.93, -5.72, 0.03, 7, ""),
    ("Georgetown Ascension", "SH", -7.93, -14.42, 0.03, 8, ""),
    ("Edinburgh of the Seven Seas", "SH", -37.07, -12.31, 0.02, 9, ""),
    ("Port-aux-Francais", "TF", -49.35, 70.22, 0.02, 5, ""),
    // Antarctic research bases
    ("McMurdo Station", "AQ", -77.85, 166.67, 0.05, 4, "KC"),
    ("Rothera Research Station", "AQ", -67.57, -68.13, 0.03, 8, "VP"),
    ("Casey Station", "AQ", -66.28, 110.53, 0.03, 0, "VK"),
    ("Mawson Station", "AQ", -67.60, 62.87, 0.03, 0, "VK"),
    ("Syowa Station", "AQ", -69.00, 39.58, 0.03, 1, "8J"),
    ("Neumayer Station", "AQ", -70.67, -8.27, 0.03, 0, "DP"),
    ("Vernadsky Station", "AQ", -65.25, -64.26, 0.03, 1, "EM"),
    ("Amundsen-Scott South Pole", "AQ", -90.0, 0.0, 0.02, 4, "KC"),
];

const NAMES: [&str; 60] = [
    "Hans", "Klaus", "Peter", "Jan", "Piotr", "Marek", "Giuseppe", "Marco", "Luca", "Pierre",
    "Jean", "Antoine", "Carlos", "Miguel", "Javier", "Joao", "Pedro", "Lars", "Erik", "Olof",
    "Mikko", "Juha", "Ivan", "Sergei", "Dmitri", "Andrei", "Vytas", "Tomas", "John", "James",
    "Robert", "William", "Michael", "David", "Richard", "Thomas", "Charles", "Steve", "Kevin", "Brian",
    "Hiroshi", "Kenji", "Takeshi", "Yuki", "Daichi", "Min-jun", "Wei", "Raj", "Anil", "Sanjay",
    "Ahmed", "Omar", "Kofi", "Thabo", "Liam", "Noah", "Oliver", "Mateo", "Diego", "Andrew",
];

const POWERS: [(f64, f64); 6] = [
    (5.0, 10.0),
    (10.0, 12.0),
    (50.0, 18.0),
    (100.0, 35.0),
    (400.0, 15.0),
    (1000.0, 10.0),
];

const ANTENNAS: [(AntennaKind, f64); 5] = [
    (AntennaKind::HalfWaveDipole, 40.0),
    (AntennaKind::QuarterWaveVertical, 20.0),
    (AntennaKind::Yagi3El, 15.0),
    (AntennaKind::LongWire, 15.0),
    (AntennaKind::MagneticLoop, 10.0),
];

/// (CW dial, FT8 dial) in Hz for 80/40/30/20/17/15/10 m.
const BANDS: [(f64, f64); 7] = [
    (3.558e6, 3.573e6),
    (7.030e6, 7.074e6),
    (10.116e6, 10.136e6),
    (14.030e6, 14.074e6),
    (18.085e6, 18.100e6),
    (21.030e6, 21.074e6),
    (28.030e6, 28.074e6),
];

/// Base probability of being on air for each local hour.
const BASE_ACTIVITY: [f64; 24] = [
    0.12, 0.06, 0.04, 0.03, 0.03, 0.05, // 00..05
    0.25, 0.30, 0.25, 0.15, 0.12, 0.12, // 06..11
    0.12, 0.12, 0.14, 0.16, 0.20, 0.30, // 12..17
    0.45, 0.55, 0.60, 0.55, 0.45, 0.28, // 18..23
];

fn pick_weighted(rng: &mut Rng, weights: &[f64]) -> usize {
    let total: f64 = weights.iter().sum();
    let mut x = rng.uniform() * total;
    for (i, w) in weights.iter().enumerate() {
        if x < *w {
            return i;
        }
        x -= *w;
    }
    weights.len() - 1
}

fn pick_index(rng: &mut Rng, n: usize) -> usize {
    ((rng.uniform() * n as f64) as usize).min(n - 1)
}

fn letter(rng: &mut Rng) -> char {
    (b'A' + pick_index(rng, 26) as u8) as char
}

fn country_of(cc: &str) -> (&'static str, &'static [&'static str]) {
    COUNTRIES
        .iter()
        .find(|c| c.0 == cc)
        .map(|c| (c.1, c.2))
        .unwrap_or(("Unknown", &["W"]))
}

/// Prefixes usable for `c` (its override, else the country's ITU blocks).
fn city_prefixes(c: &City) -> Vec<&'static str> {
    if c.6.is_empty() {
        country_of(c.1).1.to_vec()
    } else {
        vec![c.6]
    }
}

fn make_call(rng: &mut Rng, c: &City) -> String {
    let prefixes = city_prefixes(c);
    let mut s = String::from(prefixes[pick_index(rng, prefixes.len())]);
    let digit = if c.5 <= 9 { c.5 } else { pick_index(rng, 10) as u8 };
    s.push((b'0' + digit) as char);
    let n = 2 + pick_index(rng, 2);
    for _ in 0..n {
        s.push(letter(rng));
    }
    s
}

/// Six-character Maidenhead locator.
fn maidenhead(pos: LatLon) -> String {
    let lon = (pos.lon_deg + 180.0).clamp(0.0, 359.999_999);
    let lat = (pos.lat_deg + 90.0).clamp(0.0, 179.999_999);
    let f_lon = (lon / 20.0) as u8;
    let f_lat = (lat / 10.0) as u8;
    let s_lon = ((lon % 20.0) / 2.0) as u8;
    let s_lat = (lat % 10.0) as u8;
    let ss_lon = (((lon % 2.0) * 12.0) as u8).min(23);
    let ss_lat = (((lat % 1.0) * 24.0) as u8).min(23);
    let mut g = String::with_capacity(6);
    g.push((b'A' + f_lon) as char);
    g.push((b'A' + f_lat) as char);
    g.push((b'0' + s_lon) as char);
    g.push((b'0' + s_lat) as char);
    g.push((b'a' + ss_lon) as char);
    g.push((b'a' + ss_lat) as char);
    g
}

/// Deterministically generate `count` personas from `seed`.
pub fn generate(seed: u64, count: usize) -> Vec<Persona> {
    let mut rng = Rng::new(seed ^ 0x5045_5253_4f4e_4131);
    let town_w: Vec<f64> = CITIES.iter().map(|t| t.4).collect();
    let power_w: Vec<f64> = POWERS.iter().map(|p| p.1).collect();
    let ant_w: Vec<f64> = ANTENNAS.iter().map(|a| a.1).collect();
    let mut used: HashSet<String> = HashSet::new();
    let mut out = Vec::with_capacity(count);

    for id in 0..count {
        let t = &CITIES[pick_weighted(&mut rng, &town_w)];
        let mut call = make_call(&mut rng, t);
        while !used.insert(call.clone()) {
            call = make_call(&mut rng, t);
        }
        let name = NAMES[pick_index(&mut rng, NAMES.len())].to_string();

        // A few km of jitter so stations sit inside the city, not on one point.
        let lat = (t.2 + (rng.uniform() - 0.5) * 0.2).clamp(-89.9, 89.9);
        let mut lon = t.3 + (rng.uniform() - 0.5) * 0.3;
        if lon > 180.0 {
            lon -= 360.0;
        } else if lon < -180.0 {
            lon += 360.0;
        }
        let pos = LatLon::new(lat, lon);
        let grid = maidenhead(pos);

        let power = POWERS[pick_weighted(&mut rng, &power_w)].0;
        let antenna = ANTENNAS[pick_weighted(&mut rng, &ant_w)].0;
        let wpm = (12.0 + rng.uniform() * 23.0).round();

        let mut modes = Vec::new();
        if rng.uniform() < 0.60 {
            modes.push(Mode::Ft8);
        }
        if rng.uniform() < 0.45 {
            modes.push(Mode::Cw);
        }
        if rng.uniform() < 0.15 {
            modes.push(Mode::Psk31);
        }
        if rng.uniform() < 0.10 {
            modes.push(Mode::Rtty);
        }
        if modes.is_empty() {
            modes.push(if rng.uniform() < 0.5 { Mode::Ft8 } else { Mode::Cw });
        }
        let has_ft8 = modes.contains(&Mode::Ft8);
        let has_other = modes.iter().any(|m| *m != Mode::Ft8);

        // 2..=5 distinct bands (partial Fisher-Yates over the seven).
        let nb = 2 + pick_index(&mut rng, 4);
        let mut idx: Vec<usize> = (0..BANDS.len()).collect();
        for i in 0..nb {
            let j = i + pick_index(&mut rng, idx.len() - i);
            idx.swap(i, j);
        }
        let mut chosen: Vec<usize> = idx[..nb].to_vec();
        chosen.sort_unstable();
        let mut bands_hz = Vec::new();
        for b in chosen {
            if has_other {
                bands_hz.push(BANDS[b].0);
            }
            if has_ft8 {
                bands_hz.push(BANDS[b].1);
            }
        }

        let scale = 0.7 + rng.uniform() * 0.6;
        let mut hourly_activity = [0.0; 24];
        for (h, a) in hourly_activity.iter_mut().enumerate() {
            let jitter = 0.9 + rng.uniform() * 0.2;
            *a = (BASE_ACTIVITY[h] * scale * jitter).clamp(0.0, 1.0);
        }

        out.push(Persona {
            id: id as u32,
            call,
            name,
            city: t.0.to_string(),
            country: country_of(t.1).0.to_string(),
            country_code: t.1.to_string(),
            grid,
            pos,
            power_w: power,
            antenna,
            wpm,
            modes,
            bands_hz,
            hourly_activity,
            talkative: rng.uniform(),
            sloppy: rng.uniform() * rng.uniform(),
        });
    }
    out
}

/// Local mean solar hour in `[0, 24)` for a UTC hour and longitude (east positive).
pub fn local_hour(utc_hours: f64, lon_deg: f64) -> f64 {
    (utc_hours + lon_deg / 15.0).rem_euclid(24.0)
}

/// Whether the persona is on air now (Bernoulli draw by the local hour).
pub fn is_active_now(p: &Persona, utc_hours: f64, rng: &mut Rng) -> bool {
    let h = (local_hour(utc_hours, p.pos.lon_deg) as usize).min(23);
    rng.uniform() < p.hourly_activity[h]
}

/// The persona's dial frequency with the best (highest) score, if any.
pub fn best_band(p: &Persona, muf_by_band: &dyn Fn(f64) -> f64) -> Option<f64> {
    let mut best: Option<(f64, f64)> = None;
    for &f in &p.bands_hz {
        let s = muf_by_band(f);
        match best {
            Some((_, bs)) if bs >= s => {}
            _ => best = Some((f, s)),
        }
    }
    best.map(|b| b.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_and_count() {
        let a = generate(7, 50);
        let b = generate(7, 50);
        assert_eq!(a.len(), 50);
        for (x, y) in a.iter().zip(b.iter()) {
            assert_eq!(x.call, y.call);
            assert_eq!(x.pos.lat_deg, y.pos.lat_deg);
            assert_eq!(x.bands_hz, y.bands_hz);
        }
        assert_ne!(generate(8, 50)[0].call, a[0].call);
    }

    #[test]
    fn positions_valid_and_calls_unique() {
        let v = generate(1, 500);
        let mut seen = HashSet::new();
        for p in &v {
            assert!(p.pos.lat_deg.abs() <= 90.0);
            assert!(p.pos.lon_deg.abs() <= 180.0);
            assert!(seen.insert(p.call.clone()));
            assert_eq!(p.grid.len(), 6);
            assert!(p.bands_hz.len() >= 2);
            assert!(!p.modes.is_empty());
            assert!((12.0..=35.0).contains(&p.wpm));
        }
    }

    fn decode_grid(g: &str) -> (f64, f64) {
        let b = g.as_bytes();
        let lon = (b[0] - b'A') as f64 * 20.0 + (b[2] - b'0') as f64 * 2.0 + (b[4] - b'a') as f64 / 12.0 + 1.0 / 24.0 - 180.0;
        let lat = (b[1] - b'A') as f64 * 10.0 + (b[3] - b'0') as f64 + (b[5] - b'a') as f64 / 24.0 + 1.0 / 48.0 - 90.0;
        (lat, lon)
    }

    fn city_of(p: &Persona) -> &'static City {
        CITIES.iter().find(|c| c.0 == p.city && c.1 == p.country_code).unwrap()
    }

    #[test]
    fn city_table_is_big_and_known() {
        assert!(CITIES.len() >= 250, "{}", CITIES.len());
        for c in CITIES {
            assert!(COUNTRIES.iter().any(|k| k.0 == c.1), "unknown country {}", c.1);
            assert!(c.2.abs() <= 90.0 && c.3.abs() <= 180.0 && c.4 > 0.0);
        }
    }

    #[test]
    fn prefixes_match_country() {
        for p in generate(11, 3000) {
            let (name, _) = country_of(&p.country_code);
            assert_eq!(p.country, name);
            let city = city_of(&p);
            let pf = city_prefixes(city);
            // A call is prefix + digit, and one block can be a prefix of another
            // ("I" of "IK"), so pick the prefix that is followed by the digit.
            let used = pf
                .iter()
                .find(|x| p.call.starts_with(*x) && p.call.as_bytes().get(x.len()).is_some_and(|b| b.is_ascii_digit()))
                .unwrap_or_else(|| panic!("{} {}", p.call, p.country_code));
            let rest = p.call[used.len()..].as_bytes();
            assert!(rest[0].is_ascii_digit());
            if city.5 <= 9 {
                assert_eq!(rest[0], b'0' + city.5, "{}", p.call);
            }
        }
    }

    #[test]
    fn grid_valid_and_near_city() {
        for p in generate(12, 1000) {
            let b = p.grid.as_bytes();
            assert_eq!(b.len(), 6);
            assert!((b'A'..=b'R').contains(&b[0]) && (b'A'..=b'R').contains(&b[1]));
            assert!(b[2].is_ascii_digit() && b[3].is_ascii_digit());
            assert!((b'a'..=b'x').contains(&b[4]) && (b'a'..=b'x').contains(&b[5]));
            let (lat, lon) = decode_grid(&p.grid);
            assert!((lat - p.pos.lat_deg).abs() < 0.05, "{} {}", p.grid, p.pos.lat_deg);
            assert!((lon - p.pos.lon_deg).abs() < 0.1, "{} {}", p.grid, p.pos.lon_deg);
            assert!((p.pos.lat_deg - city_of(&p).2).abs() <= 0.11);
        }
    }

    #[test]
    fn heavy_countries_dominate() {
        let v = generate(13, 4000);
        let n = |cc: &str| v.iter().filter(|p| p.country_code == cc).count();
        assert!(n("US") > n("DE") && n("JP") > n("FR") && n("DE") > n("ZA") * 5);
    }

    #[test]
    fn activity_profile() {
        let v = generate(3, 200);
        let avg = |h: usize| v.iter().map(|p| p.hourly_activity[h]).sum::<f64>() / v.len() as f64;
        assert!(avg(3) < 0.08, "03h {}", avg(3));
        assert!(avg(20) > 0.35, "20h {}", avg(20));
        assert!(avg(20) > 5.0 * avg(3));
    }

    #[test]
    fn power_levels_and_longitude_spread() {
        let v = generate(5, 1000);
        for lvl in [5.0, 10.0, 50.0, 100.0, 400.0, 1000.0] {
            assert!(v.iter().any(|p| p.power_w == lvl), "missing {lvl}");
        }
        let n = v.len() as f64;
        let mean = v.iter().map(|p| p.pos.lon_deg).sum::<f64>() / n;
        let var = v.iter().map(|p| (p.pos.lon_deg - mean).powi(2)).sum::<f64>() / n;
        assert!(var.sqrt() > 40.0, "std {}", var.sqrt());
    }

    #[test]
    fn local_hour_wraps() {
        assert!((local_hour(23.0, 30.0) - 1.0).abs() < 1e-9);
        assert!((local_hour(1.0, -45.0) - 22.0).abs() < 1e-9);
        assert!((local_hour(12.0, 0.0) - 12.0).abs() < 1e-9);
        let h = local_hour(47.5, 179.0);
        assert!((0.0..24.0).contains(&h));
    }

    #[test]
    fn best_band_picks_max() {
        let mut p = generate(2, 1).remove(0);
        p.bands_hz = vec![3.573e6, 14.074e6, 21.074e6];
        let f = best_band(&p, &|hz| -(hz - 14.074e6).abs());
        assert_eq!(f, Some(14.074e6));
        p.bands_hz.clear();
        assert_eq!(best_band(&p, &|hz| hz), None);
    }

    #[test]
    fn active_rate_matches_hourly_value() {
        let mut p = generate(4, 1).remove(0);
        p.pos = LatLon::new(0.0, 0.0);
        p.hourly_activity = [0.0; 24];
        p.hourly_activity[20] = 0.4;
        let mut rng = Rng::new(99);
        let n = 10_000;
        let hits = (0..n).filter(|_| is_active_now(&p, 20.5, &mut rng)).count();
        let rate = hits as f64 / n as f64;
        assert!((rate - 0.4).abs() < 0.03, "rate {rate}");
    }
}
