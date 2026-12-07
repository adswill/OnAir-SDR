// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! API SUMMARY
//!
//! Infers the man-made noise environment from a station's position, so the
//! player does not have to pick one.
//!
//! - [`CITIES`]: about 120 large cities as `(name, lat, lon, population in
//!   thousands)`. Rounded public figures, metropolitan where that is common.
//! - [`nearest_city`]: `(name, great-circle km, population in thousands)`.
//! - [`density_index`]: `0..1`, a saturating sum of `pop * exp(-d / 25 km)`
//!   over all cities.
//! - [`environment_at`]: a [`Environment`]. `QuietRural` when `|lat| > 66` or
//!   the nearest city is over 600 km away; `City` when the index is high or
//!   the point is within 15 km of a city over 1000k; `Residential` for a
//!   medium index; `Rural` otherwise.
//! - [`noise_offset_db`]: a smooth offset within +-3 dB, so two places in the
//!   same class can differ.
//! - [`describe`]: for example `"Suburban, 12 km from Berlin"`.
//!
//! Pure maths, std only, deterministic.

use crate::geo::{great_circle_km, LatLon};
use crate::noise::Environment;

/// Large cities: (name, latitude, longitude, population in thousands).
/// Public figures, rounded.
pub const CITIES: &[(&str, f64, f64, u32)] = &[
    ("Tokyo", 35.68, 139.69, 37400),
    ("Delhi", 28.61, 77.21, 32900),
    ("Shanghai", 31.23, 121.47, 28500),
    ("Dhaka", 23.81, 90.41, 23900),
    ("Sao Paulo", -23.55, -46.63, 22600),
    ("Cairo", 30.04, 31.24, 22600),
    ("Mexico City", 19.43, -99.13, 21800),
    ("Beijing", 39.90, 116.41, 21500),
    ("Mumbai", 19.08, 72.88, 21300),
    ("Osaka", 34.69, 135.50, 19100),
    ("Chongqing", 29.56, 106.55, 16900),
    ("Karachi", 24.86, 67.01, 16100),
    ("Kinshasa", -4.44, 15.27, 15600),
    ("Lagos", 6.52, 3.38, 15400),
    ("Istanbul", 41.01, 28.98, 15600),
    ("Buenos Aires", -34.60, -58.38, 15300),
    ("Kolkata", 22.57, 88.36, 15100),
    ("Manila", 14.60, 120.98, 14400),
    ("Guangzhou", 23.13, 113.26, 14000),
    ("Rio de Janeiro", -22.91, -43.17, 13500),
    ("Lahore", 31.55, 74.34, 13000),
    ("Bangalore", 12.97, 77.59, 12800),
    ("Moscow", 55.76, 37.62, 12600),
    ("Shenzhen", 22.54, 114.06, 12600),
    ("Tianjin", 39.34, 117.36, 13600),
    ("Jakarta", -6.21, 106.85, 11000),
    ("Chennai", 13.08, 80.27, 11700),
    ("Lima", -12.05, -77.04, 11000),
    ("Bangkok", 13.76, 100.50, 11000),
    ("Seoul", 37.57, 126.98, 9800),
    ("Nagoya", 35.18, 136.91, 9500),
    ("Hyderabad", 17.39, 78.49, 10000),
    ("London", 51.51, -0.13, 9500),
    ("Tehran", 35.69, 51.39, 9400),
    ("Chicago", 41.88, -87.63, 8900),
    ("Chengdu", 30.57, 104.07, 9100),
    ("Nanjing", 32.06, 118.80, 9300),
    ("Wuhan", 30.59, 114.31, 9100),
    ("Ho Chi Minh City", 10.82, 106.63, 9000),
    ("Luanda", -8.84, 13.23, 8900),
    ("Ahmedabad", 23.02, 72.57, 8700),
    ("Kuala Lumpur", 3.139, 101.69, 8000),
    ("Xian", 34.34, 108.94, 8700),
    ("Hong Kong", 22.32, 114.17, 7500),
    ("Dongguan", 23.02, 113.75, 8300),
    ("Hangzhou", 30.27, 120.15, 8000),
    ("Foshan", 23.02, 113.12, 7900),
    ("Shenyang", 41.80, 123.43, 7800),
    ("Riyadh", 24.71, 46.68, 7500),
    ("Baghdad", 33.31, 44.37, 7700),
    ("Santiago", -33.45, -70.67, 6800),
    ("Surat", 21.17, 72.83, 6900),
    ("Madrid", 40.42, -3.70, 6700),
    ("Suzhou", 31.30, 120.59, 6800),
    ("Pune", 18.52, 73.86, 6600),
    ("Harbin", 45.80, 126.53, 6000),
    ("Houston", 29.76, -95.37, 7100),
    ("Dallas", 32.78, -96.80, 7600),
    ("Toronto", 43.65, -79.38, 6300),
    ("Dar es Salaam", -6.79, 39.21, 7000),
    ("Miami", 25.76, -80.19, 6200),
    ("Belo Horizonte", -19.92, -43.94, 6000),
    ("Singapore", 1.35, 103.82, 5900),
    ("Philadelphia", 39.95, -75.17, 6200),
    ("Atlanta", 33.75, -84.39, 6100),
    ("Fukuoka", 33.59, 130.40, 5500),
    ("Khartoum", 15.50, 32.56, 5800),
    ("Barcelona", 41.39, 2.17, 5600),
    ("Johannesburg", -26.20, 28.05, 5600),
    ("Saint Petersburg", 59.93, 30.34, 5400),
    ("Qingdao", 36.07, 120.38, 5800),
    ("Dalian", 38.91, 121.61, 5300),
    ("Washington DC", 38.91, -77.04, 6300),
    ("Yangon", 16.87, 96.20, 5200),
    ("Alexandria", 31.20, 29.92, 5200),
    ("Jinan", 36.65, 117.12, 5000),
    ("Guadalajara", 20.66, -103.35, 5300),
    ("Sydney", -33.87, 151.21, 5300),
    ("Melbourne", -37.81, 144.96, 5100),
    ("Los Angeles", 34.05, -118.24, 12400),
    ("New York", 40.71, -74.01, 18800),
    ("Paris", 48.86, 2.35, 11100),
    ("Berlin", 52.52, 13.41, 6100),
    ("Rome", 41.90, 12.50, 4300),
    ("Milan", 45.46, 9.19, 4300),
    ("Hamburg", 53.55, 9.99, 2600),
    ("Munich", 48.14, 11.58, 2900),
    ("Vienna", 48.21, 16.37, 2900),
    ("Prague", 50.08, 14.44, 2700),
    ("Warsaw", 52.23, 21.01, 3100),
    ("Budapest", 47.50, 19.04, 3000),
    ("Athens", 37.98, 23.73, 3700),
    ("Lisbon", 38.72, -9.14, 3000),
    ("Amsterdam", 52.37, 4.90, 2500),
    ("Brussels", 50.85, 4.35, 2100),
    ("Stockholm", 59.33, 18.07, 2400),
    ("Copenhagen", 55.68, 12.57, 2100),
    ("Oslo", 59.91, 10.75, 1700),
    ("Helsinki", 60.17, 24.94, 1500),
    ("Dublin", 53.35, -6.26, 1400),
    ("Kyiv", 50.45, 30.52, 3000),
    ("Minsk", 53.90, 27.57, 2000),
    ("Ankara", 39.93, 32.86, 5700),
    ("Tel Aviv", 32.09, 34.78, 4100),
    ("Casablanca", 33.57, -7.59, 3800),
    ("Algiers", 36.75, 3.06, 2800),
    ("Tunis", 36.81, 10.18, 2700),
    ("Tripoli", 32.89, 13.19, 1200),
    ("Nairobi", -1.29, 36.82, 5000),
    ("Addis Ababa", 9.03, 38.74, 5500),
    ("Kampala", 0.35, 32.58, 3600),
    ("Accra", 5.60, -0.19, 2600),
    ("Abidjan", 5.36, -4.01, 5600),
    ("Dakar", 14.72, -17.47, 3900),
    ("Douala", 4.05, 9.77, 3600),
    ("Yaounde", 3.85, 11.50, 4100),
    ("Cape Town", -33.92, 18.42, 4600),
    ("Durban", -29.86, 31.02, 3900),
    ("Lusaka", -15.39, 28.32, 3100),
    ("Harare", -17.83, 31.05, 2100),
    ("Mogadishu", 2.05, 45.32, 2500),
    ("Kabul", 34.53, 69.17, 4600),
    ("Kathmandu", 27.72, 85.32, 2500),
    ("Colombo", 6.93, 79.86, 800),
    ("Chittagong", 22.36, 91.78, 5200),
    ("Hanoi", 21.03, 105.85, 8100),
    ("Phnom Penh", 11.56, 104.92, 2300),
    ("Taipei", 25.03, 121.57, 7000),
    ("Busan", 35.18, 129.08, 3400),
    ("Pyongyang", 39.04, 125.76, 3300),
    ("Sapporo", 43.06, 141.35, 2600),
    ("Kunming", 25.04, 102.71, 6700),
    ("Urumqi", 43.83, 87.62, 3500),
    ("Changsha", 28.23, 112.94, 10000),
    ("Zhengzhou", 34.75, 113.62, 12600),
    ("Xiamen", 24.48, 118.09, 4000),
    ("Lucknow", 26.85, 80.95, 3700),
    ("Jaipur", 26.91, 75.79, 4000),
    ("Kanpur", 26.45, 80.33, 3000),
    ("Nagpur", 21.15, 79.09, 2900),
    ("Patna", 25.59, 85.14, 2500),
    ("Almaty", 43.24, 76.89, 2000),
    ("Tashkent", 41.30, 69.24, 2600),
    ("Novosibirsk", 55.03, 82.92, 1600),
    ("Yekaterinburg", 56.84, 60.60, 1500),
    ("Vladivostok", 43.12, 131.89, 600),
    ("Ulaanbaatar", 47.89, 106.91, 1600),
    ("Perth", -31.95, 115.86, 2200),
    ("Brisbane", -27.47, 153.03, 2600),
    ("Auckland", -36.85, 174.76, 1700),
    ("Honolulu", 21.31, -157.86, 1000),
    ("Anchorage", 61.22, -149.90, 400),
    ("Montreal", 45.50, -73.57, 4300),
    ("Vancouver", 49.28, -123.12, 2600),
    ("Phoenix", 33.45, -112.07, 5000),
    ("San Francisco", 37.77, -122.42, 4700),
    ("Seattle", 47.61, -122.33, 4000),
    ("Denver", 39.74, -104.99, 3000),
    ("Boston", 42.36, -71.06, 4900),
    ("Detroit", 42.33, -83.05, 4400),
    ("San Diego", 32.72, -117.16, 3300),
    ("Minneapolis", 44.98, -93.27, 3700),
    ("Bogota", 4.71, -74.07, 11000),
    ("Medellin", 6.25, -75.56, 4000),
    ("Caracas", 10.48, -66.90, 2900),
    ("Havana", 23.11, -82.37, 2100),
    ("Panama City", 8.98, -79.52, 2000),
    ("Quito", -0.18, -78.47, 2800),
    ("La Paz", -16.50, -68.15, 2000),
    ("Montevideo", -34.90, -56.16, 1800),
    ("Asuncion", -25.26, -57.58, 3400),
    ("Porto Alegre", -30.03, -51.23, 4300),
    ("Recife", -8.05, -34.88, 4000),
    ("Salvador", -12.97, -38.50, 3900),
    ("Fortaleza", -3.73, -38.52, 4100),
    ("Brasilia", -15.79, -47.88, 4800),
    ("Jeddah", 21.49, 39.19, 4700),
    ("Kuwait City", 29.38, 47.99, 3100),
    ("Doha", 25.29, 51.53, 2400),
    ("Dubai", 25.20, 55.27, 3600),
    ("Muscat", 23.59, 58.54, 1600),
];

/// Density index at which a point is City.
const CITY_INDEX: f64 = 0.5;
/// Density index at which a point is Residential rather than Rural.
const RESIDENTIAL_INDEX: f64 = 0.08;
/// Distance to the nearest city beyond which a point is QuietRural.
const REMOTE_KM: f64 = 600.0;
/// Decay length of each city's contribution to the density index.
const INDEX_SCALE_KM: f64 = 25.0;
/// Raw sum at which the density index is about 63 percent of its maximum.
const INDEX_SATURATION: f64 = 5000.0;

/// Nearest city as `(name, great-circle distance in km, population in thousands)`.
pub fn nearest_city(lat: f64, lon: f64) -> (&'static str, f64, u32) {
    let p = LatLon::new(lat, lon);
    let mut best: (&'static str, f64, u32) = ("", f64::MAX, 0);
    for &(name, clat, clon, pop) in CITIES {
        let d = great_circle_km(p, LatLon::new(clat, clon));
        if d < best.1 {
            best = (name, d, pop);
        }
    }
    best
}

/// Man-made noise density index in `0..1`, from the population of nearby cities.
pub fn density_index(lat: f64, lon: f64) -> f64 {
    let p = LatLon::new(lat, lon);
    let raw: f64 = CITIES
        .iter()
        .map(|&(_, clat, clon, pop)| {
            let d = great_circle_km(p, LatLon::new(clat, clon));
            f64::from(pop) * (-d / INDEX_SCALE_KM).exp()
        })
        .sum();
    1.0 - (-raw / INDEX_SATURATION).exp()
}

/// Inferred noise environment at a position.
pub fn environment_at(lat: f64, lon: f64) -> Environment {
    if lat.abs() > 66.0 {
        return Environment::QuietRural;
    }
    let (_, d, pop) = nearest_city(lat, lon);
    if d > REMOTE_KM {
        return Environment::QuietRural;
    }
    let index = density_index(lat, lon);
    if (d <= 15.0 && pop > 1000) || index >= CITY_INDEX {
        Environment::City
    } else if index >= RESIDENTIAL_INDEX {
        Environment::Residential
    } else {
        Environment::Rural
    }
}

/// Fine adjustment in dB, always within +-3, that varies smoothly with position.
pub fn noise_offset_db(lat: f64, lon: f64) -> f64 {
    let phase = lat.to_radians() * 7.0 + lon.to_radians() * 3.0;
    3.0 * phase.sin()
}

/// Short human description, for example `"Suburban, 12 km from Berlin"`.
pub fn describe(lat: f64, lon: f64) -> String {
    let label = match environment_at(lat, lon) {
        Environment::City => "Urban",
        Environment::Residential => "Suburban",
        Environment::Rural => "Rural",
        Environment::QuietRural => "Remote",
    };
    let (name, d, _) = nearest_city(lat, lon);
    format!("{label}, {d:.0} km from {name}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manhattan_is_city() {
        assert_eq!(environment_at(40.75, -73.99), Environment::City);
    }

    #[test]
    fn central_london_is_city() {
        assert_eq!(environment_at(51.5074, -0.1278), Environment::City);
    }

    #[test]
    fn suburb_40_km_north_of_london_is_residential() {
        let lat = 51.5074 + 40.0 / 111.2;
        assert_eq!(environment_at(lat, -0.1278), Environment::Residential);
        assert!(describe(lat, -0.1278).starts_with("Suburban"));
    }

    #[test]
    fn rural_montana_is_rural_or_quiet() {
        let e = environment_at(47.0, -109.0);
        assert!(matches!(e, Environment::Rural | Environment::QuietRural), "{e:?}");
    }

    #[test]
    fn antarctica_is_quiet_rural() {
        assert_eq!(environment_at(-80.0, 0.0), Environment::QuietRural);
        assert_eq!(environment_at(-90.0, 45.0), Environment::QuietRural);
    }

    #[test]
    fn density_falls_with_distance_from_berlin() {
        let mut prev = f64::MAX;
        // Only out to 150 km: the index sums every city, and by 200 km due north
        // Copenhagen (~160 km away) contributes more than Berlin's decayed tail,
        // so the sum legitimately rises again there (step 20 failed in CI).
        for step in 0..=15 {
            let lat = 52.52 + step as f64 * 10.0 / 111.2;
            let idx = density_index(lat, 13.41);
            assert!(idx <= prev + 1e-12, "step {step}: {idx} > {prev}");
            prev = idx;
        }
    }

    #[test]
    fn offsets_stay_within_3_db_and_are_deterministic() {
        for i in -18..=18 {
            for j in -36..=36 {
                let (lat, lon) = (i as f64 * 5.0, j as f64 * 5.0);
                let o = noise_offset_db(lat, lon);
                assert!(o.abs() <= 3.0, "{o} at {lat},{lon}");
                assert_eq!(o, noise_offset_db(lat, lon));
            }
        }
    }

    #[test]
    fn results_are_deterministic() {
        assert_eq!(describe(48.14, 11.58), describe(48.14, 11.58));
        assert_eq!(environment_at(-33.9, 151.2), environment_at(-33.9, 151.2));
        assert_eq!(density_index(35.0, 139.0), density_index(35.0, 139.0));
    }

    #[test]
    fn nearest_city_on_top_of_paris_is_zero_distance() {
        let (name, d, pop) = nearest_city(48.8566, 2.3522);
        assert_eq!(name, "Paris");
        assert!(d < 0.5, "{d}");
        assert!(pop > 1000);
    }

    #[test]
    fn nearest_city_one_degree_north_of_paris_is_about_111_km() {
        let (name, d, _) = nearest_city(49.8566, 2.3522);
        assert_eq!(name, "Paris");
        assert!((d - 111.2).abs() < 2.0, "{d}");
    }

    #[test]
    fn nearest_city_in_southern_ocean_is_far() {
        let (_, d, _) = nearest_city(-50.0, 100.0);
        assert!(d > 600.0, "{d}");
    }
}
