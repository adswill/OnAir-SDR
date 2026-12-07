// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Maidenhead locator conversion for 4, 6 and 8 character locators, both ways.
//!
//! Layout: field `AA` (20 x 10 degrees), square `00` (2 x 1), subsquare `aa` (5 x 2.5 arc minutes),
//! extended square `00` (30 x 15 arc seconds).

/// Cell size in degrees (lon, lat) for a locator of `len` characters (4, 6 or 8).
pub fn cell_size(len: usize) -> Option<(f64, f64)> {
    match len {
        4 => Some((2.0, 1.0)),
        6 => Some((2.0 / 24.0, 1.0 / 24.0)),
        8 => Some((2.0 / 240.0, 1.0 / 240.0)),
        _ => None,
    }
}

/// South-west corner of the locator cell as (lat, lon), or `None` when it is not a valid locator.
pub fn locator_corner(g: &str) -> Option<(f64, f64)> {
    let b: Vec<u8> = g.trim().to_ascii_uppercase().into_bytes();
    cell_size(b.len())?;
    let letter = |c: u8, n: u8| (c >= b'A' && c < b'A' + n).then(|| (c - b'A') as f64);
    let digit = |c: u8| c.is_ascii_digit().then(|| (c - b'0') as f64);
    let mut lon = letter(b[0], 18)? * 20.0 + digit(b[2])? * 2.0 - 180.0;
    let mut lat = letter(b[1], 18)? * 10.0 + digit(b[3])? - 90.0;
    if b.len() >= 6 {
        lon += letter(b[4], 24)? * (2.0 / 24.0);
        lat += letter(b[5], 24)? * (1.0 / 24.0);
    }
    if b.len() == 8 {
        lon += digit(b[6])? * (2.0 / 240.0);
        lat += digit(b[7])? * (1.0 / 240.0);
    }
    Some((lat, lon))
}

/// Centre of a 4, 6 or 8 character locator as (lat, lon).
pub fn locator_to_latlon(g: &str) -> Option<(f64, f64)> {
    let (lat, lon) = locator_corner(g)?;
    let (dlon, dlat) = cell_size(g.trim().len())?;
    Some((lat + dlat / 2.0, lon + dlon / 2.0))
}

/// Locator of `len` characters (4, 6 or 8) containing the point. Input is clamped to the globe.
/// Returns an empty string for an unsupported length.
pub fn latlon_to_locator(lat: f64, lon: f64, len: usize) -> String {
    if cell_size(len).is_none() {
        return String::new();
    }
    let lat = if lat.is_nan() { 0.0 } else { lat.clamp(-90.0, 90.0) };
    let lon = if lon.is_nan() { 0.0 } else { lon.clamp(-180.0, 180.0) };
    let x = (lon + 180.0).min(360.0 - 1e-9);
    let y = (lat + 90.0).min(180.0 - 1e-9);
    let (fx, fy) = ((x / 20.0).floor(), (y / 10.0).floor());
    let (xr, yr) = (x - fx * 20.0, y - fy * 10.0);
    let (sx, sy) = ((xr / 2.0).floor().min(9.0), yr.floor().min(9.0));
    let mut out = String::with_capacity(len);
    out.push((b'A' + fx as u8) as char);
    out.push((b'A' + fy as u8) as char);
    out.push((b'0' + sx as u8) as char);
    out.push((b'0' + sy as u8) as char);
    if len >= 6 {
        let (xs, ys) = (xr - sx * 2.0, yr - sy);
        let (ux, uy) = ((xs * 12.0).floor().min(23.0), (ys * 24.0).floor().min(23.0));
        out.push((b'a' + ux as u8) as char);
        out.push((b'a' + uy as u8) as char);
        if len == 8 {
            let (xe, ye) = (xs - ux / 12.0, ys - uy / 24.0);
            out.push((b'0' + (xe * 120.0).floor().min(9.0) as u8) as char);
            out.push((b'0' + (ye * 240.0).floor().min(9.0) as u8) as char);
        }
    }
    out
}

/// Normalised display form: field upper case, the rest lower case. `None` when invalid.
pub fn normalise_locator(g: &str) -> Option<String> {
    locator_corner(g)?;
    Some(
        g.trim()
            .chars()
            .enumerate()
            .map(|(i, c)| if i < 2 { c.to_ascii_uppercase() } else { c.to_ascii_lowercase() })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_locators() {
        assert_eq!(latlon_to_locator(52.52, 13.40, 6), "JO62qm");
        assert_eq!(latlon_to_locator(51.5, -0.12, 4), "IO91");
        assert_eq!(latlon_to_locator(-33.87, 151.21, 4), "QF56");
        assert_eq!(latlon_to_locator(40.71, -74.0, 4), "FN30");
    }

    #[test]
    fn centres_round_trip_all_lengths() {
        for g in ["JO62", "IO91wm", "JO62om45", "FN20xr12", "AA00", "RR99xx99"] {
            let (lat, lon) = locator_to_latlon(g).unwrap();
            let again = latlon_to_locator(lat, lon, g.len());
            assert_eq!(again.to_ascii_uppercase(), g.to_ascii_uppercase());
        }
    }

    #[test]
    fn four_char_centre() {
        let (lat, lon) = locator_to_latlon("JO62").unwrap();
        assert!((lat - 52.5).abs() < 1e-9 && (lon - 13.0).abs() < 1e-9);
    }

    #[test]
    fn eight_char_is_finer_than_six() {
        let (a, b) = locator_to_latlon("JO62om").unwrap();
        let (c, d) = locator_to_latlon("JO62om45").unwrap();
        assert!((a - c).abs() < 1.0 / 48.0 && (b - d).abs() < 1.0 / 24.0);
        assert_ne!((a, b), (c, d));
    }

    #[test]
    fn rejects_bad_input() {
        for g in ["", "JO6", "JO62o", "JO62omx", "ZZ99", "JO6A", "JO62zz", "JO62om4", "JO62om4x"] {
            assert!(locator_to_latlon(g).is_none(), "{g}");
        }
        assert_eq!(latlon_to_locator(1.0, 1.0, 5), "");
    }

    #[test]
    fn extremes_clamp() {
        assert_eq!(latlon_to_locator(90.0, 180.0, 8), "RR99xx99");
        assert_eq!(latlon_to_locator(-90.0, -180.0, 8), "AA00aa00");
        assert_eq!(latlon_to_locator(f64::NAN, f64::NAN, 4), "JJ00");
    }

    #[test]
    fn normalises_case() {
        assert_eq!(normalise_locator(" jo62QM ").as_deref(), Some("JO62qm"));
        assert!(normalise_locator("xx").is_none());
    }
}
