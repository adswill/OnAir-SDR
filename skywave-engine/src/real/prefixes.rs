// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Callsign prefix lookup from ITU Radio Regulations Appendix 42 (international call sign series),
//! refined by a short table of DXCC-style entity prefixes (islands, home nations, territories).
//!
//! The ITU table says which country a block belongs to. The entity table says which DXCC-style
//! entity a more specific prefix is, for example `KH6` is Hawaii inside the United States block.

/// Allocation blocks `(first, last, country)`. A block covers every prefix key `k` of the same
/// length with `first <= k <= last`, where `k` is the leading characters of the callsign.
pub const ITU_BLOCKS: &[(&str, &str, &str)] = &[
    ("1A", "1A", "Sovereign Military Order of Malta"),
    ("2", "2", "United Kingdom"),
    ("3A", "3A", "Monaco"),
    ("3B", "3B", "Mauritius"),
    ("3C", "3C", "Equatorial Guinea"),
    ("3DA", "3DM", "Eswatini"),
    ("3DN", "3DZ", "Fiji"),
    // Fiji amateur calls are 3D2xx; digits sort before letters so they fall
    // outside the ITU 3DN-3DZ row and need their own entry.
    ("3D2", "3D2", "Fiji"),
    ("3E", "3F", "Panama"),
    ("3G", "3G", "Chile"),
    ("3H", "3U", "China"),
    ("3V", "3V", "Tunisia"),
    ("3W", "3W", "Vietnam"),
    ("3X", "3X", "Guinea"),
    ("3Y", "3Y", "Norway"),
    ("3Z", "3Z", "Poland"),
    ("4A", "4C", "Mexico"),
    ("4D", "4I", "Philippines"),
    ("4J", "4K", "Azerbaijan"),
    ("4L", "4L", "Georgia"),
    ("4M", "4M", "Venezuela"),
    ("4O", "4O", "Montenegro"),
    ("4P", "4S", "Sri Lanka"),
    ("4T", "4T", "Peru"),
    ("4U", "4U", "United Nations"),
    ("4V", "4V", "Haiti"),
    ("4W", "4W", "Timor-Leste"),
    ("4X", "4Z", "Israel"),
    ("5A", "5A", "Libya"),
    ("5B", "5B", "Cyprus"),
    ("5C", "5G", "Morocco"),
    ("5H", "5I", "Tanzania"),
    ("5J", "5K", "Colombia"),
    ("5L", "5M", "Liberia"),
    ("5N", "5O", "Nigeria"),
    ("5P", "5Q", "Denmark"),
    ("5R", "5S", "Madagascar"),
    ("5T", "5T", "Mauritania"),
    ("5U", "5U", "Niger"),
    ("5V", "5V", "Togo"),
    ("5W", "5W", "Samoa"),
    ("5X", "5X", "Uganda"),
    ("5Y", "5Z", "Kenya"),
    ("6A", "6B", "Egypt"),
    ("6C", "6C", "Syria"),
    ("6D", "6J", "Mexico"),
    ("6K", "6N", "South Korea"),
    ("6O", "6O", "Somalia"),
    ("6P", "6S", "Pakistan"),
    ("6T", "6U", "Sudan"),
    ("6V", "6W", "Senegal"),
    ("6X", "6X", "Madagascar"),
    ("6Y", "6Y", "Jamaica"),
    ("6Z", "6Z", "Liberia"),
    ("7A", "7I", "Indonesia"),
    ("7J", "7N", "Japan"),
    ("7O", "7O", "Yemen"),
    ("7P", "7P", "Lesotho"),
    ("7Q", "7Q", "Malawi"),
    ("7R", "7R", "Algeria"),
    ("7S", "7S", "Sweden"),
    ("7T", "7Y", "Algeria"),
    ("7Z", "7Z", "Saudi Arabia"),
    ("8A", "8I", "Indonesia"),
    ("8J", "8N", "Japan"),
    ("8O", "8O", "Botswana"),
    ("8P", "8P", "Barbados"),
    ("8Q", "8Q", "Maldives"),
    ("8R", "8R", "Guyana"),
    ("8S", "8S", "Sweden"),
    ("8T", "8Y", "India"),
    ("8Z", "8Z", "Saudi Arabia"),
    ("9A", "9A", "Croatia"),
    ("9B", "9D", "Iran"),
    ("9E", "9F", "Ethiopia"),
    ("9G", "9G", "Ghana"),
    ("9H", "9H", "Malta"),
    ("9I", "9J", "Zambia"),
    ("9K", "9K", "Kuwait"),
    ("9L", "9L", "Sierra Leone"),
    ("9M", "9M", "Malaysia"),
    ("9N", "9N", "Nepal"),
    ("9O", "9T", "DR Congo"),
    ("9U", "9U", "Burundi"),
    ("9V", "9V", "Singapore"),
    ("9W", "9W", "Malaysia"),
    ("9X", "9X", "Rwanda"),
    ("9Y", "9Z", "Trinidad and Tobago"),
    ("A2", "A2", "Botswana"),
    ("A3", "A3", "Tonga"),
    ("A4", "A4", "Oman"),
    ("A5", "A5", "Bhutan"),
    ("A6", "A6", "United Arab Emirates"),
    ("A7", "A7", "Qatar"),
    ("A8", "A8", "Liberia"),
    ("A9", "A9", "Bahrain"),
    ("AA", "AL", "United States"),
    ("AM", "AO", "Spain"),
    ("AP", "AS", "Pakistan"),
    ("AT", "AW", "India"),
    ("AX", "AX", "Australia"),
    ("AY", "AZ", "Argentina"),
    ("B", "B", "China"),
    ("C2", "C2", "Nauru"),
    ("C3", "C3", "Andorra"),
    ("C4", "C4", "Cyprus"),
    ("C5", "C5", "Gambia"),
    ("C6", "C6", "Bahamas"),
    ("C7", "C7", "World Meteorological Organization"),
    ("C8", "C9", "Mozambique"),
    ("CA", "CE", "Chile"),
    ("CF", "CK", "Canada"),
    ("CL", "CM", "Cuba"),
    ("CN", "CN", "Morocco"),
    ("CO", "CO", "Cuba"),
    ("CP", "CP", "Bolivia"),
    ("CQ", "CU", "Portugal"),
    ("CV", "CX", "Uruguay"),
    ("CY", "CZ", "Canada"),
    ("D2", "D3", "Angola"),
    ("D4", "D4", "Cape Verde"),
    ("D5", "D5", "Liberia"),
    ("D6", "D6", "Comoros"),
    ("D7", "D9", "South Korea"),
    ("DA", "DR", "Germany"),
    ("DS", "DT", "South Korea"),
    ("DU", "DZ", "Philippines"),
    ("E2", "E2", "Thailand"),
    ("E3", "E3", "Eritrea"),
    ("E4", "E4", "Palestine"),
    ("E5", "E5", "Cook Islands"),
    ("E6", "E6", "Niue"),
    ("E7", "E7", "Bosnia and Herzegovina"),
    ("EA", "EH", "Spain"),
    ("EI", "EJ", "Ireland"),
    ("EK", "EK", "Armenia"),
    ("EL", "EL", "Liberia"),
    ("EM", "EO", "Ukraine"),
    ("EP", "EQ", "Iran"),
    ("ER", "ER", "Moldova"),
    ("ES", "ES", "Estonia"),
    ("ET", "ET", "Ethiopia"),
    ("EU", "EW", "Belarus"),
    ("EX", "EX", "Kyrgyzstan"),
    ("EY", "EY", "Tajikistan"),
    ("EZ", "EZ", "Turkmenistan"),
    ("F", "F", "France"),
    ("G", "G", "United Kingdom"),
    ("H2", "H2", "Cyprus"),
    ("H3", "H3", "Panama"),
    ("H4", "H4", "Solomon Islands"),
    ("H6", "H7", "Nicaragua"),
    ("H8", "H9", "Panama"),
    ("HA", "HA", "Hungary"),
    ("HB", "HB", "Switzerland"),
    ("HC", "HD", "Ecuador"),
    ("HE", "HE", "Switzerland"),
    ("HF", "HF", "Poland"),
    ("HG", "HG", "Hungary"),
    ("HH", "HH", "Haiti"),
    ("HI", "HI", "Dominican Republic"),
    ("HJ", "HK", "Colombia"),
    ("HL", "HL", "South Korea"),
    ("HM", "HM", "North Korea"),
    ("HN", "HN", "Iraq"),
    ("HO", "HP", "Panama"),
    ("HQ", "HR", "Honduras"),
    ("HS", "HS", "Thailand"),
    ("HT", "HT", "Nicaragua"),
    ("HU", "HU", "El Salvador"),
    ("HV", "HV", "Vatican"),
    ("HW", "HY", "France"),
    ("HZ", "HZ", "Saudi Arabia"),
    ("I", "I", "Italy"),
    ("J2", "J2", "Djibouti"),
    ("J3", "J3", "Grenada"),
    ("J4", "J4", "Greece"),
    ("J5", "J5", "Guinea-Bissau"),
    ("J6", "J6", "Saint Lucia"),
    ("J7", "J7", "Dominica"),
    ("J8", "J8", "Saint Vincent and the Grenadines"),
    ("JA", "JS", "Japan"),
    ("JT", "JV", "Mongolia"),
    ("JW", "JX", "Norway"),
    ("JY", "JY", "Jordan"),
    ("JZ", "JZ", "Indonesia"),
    ("K", "K", "United States"),
    ("L2", "L9", "Argentina"),
    ("LA", "LN", "Norway"),
    ("LO", "LW", "Argentina"),
    ("LX", "LX", "Luxembourg"),
    ("LY", "LY", "Lithuania"),
    ("LZ", "LZ", "Bulgaria"),
    ("M", "M", "United Kingdom"),
    ("N", "N", "United States"),
    ("OA", "OC", "Peru"),
    ("OD", "OD", "Lebanon"),
    ("OE", "OE", "Austria"),
    ("OF", "OJ", "Finland"),
    ("OK", "OL", "Czech Republic"),
    ("OM", "OM", "Slovakia"),
    ("ON", "OT", "Belgium"),
    ("OU", "OZ", "Denmark"),
    ("P2", "P2", "Papua New Guinea"),
    ("P3", "P3", "Cyprus"),
    ("P4", "P4", "Aruba"),
    ("P5", "P9", "North Korea"),
    ("PA", "PI", "Netherlands"),
    ("PJ", "PJ", "Netherlands Antilles"),
    ("PK", "PO", "Indonesia"),
    ("PP", "PY", "Brazil"),
    ("PZ", "PZ", "Suriname"),
    ("R", "R", "Russia"),
    ("S0", "S0", "Western Sahara"),
    ("S2", "S3", "Bangladesh"),
    ("S5", "S5", "Slovenia"),
    ("S6", "S6", "Singapore"),
    ("S7", "S7", "Seychelles"),
    ("S8", "S8", "South Africa"),
    ("S9", "S9", "Sao Tome and Principe"),
    ("SA", "SM", "Sweden"),
    ("SN", "SR", "Poland"),
    ("SS", "SS", "Egypt"),
    ("ST", "ST", "Sudan"),
    ("SU", "SU", "Egypt"),
    ("SV", "SZ", "Greece"),
    ("T2", "T2", "Tuvalu"),
    ("T3", "T3", "Kiribati"),
    ("T4", "T4", "Cuba"),
    ("T5", "T5", "Somalia"),
    ("T6", "T6", "Afghanistan"),
    ("T7", "T7", "San Marino"),
    ("T8", "T8", "Palau"),
    ("T9", "T9", "Bosnia and Herzegovina"),
    ("TA", "TC", "Turkey"),
    ("TD", "TD", "Guatemala"),
    ("TE", "TE", "Costa Rica"),
    ("TF", "TF", "Iceland"),
    ("TG", "TG", "Guatemala"),
    ("TH", "TH", "France"),
    ("TI", "TI", "Costa Rica"),
    ("TJ", "TJ", "Cameroon"),
    ("TK", "TK", "France"),
    ("TL", "TL", "Central African Republic"),
    ("TM", "TM", "France"),
    ("TN", "TN", "Congo"),
    ("TO", "TQ", "France"),
    ("TR", "TR", "Gabon"),
    ("TS", "TS", "Tunisia"),
    ("TT", "TT", "Chad"),
    ("TU", "TU", "Cote d'Ivoire"),
    ("TV", "TX", "France"),
    ("TY", "TY", "Benin"),
    ("TZ", "TZ", "Mali"),
    ("UA", "UI", "Russia"),
    ("UJ", "UM", "Uzbekistan"),
    ("UN", "UQ", "Kazakhstan"),
    ("UR", "UZ", "Ukraine"),
    ("V2", "V2", "Antigua and Barbuda"),
    ("V3", "V3", "Belize"),
    ("V4", "V4", "Saint Kitts and Nevis"),
    ("V5", "V5", "Namibia"),
    ("V6", "V6", "Micronesia"),
    ("V7", "V7", "Marshall Islands"),
    ("V8", "V8", "Brunei"),
    ("VA", "VG", "Canada"),
    ("VH", "VN", "Australia"),
    ("VO", "VO", "Canada"),
    ("VP", "VQ", "United Kingdom"),
    ("VR", "VR", "Hong Kong"),
    ("VS", "VS", "United Kingdom"),
    ("VT", "VW", "India"),
    ("VX", "VY", "Canada"),
    ("VZ", "VZ", "Australia"),
    ("W", "W", "United States"),
    ("XA", "XI", "Mexico"),
    ("XJ", "XO", "Canada"),
    ("XP", "XP", "Denmark"),
    ("XQ", "XR", "Chile"),
    ("XS", "XS", "China"),
    ("XT", "XT", "Burkina Faso"),
    ("XU", "XU", "Cambodia"),
    ("XV", "XV", "Vietnam"),
    ("XW", "XW", "Laos"),
    ("XX", "XX", "Portugal"),
    ("XY", "XZ", "Myanmar"),
    ("Y2", "Y9", "Germany"),
    ("YA", "YA", "Afghanistan"),
    ("YB", "YH", "Indonesia"),
    ("YI", "YI", "Iraq"),
    ("YJ", "YJ", "Vanuatu"),
    ("YK", "YK", "Syria"),
    ("YL", "YL", "Latvia"),
    ("YM", "YM", "Turkey"),
    ("YN", "YN", "Nicaragua"),
    ("YO", "YR", "Romania"),
    ("YS", "YS", "El Salvador"),
    ("YT", "YU", "Serbia"),
    ("YV", "YY", "Venezuela"),
    ("YZ", "YZ", "Serbia"),
    ("Z2", "Z2", "Zimbabwe"),
    ("Z3", "Z3", "North Macedonia"),
    ("Z8", "Z8", "South Sudan"),
    ("ZA", "ZA", "Albania"),
    ("ZB", "ZJ", "United Kingdom"),
    ("ZK", "ZM", "New Zealand"),
    ("ZN", "ZO", "United Kingdom"),
    ("ZP", "ZP", "Paraguay"),
    ("ZQ", "ZQ", "United Kingdom"),
    ("ZR", "ZU", "South Africa"),
    ("ZV", "ZZ", "Brazil"),
];

/// DXCC-style entities that sit inside an ITU block. Longest matching prefix wins.
pub const ENTITIES: &[(&str, &str)] = &[
    ("KH6", "Hawaii"), ("AH6", "Hawaii"), ("NH6", "Hawaii"), ("WH6", "Hawaii"),
    ("KL7", "Alaska"), ("AL7", "Alaska"), ("NL7", "Alaska"), ("WL7", "Alaska"),
    ("KP4", "Puerto Rico"), ("NP4", "Puerto Rico"), ("WP4", "Puerto Rico"), ("KP3", "Puerto Rico"),
    ("KP2", "US Virgin Islands"), ("NP2", "US Virgin Islands"), ("WP2", "US Virgin Islands"),
    ("KH2", "Guam"), ("AH2", "Guam"), ("NH2", "Guam"), ("WH2", "Guam"),
    ("KH0", "Mariana Islands"), ("KH8", "American Samoa"), ("KH9", "Wake Island"),
    ("KG4", "Guantanamo Bay"), ("KC4", "Antarctica"), ("CE9", "Antarctica"),
    ("GM", "Scotland"), ("MM", "Scotland"), ("2M", "Scotland"),
    ("GW", "Wales"), ("MW", "Wales"), ("2W", "Wales"),
    ("GI", "Northern Ireland"), ("MI", "Northern Ireland"), ("2I", "Northern Ireland"),
    ("GJ", "Jersey"), ("MJ", "Jersey"), ("2J", "Jersey"),
    ("GU", "Guernsey"), ("MU", "Guernsey"), ("2U", "Guernsey"),
    ("GD", "Isle of Man"), ("MD", "Isle of Man"), ("2D", "Isle of Man"),
    ("VP9", "Bermuda"), ("VP5", "Turks and Caicos Islands"), ("VP8", "Falkland Islands"),
    ("VP6", "Pitcairn Island"), ("VP2E", "Anguilla"), ("VP2M", "Montserrat"),
    ("VP2V", "British Virgin Islands"), ("ZF", "Cayman Islands"), ("ZB2", "Gibraltar"),
    ("ZD7", "Saint Helena"), ("ZD8", "Ascension Island"), ("ZD9", "Tristan da Cunha"),
    ("VQ9", "Chagos Islands"), ("VK0", "Heard Island"),
    ("EA6", "Balearic Islands"), ("EA8", "Canary Islands"), ("EA9", "Ceuta and Melilla"),
    ("CT3", "Madeira"), ("CU", "Azores"),
    ("IS0", "Sardinia"), ("IM0", "Sardinia"), ("IT9", "Sicily"), ("IB9", "Sicily"),
    ("OH0", "Aland Islands"), ("OJ0", "Market Reef"), ("OY", "Faroe Islands"),
    ("OX", "Greenland"), ("XP", "Greenland"), ("JW", "Svalbard"), ("JX", "Jan Mayen"),
    ("UA2", "Kaliningrad"), ("RA2", "Kaliningrad"),
    ("SV5", "Dodecanese"), ("SV9", "Crete"),
    ("FO", "French Polynesia"), ("FK", "New Caledonia"), ("FM", "Martinique"),
    ("FG", "Guadeloupe"), ("FY", "French Guiana"), ("FR", "Reunion Island"),
    ("FP", "Saint Pierre and Miquelon"), ("FW", "Wallis and Futuna"), ("FH", "Mayotte"),
    ("BV", "Taiwan"), ("XX9", "Macao"), ("9M6", "East Malaysia"), ("9M8", "East Malaysia"),
    ("PJ2", "Curacao"), ("PJ4", "Bonaire"), ("PJ5", "Sint Eustatius"), ("PJ7", "Sint Maarten"),
    ("HK0", "San Andres and Providencia"), ("CE0Y", "Easter Island"),
    ("4U1", "ITU Headquarters"), ("1A", "Sovereign Military Order of Malta"),
];

/// Result of a prefix lookup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PrefixInfo {
    /// Country of the ITU block.
    pub country: &'static str,
    /// DXCC-style entity (equal to `country` when there is no finer entity).
    pub entity: &'static str,
}

/// Look up the ITU block and entity for a callsign or bare prefix. `None` when unallocated.
pub fn lookup_prefix(s: &str) -> Option<PrefixInfo> {
    let up = s.trim().to_ascii_uppercase();
    let country = ITU_BLOCKS.iter().find_map(|&(lo, hi, c)| {
        let n = lo.len();
        let key = up.get(..n)?;
        (key >= lo && key <= hi).then_some(c)
    })?;
    let entity = ENTITIES
        .iter()
        .filter(|(p, _)| up.starts_with(p))
        .max_by_key(|(p, _)| p.len())
        .map(|&(_, e)| e)
        .unwrap_or(country);
    Some(PrefixInfo { country, entity })
}

const PORTABLE_SUFFIXES: &[&str] = &["P", "M", "MM", "AM", "QRP", "A", "B", "R", "T", "LH"];

/// Does `s` look like a base amateur callsign: 1 to 3 prefix characters, a digit, 1 to 4 letters?
fn base_call_shape(s: &str) -> bool {
    let b = s.as_bytes();
    if b.len() < 3 || !b.iter().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit()) {
        return false;
    }
    // Suffix is the trailing run of letters; the character before it must be the digit.
    let letters = b.iter().rev().take_while(|c| c.is_ascii_uppercase()).count();
    if letters == 0 || letters > 4 || letters >= b.len() {
        return false;
    }
    let digit_at = b.len() - letters - 1;
    if !b[digit_at].is_ascii_digit() || digit_at == 0 || digit_at > 3 {
        return false;
    }
    b[..digit_at].iter().any(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
}

/// Validate a licensed-style callsign against ITU allocations. Returns the normalised callsign and
/// where it is from. Handles `PREFIX/CALL` and `CALL/SUFFIX` forms (`EA8/DL1ABC`, `K1ABC/P`).
pub fn check_callsign(s: &str) -> Result<(String, PrefixInfo), &'static str> {
    let up = s.trim().to_ascii_uppercase();
    if up.is_empty() {
        return Err("Enter your callsign.");
    }
    if !up.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '/') {
        return Err("A callsign has only letters, digits and /.");
    }
    let mut parts: Vec<&str> = up.split('/').collect();
    if parts.iter().any(|p| p.is_empty()) || parts.len() > 3 {
        return Err("Check the / in your callsign.");
    }
    // Drop a trailing operating suffix (/P, /M, /QRP, a single digit) before deciding the base.
    while parts.len() > 1 {
        let last = parts[parts.len() - 1];
        if PORTABLE_SUFFIXES.contains(&last) || (last.len() == 1 && last.as_bytes()[0].is_ascii_digit()) {
            parts.pop();
        } else {
            break;
        }
    }
    let (base, prefix) = match parts.as_slice() {
        [one] => (*one, *one),
        [a, b] => {
            // The shorter part is the visited prefix (`EA8/DL1ABC`); the longer one is the licence.
            if a.len() <= b.len() { (*b, *a) } else { (*a, *b) }
        }
        _ => return Err("Check the / in your callsign."),
    };
    if !base_call_shape(base) {
        return Err("Not a callsign shape: prefix, one digit, then 1 to 4 letters (like G4ABC).");
    }
    let info = lookup_prefix(prefix).ok_or("That prefix is not allocated to any country by the ITU.")?;
    Ok((up, info))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn itu_blocks_resolve_countries() {
        assert_eq!(lookup_prefix("G4ABC").unwrap().country, "United Kingdom");
        assert_eq!(lookup_prefix("2E0XYZ").unwrap().country, "United Kingdom");
        assert_eq!(lookup_prefix("DL1ABC").unwrap().country, "Germany");
        assert_eq!(lookup_prefix("K1ABC").unwrap().country, "United States");
        assert_eq!(lookup_prefix("AB7XY").unwrap().country, "United States");
        assert_eq!(lookup_prefix("JA1ZZZ").unwrap().country, "Japan");
        assert_eq!(lookup_prefix("VK2ABC").unwrap().country, "Australia");
        assert_eq!(lookup_prefix("ZL1ABC").unwrap().country, "New Zealand");
        assert_eq!(lookup_prefix("LY2XX").unwrap().country, "Lithuania");
        assert_eq!(lookup_prefix("3DA0AB").unwrap().country, "Eswatini");
        assert_eq!(lookup_prefix("3D2AB").unwrap().country, "Fiji");
        assert_eq!(lookup_prefix("9A1A").unwrap().country, "Croatia");
        assert_eq!(lookup_prefix("PY2ZZ").unwrap().country, "Brazil");
    }

    #[test]
    fn unallocated_prefixes_are_rejected() {
        assert!(lookup_prefix("QA1ABC").is_none());
        assert!(lookup_prefix("0A1AB").is_none());
        assert!(lookup_prefix("").is_none());
        assert!(lookup_prefix("1B2C").is_none());
    }

    #[test]
    fn entities_refine_the_block() {
        let h = lookup_prefix("KH6ABC").unwrap();
        assert_eq!((h.country, h.entity), ("United States", "Hawaii"));
        assert_eq!(lookup_prefix("GM4ABC").unwrap().entity, "Scotland");
        assert_eq!(lookup_prefix("G4ABC").unwrap().entity, "United Kingdom");
        assert_eq!(lookup_prefix("EA8ABC").unwrap().entity, "Canary Islands");
        assert_eq!(lookup_prefix("VP2EAA").unwrap().entity, "Anguilla");
        assert_eq!(lookup_prefix("VP9XX").unwrap().entity, "Bermuda");
        assert_eq!(lookup_prefix("BV2AB").unwrap().entity, "Taiwan");
    }

    #[test]
    fn blocks_are_well_formed_and_do_not_overlap() {
        for &(lo, hi, _) in ITU_BLOCKS {
            assert_eq!(lo.len(), hi.len(), "{lo}-{hi}");
            assert!(lo <= hi, "{lo}-{hi}");
        }
        for (i, a) in ITU_BLOCKS.iter().enumerate() {
            for b in &ITU_BLOCKS[i + 1..] {
                let n = a.0.len().min(b.0.len());
                let (alo, ahi, blo, bhi) = (&a.0[..n], &a.1[..n], &b.0[..n], &b.1[..n]);
                assert!(ahi < blo || bhi < alo, "overlap {:?} {:?}", a, b);
            }
        }
    }

    #[test]
    fn callsign_check_accepts_real_forms() {
        let (c, i) = check_callsign("dl1abc").unwrap();
        assert_eq!((c.as_str(), i.country), ("DL1ABC", "Germany"));
        assert_eq!(check_callsign("K1ABC/P").unwrap().1.country, "United States");
        assert_eq!(check_callsign("EA8/DL1ABC").unwrap().1.entity, "Canary Islands");
        assert_eq!(check_callsign("DL1ABC/EA8").unwrap().1.entity, "Canary Islands");
        assert_eq!(check_callsign("G4ABC/MM").unwrap().1.country, "United Kingdom");
        assert_eq!(check_callsign("9A1A").unwrap().1.country, "Croatia");
        assert_eq!(check_callsign("3DA0RU").unwrap().1.country, "Eswatini");
    }

    #[test]
    fn callsign_check_rejects_nicknames_and_junk() {
        assert!(check_callsign("").is_err());
        assert!(check_callsign("Skywave").is_err());
        assert!(check_callsign("DX").is_err());
        assert!(check_callsign("QA1ABC").is_err());
        assert!(check_callsign("DL1ABCDEF").is_err());
        assert!(check_callsign("DL ABC").is_err());
        assert!(check_callsign("//").is_err());
        assert!(check_callsign("1234").is_err());
    }
}
