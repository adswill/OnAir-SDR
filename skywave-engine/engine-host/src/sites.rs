// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The nine fixed receive sites, in the order of their rtl_tcp ports.

pub struct Site {
    pub id: &'static str,
    pub name: &'static str,
    pub lat: f64,
    pub lon: f64,
    pub port: u16,
    /// Inside the geostationary relay's footprint.
    pub geo: bool,
}

const fn site(id: &'static str, name: &'static str, lat: f64, lon: f64, port: u16, geo: bool) -> Site {
    Site { id, name, lat, lon, port, geo }
}

pub const SITES: [Site; 9] = [
    site("namerica", "Boulder, USA", 40.02, -105.27, 7370, false),
    site("samerica", "Brasilia, Brazil", -15.79, -47.88, 7371, true),
    site("europe", "Enschede, Netherlands", 52.22, 6.89, 7372, true),
    site("africa", "Pretoria, South Africa", -25.75, 28.19, 7373, true),
    site("mideast", "Doha, Qatar", 25.29, 51.53, 7374, true),
    site("asia", "Nagoya, Japan", 35.18, 136.91, 7375, true),
    site("seasia", "Bangkok, Thailand", 13.76, 100.50, 7376, true),
    site("australia", "Alice Springs, Australia", -23.70, 133.88, 7377, false),
    site("russia", "Novosibirsk, Russia", 55.03, 82.92, 7378, false),
];

/// Height of every site's receive antenna above ground, metres.
pub const RX_HEIGHT_M: f64 = 20.0;

pub fn find(id: &str) -> &'static Site {
    SITES.iter().find(|s| s.id == id).unwrap_or(&SITES[2])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ports_follow_the_contract_order() {
        assert!(SITES.iter().enumerate().all(|(i, s)| s.port == 7370 + i as u16));
        assert_eq!(find("mideast").port, 7374);
        assert_eq!(find("nowhere").id, "europe");
    }
}
