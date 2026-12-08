// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! The invented FM repeaters on the ground: a 2 m and a 70 cm one near each receive site.

use onair_skywave::geo::{great_circle_km, LatLon};

pub struct Repeater {
    pub id: &'static str,
    pub name: &'static str,
    pub uplink_hz: f64,
    pub downlink_hz: f64,
    pub lat: f64,
    pub lon: f64,
    /// Both the transmitter and the receive site must be this close.
    pub range_km: f64,
}

/// Half width of a repeater's input.
const INPUT_HALF_HZ: f64 = 6.0e3;
pub const POWER_W: f64 = 25.0;

const fn vhf(id: &'static str, name: &'static str, lat: f64, lon: f64) -> Repeater {
    Repeater { id, name, uplink_hz: 145.100e6, downlink_hz: 145.700e6, lat, lon, range_km: 80.0 }
}

const fn uhf(id: &'static str, name: &'static str, lat: f64, lon: f64) -> Repeater {
    Repeater { id, name, uplink_hz: 431.200e6, downlink_hz: 438.800e6, lat, lon, range_km: 50.0 }
}

pub const REPEATERS: [Repeater; 18] = [
    vhf("rpt:namerica-2m", "Mesa Ridge 2 m repeater", 40.10, -105.35),
    uhf("rpt:namerica-70cm", "Mesa Ridge 70 cm repeater", 40.10, -105.35),
    vhf("rpt:samerica-2m", "Planalto 2 m repeater", -15.72, -47.95),
    uhf("rpt:samerica-70cm", "Planalto 70 cm repeater", -15.72, -47.95),
    vhf("rpt:europe-2m", "Orchard Hill 2 m repeater", 52.29, 6.80),
    uhf("rpt:europe-70cm", "Orchard Hill 70 cm repeater", 52.29, 6.80),
    vhf("rpt:africa-2m", "Highveld 2 m repeater", -25.68, 28.27),
    uhf("rpt:africa-70cm", "Highveld 70 cm repeater", -25.68, 28.27),
    vhf("rpt:mideast-2m", "Dune Tower 2 m repeater", 25.35, 51.45),
    uhf("rpt:mideast-70cm", "Dune Tower 70 cm repeater", 25.35, 51.45),
    vhf("rpt:asia-2m", "Cedar Peak 2 m repeater", 35.25, 136.99),
    uhf("rpt:asia-70cm", "Cedar Peak 70 cm repeater", 35.25, 136.99),
    vhf("rpt:seasia-2m", "River Spire 2 m repeater", 13.83, 100.57),
    uhf("rpt:seasia-70cm", "River Spire 70 cm repeater", 13.83, 100.57),
    vhf("rpt:australia-2m", "Red Gum 2 m repeater", -23.63, 133.80),
    uhf("rpt:australia-70cm", "Red Gum 70 cm repeater", -23.63, 133.80),
    vhf("rpt:russia-2m", "Birch Hill 2 m repeater", 55.10, 83.00),
    uhf("rpt:russia-70cm", "Birch Hill 70 cm repeater", 55.10, 83.00),
];

impl Repeater {
    pub fn pos(&self) -> LatLon {
        LatLon::new(self.lat, self.lon)
    }

    pub fn in_range(&self, p: LatLon) -> bool {
        great_circle_km(self.pos(), p) <= self.range_km
    }
}

/// The repeater that takes a signal sent from `from` on `freq_hz` and reaches `to`.
pub fn find(freq_hz: f64, from: LatLon, to: LatLon) -> Option<&'static Repeater> {
    REPEATERS.iter().find(|r| (freq_hz - r.uplink_hz).abs() <= INPUT_HALF_HZ && r.in_range(from) && r.in_range(to))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sites::SITES;

    #[test]
    fn every_site_has_both_repeaters_in_range() {
        for s in &SITES {
            let here = LatLon::new(s.lat, s.lon);
            let near: Vec<&Repeater> = REPEATERS.iter().filter(|r| r.in_range(here)).collect();
            assert_eq!(near.len(), 2, "{}", s.id);
            assert!(near.iter().all(|r| r.id.starts_with(&format!("rpt:{}-", s.id))));
        }
    }
}
