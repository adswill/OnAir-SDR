// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Invented stations that send OnAir's own modes. The engine only lists them with the level
//! the path model gives; OnAir makes the signal itself, so nothing goes through the server.

use onair_skywave::antenna::Antenna;
use onair_skywave::geo::LatLon;
use onair_skywave::spaceweather::SpaceWeather;
use serde_json::Value;

use crate::chan::{self, Source};
use crate::sites::Site;

/// `km` and `bearingDeg` place a station relative to the receive site, so every site has them.
const CATALOGUE: &str = include_str!("../catalogue.json");

pub fn entries() -> Vec<Value> {
    serde_json::from_str(CATALOGUE).expect("catalogue.json")
}

/// Where the entry stands for this site, and its level there (dBW), `None` when nothing arrives.
pub fn heard(e: &Value, pos: LatLon, site: &Site, space: &SpaceWeather, unix: f64) -> Option<f64> {
    let n = |k: &str| e[k].as_f64().unwrap_or(0.0);
    let src = Source { freq_hz: n("freqHz"), power_w: n("powerW"), pos, antenna: Antenna::default(), height_m: 30.0 };
    chan::path(&src, site, space, unix).map(|p| p.rx_dbw)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entries_are_complete_and_marked_simulated() {
        let list = entries();
        assert!(!list.is_empty());
        for e in &list {
            for k in ["id", "name", "kind", "modeId"] {
                assert!(e[k].is_string(), "{e}");
            }
            for k in ["freqHz", "bandwidthHz", "km", "bearingDeg", "powerW"] {
                assert!(e[k].as_f64().is_some(), "{e}");
            }
            assert!(e["name"].as_str().unwrap().contains("simulated"), "{e}");
        }
    }
}
