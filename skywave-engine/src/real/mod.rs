// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Extra realism models. Each module is pure maths with its own tests; the band and synth wire them in.
pub mod multihop;
pub mod reliability;
pub mod polar;
pub mod faraday;
pub mod doppler;
pub mod fading_models;
pub mod interference;
pub mod qrn;
pub mod solar_cycle;
pub mod geomag;
pub mod auroral;
pub mod spreadf;
pub mod dlayer;
pub mod ground_reflect;
pub mod band_plan;
pub mod population;
pub mod filters;
pub mod txchain;
pub mod clockdrift;
pub mod lightning;
pub mod terrain;
pub mod site;
pub mod groundtype;
pub mod urbannoise;
pub mod dongle;
pub mod weather;
pub mod locator;
pub mod cities;
pub mod prefixes;
