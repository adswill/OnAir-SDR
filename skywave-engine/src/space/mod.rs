// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! Space and exotic propagation: Moon, Jupiter, Sun, meteors, aurora, trans-equatorial paths and satellites.
pub mod ephemeris;
pub mod moon;
pub mod jupiter;
pub mod solarburst;
pub mod meteor;
pub mod aurora_scatter;
pub mod tep;
pub mod satellite;
pub mod transponder;
pub mod sat_catalog;
pub mod telemetry;
pub mod uplink;
pub mod mailbox;
pub mod satmsg;
pub mod digipeater;
pub mod relay;
