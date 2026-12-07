// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! OnAir Skywave, from the author of OnAir.
//!
//! A shortwave radio simulator. Milestone 1 is local only: virtual stations,
//! a Level 0 sky (ionosphere, absorption, noise, fading) and an rtl_tcp server
//! so any SDR program can tune the simulated band.
//!
//! This is an original, clean-room work built from public science and
//! standards. See docs/DESIGN.md.

pub mod ai;
pub mod antenna;
pub mod atmos;
pub mod band;
pub mod calib;
pub mod bookmarks;
pub mod bridge;
pub mod chat;
pub mod codec;
pub mod cplx;
pub mod demod;
pub mod fading;
pub mod geo;
pub mod greyline;
pub mod groundwave;
pub mod ionosphere;
pub mod iri_lite;
pub mod keyer;
pub mod limits;
pub mod link;
pub mod live;
pub mod longpath;
pub mod net;
pub mod nightline;
pub mod noise;
pub mod path_model;
pub mod propagation;
pub mod protocol;
pub mod qsl;
pub mod real;
pub mod receiver;
pub mod render;
pub mod reports;
pub mod rng;
pub mod rtl_tcp;
pub mod rxsettings;
pub mod slots;
pub mod sky_state;
pub mod solar;
pub mod spaceweather;
pub mod sporadic_e;
pub mod space;
pub mod stations;
pub mod session;
pub mod synth;
pub mod tx;
pub mod txpipe;
pub mod worldstations;
#[cfg(feature = "ws")]
pub mod ws;
pub mod prediction;
pub mod spotter;
pub mod logbook;
pub mod events;
