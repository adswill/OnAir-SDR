// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the RTL-SDR protocol layer against the fake dongle: register values worked out from the chip behaviour, plus malformed answers
//! (errors, short transfers, flipped bytes) and seeded fuzzing of whole sessions.
//! The fake files demodulator writes under page + 0x10, the index they are sent with.

extern crate std;

use crate::dongle::{RtlSdr, Tuner};
use crate::fake::{FakeChip, FakeRtl};
use crate::fuzz;
use crate::transfer::UsbTransfer;
use std::vec::Vec;

#[test]
fn gain_tables_and_tuner_codes() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::R820T)).ok().unwrap();
    assert_eq!(d.get_tuner_type(), Tuner::R820T);
    assert_eq!(d.get_tuner_type().code(), 5);
    assert_eq!(d.get_tuner_gains(None), 29);
    let mut g = [0i32; 29];
    assert_eq!(d.get_tuner_gains(Some(&mut g)), 29);
    assert_eq!((g[0], g[28]), (0, 496));
    assert_eq!(d.set_sample_rate(2_048_000), 0);
    assert_eq!(d.get_sample_rate(), 2_048_000);
    assert_eq!(d.set_sample_rate(225_000), -22);
    assert_eq!(d.set_sample_rate(500_000), -22);
    let e = RtlSdr::open(FakeRtl::new(FakeChip::E4000)).ok().unwrap();
    assert_eq!(e.get_tuner_type(), Tuner::E4000);
    assert_eq!(e.get_tuner_gains(None), 14);
    let n = RtlSdr::open(FakeRtl::new(FakeChip::None)).ok().unwrap();
    assert_eq!(n.get_tuner_type(), Tuner::Unknown);
    assert_eq!(n.get_direct_sampling(), 1);
    assert_eq!(n.get_tuner_gains(None), 1);
}

#[test]
fn tunes_r820t_pll_to_known_registers() {
    // 2.048 Msps selects a 1.625 MHz IF: LO 101.625 MHz, divider 32, integer part 56 of the 57.6 MHz comparison frequency
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::R820T)).ok().unwrap();
    assert_eq!(d.set_sample_rate(2_048_000), 0);
    assert_eq!(d.set_center_freq(100_000_000), 0);
    assert_eq!(d.get_center_freq(), 100_000_000);
    let f = d.transport();
    // register 0x14 = Ni + 64 Si with 56 - 13 = 4 * 10 + 3
    assert_eq!(f.chip_reg(0x34, 0x14), 10 + 64 * 3);
    // synthesiser current code 0x06, fractional part on
    assert_eq!(f.chip_reg(0x34, 0x12) & 0xf7, 0x06);
}

#[test]
fn bias_tee_gpio_and_forced_bias_tee() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::R820T)).ok().unwrap();
    assert_eq!(d.transport().sys_reg(0x3001) & 1, 0);
    d.set_bias_tee(true);
    assert_eq!(d.transport().sys_reg(0x3001) & 1, 1);
    d.set_bias_tee(false);
    assert_eq!(d.transport().sys_reg(0x3001) & 1, 0);
    // an EEPROM with the IR endpoint bit cleared forces the bias tee on and refuses to turn it off
    let mut f = FakeRtl::new(FakeChip::R820T);
    f.eeprom_forces_bias_tee();
    let mut d = RtlSdr::open(f).ok().unwrap();
    assert_eq!(d.transport().sys_reg(0x3001) & 1, 1);
    d.set_bias_tee(false);
    assert_eq!(d.transport().sys_reg(0x3001) & 1, 1);
    // GPIO 5 (V4 upconverter switch) is not subject to the force
    d.set_bias_tee_gpio(5, false);
    assert_eq!(d.transport().sys_reg(0x3001) & 0x20, 0);
}

#[test]
fn unsupported_fitipower_tuner_is_recognised_not_driven() {
    // FC0012 / FC2580 are probed but not driven; the FC0013 is driven (see fc0013_opens_and_tunes)
    let mut f = FakeRtl::new(FakeChip::None);
    f.add_fc0012();
    match RtlSdr::open(f) {
        Err((e, _)) => assert_eq!(e, -95),
        Ok(_) => panic!("FC0012 must not open"),
    }
}

#[test]
fn fc0013_opens_and_tunes() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::Fc0013)).ok().unwrap();
    assert_eq!(d.get_tuner_type(), Tuner::Fc0013);
    assert_eq!(d.get_tuner_type().code(), 3);
    assert_eq!(d.get_tuner_gains(None), 23);
    // init wrote the register file (reg 0x07 gets the clock bit, reg 0x0c the dual master bit)
    assert_eq!(d.transport().chip_reg(0xc6, 0x07), 0x2a);
    assert_eq!(d.transport().chip_reg(0xc6, 0x0c), 0xfe);
    assert_eq!(d.set_sample_rate(2_048_000), 0);
    assert_eq!(d.set_tuner_gain_mode(1), 0);
    assert_eq!(d.transport().chip_reg(0xc6, 0x13), 0x0a);
    assert_eq!(d.transport().chip_reg(0xc6, 0x0d) & 0x08, 0x08);
    // 100 MHz: VHF filter on, UHF off, divider 32 (VCO 3.2 GHz, above 3.06 GHz: bit 3 of reg 6)
    assert_eq!(d.set_center_freq(100_000_000), 0);
    assert_eq!(d.get_center_freq(), 100_000_000);
    assert_eq!(d.transport().chip_reg(0xc6, 0x07) & 0x10, 0x10);
    assert_eq!(d.transport().chip_reg(0xc6, 0x14) & 0xe0, 0x00);
    assert_eq!(d.transport().chip_reg(0xc6, 0x1d) & 0x1c, 0x1c);
    assert_eq!(d.transport().chip_reg(0xc6, 0x05), 0x82 | 0x07);
    assert_eq!(d.transport().chip_reg(0xc6, 0x06) & 0xc0, 0x80);
    // 522 MHz: UHF on, VHF filter off, divider 6
    assert_eq!(d.set_center_freq(522_000_000), 0);
    assert_eq!(d.transport().chip_reg(0xc6, 0x07) & 0x10, 0);
    assert_eq!(d.transport().chip_reg(0xc6, 0x14) & 0xe0, 0x40);
    assert_eq!(d.transport().chip_reg(0xc6, 0x05), 0x0a | 0x07);
    // gain: 197 dB/10 is the last entry (0x10), -99 the first (0x02)
    assert_eq!(d.set_tuner_gain(197), 0);
    assert_eq!(d.transport().chip_reg(0xc6, 0x14) & 0x1f, 0x10);
    assert_eq!(d.set_tuner_gain(-99), 0);
    assert_eq!(d.transport().chip_reg(0xc6, 0x14) & 0x1f, 0x02);
    assert_eq!(d.set_tuner_bandwidth(0), 0);
}

#[test]
fn fc0013_pure_tables() {
    use crate::tuner::fitipower::{divider, gain_code as lna_code, vhf_track_bits};
    assert_eq!(divider(36_000_000), (96, 0x82, 0x00));
    assert_eq!(divider(50_000_000), (64, 0x02, 0x02));
    assert_eq!(divider(100_000_000), (32, 0x82, 0x02));
    assert_eq!(divider(300_000_000), (8, 0x22, 0x02));
    assert_eq!(divider(949_999_999), (4, 0x12, 0x02));
    assert_eq!(divider(1_090_000_000), (2, 0x0a, 0x02));
    assert_eq!(vhf_track_bits(177_500_000), 0x1c);
    assert_eq!(vhf_track_bits(250_000_000), 0x04);
    assert_eq!(vhf_track_bits(300_000_000), 0x1c);
    assert_eq!(lna_code(-100), 0x02);
    assert_eq!(lna_code(60), 0x0e);
    assert_eq!(lna_code(500), 0x10);
}

#[test]
fn dongle_model_strings() {
    let mut f = FakeRtl::new(FakeChip::R828D);
    f.vendor = "RTLSDRBlog";
    f.product = "Blog V4";
    let d = RtlSdr::open(f).ok().unwrap();
    assert!(d.check_dongle_model("RTLSDRBlog", "Blog V4"));
    assert!(!d.check_dongle_model("RTLSDRBlog", "Blog V3"));
    assert!(!d.check_dongle_model("RTLSDRBlog", "Blog V"));
    assert_eq!(d.usb_strings().1, b"Blog V4");
}

#[test]
fn eeprom_roundtrip_and_bounds() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::R820T)).ok().unwrap();
    assert_eq!(d.write_eeprom(&[0xaa, 0xbb, 0xcc], 10), 0);
    let mut b = [0u8; 3];
    assert!(d.read_eeprom(&mut b, 10) >= 0);
    assert_eq!(b, [0xaa, 0xbb, 0xcc]);
    assert_eq!(d.write_eeprom(&[0; 3], 254), -2);
    assert_eq!(d.read_eeprom(&mut [0u8; 3], 254), -2);
}

#[test]
fn failing_transfers_do_not_panic_and_report_errors() {
    // every transfer fails: open still returns , later calls report failure
    struct Dead;
    impl UsbTransfer for Dead {
        fn control_in(&mut self, _: u8, _: u8, _: u16, _: u16, _: &mut [u8], _: u32) -> i32 {
            -4
        }
        fn control_out(&mut self, _: u8, _: u8, _: u16, _: u16, _: &[u8], _: u32) -> i32 {
            -4
        }
        fn bulk_read(&mut self, _: u8, _: &mut [u8], _: u32) -> i32 {
            -4
        }
    }
    let mut d = RtlSdr::open(Dead).ok().unwrap();
    assert_eq!(d.get_tuner_type(), Tuner::Unknown);
    assert_eq!(d.read_sync(&mut [0u8; 16]), -4);
    assert_ne!(d.set_sample_rate(2_048_000), 0);
    let _ = d.set_center_freq(100_000_000);
    assert_eq!(d.get_center_freq(), 0);
    d.close();
}

#[test]
fn short_and_garbled_answers_from_the_fake() {
    for chip in [FakeChip::R820T, FakeChip::R828D, FakeChip::E4000, FakeChip::None] {
        for every in 1..30 {
            let mut f = FakeRtl::new(chip);
            f.corrupt_every = every;
            f.seed(every * 77);
            if let Ok(mut d) = RtlSdr::open(f) {
                d.set_sample_rate(2_048_000);
                for fr in [7_000_000u32, 100_000_000, 433_000_000, 1_090_000_000, 0, u32::MAX] {
                    d.set_center_freq(fr);
                }
                d.set_tuner_gain_mode(1);
                d.set_tuner_gain(300);
                d.set_tuner_bandwidth(1_000_000);
                d.set_offset_tuning(true);
                d.set_direct_sampling(2);
                d.close();
            }
        }
    }
}

#[test]
fn seeded_fuzz_of_the_transfer_layer() {
    // xorshift seeded mutation: random buffers plus mutated copies of them
    let mut s = 0x2545_f491u32;
    let mut rnd = || {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        s
    };
    let mut total = 0u32;
    for case in 0..4000 {
        let len = 1 + (rnd() % 600) as usize;
        let mut data: Vec<u8> = (0..len).map(|_| rnd() as u8).collect();
        data[0] = case as u8;
        total = total.wrapping_add(fuzz::run(&data));
        // flip a few bytes of a previous input
        for _ in 0..3 {
            let i = rnd() as usize % data.len();
            data[i] ^= 1 << (rnd() % 8);
            total = total.wrapping_add(fuzz::run(&data));
        }
    }
    std::println!("fuzz checksum {total}");
    assert_eq!(fuzz::run(&[]), 0);
}

#[test]
fn filter_coefficients_and_resampler() {
    let b = crate::dongle::fir_bytes();
    assert_eq!(&b[..8], &[0xca, 0xdc, 0xd7, 0xd8, 0xe0, 0xf2, 0x0e, 0x35]);
    // 101 and 156 as two 12 bit values, and the last pair 404, 421
    assert_eq!(&b[8..11], &[0x06, 0x50, 0x9c]);
    assert_eq!(&b[17..], &[0x19, 0x41, 0xa5]);
    assert_eq!(crate::dongle::resampler(28_800_000, 2_048_000), Some((0x0384_0000, 2_048_000)));
    assert_eq!(crate::dongle::resampler(28_800_000, 300_001), None);
    assert_eq!(crate::dongle::resampler(28_800_000, 3_200_001), None);
}

#[test]
fn r82xx_filter_choice() {
    use crate::tuner::rafael::filter_for;
    assert_eq!(filter_for(8_000_000), (0x10, 0x0b, 4_570_000));
    assert_eq!(filter_for(6_500_000), (0x10, 0x2a, 4_570_000));
    assert_eq!(filter_for(2_560_000), (0x10, 0x6b, 3_570_000));
    // 2.4 MHz: both high-pass steps, then the 1.7 MHz low-pass; IF = 3.03 MHz - 2.43 MHz / 2
    assert_eq!(filter_for(2_400_000), (0x00, 0x8f, 1_815_000));
    // 1 MHz: no step, the 1.2 MHz entry (index 4)
    assert_eq!(filter_for(1_000_000), (0x00, 0xeb, 1_700_000));
}

#[test]
fn demodulator_if_ppm_and_repeater() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::R820T)).ok().unwrap();
    // -(3.57 MHz * 2^22 / 28.8 MHz) = -519918 = 0x381112 in 22 bits
    let f = d.transport();
    assert_eq!([f.demod_reg(0x11, 0x19), f.demod_reg(0x11, 0x1a), f.demod_reg(0x11, 0x1b)], [0x38, 0x11, 0x12]);
    assert_eq!(f.demod_reg(0x11, 0x15), 0x01);
    assert_eq!(d.set_freq_correction(0), -2);
    // -100 * 2^24 / 10^6 = -1677 = 0xf973
    assert_eq!(d.set_freq_correction(100), 0);
    assert_eq!((d.transport().demod_reg(0x11, 0x3f), d.transport().demod_reg(0x11, 0x3e)), (0x73, 0x39));
    assert_eq!(d.set_center_freq(100_000_000), 0);
    assert_eq!(d.transport().demod_reg(0x11, 0x01), 0x10, "repeater left open");
}

#[test]
fn automatic_direct_sampling_around_24_mhz() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::R820T)).ok().unwrap();
    assert_eq!(d.set_center_freq(7_100_000), 0);
    assert_eq!(d.get_direct_sampling(), 2);
    assert_eq!(d.transport().demod_reg(0x10, 0x06), 0x90);
    assert_eq!(d.set_center_freq(24_000_000), 0);
    assert_eq!(d.get_direct_sampling(), 0);
    assert_eq!(d.transport().demod_reg(0x10, 0x06), 0x80);
}

#[test]
fn blog_v4_input_switching() {
    let mut f = FakeRtl::new(FakeChip::R828D);
    f.vendor = "RTLSDRBlog";
    f.product = "Blog V4";
    let mut d = RtlSdr::open(f).ok().unwrap();
    for (freq, gpio5, cable, air_off, notch) in
        [(7_000_000u32, 0u8, 0u8, 0x20u8, 0x08u8), (100_000_000, 0x20, 0x40, 0x20, 0), (433_000_000, 0x20, 0, 0, 0x08)]
    {
        assert_eq!(d.set_center_freq(freq), 0);
        let f = d.transport();
        assert_eq!(f.sys_reg(0x3001) & 0x20, gpio5, "{freq}");
        assert_eq!(f.chip_reg(0x74, 0x05) & 0x60, cable | air_off, "{freq}");
        assert_eq!(f.chip_reg(0x74, 0x17) & 0x08, notch, "{freq}");
    }
}

#[test]
fn e4000_tunes_and_splits_gain() {
    let mut d = RtlSdr::open(FakeRtl::new(FakeChip::E4000)).ok().unwrap();
    // 100 MHz: multiplier 32, divider byte 0x0d, Z = 111, X = 7281
    assert_eq!(d.set_center_freq(100_000_000), 0);
    let f = d.transport();
    assert_eq!([0x0d, 0x09, 0x0a, 0x0b].map(|r| f.chip_reg(0xc8, r)), [0x0d, 111, 0x71, 0x1c]);
    assert_eq!(d.set_tuner_gain(420), 0);
    assert_eq!((d.transport().chip_reg(0xc8, 0x15) & 1, d.transport().chip_reg(0xc8, 0x14) & 0x0f), (1, 14));
    assert_eq!(d.set_tuner_if_gain(2, 60), 0);
    assert_ne!(d.set_tuner_if_gain(2, 50), 0);
}
