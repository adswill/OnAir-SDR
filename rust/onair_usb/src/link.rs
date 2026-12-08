// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Register access of the RTL2832U over its vendor requests: USB and SYS blocks, demodulator pages, the I2C master with the tuner repeater, and GPIO.

use crate::transfer::{UsbTransfer, CTRL_TIMEOUT_MS, REQ_VENDOR_IN, REQ_VENDOR_OUT};

/// A libusb style error code.
pub type Res<V = ()> = Result<V, i32>;

pub const ERR_IO: i32 = -1;
pub const ERR_INVALID: i32 = -22;
const ERR_GONE: i32 = -4;
const FLAG_WRITE: u16 = 0x10;
const I2C_BLOCK: u16 = 6 << 8;

/// The two plain register blocks.
#[derive(Clone, Copy)]
pub enum Block {
    Usb = 1,
    Sys = 2,
}

const GPIO_VALUE: u16 = 0x3001;
const GPIO_ENABLE: u16 = 0x3003;
const GPIO_DIRECTION: u16 = 0x3004;

pub struct Link<T> {
    pub usb: T,
    /// Set once a transfer reported that the device left the bus.
    pub gone: bool,
}

impl<T: UsbTransfer> Link<T> {
    pub fn new(usb: T) -> Self {
        Link { usb, gone: false }
    }

    fn check(&mut self, got: i32, want: usize) -> Res {
        if got == ERR_GONE {
            self.gone = true;
        }
        match got {
            n if n < 0 => Err(n),
            n if n as usize == want => Ok(()),
            _ => Err(ERR_IO),
        }
    }

    fn read(&mut self, value: u16, index: u16, buf: &mut [u8]) -> Res {
        let got = self.usb.control_in(REQ_VENDOR_IN, 0, value, index, buf, CTRL_TIMEOUT_MS);
        self.check(got, buf.len())
    }

    fn write(&mut self, value: u16, index: u16, data: &[u8]) -> Res {
        let got = self.usb.control_out(REQ_VENDOR_OUT, 0, value, index, data, CTRL_TIMEOUT_MS);
        self.check(got, data.len())
    }

    pub fn reg_read(&mut self, block: Block, addr: u16) -> Res<u8> {
        let mut b = [0];
        self.read(addr, (block as u16) << 8, &mut b)?;
        Ok(b[0])
    }

    pub fn reg_write(&mut self, block: Block, addr: u16, v: u8) -> Res {
        self.write(addr, ((block as u16) << 8) | FLAG_WRITE, &[v])
    }

    /// A two byte register, most significant byte first.
    pub fn reg_write16(&mut self, block: Block, addr: u16, v: u16) -> Res {
        self.write(addr, ((block as u16) << 8) | FLAG_WRITE, &v.to_be_bytes())
    }

    fn demod_bytes(&mut self, page: u8, reg: u8, data: &[u8]) -> Res {
        let sent = self.write((u16::from(reg) << 8) | 0x20, FLAG_WRITE | u16::from(page), data);
        // the chip applies a demodulator write only after this read, whose own result carries no information
        let mut b = [0];
        let _ = self.read(0x0120, 0x0a, &mut b);
        sent
    }

    pub fn demod(&mut self, page: u8, reg: u8, v: u8) -> Res {
        self.demod_bytes(page, reg, &[v])
    }

    pub fn demod16(&mut self, page: u8, reg: u8, v: u16) -> Res {
        self.demod_bytes(page, reg, &v.to_be_bytes())
    }

    pub fn i2c_write(&mut self, addr: u8, data: &[u8]) -> Res {
        self.write(u16::from(addr), I2C_BLOCK | FLAG_WRITE, data)
    }

    pub fn i2c_read(&mut self, addr: u8, buf: &mut [u8]) -> Res {
        self.read(u16::from(addr), I2C_BLOCK, buf)
    }

    pub fn i2c_get(&mut self, addr: u8, reg: u8) -> Res<u8> {
        self.i2c_write(addr, &[reg])?;
        let mut b = [0];
        self.i2c_read(addr, &mut b)?;
        Ok(b[0])
    }

    pub fn i2c_set(&mut self, addr: u8, reg: u8, v: u8) -> Res {
        self.i2c_write(addr, &[reg, v])
    }

    /// Opens or closes the path from the I2C master to the tuner.
    pub fn repeater(&mut self, open: bool) -> Res {
        self.demod(1, 0x01, if open { 0x18 } else { 0x10 })
    }

    /// Runs tuner accesses with the repeater open and closes it afterwards.
    pub fn behind_repeater<V>(&mut self, f: impl FnOnce(&mut Self) -> Res<V>) -> Res<V> {
        self.repeater(true)?;
        let r = f(self);
        let closed = self.repeater(false);
        let v = r?;
        closed?;
        Ok(v)
    }

    fn sys_bit(&mut self, addr: u16, bit: u8, set: bool) -> Res {
        let old = self.reg_read(Block::Sys, addr)?;
        let mask = 1u8 << (bit & 7);
        self.reg_write(Block::Sys, addr, if set { old | mask } else { old & !mask })
    }

    pub fn gpio_make_output(&mut self, pin: u8) -> Res {
        self.sys_bit(GPIO_DIRECTION, pin, false)?;
        self.sys_bit(GPIO_ENABLE, pin, true)
    }

    pub fn gpio_set(&mut self, pin: u8, high: bool) -> Res {
        self.sys_bit(GPIO_VALUE, pin, high)
    }
}
