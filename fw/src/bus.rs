//! The firmware's own requests on the host bus, through port 0.
//!
//! The network shares that port, so a request only begins when the port is idle, and is
//! over before the main loop goes on.

use core::ptr::{read_volatile, write_volatile};

use zerocopy::{FromBytes, IntoBytes};

use crate::protocol::{BUS_READ, BUS_STATUS, BUS_WRITE, CardError, Header, REG_BASE, Status, WORD};

const CPU_IO: *mut u32 = 0x2000_030C as *mut u32;
const CPU_STAT: *const u32 = 0x2000_0310 as *const u32;

/// Empty the reply FIFO, and let the CPU have the replies.
const CAPTURE: u32 = 1 << 8 | 1 << 10;
const ABORT: u32 = 1 << 9;

const REPLY_VALID: u32 = 1 << 0;
const READY: u32 = 1 << 1;
const IDLE: u32 = 1 << 4;
const REPLY_COUNT: u32 = 0x3f << 8;

/// Nobody is in the middle of a request on the port, or has replies to fetch.
pub fn idle() -> bool {
    unsafe { read_volatile(CPU_STAT) & (IDLE | REPLY_VALID | REPLY_COUNT) == IDLE }
}

pub fn write_register(register: u8, value: u64) -> Result<(), CardError> {
    let header = Header::new(BUS_WRITE, 0, REG_BASE + u32::from(register), 1);
    write(&header, value.as_bytes())
}

pub fn read_register(register: u8) -> Result<u64, CardError> {
    let mut value = 0u64;
    read(REG_BASE + u32::from(register), value.as_mut_bytes())?;
    Ok(value)
}

/// Send a write with the data that goes with it.
pub fn write(header: &Header, data: &[u8]) -> Result<(), CardError> {
    exchange(header, data, &mut [])
}

/// Fill `data`, which is whole words, from a word address.
pub fn read(address: u32, data: &mut [u8]) -> Result<(), CardError> {
    let header = Header::new(BUS_READ, 0, address, (data.len() / WORD) as u16);
    exchange(&header, &[], data)
}

fn exchange(header: &Header, data: &[u8], reply: &mut [u8]) -> Result<(), CardError> {
    let deadline = crate::cycles() + u64::from(crate::clk_hz());
    unsafe { write_volatile(CPU_IO, CAPTURE) };
    let mut status = [0; WORD];
    let complete = send(header.as_bytes(), deadline)
        && send(data, deadline)
        && receive(reply, deadline)
        && receive(&mut status, deadline);
    if !complete {
        unsafe { write_volatile(CPU_IO, CAPTURE | ABORT) };
        return Err(CardError::NotReady);
    }
    match Status::ref_from_bytes(&status) {
        Ok(status) if status.marker == BUS_STATUS && status.refused == 0 => Ok(()),
        _ => Err(CardError::Refused),
    }
}

#[inline(always)]
fn wait(flag: u32, deadline: u64) -> bool {
    while unsafe { read_volatile(CPU_STAT) } & flag == 0 {
        if crate::cycles() > deadline {
            return false;
        }
    }
    true
}

#[inline(never)]
#[unsafe(link_section = ".text.hot")]
fn send(bytes: &[u8], deadline: u64) -> bool {
    bytes.iter().all(|&byte| {
        let ready = wait(READY, deadline);
        if ready {
            unsafe { write_volatile(CPU_IO, u32::from(byte)) };
        }
        ready
    })
}

#[inline(never)]
#[unsafe(link_section = ".text.hot")]
fn receive(bytes: &mut [u8], deadline: u64) -> bool {
    bytes.iter_mut().all(|byte| {
        let ready = wait(REPLY_VALID, deadline);
        if ready {
            *byte = unsafe { read_volatile(CPU_IO) } as u8;
        }
        ready
    })
}
