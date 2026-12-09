//! The firmware as a Protocol 9 client of glue Port 0.
//!
//! Requests go out through eth_p9_bridge's CPU byte port and replies come
//! back through its 64-byte reply FIFO, the same path the WebSocket tunnel
//! uses. A transaction is only started when glue reports Port 0 idle and the
//! FIFO is empty, and it runs to completion before the main loop moves on,
//! so it never interleaves with a UDP datagram or a WebSocket request.

use core::ptr::{read_volatile, write_volatile};

use norbert_proto::fw::Error;
use norbert_proto::{CMD_READ, CMD_START, CMD_STATUS, CMD_STOP, RamHeader};
use zerocopy::IntoBytes;

const P9_CPU_IO: *mut u32 = 0x2000_030C as *mut u32;
const P9_CPU_STAT: *const u32 = 0x2000_0310 as *const u32;

const STAT_REPLY_VALID: u32 = 1 << 0;
const STAT_RXD_READY: u32 = 1 << 1;
const STAT_PORT_IDLE: u32 = 1 << 4;
const STAT_REPLY_COUNT: u32 = 0x3F << 8;

/// Flush the reply FIFO and capture replies for the CPU.
const IO_FLUSH_ENABLE: u32 = 0x500;
/// The same, and abort whatever Port 0 command glue is parsing.
const IO_ABORT_FLUSH_ENABLE: u32 = 0x700;

const ACK: u8 = 0x01;
const STATUS_STOPPED: u8 = 0x02;
/// Longest RAMWRITE/RAMREAD the firmware issues, in bytes.
pub const MAX_RAM_CHUNK: usize = 4096;

/// Exclusive access to Port 0 for one transaction at a time.
pub struct Port0 {
    timeout_cycles: u64,
}

impl Port0 {
    pub const fn new() -> Self {
        Self { timeout_cycles: 0 }
    }

    pub fn set_clock(&mut self, clk_hz: u32) {
        // STOP waits for program/erase work to drain; a second is ample.
        self.timeout_cycles = u64::from(clk_hz);
    }

    /// Whether a transaction may start now without splitting someone else's.
    pub fn idle() -> bool {
        let stat = unsafe { read_volatile(P9_CPU_STAT) };
        stat & STAT_PORT_IDLE != 0 && stat & (STAT_REPLY_VALID | STAT_REPLY_COUNT) == 0
    }

    /// Run one transaction. The caller has checked [`Port0::idle`]. A
    /// failed transaction may have left a request half sent or replies
    /// unread, so it aborts the command and drops them.
    pub fn transaction<R>(
        &mut self,
        f: impl FnOnce(&mut Transaction) -> Result<R, Error>,
    ) -> Result<R, Error> {
        unsafe { write_volatile(P9_CPU_IO, IO_FLUSH_ENABLE) };
        let result = f(&mut Transaction {
            timeout_cycles: self.timeout_cycles,
        });
        if result.is_err() {
            unsafe { write_volatile(P9_CPU_IO, IO_ABORT_FLUSH_ENABLE) };
        }
        result
    }
}

pub struct Transaction {
    timeout_cycles: u64,
}

impl Transaction {
    fn deadline(&self) -> u64 {
        crate::cycles() + self.timeout_cycles
    }

    pub fn send(&mut self, bytes: &[u8]) -> Result<(), Error> {
        let deadline = self.deadline();
        for &b in bytes {
            while unsafe { read_volatile(P9_CPU_STAT) } & STAT_RXD_READY == 0 {
                if crate::cycles() > deadline {
                    return Err(Error::Port);
                }
            }
            unsafe { write_volatile(P9_CPU_IO, u32::from(b)) };
        }
        Ok(())
    }

    pub fn recv(&mut self, buf: &mut [u8]) -> Result<(), Error> {
        let deadline = self.deadline();
        for b in buf {
            loop {
                if unsafe { read_volatile(P9_CPU_STAT) } & STAT_REPLY_VALID != 0 {
                    let v = unsafe { read_volatile(P9_CPU_IO) };
                    if v & 0x100 != 0 {
                        *b = v as u8;
                        break;
                    }
                }
                if crate::cycles() > deadline {
                    return Err(Error::Port);
                }
            }
        }
        Ok(())
    }

    /// Send a request whose single reply byte must be `expect`.
    pub fn request(&mut self, bytes: &[u8], expect: u8) -> Result<(), Error> {
        self.send(bytes)?;
        let mut reply = [0u8];
        self.recv(&mut reply)?;
        if reply[0] == expect {
            Ok(())
        } else {
            Err(Error::Rejected)
        }
    }

    pub fn stop(&mut self) -> Result<(), Error> {
        self.request(&[CMD_STOP], ACK)
    }

    pub fn start(&mut self) -> Result<(), Error> {
        self.request(&[CMD_START], ACK)
    }

    /// Fail if emulation runs: another host started it after the job's
    /// STOP, and glue would drop a RAMWRITE opcode and parse its payload
    /// as commands.
    fn check_stopped(&mut self) -> Result<(), Error> {
        self.request(&[CMD_STATUS], STATUS_STOPPED)
            .map_err(|error| match error {
                Error::Rejected => Error::Interrupted,
                error => error,
            })
    }

    /// Write whole bursts: `offset` and `data.len()` are multiples of 8.
    pub fn ram_write(&mut self, offset: u32, data: &[u8]) -> Result<(), Error> {
        self.ram_write_with(offset, data.len(), |tx| tx.send(data))
    }

    /// Write `len` copies of `byte`, in whole bursts.
    pub fn ram_fill(&mut self, offset: u32, len: usize, byte: u8) -> Result<(), Error> {
        self.ram_write_with(offset, len, |tx| {
            let chunk = [byte; 64];
            let mut left = len;
            while left != 0 {
                let n = left.min(chunk.len());
                tx.send(&chunk[..n])?;
                left -= n;
            }
            Ok(())
        })
    }

    fn ram_write_with(
        &mut self,
        offset: u32,
        len: usize,
        payload: impl FnOnce(&mut Self) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let header = ram_header(offset, len, RamHeader::write)?;
        self.check_stopped()?;
        self.send(header.as_bytes())?;
        payload(self)?;
        let mut reply = [0u8];
        self.recv(&mut reply)?;
        if reply[0] == ACK {
            Ok(())
        } else {
            Err(Error::Rejected)
        }
    }

    /// Read whole bursts into `buf`.
    pub fn ram_read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error> {
        let header = ram_header(offset, buf.len(), RamHeader::read)?;
        debug_assert_eq!(header.as_bytes()[0], CMD_READ);
        self.check_stopped()?;
        self.send(header.as_bytes())?;
        self.recv(buf)
    }
}

fn ram_header(
    offset: u32,
    len: usize,
    make: fn(u32, u16) -> Option<RamHeader>,
) -> Result<RamHeader, Error> {
    if !offset.is_multiple_of(8) || !len.is_multiple_of(8) || len > MAX_RAM_CHUNK {
        return Err(Error::BadManifest);
    }
    make(offset / 8, (len / 8) as u16).ok_or(Error::BadManifest)
}
