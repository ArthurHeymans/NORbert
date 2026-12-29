//! Decoding and rendering of the activity log records read from `REG_LOG`.
//!
//! Shared by the CLI `monitor` command and the browser UI so both show the
//! same opcode names, packet decoding and double-read (TOCTOU) detection.

use crate::protocol::{LOG_ADDR, LOG_CMD, LOG_END, LOG_LOST, LOG_SD_ARG, LOG_SD_CMD, LOG_TRAP};
use std::collections::HashMap;
use std::fmt::Write;

/// Column header matching the rows produced by [`ActivityLog::feed`].
pub const HEADER: &str = "TXN#   COMMAND            ADDRESS    INFO";

/// Human-readable name of an SPI flash opcode decoded by `spi_trx.v`.
pub fn opcode_name(opcode: u8) -> &'static str {
    match opcode {
        0x01 => "WRITE_STATUS",
        0x02 => "PAGE_PROGRAM",
        0x03 => "READ",
        0x04 => "WRITE_DISABLE",
        0x05 => "READ_STATUS",
        0x06 => "WRITE_ENABLE",
        0x0B => "FAST_READ",
        0x0C => "FAST_READ_4B",
        0x12 => "PAGE_PROGRAM_4B",
        0x13 => "READ_4B",
        0x15 => "READ_SR3/ATMEL_ID",
        0x16 => "READ_BANK",
        0x17 => "WRITE_BANK",
        0x31 => "WRITE_STATUS2",
        0x36 => "SECTOR_PROTECT",
        0x39 => "SECTOR_UNPROTECT",
        0x42 => "WRITE_BPR",
        0x4B => "READ_UID",
        0x62 => "CHIP_ERASE_AT25F",
        0x66 => "RESET_ENABLE",
        0x72 => "READ_BPR",
        0x81 => "ERASE_256B",
        0x98 => "UNLOCK_BPR",
        0x99 => "RESET",
        0xC5 => "WRITE_EAR",
        0xC8 => "READ_EAR",
        0xD7 => "ERASE_D7",
        0xDB => "ERASE_DB",
        0x20 => "SECTOR_ERASE_4K",
        0x21 => "SECTOR_ERASE_4K_4B",
        0x35 => "READ_STATUS2",
        0x3B => "DUAL_READ",
        0x3C => "DUAL4B/ATMEL_SPR",
        0x50 => "EWSR/ERASE_2K",
        0x52 => "BLOCK_ERASE_32K",
        0x5A => "READ_SFDP",
        0x5C => "BLOCK_ERASE_32K_4B",
        0x60 | 0xC7 => "CHIP_ERASE",
        0x6B => "QUAD_READ",
        0x6C => "QUAD_READ_4B",
        0x9E | 0x9F => "READ_JEDEC_ID",
        0xAD => "AAI_WORD_PROGRAM",
        0xB7 => "4BYTE_ENABLE",
        0xBB => "DUAL_IO_READ",
        0xBC => "DUAL_IO_READ_4B",
        0xD8 => "BLOCK_ERASE_64K",
        0xDC => "BLOCK_ERASE_64K_4B",
        0xE9 => "4BYTE_DISABLE",
        0xEB => "QUAD_IO_READ",
        0xEC => "QUAD_IO_READ_4B",
        _ => "UNKNOWN",
    }
}

/// Opcodes that read the flash array or SFDP table in the generic command map.
/// 3C is ambiguous on At2x profiles; raw activity logs carry no profile metadata.
pub fn is_read_opcode(opcode: u8) -> bool {
    matches!(
        opcode,
        0x03 | 0x0B | 0x0C | 0x13 | 0x3B | 0x3C | 0x5A | 0x6B | 0x6C | 0xBB | 0xBC | 0xEB | 0xEC
    )
}

/// One logged event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogEvent {
    Command(u8),
    Address(u32),
    End {
        bytes: u32,
    },
    Trap {
        index: u8,
        address: u32,
    },
    Lost {
        events: u32,
    },
    SdCommand {
        is_acmd: bool,
        crc_error: bool,
        cmd: u8,
        arg: u32,
    },
}

/// Turns log records into events.
#[derive(Default)]
pub struct LogDecoder {
    /// Command byte of an SD command whose argument record is next.
    sd_command: Option<u8>,
}

impl LogDecoder {
    pub fn event(&mut self, record: u64) -> Option<LogEvent> {
        let payload = record as u32;
        let [low, .., index] = payload.to_le_bytes();
        let sd_command = self.sd_command.take();
        match (record >> 32) as u8 {
            LOG_CMD => Some(LogEvent::Command(low)),
            LOG_ADDR => Some(LogEvent::Address(payload)),
            LOG_END => Some(LogEvent::End { bytes: payload }),
            LOG_TRAP => Some(LogEvent::Trap {
                index,
                address: payload & 0xff_ffff,
            }),
            LOG_LOST => Some(LogEvent::Lost { events: payload }),
            LOG_SD_CMD => {
                self.sd_command = Some(low);
                None
            }
            LOG_SD_ARG => sd_command.map(|command| LogEvent::SdCommand {
                is_acmd: command & 0x80 != 0,
                crc_error: command & 0x40 != 0,
                cmd: command & 0x3f,
                arg: payload,
            }),
            _ => None,
        }
    }
}

/// Renders log events as text rows and tracks repeated reads.
#[derive(Default)]
pub struct ActivityLog {
    decoder: LogDecoder,
    txn_count: u32,
    opcode: u8,
    address: Option<u32>,
    line_open: bool,
    reads: HashMap<(u32, u8), u32>,
    double_reads: Vec<(u32, u8)>,
}

impl ActivityLog {
    /// Decode `records` and return the text they add to the log. A command row
    /// stays open (no trailing newline) until its address or end arrives.
    pub fn feed(&mut self, records: &[u64]) -> String {
        let mut out = String::new();
        for &record in records {
            if let Some(event) = self.decoder.event(record) {
                self.render(event, &mut out);
            }
        }
        out
    }

    /// `(address, opcode, read count)` for every read seen more than once,
    /// in order of first repetition.
    pub fn double_reads(&self) -> impl Iterator<Item = (u32, u8, u32)> + '_ {
        self.double_reads
            .iter()
            .map(|&(address, opcode)| (address, opcode, self.reads[&(address, opcode)]))
    }

    fn close_line(&mut self, out: &mut String) {
        if self.line_open {
            out.push('\n');
            self.line_open = false;
        }
    }

    fn render(&mut self, event: LogEvent, out: &mut String) {
        match event {
            LogEvent::Command(opcode) => {
                self.close_line(out);
                self.opcode = opcode;
                self.address = None;
                self.txn_count += 1;
                let _ = write!(
                    out,
                    "{:<6} 0x{:02X} {:<13}",
                    self.txn_count,
                    opcode,
                    opcode_name(opcode)
                );
                self.line_open = true;
            }
            LogEvent::Address(address) => {
                self.address = Some(address);
                let _ = write!(out, " {}", format_address(address));
                if is_read_opcode(self.opcode) {
                    let key = (address, self.opcode);
                    let count = self.reads.entry(key).or_insert(0);
                    *count += 1;
                    match *count {
                        2 => {
                            self.double_reads.push(key);
                            out.push_str("  ** DOUBLE READ (TOCTOU candidate)");
                        }
                        n if n > 2 => {
                            let _ = write!(out, "  ** READ #{n}");
                        }
                        _ => {}
                    }
                }
                out.push('\n');
                self.line_open = false;
            }
            LogEvent::End { bytes } => {
                // Addressless commands get no LOG_ADDR record, so terminate
                // their row when the transaction ends.
                self.close_line(out);
                let address = self.address.take();
                if bytes > 1 && self.opcode != 0 {
                    if let Some(address) = address {
                        let _ = writeln!(
                            out,
                            "       end: {bytes} bytes from {}",
                            format_address(address)
                        );
                    } else {
                        let _ = writeln!(out, "       end: {bytes} bytes");
                    }
                }
            }
            LogEvent::Lost { events } => {
                self.close_line(out);
                self.opcode = 0;
                self.address = None;
                let _ = writeln!(out, "  !! LOG GAP: {events} events dropped");
            }
            LogEvent::Trap { index, address } => {
                self.close_line(out);
                let _ = writeln!(
                    out,
                    "  !! TOCTOU TRAP #{index} FIRED at 0x{address:06X} -- serving replacement data"
                );
            }
            LogEvent::SdCommand {
                is_acmd,
                crc_error,
                cmd,
                arg,
            } => {
                self.close_line(out);
                self.txn_count += 1;
                let prefix = if is_acmd { "ACMD" } else { "CMD" };
                let info = if crc_error {
                    "  CRC ERROR (ignored)"
                } else {
                    ""
                };
                let _ = writeln!(
                    out,
                    "{:<6} SD {:<4}{:<11} 0x{arg:08X}{info}",
                    self.txn_count, prefix, cmd
                );
            }
        }
    }
}

fn format_address(address: u32) -> String {
    if address > 0xFF_FFFF {
        format!("0x{address:08X}")
    } else {
        format!("0x{address:06X}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn record(kind: u8, payload: u32) -> u64 {
        (kind as u64) << 32 | payload as u64
    }

    #[test]
    fn sd_commands_join_their_two_records() {
        let mut decoder = LogDecoder::default();
        assert_eq!(decoder.event(record(LOG_SD_CMD, 0x91)), None);
        assert_eq!(
            decoder.event(record(LOG_SD_ARG, 0x1234)),
            Some(LogEvent::SdCommand {
                is_acmd: true,
                crc_error: false,
                cmd: 17,
                arg: 0x1234
            })
        );
        // An argument whose command was dropped is not an event.
        assert_eq!(decoder.event(record(LOG_SD_ARG, 1)), None);
        assert_eq!(decoder.event(record(LOG_SD_CMD, 0)), None);
        decoder.event(record(LOG_LOST, 1));
        assert_eq!(decoder.event(record(LOG_SD_ARG, 1)), None);
    }

    #[test]
    fn a_gap_ends_the_transaction_it_interrupts() {
        let mut log = ActivityLog::default();
        log.feed(&[record(LOG_CMD, 0x03)]);
        assert_eq!(
            log.feed(&[record(LOG_LOST, 3)]),
            "\n  !! LOG GAP: 3 events dropped\n"
        );
        assert_eq!(log.feed(&[record(LOG_END, 8)]), "");
    }

    #[test]
    fn rows_show_addresses_lengths_traps_and_double_reads() {
        let read = [
            record(LOG_CMD, 0xBB),
            record(LOG_ADDR, 0x1000),
            record(LOG_END, 0x1001),
        ];
        let id = [record(LOG_CMD, 0x9F), record(LOG_END, 3)];
        let mut log = ActivityLog::default();
        assert_eq!(
            log.feed(&id),
            "1      0x9F READ_JEDEC_ID\n       end: 3 bytes\n"
        );
        assert_eq!(
            log.feed(&read),
            "2      0xBB DUAL_IO_READ  0x001000\n       end: 4097 bytes from 0x001000\n"
        );
        assert!(log.feed(&read).contains("DOUBLE READ"));
        assert!(log.feed(&read).contains("READ #3"));
        assert_eq!(log.double_reads().collect::<Vec<_>>(), [(0x1000, 0xBB, 3)]);
        assert!(
            log.feed(&[record(LOG_TRAP, 0x0212_3456)])
                .contains("TRAP #2 FIRED at 0x123456")
        );
        // An addressless command does not inherit the previous address.
        assert!(log.feed(&id).ends_with("end: 3 bytes\n"));
    }
}
