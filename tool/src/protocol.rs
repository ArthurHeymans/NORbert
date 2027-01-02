//! Host side of the framed register/memory bus.
//!
//! `src/host_protocol.vh` documents the framing and every register; the
//! `rtl_sync` tests keep the constants here in sync with it. The Tang Primer 20K's
//! firmware includes this file too.

use zerocopy::little_endian::{U16, U32};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

pub const PROTOCOL_VERSION: u8 = 11;

/// How long the FPGA keeps waiting inside an abandoned frame, rounded up
/// (`TIMEOUT_BITS` in `src/host_bus.v`: 42 ms at 100 MHz). A new session waits
/// this long first, so an interrupted earlier one cannot swallow its request.
pub const FRAME_TIMEOUT_MS: u32 = 50;

pub const WORD: usize = 8;

pub const BUS_READ: u8 = 0xB0;
pub const BUS_WRITE: u8 = 0xB1;
pub const BUS_STATUS: u8 = 0xB2;

pub const REG_BASE: u32 = 0x1000_0000;
pub const REG_ID: u8 = 0x00;
pub const REG_STATUS: u8 = 0x01;
pub const REG_RUN: u8 = 0x02;
pub const REG_HOLD: u8 = 0x03;
pub const REG_LOG_ENABLE: u8 = 0x04;
pub const REG_FAULTS: u8 = 0x05;
pub const REG_MODE: u8 = 0x06;
pub const REG_SD_CONFIG: u8 = 0x07;
pub const REG_TRAP_CTL: u8 = 0x08;
pub const REG_NOR_CHIP: u8 = 0x09;
pub const REG_TRAPS: u8 = 0x10;
pub const REG_CARD: u8 = 0x18;
pub const REG_ERASE: u8 = 0x20;
pub const REG_LOG: u8 = 0x80;
/// Words in the `REG_LOG` window.
pub const LOG_WINDOW: usize = 128;

pub const ID_MAGIC: u32 = u32::from_be_bytes(*b"NORb");

pub const STATUS_RUNNING: u64 = 1 << 0;
pub const STATUS_BUSY: u64 = 1 << 1;
pub const STATUS_MODE_SD: u64 = 1 << 3;

pub const LOG_CMD: u8 = 1;
pub const LOG_ADDR: u8 = 2;
pub const LOG_END: u8 = 3;
pub const LOG_TRAP: u8 = 4;
pub const LOG_SD_CMD: u8 = 5;
pub const LOG_SD_ARG: u8 = 6;
pub const LOG_LOST: u8 = 7;

/// `REG_CARD`: what the firmware is asked to do with the TF card.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CardRequest {
    Play,
    /// Save this many sectors from DRAM address 0.
    Save(u32),
}

impl CardRequest {
    pub fn to_register(self) -> u64 {
        match self {
            Self::Play => 0,
            Self::Save(sectors) => u64::from(sectors) << 8 | 1,
        }
    }
}

/// `REG_CARD`: how far the firmware is.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CardState {
    /// This board has no firmware.
    None,
    Idle,
    Busy {
        percent: u8,
    },
    Done,
    /// A `CardError`, or a number this version does not know
    Failed(u8),
}

impl CardState {
    #[allow(dead_code)] // For the firmware
    pub fn to_register(self) -> u32 {
        match self {
            Self::None => 0,
            Self::Idle => 1,
            Self::Busy { percent } => u32::from(percent) << 16 | 2,
            Self::Done => 3,
            Self::Failed(error) => u32::from(error) << 8 | 4,
        }
    }

    pub fn from_register(value: u64) -> Option<Self> {
        let [state, error, percent, ..] = value.to_le_bytes();
        Some(match state {
            0 => Self::None,
            1 => Self::Idle,
            2 => Self::Busy { percent },
            3 => Self::Done,
            4 => Self::Failed(error),
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum CardError {
    NoCard = 1,
    NoFile = 2,
    Access = 3,
    BadFile = 4,
    Refused = 5,
    Taken = 6,
    NotReady = 7,
}

impl CardError {
    pub const ALL: [Self; 7] = [
        Self::NoCard,
        Self::NoFile,
        Self::Access,
        Self::BadFile,
        Self::Refused,
        Self::Taken,
        Self::NotReady,
    ];

    pub fn message(self) -> &'static str {
        match self {
            Self::NoCard => "there is no TF card in the slot",
            Self::NoFile => "nothing is saved on the TF card",
            Self::Access => "the TF card cannot be used; it needs a FAT file system",
            Self::BadFile => {
                "what is saved on the TF card does not match this bitstream; save it again"
            }
            Self::Refused => "the board refused what is saved on the TF card",
            Self::Taken => "interrupted, because emulation was started or stopped",
            Self::NotReady => "the board's memory was not ready",
        }
    }
}

/// First word of every request.
#[derive(Clone, Copy, Debug, Eq, FromBytes, Immutable, IntoBytes, KnownLayout, PartialEq)]
#[repr(C)]
pub struct Header {
    pub op: u8,
    pub tag: u8,
    pub words: U16,
    pub address: U32,
}

impl Header {
    pub fn new(op: u8, tag: u8, address: u32, words: u16) -> Self {
        Self {
            op,
            tag,
            words: words.into(),
            address: address.into(),
        }
    }
}

/// Last word of every reply.
#[derive(Clone, Copy, Debug, Eq, FromBytes, Immutable, IntoBytes, KnownLayout, PartialEq)]
#[repr(C)]
pub struct Status {
    pub marker: u8,
    pub tag: u8,
    pub refused: u8,
    pub reserved: [u8; 5],
}

impl Status {
    pub fn ok(tag: u8) -> Self {
        Self {
            marker: BUS_STATUS,
            tag,
            refused: 0,
            reserved: [0; 5],
        }
    }
}

/// Contents of `REG_ID`.
#[derive(
    Clone, Copy, Debug, Eq, FromBytes, Immutable, IntoBytes, KnownLayout, PartialEq, Unaligned,
)]
#[repr(C)]
pub struct Identity {
    pub version: u8,
    features: u8,
    dram_mib: U16,
    magic: U32,
}

impl Identity {
    /// A bitstream from before the framed bus: only its version is known.
    pub fn legacy(version: u8) -> Self {
        Self {
            version,
            features: 0,
            dram_mib: 0.into(),
            magic: 0.into(),
        }
    }

    /// What this tool expects to find on a Tang Primer 20K.
    pub fn tang_primer_20k() -> Self {
        Self {
            version: PROTOCOL_VERSION,
            features: 0,
            dram_mib: 128.into(),
            magic: ID_MAGIC.into(),
        }
    }

    pub fn is_norbert(&self) -> bool {
        self.magic == ID_MAGIC
    }

    pub fn dram_bytes(&self) -> u64 {
        u64::from(self.dram_mib.get()) << 20
    }

    pub fn sd_card(&self) -> bool {
        self.features & 1 != 0
    }
}

/// Convert a flash capacity to the FPGA's combined erase-count/address-mask
/// field. The mask representation only works for power-of-two capacities.
pub const fn capacity_erase_bursts(total_size: u32) -> Option<u32> {
    if total_size < 8 || !total_size.is_power_of_two() {
        return None;
    }
    Some(total_size / 8 - 1)
}

/// Maximum SD sector count backed by 128 MiB RAM (262,144 x 512 B).
pub const MAX_SD_SECTORS: u32 = 262_144;
/// CSD v2.0 capacity granularity in 512-byte sectors (512 KiB).
pub const SD_SECTOR_GRANULARITY: u32 = 1024;

/// `REG_SD_CONFIG` value, or `None` for a capacity the card cannot report.
pub fn sd_config(sectors: u32, readonly: bool, hs_enable: bool, fall_launch: bool) -> Option<u64> {
    let valid = sectors == 0
        || ((SD_SECTOR_GRANULARITY..=MAX_SD_SECTORS).contains(&sectors)
            && sectors.is_multiple_of(SD_SECTOR_GRANULARITY));
    valid.then(|| {
        u64::from(sectors)
            | u64::from(readonly) << 24
            | u64::from(hs_enable) << 25
            | u64::from(fall_launch) << 26
    })
}

/// SDRAM prefetch faults since the previous read of `REG_FAULTS`, which
/// clears them.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct PrefetchFaults {
    /// A burst the SPI side shifted out was never filled in time: the data
    /// it returned was stale or invalid.
    pub underrun: bool,
    /// The next burst had not landed when the first byte was needed. Not
    /// necessarily corruption, but the margin was gone.
    pub thin: bool,
}

impl PrefetchFaults {
    pub fn from_register(value: u64) -> Self {
        Self {
            underrun: value & 1 != 0,
            thin: value & 2 != 0,
        }
    }

    /// Whether either flag was set.
    pub const fn any(&self) -> bool {
        self.underrun || self.thin
    }
}

/// Change to one TOCTOU trap in `REG_TRAP_CTL`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrapControl {
    Arm,
    Disarm,
    /// Clear the triggered flag.
    Reset,
}

impl TrapControl {
    pub const ALL_OFF: u64 = 0xff0;

    pub fn bits(self, index: u8) -> Option<u64> {
        let shift = match self {
            Self::Arm => 0,
            Self::Disarm => 4,
            Self::Reset => 8,
        };
        (index < 4).then(|| 1 << (shift + index))
    }
}

/// The two `REG_TRAPS` words of an entry. Addresses are 24-bit.
pub fn trap_entry(start: u32, mask: u32, replace: u32) -> Option<[u64; 2]> {
    (start | mask | replace < 1 << 24)
        .then(|| [u64::from(start) | u64::from(mask) << 24, u64::from(replace)])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capacity_mask_requires_a_power_of_two() {
        assert_eq!(capacity_erase_bursts(8), Some(0));
        assert_eq!(capacity_erase_bursts(128 * 1024 * 1024), Some(0xff_ffff));
        for size in [0, 4, 12] {
            assert_eq!(capacity_erase_bursts(size), None);
        }
    }

    #[test]
    fn values_outside_their_register_fields_are_rejected() {
        assert_eq!(sd_config(1024, true, false, true), Some(0x0500_0400));
        for sectors in [512, 1025, MAX_SD_SECTORS + 1024] {
            assert_eq!(sd_config(sectors, false, false, false), None);
        }
        assert_eq!(
            trap_entry(0x12_3456, 0xff_f000, 0xab_cdef),
            Some([0xff_f000 << 24 | 0x12_3456, 0xab_cdef])
        );
        assert_eq!(trap_entry(0, 1 << 24, 0), None);
        assert_eq!(TrapControl::Reset.bits(3), Some(0x800));
        assert_eq!(TrapControl::Arm.bits(4), None);
    }
}
