//! Host-side definitions of the byte-level FPGA protocol.
//!
//! These types intentionally contain only byte arrays and `u8` fields. This
//! makes their `repr(C)` layout identical to the wire format, while zerocopy's
//! derives verify that the complete value can safely be viewed as bytes.
//!
//! The constants mirror `src/host_protocol.vh`; `rtl_sync` tests keep them
//! in sync with the RTL.

use zerocopy::{Immutable, IntoBytes};

pub const PROTOCOL_VERSION: u8 = 10;

/// Upper bound on how long the FPGA parser can stay inside an abandoned
/// command before its idle timeout returns it to idle: about 35 ms inside
/// RAMWRITE, CHIPCONFIG SFDP, or CHIPPROFILE payloads (546 us in command
/// headers), see `serial_idle_count` in `src/host_protocol.v`. A new session
/// waits at least this long before its first command, so stray bytes or an
/// interrupted earlier session cannot swallow it.
pub const PARSER_IDLE_RESET_MS: u32 = 50;
pub const MIN_SUPPORTED_PROTOCOL_VERSION: u8 = 3;

pub const fn is_supported_protocol_version(version: u8) -> bool {
    version >= MIN_SUPPORTED_PROTOCOL_VERSION && version <= PROTOCOL_VERSION
}

pub const fn supports_emulation_control(version: u8) -> bool {
    version >= 4
}

pub const fn supports_hold_control(version: u8) -> bool {
    version >= 4
}

pub const fn supports_activity_log(version: u8) -> bool {
    version >= 5
}

pub const fn supports_toctou(version: u8) -> bool {
    version >= 5
}

/// Version 6 added the SDRAM prefetch fault flags.
pub const fn supports_prefetch_diagnostics(version: u8) -> bool {
    version >= 6
}

/// Convert a flash capacity to the FPGA's combined erase-count/address-mask
/// field. The mask representation only works for power-of-two capacities.
pub const fn capacity_erase_bursts(total_size: u32) -> Option<u32> {
    if total_size < 8 || !total_size.is_power_of_two() {
        return None;
    }

    let bursts = total_size / 8;
    let erase_bursts = bursts - 1;
    if erase_bursts < SDRAM_BURSTS {
        Some(erase_bursts)
    } else {
        None
    }
}

pub const CMD_VERSION: u8 = 0x30;
pub const CMD_READ: u8 = 0x31;
pub const CMD_WRITE: u8 = 0x32;
pub const CMD_CHIPCONFIG: u8 = 0x33;
pub const CMD_START: u8 = 0x34;
pub const CMD_STOP: u8 = 0x35;
pub const CMD_STATUS: u8 = 0x36;
pub const CMD_HOLDCTL: u8 = 0x37;
pub const CMD_LOGCTL: u8 = 0x38;
pub const CMD_TOCTOU: u8 = 0x39;
pub const CMD_LOGPOLL: u8 = 0x3A;
pub const CMD_PREFETCH: u8 = 0x3B;
pub const CMD_CHIPPROFILE: u8 = 0x3C;
pub const CMD_MODE: u8 = 0x3D;
pub const CMD_SDCONFIG: u8 = 0x3E;

pub const MODE_NOR: u8 = 0x00;
pub const MODE_SD: u8 = 0x01;
pub const MODE_QUERY: u8 = 0xFF;

pub const MODE_REPLY_NOR: u8 = 0x01;
pub const MODE_REPLY_SD: u8 = 0x02;
pub const MODE_REPLY_REJECT: u8 = 0x03;

pub const fn supports_chip_profile(version: u8) -> bool {
    version >= 9
}

pub const fn supports_sd_card(version: u8) -> bool {
    version >= 10
}

pub const PREFETCH_UNDERRUN: u8 = 0x01;
pub const PREFETCH_THIN: u8 = 0x02;
pub const PREFETCH_VALID: u8 = 0x80;

pub const LOG_POLL_TERMINATOR: u8 = 0xA0;
pub const LOG_POLL_ESCAPE: u8 = 0xA5;

pub const TOCTOU_SET: u8 = 0x01;
pub const TOCTOU_ARM: u8 = 0x02;
pub const TOCTOU_DISARM: u8 = 0x03;
pub const TOCTOU_RESET: u8 = 0x04;
pub const TOCTOU_RESET_ALL: u8 = 0x05;

pub const LOG_CMD: u8 = 0xA1;
pub const LOG_ADDR: u8 = 0xA2;
pub const LOG_END: u8 = 0xA3;
pub const LOG_TRAP: u8 = 0xA4;
pub const LOG_LOST: u8 = 0xA6;
pub const LOG_SD_CMD: u8 = 0xA7;

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(transparent)]
struct BeU16([u8; 2]);

impl BeU16 {
    const fn new(value: u16) -> Self {
        Self(value.to_be_bytes())
    }
}

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(transparent)]
struct BeU24([u8; 3]);

impl BeU24 {
    const MAX: u32 = 0x00ff_ffff;

    const fn new(value: u32) -> Self {
        let bytes = value.to_be_bytes();
        Self([bytes[1], bytes[2], bytes[3]])
    }
}

/// Number of 8-byte bursts in the 24-bit wire burst address space (`2^24` = 128 MiB).
pub const SDRAM_BURSTS: u32 = 0x0100_0000;
/// Maximum SFDP table length accepted by `CMD_CHIPCONFIG`.
pub const MAX_SFDP_LENGTH: u8 = 128;

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(C)]
pub struct RamHeader {
    command: u8,
    address_bursts: BeU24,
    length_bursts: BeU16,
}

impl RamHeader {
    pub fn read(address_bursts: u32, length_bursts: u16) -> Option<Self> {
        Self::new(CMD_READ, address_bursts, length_bursts)
    }

    pub fn write(address_bursts: u32, length_bursts: u16) -> Option<Self> {
        Self::new(CMD_WRITE, address_bursts, length_bursts)
    }

    fn new(command: u8, address_bursts: u32, length_bursts: u16) -> Option<Self> {
        if length_bursts == 0 {
            return None;
        }
        let end = address_bursts.checked_add(u32::from(length_bursts))?;
        (end <= SDRAM_BURSTS).then(|| Self {
            command,
            address_bursts: BeU24::new(address_bursts),
            length_bursts: BeU16::new(length_bursts),
        })
    }
}

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(C)]
pub struct ChipConfigHeader {
    command: u8,
    jedec_id: [u8; 3],
    flags: u8,
    erase_bursts: BeU24,
    sfdp_length: u8,
}

impl ChipConfigHeader {
    pub fn new(jedec_id: [u8; 3], flags: u8, erase_bursts: u32, sfdp_length: u8) -> Option<Self> {
        // The FPGA stores erase_bursts in 24 bits and SFDP in a 128-byte BSRAM.
        (erase_bursts < SDRAM_BURSTS && sfdp_length <= MAX_SFDP_LENGTH).then(|| Self {
            command: CMD_CHIPCONFIG,
            jedec_id,
            flags,
            erase_bursts: BeU24::new(erase_bursts),
            sfdp_length,
        })
    }
}

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(C)]
pub struct ControlRequest {
    command: u8,
    value: u8,
}

impl ControlRequest {
    pub const fn hold(enable: bool) -> Self {
        Self {
            command: CMD_HOLDCTL,
            value: enable as u8,
        }
    }

    pub const fn log(enable: bool) -> Self {
        Self {
            command: CMD_LOGCTL,
            value: enable as u8,
        }
    }

    pub const fn toctou_reset_all() -> Self {
        Self {
            command: CMD_TOCTOU,
            value: TOCTOU_RESET_ALL,
        }
    }

    pub const fn mode(value: u8) -> Self {
        Self {
            command: CMD_MODE,
            value,
        }
    }
}

/// Maximum SD sector count backed by 128 MiB RAM (262,144 x 512 B).
pub const MAX_SD_SECTORS: u32 = 262_144;
/// CSD v2.0 capacity granularity in 512-byte sectors (512 KiB).
pub const SD_SECTOR_GRANULARITY: u32 = 1024;

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(C)]
pub struct SdConfigRequest {
    command: u8,
    sectors: BeU24,
    flags: u8,
}

impl SdConfigRequest {
    pub fn new(sectors: u32, readonly: bool, hs_enable: bool, fall_launch: bool) -> Option<Self> {
        let valid_sectors = sectors == 0
            || ((SD_SECTOR_GRANULARITY..=MAX_SD_SECTORS).contains(&sectors)
                && sectors.is_multiple_of(SD_SECTOR_GRANULARITY));
        valid_sectors.then(|| Self {
            command: CMD_SDCONFIG,
            sectors: BeU24::new(sectors),
            flags: (readonly as u8) | ((hs_enable as u8) << 1) | ((fall_launch as u8) << 2),
        })
    }
}

/// Outcome of a `CMD_PREFETCH` read. The FPGA clears both flags when it
/// answers, so a fault is reported to exactly one reader.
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
    /// Decode the fault bits after the device has validated the reply marker.
    pub fn from_reply(reply: u8) -> Self {
        Self {
            underrun: reply & PREFETCH_UNDERRUN != 0,
            thin: reply & PREFETCH_THIN != 0,
        }
    }

    /// Whether either flag was set.
    pub const fn any(&self) -> bool {
        self.underrun || self.thin
    }
}

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(C)]
pub struct ToctouIndexRequest {
    command: u8,
    subcommand: u8,
    index: u8,
}

impl ToctouIndexRequest {
    pub const fn arm(index: u8) -> Option<Self> {
        Self::new(TOCTOU_ARM, index)
    }

    pub const fn disarm(index: u8) -> Option<Self> {
        Self::new(TOCTOU_DISARM, index)
    }

    pub const fn reset(index: u8) -> Option<Self> {
        Self::new(TOCTOU_RESET, index)
    }

    const fn new(subcommand: u8, index: u8) -> Option<Self> {
        if index > 3 {
            return None;
        }
        Some(Self {
            command: CMD_TOCTOU,
            subcommand,
            index,
        })
    }
}

#[derive(Clone, Copy, Debug, Eq, Immutable, IntoBytes, PartialEq)]
#[repr(C)]
pub struct ToctouSetRequest {
    command: u8,
    subcommand: u8,
    index: u8,
    start: BeU24,
    mask: BeU24,
    replace: BeU24,
}

impl ToctouSetRequest {
    pub fn new(index: u8, start: u32, mask: u32, replace: u32) -> Option<Self> {
        (index <= 3 && start <= BeU24::MAX && mask <= BeU24::MAX && replace <= BeU24::MAX).then(
            || Self {
                command: CMD_TOCTOU,
                subcommand: TOCTOU_SET,
                index,
                start: BeU24::new(start),
                mask: BeU24::new(mask),
                replace: BeU24::new(replace),
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_struct_sizes_have_no_padding() {
        assert_eq!(size_of::<RamHeader>(), 6);
        assert_eq!(size_of::<ChipConfigHeader>(), 9);
        assert_eq!(size_of::<ControlRequest>(), 2);
        assert_eq!(size_of::<ToctouIndexRequest>(), 3);
        assert_eq!(size_of::<ToctouSetRequest>(), 12);
    }

    #[test]
    fn ram_headers_match_the_existing_wire_format() {
        assert_eq!(
            RamHeader::read(0x12_3456, 0x789a).unwrap().as_bytes(),
            &[CMD_READ, 0x12, 0x34, 0x56, 0x78, 0x9a]
        );
        assert_eq!(
            RamHeader::write(0x00_00ff, 0xffff).unwrap().as_bytes(),
            &[CMD_WRITE, 0x00, 0x00, 0xff, 0xff, 0xff]
        );
        // Last valid burst and maximal range ending at the 128 MiB boundary.
        assert!(RamHeader::read(SDRAM_BURSTS - 1, 1).is_some());
        assert!(RamHeader::write(SDRAM_BURSTS - u32::from(u16::MAX), u16::MAX).is_some());
        // Zero length, out-of-range start, and end wrapping past 24-bit burst space.
        assert!(RamHeader::read(0, 0).is_none());
        assert!(RamHeader::write(0, 0).is_none());
        assert!(RamHeader::read(SDRAM_BURSTS, 1).is_none());
        assert!(RamHeader::write(SDRAM_BURSTS - 1, 2).is_none());
        assert!(RamHeader::read(SDRAM_BURSTS - u32::from(u16::MAX) + 1, u16::MAX).is_none());
        assert!(RamHeader::read(0x0100_0000, 1).is_none());
    }

    #[test]
    fn chip_config_header_matches_the_existing_wire_format() {
        let header = ChipConfigHeader::new([0xef, 0x40, 0x18], 1, 0x12_3456, 128).unwrap();
        assert_eq!(
            header.as_bytes(),
            &[CMD_CHIPCONFIG, 0xef, 0x40, 0x18, 1, 0x12, 0x34, 0x56, 128]
        );
        assert!(ChipConfigHeader::new([0; 3], 0, SDRAM_BURSTS - 1, MAX_SFDP_LENGTH).is_some());
        assert!(ChipConfigHeader::new([0; 3], 0, SDRAM_BURSTS, 0).is_none());
        assert!(ChipConfigHeader::new([0; 3], 0, 0, MAX_SFDP_LENGTH + 1).is_none());
    }

    #[test]
    fn capacity_mask_requires_a_representable_power_of_two() {
        assert_eq!(capacity_erase_bursts(8), Some(0));
        assert_eq!(capacity_erase_bursts(16 * 1024 * 1024), Some(0x1f_ffff));
        assert_eq!(capacity_erase_bursts(64 * 1024 * 1024), Some(0x7f_ffff));
        assert_eq!(capacity_erase_bursts(128 * 1024 * 1024), Some(0xff_ffff));
        assert_eq!(capacity_erase_bursts(256 * 1024 * 1024), None);
        assert_eq!(capacity_erase_bursts(0), None);
        assert_eq!(capacity_erase_bursts(4), None);
        assert_eq!(capacity_erase_bursts(12), None);
    }

    #[test]
    fn protocol_capabilities_are_explicit() {
        assert!(!is_supported_protocol_version(2));
        assert!(is_supported_protocol_version(3));
        assert!(is_supported_protocol_version(PROTOCOL_VERSION));
        assert!(!is_supported_protocol_version(PROTOCOL_VERSION + 1));
        assert!(!supports_emulation_control(3));
        assert!(supports_emulation_control(4));
        assert!(!supports_hold_control(3));
        assert!(supports_hold_control(4));
        assert!(!supports_activity_log(4));
        assert!(supports_activity_log(5));
        assert!(!supports_toctou(4));
        assert!(supports_toctou(5));
        assert!(!supports_prefetch_diagnostics(5));
        assert!(supports_prefetch_diagnostics(6));
        assert!(!supports_chip_profile(7));
        assert!(!supports_chip_profile(8));
        assert!(supports_chip_profile(9));
    }

    #[test]
    fn prefetch_replies_decode_to_the_documented_bits() {
        assert_eq!(
            PrefetchFaults::from_reply(PREFETCH_VALID),
            PrefetchFaults::default()
        );
        assert!(!PrefetchFaults::from_reply(PREFETCH_VALID).any());
        assert!(PrefetchFaults::from_reply(PREFETCH_VALID | PREFETCH_UNDERRUN).underrun);
        assert!(!PrefetchFaults::from_reply(PREFETCH_VALID | PREFETCH_UNDERRUN).thin);
        assert!(!PrefetchFaults::from_reply(PREFETCH_VALID | PREFETCH_THIN).underrun);
        assert!(PrefetchFaults::from_reply(PREFETCH_VALID | PREFETCH_THIN).thin);
        let both = PrefetchFaults::from_reply(PREFETCH_VALID | PREFETCH_UNDERRUN | PREFETCH_THIN);
        assert!(both.underrun && both.thin && both.any());
    }

    #[test]
    fn control_requests_match_the_existing_wire_format() {
        assert_eq!(ControlRequest::hold(true).as_bytes(), &[CMD_HOLDCTL, 1]);
        assert_eq!(ControlRequest::log(false).as_bytes(), &[CMD_LOGCTL, 0]);
        assert_eq!(
            ControlRequest::toctou_reset_all().as_bytes(),
            &[CMD_TOCTOU, TOCTOU_RESET_ALL]
        );
        assert_eq!(
            ToctouIndexRequest::arm(1).unwrap().as_bytes(),
            &[CMD_TOCTOU, TOCTOU_ARM, 1]
        );
        assert!(ToctouIndexRequest::arm(5).is_none());
    }

    #[test]
    fn toctou_set_request_matches_the_existing_wire_format() {
        let request = ToctouSetRequest::new(1, 0x12_3456, 0xff_f000, 0xab_cdef).unwrap();
        assert_eq!(
            request.as_bytes(),
            &[
                CMD_TOCTOU, 0x01, 0x01, 0x12, 0x34, 0x56, 0xff, 0xf0, 0x00, 0xab, 0xcd, 0xef,
            ]
        );
        assert!(ToctouSetRequest::new(0, 0x0100_0000, 0, 0).is_none());
        assert!(ToctouSetRequest::new(4, 0, 0, 0).is_none());
    }
}
