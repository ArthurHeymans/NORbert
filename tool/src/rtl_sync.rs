//! Checks that the host tool agrees with the constants in the RTL headers.
//!
//! `src/host_protocol.vh` and `src/spi_flash_cmds.vh` are the single source
//! for the wire protocol and the emulated SPI commands; these tests fail when
//! `protocol.rs`, `spi_log.rs` or the generated SFDP table drift from them.

use crate::chip::{ChipDatabase, find_chip_by_name};
use crate::protocol::*;
use crate::sfdp::generate_sfdp;
use crate::spi_log::{is_read_opcode, opcode_name};
use std::collections::BTreeMap;

const HOST_PROTOCOL_VH: &str = include_str!("../../src/host_protocol.vh");
const SPI_FLASH_CMDS_VH: &str = include_str!("../../src/spi_flash_cmds.vh");

/// Parse `NAME = value` localparams (sized hex like `8'hA0` or decimal).
fn localparams(source: &str) -> BTreeMap<String, u32> {
    let code: String = source
        .lines()
        .map(|line| line.split("//").next().unwrap_or_default())
        .collect::<Vec<_>>()
        .join("\n");
    code.split([',', ';'])
        .filter_map(|item| {
            let (lhs, rhs) = item.split_once('=')?;
            let name = lhs.split_whitespace().last()?.to_owned();
            let value = rhs.trim();
            let value = match value.split_once('\'') {
                Some((_, based)) => match based.split_at(1) {
                    ("h", digits) => u32::from_str_radix(digits, 16).ok()?,
                    ("d", digits) => digits.parse().ok()?,
                    _ => return None,
                },
                None => value.parse().ok()?,
            };
            Some((name, value))
        })
        .collect()
}

fn spi_opcodes() -> BTreeMap<String, u8> {
    localparams(SPI_FLASH_CMDS_VH)
        .into_iter()
        .filter(|(name, _)| name.starts_with("CMD_"))
        .map(|(name, value)| (name, value as u8))
        .collect()
}

#[test]
fn host_protocol_matches_rtl() {
    let expected: BTreeMap<&str, u32> = [
        ("VERSION", PROTOCOL_VERSION.into()),
        ("BUS_READ", BUS_READ.into()),
        ("BUS_WRITE", BUS_WRITE.into()),
        ("BUS_STATUS", BUS_STATUS.into()),
        ("REG_BASE", REG_BASE),
        ("REG_ID", REG_ID.into()),
        ("REG_STATUS", REG_STATUS.into()),
        ("REG_RUN", REG_RUN.into()),
        ("REG_HOLD", REG_HOLD.into()),
        ("REG_LOG_ENABLE", REG_LOG_ENABLE.into()),
        ("REG_FAULTS", REG_FAULTS.into()),
        ("REG_MODE", REG_MODE.into()),
        ("REG_SD_CONFIG", REG_SD_CONFIG.into()),
        ("REG_TRAP_CTL", REG_TRAP_CTL.into()),
        // The tool writes the NOR registers as two consecutive blocks.
        ("REG_NOR_CHIP", REG_NOR_CHIP.into()),
        ("REG_NOR_HINTS", u32::from(REG_NOR_CHIP) + 1),
        ("REG_NOR_OPS", u32::from(REG_NOR_CHIP) + 5),
        ("REG_NOR_COMMIT", u32::from(REG_NOR_CHIP) + 6),
        ("REG_TRAPS", REG_TRAPS.into()),
        ("REG_CARD", REG_CARD.into()),
        ("CARD_PLAY", CardRequest::Play.to_register() as u32),
        ("CARD_SAVE", CardRequest::Save(0).to_register() as u32),
        ("CARD_NONE", CardState::None.to_register()),
        ("CARD_IDLE", CardState::Idle.to_register()),
        ("CARD_BUSY", CardState::Busy { percent: 0 }.to_register()),
        ("CARD_DONE", CardState::Done.to_register()),
        ("CARD_FAILED", CardState::Failed(0).to_register()),
        ("CARD_ERROR_NO_CARD", CardError::NoCard as u32),
        ("CARD_ERROR_NO_FILE", CardError::NoFile as u32),
        ("CARD_ERROR_ACCESS", CardError::Access as u32),
        ("CARD_ERROR_BAD_FILE", CardError::BadFile as u32),
        ("CARD_ERROR_REFUSED", CardError::Refused as u32),
        ("CARD_ERROR_TAKEN", CardError::Taken as u32),
        ("CARD_ERROR_NOT_READY", CardError::NotReady as u32),
        ("REG_ERASE", REG_ERASE.into()),
        ("REG_SFDP", u32::from(REG_ERASE) + 32),
        ("REG_LOG", REG_LOG.into()),
        ("ID_MAGIC", ID_MAGIC),
        ("STATUS_RUNNING", STATUS_RUNNING.trailing_zeros()),
        ("STATUS_BUSY", STATUS_BUSY.trailing_zeros()),
        ("STATUS_CONFIGURED", 2), // Not used by the tool
        ("STATUS_MODE_SD", STATUS_MODE_SD.trailing_zeros()),
        ("FAULT_UNDERRUN", 0),
        ("FAULT_THIN", 1),
        ("LOG_CMD", LOG_CMD.into()),
        ("LOG_ADDR", LOG_ADDR.into()),
        ("LOG_END", LOG_END.into()),
        ("LOG_TRAP", LOG_TRAP.into()),
        ("LOG_SD_CMD", LOG_SD_CMD.into()),
        ("LOG_SD_ARG", LOG_SD_ARG.into()),
        ("LOG_LOST", LOG_LOST.into()),
    ]
    .into_iter()
    .collect();
    let rtl = localparams(HOST_PROTOCOL_VH);

    assert_eq!(
        rtl.keys().map(String::as_str).collect::<Vec<_>>(),
        expected.keys().copied().collect::<Vec<_>>(),
        "host_protocol.vh and protocol.rs define different constants"
    );
    for (name, value) in expected {
        assert_eq!(rtl[name], value, "{name}");
    }
}

#[test]
fn every_spi_opcode_has_a_log_name() {
    let rtl: Vec<u8> = spi_opcodes().into_values().collect();
    let named: Vec<u8> = (0..=u8::MAX)
        .filter(|&opcode| opcode_name(opcode) != "UNKNOWN")
        .collect();
    let mut rtl_sorted = rtl.clone();
    rtl_sorted.sort_unstable();
    assert_eq!(
        named, rtl_sorted,
        "spi_log names differ from spi_flash_cmds.vh"
    );
}

#[test]
fn array_read_opcodes_match_rtl() {
    for (name, opcode) in spi_opcodes() {
        let array_read = name.contains("READ") && !name.contains("STATUS") && !name.contains("ID");
        assert_eq!(is_read_opcode(opcode), array_read, "{name}");
    }
}

#[test]
fn sfdp_wait_states_match_rtl() {
    let rtl = localparams(SPI_FLASH_CMDS_VH);
    let db = ChipDatabase::new();
    let chip = find_chip_by_name(&db, "W25Q128.V").unwrap();
    let table = generate_sfdp(chip).unwrap();
    let dword = |index: usize| {
        let offset = 0x10 + 4 * index;
        u32::from_le_bytes(table[offset..offset + 4].try_into().unwrap())
    };
    // BFPT DWORD 3/4 halves: [4:0] wait states, [7:5] mode clocks, [15:8] opcode
    let fields = |half: u32| (half & 0x1F, (half >> 5) & 0x7, (half >> 8) & 0xFF);
    let (dw3, dw4) = (dword(2), dword(3));

    assert_eq!(
        fields(dw3),
        (
            rtl["QUAD_IO_DUMMY_CLKS"],
            rtl["QUAD_IO_MODE_CLKS"],
            rtl["CMD_QUADIOREAD"]
        ),
        "1-4-4"
    );
    assert_eq!(
        fields(dw3 >> 16),
        (rtl["FAST_READ_DUMMY_CLKS"], 0, rtl["CMD_QUADREAD"]),
        "1-1-4"
    );
    assert_eq!(
        fields(dw4),
        (rtl["FAST_READ_DUMMY_CLKS"], 0, rtl["CMD_DUALREAD"]),
        "1-1-2"
    );
    assert_eq!(
        fields(dw4 >> 16),
        (0, rtl["DUAL_IO_MODE_CLKS"], rtl["CMD_DUALIOREAD"]),
        "1-2-2"
    );
}

#[test]
fn localparams_parses_lists_and_comments() {
    let params =
        localparams("localparam\n  A = 8'hA0, // x = 1\n  B = 8'd7;\nlocalparam [7:0] C = 12;\n");
    assert_eq!(
        params.into_iter().collect::<Vec<_>>(),
        [("A".into(), 0xA0), ("B".into(), 7), ("C".into(), 12)]
    );
}
