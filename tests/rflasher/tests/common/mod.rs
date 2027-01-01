//! Chip configuration shared by the bridge tests.

use norbert_rflasher_integration::*;
use rflasher_chips::{ChipDatabase, Features, FlashChip, Unlock, WriteGranularity};
use rflasher_core::chip::ChipIdentity;
use rflasher_core::flash::{FlashContext, SpiFlashDevice};

pub const UID: [u8; 8] = [0x4e, 0x4f, 0x52, 0x62, 0x65, 0x72, 0x74, 0x38];

pub fn chip(name: &str) -> FlashChip {
    ChipDatabase::new()
        .iter()
        .find(|c| c.name == name)
        .expect("pinned catalog entry")
        .clone()
}

// Independent wire encoder, not a protection-policy whitelist. Only transaction
// framing and exact catalog geometry matter; every profile starts unprotected.
pub fn profile(chip: &FlashChip) -> [u8; 128] {
    assert!(chip.total_size.is_power_of_two());
    assert!((256..=128 * 1024 * 1024).contains(&chip.total_size));
    assert!(chip.page_size.is_power_of_two() && chip.page_size <= 256);
    let mut p = [0; 128];
    p[0] = 2;
    p[1] = match chip.unlock {
        Unlock::At2x => 2,
        Unlock::Sst26_6 => 3,
        Unlock::Sst26_10 => 4,
        Unlock::Sst26_18 => 5,
        _ => 0,
    };
    p[2] = if chip.features.contains(Features::WP_WINBOND)
        || chip.features.contains(Features::AAI_WORD)
        || (chip.jedec_manufacturer == 0xef && chip.total_size == 8 * 1024 * 1024)
    {
        0x1c
    } else {
        chip.unlock.status_masks().map_or(0, |m| m.0)
    };
    p[3] = 0xff;
    p[4] = 0xff;
    p[7] = chip.unlock.error_mask();
    // On SR1-QE chips, bit6 is configuration rather than a protection/error
    // indication. Preserve it just like the production framing hints do.
    if chip.features.contains(Features::QUAD_IO) && !chip.features.contains(Features::QE_SR2) {
        p[2] &= !0x40;
        p[7] &= !0x40;
    }
    p[11] = if chip.features.contains(Features::AAI_WORD) {
        8
    } else {
        0
    } | if chip.write_granularity == WriteGranularity::Byte {
        16
    } else {
        0
    } | if chip
        .ids
        .iter()
        .any(|id| matches!(id, ChipIdentity::At25f { .. }))
    {
        64
    } else {
        0
    };
    p[16..24].copy_from_slice(&UID);
    p[28] = chip.page_size.trailing_zeros() as u8;
    let mut descriptor = 0;
    let mut opcodes = std::collections::HashSet::new();
    for erase in chip.erase_blocks() {
        assert_eq!(
            erase
                .regions
                .iter()
                .map(|r| u64::from(r.size) * u64::from(r.count))
                .sum::<u64>(),
            u64::from(chip.total_size),
            "complete geometry for {:02x}",
            erase.opcode
        );
        if erase.is_chip_erase() {
            p[24] |= match erase.opcode {
                0xc7 => 1,
                0x60 => 2,
                0x62 => 4,
                _ => panic!("unrepresentable chip erase"),
            };
        } else {
            assert!(descriptor < 4, "no geometry truncation");
            assert!((1..=5).contains(&erase.regions.len()));
            assert!(opcodes.insert(erase.opcode), "duplicate erase opcode");
            if let Some(native) = erase.opcode_4b {
                assert!(opcodes.insert(native), "duplicate native erase opcode");
            }
            let offset = 32 + 24 * descriptor;
            p[offset] = erase.opcode;
            p[offset + 1] = erase.opcode_4b.unwrap_or(0);
            p[offset + 2] = erase.regions.len() as u8;
            let mut start = 0u64;
            for (i, region) in erase.regions.iter().enumerate() {
                assert!(region.size.is_power_of_two() && region.size >= 256);
                assert!((1..=0xff_ffff).contains(&region.count));
                assert_eq!(start % u64::from(region.size), 0, "aligned region");
                p[offset + 4 + i * 4] = region.size.trailing_zeros() as u8;
                p[offset + 5 + i * 4..offset + 8 + i * 4]
                    .copy_from_slice(&region.count.to_le_bytes()[..3]);
                start += u64::from(region.size) * u64::from(region.count);
            }
            descriptor += 1;
        }
    }
    p
}

/// A chip as the host tool configures it. The tool's own test keeps
/// `nor_configs.txt` equal to what it compiles; here it must also agree with
/// the independent encoder.
pub fn configured(name: &str) -> SpiFlashDevice<RtlMaster> {
    let chip = chip(name);
    let actual: Vec<u64> = include_str!("../../nor_configs.txt")
        .lines()
        .find_map(|line| line.strip_prefix(name)?.strip_prefix(' '))
        .expect("host-compiled configuration")
        .split(' ')
        .map(|word| u64::from_str_radix(word, 16).unwrap())
        .collect();
    let expected = config_words(&chip, &profile(&chip), &[]);
    assert_eq!(actual.len(), expected.len());
    let hints = TABLES + 1..TABLES + 5;
    for (i, (actual, expected)) in actual.iter().zip(&expected).enumerate() {
        if i == TABLES {
            // 4-byte capability is the tool's choice.
            assert_eq!(actual & !(1 << 24), *expected, "{name} identity");
        } else if !hints.contains(&i) {
            assert_eq!(actual, expected, "{name} word {i}");
        }
    }
    let bytes = |words: &[u64]| -> Vec<u8> { words.iter().flat_map(|w| w.to_le_bytes()).collect() };
    let (a, e) = (bytes(&actual[hints.clone()]), bytes(&expected[hints]));
    for i in [0, 1, 2, 7, 27, 28].into_iter().chain(16..24) {
        assert_eq!(a[i], e[i], "{name} hint {i}");
    }
    // The tool pins another catalog revision, which may list fewer opcodes.
    assert!(a[24] & !e[24] == 0, "{name} chip erase");
    assert_eq!(a[11] & 0x58, e[11], "{name} program/ID framing");
    configured_words(chip, &actual, a[2] | a[7])
}

/// Words from `REG_ERASE`, before those from `REG_NOR_CHIP`.
const TABLES: usize = 48;

/// Compile a profile to register words, independently of the host tool.
fn config_words(chip: &FlashChip, p: &[u8; 128], sfdp: &[u8]) -> Vec<u64> {
    let mut tables = [u64::MAX; TABLES];
    tables[..32].fill(0);
    let mut ops = 0;
    let mut commit = 1 << 12;
    for d in 0..4 {
        let descriptor = &p[32 + 24 * d..][..24];
        ops |= (u64::from(descriptor[0]) | u64::from(descriptor[1]) << 8) << (16 * d);
        commit |= u64::from(descriptor[2]) << (3 * d);
        let mut end = 0;
        for r in 0..usize::from(descriptor[2]) {
            let record = &descriptor[4 + 4 * r..][..4];
            let size = 1u64 << record[0];
            let count = u32::from_le_bytes([record[1], record[2], record[3], 0]);
            end += size * u64::from(count);
            tables[8 * d + r] = end << 24 | (size / 8 - 1);
        }
    }
    let mut table = [0xff; 128];
    table[..sfdp.len()].copy_from_slice(sfdp);
    let words = |bytes: &[u8]| -> Vec<u64> {
        bytes
            .as_chunks()
            .0
            .iter()
            .map(|word| u64::from_le_bytes(*word))
            .collect()
    };
    tables[32..].copy_from_slice(&words(&table));
    let [high, low] = chip.jedec_device.to_be_bytes();
    let id = u32::from_le_bytes([chip.jedec_manufacturer, high, low, 0]);
    let mut config = tables.to_vec();
    config.push(u64::from(id) | u64::from(chip.total_size / 8 - 1) << 32);
    config.extend(words(&p[..32]));
    config.extend([ops, commit]);
    config
}

/// Load a chip the way a host does: tables first, then the registers whose
/// last word commits them.
fn load_words(master: &mut RtlMaster, config: &[u64]) {
    let (tables, registers) = config.split_at(TABLES);
    assert!(master.bus_write(REG_BASE + REG_ERASE, tables));
    assert!(master.bus_write(REG_BASE + REG_NOR_CHIP, registers));
}

pub fn load_config(master: &mut RtlMaster, chip: &FlashChip, p: &[u8; 128], sfdp: &[u8]) {
    load_words(master, &config_words(chip, p, sfdp));
}

pub fn configured_profile(chip: FlashChip, p: &[u8; 128]) -> SpiFlashDevice<RtlMaster> {
    let config = config_words(&chip, p, &[]);
    configured_words(chip, &config, p[2] | p[7])
}

fn configured_words(chip: FlashChip, config: &[u64], protection: u8) -> SpiFlashDevice<RtlMaster> {
    let mut master = RtlMaster::new();
    assert_eq!(master.register(REG_ID), 0x4e4f_5262_0040_000b);
    master.stop();
    load_words(&mut master, config);
    assert!(master.start());
    assert_eq!(
        master.raw(&[0x9f], 3),
        [
            chip.jedec_manufacturer,
            (chip.jedec_device >> 8) as u8,
            chip.jedec_device as u8
        ]
    );
    assert_eq!(
        master.raw(&[0x05], 1)[0] & (protection | 0x83),
        0,
        "initially idle and unprotected (informational WP# may be set)"
    );
    SpiFlashDevice::new(master, FlashContext::new(chip))
}
