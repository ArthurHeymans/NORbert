//! Chip configuration shared by the bridge tests.

use norbert_rflasher_integration::{RtlMaster, hex};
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
    assert!((128..=64 * 1024 * 1024).contains(&chip.total_size));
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

pub fn configured(name: &str) -> SpiFlashDevice<RtlMaster> {
    let chip = chip(name);
    let independent = profile(&chip);
    // Optional end-to-end path: compare independent geometry/framing, then
    // actually configure RTL with the production builder's packet.
    let p = if let Ok(dir) = std::env::var("NORBERT_PROFILE_FIXTURES") {
        let actual: [u8; 128] = std::fs::read(format!("{dir}/{name}.bin"))
            .expect("format2 host-generated profile fixture")
            .try_into()
            .expect("128-byte profile");
        for i in [0, 1, 2, 7, 24, 27, 28].into_iter().chain(32..128) {
            assert_eq!(actual[i], independent[i], "host fixture {name} byte {i}");
        }
        assert_eq!(actual[11] & 0x58, independent[11], "program/ID framing");
        assert_eq!(&actual[16..24], &UID, "requested production UID");
        actual
    } else {
        independent
    };
    configured_profile(chip, &p)
}

pub fn configured_profile(chip: FlashChip, p: &[u8; 128]) -> SpiFlashDevice<RtlMaster> {
    let mut master = RtlMaster::new();
    assert_eq!(master.host(&[0x30]), [10]);
    assert_eq!(master.host(&[0x35]), [1]);
    let bursts = chip.total_size / 8 - 1;
    assert_eq!(
        master.host(&[
            0x33,
            chip.jedec_manufacturer,
            (chip.jedec_device >> 8) as u8,
            chip.jedec_device as u8,
            0,
            (bursts >> 16) as u8,
            (bursts >> 8) as u8,
            bursts as u8,
            0,
        ]),
        [1]
    );
    let mut config = vec![0x3c];
    config.extend(p);
    assert_eq!(master.host(&config), [1], "CHIPPROFILE {}", hex(p));
    assert_eq!(master.host(&[0x34]), [1]);
    assert_eq!(
        master.raw(&[0x9f], 3),
        [
            chip.jedec_manufacturer,
            (chip.jedec_device >> 8) as u8,
            chip.jedec_device as u8
        ]
    );
    assert_eq!(
        master.raw(&[0x05], 1)[0] & (p[2] | p[7] | 0x83),
        0,
        "initially idle and unprotected (informational WP# may be set)"
    );
    SpiFlashDevice::new(master, FlashContext::new(chip))
}
