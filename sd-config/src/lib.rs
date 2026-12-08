#![no_std]

use zerocopy::little_endian::{U16, U32};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// Magic header for NORbert SD defaults config (`NORBERT.CFG`).
pub const SD_CFG_MAGIC: [u8; 8] = *b"NORBSD01";

/// Current binary format version.
pub const SD_CFG_VERSION: u16 = 1;

/// Default FAT32 8.3 config filename.
pub const DEFAULT_CONFIG_FILENAME: &str = "NORBERT.CFG";

/// Default FAT32 8.3 image filename.
pub const DEFAULT_IMAGE_FILENAME: &str = "IMAGE.BIN";

/// Exact on-disk size of `SdDefaultsConfig` (one 512-byte SD sector).
pub const SD_CFG_SIZE: usize = 512;

/// Maximum addressable DDR3 size on Tang Primer 20K (128 MiB = 2^24 * 8-byte bursts).
pub const MAX_DDR_SIZE: u32 = 128 * 1024 * 1024;

/// Maximum `chip_erase_bursts` field encoded in Protocol 9 `CMD_CHIPCONFIG` (24-bit mask for 128 MiB).
pub const MAX_CHIP_ERASE_BURSTS: u32 = (MAX_DDR_SIZE / 8) - 1;

/// Start SPI emulation (`CMD_START`) automatically after loading defaults.
pub const SD_FLAG_AUTOSTART: u16 = 1 << 0;
/// Apply `CMD_CHIPCONFIG` (JEDEC ID, 4-byte flag, erase bursts, SFDP).
pub const SD_FLAG_HAS_CHIPCONFIG: u16 = 1 << 1;
/// Apply `CMD_CHIPPROFILE` (128-byte compatibility profile).
pub const SD_FLAG_HAS_CHIPPROFILE: u16 = 1 << 2;
/// Assert `#HOLD` (`CMD_HOLDCTL(1)`) after loading defaults.
pub const SD_FLAG_HOLD: u16 = 1 << 3;
/// Load `image_filename` from SD into DDR3 at `image_offset`.
pub const SD_FLAG_HAS_IMAGE: u16 = 1 << 4;
/// Fill `[0..chip_size)` outside `[image_offset..image_offset+image_size)` with `fill_byte`.
pub const SD_FLAG_FILL_REST: u16 = 1 << 5;
/// Enable SPI bus logger (`CMD_LOGCTL(1)`).
pub const SD_FLAG_LOG_ENABLE: u16 = 1 << 6;

/// 512-byte self-describing NORbert SD card defaults record (`NORBERT.CFG`).
///
/// Designed for zero-copy serialization directly into/out of a single 512-byte
/// SD sector in both `no_std` RV32IM firmware and host/Wasm tools.
#[derive(Clone, Copy, Debug, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
pub struct SdDefaultsConfig {
    /// Must be `SD_CFG_MAGIC` (`"NORBSD01"`).
    pub magic: [u8; 8],
    /// Must be `SD_CFG_VERSION` (`1`).
    pub version: U16,
    /// Bitmask of `SD_FLAG_*`.
    pub flags: U16,
    /// Byte offset in DDR3/flash where the image lives (must be 8-byte aligned).
    pub image_offset: U32,
    /// Byte length of the image to load/save (0 = infer from file size on load).
    pub image_size: U32,
    /// Total emulated flash chip capacity in bytes (used for `SD_FLAG_FILL_REST`).
    pub chip_size: U32,
    /// JEDEC ID bytes `[manufacturer, memory_type, capacity]`.
    pub jedec_id: [u8; 3],
    /// Non-zero for 4-byte addressing default (`CMD_CHIPCONFIG`).
    pub addr_4byte: u8,
    /// 23-bit chip-erase burst count (`CMD_CHIPCONFIG`).
    pub chip_erase_bursts: U32,
    /// Number of valid bytes in `sfdp` (`0..=128`).
    pub sfdp_len: u8,
    /// Fill byte for regions outside the image when `SD_FLAG_FILL_REST` is set (default `0xFF`).
    pub fill_byte: u8,
    /// Reserved alignment padding (must be 0).
    pub _pad0: [u8; 2],
    /// Null-terminated ASCII FAT 8.3 filename of the raw flash image (e.g. `"IMAGE.BIN"`).
    pub image_filename: [u8; 32],
    /// Null-terminated ASCII chip display name (e.g. `"W25Q128JV"`).
    pub chip_name: [u8; 32],
    /// Raw SFDP table bytes (`CMD_CHIPCONFIG`).
    pub sfdp: [u8; 128],
    /// Raw 128-byte `ChipProfile` packet (`CMD_CHIPPROFILE`).
    pub profile: [u8; 128],
    /// Reserved for future extensions (zero-filled).
    pub _reserved: [u8; 152],
    /// IEEE 802.3 CRC32 over bytes `0..508`.
    pub crc32: U32,
}

const _: () = assert!(core::mem::size_of::<SdDefaultsConfig>() == SD_CFG_SIZE);

/// Validation error for `SdDefaultsConfig`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigError {
    BadSize,
    BadMagic,
    UnsupportedVersion(u16),
    BadCrc { expected: u32, actual: u32 },
    UnalignedOffset,
    BadSfdpLen,
    OutOfBounds,
    BadEraseBursts,
    BadFilename,
    BadChipName,
}

impl Default for SdDefaultsConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl SdDefaultsConfig {
    /// Create a fresh config with valid magic/version, `0xFF` fill byte, and `"IMAGE.BIN"`.
    pub const fn new() -> Self {
        let mut cfg = Self {
            magic: SD_CFG_MAGIC,
            version: U16::new(SD_CFG_VERSION),
            flags: U16::new(0),
            image_offset: U32::new(0),
            image_size: U32::new(0),
            chip_size: U32::new(0),
            jedec_id: [0xEF, 0x40, 0x17],
            addr_4byte: 0,
            chip_erase_bursts: U32::new(0),
            sfdp_len: 0,
            fill_byte: 0xFF,
            _pad0: [0; 2],
            image_filename: [0; 32],
            chip_name: [0; 32],
            sfdp: [0xFF; 128],
            profile: [0; 128],
            _reserved: [0; 152],
            crc32: U32::new(0),
        };
        let def = DEFAULT_IMAGE_FILENAME.as_bytes();
        let mut i = 0;
        while i < def.len() {
            cfg.image_filename[i] = def[i];
            i += 1;
        }
        cfg
    }

    pub fn has_flag(&self, flag: u16) -> bool {
        (self.flags.get() & flag) != 0
    }

    pub fn set_flag(&mut self, flag: u16, enabled: bool) {
        let mut f = self.flags.get();
        if enabled {
            f |= flag;
        } else {
            f &= !flag;
        }
        self.flags = U16::new(f);
    }

    pub fn set_image_filename(&mut self, name: &str) {
        write_cstr(&mut self.image_filename, name);
    }

    pub fn image_filename_str(&self) -> &str {
        let s = read_cstr(&self.image_filename);
        if s.is_empty() {
            DEFAULT_IMAGE_FILENAME
        } else {
            s
        }
    }

    pub fn set_chip_name(&mut self, name: &str) {
        write_cstr(&mut self.chip_name, name);
    }

    pub fn chip_name_str(&self) -> &str {
        read_cstr(&self.chip_name)
    }

    /// Compute IEEE CRC32 over bytes `0..508` and store it in `self.crc32`.
    pub fn finalize_crc(&mut self) {
        self.magic = SD_CFG_MAGIC;
        self.version = U16::new(SD_CFG_VERSION);
        let crc = crc32_ieee(&self.as_bytes()[..508]);
        self.crc32 = U32::new(crc);
    }

    /// Validate magic, version, CRC32, alignment, DDR3 capacity bounds, and safe filenames.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.magic != SD_CFG_MAGIC {
            return Err(ConfigError::BadMagic);
        }
        let ver = self.version.get();
        if ver != SD_CFG_VERSION {
            return Err(ConfigError::UnsupportedVersion(ver));
        }
        let expected = self.crc32.get();
        let actual = crc32_ieee(&self.as_bytes()[..508]);
        if expected != actual {
            return Err(ConfigError::BadCrc { expected, actual });
        }
        let offset = self.image_offset.get();
        let size = self.image_size.get();
        let chip_size = self.chip_size.get();
        if (offset & 7) != 0 {
            return Err(ConfigError::UnalignedOffset);
        }
        if self.sfdp_len > 128 {
            return Err(ConfigError::BadSfdpLen);
        }
        let erase_bursts = self.chip_erase_bursts.get();
        if erase_bursts > MAX_CHIP_ERASE_BURSTS {
            return Err(ConfigError::BadEraseBursts);
        }
        if self.has_flag(SD_FLAG_HAS_CHIPCONFIG)
            && erase_bursts > 0
            && !erase_bursts.wrapping_add(1).is_power_of_two()
        {
            return Err(ConfigError::BadEraseBursts);
        }
        if chip_size > MAX_DDR_SIZE || offset > MAX_DDR_SIZE || size > MAX_DDR_SIZE {
            return Err(ConfigError::OutOfBounds);
        }
        // Account for 8-byte DDR3 burst padding on the last partial burst.
        let padded_size = size.checked_add(7).ok_or(ConfigError::OutOfBounds)? & !7;
        let end = offset
            .checked_add(padded_size)
            .ok_or(ConfigError::OutOfBounds)?;
        if end > MAX_DDR_SIZE {
            return Err(ConfigError::OutOfBounds);
        }
        if self.has_flag(SD_FLAG_HAS_IMAGE) {
            if offset >= MAX_DDR_SIZE {
                return Err(ConfigError::OutOfBounds);
            }
            if chip_size > 0 {
                if offset >= chip_size {
                    return Err(ConfigError::OutOfBounds);
                }
                let exact_end = offset.checked_add(size).ok_or(ConfigError::OutOfBounds)?;
                if exact_end > chip_size {
                    return Err(ConfigError::OutOfBounds);
                }
            }
        }
        // Validate raw image_filename bytes up to NUL before applying default IMAGE.BIN,
        // so invalid UTF-8 never silently falls back to IMAGE.BIN.
        let img_end = self
            .image_filename
            .iter()
            .position(|&b| b == 0)
            .ok_or(ConfigError::BadFilename)?;
        if img_end > 0 {
            let s = core::str::from_utf8(&self.image_filename[..img_end])
                .map_err(|_| ConfigError::BadFilename)?;
            validate_fat83_name(s)?;
        } else if self.has_flag(SD_FLAG_HAS_IMAGE) {
            validate_fat83_name(DEFAULT_IMAGE_FILENAME)?;
        }
        // Validate chip_name is NUL-terminated printable ASCII safe for unescaped JSON.
        validate_safe_ascii(&self.chip_name).map_err(|_| ConfigError::BadChipName)?;
        Ok(())
    }

    /// Zero-copy borrow from a 512-byte buffer, validating header and CRC32.
    pub fn parse(bytes: &[u8]) -> Result<&Self, ConfigError> {
        let cfg = Self::ref_from_bytes(bytes).map_err(|_| ConfigError::BadSize)?;
        cfg.validate()?;
        Ok(cfg)
    }
}

fn write_cstr(dst: &mut [u8], s: &str) {
    dst.fill(0);
    let max = dst.len().saturating_sub(1);
    let bytes = s.as_bytes();
    let n = bytes.len().min(max);
    dst[..n].copy_from_slice(&bytes[..n]);
}

fn read_cstr(src: &[u8]) -> &str {
    let end = src.iter().position(|&b| b == 0).unwrap_or(src.len());
    core::str::from_utf8(&src[..end]).unwrap_or("")
}

fn validate_safe_ascii(src: &[u8]) -> Result<(), ()> {
    let end = src.iter().position(|&b| b == 0).ok_or(())?;
    for &b in &src[..end] {
        if !(0x20..=0x7E).contains(&b) || b == b'"' || b == b'\\' {
            return Err(());
        }
    }
    Ok(())
}

/// Validate a FAT 8.3 filename for an SD image file.
///
/// Rejects path separators, relative components, non-8.3 names, JSON-unsafe
/// characters, and the reserved `NORBERT.CFG` config filename (case-insensitively).
pub fn validate_fat83_name(name: &str) -> Result<(), ConfigError> {
    if name.is_empty() || name.len() > 12 {
        return Err(ConfigError::BadFilename);
    }
    if name.eq_ignore_ascii_case(DEFAULT_CONFIG_FILENAME) {
        return Err(ConfigError::BadFilename);
    }
    let bytes = name.as_bytes();
    let mut dot_pos: Option<usize> = None;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'.' {
            if dot_pos.is_some() {
                return Err(ConfigError::BadFilename);
            }
            dot_pos = Some(i);
            continue;
        }
        let ok = b.is_ascii_alphanumeric()
            || matches!(
                b,
                b'_' | b'-' | b'$' | b'~' | b'!' | b'#' | b'%' | b'&' | b'@' | b'^'
            );
        if !ok {
            return Err(ConfigError::BadFilename);
        }
    }
    let (base_len, ext_len) = match dot_pos {
        Some(d) => (d, bytes.len() - d - 1),
        None => (bytes.len(), 0),
    };
    if base_len == 0 || base_len > 8 || ext_len > 3 {
        return Err(ConfigError::BadFilename);
    }
    if dot_pos.is_some() && ext_len == 0 {
        return Err(ConfigError::BadFilename);
    }
    Ok(())
}

/// Bitwise IEEE 802.3 CRC32 (zero lookup-table RAM overhead for RV32IM).
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_and_crc() {
        let mut cfg = SdDefaultsConfig::new();
        cfg.set_flag(
            SD_FLAG_AUTOSTART | SD_FLAG_HAS_CHIPCONFIG | SD_FLAG_HAS_IMAGE,
            true,
        );
        cfg.image_offset = U32::new(0x0010_0000);
        cfg.image_size = U32::new(0x0020_0000);
        cfg.chip_size = U32::new(0x0100_0000);
        cfg.set_image_filename("COREBOOT.BIN");
        cfg.set_chip_name("W25Q128JV");
        cfg.finalize_crc();

        let bytes = cfg.as_bytes();
        assert_eq!(bytes.len(), 512);

        let parsed = SdDefaultsConfig::parse(bytes).expect("valid config");
        assert_eq!(parsed.image_offset.get(), 0x0010_0000);
        assert_eq!(parsed.image_size.get(), 0x0020_0000);
        assert_eq!(parsed.chip_size.get(), 0x0100_0000);
        assert_eq!(parsed.image_filename_str(), "COREBOOT.BIN");
        assert_eq!(parsed.chip_name_str(), "W25Q128JV");
        assert!(parsed.has_flag(SD_FLAG_AUTOSTART));

        let mut corrupted = [0u8; 512];
        corrupted.copy_from_slice(bytes);
        corrupted[42] ^= 0x01;
        assert!(matches!(
            SdDefaultsConfig::parse(&corrupted),
            Err(ConfigError::BadCrc { .. })
        ));
    }

    #[test]
    fn rejects_out_of_bounds_and_bad_names() {
        let mut cfg = SdDefaultsConfig::new();
        cfg.set_flag(SD_FLAG_HAS_IMAGE, true);
        cfg.image_offset = U32::new(MAX_DDR_SIZE);
        cfg.image_size = U32::new(8);
        cfg.finalize_crc();
        assert_eq!(cfg.validate(), Err(ConfigError::OutOfBounds));

        let mut cfg = SdDefaultsConfig::new();
        cfg.set_flag(SD_FLAG_HAS_IMAGE, true);
        cfg.set_image_filename("norbert.cfg");
        cfg.finalize_crc();
        assert_eq!(cfg.validate(), Err(ConfigError::BadFilename));

        assert_eq!(
            validate_fat83_name("../EVIL.BIN"),
            Err(ConfigError::BadFilename)
        );
        assert_eq!(
            validate_fat83_name("LONGFILENAME.BIN"),
            Err(ConfigError::BadFilename)
        );
        assert_eq!(validate_fat83_name("IMAGE.BIN"), Ok(()));

        let mut cfg = SdDefaultsConfig::new();
        cfg.set_chip_name("W25Q\"BAD");
        cfg.finalize_crc();
        assert_eq!(cfg.validate(), Err(ConfigError::BadChipName));
    }
}
