//! Boot defaults stored on the Tang Primer 20K's TF card.
//!
//! The card holds a FAT volume with two files: the raw flash image and
//! `BOOT.NRB`, a manifest of at most one sector. The manifest says where the
//! image goes in DDR3 and lists the Protocol 9 requests that configure the
//! emulated chip, exactly as the host tool sends them, each with the one-byte
//! reply it expects. At power-on the firmware stops emulation, replays the
//! requests, fills and loads DDR3, and starts emulation if asked to.
//!
//! The firmware never encodes chip configuration itself; it only replays
//! what a host recorded.

use crate::{CMD_CHIPCONFIG, CMD_CHIPPROFILE, CMD_HOLDCTL, CMD_LOGCTL, SDRAM_BURSTS};
use zerocopy::little_endian::{U16, U32};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

/// Manifest file name in the card's root directory.
pub const MANIFEST_FILE: &str = "BOOT.NRB";
/// Image file name the host tool uses unless told otherwise.
pub const DEFAULT_IMAGE_FILE: &str = "IMAGE.BIN";
/// The manifest fits one SD sector and one `CMD_FWCALL` payload.
pub const MAX_MANIFEST_LEN: usize = 512;
/// Bytes of DDR3 behind the emulated flash.
pub const DDR_SIZE: u32 = SDRAM_BURSTS * 8;

const MAGIC: [u8; 4] = *b"NRBT";
const FORMAT: u8 = 1;
const FLAG_START: u8 = 0x01;

#[derive(Clone, Copy, Debug, FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned)]
#[repr(C)]
struct Header {
    magic: [u8; 4],
    format: u8,
    flags: u8,
    fill_byte: u8,
    reserved: u8,
    /// DDR3 byte offset of the image, a multiple of 8.
    image_offset: U32,
    /// Image length in bytes; 0 for none.
    image_size: U32,
    /// DDR3 `[0, fill_size)` outside the image is set to `fill_byte`; 0 for none.
    fill_size: U32,
    /// 8.3 file name of the image, NUL padded.
    image_name: [u8; 12],
    script_len: U16,
    /// IEEE CRC-32 of the header up to here followed by the script.
    crc32: U32,
}

const HEADER_LEN: usize = size_of::<Header>();
const CRC_OFFSET: usize = HEADER_LEN - 4;
/// Room for recorded requests after the header.
pub const MAX_SCRIPT_LEN: usize = MAX_MANIFEST_LEN - HEADER_LEN;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ManifestError {
    TooShort,
    BadMagic,
    UnsupportedFormat(u8),
    BadCrc,
    BadScript,
    /// A recorded request is not a configuration request with a one-byte
    /// reply, or its length does not match its opcode.
    UnsupportedRequest,
    BadImageName,
    /// Offset not 8-byte aligned, or image or fill beyond DDR3.
    OutOfRange,
    /// The script does not fit in one sector.
    TooLong,
}

/// Where the image goes in DDR3.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Image<'a> {
    pub name: &'a str,
    pub offset: u32,
    pub size: u32,
}

/// One recorded Protocol 9 request.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Request<'a> {
    pub bytes: &'a [u8],
    /// The single reply byte that means success.
    pub expect: u8,
}

/// A validated manifest borrowed from a sector buffer.
#[derive(Clone, Copy, Debug)]
pub struct Manifest<'a> {
    header: &'a Header,
    script: &'a [u8],
}

impl<'a> Manifest<'a> {
    /// Validate a manifest. Trailing bytes after the script are ignored, so
    /// a whole sector can be passed in.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, ManifestError> {
        let (header, rest) = Header::ref_from_prefix(bytes).map_err(|_| ManifestError::TooShort)?;
        if header.magic != MAGIC {
            return Err(ManifestError::BadMagic);
        }
        if header.format != FORMAT {
            return Err(ManifestError::UnsupportedFormat(header.format));
        }
        let script = rest
            .get(..usize::from(header.script_len.get()))
            .ok_or(ManifestError::TooShort)?;
        let mut crc = Crc32::new();
        crc.update(&bytes[..CRC_OFFSET]);
        crc.update(script);
        if crc.finish() != header.crc32.get() {
            return Err(ManifestError::BadCrc);
        }
        let manifest = Self { header, script };
        for request in manifest.requests() {
            check_request(request?.bytes)?;
        }
        if header.image_size.get() != 0 && !image_name_valid(&header.image_name) {
            return Err(ManifestError::BadImageName);
        }
        let offset = header.image_offset.get();
        let end = u64::from(offset) + u64::from(header.image_size.get());
        if !offset.is_multiple_of(8)
            || end > u64::from(DDR_SIZE)
            || header.fill_size.get() > DDR_SIZE
            || !header.fill_size.get().is_multiple_of(8)
        {
            return Err(ManifestError::OutOfRange);
        }
        Ok(manifest)
    }

    /// The image to load, if any.
    pub fn image(&self) -> Option<Image<'a>> {
        let size = self.header.image_size.get();
        (size != 0).then(|| Image {
            name: image_name_str(&self.header.image_name),
            offset: self.header.image_offset.get(),
            size,
        })
    }

    /// `(size, byte)`: DDR3 `[0, size)` outside the image gets `byte`.
    pub fn fill(&self) -> Option<(u32, u8)> {
        let size = self.header.fill_size.get();
        (size != 0).then_some((size, self.header.fill_byte))
    }

    /// Start emulation once DDR3 holds the image.
    pub fn start(&self) -> bool {
        self.header.flags & FLAG_START != 0
    }

    /// The recorded requests, in order. `parse` has already checked them.
    pub fn requests(&self) -> Requests<'a> {
        Requests {
            script: self.script,
        }
    }

    /// Length of the manifest itself, header and script.
    pub fn encoded_len(&self) -> usize {
        HEADER_LEN + self.script.len()
    }
}

pub struct Requests<'a> {
    script: &'a [u8],
}

impl<'a> Iterator for Requests<'a> {
    type Item = Result<Request<'a>, ManifestError>;

    fn next(&mut self) -> Option<Self::Item> {
        let (&len, rest) = self.script.split_first()?;
        let Some((&expect, rest)) = rest.split_first() else {
            self.script = &[];
            return Some(Err(ManifestError::BadScript));
        };
        let len = usize::from(len);
        if len == 0 || rest.len() < len {
            self.script = &[];
            return Some(Err(ManifestError::BadScript));
        }
        let (bytes, rest) = rest.split_at(len);
        self.script = rest;
        Some(Ok(Request { bytes, expect }))
    }
}

/// Builds a manifest into a sector-sized buffer.
pub struct ManifestBuilder {
    buf: [u8; MAX_MANIFEST_LEN],
    script_len: usize,
}

impl Default for ManifestBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl ManifestBuilder {
    pub fn new() -> Self {
        let mut builder = Self {
            buf: [0; MAX_MANIFEST_LEN],
            script_len: 0,
        };
        let header = builder.header_mut();
        header.magic = MAGIC;
        header.format = FORMAT;
        header.fill_byte = 0xFF;
        builder
    }

    fn header_mut(&mut self) -> &mut Header {
        Header::mut_from_prefix(&mut self.buf).unwrap().0
    }

    /// Append a request and the reply byte that means it succeeded.
    pub fn request(&mut self, bytes: &[u8], expect: u8) -> Result<&mut Self, ManifestError> {
        if bytes.is_empty() || bytes.len() > usize::from(u8::MAX) {
            return Err(ManifestError::BadScript);
        }
        check_request(bytes)?;
        let start = HEADER_LEN + self.script_len;
        let end = start + 2 + bytes.len();
        if end > MAX_MANIFEST_LEN {
            return Err(ManifestError::TooLong);
        }
        self.buf[start] = bytes.len() as u8;
        self.buf[start + 1] = expect;
        self.buf[start + 2..end].copy_from_slice(bytes);
        self.script_len += 2 + bytes.len();
        Ok(self)
    }

    pub fn image(
        &mut self,
        name: &str,
        offset: u32,
        size: u32,
    ) -> Result<&mut Self, ManifestError> {
        let mut field = [0u8; 12];
        if name.len() > field.len() {
            return Err(ManifestError::BadImageName);
        }
        field[..name.len()].copy_from_slice(name.as_bytes());
        if !image_name_valid(&field) {
            return Err(ManifestError::BadImageName);
        }
        if !offset.is_multiple_of(8) || u64::from(offset) + u64::from(size) > u64::from(DDR_SIZE) {
            return Err(ManifestError::OutOfRange);
        }
        let header = self.header_mut();
        header.image_name = field;
        header.image_offset.set(offset);
        header.image_size.set(size);
        Ok(self)
    }

    pub fn fill(&mut self, size: u32, byte: u8) -> Result<&mut Self, ManifestError> {
        if size > DDR_SIZE || !size.is_multiple_of(8) {
            return Err(ManifestError::OutOfRange);
        }
        let header = self.header_mut();
        header.fill_size.set(size);
        header.fill_byte = byte;
        Ok(self)
    }

    pub fn start(&mut self, start: bool) -> &mut Self {
        let header = self.header_mut();
        header.flags = if start { FLAG_START } else { 0 };
        self
    }

    /// Seal the manifest and return its bytes.
    pub fn finish(&mut self) -> &[u8] {
        let script_len = self.script_len;
        self.header_mut().script_len.set(script_len as u16);
        let len = HEADER_LEN + script_len;
        let mut crc = Crc32::new();
        crc.update(&self.buf[..CRC_OFFSET]);
        crc.update(&self.buf[HEADER_LEN..len]);
        let crc = crc.finish();
        self.header_mut().crc32.set(crc);
        &self.buf[..len]
    }
}

/// Requests the firmware replays: configuration commands that take a fixed
/// payload and answer with a single byte. Anything else could leave the
/// parser mid-command, or reply bytes nobody reads.
fn check_request(bytes: &[u8]) -> Result<(), ManifestError> {
    let expected = match bytes[0] {
        CMD_CHIPCONFIG => 9 + usize::from(bytes.get(8).copied().unwrap_or(0)),
        CMD_CHIPPROFILE => 129,
        CMD_HOLDCTL | CMD_LOGCTL => 2,
        _ => return Err(ManifestError::UnsupportedRequest),
    };
    if bytes.len() == expected {
        Ok(())
    } else {
        Err(ManifestError::UnsupportedRequest)
    }
}

/// A FAT 8.3 name in upper case: 1-8 characters, optionally a dot and 1-3
/// more, from `A-Z 0-9 _ -`, NUL padded to 12 bytes. Not the manifest's own
/// name.
fn image_name_valid(field: &[u8; 12]) -> bool {
    let len = field.iter().position(|&b| b == 0).unwrap_or(field.len());
    if field[len..].iter().any(|&b| b != 0) {
        return false;
    }
    let name = &field[..len];
    let (base, ext) = match name.iter().position(|&b| b == b'.') {
        Some(dot) => (&name[..dot], &name[dot + 1..]),
        None => (name, &[][..]),
    };
    let allowed = |b: &u8| b.is_ascii_uppercase() || b.is_ascii_digit() || matches!(b, b'_' | b'-');
    name != MANIFEST_FILE.as_bytes()
        && (1..=8).contains(&base.len())
        && ext.len() <= 3
        && (ext.is_empty() == !name.contains(&b'.'))
        && base.iter().all(allowed)
        && ext.iter().all(allowed)
}

fn image_name_str(field: &[u8; 12]) -> &str {
    let len = field.iter().position(|&b| b == 0).unwrap_or(field.len());
    // Validated ASCII.
    core::str::from_utf8(&field[..len]).unwrap_or("")
}

/// IEEE 802.3 CRC-32, as used by zip and Ethernet.
pub struct Crc32(u32);

impl Default for Crc32 {
    fn default() -> Self {
        Self::new()
    }
}

impl Crc32 {
    pub const fn new() -> Self {
        Self(0xFFFF_FFFF)
    }

    pub fn update(&mut self, data: &[u8]) {
        for &byte in data {
            self.0 ^= u32::from(byte);
            for _ in 0..8 {
                self.0 = (self.0 >> 1) ^ (0xEDB8_8320 & (self.0 & 1).wrapping_neg());
            }
        }
    }

    pub const fn finish(&self) -> u32 {
        !self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CMD_FWCALL, CMD_STOP, ChipConfigHeader, ControlRequest};

    fn sample() -> ManifestBuilder {
        let mut builder = ManifestBuilder::new();
        let header = ChipConfigHeader::new([0xef, 0x40, 0x18], 0, 0x1f_ffff, 4).unwrap();
        let mut config = [0u8; 13];
        config[..9].copy_from_slice(header.as_bytes());
        config[9..].copy_from_slice(b"SFDP");
        let mut profile = [0u8; 129];
        profile[0] = CMD_CHIPPROFILE;
        builder
            .request(&config, 0x01)
            .unwrap()
            .request(&profile, 0x01)
            .unwrap()
            .request(ControlRequest::hold(true).as_bytes(), 0x01)
            .unwrap()
            .image("IMAGE.BIN", 0x100, 0x1_0000)
            .unwrap()
            .fill(16 << 20, 0xFF)
            .unwrap()
            .start(true);
        builder
    }

    #[test]
    fn manifest_round_trips_with_trailing_sector_bytes() {
        let mut builder = sample();
        let bytes = builder.finish();
        assert_eq!(bytes.len(), HEADER_LEN + (2 + 13) + (2 + 129) + (2 + 2));
        let mut sector = [0xA5u8; 512];
        sector[..bytes.len()].copy_from_slice(bytes);

        let manifest = Manifest::parse(&sector).unwrap();
        assert_eq!(manifest.encoded_len(), bytes.len());
        assert_eq!(
            manifest.image(),
            Some(Image {
                name: "IMAGE.BIN",
                offset: 0x100,
                size: 0x1_0000
            })
        );
        assert_eq!(manifest.fill(), Some((16 << 20, 0xFF)));
        assert!(manifest.start());
        let requests: [Request; 3] = {
            let mut it = manifest.requests().map(Result::unwrap);
            [it.next().unwrap(), it.next().unwrap(), it.next().unwrap()]
        };
        assert_eq!(&requests[0].bytes[9..], b"SFDP");
        assert_eq!(requests[1].bytes.len(), 129);
        assert_eq!(requests[2].bytes, &[crate::CMD_HOLDCTL, 1]);
        assert!(requests.iter().all(|r| r.expect == 0x01));
    }

    #[test]
    fn any_flipped_bit_is_caught() {
        let mut builder = sample();
        let bytes = builder.finish();
        for i in 0..bytes.len() {
            let mut copy = [0u8; 512];
            copy[..bytes.len()].copy_from_slice(bytes);
            copy[i] ^= 0x10;
            assert!(Manifest::parse(&copy[..bytes.len()]).is_err(), "byte {i}");
        }
    }

    #[test]
    fn builder_rejects_what_the_firmware_must_not_replay() {
        let mut builder = ManifestBuilder::new();
        let unsupported: [&[u8]; 4] = [
            &[CMD_FWCALL, 1, 0, 0],
            &[CMD_STOP],
            &[CMD_HOLDCTL],
            &[CMD_CHIPPROFILE; 2],
        ];
        for request in unsupported {
            assert_eq!(
                builder.request(request, 1).err(),
                Some(ManifestError::UnsupportedRequest),
                "{request:02x?}"
            );
        }
        assert_eq!(
            builder.request(&[], 1).err(),
            Some(ManifestError::BadScript)
        );
        for name in [
            "image.bin",
            "TOOLONGNAME.BIN",
            "A.BINX",
            ".BIN",
            "A/B.BIN",
            "A.",
            MANIFEST_FILE,
        ] {
            assert_eq!(
                builder.image(name, 0, 8).err(),
                Some(ManifestError::BadImageName),
                "{name}"
            );
        }
        assert_eq!(builder.image("IMAGE", 0, 8).err(), None);
        assert_eq!(
            builder.image("IMAGE.BIN", 4, 8).err(),
            Some(ManifestError::OutOfRange)
        );
        assert_eq!(
            builder.image("IMAGE.BIN", DDR_SIZE - 8, 16).err(),
            Some(ManifestError::OutOfRange)
        );
        assert_eq!(
            builder.fill(12, 0xFF).err(),
            Some(ManifestError::OutOfRange)
        );
        let mut profile = [0u8; 129];
        profile[0] = CMD_CHIPPROFILE;
        for _ in 0..3 {
            builder.request(&profile, 1).unwrap();
        }
        assert_eq!(
            builder.request(&profile, 1).err(),
            Some(ManifestError::TooLong)
        );
    }

    #[test]
    fn an_empty_manifest_only_stops_emulation() {
        let mut builder = ManifestBuilder::new();
        let manifest = Manifest::parse(builder.finish()).unwrap();
        assert_eq!(manifest.image(), None);
        assert_eq!(manifest.fill(), None);
        assert!(!manifest.start());
        assert_eq!(manifest.requests().count(), 0);
    }

    #[test]
    fn crc_matches_the_standard_check_value() {
        let mut crc = Crc32::new();
        crc.update(b"123456789");
        assert_eq!(crc.finish(), 0xCBF4_3926);
    }
}
