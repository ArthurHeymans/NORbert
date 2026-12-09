//! Boot defaults for the Tang Primer 20K's TF card: which chip to emulate,
//! where the image goes, and whether to start, recorded as the manifest
//! the firmware replays at power-on.

use crate::chip::FlashChip;
use crate::device::ChipRequests;
use crate::protocol::ControlRequest;
use crate::protocol::boot::{DDR_SIZE, ManifestBuilder, ManifestError};
use anyhow::{Result, anyhow, bail};
use zerocopy::IntoBytes;

/// Reply byte of every request the manifest records.
const ACK: u8 = 0x01;

#[derive(Clone, Debug)]
pub(crate) struct BootPlan {
    pub(crate) chip: ChipRequests,
    pub(crate) chip_size: u32,
    pub(crate) hold: bool,
    pub(crate) image_name: String,
    pub(crate) image_offset: u32,
    pub(crate) image_size: u32,
    /// Fill the rest of the chip with this byte before loading the image.
    pub(crate) fill: Option<u8>,
    pub(crate) start: bool,
}

pub(crate) struct ImagePlacement<'a> {
    pub(crate) name: &'a str,
    pub(crate) offset: u32,
    /// Defaults to the rest of the chip after `offset`.
    pub(crate) size: Option<u32>,
}

impl BootPlan {
    pub(crate) fn new(
        chip: &FlashChip,
        state: crate::profile::ChipState,
        image: ImagePlacement,
        fill: Option<u8>,
        hold: bool,
        start: bool,
    ) -> Result<Self> {
        let chip_requests = ChipRequests::build(chip, state, u64::from(DDR_SIZE))?;
        let chip_size = chip.total_size;
        if image.offset >= chip_size {
            bail!(
                "image offset 0x{:x} is outside the {chip_size}-byte chip",
                image.offset
            );
        }
        let image_size = image.size.unwrap_or(chip_size - image.offset);
        if image_size == 0 || u64::from(image.offset) + u64::from(image_size) > u64::from(chip_size)
        {
            bail!(
                "a {image_size}-byte image at 0x{:x} does not fit the {chip_size}-byte chip",
                image.offset
            );
        }
        let plan = Self {
            chip: chip_requests,
            chip_size,
            hold,
            image_name: image.name.to_ascii_uppercase(),
            image_offset: image.offset,
            image_size,
            fill,
            start,
        };
        plan.manifest()?;
        Ok(plan)
    }

    /// The `BOOT.NRB` bytes for this plan.
    pub(crate) fn manifest(&self) -> Result<Vec<u8>> {
        let mut builder = ManifestBuilder::new();
        builder
            .request(&self.chip.config, ACK)
            .and_then(|b| b.request(&self.chip.profile, ACK))
            .map_err(manifest_error)?;
        // Record the released state too, so applying this plan undoes a
        // HOLD left asserted by an earlier one.
        builder
            .request(ControlRequest::hold(self.hold).as_bytes(), ACK)
            .map_err(manifest_error)?;
        builder
            .image(&self.image_name, self.image_offset, self.image_size)
            .map_err(manifest_error)?;
        if let Some(byte) = self.fill {
            builder.fill(self.chip_size, byte).map_err(manifest_error)?;
        }
        builder.start(self.start);
        Ok(builder.finish().to_vec())
    }
}

fn manifest_error(error: ManifestError) -> anyhow::Error {
    match error {
        ManifestError::BadImageName => {
            anyhow!("image name must be an 8.3 name of letters, digits, '_' and '-'")
        }
        ManifestError::OutOfRange => anyhow!("image offset must be a multiple of 8 within DDR3"),
        error => anyhow!("cannot build the boot manifest: {error:?}"),
    }
}

/// A human-readable description of a manifest.
#[cfg(feature = "cli")]
pub(crate) fn describe(bytes: &[u8]) -> Result<String> {
    use crate::protocol::boot::Manifest;
    use crate::protocol::{CMD_CHIPCONFIG, CMD_CHIPPROFILE};

    let manifest = Manifest::parse(bytes).map_err(|e| anyhow!("invalid boot manifest: {e:?}"))?;
    let mut out = String::new();
    match manifest.image() {
        Some(image) => out.push_str(&format!(
            "image:   {} ({} bytes) at 0x{:x}\n",
            image.name, image.size, image.offset
        )),
        None => out.push_str("image:   none\n"),
    }
    match manifest.fill() {
        Some((size, byte)) => out.push_str(&format!("fill:    0x{byte:02x} over {size} bytes\n")),
        None => out.push_str("fill:    none\n"),
    }
    out.push_str(&format!("start:   {}\n", manifest.start()));
    for request in manifest.requests() {
        let request = request.map_err(|e| anyhow!("invalid boot manifest: {e:?}"))?;
        let what = match request.bytes[0] {
            CMD_CHIPCONFIG if request.bytes.len() >= 4 => format!(
                "chip config, JEDEC {:02x} {:02x} {:02x}",
                request.bytes[1], request.bytes[2], request.bytes[3]
            ),
            CMD_CHIPPROFILE => "chip profile".to_string(),
            opcode => format!("opcode 0x{opcode:02x}"),
        };
        out.push_str(&format!(
            "request: {what} ({} bytes)\n",
            request.bytes.len()
        ));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::{ChipDatabase, find_chip_by_name};
    use crate::protocol::boot::Manifest;

    fn plan(size: Option<u32>) -> Result<BootPlan> {
        let db = ChipDatabase::new();
        let chip = find_chip_by_name(&db, "W25Q128.V").unwrap();
        BootPlan::new(
            chip,
            Default::default(),
            ImagePlacement {
                name: "bios.bin",
                offset: 0x1000,
                size,
            },
            Some(0xFF),
            true,
            true,
        )
    }

    #[test]
    fn manifest_records_the_requests_configure_sends() {
        let plan = plan(Some(0x2000)).unwrap();
        let bytes = plan.manifest().unwrap();
        let manifest = Manifest::parse(&bytes).unwrap();
        let requests: Vec<_> = manifest.requests().map(Result::unwrap).collect();
        assert_eq!(requests[0].bytes, plan.chip.config.as_slice());
        assert_eq!(requests[1].bytes, plan.chip.profile.as_slice());
        assert_eq!(requests[2].bytes, ControlRequest::hold(true).as_bytes());
        let image = manifest.image().unwrap();
        assert_eq!(
            (image.name, image.offset, image.size),
            ("BIOS.BIN", 0x1000, 0x2000)
        );
        assert_eq!(manifest.fill(), Some((16 << 20, 0xFF)));
        assert!(manifest.start());
    }

    #[test]
    fn image_defaults_to_the_rest_of_the_chip_and_must_fit() {
        assert_eq!(plan(None).unwrap().image_size, (16 << 20) - 0x1000);
        assert!(plan(Some(16 << 20)).is_err());
    }
}
