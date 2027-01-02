use super::load_chips;
use crate::boot::record;
use crate::chip;
use crate::cli::{BootAction, BootDefaults};
use crate::profile::ChipState;
use anyhow::{Context, Result};
use std::fs;

pub(super) fn cmd_boot(action: &BootAction) -> Result<()> {
    match action {
        BootAction::Pack { defaults, output } => {
            let recording = record_defaults(defaults)?;
            fs::write(output, &recording)
                .with_context(|| format!("writing {}", output.display()))?;
            println!("Wrote {} bytes to {}", recording.len(), output.display());
            Ok(())
        }
    }
}

fn record_defaults(defaults: &BootDefaults) -> Result<Vec<u8>> {
    let chips = load_chips(defaults.chip_db.as_deref())?;
    let chip = chip::find_chip_by_name(&chips, &defaults.chip)?;
    let image = fs::read(&defaults.image)
        .with_context(|| format!("reading {}", defaults.image.display()))?;
    let state = ChipState {
        uid: defaults.uid,
        ..Default::default()
    };
    record(chip, state, image, defaults.hold, !defaults.no_start)
}
