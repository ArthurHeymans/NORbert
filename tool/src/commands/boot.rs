use super::{load_chips, open_device};
use crate::boot::record;
use crate::chip;
use crate::cli::{BootAction, BootDefaults, Cli};
use crate::device::card_error;
use crate::profile::ChipState;
use crate::protocol::{CardRequest, CardState};
use anyhow::{Context, Result};
use indicatif::{ProgressBar, ProgressStyle};
use std::fs;

pub(super) fn cmd_boot(cli: &Cli, action: &BootAction) -> Result<()> {
    match action {
        BootAction::Save { defaults } => {
            let recording = record_defaults(defaults)?;
            let bar = progress_bar()?;
            open_device(cli)?.save_to_card(&recording, |what, percent| {
                bar.set_message(what);
                bar.set_position(percent.into());
            })?;
            bar.finish_and_clear();
            println!("Saved; the board emulates this now, and after every power-on.");
        }
        BootAction::Play => {
            let bar = progress_bar()?;
            bar.set_message("Loading");
            open_device(cli)?.use_card(CardRequest::Play, |percent| {
                bar.set_position(percent.into());
            })?;
            bar.finish_and_clear();
            println!("Loaded from the TF card.");
        }
        BootAction::Status => match open_device(cli)?.card_state()? {
            CardState::None => println!("This board cannot use a TF card"),
            CardState::Idle => println!("idle"),
            CardState::Busy { percent } => println!("busy: {percent} %"),
            CardState::Done => println!("done"),
            CardState::Failed(error) => println!("failed: {}", card_error(error)),
        },
        BootAction::Pack { defaults, output } => {
            let recording = record_defaults(defaults)?;
            fs::write(output, &recording)
                .with_context(|| format!("writing {}", output.display()))?;
            println!("Wrote {} bytes to {}", recording.len(), output.display());
        }
    }
    Ok(())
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

fn progress_bar() -> Result<ProgressBar> {
    let style =
        ProgressStyle::default_bar().template("[{elapsed_precise}] [{bar:40}] {pos}% {msg}")?;
    Ok(ProgressBar::new(100).with_style(style))
}
