use super::open_device;
use crate::boot::{BootPlan, ImagePlacement, describe};
use crate::chip;
use crate::cli::{BootAction, BootArgs, Cli};
use crate::protocol::boot::MANIFEST_FILE;
use crate::protocol::fw;
use anyhow::{Context, Result, bail};
use indicatif::{ProgressBar, ProgressStyle};
use std::fs;
use std::path::Path;

pub(super) fn cmd_boot(cli: &Cli, action: &BootAction) -> Result<()> {
    match action {
        BootAction::Save {
            defaults,
            image,
            size,
        } => {
            let data = image
                .as_deref()
                .map(|path| fs::read(path).with_context(|| format!("reading {}", path.display())))
                .transpose()?;
            let size = data.as_ref().map(|d| d.len() as u32).or(*size);
            let plan = plan(defaults, size)?;
            let mut device = open_device(cli)?;
            if let Some(data) = &data {
                eprintln!("Loading {} bytes into DDR3...", data.len());
                device.prepare_stopped()?;
                device.write(plan.image_offset, data)?;
            }
            eprintln!(
                "Saving {} bytes at 0x{:x} as {} on the TF card...",
                plan.image_size, plan.image_offset, plan.image_name
            );
            let bar = progress_bar();
            device.boot_save(&plan, |percent| bar.set_position(u64::from(percent)))?;
            bar.finish();
            println!("Saved boot defaults");
            Ok(())
        }
        BootAction::Apply => {
            let mut device = open_device(cli)?;
            let bar = progress_bar();
            device.run_fw_job(fw::Job::Apply, &[], |percent| {
                bar.set_position(u64::from(percent))
            })?;
            bar.finish();
            println!("Applied boot defaults from the TF card");
            Ok(())
        }
        BootAction::Status => {
            let mut device = open_device(cli)?;
            let status = device.fw_status()?;
            let job = status.job.map_or("", |job| job.name());
            match status.state {
                fw::State::Absent => println!("no firmware on this board"),
                fw::State::Idle => println!("idle"),
                fw::State::Queued => println!("{job}: queued"),
                fw::State::Busy { progress } => println!("{job}: {progress}%"),
                fw::State::Done => println!("{job}: done"),
                fw::State::Failed(error) => println!("{job}: failed: {}", error.message()),
            }
            Ok(())
        }
        BootAction::Pack {
            defaults,
            image,
            out_dir,
        } => {
            let data = fs::read(image).with_context(|| format!("reading {}", image.display()))?;
            let plan = plan(defaults, Some(data.len() as u32))?;
            pack(&plan, &data, out_dir)?;
            println!(
                "Wrote {} and {} to {}",
                MANIFEST_FILE,
                plan.image_name,
                out_dir.display()
            );
            Ok(())
        }
        BootAction::Inspect { file } => {
            let bytes = fs::read(file).with_context(|| format!("reading {}", file.display()))?;
            print!("{}", describe(&bytes)?);
            Ok(())
        }
    }
}

fn plan(args: &BootArgs, size: Option<u32>) -> Result<BootPlan> {
    let chips = chip::load_chip_db(args.chip_db.as_deref())?;
    let chip = chip::find_chip_by_name(&chips, &args.chip)?;
    BootPlan::new(
        chip,
        crate::profile::ChipState {
            uid: args.uid,
            ..Default::default()
        },
        ImagePlacement {
            name: &args.name,
            offset: args.offset,
            size,
        },
        (!args.no_fill).then_some(args.fill),
        args.hold,
        args.start,
    )
}

/// Write the image before the manifest, so an interrupted copy leaves a
/// card that boots nothing rather than a manifest without its image.
fn pack(plan: &BootPlan, image: &[u8], out_dir: &Path) -> Result<()> {
    if !out_dir.is_dir() {
        bail!("{} is not a directory", out_dir.display());
    }
    let manifest = plan.manifest()?;
    let manifest_path = out_dir.join(MANIFEST_FILE);
    match fs::remove_file(&manifest_path) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e).with_context(|| format!("removing {}", manifest_path.display())),
    }
    let image_path = out_dir.join(&plan.image_name);
    fs::write(&image_path, image).with_context(|| format!("writing {}", image_path.display()))?;
    fs::write(&manifest_path, manifest)
        .with_context(|| format!("writing {}", manifest_path.display()))
}

fn progress_bar() -> ProgressBar {
    let bar = ProgressBar::new(100);
    if let Ok(style) =
        ProgressStyle::default_bar().template("[{elapsed_precise}] [{bar:40.cyan/blue}] {pos}%")
    {
        bar.set_style(style.progress_chars("#>-"));
    }
    bar
}
