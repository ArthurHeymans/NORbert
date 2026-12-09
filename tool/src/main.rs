mod boot;
mod chip;
mod cli;
mod commands;
mod device;
mod profile;
mod protocol;
#[cfg(test)]
mod rtl_sync;
mod sfdp;
mod spi_log;
mod transport;

use anyhow::Result;
use clap::Parser;
use cli::Cli;

fn main() -> Result<()> {
    let cli = Cli::parse();
    commands::run(&cli)
}
