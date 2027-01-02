//! What the Tang Primer 20K plays back from its TF card at power-on.
//!
//! A recording is the register and memory writes of an ordinary session, one
//! bus frame in every 512-byte sector. The tag of each frame holds the protocol
//! version, so that a board does not play what was meant for another register
//! map. Emulation starts with the last one: a recording that was cut off
//! leaves it stopped.

use crate::chip::FlashChip;
use crate::device::{ConnectionKind, EmulationMode, FlashDevice, Transport};
use crate::profile::ChipState;
use crate::protocol::*;
use anyhow::{Context, Result, bail, ensure};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::io::Read;
use std::rc::Rc;
use zerocopy::{FromBytes, IntoBytes};

/// File name in the root directory of the card.
#[cfg(feature = "cli")]
pub(crate) const FILE_NAME: &str = "BOOT.NRB";
pub(crate) const SECTOR: usize = 512;
/// The data that fits into a sector with its header.
pub(crate) const BLOCK_SIZE: usize = SECTOR - WORD;

/// A stopped board that carries out everything, and notes the writes.
struct Recorder {
    sectors: Rc<RefCell<Vec<u8>>>,
    reply: VecDeque<u8>,
}

#[maybe_async::maybe_async(?Send)]
impl Transport for Recorder {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        // Padding for byte streams, see `FlashDevice::identify`.
        let frame = data.strip_prefix(&[0; WORD]).unwrap_or(data);
        let (mut header, payload) = Header::read_from_prefix(frame)
            .ok()
            .context("not a bus frame")?;
        let status = Status::ok(header.tag);
        match header.op {
            BUS_READ if header.address.get() == REG_BASE + u32::from(REG_ID) => {
                self.reply.extend(Identity::tang_primer_20k().as_bytes());
            }
            BUS_READ => {
                let bytes = usize::from(header.words.get()) * WORD;
                self.reply.extend(std::iter::repeat_n(0, bytes));
            }
            BUS_WRITE => {
                ensure!(payload.len() <= BLOCK_SIZE, "frame does not fit a sector");
                header.tag = PROTOCOL_VERSION;
                let mut sectors = self.sectors.borrow_mut();
                sectors.extend(header.as_bytes());
                sectors.extend(payload);
                let end = sectors.len().next_multiple_of(SECTOR);
                sectors.resize(end, 0);
            }
            op => bail!("not a bus frame: {op:#04x}"),
        }
        self.reply.extend(status.as_bytes());
        Ok(())
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        Ok(self.reply.read(buffer)?)
    }

    async fn disconnect(&mut self) -> Result<()> {
        Ok(())
    }

    fn is_connected(&self) -> bool {
        true
    }
}

/// Record how a board comes to emulate `chip` with `image` at address 0. The
/// rest of the chip is erased.
#[maybe_async::maybe_async]
pub(crate) async fn record(
    chip: &FlashChip,
    state: ChipState,
    mut image: Vec<u8>,
    hold: bool,
    start: bool,
) -> Result<Vec<u8>> {
    let size = chip.total_size as usize;
    ensure!(
        image.len() <= size,
        "the image has {} bytes, more than the {size} of {}",
        image.len(),
        chip.name
    );
    image.resize(size, 0xff);

    let sectors = Rc::new(RefCell::new(Vec::with_capacity(size + size / 32)));
    let recorder = Recorder {
        sectors: sectors.clone(),
        reply: VecDeque::new(),
    };
    let mut board = FlashDevice::new(recorder, ConnectionKind::Recording);
    board.stop_emulation().await?;
    board.set_mode(EmulationMode::Nor).await?;
    board.configure_chip(chip, state).await?;
    board.set_hold(hold).await?;
    board.write_raw_with_progress(0, &image, |_| Ok(())).await?;
    if start {
        board.start_emulation().await?;
    }
    Ok(sectors.take())
}

#[cfg(all(test, feature = "cli"))]
mod tests {
    use super::*;
    use crate::chip::{ChipDatabase, find_chip_by_name};

    /// `(address, data)` of every write, as the board finds them.
    fn writes(recording: &[u8]) -> Vec<(u32, &[u8])> {
        let (sectors, rest) = recording.as_chunks::<SECTOR>();
        assert!(rest.is_empty());
        let write = |sector: &'_ [u8; SECTOR]| {
            let (header, _) = Header::read_from_prefix(sector).unwrap();
            assert_eq!((header.op, header.tag), (BUS_WRITE, PROTOCOL_VERSION));
            (header.address.get(), usize::from(header.words.get()) * WORD)
        };
        sectors
            .iter()
            .map(|sector| {
                let (address, bytes) = write(sector);
                (address, &sector[WORD..WORD + bytes])
            })
            .collect()
    }

    #[test]
    fn a_recording_stops_configures_fills_the_chip_and_starts_last() {
        let chips = ChipDatabase::new();
        let chip = find_chip_by_name(&chips, "W25X10").unwrap();
        let image: Vec<u8> = (0..1001).map(|i| (i % 251) as u8).collect();
        let recording = record(chip, ChipState::default(), image.clone(), true, true).unwrap();
        let writes = writes(&recording);

        let mut memory = vec![0; chip.total_size as usize];
        let mut registers = Vec::new();
        for &(address, data) in &writes {
            if address < REG_BASE {
                memory[address as usize * WORD..][..data.len()].copy_from_slice(data);
            } else {
                registers.push(((address - REG_BASE) as u8, data[0]));
            }
        }
        assert!(memory.starts_with(&image));
        assert!(memory[image.len()..].iter().all(|&byte| byte == 0xff));
        assert_eq!(registers.first(), Some(&(REG_RUN, 0)));
        assert!(registers.contains(&(REG_HOLD, 1)));
        assert!(
            registers
                .iter()
                .any(|&(address, _)| address == REG_NOR_CHIP)
        );
        let starts = |&(address, data): &(u32, &[u8])| {
            address == REG_BASE + u32::from(REG_RUN) && data[0] == 1
        };
        assert_eq!(writes.iter().position(starts), Some(writes.len() - 1));

        let stopped = record(chip, ChipState::default(), image, false, false).unwrap();
        assert_eq!(stopped.len(), recording.len() - SECTOR);
    }

    #[test]
    fn an_image_larger_than_the_chip_is_refused() {
        let chips = ChipDatabase::new();
        let chip = find_chip_by_name(&chips, "W25X10").unwrap();
        let image = vec![0; chip.total_size as usize + 1];
        assert!(record(chip, ChipState::default(), image, false, true).is_err());
    }
}
