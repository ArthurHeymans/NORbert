//! What the board emulates at power-on: a recording on the TF card.
//!
//! The recording is bus writes, one in every sector (host_protocol.vh), and the firmware
//! knows nothing else about them. It moves a few sectors in every turn of the main loop.

use core::ptr::{read_volatile, write_volatile};

use embedded_sdmmc::{Mode, RawDirectory, RawFile, VolumeIdx};
use zerocopy::{FromBytes, IntoBytes};

use crate::bus;
use crate::protocol::{
    BUS_WRITE, CardError as Error, CardState, Header, PROTOCOL_VERSION, REG_BASE, REG_RUN,
    REG_STATUS, STATUS_BUSY, WORD,
};
use crate::tf::{self, Volumes};

const SYS_DDR_STAT: *const u32 = 0x2000_0118 as *const u32;
const SYS_CARD: *mut u32 = 0x2000_011C as *mut u32;
const SYS_CARD_STAT: *mut u32 = 0x2000_0120 as *mut u32;

const PENDING: u32 = 1 << 31;
const RUN_WRITTEN: u32 = 1 << 30;
const SAVE: u32 = 1 << 24;
const SECTORS: u32 = (1 << 24) - 1;

const FILE: &str = "BOOT.NRB";
const SECTOR: usize = 512;
const SECTORS_PER_TURN: u32 = 8;
/// A whole-chip erase that the target began takes a few seconds.
const STOP_TIMEOUT_S: u64 = 30;

#[derive(Clone, Copy, PartialEq)]
enum Action {
    Play,
    Save,
}

enum Job {
    Idle,
    /// Until memory is up.
    PowerOn,
    /// Until the target's last operation is over.
    Stopping {
        action: Action,
        sectors: u32,
        deadline: u64,
    },
    Moving {
        action: Action,
        volumes: Volumes,
        file: RawFile,
        done: u32,
        sectors: u32,
    },
}

pub struct Card {
    job: Job,
    sector: [u8; SECTOR],
}

impl Card {
    /// For a `static`: this is too large for the stack.
    pub const fn new() -> Self {
        Self { job: Job::PowerOn, sector: [0; SECTOR] }
    }

    // Not inlined, nor is what it calls: the file system needs much stack, and should not
    // find that of the other steps, or of the network, on it.
    #[inline(never)]
    pub fn poll(&mut self) {
        let request = unsafe { read_volatile(SYS_CARD) };
        match self.job {
            Job::Idle if request & PENDING == 0 => return,
            Job::PowerOn => report(CardState::Busy { percent: 0 }),
            _ => {}
        }
        // A host may be in the middle of a request on the same port. Even the one that asks
        // for the card may still wait for its answer.
        if !bus::idle() {
            return;
        }
        let result = match self.job {
            Job::PowerOn if unsafe { read_volatile(SYS_DDR_STAT) } & 1 == 0 => return,
            Job::PowerOn if !tf::card_present() => return self.finish(CardState::Idle),
            Job::PowerOn => self.stop(Action::Play, 0),
            Job::Idle => {
                let action = if request & SAVE != 0 { Action::Save } else { Action::Play };
                report(CardState::Busy { percent: 0 });
                unsafe { write_volatile(SYS_CARD, PENDING) };
                self.stop(action, request & SECTORS)
            }
            _ if run_written() => Err(Error::Taken),
            Job::Stopping { .. } => self.open_when_stopped(),
            Job::Moving { .. } => self.advance(),
        };
        if let Err(error) = result {
            // The bus refuses the rest once a host has started emulation.
            let error = if run_written() { Error::Taken } else { error };
            uprintln!("[CARD] {}", error.message());
            // What a failed save leaves does not count, see `complete`.
            if let Job::Moving { volumes, file, .. } = &mut self.job {
                let _ = volumes.close_file(*file);
            }
            self.finish(CardState::Failed(error as u8));
        }
    }

    fn finish(&mut self, state: CardState) {
        self.job = Job::Idle;
        report(state);
    }

    fn stop(&mut self, action: Action, sectors: u32) -> Result<(), Error> {
        let deadline = crate::cycles() + STOP_TIMEOUT_S * u64::from(crate::clk_hz());
        self.job = Job::Stopping { action, sectors, deadline };
        write_run(|| bus::write_register(REG_RUN, 0))
    }

    #[inline(never)]
    fn open_when_stopped(&mut self) -> Result<(), Error> {
        let &Job::Stopping { action, sectors, deadline } = &self.job else { return Ok(()) };
        if bus::read_register(REG_STATUS)? & STATUS_BUSY != 0 {
            return if crate::cycles() > deadline { Err(Error::NotReady) } else { Ok(()) };
        }
        let mut volumes = tf::open()?;
        let (file, sectors) = match action {
            Action::Play => open_recording(&mut volumes)?,
            Action::Save if sectors == 0 => return Err(Error::BadFile),
            Action::Save => (open_to_save(&mut volumes)?, sectors),
        };
        uprintln!("[CARD] {} sectors to {}", sectors, match action {
            Action::Play => "play",
            Action::Save => "save",
        });
        self.job = Job::Moving { action, volumes, file, done: 0, sectors };
        Ok(())
    }

    #[inline(never)]
    fn advance(&mut self) -> Result<(), Error> {
        let Job::Moving { action, volumes, file, done, sectors } = &mut self.job else { return Ok(()) };
        for _ in 0..SECTORS_PER_TURN {
            if *done == *sectors {
                break;
            }
            match action {
                Action::Play => {
                    read_sector(volumes, *file, &mut self.sector)?;
                    if !play(&self.sector)? {
                        *sectors = *done;
                        break;
                    }
                }
                Action::Save => {
                    dram_sector(*done, &mut self.sector)?;
                    if *done == 0 {
                        // Nothing is saved until all of it is, see `complete`.
                        self.sector.fill(0);
                    }
                    write_sector(volumes, *file, &self.sector)?;
                }
            }
            *done += 1;
        }
        if *done < *sectors {
            report(CardState::Busy { percent: (u64::from(*done) * 100 / u64::from(*sectors)) as u8 });
            return Ok(());
        }
        match action {
            Action::Play if *done == 0 => return Err(Error::NoFile),
            Action::Play => {}
            Action::Save => complete(volumes, *file, &mut self.sector)?,
        }
        volumes.close_file(*file).map_err(|_| Error::Access)?;
        uprintln!("[CARD] done");
        self.finish(CardState::Done);
        Ok(())
    }
}

fn report(state: CardState) {
    unsafe { write_volatile(SYS_CARD_STAT, state.to_register()) };
}

/// Whether a host wrote `REG_RUN` since this firmware did.
fn run_written() -> bool {
    unsafe { read_volatile(SYS_CARD) & RUN_WRITTEN != 0 }
}

/// Write `REG_RUN` without taking it for a host's.
fn write_run(write: impl FnOnce() -> Result<(), Error>) -> Result<(), Error> {
    let result = write();
    unsafe { write_volatile(SYS_CARD, RUN_WRITTEN) };
    result
}

/// Returns false at the end of the recording.
fn play(sector: &[u8; SECTOR]) -> Result<bool, Error> {
    let Ok((header, data)) = Header::ref_from_prefix(sector) else { return Err(Error::BadFile) };
    if header.as_bytes() == [0; WORD] {
        return Ok(false);
    }
    let data = data.get(..usize::from(header.words.get()) * WORD).ok_or(Error::BadFile)?;
    if header.op != BUS_WRITE || header.tag != PROTOCOL_VERSION || data.is_empty() {
        return Err(Error::BadFile);
    }
    if header.address.get() == REG_BASE + u32::from(REG_RUN) {
        write_run(|| bus::write(header, data))?;
    } else {
        bus::write(header, data)?;
    }
    Ok(true)
}

#[inline(never)]
fn root(volumes: &mut Volumes) -> Result<RawDirectory, Error> {
    let volume = volumes.open_raw_volume(VolumeIdx(0)).map_err(|_| Error::Access)?;
    volumes.open_root_dir(volume).map_err(|_| Error::Access)
}

#[inline(never)]
fn open_recording(volumes: &mut Volumes) -> Result<(RawFile, u32), Error> {
    let root = root(volumes)?;
    let file = volumes.open_file_in_dir(root, FILE, Mode::ReadOnly).map_err(|error| match error {
        embedded_sdmmc::Error::NotFound => Error::NoFile,
        _ => Error::Access,
    })?;
    match volumes.file_length(file).map_err(|_| Error::Access)? {
        0 => Err(Error::NoFile),
        bytes => Ok((file, bytes / SECTOR as u32)),
    }
}

/// An earlier recording is overwritten where it is. To free its clusters first would take the
/// library half a minute for 16 MiB, with everything else at a halt.
#[inline(never)]
fn open_to_save(volumes: &mut Volumes) -> Result<RawFile, Error> {
    let root = root(volumes)?;
    let file = volumes
        .open_file_in_dir(root, FILE, Mode::ReadWriteCreateOrAppend)
        .map_err(|_| Error::Access)?;
    volumes.file_seek_from_start(file, 0).map_err(|_| Error::Access)?;
    Ok(file)
}

/// After all but the first sector: mark the end, and make the recording valid.
#[inline(never)]
fn complete(volumes: &mut Volumes, file: RawFile, sector: &mut [u8; SECTOR]) -> Result<(), Error> {
    sector.fill(0);
    write_sector(volumes, file, sector)?;
    dram_sector(0, sector)?;
    volumes.file_seek_from_start(file, 0).map_err(|_| Error::Access)?;
    write_sector(volumes, file, sector)
}

fn dram_sector(index: u32, sector: &mut [u8; SECTOR]) -> Result<(), Error> {
    bus::read(index * (SECTOR / WORD) as u32, sector)
}

#[inline(never)]
fn read_sector(volumes: &mut Volumes, file: RawFile, sector: &mut [u8; SECTOR]) -> Result<(), Error> {
    match volumes.read(file, sector) {
        Ok(SECTOR) => Ok(()),
        _ => Err(Error::Access),
    }
}

#[inline(never)]
fn write_sector(volumes: &mut Volumes, file: RawFile, sector: &[u8; SECTOR]) -> Result<(), Error> {
    volumes.write(file, sector).map_err(|_| Error::Access)
}
