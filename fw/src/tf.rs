//! The Dock's TF card over tf_spi, as an embedded-sdmmc block device.
//!
//! There is one card on the bus, so chip select is asserted once after the
//! power-up clocks and stays asserted; SPI transactions do not toggle it.

use core::convert::Infallible;
use core::ptr::{read_volatile, write_volatile};

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{ErrorType, Operation, SpiBus, SpiDevice};
use embedded_sdmmc::sdcard::AcquireOpts;
use embedded_sdmmc::{Block, BlockDevice, BlockIdx, SdCard, TimeSource, Timestamp, VolumeManager};

use crate::protocol::CardError as Error;

const TF_CTRL: *mut u32 = 0x2000_0400 as *mut u32;
const TF_XFER8: *mut u32 = 0x2000_0404 as *mut u32;
const TF_XFER32: *mut u32 = 0x2000_0408 as *mut u32;
const TF_STAT: *const u32 = 0x2000_040C as *const u32;

const STAT_BUSY: u32 = 1 << 0;
const STAT_PRESENT: u32 = 1 << 1;

/// f_sck = f_clk / (2 * (div + 1)): about 400 kHz for identification and
/// 16.6 MHz afterwards at 99.5 MHz.
const DIV_IDENTIFY: u32 = 124;
const DIV_TRANSFER: u32 = 2;

pub type Card = SdCard<TfSpi, Delay>;
pub type Volumes = VolumeManager<Card, NoClock, 1, 1, 1>;

pub fn card_present() -> bool {
    unsafe { read_volatile(TF_STAT) & STAT_PRESENT != 0 }
}

/// Power up the card in SPI mode and return a volume manager for it.
#[inline(never)]
pub fn open() -> Result<Volumes, Error> {
    if !card_present() {
        return Err(Error::NoCard);
    }
    let mut spi = TfSpi;
    // At least 74 clocks with chip select deasserted, then select the card.
    spi.set_ctrl(true, DIV_IDENTIFY);
    for _ in 0..10 {
        spi.xfer8(0xFF);
    }
    spi.set_ctrl(false, DIV_IDENTIFY);
    // embedded-sdmmc computes the data CRC16 bit by bit, which costs this
    // core more time than the transfer itself. The slot is a few
    // centimetres of trace from the FPGA on the Dock.
    let card = SdCard::new_with_options(
        spi,
        Delay,
        AcquireOpts {
            use_crc: false,
            acquire_retries: 50,
        },
    );
    // Identify at the slow clock, then speed up.
    card.num_bytes().map_err(|_| Error::Access)?;
    card.spi(|spi| spi.set_ctrl(false, DIV_TRANSFER));
    check_first_partition(&card)?;
    Ok(VolumeManager::new_with_limits(card, NoClock, 0))
}

/// embedded-sdmmc divides by the sectors-per-cluster field of the first
/// partition's boot sector, so a card with garbage there would panic the
/// firmware. Refuse it here instead.
#[inline(never)]
fn check_first_partition(card: &Card) -> Result<(), Error> {
    let mut block = [Block::new()];
    card.read(&mut block, BlockIdx(0), "mbr")
        .map_err(|_| Error::Access)?;
    let entry = &block[0][446..462];
    let lba = u32::from_le_bytes([entry[8], entry[9], entry[10], entry[11]]);
    card.read(&mut block, BlockIdx(lba), "bpb")
        .map_err(|_| Error::Access)?;
    let boot = &block[0];
    let bytes_per_sector = u16::from_le_bytes([boot[11], boot[12]]);
    let sectors_per_cluster = boot[13];
    if bytes_per_sector != 512 || !sectors_per_cluster.is_power_of_two() {
        return Err(Error::Access);
    }
    Ok(())
}

pub struct TfSpi;

impl TfSpi {
    #[inline(always)]
    fn wait() {
        while unsafe { read_volatile(TF_STAT) } & STAT_BUSY != 0 {}
    }

    fn set_ctrl(&mut self, cs_high: bool, div: u32) {
        Self::wait();
        unsafe { write_volatile(TF_CTRL, (div << 8) | u32::from(cs_high)) };
    }

    #[inline(always)]
    fn xfer8(&mut self, tx: u8) -> u8 {
        Self::wait();
        unsafe {
            write_volatile(TF_XFER8, u32::from(tx));
            Self::wait();
            read_volatile(TF_XFER8) as u8
        }
    }

    #[inline(always)]
    fn xfer32(&mut self, tx: u32) -> u32 {
        Self::wait();
        unsafe {
            write_volatile(TF_XFER32, tx);
            Self::wait();
            read_volatile(TF_XFER32)
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".text.hot")]
    fn transfer_in_place(&mut self, buf: &mut [u8]) {
        let mut words = buf.chunks_exact_mut(4);
        for word in &mut words {
            let rx = self.xfer32(u32::from_be_bytes([word[0], word[1], word[2], word[3]]));
            word.copy_from_slice(&rx.to_be_bytes());
        }
        for b in words.into_remainder() {
            *b = self.xfer8(*b);
        }
    }
}

impl ErrorType for TfSpi {
    type Error = Infallible;
}

impl SpiBus for TfSpi {
    fn read(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        words.fill(0xFF);
        self.transfer_in_place(words);
        Ok(())
    }

    #[inline(never)]
    #[unsafe(link_section = ".text.hot")]
    fn write(&mut self, words: &[u8]) -> Result<(), Infallible> {
        let mut chunks = words.chunks_exact(4);
        for word in &mut chunks {
            self.xfer32(u32::from_be_bytes([word[0], word[1], word[2], word[3]]));
        }
        for &b in chunks.remainder() {
            self.xfer8(b);
        }
        Ok(())
    }

    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Infallible> {
        for i in 0..read.len().max(write.len()) {
            let rx = self.xfer8(write.get(i).copied().unwrap_or(0xFF));
            if let Some(r) = read.get_mut(i) {
                *r = rx;
            }
        }
        Ok(())
    }

    fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        TfSpi::transfer_in_place(self, words);
        Ok(())
    }

    fn flush(&mut self) -> Result<(), Infallible> {
        Self::wait();
        Ok(())
    }
}

impl SpiDevice for TfSpi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Infallible> {
        for op in operations {
            match op {
                Operation::Read(buf) => SpiBus::read(self, buf)?,
                Operation::Write(buf) => SpiBus::write(self, buf)?,
                Operation::Transfer(read, write) => SpiBus::transfer(self, read, write)?,
                Operation::TransferInPlace(buf) => TfSpi::transfer_in_place(self, buf),
                Operation::DelayNs(ns) => Delay.delay_ns(*ns),
            }
        }
        Ok(())
    }
}

pub struct Delay;

impl DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        let cycles = u64::from(ns) * u64::from(crate::clk_hz()) / 1_000_000_000;
        let end = crate::cycles() + cycles;
        while crate::cycles() < end {}
    }
}

/// Files get the FAT epoch as their timestamp; the board has no clock.
pub struct NoClock;

impl TimeSource for NoClock {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 10,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}
