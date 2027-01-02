use crate::profile::{ChipProfile, ChipState, NorConfig};
use crate::protocol::*;
use anyhow::{Context, Result, bail};
use web_time::{Duration, Instant};
use zerocopy::{FromBytes, IntoBytes};

#[cfg(any(feature = "ftdi", feature = "wasm"))]
pub(crate) const FTDI_VID: u16 = 0x0403;
#[cfg(any(feature = "ftdi", feature = "wasm"))]
pub(crate) const FT2232H_PID: u16 = 0x6010;
#[cfg(any(feature = "ftdi", feature = "wasm"))]
pub(crate) const NORBERT20K_VID: u16 = 0x1209;
#[cfg(any(feature = "ftdi", feature = "wasm"))]
pub(crate) const NORBERT20K_PID: u16 = 0x5346;
#[cfg(any(feature = "ftdi", feature = "wasm"))]
pub(crate) const NORBERT20K_EP_OUT: u8 = 0x01;
#[cfg(any(feature = "ftdi", feature = "wasm"))]
pub(crate) const NORBERT20K_EP_IN: u8 = 0x81;
pub(crate) const UART_BAUD_RATE: u32 = 2_000_000;

// 64 KiB transfers are unreliable in the FPGA glue/SDRAM path. Keep FT245
// protocol requests at or below the largest size that passes stress tests.
#[cfg(any(feature = "ftdi", feature = "wasm", test))]
const FT245_READ_BLOCK_SIZE: usize = 16_384;
#[cfg(any(feature = "ftdi", feature = "wasm", test))]
const USB_BULK_BLOCK_SIZE: usize = 262_144;

// UART reads must complete inside the SDRAM refresh window. At 2 Mbaud a
// 4 KiB read takes about 20 ms, leaving adequate margin.
const UART_READ_BLOCK_SIZE: usize = 4_096;
#[cfg(feature = "wasm")]
const WEBSOCKET_READ_BLOCK_SIZE: usize = 2_048;
#[cfg(feature = "wasm")]
const WEBSOCKET_WRITE_BLOCK_SIZE: usize = 1_024;
const MAX_WRITE_BLOCK_SIZE: usize = 16_384;
/// What fits in one UDP datagram on a 1500 byte MTU, framing included.
#[cfg(feature = "cli")]
const ETHERNET_BLOCK_SIZE: usize = 1_440;

/// Tag of the identification request. Bitstreams before the framed bus read it
/// as their VERSION opcode and answer with one byte, so they can be named.
/// Only the first attempt uses it: the tags differ so that a late answer to
/// one attempt is not taken for the answer to the next.
const IDENTIFY_TAGS: [u8; 3] = [0x30, 0xf0, 0xf1];
const IDENTIFY_TIMEOUT: Duration = Duration::from_secs(1);

/// A stopped emulator first finishes the program or erase it accepted; a
/// whole-chip erase of 128 MiB takes a few seconds.
const DRAIN_TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ConnectionKind {
    #[cfg(any(feature = "ftdi", feature = "wasm", test))]
    Ft245,
    #[cfg(any(feature = "ftdi", feature = "wasm", test))]
    UsbBulk,
    #[cfg(feature = "cli")]
    Ethernet,
    #[cfg(feature = "wasm")]
    WebSocket,
    Uart,
    /// Not a board, see `boot`
    Recording,
}

impl ConnectionKind {
    fn read_block_size(self) -> usize {
        match self {
            #[cfg(any(feature = "ftdi", feature = "wasm", test))]
            Self::Ft245 => FT245_READ_BLOCK_SIZE,
            #[cfg(any(feature = "ftdi", feature = "wasm", test))]
            Self::UsbBulk => USB_BULK_BLOCK_SIZE,
            #[cfg(feature = "cli")]
            Self::Ethernet => ETHERNET_BLOCK_SIZE,
            #[cfg(feature = "wasm")]
            Self::WebSocket => WEBSOCKET_READ_BLOCK_SIZE,
            Self::Uart => UART_READ_BLOCK_SIZE,
            Self::Recording => crate::boot::BLOCK_SIZE,
        }
    }

    fn write_block_size(self) -> usize {
        match self {
            #[cfg(any(feature = "ftdi", feature = "wasm", test))]
            Self::UsbBulk => USB_BULK_BLOCK_SIZE,
            #[cfg(feature = "cli")]
            Self::Ethernet => ETHERNET_BLOCK_SIZE,
            #[cfg(feature = "wasm")]
            Self::WebSocket => WEBSOCKET_WRITE_BLOCK_SIZE,
            Self::Recording => crate::boot::BLOCK_SIZE,
            _ => MAX_WRITE_BLOCK_SIZE,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum EmulationMode {
    Nor,
    Sd,
}

/// The device understood a request and would not carry it out.
#[derive(Debug)]
struct Refusal(String);

impl Refusal {
    /// Add a hint to a refusal; other errors have other causes.
    fn explain(error: anyhow::Error, hint: &'static str) -> anyhow::Error {
        if error.is::<Self>() {
            error.context(hint)
        } else {
            error
        }
    }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: refused by the device", self.0)
    }
}

impl std::error::Error for Refusal {}

#[cfg_attr(feature = "cli", allow(dead_code))]
#[maybe_async::maybe_async(?Send)]
pub(crate) trait Transport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()>;
    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize>;
    async fn disconnect(&mut self) -> Result<()>;
    fn is_connected(&self) -> bool;

    /// Carry out a series of DRAM requests with several in flight, and hand
    /// over the replies in order. A transport whose round trips are long enough
    /// to matter takes them all; the others return None without taking any.
    async fn exchange(
        &mut self,
        _requests: &mut dyn Iterator<Item = Vec<u8>>,
        _on_reply: &mut dyn FnMut(Vec<u8>) -> Result<()>,
    ) -> Option<Result<()>> {
        None
    }
}

const CARD_POLL: Duration = Duration::from_millis(200);

#[cfg(feature = "cli")]
fn pause(time: Duration) {
    std::thread::sleep(time);
}

#[cfg(feature = "wasm")]
async fn pause(time: Duration) {
    gloo_timers::future::TimeoutFuture::new(time.as_millis() as u32).await;
}

pub(crate) fn card_error(error: u8) -> String {
    match CardError::ALL.iter().find(|known| **known as u8 == error) {
        Some(known) => known.message().to_owned(),
        None => format!("the board reports error {error} for the TF card"),
    }
}

/// A DRAM transfer of whole words.
#[derive(Clone, Copy)]
enum Blocks<'a> {
    Read(usize),
    Write(&'a [u8]),
}

pub(crate) struct FlashDevice {
    transport: Box<dyn Transport>,
    read_block_size: usize,
    write_block_size: usize,
    identity: Option<Identity>,
    next_tag: u8,
}

pub(crate) struct WriteSession<'a> {
    device: &'a mut FlashDevice,
    next_address: u32,
    remaining: usize,
    was_running: bool,
}

#[cfg_attr(feature = "cli", allow(dead_code))]
#[maybe_async::maybe_async(?Send)]
impl FlashDevice {
    pub(crate) fn new<T>(transport: T, connection: ConnectionKind) -> Self
    where
        T: Transport + 'static,
    {
        Self {
            transport: Box::new(transport),
            read_block_size: connection.read_block_size(),
            write_block_size: connection.write_block_size(),
            identity: None,
            next_tag: 0,
        }
    }

    pub(crate) fn is_connected(&self) -> bool {
        self.transport.is_connected()
    }

    pub(crate) async fn disconnect(&mut self) -> Result<()> {
        self.transport.disconnect().await
    }

    /// Find out what is connected, once. Skips whatever a transport emits
    /// while it is being opened.
    pub(crate) async fn identify(&mut self) -> Result<Identity> {
        if let Some(identity) = self.identity {
            return Ok(identity);
        }
        let mut failure = anyhow::anyhow!("no answer");
        for tag in IDENTIFY_TAGS {
            // A glitch can look like the first byte of a header. The zeros
            // complete it to an empty request, and are skipped otherwise.
            let header = Header::new(BUS_READ, tag, REG_BASE + u32::from(REG_ID), 1);
            let request = [&[0; WORD], header.as_bytes()].concat();
            self.transport.write_all(&request).await?;
            match self.read_identity(tag).await {
                Ok(identity) => {
                    if identity.version != PROTOCOL_VERSION {
                        bail!(
                            "the bitstream speaks protocol {}, this tool needs {PROTOCOL_VERSION}; \
                             load a matching bitstream or use the tool released with this one",
                            identity.version
                        );
                    }
                    self.identity = Some(identity);
                    return Ok(identity);
                }
                Err(error) => failure = error,
            }
            if !self.transport.is_connected() {
                break;
            }
        }
        Err(failure.context("could not identify a NORbert bitstream"))
    }

    async fn read_identity(&mut self, tag: u8) -> Result<Identity> {
        const REPLY: usize = 2 * WORD;
        const MAX_NOISE: usize = 1024;
        let deadline = Instant::now() + IDENTIFY_TIMEOUT;
        let mut seen = Vec::new();
        let ended = loop {
            let mut chunk = [0; 64];
            match self.transport.read(&mut chunk).await {
                Ok(count) => seen.extend_from_slice(&chunk[..count]),
                Err(error) => break Err(error),
            }
            let found = seen.windows(REPLY).find_map(|reply| {
                let (identity, rest) = Identity::read_from_prefix(reply).ok()?;
                let status = Status::read_from_bytes(rest).ok()?;
                (identity.is_norbert() && status.marker == BUS_STATUS && status.tag == tag)
                    .then_some(identity)
            });
            if let Some(identity) = found {
                return Ok(identity);
            }
            if seen.len() > MAX_NOISE || Instant::now() >= deadline {
                break Ok(());
            }
        };
        // Tell an old bitstream apart from silence and noise.
        seen.retain(|&byte| byte != 0x00 && byte != 0xff);
        if let [version @ 3..PROTOCOL_VERSION] = seen[..] {
            return Ok(Identity::legacy(version));
        }
        ended?;
        bail!("no valid answer in {} bytes", seen.len())
    }

    async fn read_exact(&mut self, buffer: &mut [u8]) -> Result<()> {
        // The deadline bounds the wait. Empty reads take about 1ms on the
        // FT245 (latency timer) and up to the port timeout on the UART, so the
        // count only stops a transport that returns nothing without waiting
        // from spinning until the deadline.
        const MAX_EMPTY_READS: usize = 100_000;
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut offset = 0;
        let mut empty_reads = 0;

        while offset < buffer.len() {
            let count = self.transport.read(&mut buffer[offset..]).await?;
            if count == 0 {
                empty_reads += 1;
                if empty_reads >= MAX_EMPTY_READS || Instant::now() >= deadline {
                    bail!(
                        "transport made no read progress: received {offset} of {} bytes",
                        buffer.len()
                    );
                }
                continue;
            }
            if count > buffer.len() - offset {
                bail!("transport returned more bytes than requested");
            }
            offset += count;
            empty_reads = 0;
        }
        Ok(())
    }

    // -------------------------------------------------------------------
    // Bus transactions
    // -------------------------------------------------------------------

    fn header(&mut self, op: u8, address: u32, bytes: usize) -> Result<Header> {
        let words = u16::try_from(bytes / WORD)
            .ok()
            .filter(|&words| words != 0 && bytes.is_multiple_of(WORD))
            .context("transfers are 1 to 65535 whole words")?;
        self.next_tag = self.next_tag.wrapping_add(1);
        Ok(Header::new(op, self.next_tag, address, words))
    }

    fn check_status(header: &Header, reply: &[u8], what: &str) -> Result<()> {
        match Status::read_from_bytes(reply) {
            Ok(status) if status.marker == BUS_STATUS && status.tag == header.tag => {
                if status.refused != 0 {
                    return Err(Refusal(what.to_owned()).into());
                }
                Ok(())
            }
            _ => bail!("{what}: lost synchronization, reply ends in {reply:02x?}"),
        }
    }

    async fn bus_read(&mut self, address: u32, bytes: usize, what: &str) -> Result<Vec<u8>> {
        self.identify().await?;
        let header = self.header(BUS_READ, address, bytes)?;
        self.transport.write_all(header.as_bytes()).await?;
        let mut reply = vec![0; bytes + WORD];
        self.read_exact(&mut reply)
            .await
            .with_context(|| what.to_owned())?;
        Self::check_status(&header, &reply[bytes..], what)?;
        reply.truncate(bytes);
        Ok(reply)
    }

    async fn bus_write(&mut self, address: u32, data: &[u8], what: &str) -> Result<()> {
        self.identify().await?;
        let header = self.header(BUS_WRITE, address, data.len())?;
        let mut request = Vec::with_capacity(WORD + data.len());
        request.extend_from_slice(header.as_bytes());
        request.extend_from_slice(data);
        self.transport.write_all(&request).await?;
        let mut reply = [0; WORD];
        self.read_exact(&mut reply)
            .await
            .with_context(|| what.to_owned())?;
        Self::check_status(&header, &reply, what)
    }

    async fn read_registers(&mut self, first: u8, count: usize, what: &str) -> Result<Vec<u64>> {
        let bytes = self
            .bus_read(REG_BASE + u32::from(first), count * WORD, what)
            .await?;
        let words = bytes.as_chunks().0.iter();
        Ok(words.map(|word| u64::from_le_bytes(*word)).collect())
    }

    async fn read_register(&mut self, register: u8, what: &str) -> Result<u64> {
        Ok(self.read_registers(register, 1, what).await?[0])
    }

    async fn write_registers(&mut self, first: u8, values: &[u64], what: &str) -> Result<()> {
        let bytes: Vec<u8> = values
            .iter()
            .flat_map(|value| value.to_le_bytes())
            .collect();
        self.bus_write(REG_BASE + u32::from(first), &bytes, what)
            .await
    }

    pub(crate) async fn start_emulation(&mut self) -> Result<()> {
        self.write_registers(REG_RUN, &[1], "start").await
    }

    /// Stop, and wait until what the target already started has finished.
    pub(crate) async fn stop_emulation(&mut self) -> Result<()> {
        self.write_registers(REG_RUN, &[0], "stop").await?;
        let deadline = Instant::now() + DRAIN_TIMEOUT;
        while self.read_register(REG_STATUS, "stop").await? & STATUS_BUSY != 0 {
            if Instant::now() >= deadline {
                bail!("stop: the target's last operation did not finish");
            }
        }
        Ok(())
    }

    pub(crate) async fn status(&mut self) -> Result<bool> {
        Ok(self.read_register(REG_STATUS, "status").await? & STATUS_RUNNING != 0)
    }

    /// Returns whether emulation was running.
    pub(crate) async fn prepare_stopped(&mut self) -> Result<bool> {
        let was_running = self.status().await?;
        // Also waits for the drain when somebody else just stopped it.
        self.stop_emulation().await?;
        Ok(was_running)
    }

    pub(crate) async fn finish_stopped<T>(
        &mut self,
        was_running: bool,
        operation: Result<T>,
    ) -> Result<T> {
        let restoration = if was_running {
            self.start_emulation().await
        } else {
            Ok(())
        };
        match (operation, restoration) {
            (Ok(value), Ok(())) => Ok(value),
            (Ok(_), Err(error)) => {
                Err(error.context("operation completed, but emulation could not be resumed"))
            }
            (Err(error), Ok(())) => Err(error),
            (Err(error), Err(resume_error)) => Err(error.context(format!(
                "emulation also could not be resumed: {resume_error:#}"
            ))),
        }
    }

    /// Resume SPI emulation only when a mutating operation succeeds.
    /// Failed or cancelled writes leave emulation stopped so the target
    /// cannot read partial or unverified flash data.
    pub(crate) async fn finish_stopped_on_success<T>(
        &mut self,
        was_running: bool,
        operation: Result<T>,
    ) -> Result<T> {
        let value = operation?;
        if was_running {
            self.start_emulation()
                .await
                .context("operation completed, but emulation could not be resumed")?;
        }
        Ok(value)
    }

    pub(crate) async fn check_dram_range(
        &mut self,
        address: u32,
        length: usize,
        what: &str,
    ) -> Result<()> {
        let max_bytes = self.identify().await?.dram_bytes();
        let end = u64::from(address) + length as u64;
        if end > max_bytes {
            bail!(
                "{what} range 0x{address:08x}..0x{end:08x} exceeds {} MiB SDRAM backing store",
                max_bytes / (1024 * 1024)
            );
        }
        Ok(())
    }

    pub(crate) async fn read(&mut self, address: u32, length: u32) -> Result<Vec<u8>> {
        self.read_with_progress(address, length, |_| Ok(())).await
    }

    pub(crate) async fn read_with_progress(
        &mut self,
        address: u32,
        length: u32,
        mut progress: impl FnMut(usize) -> Result<()>,
    ) -> Result<Vec<u8>> {
        self.check_dram_range(address, length as usize, "read")
            .await?;
        let mut result = Vec::new();
        result
            .try_reserve_exact(length as usize)
            .context("failed to reserve read result buffer")?;
        self.read_chunks(address, length, |_, chunk| {
            result.extend_from_slice(chunk);
            progress(chunk.len())
        })
        .await?;
        Ok(result)
    }

    pub(crate) async fn read_chunks(
        &mut self,
        address: u32,
        length: u32,
        mut on_chunk: impl FnMut(u32, &[u8]) -> Result<()>,
    ) -> Result<()> {
        self.check_dram_range(address, length as usize, "read")
            .await?;
        let was_running = self.prepare_stopped().await?;
        let operation = self.read_raw_chunks(address, length, &mut on_chunk).await;
        self.finish_stopped(was_running, operation).await
    }

    #[cfg(feature = "cli")]
    pub(crate) async fn read_raw_with_progress(
        &mut self,
        address: u32,
        length: u32,
        mut progress: impl FnMut(usize) -> Result<()>,
    ) -> Result<Vec<u8>> {
        let mut result = Vec::with_capacity(length as usize);
        self.read_raw_chunks(address, length, |_, chunk| {
            result.extend_from_slice(chunk);
            progress(chunk.len())
        })
        .await?;
        Ok(result)
    }

    pub(crate) async fn read_raw_chunks(
        &mut self,
        address: u32,
        length: u32,
        mut on_chunk: impl FnMut(u32, &[u8]) -> Result<()>,
    ) -> Result<()> {
        self.check_dram_range(address, length as usize, "read")
            .await?;
        let mut current = address;
        let mut remaining = length as usize;

        let start_offset = (current % 8) as usize;
        if start_offset != 0 {
            let block = self.read_block(current - start_offset as u32, 8).await?;
            let count = (8 - start_offset).min(remaining);
            on_chunk(current, &block[start_offset..start_offset + count])?;
            current += count as u32;
            remaining -= count;
        }

        let aligned = remaining / 8 * 8;
        let pipelined = self
            .transfer(current, Blocks::Read(aligned), &mut on_chunk)
            .await;
        if let Some(result) = pipelined {
            result?;
            current += aligned as u32;
            remaining -= aligned;
        }

        while remaining >= 8 {
            let count = self.read_block_size.min(remaining / 8 * 8);
            let block = self.read_block(current, count).await?;
            on_chunk(current, &block)?;
            current += count as u32;
            remaining -= count;
        }

        if remaining != 0 {
            let block = self.read_block(current, 8).await?;
            on_chunk(current, &block[..remaining])?;
        }
        Ok(())
    }

    pub(crate) async fn write(&mut self, address: u32, data: &[u8]) -> Result<()> {
        self.write_with_progress(address, data, |_| Ok(())).await
    }

    pub(crate) async fn begin_write(
        &mut self,
        address: u32,
        length: usize,
    ) -> Result<WriteSession<'_>> {
        if length == 0 {
            bail!("no data to write");
        }
        self.check_dram_range(address, length, "write").await?;
        let was_running = self.prepare_stopped().await?;
        Ok(WriteSession {
            device: self,
            next_address: address,
            remaining: length,
            was_running,
        })
    }

    pub(crate) async fn write_with_progress(
        &mut self,
        address: u32,
        data: &[u8],
        mut progress: impl FnMut(usize) -> Result<()>,
    ) -> Result<()> {
        let mut session = self.begin_write(address, data.len()).await?;
        let operation = session.write_chunk(data, &mut progress).await;
        session.finish(operation).await
    }

    pub(crate) async fn write_raw_with_progress(
        &mut self,
        address: u32,
        data: &[u8],
        mut progress: impl FnMut(usize) -> Result<()>,
    ) -> Result<()> {
        if data.is_empty() {
            bail!("no data to write");
        }
        self.check_dram_range(address, data.len(), "write").await?;

        let mut current_address = address;
        let mut remaining = data;
        let mut operation_number = 0usize;
        let start_offset = (address % 8) as usize;
        let initial_bytes = if start_offset == 0 {
            0
        } else {
            (8 - start_offset).min(data.len())
        };
        let bytes_after_initial = data.len() - initial_bytes;
        let aligned_bytes = bytes_after_initial / 8 * 8;
        let total_operations = usize::from(initial_bytes != 0)
            + aligned_bytes.div_ceil(self.write_block_size)
            + usize::from(bytes_after_initial != aligned_bytes);

        if start_offset != 0 {
            let aligned_address = current_address - start_offset as u32;
            let count = (8 - start_offset).min(remaining.len());
            let mut burst = self.read_block(aligned_address, 8).await?;
            burst[start_offset..start_offset + count].copy_from_slice(&remaining[..count]);
            self.write_block(aligned_address, &burst).await?;
            current_address += count as u32;
            remaining = &remaining[count..];
            progress(count)?;
            operation_number += 1;
        }

        let aligned = &remaining[..remaining.len() / 8 * 8];
        let pipelined = self
            .transfer(current_address, Blocks::Write(aligned), &mut |_, block| {
                progress(block.len())
            })
            .await;
        if let Some(result) = pipelined {
            result?;
            current_address += aligned.len() as u32;
            remaining = &remaining[aligned.len()..];
        }

        while remaining.len() >= 8 {
            let count = self.write_block_size.min(remaining.len() / 8 * 8);
            self.write_block(current_address, &remaining[..count])
                .await
                .with_context(|| {
                    format!(
                        "operation {}/{} at address 0x{:06x}",
                        operation_number + 1,
                        total_operations.max(operation_number + 1),
                        current_address
                    )
                })?;
            current_address += count as u32;
            remaining = &remaining[count..];
            progress(count)?;
            operation_number += 1;
        }

        if !remaining.is_empty() {
            let mut burst = self.read_block(current_address, 8).await?;
            burst[..remaining.len()].copy_from_slice(remaining);
            self.write_block(current_address, &burst).await?;
            progress(remaining.len())?;
        }
        Ok(())
    }

    /// Controller-compatible configuration validates all metadata before any transport I/O.
    /// Configuration failures intentionally leave emulation stopped.
    pub(crate) async fn configure_chip(
        &mut self,
        chip: &crate::chip::FlashChip,
        state: ChipState,
    ) -> Result<()> {
        use crate::chip::FlashChipExt;
        let profile = ChipProfile::build(chip, state)?;
        let sfdp = crate::sfdp::generate_sfdp(chip)?;
        let mut jedec = chip.jedec_id_bytes();
        // Opcode 15 returns manufacturer + the legacy one-byte device ID.
        if profile.as_bytes()[11] & 64 != 0 {
            jedec[1] = chip.jedec_device as u8;
            jedec[2] = 0;
        }
        let config = NorConfig::new(
            jedec,
            chip.total_size,
            chip.supports_4byte(),
            &sfdp,
            Some(&profile),
        )?;
        self.configure_nor(chip.total_size, &config).await
    }

    /// Explicit generic configuration, without chip-specific guarantees.
    pub(crate) async fn configure(
        &mut self,
        jedec_id: [u8; 3],
        total_size: u32,
        supports_4byte: bool,
        sfdp_table: &[u8],
    ) -> Result<()> {
        let config = NorConfig::new(jedec_id, total_size, supports_4byte, sfdp_table, None)?;
        self.configure_nor(total_size, &config).await
    }

    async fn configure_nor(&mut self, total_size: u32, config: &NorConfig) -> Result<()> {
        self.check_dram_range(0, total_size as usize, "chip")
            .await?;
        let was_running = self.prepare_stopped().await?;
        let operation = self.write_nor_config(config).await;
        self.finish_stopped_on_success(was_running, operation).await
    }

    async fn write_nor_config(&mut self, config: &NorConfig) -> Result<()> {
        self.write_registers(REG_ERASE, &config.tables, "chip tables")
            .await?;
        self.write_registers(REG_NOR_CHIP, &config.chip, "chip configuration")
            .await
    }

    pub(crate) async fn set_hold(&mut self, enabled: bool) -> Result<()> {
        self.write_registers(REG_HOLD, &[u64::from(enabled)], "hold control")
            .await
    }

    /// Read and clear the sticky SDRAM prefetch fault flags.
    pub(crate) async fn prefetch_faults(&mut self) -> Result<PrefetchFaults> {
        let faults = self
            .read_register(REG_FAULTS, "prefetch diagnostics")
            .await?;
        Ok(PrefetchFaults::from_register(faults))
    }

    pub(crate) async fn get_mode(&mut self) -> Result<EmulationMode> {
        let status = self.read_register(REG_STATUS, "mode query").await?;
        Ok(if status & STATUS_MODE_SD != 0 {
            EmulationMode::Sd
        } else {
            EmulationMode::Nor
        })
    }

    pub(crate) async fn set_mode(&mut self, mode: EmulationMode) -> Result<()> {
        if mode == EmulationMode::Sd {
            self.require_sd_card().await?;
        }
        self.write_registers(
            REG_MODE,
            &[u64::from(mode == EmulationMode::Sd)],
            "set mode",
        )
        .await
        .map_err(|error| Refusal::explain(error, "stop emulation before switching modes"))
    }

    async fn require_sd_card(&mut self) -> Result<()> {
        if !self.identify().await?.sd_card() {
            bail!("this board does not support SD card emulation");
        }
        Ok(())
    }

    pub(crate) async fn configure_sd(
        &mut self,
        sectors: u32,
        readonly: bool,
        hs_enable: bool,
        fall_launch: bool,
    ) -> Result<()> {
        let value = sd_config(sectors, readonly, hs_enable, fall_launch).with_context(|| {
            format!(
                "SD sector count {sectors} must be 0 (full RAM) or a multiple of {SD_SECTOR_GRANULARITY} in {SD_SECTOR_GRANULARITY}..={MAX_SD_SECTORS}"
            )
        })?;
        self.require_sd_card().await?;
        self.write_registers(REG_SD_CONFIG, &[value], "SD config")
            .await
            .map_err(|error| Refusal::explain(error, "stop emulation before configuring the card"))
    }

    pub(crate) async fn log_start(&mut self) -> Result<()> {
        self.write_registers(REG_LOG_ENABLE, &[1], "log start")
            .await
    }

    pub(crate) async fn log_stop(&mut self) -> Result<()> {
        self.write_registers(REG_LOG_ENABLE, &[0], "log stop").await
    }

    /// Take the oldest log records, at most a window's worth.
    pub(crate) async fn log_poll(&mut self) -> Result<Vec<u64>> {
        const POLL: usize = LOG_WINDOW / 4;
        let mut records = self.read_registers(REG_LOG, POLL, "log poll").await?;
        records.retain(|&record| record != 0);
        Ok(records)
    }

    /// Stop activity logging and take everything that was still buffered.
    pub(crate) async fn log_stop_and_drain(&mut self) -> Result<Vec<u64>> {
        /// More than the FPGA can hold (`src/logger.v`).
        const MAX_BUFFERED: usize = 1024;
        self.log_stop().await?;
        let mut drained = Vec::new();
        while drained.len() < MAX_BUFFERED {
            let records = self.log_poll().await?;
            if records.is_empty() {
                break;
            }
            drained.extend(records);
        }
        Ok(drained)
    }

    pub(crate) async fn toctou_set(
        &mut self,
        index: u8,
        start: u32,
        mask: u32,
        replace: u32,
    ) -> Result<()> {
        let entry = trap_entry(start, mask, replace)
            .filter(|_| index < 4)
            .context("TOCTOU index must be 0-3 and addresses must fit in 24 bits")?;
        self.write_registers(REG_TRAPS + 2 * index, &entry, "TOCTOU set")
            .await
    }

    pub(crate) async fn toctou_control(&mut self, index: u8, control: TrapControl) -> Result<()> {
        let bits = control.bits(index).context("TOCTOU index must be 0-3")?;
        self.write_registers(REG_TRAP_CTL, &[bits], "TOCTOU control")
            .await
    }

    pub(crate) async fn toctou_reset_all(&mut self) -> Result<()> {
        self.write_registers(REG_TRAP_CTL, &[TrapControl::ALL_OFF], "TOCTOU reset-all")
            .await
    }

    pub(crate) async fn card_state(&mut self) -> Result<CardState> {
        let value = self.read_register(REG_CARD, "TF card").await?;
        CardState::from_register(value).with_context(|| format!("unknown card state {value:#x}"))
    }

    /// Put a recording on the board's TF card, and emulate what it says.
    /// `progress` gets what is being done, and a percentage.
    pub(crate) async fn save_to_card(
        &mut self,
        recording: &[u8],
        mut progress: impl FnMut(&'static str, u8),
    ) -> Result<()> {
        if self.card_state().await? == CardState::None {
            bail!("this board cannot use a TF card");
        }
        // Also ends what the firmware is doing with the card.
        self.stop_emulation().await?;
        let mut sent = 0;
        self.write_raw_with_progress(0, recording, |bytes| {
            sent += bytes;
            progress(
                "Sending",
                (sent as u64 * 100 / recording.len() as u64) as u8,
            );
            Ok(())
        })
        .await?;
        let sectors = (recording.len() / crate::boot::SECTOR) as u32;
        self.use_card(CardRequest::Save(sectors), |percent| {
            progress("Saving", percent)
        })
        .await?;
        self.use_card(CardRequest::Play, |percent| progress("Loading", percent))
            .await
    }

    /// Have the firmware do something with the TF card, and wait for it.
    pub(crate) async fn use_card(
        &mut self,
        request: CardRequest,
        mut progress: impl FnMut(u8),
    ) -> Result<()> {
        while let CardState::Busy { .. } = self.card_state().await? {
            pause(CARD_POLL).await;
        }
        self.write_registers(REG_CARD, &[request.to_register()], "TF card")
            .await?;
        loop {
            match self.card_state().await? {
                CardState::Busy { percent } => progress(percent),
                CardState::Done => return Ok(()),
                CardState::Failed(error) => bail!(card_error(error)),
                state => bail!("the board gave up on the TF card: {state:?}"),
            }
            pause(CARD_POLL).await;
        }
    }

    /// Move whole words in several requests at once, if the transport can.
    /// `on_block` gets the address and the data of each block that is done.
    async fn transfer(
        &mut self,
        address: u32,
        blocks: Blocks<'_>,
        on_block: &mut dyn FnMut(u32, &[u8]) -> Result<()>,
    ) -> Option<Result<()>> {
        let (op, what, length, block) = match blocks {
            Blocks::Read(length) => (BUS_READ, "read", length, self.read_block_size),
            Blocks::Write(data) => (BUS_WRITE, "write", data.len(), self.write_block_size),
        };
        if length == 0 {
            return None;
        }
        // Everything about a block follows from where it starts.
        let range = |start: usize| start..length.min(start + block);
        let header = |start: usize| {
            let at = (address as usize + start) / WORD;
            let words = range(start).len() / WORD;
            Header::new(op, (start / block) as u8, at as u32, words as u16)
        };
        let mut requests = (0..length).step_by(block).map(|start| {
            let mut request = header(start).as_bytes().to_vec();
            if let Blocks::Write(data) = blocks {
                request.extend_from_slice(&data[range(start)]);
            }
            request
        });
        let mut starts = (0..length).step_by(block);
        self.transport
            .exchange(&mut requests, &mut |reply| {
                let start = starts.next().context("more replies than requests")?;
                let (data, status) = reply
                    .split_last_chunk::<WORD>()
                    .context("reply without a status")?;
                Self::check_status(&header(start), status, what)?;
                let data = match blocks {
                    Blocks::Read(_) => data,
                    Blocks::Write(written) => &written[range(start)],
                };
                on_block(address + start as u32, data)
            })
            .await
    }

    async fn read_block(&mut self, address: u32, length: usize) -> Result<Vec<u8>> {
        if length == 0
            || length > self.read_block_size
            || !address.is_multiple_of(8)
            || !length.is_multiple_of(8)
        {
            bail!(
                "read block must be 8-byte aligned and at most {} bytes",
                self.read_block_size
            );
        }
        self.bus_read(address / WORD as u32, length, "read").await
    }

    async fn write_block(&mut self, address: u32, data: &[u8]) -> Result<()> {
        if data.is_empty()
            || data.len() > self.write_block_size
            || !address.is_multiple_of(8)
            || !data.len().is_multiple_of(8)
        {
            bail!(
                "write block must be 8-byte aligned and at most {} bytes",
                self.write_block_size
            );
        }
        self.bus_write(address / WORD as u32, data, "write").await
    }
}

#[maybe_async::maybe_async(?Send)]
impl WriteSession<'_> {
    pub(crate) async fn write_chunk(
        &mut self,
        data: &[u8],
        mut progress: impl FnMut(usize) -> Result<()>,
    ) -> Result<()> {
        if data.is_empty() {
            bail!("write chunk is empty");
        }
        if data.len() > self.remaining {
            bail!(
                "write chunk contains {} bytes, but only {} remain",
                data.len(),
                self.remaining
            );
        }

        self.device
            .write_raw_with_progress(self.next_address, data, &mut progress)
            .await?;
        self.next_address += data.len() as u32;
        self.remaining -= data.len();
        Ok(())
    }

    pub(crate) async fn finish(self, operation: Result<()>) -> Result<()> {
        let operation = operation.and_then(|()| {
            if self.remaining == 0 {
                Ok(())
            } else {
                bail!("write ended with {} bytes remaining", self.remaining)
            }
        });
        self.device
            .finish_stopped_on_success(self.was_running, operation)
            .await
    }
}

#[cfg(feature = "cli")]
impl FlashDevice {
    /// Load is the one operation whose natural end state is running, even if
    /// the emulator was stopped before the operation. If loading or
    /// verification fails, emulation is intentionally left stopped so the
    /// target does not boot from partial or unverified data.
    pub(crate) fn with_emulation_then_start<F, R>(&mut self, operation: F) -> Result<R>
    where
        F: FnOnce(&mut Self) -> Result<R>,
    {
        eprintln!("Stopping emulation...");
        self.stop_emulation()?;
        let value = operation(self)?;
        self.start_emulation()
            .context("load completed, but emulation could not be started")?;
        eprintln!("Emulation started; target can now read the loaded data.");
        Ok(value)
    }
}

#[cfg(all(test, feature = "cli"))]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;

    /// What the device answers to one request.
    enum Answer {
        Words(Vec<u64>),
        /// Arrives only once the next request was sent.
        Late(Vec<u64>),
        Done,
        Refused,
    }
    use Answer::*;

    const ID: u64 = (ID_MAGIC as u64) << 32 | 64 << 16 | PROTOCOL_VERSION as u64;

    /// `(op, address, payload words)` of every request sent.
    type Requests = Rc<RefCell<Vec<(u8, u32, usize)>>>;

    struct ScriptedTransport {
        answers: VecDeque<Answer>,
        reads: VecDeque<u8>,
        late: Vec<u8>,
        requests: Requests,
    }

    /// A device that has just been opened; identification is answered first.
    fn device(answers: impl IntoIterator<Item = Answer>) -> (FlashDevice, Requests) {
        let requests = Requests::default();
        let transport = ScriptedTransport {
            answers: [Words(vec![ID])].into_iter().chain(answers).collect(),
            reads: VecDeque::new(),
            late: Vec::new(),
            requests: requests.clone(),
        };
        (FlashDevice::new(transport, ConnectionKind::Ft245), requests)
    }

    #[maybe_async::maybe_async(?Send)]
    impl Transport for ScriptedTransport {
        async fn write_all(&mut self, data: &[u8]) -> Result<()> {
            // Identification, and nothing else, puts a word of zeros first.
            let padded = data.strip_prefix(&[0; WORD]);
            let (header, payload) = Header::read_from_prefix(padded.unwrap_or(data)).unwrap();
            let identification = header.address.get() == REG_BASE + u32::from(REG_ID);
            assert_eq!(padded.is_some(), identification);
            self.reads.extend(self.late.drain(..));
            self.requests.borrow_mut().push((
                header.op,
                header.address.get(),
                payload.len() / WORD,
            ));
            let Some(answer) = self.answers.pop_front() else {
                return Ok(());
            };
            let refused = matches!(answer, Refused).into();
            let late = matches!(answer, Late(_));
            let mut reply = Vec::new();
            if let Words(words) | Late(words) = answer {
                reply.extend(words.iter().flat_map(|word| word.to_le_bytes()));
            }
            let status = Status {
                marker: BUS_STATUS,
                tag: header.tag,
                refused,
                reserved: [0; 5],
            };
            reply.extend(status.as_bytes());
            if late {
                self.late = reply;
            } else {
                self.reads.extend(reply);
            }
            Ok(())
        }

        async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
            let count = buffer.len().min(self.reads.len());
            for (slot, byte) in buffer.iter_mut().zip(self.reads.drain(..count)) {
                *slot = byte;
            }
            Ok(count)
        }

        async fn disconnect(&mut self) -> Result<()> {
            Ok(())
        }

        fn is_connected(&self) -> bool {
            true
        }
    }

    const RUN: (u8, u32, usize) = (BUS_WRITE, REG_BASE + REG_RUN as u32, 1);
    const STATUS: (u8, u32, usize) = (BUS_READ, REG_BASE + REG_STATUS as u32, 0);
    const READ_0: (u8, u32, usize) = (BUS_READ, 0, 0);
    const WRITE_0: (u8, u32, usize) = (BUS_WRITE, 0, 1);

    fn sent(requests: &Requests) -> Vec<(u8, u32, usize)> {
        requests.borrow()[1..].to_vec()
    }

    #[test]
    fn late_identification_does_not_desynchronize_the_next_request() {
        let transport = ScriptedTransport {
            answers: [Late(vec![ID]), Words(vec![ID]), Done].into(),
            reads: VecDeque::new(),
            late: Vec::new(),
            requests: Requests::default(),
        };
        let mut device = FlashDevice::new(transport, ConnectionKind::Uart);
        device.identify().unwrap();
        device.set_hold(true).unwrap();
    }

    #[test]
    fn only_refusals_get_a_hint() {
        let (mut refused, _) = device([Refused]);
        let error = refused.set_mode(EmulationMode::Nor).unwrap_err();
        assert!(format!("{error:#}").contains("stop emulation"));
        let (mut silent, _) = device([]);
        let error = silent.set_mode(EmulationMode::Nor).unwrap_err();
        assert!(!format!("{error:#}").contains("stop emulation"));
    }

    #[test]
    fn identification_skips_noise_and_names_old_bitstreams() {
        let mut reads = VecDeque::from([0xff, 0x00, 0x62]);
        reads.extend(ID.to_le_bytes());
        reads.extend([BUS_STATUS, IDENTIFY_TAGS[0], 0, 0, 0, 0, 0, 0]);
        let transport = |reads: VecDeque<u8>| ScriptedTransport {
            answers: VecDeque::new(),
            reads,
            late: Vec::new(),
            requests: Requests::default(),
        };
        let mut noisy = FlashDevice::new(transport(reads), ConnectionKind::Uart);
        let identity = noisy.identify().unwrap();
        assert_eq!(identity.dram_bytes(), 64 << 20);
        assert!(!identity.sd_card());

        let mut old = FlashDevice::new(transport([0xff, 10].into()), ConnectionKind::Uart);
        let error = old.identify().unwrap_err().to_string();
        assert!(error.contains("speaks protocol 10"), "{error}");
    }

    #[test]
    fn out_of_range_access_is_never_sent() {
        let (mut device, requests) = device([]);
        let error = device.read(64 << 20, 1).unwrap_err().to_string();
        assert!(error.contains("exceeds 64 MiB SDRAM"));
        assert!(device.write((64 << 20) - 1, &[0; 2]).is_err());
        assert!(sent(&requests).is_empty());
    }

    #[test]
    fn a_silent_device_fails_instead_of_hanging() {
        let (mut device, _) = device([Words(vec![0])]);
        let error = format!("{:#}", device.bus_read(0, 16, "read").unwrap_err());
        assert!(error.contains("no read progress"), "{error}");
    }

    #[test]
    fn reads_stop_a_running_emulator_wait_for_the_drain_and_resume() {
        let busy = STATUS_BUSY;
        let answers = [
            Words(vec![STATUS_RUNNING | busy]),
            Done,
            Words(vec![busy]),
            Words(vec![0]),
            Words(vec![0x1716151413121110]),
            Done,
        ];
        let (mut running, requests) = device(answers);
        assert_eq!(running.read(1, 3).unwrap(), [0x11, 0x12, 0x13]);
        assert_eq!(sent(&requests), [STATUS, RUN, STATUS, STATUS, READ_0, RUN]);

        // Cancelling still resumes: nothing was changed.
        let answers = [
            Words(vec![STATUS_RUNNING]),
            Done,
            Words(vec![0]),
            Words(vec![0]),
            Done,
        ];
        let (mut cancelled, requests) = device(answers);
        let error = cancelled.read_chunks(0, 8, |_, _| bail!("cancelled"));
        assert!(error.unwrap_err().to_string().contains("cancelled"));
        assert_eq!(sent(&requests).last(), Some(&RUN));
    }

    #[test]
    fn failed_or_cancelled_writes_leave_emulation_stopped() {
        let start = || [Words(vec![STATUS_RUNNING]), Done, Words(vec![0])];
        let (mut cancelled, requests) = device(start().into_iter().chain([Done]));
        let mut session = cancelled.begin_write(0, 16).unwrap();
        session.write_chunk(&[0xaa; 8], |_| Ok(())).unwrap();
        assert!(session.finish(Err(anyhow::anyhow!("cancelled"))).is_err());
        assert_eq!(sent(&requests), [STATUS, RUN, STATUS, WRITE_0]);

        let (mut refused, requests) = device(start().into_iter().chain([Refused]));
        let error = refused.write(0, &[0xaa; 8]).unwrap_err();
        assert!(format!("{error:#}").contains("refused"));
        assert_eq!(sent(&requests), [STATUS, RUN, STATUS, WRITE_0]);
    }

    #[test]
    fn load_starts_emulation_only_after_success() {
        let load = |device: &mut FlashDevice, verify: bool| {
            device.with_emulation_then_start(|device| {
                device.write_raw_with_progress(0, &[0x55; 8], |_| Ok(()))?;
                anyhow::ensure!(verify, "verification failed");
                Ok(())
            })
        };
        let stop = || [Done, Words(vec![0])];

        let (mut good, requests) = device(stop().into_iter().chain([Done, Done]));
        load(&mut good, true).unwrap();
        assert_eq!(sent(&requests), [RUN, STATUS, WRITE_0, RUN]);

        for (write, verify) in [(Refused, true), (Done, false)] {
            let (mut bad, requests) = device(stop().into_iter().chain([write]));
            assert!(load(&mut bad, verify).is_err());
            assert_eq!(sent(&requests), [RUN, STATUS, WRITE_0]);
        }

        let (mut stuck, _) = device(stop().into_iter().chain([Done, Refused]));
        let error = load(&mut stuck, true).unwrap_err().to_string();
        assert!(error.contains("load completed, but emulation could not be started"));
    }

    fn catalog_chip() -> crate::chip::FlashChip {
        crate::chip::find_chip_by_name(&crate::chip::ChipDatabase::new(), "W25Q128.V")
            .unwrap()
            .clone()
    }

    #[test]
    fn unsupported_chips_and_states_are_rejected_before_any_io() {
        type Mutation = fn(&mut crate::chip::FlashChip);
        let mutations: [Mutation; 5] = [
            |chip| chip.total_size = 384,
            |chip| chip.page_size = 512,
            |chip| chip.page_size = 0,
            |chip| chip.erase_blocks[0].regions[0].count -= 1,
            |chip| {
                chip.erase_blocks = (0xd0..=0xd4)
                    .map(|op| crate::chip::EraseBlock::with_count(op, 4096, 4096))
                    .collect()
            },
        ];
        for mutate in mutations {
            let mut chip = catalog_chip();
            mutate(&mut chip);
            let (mut device, requests) = device([]);
            assert!(device.configure_chip(&chip, ChipState::default()).is_err());
            assert!(requests.borrow().is_empty());
        }
        for state in [
            ChipState {
                sr1: Some(3),
                ..Default::default()
            },
            ChipState {
                protected: Some(true),
                ..Default::default()
            },
        ] {
            let (mut device, requests) = device([]);
            assert!(device.configure_chip(&catalog_chip(), state).is_err());
            assert!(requests.borrow().is_empty());
        }
    }

    #[test]
    fn configuration_commits_last_and_resumes_only_on_success() {
        const TABLES: (u8, u32, usize) = (BUS_WRITE, REG_BASE + REG_ERASE as u32, 48);
        const CHIP: (u8, u32, usize) = (BUS_WRITE, REG_BASE + REG_NOR_CHIP as u32, 7);
        for (status, resumes) in [(STATUS_RUNNING, true), (0, false)] {
            let answers = [Words(vec![status]), Done, Words(vec![0]), Done, Done, Done];
            let (mut device, requests) = device(answers);
            device
                .configure_chip(&catalog_chip(), ChipState::default())
                .unwrap();
            let mut expected = vec![STATUS, RUN, STATUS, TABLES, CHIP];
            expected.extend(resumes.then_some(RUN));
            assert_eq!(sent(&requests), expected);
        }
        let answers = [
            Words(vec![STATUS_RUNNING]),
            Done,
            Words(vec![0]),
            Done,
            Refused,
        ];
        let (mut device, requests) = device(answers);
        assert!(
            device
                .configure_chip(&catalog_chip(), ChipState::default())
                .is_err()
        );
        assert_eq!(sent(&requests).last(), Some(&CHIP));
    }

    #[test]
    fn stopping_the_log_takes_what_was_buffered() {
        let answers = [
            Done,
            Words([vec![7; 32]].concat()),
            Words([vec![8; 5], vec![0; 27]].concat()),
            Words(vec![0; 32]),
        ];
        let (mut device, _) = device(answers);
        let records = device.log_stop_and_drain().unwrap();
        assert_eq!(records, [vec![7; 32], vec![8; 5]].concat());
    }
}
