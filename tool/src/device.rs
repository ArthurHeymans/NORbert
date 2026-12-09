use crate::protocol::*;
use anyhow::{Context, Result, bail};
use std::mem::size_of;
use web_time::{Duration, Instant};
use zerocopy::IntoBytes;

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
#[cfg(feature = "cli")]
const ETHERNET_BLOCK_SIZE: usize = 1_440; // 180 x 8-byte DDR bursts; fits in 1500B MTU UDP datagram
#[cfg(feature = "wasm")]
const WEBSOCKET_READ_BLOCK_SIZE: usize = 2_048;
#[cfg(feature = "wasm")]
const WEBSOCKET_WRITE_BLOCK_SIZE: usize = 1_024;
const MAX_WRITE_BLOCK_SIZE: usize = 16_384;
pub(crate) const SDRAM_SIZE_BYTES: u64 = 64 * 1024 * 1024;
#[cfg(any(feature = "ftdi", feature = "wasm", feature = "cli", test))]
pub(crate) const DDR3_SIZE_BYTES: u64 = 128 * 1024 * 1024;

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
            _ => MAX_WRITE_BLOCK_SIZE,
        }
    }

    fn ram_size_bytes(self) -> u64 {
        match self {
            #[cfg(any(feature = "ftdi", feature = "wasm", test))]
            Self::Ft245 => SDRAM_SIZE_BYTES,
            #[cfg(any(feature = "ftdi", feature = "wasm", test))]
            Self::UsbBulk => DDR3_SIZE_BYTES,
            #[cfg(feature = "cli")]
            Self::Ethernet => DDR3_SIZE_BYTES,
            #[cfg(feature = "wasm")]
            Self::WebSocket => DDR3_SIZE_BYTES,
            Self::Uart => SDRAM_SIZE_BYTES,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct ProtocolCapabilities {
    pub(crate) version: u8,
    pub(crate) emulation_control: bool,
    pub(crate) hold_control: bool,
    pub(crate) activity_log: bool,
    pub(crate) toctou: bool,
    pub(crate) prefetch_diagnostics: bool,
}

impl ProtocolCapabilities {
    fn from_version(version: u8) -> Result<Self> {
        if !is_supported_protocol_version(version) {
            bail!(
                "unsupported protocol version {version}; supported versions are {MIN_SUPPORTED_PROTOCOL_VERSION} through {PROTOCOL_VERSION}"
            );
        }
        Ok(Self {
            version,
            emulation_control: supports_emulation_control(version),
            hold_control: supports_hold_control(version),
            activity_log: supports_activity_log(version),
            toctou: supports_toctou(version),
            prefetch_diagnostics: supports_prefetch_diagnostics(version),
        })
    }
}

fn validate_chip_config(total_size: u32, sfdp_table: &[u8], ram_size_bytes: u64) -> Result<u32> {
    let erase_bursts = capacity_erase_bursts(total_size)
        .context("chip size must be a power of two between 8 bytes and 128 MiB")?;
    if u64::from(total_size) > ram_size_bytes {
        bail!(
            "chip size {} MiB exceeds {} MiB backing store",
            total_size / (1024 * 1024),
            ram_size_bytes / (1024 * 1024)
        );
    }
    if sfdp_table.len() > 128 {
        bail!("SFDP table exceeds 128 bytes");
    }
    Ok(erase_bursts)
}

/// The CHIPCONFIG and CHIPPROFILE requests that make the board emulate a
/// chip, byte for byte as sent. Boot defaults record these same bytes.
#[derive(Clone, Debug)]
pub(crate) struct ChipRequests {
    pub(crate) config: Vec<u8>,
    pub(crate) profile: Vec<u8>,
}

impl ChipRequests {
    pub(crate) fn build(
        chip: &crate::chip::FlashChip,
        state: crate::profile::ChipState,
        ram_size_bytes: u64,
    ) -> Result<Self> {
        use crate::chip::FlashChipExt;
        let profile = crate::profile::ChipProfile::build(chip, state)?;
        let sfdp = crate::sfdp::generate_sfdp(chip)?;
        let erase_bursts = validate_chip_config(chip.total_size, &sfdp, ram_size_bytes)?;
        let mut jedec = chip.jedec_id_bytes();
        // Opcode 15 returns manufacturer + the legacy one-byte device ID.
        if profile.as_bytes()[11] & 64 != 0 {
            jedec[1] = chip.jedec_device as u8;
            jedec[2] = 0;
        }
        let header = ChipConfigHeader::new(
            jedec,
            u8::from(chip.supports_4byte()),
            erase_bursts,
            sfdp.len() as u8,
        )
        .context("chip erase burst count exceeds the protocol field")?;
        let mut config = Vec::with_capacity(size_of::<ChipConfigHeader>() + sfdp.len());
        config.extend_from_slice(header.as_bytes());
        config.extend_from_slice(&sfdp);
        let mut request = Vec::with_capacity(129);
        request.push(CMD_CHIPPROFILE);
        request.extend_from_slice(profile.as_bytes());
        Ok(Self {
            config,
            profile: request,
        })
    }
}

#[maybe_async::sync_impl]
fn pause_ms(ms: u32) {
    std::thread::sleep(std::time::Duration::from_millis(u64::from(ms)));
}

#[maybe_async::async_impl]
async fn pause_ms(ms: u32) {
    gloo_timers::future::TimeoutFuture::new(ms).await;
}

#[cfg_attr(feature = "cli", allow(dead_code))]
#[maybe_async::maybe_async(?Send)]
pub(crate) trait Transport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()>;
    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize>;
    async fn disconnect(&mut self) -> Result<()>;
    fn is_connected(&self) -> bool;

    async fn bulk_read_aligned(
        &mut self,
        _address: u32,
        _length: usize,
        _block_size: usize,
        _on_chunk: &mut dyn FnMut(u32, &[u8]) -> Result<()>,
    ) -> Option<Result<()>> {
        None
    }

    async fn bulk_write_aligned(
        &mut self,
        _address: u32,
        _data: &[u8],
        _block_size: usize,
        _progress: &mut dyn FnMut(usize) -> Result<()>,
    ) -> Option<Result<()>> {
        None
    }
}

pub(crate) struct FlashDevice {
    transport: Box<dyn Transport>,
    read_block_size: usize,
    write_block_size: usize,
    ram_size_bytes: u64,
    capabilities: Option<ProtocolCapabilities>,
}

pub(crate) struct WriteSession<'a> {
    device: &'a mut FlashDevice,
    next_address: u32,
    remaining: usize,
    was_running: bool,
}

pub(crate) fn validate_sdram_range(
    address: u32,
    length: usize,
    max_bytes: u64,
    what: &str,
) -> Result<()> {
    let end = (address as u64)
        .checked_add(length as u64)
        .with_context(|| format!("{what} range overflows address arithmetic"))?;
    if end > max_bytes {
        bail!(
            "{what} range 0x{address:08x}..0x{end:08x} exceeds {} MiB SDRAM backing store",
            max_bytes / (1024 * 1024)
        );
    }
    Ok(())
}

#[cfg_attr(feature = "cli", allow(dead_code))]
#[maybe_async::maybe_async(?Send)]
impl FlashDevice {
    pub(crate) fn new<T>(
        transport: T,
        connection: ConnectionKind,
        known_version: Option<u8>,
    ) -> Result<Self>
    where
        T: Transport + 'static,
    {
        let capabilities = known_version
            .map(ProtocolCapabilities::from_version)
            .transpose()?;
        Ok(Self {
            transport: Box::new(transport),
            read_block_size: connection.read_block_size(),
            write_block_size: connection.write_block_size(),
            ram_size_bytes: connection.ram_size_bytes(),
            capabilities,
        })
    }

    pub(crate) fn ram_size_bytes(&self) -> u64 {
        self.ram_size_bytes
    }

    pub(crate) fn is_connected(&self) -> bool {
        self.transport.is_connected()
    }

    pub(crate) async fn disconnect(&mut self) -> Result<()> {
        self.transport.disconnect().await
    }

    pub(crate) async fn capabilities(&mut self) -> Result<ProtocolCapabilities> {
        if let Some(capabilities) = self.capabilities {
            return Ok(capabilities);
        }

        self.transport.write_all(&[CMD_VERSION]).await?;
        let version = self.read_ack("version").await?;
        let capabilities = ProtocolCapabilities::from_version(version)?;
        self.capabilities = Some(capabilities);
        Ok(capabilities)
    }

    pub(crate) async fn get_version(&mut self) -> Result<u8> {
        Ok(self.capabilities().await?.version)
    }

    async fn require_capability(
        &mut self,
        name: &str,
        supported: impl FnOnce(ProtocolCapabilities) -> bool,
    ) -> Result<()> {
        let capabilities = self.capabilities().await?;
        if supported(capabilities) {
            Ok(())
        } else {
            bail!(
                "{name} is unavailable with protocol version {}",
                capabilities.version
            )
        }
    }

    async fn read_exact(&mut self, buffer: &mut [u8]) -> Result<()> {
        // The deadline bounds the wait. Empty reads take about 1ms on the
        // FT245 (latency timer) and 5ms on the UART (port timeout), so the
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

    /// Read one response byte while tolerating the known startup/status noise
    /// bytes emitted by the UART and FT2232H paths.
    pub(crate) async fn read_ack(&mut self, context: &str) -> Result<u8> {
        let mut response = [0u8; 1];
        for _ in 0..=8 {
            self.read_exact(&mut response).await?;
            if response[0] != 0x00 && response[0] != 0xff {
                return Ok(response[0]);
            }
        }
        bail!("{context}: too many synchronization bytes before ACK")
    }

    async fn expect_ack(&mut self, context: &str) -> Result<()> {
        let response = self.read_ack(context).await?;
        if response == 0x01 {
            Ok(())
        } else {
            bail!("{context}: unexpected response 0x{response:02x}")
        }
    }

    pub(crate) async fn start_emulation(&mut self) -> Result<()> {
        self.require_capability("emulation control", |c| c.emulation_control)
            .await?;
        self.command_with_ack(CMD_START, "start").await
    }

    pub(crate) async fn stop_emulation(&mut self) -> Result<()> {
        self.require_capability("emulation control", |c| c.emulation_control)
            .await?;
        self.command_with_ack(CMD_STOP, "stop").await
    }

    pub(crate) async fn status(&mut self) -> Result<bool> {
        self.require_capability("emulation status", |c| c.emulation_control)
            .await?;
        self.transport.write_all(&[CMD_STATUS]).await?;
        match self.read_ack("status").await? {
            0x01 => Ok(true),
            0x02 => Ok(false),
            response => bail!("status: unexpected response 0x{response:02x}"),
        }
    }

    pub(crate) async fn prepare_stopped(&mut self) -> Result<bool> {
        let capabilities = self.capabilities().await?;
        if !capabilities.emulation_control {
            return Ok(false);
        }
        let was_running = self.status().await?;
        if was_running {
            self.stop_emulation().await?;
        }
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

    pub(crate) async fn read(&mut self, address: u32, length: u32) -> Result<Vec<u8>> {
        self.read_with_progress(address, length, |_| Ok(())).await
    }

    pub(crate) async fn read_with_progress(
        &mut self,
        address: u32,
        length: u32,
        mut progress: impl FnMut(usize) -> Result<()>,
    ) -> Result<Vec<u8>> {
        validate_sdram_range(address, length as usize, self.ram_size_bytes, "read")?;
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
        validate_sdram_range(address, length as usize, self.ram_size_bytes, "read")?;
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
        validate_sdram_range(address, length as usize, self.ram_size_bytes, "read")?;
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

        if remaining >= 8 {
            let aligned_len = remaining / 8 * 8;
            if let Some(res) = self
                .transport
                .bulk_read_aligned(current, aligned_len, self.read_block_size, &mut on_chunk)
                .await
            {
                res?;
                current += aligned_len as u32;
                remaining -= aligned_len;
            }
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
        validate_sdram_range(address, length, self.ram_size_bytes, "write")?;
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
        validate_sdram_range(address, data.len(), self.ram_size_bytes, "write")?;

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

        if remaining.len() >= 8 {
            let aligned_len = remaining.len() / 8 * 8;
            if let Some(res) = self
                .transport
                .bulk_write_aligned(
                    current_address,
                    &remaining[..aligned_len],
                    self.write_block_size,
                    &mut progress,
                )
                .await
            {
                res?;
                current_address += aligned_len as u32;
                remaining = &remaining[aligned_len..];
            }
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
        state: crate::profile::ChipState,
    ) -> Result<()> {
        let requests = ChipRequests::build(chip, state, self.ram_size_bytes)?;
        self.require_capability("chip profiles (requires protocol 9)", |c| {
            supports_chip_profile(c.version)
        })
        .await?;
        let was_running = self.prepare_stopped().await?;
        self.send_chip_requests(&requests).await?;
        if was_running {
            self.start_emulation().await?;
        }
        Ok(())
    }

    async fn send_chip_requests(&mut self, requests: &ChipRequests) -> Result<()> {
        self.require_capability("chip profiles (requires protocol 9)", |c| {
            supports_chip_profile(c.version)
        })
        .await?;
        self.transport.write_all(&requests.config).await?;
        self.expect_ack("chip config").await?;
        self.transport.write_all(&requests.profile).await?;
        self.expect_ack("chip profile").await
    }

    fn validate_chip_config(&self, total_size: u32, sfdp_table: &[u8]) -> Result<u32> {
        validate_chip_config(total_size, sfdp_table, self.ram_size_bytes)
    }

    /// Store `plan` on the TF card: apply its configuration now, then have
    /// the firmware copy the image from DDR3 to the card. The image must
    /// already be in DDR3. Emulation is left running only if the plan
    /// starts it at power-on.
    pub(crate) async fn boot_save(
        &mut self,
        plan: &crate::boot::BootPlan,
        progress: impl FnMut(u8),
    ) -> Result<()> {
        let manifest = plan.manifest()?;
        self.require_firmware_jobs().await?;
        self.prepare_stopped().await?;
        self.send_chip_requests(&plan.chip).await?;
        self.set_hold(plan.hold).await?;
        self.run_fw_job(fw::Job::Save, &manifest, progress).await?;
        if plan.start {
            self.start_emulation().await?;
        }
        Ok(())
    }

    async fn require_firmware_jobs(&mut self) -> Result<()> {
        self.require_capability("TF card boot defaults (requires protocol 10)", |c| {
            supports_firmware_jobs(c.version)
        })
        .await
    }

    /// Queue a firmware job and wait for it, reporting progress in percent.
    pub(crate) async fn run_fw_job(
        &mut self,
        job: fw::Job,
        payload: &[u8],
        mut progress: impl FnMut(u8),
    ) -> Result<()> {
        // A job writes the card a sector at a time; a stalled card or
        // firmware must not hang the host forever.
        const STALL_TIMEOUT: Duration = Duration::from_secs(30);
        self.require_firmware_jobs().await?;
        let header =
            FwCallHeader::new(job, payload.len()).context("firmware job payload too large")?;
        let mut request = Vec::with_capacity(size_of::<FwCallHeader>() + payload.len());
        request.extend_from_slice(header.as_bytes());
        request.extend_from_slice(payload);
        self.transport.write_all(&request).await?;
        match self.read_ack("firmware call").await? {
            fw::FWCALL_QUEUED => {}
            fw::FWCALL_BUSY => bail!("the board is still running another firmware job"),
            fw::FWCALL_REJECTED => bail!("this board has no firmware to {}", job.name()),
            response => bail!("firmware call: unexpected response 0x{response:02x}"),
        }
        let mut last = (fw::State::Queued, Instant::now());
        loop {
            let status = self.fw_status().await?;
            match status.state {
                fw::State::Done => {
                    progress(100);
                    return Ok(());
                }
                fw::State::Failed(error) => bail!("{} failed: {}", job.name(), error.message()),
                fw::State::Idle | fw::State::Absent => {
                    bail!("the firmware dropped the {} job", job.name())
                }
                fw::State::Busy { progress: percent } => progress(percent),
                fw::State::Queued => {}
            }
            if status.state != last.0 {
                last = (status.state, Instant::now());
            } else if last.1.elapsed() > STALL_TIMEOUT {
                bail!("{} made no progress for {STALL_TIMEOUT:?}", job.name());
            }
            pause_ms(20).await;
        }
    }

    pub(crate) async fn fw_status(&mut self) -> Result<fw::Status> {
        self.require_firmware_jobs().await?;
        self.transport.write_all(&[CMD_FWSTAT]).await?;
        let mut reply = [0u8; 4];
        reply[0] = self.read_ack("firmware status").await?;
        self.read_exact(&mut reply[1..]).await?;
        fw::Status::decode(reply)
            .with_context(|| format!("firmware status: malformed reply {reply:02x?}"))
    }

    /// Explicit legacy/generic configuration, without chip-specific guarantees.
    pub(crate) async fn configure(
        &mut self,
        jedec_id: [u8; 3],
        total_size: u32,
        supports_4byte: bool,
        sfdp_table: &[u8],
    ) -> Result<()> {
        self.validate_chip_config(total_size, sfdp_table)?;
        let was_running = self.prepare_stopped().await?;
        let operation = self
            .configure_raw(jedec_id, total_size, supports_4byte, sfdp_table)
            .await;
        self.finish_stopped_on_success(was_running, operation).await
    }

    async fn configure_raw(
        &mut self,
        jedec_id: [u8; 3],
        total_size: u32,
        supports_4byte: bool,
        sfdp_table: &[u8],
    ) -> Result<()> {
        let erase_bursts = self.validate_chip_config(total_size, sfdp_table)?;

        let flags = u8::from(supports_4byte);
        let header = ChipConfigHeader::new(jedec_id, flags, erase_bursts, sfdp_table.len() as u8)
            .context("chip erase burst count exceeds the protocol field")?;
        let mut request = Vec::with_capacity(size_of::<ChipConfigHeader>() + sfdp_table.len());
        request.extend_from_slice(header.as_bytes());
        request.extend_from_slice(sfdp_table);
        self.transport.write_all(&request).await?;
        self.expect_ack("chip config").await
    }

    pub(crate) async fn set_hold(&mut self, enabled: bool) -> Result<()> {
        self.require_capability("target flash HOLD control", |c| c.hold_control)
            .await?;
        self.transport
            .write_all(ControlRequest::hold(enabled).as_bytes())
            .await?;
        self.expect_ack("hold control").await
    }

    /// Read and clear the sticky SDRAM prefetch fault flags.
    ///
    /// A non-empty result means the SPI fast path did not keep up at least
    /// once since the previous read: `underrun` is data shifted out before
    /// the SDRAM burst filled it, `thin` is a burst that had not landed yet
    /// when its first byte was needed.
    pub(crate) async fn prefetch_faults(&mut self) -> Result<PrefetchFaults> {
        self.require_capability("prefetch diagnostics", |c| c.prefetch_diagnostics)
            .await?;
        // A single opcode byte, like STATUS: glue takes no argument for it,
        // and a trailing byte would sit at the head of the FT245 FIFO while
        // the target holds CS low, blocking every command behind it.
        self.transport.write_all(&[CMD_PREFETCH]).await?;
        let reply = self.read_ack("prefetch diagnostics").await?;
        if reply & !(PREFETCH_UNDERRUN | PREFETCH_THIN) != PREFETCH_VALID {
            bail!("prefetch diagnostics: unexpected response 0x{reply:02x}");
        }
        Ok(PrefetchFaults::from_reply(reply))
    }

    pub(crate) async fn log_start(&mut self) -> Result<()> {
        self.require_capability("activity logging", |c| c.activity_log)
            .await?;
        self.transport
            .write_all(ControlRequest::log(true).as_bytes())
            .await?;
        self.expect_ack("log start").await
    }

    pub(crate) async fn log_stop(&mut self) -> Result<()> {
        self.require_capability("activity logging", |c| c.activity_log)
            .await?;
        self.transport
            .write_all(ControlRequest::log(false).as_bytes())
            .await?;
        self.expect_ack("log stop").await
    }

    pub(crate) async fn log_poll(&mut self) -> Result<Vec<u8>> {
        self.require_capability("activity logging", |c| c.activity_log)
            .await?;
        self.transport.write_all(&[CMD_LOGPOLL]).await?;
        let mut output = Vec::with_capacity(256);
        loop {
            let byte = self.read_byte().await?;
            match byte {
                LOG_POLL_TERMINATOR => return Ok(output),
                LOG_POLL_ESCAPE => match self.read_byte().await? {
                    0x00 => output.push(LOG_POLL_TERMINATOR),
                    0x05 => output.push(LOG_POLL_ESCAPE),
                    code => bail!("invalid log escape 0x{code:02x}"),
                },
                value => output.push(value),
            }
            if output.len() > 1024 {
                bail!("log poll exceeded 1024 bytes without terminator");
            }
        }
    }

    /// Stop activity logging and drain all buffered log bytes in bounded
    /// `CMD_LOGPOLL` chunks (each poll returns at most 255 bytes).
    pub(crate) async fn log_stop_and_drain(&mut self) -> Result<Vec<u8>> {
        const MAX_DRAIN_POLLS: usize = 16;

        self.log_stop().await?;
        let mut drained = Vec::new();
        for _ in 0..MAX_DRAIN_POLLS {
            let chunk = self.log_poll().await?;
            if chunk.is_empty() {
                break;
            }
            drained.extend_from_slice(&chunk);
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
        self.require_capability("TOCTOU traps", |c| c.toctou)
            .await?;
        let request = ToctouSetRequest::new(index, start, mask, replace)
            .context("TOCTOU index must be 0-3 and addresses must fit in 24 bits")?;
        self.transport.write_all(request.as_bytes()).await?;
        self.expect_ack("TOCTOU set").await
    }

    async fn toctou_index(
        &mut self,
        request: Option<ToctouIndexRequest>,
        context: &str,
    ) -> Result<()> {
        self.require_capability("TOCTOU traps", |c| c.toctou)
            .await?;
        let request = request.context("TOCTOU index must be 0-3")?;
        self.transport.write_all(request.as_bytes()).await?;
        self.expect_ack(context).await
    }

    pub(crate) async fn toctou_arm(&mut self, index: u8) -> Result<()> {
        self.toctou_index(ToctouIndexRequest::arm(index), "TOCTOU arm")
            .await
    }

    pub(crate) async fn toctou_disarm(&mut self, index: u8) -> Result<()> {
        self.toctou_index(ToctouIndexRequest::disarm(index), "TOCTOU disarm")
            .await
    }

    pub(crate) async fn toctou_reset(&mut self, index: u8) -> Result<()> {
        self.toctou_index(ToctouIndexRequest::reset(index), "TOCTOU reset")
            .await
    }

    pub(crate) async fn toctou_reset_all(&mut self) -> Result<()> {
        self.require_capability("TOCTOU traps", |c| c.toctou)
            .await?;
        self.transport
            .write_all(ControlRequest::toctou_reset_all().as_bytes())
            .await?;
        self.expect_ack("TOCTOU reset-all").await
    }

    async fn read_byte(&mut self) -> Result<u8> {
        let mut byte = [0u8; 1];
        self.read_exact(&mut byte).await?;
        Ok(byte[0])
    }

    async fn command_with_ack(&mut self, command: u8, context: &str) -> Result<()> {
        self.transport.write_all(&[command]).await?;
        self.expect_ack(context).await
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
        validate_sdram_range(address, length, self.ram_size_bytes, "read")?;
        let header = RamHeader::read(address / 8, (length / 8) as u16)
            .context("read address exceeds the protocol field")?;
        self.transport.write_all(header.as_bytes()).await?;
        let mut data = vec![0u8; length];
        self.read_exact(&mut data).await?;
        Ok(data)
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
        validate_sdram_range(address, data.len(), self.ram_size_bytes, "write")?;
        let header = RamHeader::write(address / 8, (data.len() / 8) as u16)
            .context("write address exceeds the protocol field")?;
        let mut request = Vec::with_capacity(size_of::<RamHeader>() + data.len());
        request.extend_from_slice(header.as_bytes());
        request.extend_from_slice(data);
        self.transport.write_all(&request).await?;
        self.expect_ack("write").await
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
        let capabilities = self.capabilities()?;
        if !capabilities.emulation_control {
            eprintln!(
                "Note: FPGA protocol v{} has no START/STOP; assuming idle SPI bus.",
                capabilities.version
            );
            return operation(self);
        }

        eprintln!("Stopping SPI emulation...");
        self.stop_emulation()?;
        let value = operation(self)?;
        self.start_emulation()
            .context("load completed, but SPI emulation could not be started")?;
        eprintln!("SPI emulation started; target can now read the loaded data.");
        Ok(value)
    }
}

#[cfg(all(test, feature = "cli"))]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;

    struct MockTransport {
        reads: VecDeque<u8>,
        writes: Rc<RefCell<Vec<Vec<u8>>>>,
        connected: bool,
    }

    impl MockTransport {
        fn new(reads: impl IntoIterator<Item = u8>) -> (Self, Rc<RefCell<Vec<Vec<u8>>>>) {
            let writes = Rc::new(RefCell::new(Vec::new()));
            (
                Self {
                    reads: reads.into_iter().collect(),
                    writes: writes.clone(),
                    connected: true,
                },
                writes,
            )
        }
    }

    #[maybe_async::maybe_async(?Send)]
    impl Transport for MockTransport {
        async fn write_all(&mut self, data: &[u8]) -> Result<()> {
            self.writes.borrow_mut().push(data.to_vec());
            Ok(())
        }

        async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
            let count = buffer.len().min(self.reads.len());
            for slot in &mut buffer[..count] {
                *slot = self.reads.pop_front().unwrap();
            }
            Ok(count)
        }

        async fn disconnect(&mut self) -> Result<()> {
            self.connected = false;
            Ok(())
        }

        fn is_connected(&self) -> bool {
            self.connected
        }
    }

    #[test]
    fn out_of_range_read_is_rejected_before_transport_io() {
        let (transport, writes) = MockTransport::new([]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        let error = device
            .read(SDRAM_SIZE_BYTES as u32, 1)
            .unwrap_err()
            .to_string();

        assert!(error.contains("exceeds 64 MiB SDRAM"));
        assert!(writes.borrow().is_empty());
    }

    #[test]
    fn repeated_empty_reads_fail_instead_of_hanging() {
        let (transport, _) = MockTransport::new([]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        let error = device.read_ack("test").unwrap_err().to_string();

        assert!(error.contains("made no read progress"));
    }

    #[test]
    fn prefetch_reply_distinguishes_clean_status_from_transport_noise() {
        let (transport, writes) =
            MockTransport::new([0x00, PREFETCH_VALID, PREFETCH_VALID | PREFETCH_THIN]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        assert_eq!(device.prefetch_faults().unwrap(), PrefetchFaults::default());
        assert_eq!(
            device.prefetch_faults().unwrap(),
            PrefetchFaults {
                underrun: false,
                thin: true
            }
        );
        assert_eq!(&*writes.borrow(), &[vec![CMD_PREFETCH], vec![CMD_PREFETCH]]);
    }

    #[test]
    fn prefetch_reply_requires_only_the_marker_and_fault_bits() {
        for reply in [0x01, PREFETCH_VALID | 0x04] {
            let (transport, _) = MockTransport::new([reply]);
            let mut device =
                FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();
            assert!(
                device
                    .prefetch_faults()
                    .unwrap_err()
                    .to_string()
                    .contains("unexpected response")
            );
        }
    }

    #[test]
    fn unsupported_protocol_is_rejected_before_commands_continue() {
        let (transport, writes) = MockTransport::new([PROTOCOL_VERSION + 1]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, None).unwrap();

        let error = device.get_version().unwrap_err().to_string();

        assert!(error.contains("unsupported protocol version"));
        assert_eq!(&*writes.borrow(), &[vec![CMD_VERSION]]);
    }

    #[test]
    fn shared_read_path_stops_and_restores_emulation() {
        let data = [0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17];
        let reads = [5, 1, 1].into_iter().chain(data).chain([1]);
        let (transport, writes) = MockTransport::new(reads);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, None).unwrap();

        assert_eq!(device.read(0, 8).unwrap(), data);
        assert_eq!(
            &*writes.borrow(),
            &[
                vec![CMD_VERSION],
                vec![CMD_STATUS],
                vec![CMD_STOP],
                RamHeader::read(0, 1).unwrap().as_bytes().to_vec(),
                vec![CMD_START],
            ]
        );
    }

    #[test]
    fn cancelled_streaming_read_still_restores_emulation() {
        let reads = [1, 1].into_iter().chain([0u8; 8]).chain([1]);
        let (transport, writes) = MockTransport::new(reads);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        let error = device
            .read_chunks(0, 8, |_, _| bail!("cancelled by test"))
            .unwrap_err()
            .to_string();

        assert!(error.contains("cancelled by test"));
        assert_eq!(writes.borrow().last(), Some(&vec![CMD_START]));
    }

    #[test]
    fn cancelled_write_session_leaves_emulation_stopped() {
        let (transport, writes) = MockTransport::new([1, 1, 1]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        let mut session = device.begin_write(0, 16).unwrap();
        session.write_chunk(&[0xaa; 8], |_| Ok(())).unwrap();
        let error = session
            .finish(Err(anyhow::anyhow!("cancelled by test")))
            .unwrap_err()
            .to_string();

        assert!(error.contains("cancelled by test"));
        let sent = writes.borrow();
        assert_eq!(
            sent.iter().map(|packet| packet[0]).collect::<Vec<_>>(),
            [CMD_STATUS, CMD_STOP, CMD_WRITE]
        );
    }

    #[test]
    fn with_emulation_then_start_starts_only_on_success() {
        let (transport, writes) = MockTransport::new([1, 1, 1]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        device
            .with_emulation_then_start(|dev| dev.write_raw_with_progress(0, &[0x55; 8], |_| Ok(())))
            .unwrap();

        let sent = writes.borrow();
        assert_eq!(
            sent.iter().map(|packet| packet[0]).collect::<Vec<_>>(),
            [CMD_STOP, CMD_WRITE, CMD_START]
        );
    }

    #[test]
    fn with_emulation_then_start_leaves_stopped_on_write_or_verify_failure() {
        // Write NAK -> must not send CMD_START.
        let (transport, writes) = MockTransport::new([1, 2]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();
        let error = format!(
            "{:#}",
            device
                .with_emulation_then_start(|dev| {
                    dev.write_raw_with_progress(0, &[0x55; 8], |_| Ok(()))
                })
                .unwrap_err()
        );
        assert!(error.contains("write"));
        assert_eq!(
            writes
                .borrow()
                .iter()
                .map(|packet| packet[0])
                .collect::<Vec<_>>(),
            [CMD_STOP, CMD_WRITE]
        );

        // Write succeeds, verify fails -> must not send CMD_START.
        let (transport, writes) = MockTransport::new([1, 1]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();
        let error = device
            .with_emulation_then_start(|dev| -> Result<()> {
                dev.write_raw_with_progress(0, &[0x55; 8], |_| Ok(()))?;
                bail!("Verification failed: 1 byte(s) differ")
            })
            .unwrap_err()
            .to_string();
        assert!(error.contains("Verification failed"));
        assert_eq!(
            writes
                .borrow()
                .iter()
                .map(|packet| packet[0])
                .collect::<Vec<_>>(),
            [CMD_STOP, CMD_WRITE]
        );
    }

    #[test]
    fn with_emulation_then_start_reports_start_failure_after_load() {
        let (transport, writes) = MockTransport::new([1, 1, 2]);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        let error = device
            .with_emulation_then_start(|dev| dev.write_raw_with_progress(0, &[0x55; 8], |_| Ok(())))
            .unwrap_err()
            .to_string();

        assert!(error.contains("load completed, but SPI emulation could not be started"));
        assert_eq!(
            writes
                .borrow()
                .iter()
                .map(|packet| packet[0])
                .collect::<Vec<_>>(),
            [CMD_STOP, CMD_WRITE, CMD_START]
        );
    }
    fn catalog_chip() -> crate::chip::FlashChip {
        crate::chip::find_chip_by_name(&crate::chip::ChipDatabase::new(), "W25Q128.V")
            .unwrap()
            .clone()
    }

    #[test]
    fn bad_profiles_are_rejected_before_even_version_or_status_io() {
        for mutation in 0..7 {
            let mut chip = catalog_chip();
            match mutation {
                0 => chip.total_size = 384,
                1 => chip.total_size = 128 * 1024 * 1024,
                2 => chip.page_size = 512,
                3 => chip.erase_blocks[0].regions[0].count -= 1,
                4 => chip.page_size = 0,
                5 => {
                    chip.erase_blocks = (0xd0..=0xd4)
                        .map(|op| crate::chip::EraseBlock::with_count(op, 4096, 4096))
                        .collect()
                }
                _ => {
                    chip.unlock = rflasher_chips::Unlock::None;
                    chip.features = crate::chip::Features::empty();
                    chip.total_size = 4 * 1024 * 1024;
                    chip.erase_blocks = vec![crate::chip::EraseBlock::with_regions(
                        0xd0,
                        &[
                            rflasher_chips::EraseRegion::new(4096, 1),
                            rflasher_chips::EraseRegion::new(65536, 63),
                            rflasher_chips::EraseRegion::new(4096, 15),
                        ],
                    )];
                }
            }
            let (transport, writes) = MockTransport::new([]);
            let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, None).unwrap();
            assert!(
                device
                    .configure_chip(&chip, crate::profile::ChipState::default())
                    .is_err()
            );
            assert!(writes.borrow().is_empty(), "mutation {mutation}");
        }
        let (transport, writes) = MockTransport::new([]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, None).unwrap();
        assert!(
            device
                .configure_chip(
                    &catalog_chip(),
                    crate::profile::ChipState {
                        sr1: Some(3),
                        ..Default::default()
                    }
                )
                .is_err()
        );
        assert!(writes.borrow().is_empty());
        let (transport, writes) = MockTransport::new([]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, None).unwrap();
        let error = device
            .configure_chip(
                &catalog_chip(),
                crate::profile::ChipState {
                    protected: Some(true),
                    ..Default::default()
                },
            )
            .unwrap_err()
            .to_string();
        assert!(error.contains("never enforces protection"));
        assert!(writes.borrow().is_empty());
    }

    #[test]
    fn profile_requires_v9_before_stop_and_leaves_failed_configuration_stopped() {
        let chip = catalog_chip();
        let (transport, writes) = MockTransport::new([]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(8)).unwrap();
        assert!(
            device
                .configure_chip(&chip, crate::profile::ChipState::default())
                .is_err()
        );
        assert!(writes.borrow().is_empty());
        let (transport, writes) = MockTransport::new([8]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, None).unwrap();
        assert!(
            device
                .configure_chip(&chip, crate::profile::ChipState::default())
                .is_err()
        );
        assert_eq!(*writes.borrow(), vec![vec![CMD_VERSION]]);
        // Initially running, STOP succeeds, CHIPCONFIG succeeds, profile NAK.
        let (transport, writes) = MockTransport::new([1, 1, 1, 2, 2]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(9)).unwrap();
        assert!(
            device
                .configure_chip(&chip, crate::profile::ChipState::default())
                .unwrap_err()
                .to_string()
                .contains("chip profile")
        );
        // The browser refreshes status even after configuration fails.
        assert!(!device.status().unwrap());
        let sent = writes.borrow();
        assert_eq!(
            sent.iter().map(|packet| packet[0]).collect::<Vec<_>>(),
            [
                CMD_STATUS,
                CMD_STOP,
                CMD_CHIPCONFIG,
                CMD_CHIPPROFILE,
                CMD_STATUS
            ]
        );
        assert_eq!(sent[3].len(), 129);
        // CHIPCONFIG NAK also must not resume generic emulation.
        let (transport, writes) = MockTransport::new([1, 1, 2]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(9)).unwrap();
        assert!(
            device
                .configure_chip(&chip, crate::profile::ChipState::default())
                .is_err()
        );
        assert_eq!(writes.borrow().last().unwrap()[0], CMD_CHIPCONFIG);
    }

    #[test]
    fn successful_profile_configures_in_order_then_resumes_only_if_running() {
        for (status, expected_commands) in [
            (
                1,
                vec![
                    CMD_STATUS,
                    CMD_STOP,
                    CMD_CHIPCONFIG,
                    CMD_CHIPPROFILE,
                    CMD_START,
                ],
            ),
            (2, vec![CMD_STATUS, CMD_CHIPCONFIG, CMD_CHIPPROFILE]),
        ] {
            let (transport, writes) = MockTransport::new([status, 1, 1, 1, 1]);
            let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(9)).unwrap();
            device
                .configure_chip(&catalog_chip(), crate::profile::ChipState::default())
                .unwrap();
            let sent = writes.borrow();
            assert_eq!(
                sent.iter().map(|packet| packet[0]).collect::<Vec<_>>(),
                expected_commands
            );
            let payload = sent.iter().find(|p| p[0] == CMD_CHIPPROFILE).unwrap();
            assert_eq!(
                &payload[1..],
                include_bytes!("../tests/fixtures/w25q128-v.profile")
            );
        }
    }

    #[test]
    fn selected_catalog_entry_preserves_duplicate_name_identity() {
        use crate::chip::FlashChipExt;
        let db = crate::chip::ChipDatabase::new();
        let chips: Vec<_> = db.iter().filter(|chip| chip.name == "XM25QU64A").collect();
        assert_eq!(chips.len(), 2);
        assert_ne!(chips[0].jedec_id_bytes(), chips[1].jedec_id_bytes());
        for chip in chips {
            let (transport, writes) = MockTransport::new([2, 1, 1]);
            let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(9)).unwrap();
            device
                .configure_chip(chip, crate::profile::ChipState::default())
                .unwrap();
            let sent = writes.borrow();
            assert_eq!(sent[1][0], CMD_CHIPCONFIG);
            assert_eq!(&sent[1][1..4], &chip.jedec_id_bytes());
            assert_eq!(sent[2][0], CMD_CHIPPROFILE);
            assert_eq!(
                &sent[2][1..],
                crate::profile::ChipProfile::build(chip, crate::profile::ChipState::default())
                    .unwrap()
                    .as_bytes()
            );
        }
    }

    #[test]
    fn generic_configuration_stays_available_and_legacy_id_uses_type_byte() {
        let (transport, writes) = MockTransport::new([2, 1]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(7)).unwrap();
        device
            .configure([0xef, 0x40, 0x18], 16 * 1024 * 1024, false, &[])
            .unwrap();
        assert_eq!(writes.borrow().len(), 2);
        assert_eq!(writes.borrow()[1][0], CMD_CHIPCONFIG);
        let at = crate::chip::find_chip_by_name(&crate::chip::ChipDatabase::new(), "AT25F512")
            .unwrap()
            .clone();
        let (transport, writes) = MockTransport::new([2, 1, 1]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(9)).unwrap();
        device
            .configure_chip(&at, crate::profile::ChipState::default())
            .unwrap();
        assert_eq!(&writes.borrow()[1][1..4], &[0x1f, 0x60, 0]);
    }
    #[test]
    fn incomplete_profile_ack_never_restarts_emulation() {
        let (transport, writes) = MockTransport::new([1, 1, 1]);
        let mut device = FlashDevice::new(transport, ConnectionKind::Ft245, Some(9)).unwrap();
        assert!(
            device
                .configure_chip(&catalog_chip(), crate::profile::ChipState::default())
                .is_err()
        );
        assert_eq!(writes.borrow().last().unwrap()[0], CMD_CHIPPROFILE);
    }

    #[test]
    fn log_stop_and_drain_collects_multiple_polls_until_empty() {
        let mut expected_chunk1 = vec![0x42u8; 253];
        expected_chunk1.push(LOG_POLL_TERMINATOR);
        expected_chunk1.push(LOG_POLL_ESCAPE);
        let expected_chunk2 = vec![LOG_CMD, 0x03, LOG_ADDR, 0, 0, 0x10, 0x00];

        let mut reads = vec![1u8]; // ACK for CMD_LOGCTL(stop)
        // Poll 1: 255 raw bytes (with 0xA0 and 0xA5 escaped on wire) + terminator
        reads.extend_from_slice(&[0x42u8; 253]);
        reads.extend_from_slice(&[LOG_POLL_ESCAPE, 0x00, LOG_POLL_ESCAPE, 0x05]);
        reads.push(LOG_POLL_TERMINATOR);
        // Poll 2: remaining 7 bytes + terminator
        reads.extend_from_slice(&expected_chunk2);
        reads.push(LOG_POLL_TERMINATOR);
        // Poll 3: empty terminator
        reads.push(LOG_POLL_TERMINATOR);

        let (transport, writes) = MockTransport::new(reads);
        let mut device =
            FlashDevice::new(transport, ConnectionKind::Ft245, Some(PROTOCOL_VERSION)).unwrap();

        let drained = device.log_stop_and_drain().unwrap();
        let mut expected = expected_chunk1;
        expected.extend_from_slice(&expected_chunk2);
        assert_eq!(drained, expected);
        assert_eq!(
            &*writes.borrow(),
            &[
                ControlRequest::log(false).as_bytes().to_vec(),
                vec![CMD_LOGPOLL],
                vec![CMD_LOGPOLL],
                vec![CMD_LOGPOLL],
            ]
        );
    }
}
