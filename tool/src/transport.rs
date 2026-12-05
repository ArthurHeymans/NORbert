use crate::device::{ConnectionKind, FlashDevice, Transport, UART_BAUD_RATE};
#[cfg(feature = "ftdi")]
use crate::device::{
    FT2232H_PID, FTDI_VID, NORBERT20K_EP_IN, NORBERT20K_EP_OUT, NORBERT20K_PID, NORBERT20K_VID,
};
use crate::protocol::{CMD_VERSION, PARSER_IDLE_RESET_MS, is_supported_protocol_version};
#[cfg(feature = "ftdi")]
use anyhow::anyhow;
use anyhow::{Context, Result, bail};
use serialport::SerialPort;
use std::io::{Read, Write};
use std::thread;
use std::time::Duration;

impl FlashDevice {
    pub(crate) fn open_serial(port_name: &str) -> Result<Self> {
        Self::new(
            SerialTransport::open(port_name)?,
            ConnectionKind::Uart,
            None,
        )
    }

    #[cfg(feature = "ftdi")]
    pub(crate) fn open_ft245(serial: Option<&str>) -> Result<Self> {
        Self::new(Ft245Transport::open(serial)?, ConnectionKind::Ft245, None)
    }

    #[cfg(feature = "ftdi")]
    pub(crate) fn open_usb_bulk(serial: Option<&str>) -> Result<Self> {
        Self::new(
            UsbBulkTransport::open(serial)?,
            ConnectionKind::UsbBulk,
            None,
        )
    }
}

// ---------------------------------------------------------------------------
// UART transport (existing serial port path)
// ---------------------------------------------------------------------------

pub(crate) struct SerialTransport {
    port: Box<dyn SerialPort>,
}

impl SerialTransport {
    pub(crate) fn open(port_name: &str) -> Result<Self> {
        let mut port = serialport::new(port_name, UART_BAUD_RATE)
            .timeout(Duration::from_secs(2))
            .open()
            .with_context(|| format!("Failed to open serial port {}", port_name))?;

        // Sync with FPGA.  Two distinct glitch sources conspire here:
        //
        //   1. A fresh JTAG load of the FPGA briefly tri-states then
        //      redrives the UART TX pin; the USB-serial bridge decodes
        //      that transition as a byte -- typically 0xFF (line was
        //      momentarily high with no start bit).
        //   2. Opening /dev/ttyUSB* toggles DTR/RTS which can glitch
        //      the line a second time.
        //
        // Either stray can land in the host's tty buffer any time from
        // a few ms to several tens of ms after port open.  We defend in
        // two layers: a generous settle + drain, then an *active*
        // resync that sends CMD_VERSION and discards any non-version
        // bytes that appear before the real reply. The settle also lets
        // the FPGA parser time out of a command an earlier session left
        // unfinished.
        thread::sleep(Duration::from_millis(u64::from(PARSER_IDLE_RESET_MS)));

        let mut discard = [0u8; 256];
        port.set_timeout(Duration::from_millis(5))?;
        while port.read(&mut discard).unwrap_or(0) > 0 {}

        // Active resync: send CMD_VERSION, read everything that
        // arrives within the reply window, and accept the last byte
        // seen.  A stray 0xFF that arrived just before or during the
        // reply will appear *before* the version byte; the last byte
        // is then the FPGA's reply.  Retry a few times to cover a
        // stray that arrives *after* the reply (it would be seen as
        // the last byte on the first attempt, forcing a retry).
        const SYNC_ATTEMPTS: u32 = 5;
        let mut last_unsupported = None;
        for attempt in 0..SYNC_ATTEMPTS {
            port.write_all(&[CMD_VERSION])?;
            port.flush().ok();

            // 10 ms window covers FPGA command processing (a few µs)
            // plus any late-arriving stray bytes.
            thread::sleep(Duration::from_millis(10));

            let mut last: Option<u8> = None;
            port.set_timeout(Duration::from_millis(5))?;
            loop {
                let mut buf = [0u8; 1];
                match port.read_exact(&mut buf) {
                    Ok(()) => last = Some(buf[0]),
                    Err(_) => break,
                }
            }

            // Accept only versions whose command semantics this tool knows.
            // Any other byte is noise or an incompatible device response.
            match last {
                Some(v) if is_supported_protocol_version(v) => {
                    // Double-check the line is now quiet.
                    port.set_timeout(Duration::from_millis(5))?;
                    while port.read(&mut discard).unwrap_or(0) > 0 {}
                    port.set_timeout(Duration::from_secs(2))?;
                    if attempt > 0 {
                        eprintln!(
                            "Serial resync: version 0x{:02x} after {} retries",
                            v,
                            attempt + 1
                        );
                    }
                    return Ok(Self { port });
                }
                Some(v) if v != 0x00 && v != 0xff => last_unsupported = Some(v),
                _ => {} // keep trying
            }
        }
        match last_unsupported {
            Some(version) => bail!(
                "Failed to sync with FPGA on {port_name}: unsupported protocol version {version}"
            ),
            None => bail!(
                "Failed to sync with FPGA on {} after {} attempts (only saw 0x00/0xFF junk)",
                port_name,
                SYNC_ATTEMPTS
            ),
        }
    }
}

#[maybe_async::maybe_async(?Send)]
impl Transport for SerialTransport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        self.port.write_all(data)?;
        Ok(())
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        Ok(self.port.read(buffer)?)
    }

    async fn disconnect(&mut self) -> Result<()> {
        Ok(())
    }

    fn is_connected(&self) -> bool {
        true
    }
}

// ---------------------------------------------------------------------------
// FT245 transport -- ftdi-nusb backend (pure Rust, nusb)
// ---------------------------------------------------------------------------

#[cfg(feature = "ftdi")]
pub(crate) fn open_ft2232h(serial: Option<&str>) -> Result<ftdi_nusb::blocking::FtdiDevice> {
    if let Some(serial) = serial {
        let filter = ftdi_nusb::DeviceFilter::new(FTDI_VID, FT2232H_PID).serial(serial);
        return ftdi_nusb::blocking::FtdiDevice::open_with_filter(&filter, ftdi_nusb::Interface::A)
            .with_context(|| format!("No FT2232H with serial '{serial}'"));
    }

    // DeviceFilter matches the USB product string configured in ft2232h.conf;
    // the interface is selected separately below.
    let filter = ftdi_nusb::DeviceFilter::new(FTDI_VID, FT2232H_PID).description("NORbert FT245");
    ftdi_nusb::blocking::FtdiDevice::open_with_filter(&filter, ftdi_nusb::Interface::A)
        .or_else(|_| {
            ftdi_nusb::blocking::FtdiDevice::open_with_interface(
                FTDI_VID,
                FT2232H_PID,
                ftdi_nusb::Interface::A,
            )
        })
        .context("No FT2232H found")
}

#[cfg(feature = "ftdi")]
pub(crate) struct Ft245Transport {
    dev: ftdi_nusb::blocking::FtdiDevice,
}

#[cfg(feature = "ftdi")]
impl Ft245Transport {
    pub(crate) fn open(serial: Option<&str>) -> Result<Self> {
        // Open the FT2232H Channel A. The EEPROM must already be configured
        // for "245 FIFO" mode.
        let mut dev = open_ft2232h(serial)?;

        // Reset the FT2232H's internal state and flush FIFOs.
        dev.usb_reset().context("FT2232H reset failed")?;
        dev.flush_all().context("FT2232H flush failed")?;

        // Minimum latency timer -- each ACK/response byte sits in the
        // FT2232H TX FIFO until either a full USB packet fills or this
        // timer fires.  1ms is the FT2232H minimum.
        dev.set_latency_timer(1)
            .context("Failed to set latency timer")?;

        // Configure timeouts
        dev.set_read_timeout(Duration::from_secs(5));
        dev.set_write_timeout(Duration::from_secs(5));

        // Use large read chunks for throughput
        dev.set_read_chunksize(65536);
        dev.set_write_chunksize(65536);

        // The USB reset can glitch the FT2232H data bus, injecting
        // garbage bytes into the FPGA's protocol parser, and an earlier
        // session may have stopped mid-command.  Wait for the FPGA's
        // parser idle timeout to return it to idle, then drain any
        // residual response bytes.
        thread::sleep(Duration::from_millis(u64::from(PARSER_IDLE_RESET_MS)));
        dev.flush_all().ok();

        let mut trash = [0u8; 4096];
        loop {
            match dev.read_data(&mut trash) {
                Ok(0) => break,
                Ok(_) => continue,
                Err(_) => break,
            }
        }

        Ok(Self { dev })
    }
}

#[cfg(feature = "ftdi")]
#[maybe_async::maybe_async(?Send)]
impl Transport for Ft245Transport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        self.dev.write_all(data).map_err(|e| anyhow!(e))?;
        Ok(())
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        self.dev.read_data(buffer).map_err(|e| anyhow!(e))
    }

    async fn disconnect(&mut self) -> Result<()> {
        Ok(())
    }

    fn is_connected(&self) -> bool {
        true
    }
}

// ---------------------------------------------------------------------------
// Native USB 2.0 HS Vendor Bulk transport (Tang Primer 20K USB3317 via nusb)
// ---------------------------------------------------------------------------

#[cfg(feature = "ftdi")]
pub(crate) struct UsbBulkTransport {
    _interface: nusb::Interface,
    ep_out: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::Out>,
    ep_in: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::In>,
    pending: std::collections::VecDeque<u8>,
}

#[cfg(feature = "ftdi")]
impl UsbBulkTransport {
    pub(crate) fn open(serial: Option<&str>) -> Result<Self> {
        use nusb::MaybeFuture;

        let dev_info = nusb::list_devices()
            .wait()
            .context("Failed to enumerate USB devices")?
            .find(|d| {
                d.vendor_id() == NORBERT20K_VID
                    && d.product_id() == NORBERT20K_PID
                    && serial.is_none_or(|s| d.serial_number() == Some(s))
            })
            .with_context(|| {
                format!(
                    "No NORbert 20K USB device ({NORBERT20K_VID:04x}:{NORBERT20K_PID:04x}) found"
                )
            })?;

        let dev = dev_info
            .open()
            .wait()
            .context("Failed to open NORbert 20K USB device")?;
        let interface = dev
            .claim_interface(0)
            .wait()
            .context("Failed to claim USB interface 0")?;
        let ep_out = interface
            .endpoint::<nusb::transfer::Bulk, nusb::transfer::Out>(NORBERT20K_EP_OUT)
            .context("Failed to open Bulk OUT endpoint 0x01")?;
        let mut ep_in = interface
            .endpoint::<nusb::transfer::Bulk, nusb::transfer::In>(NORBERT20K_EP_IN)
            .context("Failed to open Bulk IN endpoint 0x81")?;

        // Wait for FPGA parser idle timeout and drain any stale IN bytes
        thread::sleep(Duration::from_millis(u64::from(PARSER_IDLE_RESET_MS)));
        loop {
            let buf = nusb::transfer::Buffer::new(4096);
            let comp = ep_in.transfer_blocking(buf, Duration::from_millis(10));
            if comp.status.is_err() || comp.actual_len == 0 {
                break;
            }
        }

        Ok(Self {
            _interface: interface,
            ep_out,
            ep_in,
            pending: std::collections::VecDeque::new(),
        })
    }
}

#[cfg(feature = "ftdi")]
impl UsbBulkTransport {
    fn cancel_and_drain_out(&mut self) {
        self.ep_out.cancel_all();
        while self.ep_out.pending() > 0 {
            if self
                .ep_out
                .wait_next_complete(Duration::from_millis(500))
                .is_none()
            {
                break;
            }
        }
    }

    fn cancel_and_drain_in(&mut self) {
        self.ep_in.cancel_all();
        while self.ep_in.pending() > 0 {
            if self
                .ep_in
                .wait_next_complete(Duration::from_millis(500))
                .is_none()
            {
                break;
            }
        }
    }
}

#[cfg(feature = "ftdi")]
#[maybe_async::maybe_async(?Send)]
impl Transport for UsbBulkTransport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        const URB_SIZE: usize = 65_536;
        const MAX_IN_FLIGHT: usize = 4;

        let mut chunks = data.chunks(URB_SIZE);

        loop {
            while self.ep_out.pending() < MAX_IN_FLIGHT {
                if let Some(chunk) = chunks.next() {
                    let mut buf = self.ep_out.allocate(chunk.len());
                    buf.extend_from_slice(chunk);
                    self.ep_out.submit(buf);
                } else {
                    break;
                }
            }
            if self.ep_out.pending() == 0 {
                break;
            }
            let Some(comp) = self.ep_out.wait_next_complete(Duration::from_secs(5)) else {
                self.cancel_and_drain_out();
                bail!("USB Bulk OUT timed out");
            };
            if let Err(e) = comp.status {
                self.cancel_and_drain_out();
                return Err(anyhow!("USB Bulk OUT failed: {e}"));
            }
            if comp.actual_len != comp.buffer.len() {
                self.cancel_and_drain_out();
                bail!(
                    "Short USB Bulk OUT transfer: wrote {} of {} bytes",
                    comp.actual_len,
                    comp.buffer.len()
                );
            }
        }
        Ok(())
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        if !self.pending.is_empty() {
            let n = buffer.len().min(self.pending.len());
            for slot in &mut buffer[..n] {
                *slot = self.pending.pop_front().unwrap();
            }
            return Ok(n);
        }

        // Round request up to actual endpoint max packet size (512 HS / 64 FS)
        let mps = self.ep_in.max_packet_size().max(64);
        const URB_SIZE: usize = 65_536;
        const MAX_IN_FLIGHT: usize = 4;

        // Pipeline multiple 64 KiB URBs for large block reads so xHCI keeps streaming.
        // Never cancel in-flight URBs on a mid-stream short packet (the FPGA's 3 us
        // flush timer can emit a short packet during a DDR3 refresh pause); instead,
        // consume completions in submission order and replenish based on actual bytes
        // received so zero ACKed bytes are ever lost.
        if buffer.len() >= URB_SIZE {
            let mut in_flight_bytes: usize = 0;
            let mut written: usize = 0;

            while written < buffer.len() {
                while self.ep_in.pending() < MAX_IN_FLIGHT
                    && (written + in_flight_bytes) < buffer.len()
                {
                    let rem = buffer.len() - (written + in_flight_bytes);
                    let req = rem.min(URB_SIZE).div_ceil(mps) * mps;
                    self.ep_in.submit(self.ep_in.allocate(req));
                    in_flight_bytes += req;
                }
                if self.ep_in.pending() == 0 {
                    break;
                }
                let Some(comp) = self.ep_in.wait_next_complete(Duration::from_secs(5)) else {
                    self.cancel_and_drain_in();
                    bail!("USB Bulk IN timed out");
                };
                in_flight_bytes = in_flight_bytes.saturating_sub(comp.buffer.requested_len());
                if let Err(e) = comp.status {
                    self.cancel_and_drain_in();
                    return Err(anyhow!("USB Bulk IN failed: {e}"));
                }
                let got = &comp.buffer[..comp.actual_len];
                let copy = got.len().min(buffer.len() - written);
                buffer[written..written + copy].copy_from_slice(&got[..copy]);
                written += copy;
                if got.len() > copy {
                    self.pending.extend(&got[copy..]);
                }
            }
            // Drain any leftover in-flight URBs (only possible if a short packet
            // caused replenishment beyond exact buffer.len()), preserving all bytes.
            if self.ep_in.pending() > 0 {
                self.ep_in.cancel_all();
                while self.ep_in.pending() > 0 {
                    let Some(rem_comp) = self.ep_in.wait_next_complete(Duration::from_millis(500))
                    else {
                        break;
                    };
                    if rem_comp.actual_len > 0 {
                        self.pending.extend(&rem_comp.buffer[..rem_comp.actual_len]);
                    }
                }
            }
            return Ok(written);
        }

        let req_len = buffer.len().max(mps).div_ceil(mps) * mps;
        let buf = self.ep_in.allocate(req_len);
        let comp = self.ep_in.transfer_blocking(buf, Duration::from_secs(5));
        comp.status
            .map_err(|e| anyhow!("USB Bulk IN failed: {e}"))?;
        let got = &comp.buffer[..comp.actual_len];
        let copy = got.len().min(buffer.len());
        buffer[..copy].copy_from_slice(&got[..copy]);
        if got.len() > copy {
            self.pending.extend(&got[copy..]);
        }
        Ok(copy)
    }

    async fn disconnect(&mut self) -> Result<()> {
        Ok(())
    }

    fn is_connected(&self) -> bool {
        true
    }
}
