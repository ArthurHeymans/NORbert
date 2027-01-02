use crate::device::{ConnectionKind, FlashDevice, Transport, UART_BAUD_RATE};
#[cfg(feature = "ftdi")]
use crate::device::{
    FT2232H_PID, FTDI_VID, NORBERT20K_EP_IN, NORBERT20K_EP_OUT, NORBERT20K_PID, NORBERT20K_VID,
};
use crate::protocol::{
    BUS_READ, BUS_WRITE, FRAME_TIMEOUT_MS, Header, REG_BASE, REG_FAULTS, REG_LOG, WORD,
};
#[cfg(feature = "ftdi")]
use anyhow::anyhow;
use anyhow::{Context, Result, bail};
use serialport::SerialPort;
use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, ToSocketAddrs, UdpSocket};
use std::thread;
use std::time::{Duration, Instant, UNIX_EPOCH};
use zerocopy::little_endian::U16;
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

impl FlashDevice {
    pub(crate) fn open_serial(port_name: &str) -> Result<Self> {
        Ok(Self::new(
            SerialTransport::open(port_name)?,
            ConnectionKind::Uart,
        ))
    }

    pub(crate) fn open_ethernet(target: &str) -> Result<Self> {
        Ok(Self::new(
            UdpTransport::open(target)?,
            ConnectionKind::Ethernet,
        ))
    }

    #[cfg(feature = "ftdi")]
    pub(crate) fn open_ft245(serial: Option<&str>) -> Result<Self> {
        Ok(Self::new(
            Ft245Transport::open(serial)?,
            ConnectionKind::Ft245,
        ))
    }

    #[cfg(feature = "ftdi")]
    pub(crate) fn open_usb_bulk(serial: Option<&str>) -> Result<Self> {
        Ok(Self::new(
            UsbBulkTransport::open(serial)?,
            ConnectionKind::UsbBulk,
        ))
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

        // Loading the FPGA and opening the port both glitch the line, which
        // the bridge delivers as stray bytes some milliseconds later. Let the
        // FPGA drop a frame an earlier session left unfinished, and discard
        // what has arrived; identification skips the rest.
        thread::sleep(Duration::from_millis(u64::from(FRAME_TIMEOUT_MS)));
        port.set_timeout(Duration::from_millis(5))?;
        while port.read(&mut [0; 256]).unwrap_or(0) > 0 {}
        port.set_timeout(Duration::from_secs(2))?;
        Ok(Self { port })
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
        thread::sleep(Duration::from_millis(u64::from(FRAME_TIMEOUT_MS)));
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
        thread::sleep(Duration::from_millis(u64::from(FRAME_TIMEOUT_MS)));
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

// ---------------------------------------------------------------------------
// UDP transport (the Tang Primer 20K's own network port)
// ---------------------------------------------------------------------------

const UDP_PORT: u16 = 5346;
/// Requests in flight. The board has four receive buffers.
const UDP_WINDOW: usize = 4;
const UDP_ATTEMPTS: u32 = 8;
/// Longer than the board waits for an answer of its own bus. Doubles with every
/// attempt, for links or boards that are slower than that.
const UDP_TIMEOUT: Duration = Duration::from_millis(65);
const UDP_MAX_TIMEOUT: Duration = Duration::from_secs(1);

/// Precedes the one bus frame in every datagram, in both directions.
#[derive(Clone, Copy, Debug, FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned)]
#[repr(C)]
struct Envelope {
    magic: u8,
    flags: u8,
    sequence: U16,
    /// Bytes of reply, without this header
    reply_bytes: U16,
    status: U16,
}

impl Envelope {
    const MAGIC: u8 = 0x4e;
    /// The board answers a repeated request from its cache, if it still can.
    const ONCE: u8 = 1 << 1;

    const OK: u16 = 0;
    const BUS_TIMEOUT: u16 = 1;
    const REPLY_LOST: u16 = 2;
    const BAD_REQUEST: u16 = 3;
}

/// A datagram that has been sent.
struct InFlight {
    datagram: Vec<u8>,
    sequence: u16,
    reply_bytes: usize,
    once: bool,
    attempts: u32,
    sent: Instant,
    reply: Option<Vec<u8>>,
}

pub(crate) struct UdpTransport {
    socket: UdpSocket,
    sequence: u16,
    received: VecDeque<u8>,
}

impl UdpTransport {
    pub(crate) fn open(target: &str) -> Result<Self> {
        let address = match target.parse::<IpAddr>() {
            Ok(ip) => SocketAddr::new(ip, UDP_PORT),
            Err(_) => target
                .to_socket_addrs()
                .or_else(|_| (target, UDP_PORT).to_socket_addrs())
                .with_context(|| format!("cannot resolve {target}"))?
                .next()
                .with_context(|| format!("no address for {target}"))?,
        };
        let any: IpAddr = match address {
            SocketAddr::V4(_) => Ipv4Addr::UNSPECIFIED.into(),
            SocketAddr::V6(_) => Ipv6Addr::UNSPECIFIED.into(),
        };
        let socket = UdpSocket::bind((any, 0)).context("failed to open a UDP socket")?;
        socket
            .connect(address)
            .with_context(|| format!("cannot reach {address}"))?;
        socket.set_read_timeout(Some(Duration::from_millis(5)))?;
        // The board remembers the last sequence number of each port.
        let seed = UNIX_EPOCH.elapsed().map_or(0, |time| time.subsec_micros());
        Ok(Self {
            socket,
            sequence: seed as u16,
            received: VecDeque::new(),
        })
    }

    fn transmit(&self, datagram: &[u8]) -> Result<()> {
        match self.socket.send(datagram) {
            // Reports an earlier datagram, see `receive`. This one was not
            // sent, which the next attempt makes up for.
            Err(error) if error.kind() == ErrorKind::ConnectionRefused => Ok(()),
            result => result.map(|_| ()).context("UDP send failed"),
        }
    }

    fn send(&mut self, frame: &[u8]) -> Result<InFlight> {
        let (reply_bytes, once) = describe(frame)?;
        self.sequence = self.sequence.wrapping_add(1);
        let envelope = Envelope {
            magic: Envelope::MAGIC,
            flags: if once { Envelope::ONCE } else { 0 },
            sequence: self.sequence.into(),
            reply_bytes: u16::try_from(reply_bytes)
                .context("reply does not fit in a datagram")?
                .into(),
            status: Envelope::OK.into(),
        };
        let datagram = [envelope.as_bytes(), frame].concat();
        self.transmit(&datagram)?;
        Ok(InFlight {
            datagram,
            sequence: self.sequence,
            reply_bytes,
            once,
            attempts: 1,
            sent: Instant::now(),
            reply: None,
        })
    }

    /// Wait for one datagram, and note what it answers.
    fn receive(&self, window: &mut VecDeque<InFlight>) -> Result<()> {
        let mut buffer = [0; 2048];
        let count = match self.socket.recv(&mut buffer) {
            Ok(count) => count,
            Err(error)
                if matches!(
                    error.kind(),
                    // Nothing listens there yet, or the board is restarting.
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::ConnectionRefused
                ) =>
            {
                return Ok(());
            }
            Err(error) => return Err(error).context("UDP receive failed"),
        };
        let Ok((envelope, data)) = Envelope::read_from_prefix(&buffer[..count]) else {
            return Ok(());
        };
        let Some(request) = window.iter_mut().find(|request| {
            envelope.magic == Envelope::MAGIC
                && request.sequence == envelope.sequence.get()
                && request.reply.is_none()
        }) else {
            return Ok(()); // Answers an attempt that was given up
        };
        match envelope.status.get() {
            Envelope::OK if data.len() == request.reply_bytes => {
                request.reply = Some(data.to_vec());
            }
            // Repeating it is all that is left, which the timeout does.
            Envelope::BUS_TIMEOUT if !request.once => {}
            Envelope::BUS_TIMEOUT => {
                bail!(
                    "the board's bus did not answer in time; the request may have been carried out"
                )
            }
            Envelope::REPLY_LOST => bail!("the reply was lost, and the request cannot be repeated"),
            Envelope::OK => bail!(
                "reply of {} bytes instead of {}",
                data.len(),
                request.reply_bytes
            ),
            Envelope::BAD_REQUEST => {
                bail!("the board rejected the request; a browser may be connected to it")
            }
            status => bail!("unknown answer from the board (status {status})"),
        }
        Ok(())
    }

    fn repeat_late(&self, window: &mut VecDeque<InFlight>) -> Result<()> {
        for request in window.iter_mut().filter(|request| request.reply.is_none()) {
            let timeout = UDP_TIMEOUT * (1 << (request.attempts - 1));
            if request.sent.elapsed() < timeout.min(UDP_MAX_TIMEOUT) {
                continue;
            }
            if request.attempts == UDP_ATTEMPTS {
                bail!("no answer over the network after {UDP_ATTEMPTS} attempts");
            }
            request.attempts += 1;
            request.sent = Instant::now();
            self.transmit(&request.datagram)?;
        }
        Ok(())
    }

    fn run(
        &mut self,
        requests: &mut dyn Iterator<Item = Vec<u8>>,
        on_reply: &mut dyn FnMut(Vec<u8>) -> Result<()>,
    ) -> Result<()> {
        let mut window = VecDeque::with_capacity(UDP_WINDOW);
        loop {
            while window.len() < UDP_WINDOW
                && let Some(frame) = requests.next()
            {
                window.push_back(self.send(&frame)?);
            }
            if window.is_empty() {
                return Ok(());
            }
            self.receive(&mut window)?;
            self.repeat_late(&mut window)?;
            while let Some(reply) = window.front_mut().and_then(|request| request.reply.take()) {
                window.pop_front();
                on_reply(reply)?;
            }
        }
    }
}

/// How many bytes answer a frame, and whether carrying it out twice would
/// differ from once. DRAM and most registers only hold what was written last,
/// but a repeat can arrive after a later write; reading the log or the fault
/// flags also clears them.
fn describe(frame: &[u8]) -> Result<(usize, bool)> {
    let (header, _) = Header::read_from_prefix(frame)
        .ok()
        .context("not a bus frame")?;
    let data = match header.op {
        BUS_READ => usize::from(header.words.get()) * WORD,
        BUS_WRITE => 0,
        op => bail!("not a bus frame: {op:#04x}"),
    };
    let first = header.address.get();
    let last = first.saturating_add(u32::from(header.words.get()).saturating_sub(1));
    let clears = last >= REG_BASE + u32::from(REG_LOG)
        || (first..=last).contains(&(REG_BASE + u32::from(REG_FAULTS)));
    let once = first >= REG_BASE && (header.op == BUS_WRITE || clears);
    Ok((data + WORD, once))
}

#[maybe_async::maybe_async(?Send)]
impl Transport for UdpTransport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        // Padding for byte streams, see `FlashDevice::identify`. A datagram
        // always starts with a frame.
        let frame = data.strip_prefix(&[0; WORD]).unwrap_or(data);
        let mut replies = VecDeque::new();
        self.run(&mut std::iter::once(frame.to_vec()), &mut |reply| {
            replies.extend(reply);
            Ok(())
        })?;
        self.received = replies;
        Ok(())
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        Ok(self.received.read(buffer)?)
    }

    async fn disconnect(&mut self) -> Result<()> {
        Ok(())
    }

    fn is_connected(&self) -> bool {
        true
    }

    async fn exchange(
        &mut self,
        requests: &mut dyn Iterator<Item = Vec<u8>>,
        on_reply: &mut dyn FnMut(Vec<u8>) -> Result<()>,
    ) -> Option<Result<()>> {
        Some(self.run(requests, on_reply))
    }
}
