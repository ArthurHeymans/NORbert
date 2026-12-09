use crate::device::{
    ConnectionKind, FT2232H_PID, FTDI_VID, FlashDevice, NORBERT20K_EP_IN, NORBERT20K_EP_OUT,
    NORBERT20K_PID, NORBERT20K_VID, Transport, UART_BAUD_RATE, validate_sdram_range,
};
use crate::protocol::{
    CMD_VERSION, PARSER_IDLE_RESET_MS, PrefetchFaults, is_supported_protocol_version,
};
use anyhow::{Result, anyhow, bail};
use ftdi_nusb::{FtdiDevice, Interface};
use futures_util::{future::Either, pin_mut};
use gloo_timers::future::TimeoutFuture;
use js_sys::{Function, Promise, Reflect, Uint8Array};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::future::{Future, poll_fn};
use std::rc::Rc;
use std::task::{Poll, Waker};
use wasm_bindgen::{JsCast, closure::Closure, prelude::*};
use wasm_bindgen_futures::JsFuture;
use web_sys::{
    BinaryType, CloseEvent, ErrorEvent, File, MessageEvent, ReadableStreamDefaultReader,
    SerialOptions, SerialPort, UsbDevice, UsbDeviceFilter, UsbDeviceRequestOptions, WebSocket,
    WritableStreamDefaultWriter,
};

const IO_TIMEOUT_MS: u32 = 5_000;
const SERIAL_QUIET_MS: u32 = 50;
const FILE_CHUNK_SIZE: usize = 1024 * 1024;

fn file_length(file: &File) -> Result<usize> {
    let size = file.size();
    if !size.is_finite() || size <= 0.0 || size > u32::MAX as f64 {
        bail!("file size must be between 1 byte and 4 GiB");
    }
    Ok(size as usize)
}

async fn read_file_slice(file: &File, offset: usize, end: usize) -> Result<Vec<u8>> {
    let blob = file
        .slice_with_f64_and_f64(offset as f64, end as f64)
        .map_err(|error| anyhow!(js_value_text(&error)))?;
    let buffer = JsFuture::from(blob.array_buffer())
        .await
        .map_err(|error| anyhow!(js_value_text(&error)))?;
    let data = Uint8Array::new(&buffer).to_vec();
    if data.len() != end - offset {
        bail!("browser returned a truncated file chunk");
    }
    Ok(data)
}

fn js_error(error: impl std::fmt::Display) -> JsValue {
    JsValue::from_str(&format!("{error:#}"))
}

fn js_value_text(error: &JsValue) -> String {
    error.as_string().unwrap_or_else(|| format!("{error:?}"))
}

fn callback_result(result: JsValue) -> Result<()> {
    if result.as_bool() == Some(false) {
        bail!("operation cancelled");
    }
    Ok(())
}

fn with_cleanup_error(primary: anyhow::Error, cleanup: Result<()>) -> anyhow::Error {
    match cleanup {
        Ok(()) => primary,
        Err(cleanup_error) => {
            anyhow!("{primary:#}; connection cleanup also failed: {cleanup_error:#}")
        }
    }
}

async fn timeout<F, T>(future: F, milliseconds: u32, context: &str) -> Result<T>
where
    F: Future<Output = T>,
{
    let timer = TimeoutFuture::new(milliseconds);
    pin_mut!(future);
    pin_mut!(timer);
    match futures_util::future::select(future, timer).await {
        Either::Left((value, _)) => Ok(value),
        Either::Right(((), _)) => Err(anyhow!("{context} timed out")),
    }
}

struct WebSerialTransport {
    port: SerialPort,
    reader: Option<ReadableStreamDefaultReader>,
    writer: Option<WritableStreamDefaultWriter>,
    pending: VecDeque<u8>,
    pending_read: Option<Promise>,
    open: bool,
}

impl WebSerialTransport {
    async fn request() -> Result<(Self, u8)> {
        let window = web_sys::window().ok_or_else(|| anyhow!("window is unavailable"))?;
        let selected = JsFuture::from(window.navigator().serial().request_port())
            .await
            .map_err(|error| anyhow!("Web Serial request failed: {}", js_value_text(&error)))?;
        let port: SerialPort = selected
            .dyn_into()
            .map_err(|_| anyhow!("browser returned an invalid serial port"))?;

        let options = SerialOptions::new(UART_BAUD_RATE);
        options.set_buffer_size(65_536);
        // Opening promises cannot be cancelled safely: a timed-out open may
        // resolve later and leave a port open without an owner to close it.
        JsFuture::from(port.open(&options)).await.map_err(|error| {
            anyhow!("opening Web Serial port failed: {}", js_value_text(&error))
        })?;

        let mut transport = Self {
            port,
            reader: None,
            writer: None,
            pending: VecDeque::new(),
            pending_read: None,
            open: true,
        };

        let setup = async {
            transport.reader = Some(
                ReadableStreamDefaultReader::new(&transport.port.readable())
                    .map_err(|error| anyhow!(js_value_text(&error)))?,
            );
            transport.writer = Some(
                WritableStreamDefaultWriter::new(&transport.port.writable())
                    .map_err(|error| anyhow!(js_value_text(&error)))?,
            );
            transport.resync().await
        }
        .await;

        match setup {
            Ok(version) => Ok((transport, version)),
            Err(error) => {
                let cleanup = transport.shutdown().await;
                Err(with_cleanup_error(error, cleanup))
            }
        }
    }

    async fn resync(&mut self) -> Result<u8> {
        // Send exactly one VERSION request. Reading until its supported reply
        // arrives avoids the old retry race where a late reply from attempt N
        // was mistaken for attempt N+1 and left another reply queued.
        // Waiting first lets the FPGA parser leave an unfinished command.
        TimeoutFuture::new(PARSER_IDLE_RESET_MS).await;
        self.write_bytes(&[CMD_VERSION]).await?;

        let mut examined = 0usize;
        let version = loop {
            let bytes = self
                .read_chunk(256, IO_TIMEOUT_MS, true)
                .await?
                .ok_or_else(|| anyhow!("Web Serial synchronization timed out"))?;
            examined += bytes.len();
            if let Some(version) = bytes
                .iter()
                .rev()
                .copied()
                .find(|version| is_supported_protocol_version(*version))
            {
                break version;
            }
            if examined > 1024 {
                bail!("too much startup noise while synchronizing Web Serial");
            }
        };

        // Drain late startup glitches until the line has been quiet for a
        // short period. A timed-out read promise is retained and reused by the
        // next protocol read, because Web Serial read promises are not
        // cancellable without closing the stream.
        loop {
            match self.read_chunk(256, SERIAL_QUIET_MS, false).await? {
                Some(_) => continue,
                None => return Ok(version),
            }
        }
    }

    fn next_read_promise(&mut self) -> Result<Promise> {
        if let Some(promise) = self.pending_read.take() {
            return Ok(promise);
        }
        let reader = self
            .reader
            .as_ref()
            .ok_or_else(|| anyhow!("Web Serial connection is closed"))?;
        Ok(reader.read())
    }

    async fn read_chunk(
        &mut self,
        maximum: usize,
        milliseconds: u32,
        timeout_is_fatal: bool,
    ) -> Result<Option<Vec<u8>>> {
        if !self.pending.is_empty() {
            let count = maximum.min(self.pending.len());
            return Ok(Some(self.pending.drain(..count).collect()));
        }

        let promise = self.next_read_promise()?;
        let read = timeout(
            JsFuture::from(promise.clone()),
            milliseconds,
            "Web Serial read",
        )
        .await;
        let result = match read {
            Ok(Ok(result)) => result,
            Ok(Err(error)) => {
                let primary = anyhow!("Web Serial read failed: {}", js_value_text(&error));
                let cleanup = self.shutdown().await;
                return Err(with_cleanup_error(primary, cleanup));
            }
            Err(_error) if !timeout_is_fatal => {
                self.pending_read = Some(promise);
                return Ok(None);
            }
            Err(error) => {
                let cleanup = self.shutdown().await;
                return Err(with_cleanup_error(error, cleanup));
            }
        };

        let parsed = (|| -> Result<Option<Vec<u8>>> {
            let done = Reflect::get(&result, &JsValue::from_str("done"))
                .map_err(|error| anyhow!(js_value_text(&error)))?
                .as_bool()
                .unwrap_or(false);
            if done {
                bail!("Web Serial stream closed");
            }

            let value = Reflect::get(&result, &JsValue::from_str("value"))
                .map_err(|error| anyhow!(js_value_text(&error)))?;
            if value.is_null() || value.is_undefined() {
                return Ok(Some(Vec::new()));
            }
            let bytes = Uint8Array::new(&value).to_vec();
            let count = maximum.min(bytes.len());
            self.pending.extend(bytes[count..].iter().copied());
            Ok(Some(bytes[..count].to_vec()))
        })();

        match parsed {
            Ok(value) => Ok(value),
            Err(error) => {
                let cleanup = self.shutdown().await;
                Err(with_cleanup_error(error, cleanup))
            }
        }
    }

    async fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        let bytes = Uint8Array::from(data);
        let write = {
            let writer = self
                .writer
                .as_ref()
                .ok_or_else(|| anyhow!("Web Serial connection is closed"))?;
            timeout(
                JsFuture::from(writer.write_with_chunk(bytes.as_ref())),
                IO_TIMEOUT_MS,
                "Web Serial write",
            )
            .await
        };
        match write {
            Ok(Ok(_)) => Ok(()),
            Ok(Err(error)) => {
                let primary = anyhow!("Web Serial write failed: {}", js_value_text(&error));
                let cleanup = self.shutdown().await;
                Err(with_cleanup_error(primary, cleanup))
            }
            Err(error) => {
                let cleanup = self.shutdown().await;
                Err(with_cleanup_error(error, cleanup))
            }
        }
    }

    async fn shutdown(&mut self) -> Result<()> {
        let mut failures = Vec::new();
        self.pending.clear();
        self.pending_read = None;

        if let Some(reader) = self.reader.take() {
            if let Err(error) = timeout(
                JsFuture::from(reader.cancel()),
                IO_TIMEOUT_MS,
                "cancelling Web Serial reader",
            )
            .await
            .and_then(|result| {
                result
                    .map(|_| ())
                    .map_err(|error| anyhow!(js_value_text(&error)))
            }) {
                failures.push(format!("{error:#}"));
            }
            reader.release_lock();
        }

        if let Some(writer) = self.writer.take() {
            if let Err(error) = timeout(
                JsFuture::from(writer.abort()),
                IO_TIMEOUT_MS,
                "aborting Web Serial writer",
            )
            .await
            .and_then(|result| {
                result
                    .map(|_| ())
                    .map_err(|error| anyhow!(js_value_text(&error)))
            }) {
                failures.push(format!("{error:#}"));
            }
            writer.release_lock();
        }

        if self.open {
            self.open = false;
            if let Err(error) = timeout(
                JsFuture::from(self.port.close()),
                IO_TIMEOUT_MS,
                "closing Web Serial port",
            )
            .await
            .and_then(|result| {
                result
                    .map(|_| ())
                    .map_err(|error| anyhow!(js_value_text(&error)))
            }) {
                failures.push(format!("{error:#}"));
            }
        }

        if failures.is_empty() {
            Ok(())
        } else {
            bail!(failures.join("; "))
        }
    }
}

#[maybe_async::maybe_async(?Send)]
impl Transport for WebSerialTransport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        self.write_bytes(data).await
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        loop {
            let bytes = self
                .read_chunk(buffer.len(), IO_TIMEOUT_MS, true)
                .await?
                .ok_or_else(|| anyhow!("Web Serial read timed out"))?;
            if bytes.is_empty() {
                continue;
            }
            buffer[..bytes.len()].copy_from_slice(&bytes);
            return Ok(bytes.len());
        }
    }

    async fn disconnect(&mut self) -> Result<()> {
        self.shutdown().await
    }

    fn is_connected(&self) -> bool {
        self.open
    }
}

enum WebUsbBackend {
    Ftdi(Box<FtdiDevice>),
    Bulk {
        _interface: nusb::Interface,
        ep_out: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::Out>,
        ep_in: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::In>,
        pending: VecDeque<u8>,
    },
}

struct WebUsbTransport {
    backend: Option<WebUsbBackend>,
}

impl WebUsbTransport {
    async fn request() -> Result<Self> {
        let window = web_sys::window().ok_or_else(|| anyhow!("window is unavailable"))?;
        let ftdi_filter = UsbDeviceFilter::new();
        ftdi_filter.set_vendor_id(FTDI_VID);
        ftdi_filter.set_product_id(FT2232H_PID);
        let bulk_filter = UsbDeviceFilter::new();
        bulk_filter.set_vendor_id(NORBERT20K_VID);
        bulk_filter.set_product_id(NORBERT20K_PID);
        let options = UsbDeviceRequestOptions::new(&[ftdi_filter, bulk_filter]);
        let selected = JsFuture::from(window.navigator().usb().request_device(&options))
            .await
            .map_err(|error| anyhow!("WebUSB request failed: {}", js_value_text(&error)))?;
        let usb_device: UsbDevice = selected
            .dyn_into()
            .map_err(|_| anyhow!("browser returned an invalid USB device"))?;
        let is_norbert20k =
            usb_device.vendor_id() == NORBERT20K_VID && usb_device.product_id() == NORBERT20K_PID;
        let nusb_device = nusb::Device::from_js(usb_device)
            .await
            .map_err(|error| anyhow!("opening WebUSB device failed: {error}"))?;

        if is_norbert20k {
            // Select configuration 1 (also resets FPGA EP1 toggles and clears stale IN data)
            timeout(
                async { nusb_device.set_configuration(1).await },
                IO_TIMEOUT_MS,
                "selecting USB configuration 1",
            )
            .await?
            .map_err(|error| anyhow!("selecting WebUSB configuration 1 failed: {error}"))?;
            let interface = nusb_device
                .claim_interface(0)
                .await
                .map_err(|error| anyhow!("claiming WebUSB interface 0 failed: {error}"))?;
            let ep_out = interface
                .endpoint::<nusb::transfer::Bulk, nusb::transfer::Out>(NORBERT20K_EP_OUT)
                .map_err(|error| anyhow!("opening Bulk OUT EP 0x01 failed: {error}"))?;
            let ep_in = interface
                .endpoint::<nusb::transfer::Bulk, nusb::transfer::In>(NORBERT20K_EP_IN)
                .map_err(|error| anyhow!("opening Bulk IN EP 0x81 failed: {error}"))?;
            TimeoutFuture::new(PARSER_IDLE_RESET_MS).await;
            return Ok(Self {
                backend: Some(WebUsbBackend::Bulk {
                    _interface: interface,
                    ep_out,
                    ep_in,
                    pending: VecDeque::new(),
                }),
            });
        }

        let device = FtdiDevice::open_wasm(nusb_device, Interface::A)
            .await
            .map_err(|error| anyhow!("opening FT2232H channel A failed: {error}"))?;

        let mut transport = Self {
            backend: Some(WebUsbBackend::Ftdi(Box::new(device))),
        };
        let setup = transport.initialize_ftdi().await;
        match setup {
            Ok(()) => Ok(transport),
            Err(error) => {
                let cleanup = transport.shutdown().await;
                Err(with_cleanup_error(error, cleanup))
            }
        }
    }

    fn connection_kind(&self) -> ConnectionKind {
        match self.backend {
            Some(WebUsbBackend::Bulk { .. }) => ConnectionKind::UsbBulk,
            _ => ConnectionKind::Ft245,
        }
    }

    fn backend_mut(&mut self) -> Result<&mut WebUsbBackend> {
        self.backend
            .as_mut()
            .ok_or_else(|| anyhow!("WebUSB connection is closed"))
    }

    async fn initialize_ftdi(&mut self) -> Result<()> {
        let WebUsbBackend::Ftdi(device) = self.backend_mut()? else {
            return Ok(());
        };
        timeout(device.usb_reset(), IO_TIMEOUT_MS, "FT2232H reset")
            .await?
            .map_err(|error| anyhow!(error))?;
        timeout(device.flush_all(), IO_TIMEOUT_MS, "FT2232H flush")
            .await?
            .map_err(|error| anyhow!(error))?;
        timeout(
            device.set_latency_timer(1),
            IO_TIMEOUT_MS,
            "setting FT2232H latency timer",
        )
        .await?
        .map_err(|error| anyhow!(error))?;
        device.set_read_chunksize(65_536);
        device.set_write_chunksize(65_536);

        // Let the FPGA parser time out of glitch bytes or an unfinished
        // command from an earlier session before the first request.
        TimeoutFuture::new(PARSER_IDLE_RESET_MS).await;
        timeout(device.flush_all(), IO_TIMEOUT_MS, "FT2232H flush")
            .await?
            .map_err(|error| anyhow!(error))?;
        Ok(())
    }

    async fn shutdown(&mut self) -> Result<()> {
        let Some(backend) = self.backend.take() else {
            return Ok(());
        };
        match backend {
            WebUsbBackend::Ftdi(mut device) => {
                timeout(device.shutdown(), IO_TIMEOUT_MS, "closing WebUSB device").await
            }
            WebUsbBackend::Bulk { .. } => Ok(()),
        }
    }

    async fn fail<T>(&mut self, primary: anyhow::Error) -> Result<T> {
        let cleanup = self.shutdown().await;
        Err(with_cleanup_error(primary, cleanup))
    }
}

#[maybe_async::maybe_async(?Send)]
impl Transport for WebUsbTransport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        let result: Result<Result<(), anyhow::Error>> = match self.backend_mut()? {
            WebUsbBackend::Ftdi(device) => {
                match timeout(device.write_all(data), IO_TIMEOUT_MS, "WebUSB write").await {
                    Ok(Ok(())) => Ok(Ok(())),
                    Ok(Err(error)) => Ok(Err(anyhow!("WebUSB write failed: {error}"))),
                    Err(error) => Err(error),
                }
            }
            WebUsbBackend::Bulk { ep_out, .. } => {
                let mut err_out = None;
                for chunk in data.chunks(16_384) {
                    ep_out.submit(nusb::transfer::Buffer::from(chunk.to_vec()));
                    match timeout(ep_out.next_complete(), IO_TIMEOUT_MS, "WebUSB bulk OUT").await {
                        Ok(comp) => {
                            if let Err(e) = comp.status {
                                err_out = Some(Ok(Err(anyhow!("WebUSB bulk OUT failed: {e}"))));
                                break;
                            }
                            if comp.actual_len != chunk.len() {
                                err_out = Some(Ok(Err(anyhow!(
                                    "Short WebUSB bulk OUT: {} of {} bytes",
                                    comp.actual_len,
                                    chunk.len()
                                ))));
                                break;
                            }
                        }
                        Err(error) => {
                            err_out = Some(Err(error));
                            break;
                        }
                    }
                }
                err_out.unwrap_or(Ok(Ok(())))
            }
        };
        match result {
            Ok(Ok(())) => Ok(()),
            Ok(Err(error)) => self.fail(error).await,
            Err(error) => self.fail(error).await,
        }
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        let result: Result<Result<usize, anyhow::Error>> = match self.backend_mut()? {
            WebUsbBackend::Ftdi(device) => {
                match timeout(device.read_data(buffer), IO_TIMEOUT_MS, "WebUSB read").await {
                    Ok(Ok(count)) => Ok(Ok(count)),
                    Ok(Err(error)) => Ok(Err(anyhow!("WebUSB read failed: {error}"))),
                    Err(error) => Err(error),
                }
            }
            WebUsbBackend::Bulk { ep_in, pending, .. } => {
                if !pending.is_empty() {
                    let n = buffer.len().min(pending.len());
                    for slot in &mut buffer[..n] {
                        *slot = pending.pop_front().unwrap();
                    }
                    return Ok(n);
                }
                let mps = ep_in.max_packet_size().max(64);
                let req_len = buffer.len().max(mps).div_ceil(mps) * mps;
                ep_in.submit(nusb::transfer::Buffer::new(req_len));
                match timeout(ep_in.next_complete(), IO_TIMEOUT_MS, "WebUSB bulk IN").await {
                    Ok(comp) => match comp.status {
                        Ok(()) => {
                            let got = &comp.buffer[..comp.actual_len];
                            let copy = got.len().min(buffer.len());
                            buffer[..copy].copy_from_slice(&got[..copy]);
                            if got.len() > copy {
                                pending.extend(&got[copy..]);
                            }
                            Ok(Ok(copy))
                        }
                        Err(e) => Ok(Err(anyhow!("WebUSB bulk IN failed: {e}"))),
                    },
                    Err(error) => Err(error),
                }
            }
        };
        match result {
            Ok(Ok(count)) => Ok(count),
            Ok(Err(error)) => self.fail(error).await,
            Err(error) => self.fail(error).await,
        }
    }

    async fn disconnect(&mut self) -> Result<()> {
        self.shutdown().await
    }

    fn is_connected(&self) -> bool {
        self.backend.is_some()
    }
}

struct WsShared {
    pending: VecDeque<u8>,
    open: bool,
    closed: bool,
    error: Option<String>,
    waker: Option<Waker>,
}

impl WsShared {
    fn wake(&mut self) {
        if let Some(w) = self.waker.take() {
            w.wake();
        }
    }
}

struct WebSocketTransport {
    ws: WebSocket,
    shared: Rc<RefCell<WsShared>>,
    _onopen: Closure<dyn FnMut(JsValue)>,
    _onmessage: Closure<dyn FnMut(MessageEvent)>,
    _onerror: Closure<dyn FnMut(ErrorEvent)>,
    _onclose: Closure<dyn FnMut(CloseEvent)>,
}

impl Drop for WebSocketTransport {
    fn drop(&mut self) {
        self.ws.set_onopen(None);
        self.ws.set_onmessage(None);
        self.ws.set_onerror(None);
        self.ws.set_onclose(None);
        let _ = self.ws.close();
    }
}

impl WebSocketTransport {
    async fn connect(url: &str) -> Result<Self> {
        let ws = WebSocket::new(url)
            .map_err(|e| anyhow!("WebSocket({url}) failed: {}", js_value_text(&e)))?;
        ws.set_binary_type(BinaryType::Arraybuffer);

        let shared = Rc::new(RefCell::new(WsShared {
            pending: VecDeque::new(),
            open: false,
            closed: false,
            error: None,
            waker: None,
        }));

        let s_open = shared.clone();
        let onopen = Closure::wrap(Box::new(move |_ev: JsValue| {
            let mut st = s_open.borrow_mut();
            st.open = true;
            st.wake();
        }) as Box<dyn FnMut(JsValue)>);
        ws.set_onopen(Some(onopen.as_ref().unchecked_ref()));

        let s_msg = shared.clone();
        let onmessage = Closure::wrap(Box::new(move |ev: MessageEvent| {
            if let Ok(abuf) = ev.data().dyn_into::<js_sys::ArrayBuffer>() {
                let arr = Uint8Array::new(&abuf);
                let mut bytes = vec![0u8; arr.length() as usize];
                arr.copy_to(&mut bytes);
                let mut st = s_msg.borrow_mut();
                st.pending.extend(bytes);
                st.wake();
            }
        }) as Box<dyn FnMut(MessageEvent)>);
        ws.set_onmessage(Some(onmessage.as_ref().unchecked_ref()));

        let s_err = shared.clone();
        let onerror = Closure::wrap(Box::new(move |_ev: ErrorEvent| {
            let mut st = s_err.borrow_mut();
            st.error = Some("WebSocket error".to_owned());
            st.closed = true;
            st.wake();
        }) as Box<dyn FnMut(ErrorEvent)>);
        ws.set_onerror(Some(onerror.as_ref().unchecked_ref()));

        let s_close = shared.clone();
        let onclose = Closure::wrap(Box::new(move |_ev: CloseEvent| {
            let mut st = s_close.borrow_mut();
            st.closed = true;
            st.open = false;
            st.wake();
        }) as Box<dyn FnMut(CloseEvent)>);
        ws.set_onclose(Some(onclose.as_ref().unchecked_ref()));

        let transport = Self {
            ws,
            shared: shared.clone(),
            _onopen: onopen,
            _onmessage: onmessage,
            _onerror: onerror,
            _onclose: onclose,
        };

        let s_wait = shared;
        let wait_open = poll_fn(|cx| {
            let mut st = s_wait.borrow_mut();
            if st.open {
                Poll::Ready(Ok(()))
            } else if st.closed {
                Poll::Ready(Err(anyhow!(
                    "{}",
                    st.error
                        .as_deref()
                        .unwrap_or("WebSocket closed before open")
                )))
            } else {
                st.waker = Some(cx.waker().clone());
                Poll::Pending
            }
        });
        timeout(wait_open, IO_TIMEOUT_MS, "WebSocket connect").await??;

        Ok(transport)
    }
}

#[maybe_async::maybe_async(?Send)]
impl Transport for WebSocketTransport {
    async fn write_all(&mut self, data: &[u8]) -> Result<()> {
        if !self.is_connected() {
            bail!("WebSocket is disconnected");
        }
        // Send in 1024-byte binary frames to match the RV32 TCP socket buffer cleanly.
        for chunk in data.chunks(1024) {
            // Backpressure if browser TX queue grows large (> 32 KiB), with bounded deadline
            let mut waited_ms: u32 = 0;
            while self.ws.buffered_amount() > 32 * 1024 {
                if !self.is_connected() {
                    bail!("WebSocket closed during write");
                }
                if waited_ms >= IO_TIMEOUT_MS {
                    bail!("WebSocket write backpressure timed out");
                }
                TimeoutFuture::new(2).await;
                waited_ms += 2;
            }
            self.ws
                .send_with_u8_array(chunk)
                .map_err(|e| anyhow!("WebSocket send failed: {}", js_value_text(&e)))?;
        }
        Ok(())
    }

    async fn read(&mut self, buffer: &mut [u8]) -> Result<usize> {
        if buffer.is_empty() {
            return Ok(0);
        }
        let shared = self.shared.clone();
        let wait_rx = poll_fn(|cx| {
            let mut st = shared.borrow_mut();
            if !st.pending.is_empty() {
                let mut n = 0;
                while n < buffer.len() {
                    if let Some(b) = st.pending.pop_front() {
                        buffer[n] = b;
                        n += 1;
                    } else {
                        break;
                    }
                }
                Poll::Ready(Ok(n))
            } else if st.closed {
                Poll::Ready(Err(anyhow!(
                    "{}",
                    st.error.as_deref().unwrap_or("WebSocket closed")
                )))
            } else {
                st.waker = Some(cx.waker().clone());
                Poll::Pending
            }
        });
        timeout(wait_rx, IO_TIMEOUT_MS, "WebSocket read").await?
    }

    async fn disconnect(&mut self) -> Result<()> {
        self.ws.set_onopen(None);
        self.ws.set_onmessage(None);
        self.ws.set_onerror(None);
        self.ws.set_onclose(None);
        let _ = self.ws.close();
        let mut st = self.shared.borrow_mut();
        st.closed = true;
        st.open = false;
        Ok(())
    }

    fn is_connected(&self) -> bool {
        let st = self.shared.borrow();
        st.open && !st.closed
    }
}

/// Browser connection to NORbert over WebUSB, Web Serial, or Ethernet WebSocket.
#[wasm_bindgen]
pub struct WebFlashDevice {
    inner: FlashDevice,
}

#[wasm_bindgen]
impl WebFlashDevice {
    /// Connect to NORbert's on-device Ethernet WebSocket (`/ws`).
    #[wasm_bindgen(js_name = connectWebSocket)]
    pub async fn connect_websocket(url: &str) -> Result<WebFlashDevice, JsValue> {
        let transport = WebSocketTransport::connect(url).await.map_err(js_error)?;
        let inner =
            FlashDevice::new(transport, ConnectionKind::WebSocket, None).map_err(js_error)?;
        Ok(Self { inner })
    }
    /// Show the WebUSB picker filtered to FT2232H devices and open channel A.
    #[wasm_bindgen(js_name = requestUsb)]
    pub async fn request_usb() -> Result<WebFlashDevice, JsValue> {
        let transport = WebUsbTransport::request().await.map_err(js_error)?;
        let kind = transport.connection_kind();
        let inner = FlashDevice::new(transport, kind, None).map_err(js_error)?;
        Ok(Self { inner })
    }

    /// Show the Web Serial picker, open at 2 Mbaud, and synchronize with NORbert.
    #[wasm_bindgen(js_name = requestSerial)]
    pub async fn request_serial() -> Result<WebFlashDevice, JsValue> {
        let (transport, version) = WebSerialTransport::request().await.map_err(js_error)?;
        let inner =
            FlashDevice::new(transport, ConnectionKind::Uart, Some(version)).map_err(js_error)?;
        Ok(Self { inner })
    }

    pub fn is_connected(&self) -> bool {
        self.inner.is_connected()
    }

    pub async fn disconnect(&mut self) -> Result<(), JsValue> {
        self.inner.disconnect().await.map_err(js_error)
    }

    pub async fn get_version(&mut self) -> Result<u8, JsValue> {
        self.inner.get_version().await.map_err(js_error)
    }

    pub async fn supports_emulation_control(&mut self) -> Result<bool, JsValue> {
        self.inner
            .capabilities()
            .await
            .map(|capabilities| capabilities.emulation_control)
            .map_err(js_error)
    }

    pub async fn supports_activity_log(&mut self) -> Result<bool, JsValue> {
        self.inner
            .capabilities()
            .await
            .map(|capabilities| capabilities.activity_log)
            .map_err(js_error)
    }

    pub async fn supports_prefetch_diagnostics(&mut self) -> Result<bool, JsValue> {
        self.inner
            .capabilities()
            .await
            .map(|capabilities| capabilities.prefetch_diagnostics)
            .map_err(js_error)
    }

    pub async fn start(&mut self) -> Result<(), JsValue> {
        self.inner.start_emulation().await.map_err(js_error)
    }

    pub async fn stop(&mut self) -> Result<(), JsValue> {
        self.inner.stop_emulation().await.map_err(js_error)
    }

    pub async fn status(&mut self) -> Result<bool, JsValue> {
        self.inner.status().await.map_err(js_error)
    }

    pub async fn read(&mut self, address: u32, length: u32) -> Result<Vec<u8>, JsValue> {
        self.inner.read(address, length).await.map_err(js_error)
    }

    /// Stream read chunks to JavaScript. The callback receives
    /// `(chunk, completed, total)` and may return `false` to cancel.
    pub async fn read_chunks(
        &mut self,
        address: u32,
        length: u32,
        on_chunk: Function,
    ) -> Result<(), JsValue> {
        let mut completed = 0usize;
        self.inner
            .read_chunks(address, length, |_, chunk| {
                completed += chunk.len();
                let bytes = Uint8Array::from(chunk);
                let result = on_chunk
                    .call3(
                        &JsValue::UNDEFINED,
                        bytes.as_ref(),
                        &JsValue::from_f64(completed as f64),
                        &JsValue::from_f64(length as f64),
                    )
                    .map_err(|error| anyhow!(js_value_text(&error)))?;
                callback_result(result)
            })
            .await
            .map_err(js_error)
    }

    pub async fn write(&mut self, address: u32, data: Vec<u8>) -> Result<(), JsValue> {
        self.inner.write(address, &data).await.map_err(js_error)
    }

    /// Read a browser File in bounded chunks and write it through the shared
    /// transfer session. The callback receives `(completed, total)` and may
    /// return `false` to cancel.
    pub async fn write_file(
        &mut self,
        address: u32,
        file: File,
        on_progress: Function,
    ) -> Result<(), JsValue> {
        self.write_and_verify_file(address, file, false, on_progress)
            .await
    }

    /// Write a browser File and optionally verify it before resuming SPI
    /// emulation. If either the write or verification fails, emulation stays
    /// stopped so the target cannot read partial or unverified data.
    pub async fn write_and_verify_file(
        &mut self,
        address: u32,
        file: File,
        verify: bool,
        on_progress: Function,
    ) -> Result<(), JsValue> {
        let length = file_length(&file).map_err(js_error)?;
        validate_sdram_range(address, length, self.inner.ram_size_bytes(), "write")
            .map_err(js_error)?;
        let was_running = self.inner.prepare_stopped().await.map_err(js_error)?;
        let operation = async {
            self.write_file_raw(address, &file, length, &on_progress)
                .await?;
            if verify {
                self.verify_file_raw(address, &file, length, &on_progress)
                    .await?;
            }
            Ok(())
        }
        .await;
        self.inner
            .finish_stopped_on_success(was_running, operation)
            .await
            .map_err(js_error)
    }

    /// Verify a browser File against SDRAM without retaining either the full
    /// file or a full-device readback in WASM memory.
    pub async fn verify_file(
        &mut self,
        address: u32,
        file: File,
        on_progress: Function,
    ) -> Result<(), JsValue> {
        let length = file_length(&file).map_err(js_error)?;
        validate_sdram_range(address, length, self.inner.ram_size_bytes(), "read")
            .map_err(js_error)?;
        let was_running = self.inner.prepare_stopped().await.map_err(js_error)?;
        let operation = self
            .verify_file_raw(address, &file, length, &on_progress)
            .await;
        self.inner
            .finish_stopped(was_running, operation)
            .await
            .map_err(js_error)
    }

    /// Configure a catalog chip using the same compatibility builder as the CLI.
    /// Omission starts unprotected; protected=true is rejected. UID uses 4B framing.
    pub async fn configure_chip(
        &mut self,
        chip_name: String,
        protected: Option<bool>,
        uid: Option<String>,
    ) -> Result<(), JsValue> {
        let db = crate::chip::ChipDatabase::new();
        let chip = crate::chip::find_chip_by_name(&db, &chip_name).map_err(js_error)?;
        self.configure_selected_chip(chip, protected, uid).await
    }

    /// Explicit generic compatibility path; does not require protocol 9.
    pub async fn configure(
        &mut self,
        jedec_id: Vec<u8>,
        total_size: u32,
        supports_4byte: bool,
        sfdp_table: Vec<u8>,
    ) -> Result<(), JsValue> {
        let jedec_id: [u8; 3] = jedec_id
            .try_into()
            .map_err(|_| js_error("JEDEC ID must contain exactly 3 bytes"))?;
        self.inner
            .configure(jedec_id, total_size, supports_4byte, &sfdp_table)
            .await
            .map_err(js_error)
    }

    pub async fn set_hold(&mut self, enabled: bool) -> Result<(), JsValue> {
        self.inner.set_hold(enabled).await.map_err(js_error)
    }

    pub async fn log_start(&mut self) -> Result<(), JsValue> {
        self.inner.log_start().await.map_err(js_error)
    }

    pub async fn log_stop(&mut self) -> Result<(), JsValue> {
        self.inner.log_stop().await.map_err(js_error)
    }

    pub async fn log_poll(&mut self) -> Result<Vec<u8>, JsValue> {
        self.inner.log_poll().await.map_err(js_error)
    }

    pub async fn log_stop_and_drain(&mut self) -> Result<Vec<u8>, JsValue> {
        self.inner.log_stop_and_drain().await.map_err(js_error)
    }

    pub async fn toctou_set(
        &mut self,
        index: u8,
        start: u32,
        mask: u32,
        replace: u32,
    ) -> Result<(), JsValue> {
        self.inner
            .toctou_set(index, start, mask, replace)
            .await
            .map_err(js_error)
    }

    pub async fn toctou_arm(&mut self, index: u8) -> Result<(), JsValue> {
        self.inner.toctou_arm(index).await.map_err(js_error)
    }

    pub async fn toctou_disarm(&mut self, index: u8) -> Result<(), JsValue> {
        self.inner.toctou_disarm(index).await.map_err(js_error)
    }

    pub async fn toctou_reset(&mut self, index: u8) -> Result<(), JsValue> {
        self.inner.toctou_reset(index).await.map_err(js_error)
    }

    pub async fn toctou_reset_all(&mut self) -> Result<(), JsValue> {
        self.inner.toctou_reset_all().await.map_err(js_error)
    }
}

/// Where the TF card's image goes and what happens after it is loaded.
#[derive(Clone, Copy, Debug)]
pub struct BootDefaults {
    pub offset: u32,
    /// Defaults to the rest of the chip.
    pub size: Option<u32>,
    pub fill: bool,
    pub hold: bool,
    pub start: bool,
}

// Rust-only methods for the egui front end: their types are not exported
// to JavaScript, so they stay out of the #[wasm_bindgen] block.
impl WebFlashDevice {
    /// Configure the exact selected catalog entry, including duplicate names.
    pub async fn configure_selected_chip(
        &mut self,
        chip: &crate::chip::FlashChip,
        protected: Option<bool>,
        uid: Option<String>,
    ) -> Result<(), JsValue> {
        let uid = uid
            .as_deref()
            .map(crate::profile::parse_uid)
            .transpose()
            .map_err(js_error)?;
        self.inner
            .configure_chip(
                chip,
                crate::profile::ChipState {
                    protected,
                    uid,
                    ..Default::default()
                },
            )
            .await
            .map_err(js_error)
    }

    /// Save the image already in DDR3 and this chip's configuration to the
    /// TF card as boot defaults, applying the configuration now.
    pub async fn boot_save(
        &mut self,
        chip: &crate::chip::FlashChip,
        uid: Option<String>,
        defaults: BootDefaults,
        progress: impl FnMut(u8),
    ) -> Result<(), JsValue> {
        let uid = uid
            .as_deref()
            .map(crate::profile::parse_uid)
            .transpose()
            .map_err(js_error)?;
        let plan = crate::boot::BootPlan::new(
            chip,
            crate::profile::ChipState {
                uid,
                ..Default::default()
            },
            crate::boot::ImagePlacement {
                name: crate::protocol::boot::DEFAULT_IMAGE_FILE,
                offset: defaults.offset,
                size: defaults.size,
            },
            defaults.fill.then_some(0xFF),
            defaults.hold,
            defaults.start,
        )
        .map_err(js_error)?;
        self.inner
            .boot_save(&plan, progress)
            .await
            .map_err(js_error)
    }

    /// Apply the TF card's boot defaults now, as at power-on.
    pub async fn boot_apply(&mut self, progress: impl FnMut(u8)) -> Result<(), JsValue> {
        self.inner
            .run_fw_job(crate::protocol::fw::Job::Apply, &[], progress)
            .await
            .map_err(js_error)
    }

    /// Read and clear the sticky SDRAM prefetch fault flags.
    pub async fn prefetch_faults(&mut self) -> Result<PrefetchFaults, JsValue> {
        self.inner.prefetch_faults().await.map_err(js_error)
    }

    async fn write_file_raw(
        &mut self,
        address: u32,
        file: &File,
        length: usize,
        on_progress: &Function,
    ) -> Result<()> {
        let mut offset = 0usize;
        let mut completed = 0usize;
        while offset < length {
            let end = (offset + FILE_CHUNK_SIZE).min(length);
            let data = read_file_slice(file, offset, end).await?;
            let chunk_address = address
                .checked_add(offset as u32)
                .ok_or_else(|| anyhow!("write address overflow"))?;
            self.inner
                .write_raw_with_progress(chunk_address, &data, |written| {
                    completed += written;
                    let result = on_progress
                        .call2(
                            &JsValue::UNDEFINED,
                            &JsValue::from_f64(completed as f64),
                            &JsValue::from_f64(length as f64),
                        )
                        .map_err(|error| anyhow!(js_value_text(&error)))?;
                    callback_result(result)
                })
                .await?;
            offset = end;
        }
        Ok(())
    }

    async fn verify_file_raw(
        &mut self,
        address: u32,
        file: &File,
        length: usize,
        on_progress: &Function,
    ) -> Result<()> {
        let mut offset = 0usize;
        let mut completed = 0usize;
        while offset < length {
            let end = (offset + FILE_CHUNK_SIZE).min(length);
            let expected = read_file_slice(file, offset, end).await?;
            let chunk_address = address
                .checked_add(offset as u32)
                .ok_or_else(|| anyhow!("verification address overflow"))?;
            self.inner
                .read_raw_chunks(
                    chunk_address,
                    expected.len() as u32,
                    |actual_address, actual| {
                        let expected_offset = (actual_address - chunk_address) as usize;
                        let expected_chunk =
                            &expected[expected_offset..expected_offset + actual.len()];
                        if let Some((index, (&wanted, &found))) = expected_chunk
                            .iter()
                            .zip(actual)
                            .enumerate()
                            .find(|(_, (wanted, found))| wanted != found)
                        {
                            bail!(
                                "verification failed at 0x{:08x}: expected 0x{wanted:02x}, got 0x{found:02x}",
                                actual_address + index as u32
                            );
                        }
                        completed += actual.len();
                        let result = on_progress
                            .call2(
                                &JsValue::UNDEFINED,
                                &JsValue::from_f64(completed as f64),
                                &JsValue::from_f64(length as f64),
                            )
                            .map_err(|error| anyhow!(js_value_text(&error)))?;
                        callback_result(result)
                    },
                )
                .await?;
            offset = end;
        }
        Ok(())
    }
}
