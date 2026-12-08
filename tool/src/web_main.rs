#![cfg(target_arch = "wasm32")]

use egui::Color32;
use gloo_timers::future::TimeoutFuture;
use js_sys::{Array, Function, Uint8Array};
use norbert_sd_config::{
    DEFAULT_IMAGE_FILENAME, SD_FLAG_AUTOSTART, SD_FLAG_FILL_REST, SD_FLAG_HAS_CHIPCONFIG,
    SD_FLAG_HAS_CHIPPROFILE, SD_FLAG_HAS_IMAGE, SD_FLAG_HOLD, SdDefaultsConfig,
};
use spi_flash_tool::chip::{FlashChip, FlashChipExt};
use spi_flash_tool::gowin::{self, FlashOptions, ProgramProgress};
use spi_flash_tool::profile::{ChipProfile, ChipState};
use spi_flash_tool::sfdp;
use spi_flash_tool::spi_log::{ActivityLog, HEADER};
use spi_flash_tool::{
    PrefetchFaults, WebFlashDevice, capacity_erase_bursts, supports_chip_profile,
};
use std::cell::RefCell;
use std::rc::Rc;
use wasm_bindgen::JsCast;
use wasm_bindgen::closure::Closure;
use wasm_bindgen_futures::{JsFuture, spawn_local};
use web_sys::{
    Blob, BlobPropertyBag, File, HtmlAnchorElement, HtmlCanvasElement, HtmlInputElement, Request,
    RequestInit, Response, Url,
};
use zerocopy::IntoBytes;
use zerocopy::little_endian::U32;

#[derive(Default, PartialEq, Clone, Copy)]
enum Panel {
    #[default]
    Device,
    Bitstream,
    Activity,
    Toctou,
    Wiring,
}

#[derive(Default)]
enum ConnectionState {
    #[default]
    Disconnected,
    Connecting,
    Connected,
    Error(String),
}

struct SharedState {
    device: Option<WebFlashDevice>,
    connection: ConnectionState,
    busy: bool,
    version: Option<u8>,
    running: Option<bool>,
    emulation_control: bool,
    activity_log: bool,
    prefetch_diagnostics: bool,
    hold_enabled: Option<bool>,
    prefetch_faults: Option<PrefetchFaults>,
    status: String,
    status_error: bool,
    pending_file: Option<(String, File)>,
    pending_bitstream_file: Option<(String, Vec<u8>)>,
    read_data: Option<(u32, Vec<u8>)>,
    log_output: String,
    activity: ActivityLog,
    monitoring: bool,
    configured_chip: Option<Rc<FlashChip>>,
    connected_ws_url: Option<String>,
}

impl Default for SharedState {
    fn default() -> Self {
        Self {
            device: None,
            connection: ConnectionState::Disconnected,
            busy: false,
            version: None,
            running: None,
            emulation_control: false,
            activity_log: false,
            prefetch_diagnostics: false,
            hold_enabled: None,
            prefetch_faults: None,
            status: "Choose a transport to connect to NORbert".to_owned(),
            status_error: false,
            pending_file: None,
            pending_bitstream_file: None,
            read_data: None,
            log_output: String::new(),
            activity: ActivityLog::default(),
            monitoring: false,
            configured_chip: None,
            connected_ws_url: None,
        }
    }
}

struct ChipInfo {
    chip: Rc<FlashChip>,
    display_name: String,
}

struct NorbertWebApp {
    state: Rc<RefCell<SharedState>>,
    available_chips: Vec<ChipInfo>,
    selected_chip: Option<Rc<FlashChip>>,
    chip_search: String,
    initial_uid: String,
    panel: Panel,
    read_address: String,
    read_length: String,
    write_address: String,
    upload_name: String,
    upload_file: Option<File>,
    verify_upload: bool,
    bitstream_name: String,
    bitstream_data: Option<Vec<u8>>,
    bitstream_info: String,
    bitstream_flash_offset: String,
    bitstream_verify_flash: bool,
    bitstream_unprotect_flash: bool,
    bitstream_chip_erase: bool,
    toctou_index: String,
    toctou_start: String,
    toctou_mask: String,
    toctou_replace: String,
    ws_url: String,
    sd_image_name: String,
    sd_offset: String,
    sd_size: String,
    sd_autostart: bool,
    sd_hold: bool,
    sd_fill_rest: bool,
}

#[derive(Clone, Copy)]
enum ConnectKind {
    Usb,
    Serial,
    WebSocket,
}

fn default_ws_url() -> String {
    if let Some(win) = web_sys::window()
        && let Ok(host) = win.location().host()
        && !host.is_empty()
    {
        let proto = win.location().protocol().unwrap_or_default();
        let scheme = if proto == "https:" { "wss" } else { "ws" };
        return format!("{scheme}://{host}/ws");
    }
    "ws://192.168.1.200/ws".to_owned()
}

impl NorbertWebApp {
    fn new(_cc: &eframe::CreationContext<'_>) -> Self {
        let available_chips = spi_flash_tool::chip::ChipDatabase::new()
            .iter()
            .cloned()
            .map(|chip| {
                let display_name = format!("{} {}", chip.vendor, chip.name);
                ChipInfo {
                    chip: Rc::new(chip),
                    display_name,
                }
            })
            .collect();

        Self {
            state: Rc::new(RefCell::new(SharedState::default())),
            available_chips,
            selected_chip: None,
            chip_search: String::new(),
            initial_uid: String::new(),
            panel: Panel::Device,
            read_address: "0x000000".to_owned(),
            read_length: "256".to_owned(),
            write_address: "0x000000".to_owned(),
            upload_name: String::new(),
            upload_file: None,
            verify_upload: false,
            bitstream_name: String::new(),
            bitstream_data: None,
            bitstream_info: String::new(),
            bitstream_flash_offset: "0".to_owned(),
            bitstream_verify_flash: true,
            bitstream_unprotect_flash: false,
            bitstream_chip_erase: false,
            toctou_index: "0".to_owned(),
            toctou_start: "0x001000".to_owned(),
            toctou_mask: "0xFFF000".to_owned(),
            toctou_replace: "0x101000".to_owned(),
            ws_url: default_ws_url(),
            sd_image_name: DEFAULT_IMAGE_FILENAME.to_owned(),
            sd_offset: "0x0".to_owned(),
            sd_size: String::new(),
            sd_autostart: true,
            sd_hold: false,
            sd_fill_rest: true,
        }
    }

    fn sd_http_base(&self) -> Result<String, String> {
        let ws_url = self
            .state
            .borrow()
            .connected_ws_url
            .clone()
            .ok_or_else(|| {
                "SD card defaults require an Ethernet WebSocket connection".to_owned()
            })?;
        let trimmed = ws_url.trim().trim_end_matches('/');
        let without_ws = trimmed.strip_suffix("/ws").unwrap_or(trimmed);
        if let Some(rest) = without_ws.strip_prefix("wss://") {
            Ok(format!("https://{rest}"))
        } else if let Some(rest) = without_ws.strip_prefix("ws://") {
            Ok(format!("http://{rest}"))
        } else {
            Err("Invalid WebSocket URL (expected ws:// or wss://)".to_owned())
        }
    }

    fn sd_save(&self, ctx: &egui::Context) {
        let offset = match parse_number(&self.sd_offset) {
            Some(v) if (v & 7) == 0 => v,
            Some(_) => {
                set_error(
                    &mut self.state.borrow_mut(),
                    "SD image offset must be 8-byte aligned".to_owned(),
                );
                return;
            }
            None => {
                set_error(
                    &mut self.state.borrow_mut(),
                    "Invalid SD image offset".to_owned(),
                );
                return;
            }
        };

        let explicit_size = if self.sd_size.trim().is_empty() {
            None
        } else {
            match parse_number(&self.sd_size) {
                Some(v) => Some(v),
                None => {
                    set_error(
                        &mut self.state.borrow_mut(),
                        "Invalid SD image size".to_owned(),
                    );
                    return;
                }
            }
        };

        let mut cfg = SdDefaultsConfig::new();
        cfg.image_offset = U32::new(offset);
        cfg.set_image_filename(self.sd_image_name.trim());
        cfg.set_flag(SD_FLAG_AUTOSTART, self.sd_autostart);
        cfg.set_flag(SD_FLAG_HOLD, self.sd_hold);
        cfg.set_flag(SD_FLAG_FILL_REST, self.sd_fill_rest);

        let chip_opt = self.state.borrow().configured_chip.clone();

        if let Some(chip) = chip_opt {
            let profile = match ChipProfile::build(&chip, ChipState::default()) {
                Ok(p) => p,
                Err(e) => {
                    set_error(
                        &mut self.state.borrow_mut(),
                        format!("SD save profile error: {e}"),
                    );
                    return;
                }
            };
            let sfdp_bytes = match sfdp::generate_sfdp(&chip) {
                Ok(s) if s.len() <= 128 => s,
                Ok(s) => {
                    set_error(
                        &mut self.state.borrow_mut(),
                        format!("SD save SFDP table too large ({} > 128 B)", s.len()),
                    );
                    return;
                }
                Err(e) => {
                    set_error(
                        &mut self.state.borrow_mut(),
                        format!("SD save SFDP error: {e}"),
                    );
                    return;
                }
            };
            let Some(erase_bursts) = capacity_erase_bursts(chip.total_size) else {
                set_error(
                    &mut self.state.borrow_mut(),
                    "Unsupported chip capacity for SD defaults".to_owned(),
                );
                return;
            };
            let mut jedec = [
                chip.jedec_manufacturer,
                (chip.jedec_device >> 8) as u8,
                chip.jedec_device as u8,
            ];
            if profile.as_bytes()[11] & 64 != 0 {
                jedec[1] = chip.jedec_device as u8;
                jedec[2] = 0;
            }
            cfg.jedec_id = jedec;
            cfg.addr_4byte = u8::from(chip.supports_4byte());
            cfg.chip_erase_bursts = U32::new(erase_bursts);
            cfg.chip_size = U32::new(chip.total_size);
            cfg.sfdp_len = sfdp_bytes.len() as u8;
            cfg.sfdp[..sfdp_bytes.len()].copy_from_slice(&sfdp_bytes);
            cfg.profile.copy_from_slice(profile.as_bytes());
            cfg.set_chip_name(&chip.name);
            cfg.set_flag(SD_FLAG_HAS_CHIPCONFIG | SD_FLAG_HAS_CHIPPROFILE, true);

            let img_size = explicit_size.unwrap_or_else(|| chip.total_size.saturating_sub(offset));
            cfg.image_size = U32::new(img_size);
            cfg.set_flag(SD_FLAG_HAS_IMAGE, img_size > 0);
        } else if let Some(img_size) = explicit_size {
            cfg.image_size = U32::new(img_size);
            cfg.set_flag(SD_FLAG_HAS_IMAGE, img_size > 0);
        } else {
            set_error(
                &mut self.state.borrow_mut(),
                "Configure a chip or specify an image size before saving to SD".to_owned(),
            );
            return;
        }
        cfg.finalize_crc();
        if let Err(e) = cfg.validate() {
            set_error(
                &mut self.state.borrow_mut(),
                format!("Invalid SD defaults config: {e:?}"),
            );
            return;
        }

        let base = match self.sd_http_base() {
            Ok(b) => b,
            Err(e) => {
                set_error(&mut self.state.borrow_mut(), e);
                return;
            }
        };
        let url = format!("{base}/api/sd/save");
        let body_bytes = cfg.as_bytes().to_vec();
        self.run_sd_http(
            url,
            Some(body_bytes),
            "Saving defaults + DDR3 image to SD...",
            false,
            ctx,
        );
    }

    fn sd_load(&self, ctx: &egui::Context) {
        let base = match self.sd_http_base() {
            Ok(b) => b,
            Err(e) => {
                set_error(&mut self.state.borrow_mut(), e);
                return;
            }
        };
        let url = format!("{base}/api/sd/load");
        self.run_sd_http(url, None, "Reloading defaults from SD card...", true, ctx);
    }

    fn run_sd_http(
        &self,
        url: String,
        body: Option<Vec<u8>>,
        progress_msg: &'static str,
        invalidate_device_state: bool,
        ctx: &egui::Context,
    ) {
        {
            let mut state = self.state.borrow_mut();
            if state.busy {
                return;
            }
            state.busy = true;
            state.status = progress_msg.to_owned();
            state.status_error = false;
        }
        let state = self.state.clone();
        let ctx = ctx.clone();
        spawn_local(async move {
            let result = sd_http_post(&url, body.as_deref()).await;
            {
                let mut s = state.borrow_mut();
                s.busy = false;
                match result {
                    Ok(msg) => {
                        if invalidate_device_state {
                            s.configured_chip = None;
                            s.running = None;
                            s.hold_enabled = None;
                        }
                        s.status = msg;
                        s.status_error = false;
                    }
                    Err(err) => {
                        s.status = err;
                        s.status_error = true;
                    }
                }
            }
            ctx.request_repaint();
        });
    }

    fn connect(&self, kind: ConnectKind, ctx: &egui::Context) {
        {
            let mut state = self.state.borrow_mut();
            state.connection = ConnectionState::Connecting;
            state.busy = true;
            state.status = match kind {
                ConnectKind::Usb => "Requesting FT245 device access...",
                ConnectKind::Serial => "Requesting UART access...",
                ConnectKind::WebSocket => "Connecting to NORbert Ethernet WebSocket...",
            }
            .to_owned();
            state.status_error = false;
        }

        let state = self.state.clone();
        let repaint = ctx.clone();
        let ws_url = self.ws_url.clone();
        spawn_local(async move {
            let result = match kind {
                ConnectKind::Usb => WebFlashDevice::request_usb().await,
                ConnectKind::Serial => WebFlashDevice::request_serial().await,
                ConnectKind::WebSocket => WebFlashDevice::connect_websocket(&ws_url).await,
            };

            match result {
                Ok(mut device) => {
                    let details = async {
                        let version = device.get_version().await?;
                        let emulation_control = device.supports_emulation_control().await?;
                        let activity_log = device.supports_activity_log().await?;
                        let prefetch_diagnostics = device.supports_prefetch_diagnostics().await?;
                        let running = if emulation_control {
                            Some(device.status().await?)
                        } else {
                            None
                        };
                        Ok::<_, wasm_bindgen::JsValue>((
                            version,
                            emulation_control,
                            activity_log,
                            prefetch_diagnostics,
                            running,
                        ))
                    }
                    .await;

                    match details {
                        Ok((
                            version,
                            emulation_control,
                            activity_log,
                            prefetch_diagnostics,
                            running,
                        )) => {
                            let mut shared = state.borrow_mut();
                            shared.device = Some(device);
                            shared.connection = ConnectionState::Connected;
                            shared.connected_ws_url = match kind {
                                ConnectKind::WebSocket => Some(ws_url.clone()),
                                ConnectKind::Usb | ConnectKind::Serial => None,
                            };
                            shared.version = Some(version);
                            shared.emulation_control = emulation_control;
                            shared.activity_log = activity_log;
                            shared.prefetch_diagnostics = prefetch_diagnostics;
                            shared.running = running;
                            shared.prefetch_faults = None;
                            shared.status = "Connected successfully".to_owned();
                            shared.status_error = false;
                        }
                        Err(error) => {
                            let cleanup = device.disconnect().await;
                            let message = match cleanup {
                                Ok(()) => format!("Connection failed: {}", js_error(error)),
                                Err(cleanup_error) => format!(
                                    "Connection failed: {}; cleanup also failed: {}",
                                    js_error(error),
                                    js_error(cleanup_error)
                                ),
                            };
                            let mut shared = state.borrow_mut();
                            shared.connection = ConnectionState::Error(message.clone());
                            set_error(&mut shared, message);
                        }
                    }
                }
                Err(error) => {
                    let mut shared = state.borrow_mut();
                    shared.connection = ConnectionState::Error(js_error(error.clone()));
                    set_error(
                        &mut shared,
                        format!("Connection failed: {}", js_error(error)),
                    );
                }
            }
            state.borrow_mut().busy = false;
            repaint.request_repaint();
        });
    }

    fn disconnect(&self, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        state.borrow_mut().busy = true;
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => device.disconnect().await,
                None => Ok(()),
            };
            let mut shared = state.borrow_mut();
            shared.busy = false;
            clear_connection_state(&mut shared);
            match result {
                Ok(()) => {
                    shared.status = "Disconnected".to_owned();
                    shared.status_error = false;
                }
                Err(error) => set_error(
                    &mut shared,
                    format!("Disconnect failed: {}", js_error(error)),
                ),
            }
            repaint.request_repaint();
        });
    }

    fn set_running(&self, running: bool, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        {
            let mut shared = state.borrow_mut();
            shared.busy = true;
            shared.status = if running {
                "Starting emulation..."
            } else {
                "Stopping emulation..."
            }
            .to_owned();
        }
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) if running => device.start().await,
                Some(device) => device.stop().await,
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            match result {
                Ok(()) => {
                    if shared.device.is_some() {
                        shared.running = Some(running);
                    }
                    shared.status = if running {
                        "Emulation started"
                    } else {
                        "Emulation stopped"
                    }
                    .to_owned();
                    shared.status_error = false;
                }
                Err(error) => set_error(
                    &mut shared,
                    format!("Operation failed: {}", js_error(error)),
                ),
            }
            repaint.request_repaint();
        });
    }

    fn refresh(&self, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        state.borrow_mut().busy = true;
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => device.status().await,
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            match result {
                Ok(running) => {
                    if shared.device.is_some() {
                        shared.running = Some(running);
                    }
                    shared.status = "Status refreshed".to_owned();
                    shared.status_error = false;
                }
                Err(error) => set_error(&mut shared, format!("Status failed: {}", js_error(error))),
            }
            repaint.request_repaint();
        });
    }

    fn configure_chip(&self, chip: Rc<FlashChip>, ctx: &egui::Context) {
        let uid = (!self.initial_uid.trim().is_empty()).then(|| self.initial_uid.trim().to_owned());
        let state = self.state.clone();
        let repaint = ctx.clone();
        {
            let mut shared = state.borrow_mut();
            shared.busy = true;
            shared.configured_chip = None;
            shared.status = format!("Configuring {} {}...", chip.vendor, chip.name);
            shared.status_error = false;
        }

        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => {
                    device
                        .configure_selected_chip(chip.as_ref(), None, uid)
                        .await
                }
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let running = match device.as_mut() {
                Some(device) if device.is_connected() => device.status().await.ok(),
                _ => None,
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            if shared.device.is_some() {
                shared.running = running;
            }
            match result {
                Ok(()) => {
                    if shared.device.is_some() {
                        shared.configured_chip = Some(chip.clone());
                    }
                    shared.status = format!(
                        "Configured {} {} ({} MiB, JEDEC {:02X} {:04X})",
                        chip.vendor,
                        chip.name,
                        chip.total_size / (1024 * 1024),
                        chip.jedec_manufacturer,
                        chip.jedec_device,
                    );
                    shared.status_error = false;
                }
                Err(error) => set_error(
                    &mut shared,
                    format!("Chip configuration failed: {}", js_error(error)),
                ),
            }
            repaint.request_repaint();
        });
    }

    fn select_file(&self) {
        let document = web_sys::window().unwrap().document().unwrap();
        let input: HtmlInputElement = document
            .create_element("input")
            .unwrap()
            .dyn_into()
            .unwrap();
        input.set_type("file");
        input.set_accept(".bin,.rom,.img,*/*");
        let state = self.state.clone();
        let onchange = Closure::wrap(Box::new(move |event: web_sys::Event| {
            let input: HtmlInputElement = event.target().unwrap().dyn_into().unwrap();
            if let Some(file) = input.files().and_then(|files| files.get(0)) {
                let mut shared = state.borrow_mut();
                shared.pending_file = Some((file.name(), file));
                shared.status = "File selected".to_owned();
                shared.status_error = false;
            }
        }) as Box<dyn FnMut(_)>);
        input.set_onchange(Some(onchange.as_ref().unchecked_ref()));
        onchange.forget();
        input.click();
    }

    fn select_bitstream_file(&self) {
        let document = web_sys::window().unwrap().document().unwrap();
        let input: HtmlInputElement = document
            .create_element("input")
            .unwrap()
            .dyn_into()
            .unwrap();
        input.set_type("file");
        input.set_accept(".fs,*/*");
        let state = self.state.clone();
        let onchange = Closure::wrap(Box::new(move |event: web_sys::Event| {
            let input: HtmlInputElement = event.target().unwrap().dyn_into().unwrap();
            if let Some(file) = input.files().and_then(|files| files.get(0)) {
                let name = file.name();
                let state = state.clone();
                spawn_local(async move {
                    match wasm_bindgen_futures::JsFuture::from(file.array_buffer()).await {
                        Ok(buffer) => {
                            let data = Uint8Array::new(&buffer).to_vec();
                            state.borrow_mut().pending_bitstream_file = Some((name, data));
                        }
                        Err(error) => set_error(
                            &mut state.borrow_mut(),
                            format!("Failed to read bitstream: {}", js_error(error)),
                        ),
                    }
                });
            }
        }) as Box<dyn FnMut(_)>);
        input.set_onchange(Some(onchange.as_ref().unchecked_ref()));
        onchange.forget();
        input.click();
    }

    fn program_bitstream_sram(&self, ctx: &egui::Context) {
        let Some(data) = self.bitstream_data.clone() else {
            set_error(
                &mut self.state.borrow_mut(),
                "Select a Gowin .fs bitstream first".to_owned(),
            );
            return;
        };
        self.run_bitstream_program(data, None, ctx);
    }

    fn program_bitstream_flash(&self, ctx: &egui::Context) {
        let Some(data) = self.bitstream_data.clone() else {
            set_error(
                &mut self.state.borrow_mut(),
                "Select a Gowin .fs bitstream first".to_owned(),
            );
            return;
        };
        let Some(offset) = parse_number(&self.bitstream_flash_offset) else {
            set_error(
                &mut self.state.borrow_mut(),
                "Invalid flash offset".to_owned(),
            );
            return;
        };
        self.run_bitstream_program(
            data,
            Some(FlashOptions {
                offset,
                verify: self.bitstream_verify_flash,
                unprotect: self.bitstream_unprotect_flash,
                chip_erase: self.bitstream_chip_erase,
            }),
            ctx,
        );
    }

    fn run_bitstream_program(
        &self,
        data: Vec<u8>,
        flash_options: Option<FlashOptions>,
        ctx: &egui::Context,
    ) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        {
            let mut shared = state.borrow_mut();
            shared.busy = true;
            shared.status = if flash_options.is_some() {
                "Requesting JTAG adapter to program FPGA flash..."
            } else {
                "Requesting JTAG adapter to program FPGA SRAM..."
            }
            .to_owned();
            shared.status_error = false;
        }
        spawn_local(async move {
            let progress_state = state.clone();
            let progress_repaint = repaint.clone();
            let progress = move |update: ProgramProgress| {
                let mut shared = progress_state.borrow_mut();
                shared.status = format!("{}: {}/{}", update.stage, update.done, update.total);
                progress_repaint.request_repaint();
            };
            let result = match flash_options {
                Some(options) => gowin::program_flash_from_webusb(&data, options, progress).await,
                None => gowin::program_sram_from_webusb(&data, progress).await,
            };
            let mut shared = state.borrow_mut();
            shared.busy = false;
            match result {
                Ok(report) => {
                    shared.status = format!(
                        "FPGA programmed: {} bytes, JTAG IDCODE 0x{:08X}",
                        report.bytes_programmed, report.idcode
                    );
                    shared.status_error = false;
                }
                Err(error) => set_error(&mut shared, format!("FPGA programming failed: {error}")),
            }
            repaint.request_repaint();
        });
    }

    fn write_memory(&self, address: u32, file: File, verify: bool, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        let emulation_control = {
            let mut shared = state.borrow_mut();
            shared.busy = true;
            shared.emulation_control
        };
        spawn_local(async move {
            let progress = Closure::<dyn FnMut(f64, f64) -> bool>::new(|_, _| true);
            let progress_fn: Function = progress.as_ref().unchecked_ref::<Function>().clone();
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => {
                    device
                        .write_and_verify_file(address, file, verify, progress_fn)
                        .await
                }
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let running = if emulation_control {
                match device.as_mut() {
                    Some(device) if device.is_connected() => device.status().await.ok(),
                    _ => None,
                }
            } else {
                None
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            if shared.device.is_some() && emulation_control {
                shared.running = running;
            }
            match result {
                Ok(()) => {
                    shared.status = "Upload complete".to_owned();
                    shared.status_error = false;
                }
                Err(error) => set_error(&mut shared, format!("Upload failed: {}", js_error(error))),
            }
            repaint.request_repaint();
        });
    }

    fn read_memory(&self, address: u32, length: u32, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        state.borrow_mut().busy = true;
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => device.read(address, length).await,
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            match result {
                Ok(data) => {
                    shared.read_data = Some((address, data));
                    shared.status = "Download complete".to_owned();
                    shared.status_error = false;
                }
                Err(error) => {
                    set_error(&mut shared, format!("Download failed: {}", js_error(error)))
                }
            }
            repaint.request_repaint();
        });
    }

    fn set_hold(&self, enabled: bool, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        state.borrow_mut().busy = true;
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => device.set_hold(enabled).await,
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            match result {
                Ok(()) => {
                    if shared.device.is_some() {
                        shared.hold_enabled = Some(enabled);
                    }
                    shared.status = if enabled {
                        "Target flash #HOLD asserted"
                    } else {
                        "Target flash #HOLD released"
                    }
                    .to_owned();
                    shared.status_error = false;
                }
                Err(error) => set_error(
                    &mut shared,
                    format!("Hold control failed: {}", js_error(error)),
                ),
            }
            repaint.request_repaint();
        });
    }

    fn toctou_command(&self, command: ToctouCommand, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        state.borrow_mut().busy = true;
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match (device.as_mut(), command) {
                (
                    Some(device),
                    ToctouCommand::Set {
                        index,
                        start,
                        mask,
                        replace,
                    },
                ) => device.toctou_set(index, start, mask, replace).await,
                (Some(device), ToctouCommand::Arm(index)) => device.toctou_arm(index).await,
                (Some(device), ToctouCommand::Disarm(index)) => device.toctou_disarm(index).await,
                (Some(device), ToctouCommand::Reset(index)) => device.toctou_reset(index).await,
                (Some(device), ToctouCommand::ResetAll) => device.toctou_reset_all().await,
                (None, _) => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            match result {
                Ok(()) => {
                    shared.status = "TOCTOU configuration updated".to_owned();
                    shared.status_error = false;
                }
                Err(error) => set_error(
                    &mut shared,
                    format!("TOCTOU command failed: {}", js_error(error)),
                ),
            }
            repaint.request_repaint();
        });
    }

    /// Read and clear the sticky SDRAM prefetch fault flags, so the panel
    /// can say whether the fast read path kept up during the last run.
    fn check_prefetch(&self, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        {
            let mut shared = state.borrow_mut();
            shared.busy = true;
            shared.prefetch_faults = None;
            shared.status = "Checking SDRAM prefetch...".to_owned();
            shared.status_error = false;
        }
        spawn_local(async move {
            let mut device = state.borrow_mut().device.take();
            let result = match device.as_mut() {
                Some(device) => device.prefetch_faults().await,
                None => Err(wasm_bindgen::JsValue::from_str("No device connected")),
            };
            let mut shared = state.borrow_mut();
            restore_device(&mut shared, device);
            shared.busy = false;
            match result {
                Ok(faults) => {
                    shared.status = if faults.underrun && faults.thin {
                        "SDRAM prefetch: UNDERRUN and thin margin - the target read stale data"
                    } else if faults.underrun {
                        "SDRAM prefetch: UNDERRUN - a burst was shifted out before it filled, so the target read stale data"
                    } else if faults.thin {
                        "SDRAM prefetch: thin margin - a burst had not landed when its first byte was needed"
                    } else {
                        "SDRAM prefetch: no faults"
                    }
                    .to_owned();
                    shared.status_error = faults.underrun;
                    if shared.device.is_some() {
                        shared.prefetch_faults = Some(faults);
                    }
                }
                Err(error) => set_error(
                    &mut shared,
                    format!("Prefetch check failed: {}", js_error(error)),
                ),
            }
            repaint.request_repaint();
        });
    }

    fn start_monitor(&self, ctx: &egui::Context) {
        let state = self.state.clone();
        let repaint = ctx.clone();
        {
            let mut shared = state.borrow_mut();
            shared.busy = true;
            shared.monitoring = true;
            shared.activity = ActivityLog::default();
            if shared.log_output.is_empty() {
                shared.log_output = format!("{HEADER}\n");
            }
            shared.status = "Starting SPI activity capture...".to_owned();
            shared.status_error = false;
        }
        spawn_local(async move {
            let Some(mut device) = state.borrow_mut().device.take() else {
                let mut shared = state.borrow_mut();
                shared.busy = false;
                shared.monitoring = false;
                set_error(&mut shared, "No device connected".to_owned());
                return;
            };
            if let Err(error) = device.log_start().await {
                let mut shared = state.borrow_mut();
                restore_device(&mut shared, Some(device));
                shared.busy = false;
                shared.monitoring = false;
                set_error(
                    &mut shared,
                    format!("Failed to start activity capture: {}", js_error(error)),
                );
                repaint.request_repaint();
                return;
            }
            state.borrow_mut().status = "SPI activity capture running".to_owned();

            while state.borrow().monitoring {
                let mut idle = false;
                match device.log_poll().await {
                    Ok(data) if !data.is_empty() => {
                        decode_log_packets(&mut state.borrow_mut(), &data)
                    }
                    Ok(_) => {
                        idle = true;
                    }
                    Err(error) => {
                        let mut shared = state.borrow_mut();
                        set_error(
                            &mut shared,
                            format!("Activity capture failed: {}", js_error(error)),
                        );
                        shared.monitoring = false;
                    }
                }
                repaint.request_repaint();
                if idle && state.borrow().monitoring {
                    TimeoutFuture::new(10).await;
                }
            }

            let stop_result = if device.is_connected() {
                Some(device.log_stop_and_drain().await)
            } else {
                None
            };
            let mut shared = state.borrow_mut();
            if let Some(Ok(remaining)) = &stop_result
                && !remaining.is_empty()
            {
                decode_log_packets(&mut shared, remaining);
            }
            restore_device(&mut shared, Some(device));
            shared.busy = false;
            shared.monitoring = false;
            match stop_result {
                Some(Ok(_)) if !shared.status_error => {
                    shared.status = "SPI activity capture stopped".to_owned();
                }
                Some(Ok(_)) | None => {}
                Some(Err(error)) if !shared.status_error => set_error(
                    &mut shared,
                    format!("Failed to stop activity capture: {}", js_error(error)),
                ),
                Some(Err(error)) => {
                    shared
                        .status
                        .push_str(&format!(" (stop/drain also failed: {})", js_error(error)));
                }
            }
            repaint.request_repaint();
        });
    }

    fn stop_monitor(&self) {
        let mut state = self.state.borrow_mut();
        state.monitoring = false;
        state.status = "Stopping SPI activity capture...".to_owned();
    }

    fn bitstream_panel(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.heading("FPGA Bitstream");
        ui.separator();
        ui.label(
            "Program the Tang Primer 25K from the browser using an external FT2232H wired to the Dock's external-JTAG header. This ports the Gowin GW5A subset of openFPGALoader to Rust/WASM on top of ftdi-nusb and WebUSB.",
        );
        ui.label(
            "Download spi_flash.fs from the latest GitHub release, or choose a locally built .fs file.",
        );
        ui.hyperlink_to(
            "Download latest release bitstream",
            "https://github.com/ArthurHeymans/NORbert/releases/latest/download/spi_flash.fs",
        );

        ui.add_space(8.0);
        egui::CollapsingHeader::new("FT2232H to Dock JTAG wiring")
            .default_open(true)
            .show(ui, |ui| {
                ui.label(
                    "Dock schematic revision 60033 calls the external-JTAG connector J7. Use FT2232H channel A in MPSSE mode:",
                );
                egui::Grid::new("jtag_wiring")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("FT2232H A");
                        ui.strong("J7 pin");
                        ui.strong("Signal");
                        ui.end_row();
                        for (ftdi, pin, signal) in [
                            ("AD3 / CS", "1", "TMS"),
                            ("AD1 / DO", "2", "TDI"),
                            ("AD0 / SK", "3", "TCK"),
                            ("AD2 / DI", "5", "TDO"),
                            ("GND", "6", "GND"),
                            ("VIO reference", "7", "3V3"),
                            ("GND", "8", "BL616_EN"),
                        ] {
                            ui.monospace(ftdi);
                            ui.monospace(pin);
                            ui.monospace(signal);
                            ui.end_row();
                        }
                    });
                ui.colored_label(
                    Color32::YELLOW,
                    "Leave J7 pin 4 (+5V) unconnected. Grounding BL616_EN disables the onboard debugger while the external adapter is attached. Do not use 3V3 as a target power output.",
                );
            });

        ui.add_space(12.0);
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !self.state.borrow().busy,
                    egui::Button::new("Choose .fs File..."),
                )
                .clicked()
            {
                self.select_bitstream_file();
            }
            if self.bitstream_name.is_empty() {
                ui.label("No bitstream selected");
            } else {
                ui.label(&self.bitstream_name);
            }
        });
        if !self.bitstream_info.is_empty() {
            ui.label(&self.bitstream_info);
        }

        let (busy, transport_connected) = {
            let state = self.state.borrow();
            (state.busy, state.device.is_some())
        };
        let can_program = self.bitstream_data.is_some() && !busy && !transport_connected;

        ui.add_space(12.0);
        ui.heading("Volatile SRAM");
        ui.label("Loads immediately and is lost when the board is powered off.");
        if ui
            .add_enabled(can_program, egui::Button::new("Program SRAM via WebUSB"))
            .clicked()
        {
            self.program_bitstream_sram(ctx);
        }

        ui.add_space(12.0);
        ui.heading("Persistent Flash");
        ui.label("Writes the board's external configuration flash. The FPGA loads it at power-on.");
        ui.horizontal(|ui| {
            ui.label("Flash offset:");
            ui.add(
                egui::TextEdit::singleline(&mut self.bitstream_flash_offset).desired_width(100.0),
            );
            ui.checkbox(&mut self.bitstream_verify_flash, "Verify");
            ui.checkbox(&mut self.bitstream_unprotect_flash, "Clear protection bits");
            ui.checkbox(&mut self.bitstream_chip_erase, "Erase whole chip");
        });
        if ui
            .add_enabled(can_program, egui::Button::new("Program Flash via WebUSB"))
            .clicked()
        {
            self.program_bitstream_flash(ctx);
        }

        ui.add_space(12.0);
        if transport_connected {
            ui.colored_label(
                Color32::YELLOW,
                "Disconnect the current NORbert transport before programming. An FT245 connection already owns FT2232H interface A.",
            );
        }
        ui.label(
            "WebUSB requires Chromium and HTTPS or localhost. On Linux, FT2232H interface A must not be claimed by ftdi_sio; on Windows, it must use the WinUSB driver.",
        );
    }

    fn device_panel(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.heading("Device");
        ui.separator();

        let state = self.state.borrow();
        let connected = matches!(state.connection, ConnectionState::Connected);
        let connecting = matches!(state.connection, ConnectionState::Connecting);
        let busy = state.busy;
        let version = state.version;
        let running = state.running;
        let emulation_control = state.emulation_control;
        let prefetch_diagnostics = state.prefetch_diagnostics;
        let prefetch_faults = state.prefetch_faults;
        let configured_chip = state.configured_chip.clone();
        drop(state);

        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !connected && !connecting && !busy,
                    egui::Button::new("Connect Ethernet (WebSocket)"),
                )
                .clicked()
            {
                self.connect(ConnectKind::WebSocket, ctx);
            }
            ui.add_enabled(
                !connected && !connecting && !busy,
                egui::TextEdit::singleline(&mut self.ws_url)
                    .desired_width(210.0)
                    .hint_text("ws://192.168.0.112/ws"),
            );
            if ui
                .add_enabled(
                    !connected && !connecting && !busy,
                    egui::Button::new("Connect FT245 (WebUSB)"),
                )
                .clicked()
            {
                self.connect(ConnectKind::Usb, ctx);
            }
            if ui
                .add_enabled(
                    !connected && !connecting && !busy,
                    egui::Button::new("Connect UART (Web Serial)"),
                )
                .clicked()
            {
                self.connect(ConnectKind::Serial, ctx);
            }
            if ui
                .add_enabled(connected && !busy, egui::Button::new("Disconnect"))
                .clicked()
            {
                self.disconnect(ctx);
            }
            if connecting {
                ui.spinner();
            }
        });

        match &self.state.borrow().connection {
            ConnectionState::Disconnected => {
                ui.label("No device connected");
            }
            ConnectionState::Connecting => {
                ui.label("Requesting browser device access...");
            }
            ConnectionState::Connected => {
                ui.label(egui::RichText::new("Connected").color(Color32::GREEN));
            }
            ConnectionState::Error(error) => {
                ui.label(egui::RichText::new(error).color(Color32::RED));
            }
        }

        if connected {
            ui.add_space(16.0);
            ui.separator();
            ui.heading("Device Information");
            egui::Grid::new("device_info")
                .num_columns(2)
                .spacing([20.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Protocol version:");
                    ui.label(version.map_or_else(|| "Unknown".to_owned(), |v| v.to_string()));
                    ui.end_row();
                    ui.label("Emulation:");
                    ui.label(match running {
                        Some(true) => "Running",
                        Some(false) => "Stopped",
                        None => "Unavailable",
                    });
                    ui.end_row();
                    ui.label("Emulated chip:");
                    ui.label(configured_chip.as_ref().map_or_else(
                        || "Not configured".to_owned(),
                        |chip| format!("{} {}", chip.vendor, chip.name),
                    ));
                    ui.end_row();
                    ui.label("SDRAM prefetch:");
                    match prefetch_faults {
                        _ if !prefetch_diagnostics => {
                            ui.label("Unavailable (requires protocol 6)");
                        }
                        None => {
                            ui.label("Not checked");
                        }
                        Some(faults) if faults.underrun => {
                            let message = if faults.thin {
                                "UNDERRUN + thin margin: stale data served"
                            } else {
                                "UNDERRUN: stale data served"
                            };
                            ui.label(egui::RichText::new(message).color(Color32::RED));
                        }
                        Some(faults) if faults.thin => {
                            ui.label(egui::RichText::new("Thin margin").color(Color32::YELLOW));
                        }
                        Some(_) => {
                            ui.label(egui::RichText::new("No faults").color(Color32::GREEN));
                        }
                    }
                    ui.end_row();
                });

            ui.horizontal(|ui| {
                if ui
                    .add_enabled(!busy && prefetch_diagnostics, egui::Button::new("Check prefetch"))
                    .clicked()
                {
                    self.check_prefetch(ctx);
                }
                ui.label(
                    "Reports and clears the FPGA's SDRAM prefetch fault flags. Run it after a target read to confirm the data it received was not served from a burst that had not landed in time.",
                );
            });

            ui.add_space(16.0);
            ui.separator();
            ui.heading("Flash Chip");
            ui.label("Conventional SDR SPI NOR compatibility (requires protocol 9). Geometry limits are validated.");
            let chip_profiles = version.is_some_and(supports_chip_profile);
            if !chip_profiles {
                ui.label("Chip selection unavailable on this bitstream; protocol 9 is required.");
            }
            ui.label("Always unprotected; status/lock writes do not restrict array operations.");
            ui.horizontal(|ui| {
                ui.label("UID (optional):");
                ui.add(
                    egui::TextEdit::singleline(&mut self.initial_uid)
                        .hint_text("16 hex digits; stable 4B response"),
                );
            });

            let mut chip_to_configure = None;
            let popup_id = ui.make_persistent_id("chip_selector_popup");
            let selected_text = self.selected_chip.as_ref().map_or_else(
                || "Select chip...".to_owned(),
                |chip| {
                    format!(
                        "{} {} ({} MiB)",
                        chip.vendor,
                        chip.name,
                        chip.total_size / (1024 * 1024),
                    )
                },
            );
            let response = ui.add_enabled(
                !busy && chip_profiles,
                egui::Button::new(format!("{selected_text} ▼")).min_size(egui::vec2(500.0, 0.0)),
            );
            if response.clicked() {
                ui.memory_mut(|memory| memory.toggle_popup(popup_id));
            }
            let search_id = ui.make_persistent_id("chip_search_field");
            egui::popup::popup_below_widget(
                ui,
                popup_id,
                &response,
                egui::popup::PopupCloseBehavior::CloseOnClickOutside,
                |ui| {
                    ui.set_min_width(500.0);
                    ui.add(
                        egui::TextEdit::singleline(&mut self.chip_search)
                            .id(search_id)
                            .hint_text("Search chips..."),
                    )
                    .request_focus();
                    ui.separator();
                    let search = self.chip_search.to_lowercase();
                    egui::ScrollArea::vertical()
                        .max_height(500.0)
                        .show(ui, |ui| {
                            for chip_info in &self.available_chips {
                                if (search.is_empty()
                                    || chip_info.display_name.to_lowercase().contains(&search))
                                    && ui
                                        .selectable_label(
                                            self.selected_chip.as_ref().is_some_and(|selected| {
                                                Rc::ptr_eq(selected, &chip_info.chip)
                                            }),
                                            &chip_info.display_name,
                                        )
                                        .clicked()
                                {
                                    chip_to_configure = Some(chip_info.chip.clone());
                                    ui.memory_mut(|memory| memory.close_popup());
                                }
                            }
                        });
                },
            );
            if let Some(chip) = chip_to_configure {
                self.configure_chip(chip, ctx);
            }

            if let Some(chip) = configured_chip.as_ref() {
                ui.label(format!(
                    "JEDEC {:02X} {:04X} · {} KiB · {}-byte addressing",
                    chip.jedec_manufacturer,
                    chip.jedec_device,
                    chip.total_size / 1024,
                    if chip.supports_4byte() { 4 } else { 3 },
                ));
            }

            ui.add_space(16.0);
            ui.separator();
            ui.heading("Control");
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(
                        emulation_control && running != Some(true) && !busy,
                        egui::Button::new("Start"),
                    )
                    .clicked()
                {
                    self.set_running(true, ctx);
                }
                if ui
                    .add_enabled(
                        emulation_control && running == Some(true) && !busy,
                        egui::Button::new("Stop"),
                    )
                    .clicked()
                {
                    self.set_running(false, ctx);
                }
                if ui
                    .add_enabled(emulation_control && !busy, egui::Button::new("Refresh"))
                    .clicked()
                {
                    self.refresh(ctx);
                }
            });
            ui.horizontal(|ui| {
                ui.label("Target flash #HOLD:");
                let hold_enabled = self.state.borrow().hold_enabled;
                if ui
                    .add_enabled(
                        !busy && hold_enabled != Some(true),
                        egui::Button::new("Assert"),
                    )
                    .clicked()
                {
                    self.set_hold(true, ctx);
                }
                if ui
                    .add_enabled(
                        !busy && hold_enabled != Some(false),
                        egui::Button::new("Release"),
                    )
                    .clicked()
                {
                    self.set_hold(false, ctx);
                }
            });

            let is_websocket = self.state.borrow().connected_ws_url.is_some();
            if is_websocket {
                ui.add_space(16.0);
                ui.separator();
                ui.heading("SD Card Defaults (Applied on Reset)");
                ui.horizontal(|ui| {
                    ui.label("Image file:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.sd_image_name).desired_width(110.0),
                    );
                    ui.label("Offset:");
                    ui.add(egui::TextEdit::singleline(&mut self.sd_offset).desired_width(80.0));
                    ui.label("Size (blank = chip):");
                    ui.add(egui::TextEdit::singleline(&mut self.sd_size).desired_width(90.0));
                });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.sd_autostart, "Autostart SPI");
                    ui.checkbox(&mut self.sd_hold, "Assert #HOLD");
                    ui.checkbox(&mut self.sd_fill_rest, "Fill rest with 0xFF");
                });
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(!busy, egui::Button::new("Save Current State to SD"))
                        .clicked()
                    {
                        self.sd_save(ctx);
                    }
                    if ui
                        .add_enabled(!busy, egui::Button::new("Reload from SD"))
                        .clicked()
                    {
                        self.sd_load(ctx);
                    }
                });
            }

            ui.add_space(16.0);
            ui.separator();
            ui.heading("Memory");
            ui.label("Upload to Device:");
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(!busy, egui::Button::new("Select File..."))
                    .clicked()
                {
                    self.select_file();
                }
                if !self.upload_name.is_empty() {
                    ui.label(format!(
                        "{} ({} bytes)",
                        self.upload_name,
                        self.upload_file
                            .as_ref()
                            .map_or(0, |file| file.size() as usize)
                    ));
                }
            });
            ui.horizontal(|ui| {
                ui.label("Start Address:");
                ui.add(egui::TextEdit::singleline(&mut self.write_address).desired_width(120.0));
                let parsed = parse_number(&self.write_address);
                if ui
                    .add_enabled(
                        self.upload_file.is_some() && parsed.is_some() && !busy,
                        egui::Button::new("Upload"),
                    )
                    .clicked()
                {
                    self.write_memory(
                        parsed.unwrap(),
                        self.upload_file.clone().unwrap(),
                        self.verify_upload,
                        ctx,
                    );
                }
            });
            ui.checkbox(&mut self.verify_upload, "Verify after upload");

            ui.add_space(8.0);
            ui.separator();
            ui.label("Download from Device:");
            ui.horizontal(|ui| {
                ui.label("Address:");
                ui.add(egui::TextEdit::singleline(&mut self.read_address).desired_width(120.0));
                ui.label("Length:");
                ui.add(egui::TextEdit::singleline(&mut self.read_length).desired_width(120.0));
                let address = parse_number(&self.read_address);
                let length = parse_number(&self.read_length);
                if ui
                    .add_enabled(
                        address.is_some() && length.is_some() && !busy,
                        egui::Button::new("Download"),
                    )
                    .clicked()
                {
                    self.read_memory(address.unwrap(), length.unwrap(), ctx);
                }
            });
            if let Some((base, data)) = self.state.borrow().read_data.as_ref() {
                ui.horizontal(|ui| {
                    ui.label(format!("{} bytes ready", data.len()));
                    if ui.button("Save As...").clicked() {
                        save_file(data, "norbert-dump.bin");
                    }
                });
                egui::ScrollArea::vertical()
                    .max_height(180.0)
                    .show(ui, |ui| {
                        ui.code(hex_dump(&data[..data.len().min(4096)], *base));
                    });
            }
        }
    }

    fn toctou_panel(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.heading("TOCTOU Traps");
        ui.separator();
        let state = self.state.borrow();
        let connected = matches!(state.connection, ConnectionState::Connected);
        let busy = state.busy;
        drop(state);
        if !connected {
            ui.label("Connect to a device first.");
            return;
        }

        ui.label("Configure one of four address-match traps. The first matching read passes through; subsequent reads are redirected.");
        egui::Grid::new("toctou_fields")
            .num_columns(2)
            .spacing([20.0, 8.0])
            .show(ui, |ui| {
                ui.label("Trap index (0-3):");
                ui.text_edit_singleline(&mut self.toctou_index);
                ui.end_row();
                ui.label("Start address:");
                ui.text_edit_singleline(&mut self.toctou_start);
                ui.end_row();
                ui.label("Match mask:");
                ui.text_edit_singleline(&mut self.toctou_mask);
                ui.end_row();
                ui.label("Replacement base:");
                ui.text_edit_singleline(&mut self.toctou_replace);
                ui.end_row();
            });

        let index = parse_number(&self.toctou_index)
            .and_then(|value| u8::try_from(value).ok())
            .filter(|value| *value < 4);
        let start = parse_number(&self.toctou_start);
        let mask = parse_number(&self.toctou_mask);
        let replace = parse_number(&self.toctou_replace);
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    index.is_some()
                        && start.is_some()
                        && mask.is_some()
                        && replace.is_some()
                        && !busy,
                    egui::Button::new("Set"),
                )
                .clicked()
            {
                self.toctou_command(
                    ToctouCommand::Set {
                        index: index.unwrap(),
                        start: start.unwrap(),
                        mask: mask.unwrap(),
                        replace: replace.unwrap(),
                    },
                    ctx,
                );
            }
            if ui
                .add_enabled(index.is_some() && !busy, egui::Button::new("Arm"))
                .clicked()
            {
                self.toctou_command(ToctouCommand::Arm(index.unwrap()), ctx);
            }
            if ui
                .add_enabled(index.is_some() && !busy, egui::Button::new("Disarm"))
                .clicked()
            {
                self.toctou_command(ToctouCommand::Disarm(index.unwrap()), ctx);
            }
            if ui
                .add_enabled(index.is_some() && !busy, egui::Button::new("Reset trigger"))
                .clicked()
            {
                self.toctou_command(ToctouCommand::Reset(index.unwrap()), ctx);
            }
            if ui
                .add_enabled(!busy, egui::Button::new("Reset all"))
                .clicked()
            {
                self.toctou_command(ToctouCommand::ResetAll, ctx);
            }
        });
        if index.is_none() {
            ui.label(
                egui::RichText::new("Trap index must be between 0 and 3.").color(Color32::RED),
            );
        }
    }

    fn activity_panel(&self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.heading("SPI Activity");
        ui.separator();
        let state = self.state.borrow();
        let connected = matches!(state.connection, ConnectionState::Connected);
        let supported = state.activity_log;
        let monitoring = state.monitoring;
        let busy = state.busy;
        drop(state);
        if !connected {
            ui.label("Connect to a device first.");
            return;
        }
        ui.horizontal(|ui| {
            if ui
                .add_enabled(supported && !busy, egui::Button::new("Start Capture"))
                .clicked()
            {
                self.start_monitor(ctx);
            }
            if ui
                .add_enabled(monitoring, egui::Button::new("Stop Capture"))
                .clicked()
            {
                self.stop_monitor();
            }
            if ui.button("Clear").clicked() {
                let mut state = self.state.borrow_mut();
                state.log_output.clear();
                state.activity = ActivityLog::default();
            }
        });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .show(ui, |ui| {
                let mut state = self.state.borrow_mut();
                ui.add(
                    egui::TextEdit::multiline(&mut state.log_output)
                        .font(egui::TextStyle::Monospace)
                        .desired_width(f32::INFINITY)
                        .interactive(false),
                );
            });
    }
}

#[derive(Clone, Copy)]
enum ToctouCommand {
    Set {
        index: u8,
        start: u32,
        mask: u32,
        replace: u32,
    },
    Arm(u8),
    Disarm(u8),
    Reset(u8),
    ResetAll,
}

impl eframe::App for NorbertWebApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.selected_chip = self.state.borrow().configured_chip.clone();

        if let Some((name, file)) = self.state.borrow_mut().pending_file.take() {
            self.upload_name = name;
            self.upload_file = Some(file);
        }

        let pending_bitstream = self.state.borrow_mut().pending_bitstream_file.take();
        if let Some((name, data)) = pending_bitstream {
            self.bitstream_name.clear();
            self.bitstream_info.clear();
            self.bitstream_data = None;
            match gowin::inspect_bitstream(&data) {
                Ok(info) => {
                    self.bitstream_info = format!(
                        "{} SRAM bytes, {} flash bytes, target IDCODE 0x{:08X}, checksum 0x{:08X}",
                        info.sram_bytes, info.flash_bytes, info.idcode, info.checksum
                    );
                    self.bitstream_name = name;
                    self.bitstream_data = Some(data);
                    let mut state = self.state.borrow_mut();
                    state.status = "Bitstream loaded".to_owned();
                    state.status_error = false;
                }
                Err(error) => set_error(
                    &mut self.state.borrow_mut(),
                    format!("Invalid bitstream: {error}"),
                ),
            }
        }

        egui::TopBottomPanel::top("top_panel").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading("NORbert Web Interface");
                ui.separator();
                ui.selectable_value(&mut self.panel, Panel::Device, "Device");
                ui.selectable_value(&mut self.panel, Panel::Bitstream, "Bitstream");
                ui.selectable_value(&mut self.panel, Panel::Activity, "Activity");
                ui.selectable_value(&mut self.panel, Panel::Toctou, "TOCTOU");
                ui.selectable_value(&mut self.panel, Panel::Wiring, "Wiring");
            });
        });
        set_wiring_visible(self.panel == Panel::Wiring);
        egui::TopBottomPanel::bottom("bottom_panel").show(ctx, |ui| {
            let state = self.state.borrow();
            let color = if state.status_error {
                Color32::RED
            } else {
                Color32::GREEN
            };
            ui.label(egui::RichText::new(&state.status).color(color));
        });
        egui::CentralPanel::default().show(ctx, |ui| match self.panel {
            Panel::Device => self.device_panel(ui, ctx),
            Panel::Bitstream => self.bitstream_panel(ui, ctx),
            Panel::Activity => self.activity_panel(ui, ctx),
            Panel::Toctou => self.toctou_panel(ui, ctx),
            Panel::Wiring => {}
        });
        if self.state.borrow().busy
            || matches!(self.state.borrow().connection, ConnectionState::Connecting)
        {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }
    }
}

fn set_wiring_visible(visible: bool) {
    let Some(body) = web_sys::window()
        .and_then(|window| window.document())
        .and_then(|document| document.body())
    else {
        return;
    };

    let classes = body.class_list();
    let _ = if visible {
        classes.add_1("wiring-open")
    } else {
        classes.remove_1("wiring-open")
    };
}

fn decode_log_packets(state: &mut SharedState, data: &[u8]) {
    let text = state.activity.feed(data);
    state.log_output.push_str(&text);
    const MAX_LOG: usize = 2 * 1024 * 1024;
    if state.log_output.len() > MAX_LOG {
        let excess = state.log_output.len() - MAX_LOG;
        let boundary = state.log_output[excess..]
            .find('\n')
            .map_or(excess, |offset| excess + offset + 1);
        state.log_output.drain(..boundary);
    }
}

fn clear_connection_state(state: &mut SharedState) {
    state.device = None;
    state.version = None;
    state.running = None;
    state.emulation_control = false;
    state.activity_log = false;
    state.prefetch_diagnostics = false;
    state.hold_enabled = None;
    state.prefetch_faults = None;
    state.configured_chip = None;
    state.connected_ws_url = None;
    state.connection = ConnectionState::Disconnected;
}

fn restore_device(state: &mut SharedState, device: Option<WebFlashDevice>) {
    match device {
        Some(device) if device.is_connected() => {
            state.device = Some(device);
        }
        _ => {
            clear_connection_state(state);
        }
    }
}

fn set_error(state: &mut SharedState, message: String) {
    state.status = message;
    state.status_error = true;
}

fn js_error(error: wasm_bindgen::JsValue) -> String {
    error.as_string().unwrap_or_else(|| format!("{error:?}"))
}

fn parse_number(value: &str) -> Option<u32> {
    let value = value.trim();
    value
        .strip_prefix("0x")
        .or_else(|| value.strip_prefix("0X"))
        .map_or_else(
            || value.parse().ok(),
            |hex| u32::from_str_radix(hex, 16).ok(),
        )
}

fn hex_dump(data: &[u8], base: u32) -> String {
    data.chunks(16)
        .enumerate()
        .map(|(line, chunk)| {
            let hex = chunk
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect::<Vec<_>>()
                .join(" ");
            let ascii: String = chunk
                .iter()
                .map(|byte| {
                    if (32..=126).contains(byte) {
                        char::from(*byte)
                    } else {
                        '.'
                    }
                })
                .collect();
            format!("{:08x}: {:47} |{}|", base + (line * 16) as u32, hex, ascii)
        })
        .collect::<Vec<_>>()
        .join("\n")
}

fn save_file(data: &[u8], filename: &str) {
    let bytes = Uint8Array::from(data);
    let parts = Array::new();
    parts.push(&bytes.buffer());
    let options = BlobPropertyBag::new();
    options.set_type("application/octet-stream");
    let blob = Blob::new_with_u8_array_sequence_and_options(&parts, &options).unwrap();
    let url = Url::create_object_url_with_blob(&blob).unwrap();
    let document = web_sys::window().unwrap().document().unwrap();
    let link: HtmlAnchorElement = document.create_element("a").unwrap().dyn_into().unwrap();
    link.set_href(&url);
    link.set_download(filename);
    let body = document.body().unwrap();
    body.append_child(&link).unwrap();
    link.click();
    body.remove_child(&link).unwrap();
    spawn_local(async move {
        TimeoutFuture::new(1_000).await;
        let _ = Url::revoke_object_url(&url);
    });
}

async fn sd_http_post(url: &str, body: Option<&[u8]>) -> Result<String, String> {
    let window = web_sys::window().ok_or_else(|| "missing browser window".to_owned())?;
    let opts = RequestInit::new();
    opts.set_method("POST");
    if let Some(bytes) = body {
        let arr = Uint8Array::from(bytes);
        opts.set_body(&arr.into());
    }
    let req = Request::new_with_str_and_init(url, &opts)
        .map_err(|e| format!("failed to build SD request: {e:?}"))?;
    let resp_val = JsFuture::from(window.fetch_with_request(&req))
        .await
        .map_err(|e| format!("SD request failed: {e:?}"))?;
    let resp: Response = resp_val
        .dyn_into()
        .map_err(|_| "invalid HTTP response".to_owned())?;
    let text = JsFuture::from(
        resp.text()
            .map_err(|e| format!("failed to read response text: {e:?}"))?,
    )
    .await
    .map_err(|e| format!("failed to await response text: {e:?}"))?
    .as_string()
    .unwrap_or_default();
    if resp.ok() {
        Ok(format!("SD operation OK: {text}"))
    } else {
        Err(format!(
            "SD operation failed (HTTP {}): {text}",
            resp.status()
        ))
    }
}

fn main() {
    console_error_panic_hook::set_once();
    tracing_wasm::set_as_global_default();
    let options = eframe::WebOptions::default();
    spawn_local(async move {
        let canvas = web_sys::window()
            .unwrap()
            .document()
            .unwrap()
            .get_element_by_id("norbert_canvas")
            .unwrap()
            .dyn_into::<HtmlCanvasElement>()
            .unwrap();
        eframe::WebRunner::new()
            .start(
                canvas,
                options,
                Box::new(|cc| Ok(Box::new(NorbertWebApp::new(cc)))),
            )
            .await
            .expect("failed to start NORbert web UI");
    });
}
