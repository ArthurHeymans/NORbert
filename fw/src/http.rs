use core::fmt::{self, Write};
use core::ptr::{read_volatile, write_volatile};
use norbert_sd_config::{SD_CFG_MAGIC, SD_CFG_SIZE, SD_CFG_VERSION, SdDefaultsConfig};
use smoltcp::socket::tcp::{self, State as TcpState};
use zerocopy::FromBytes;

use crate::sd::{self, SdRuntimeStatus};

pub const HTTP_PORT: u16 = 80;
pub const NUM_HTTP_SOCKETS: usize = 4;

/// XIP CPU address of the static Web UI bundle (physical flash 0x400000).
const BUNDLE_BASE: usize = 0x0020_0000;
const BUNDLE_MAX_SIZE: usize = 4 * 1024 * 1024;
const BUNDLE_ENTRY_SIZE: usize = 96;

/// Direct CPU byte-IO & non-destructive status registers in eth_p9_bridge (glue Port 0).
const P9_CPU_IO: *mut u32 = 0x2000_030C as *mut u32;
const P9_CPU_STAT: *const u32 = 0x2000_0310 as *const u32;

const HTTP_IDLE_TIMEOUT_MS: i64 = 15_000;
const HTTP_SEND_TIMEOUT_MS: i64 = 60_000;

const FALLBACK_HTML: &[u8] = b"<!DOCTYPE html><html><head><meta charset=utf-8><title>NORbert 20K</title></head>\
<body style='font-family:monospace;background:#0d1117;color:#e6edf3;padding:24px'>\
<h2>NORbert 20K</h2><p>Web UI bundle not flashed at 0x400000 (run <code>make webui-flash-20k</code>).</p>\
<p>WebSocket Protocol 9 endpoint is active at <code>/ws</code>; telemetry at <a href='/api/sys' style='color:#58a6ff'>/api/sys</a>.</p>\
</body></html>";

pub struct SysSnapshot {
    pub uptime_s: u32,
    pub clk_hz: u32,
    pub ip: [u8; 4],
    pub mac: [u8; 6],
    pub dhcp_bound: bool,
    pub link_up: bool,
    pub ddr_stat: u32,
    pub rx_frames: u32,
    pub tx_frames: u32,
    pub crc_err: u32,
    pub rx_drops: u32,
    pub http_reqs: u32,
    pub p9_ok: u32,
    pub p9_err: u32,
    pub p9_replay: u32,
    pub icache_hits: u32,
    pub icache_misses: u32,
    pub icache_hit_pct: u32,
    pub led: u32,
}

struct BufWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> BufWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn len(&self) -> usize {
        self.pos
    }
}

impl Write for BufWriter<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let b = s.as_bytes();
        let n = b.len().min(self.buf.len().saturating_sub(self.pos));
        self.buf[self.pos..self.pos + n].copy_from_slice(&b[..n]);
        self.pos += n;
        Ok(())
    }
}

#[derive(Copy, Clone)]
pub struct FastXipArm {
    pub slot_idx: usize,
    pub peer_ip: [u8; 4],
    pub peer_port: u16,
    pub xip_base: usize,
    pub xip_len: usize,
    pub hdr_len: usize,
}

#[derive(Copy, Clone)]
enum SlotMode {
    ReadingHttp,
    ReadingBody,
    SendingHttp,
    FastXipPending,
    WebSocket,
}

/// Shared staging buffer for `/api/sys` JSON responses so headers + JSON never
/// exceed the 512-byte per-slot `HttpSlot::buf` (and keeps the JSON off stack).
/// Sized to 600 B so even 10-digit counters + 31-char chip/image names never truncate.
static mut API_SYS_BUF: [u8; 600] = [0u8; 600];

#[derive(Copy, Clone)]
enum BodySrc {
    Static(&'static [u8]),
    Xip { base: usize, len: usize },
    SdConfig,
    ApiSys { len: usize },
}

#[derive(Copy, Clone)]
struct WsRxFrame {
    in_payload: bool,
    opcode: u8,
    msg_is_binary: bool,
    masked: bool,
    mask: [u8; 4],
    remaining: usize,
    pos: usize,
    hdr_buf: [u8; 14],
    hdr_len: usize,
    ping_buf: [u8; 125],
    ping_len: u8,
}

impl WsRxFrame {
    const fn new() -> Self {
        Self {
            in_payload: false,
            opcode: 0,
            msg_is_binary: true,
            masked: false,
            mask: [0; 4],
            remaining: 0,
            pos: 0,
            hdr_buf: [0; 14],
            hdr_len: 0,
            ping_buf: [0; 125],
            ping_len: 0,
        }
    }
}

/// Read bytes from XIP SPI flash using 32-bit aligned word loads (`lw`),
/// reducing uncached/cached bus transactions by 4x compared to byte loads.
#[inline(never)]
fn copy_from_xip(src_addr: usize, dst: &mut [u8]) {
    let mut off = 0usize;
    let n = dst.len();
    let mut addr = src_addr;

    // Leading unaligned bytes
    let mis = addr & 3;
    if mis != 0 && off < n {
        let word = unsafe { core::ptr::read((addr & !3) as *const u32) };
        let bytes = word.to_le_bytes();
        let take = (4 - mis).min(n - off);
        dst[off..off + take].copy_from_slice(&bytes[mis..mis + take]);
        off += take;
        addr += take;
    }

    // Main 32-bit word-aligned bulk loop
    while off + 4 <= n {
        let word = unsafe { core::ptr::read(addr as *const u32) };
        let bytes = word.to_le_bytes();
        dst[off] = bytes[0];
        dst[off + 1] = bytes[1];
        dst[off + 2] = bytes[2];
        dst[off + 3] = bytes[3];
        off += 4;
        addr += 4;
    }

    // Trailing bytes
    if off < n {
        let word = unsafe { core::ptr::read(addr as *const u32) };
        let bytes = word.to_le_bytes();
        let take = n - off;
        dst[off..off + take].copy_from_slice(&bytes[..take]);
    }
}

/// Single shared WebSocket RX state (at most one active `/ws` owner at a time).
static mut WS_RX: WsRxFrame = WsRxFrame::new();

pub struct HttpSlot {
    mode: SlotMode,
    /// Shared scratch buffer (256 B per slot; 512 B POST bodies use `sd::post_body_buf_mut()`):
    /// - ReadingHttp: line buffer (`buf[0..96]`)
    /// - SendingHttp: HTTP response headers (+ small inline JSON)
    /// - WebSocket:   101 response header first, then outgoing WS TX frame
    buf: [u8; 256],
    line_len: u8,
    line_overflow: bool,
    got_req_line: bool,
    method: u8, // 0 = other, 1 = GET, 2 = HEAD, 3 = POST
    content_len: u16,
    bad_content_len: bool,
    body_rx_got: u16,
    path_buf: [u8; 64],
    path_len: u8,
    ws_key: [u8; 32],
    ws_key_len: u8,
    ws_upgrade: bool,
    host_buf: [u8; 40],
    host_len: u8,
    origin_buf: [u8; 48],
    origin_len: u8,
    origin_seen: bool,
    activity_ms: i64,
    hdr_len: usize,
    hdr_sent: usize,
    body: BodySrc,
    body_sent: usize,
    ws_tx_len: usize,
    ws_tx_sent: usize,
    ws_closing: bool,
}

impl HttpSlot {
    pub const fn new() -> Self {
        Self {
            mode: SlotMode::ReadingHttp,
            buf: [0; 256],
            line_len: 0,
            line_overflow: false,
            got_req_line: false,
            method: 0,
            content_len: 0,
            bad_content_len: false,
            body_rx_got: 0,
            path_buf: [0; 64],
            path_len: 0,
            ws_key: [0; 32],
            ws_key_len: 0,
            ws_upgrade: false,
            host_buf: [0; 40],
            host_len: 0,
            origin_buf: [0; 48],
            origin_len: 0,
            origin_seen: false,
            activity_ms: 0,
            hdr_len: 0,
            hdr_sent: 0,
            body: BodySrc::Static(b""),
            body_sent: 0,
            ws_tx_len: 0,
            ws_tx_sent: 0,
            ws_closing: false,
        }
    }

    pub fn reset(&mut self) {
        self.mode = SlotMode::ReadingHttp;
        self.line_len = 0;
        self.line_overflow = false;
        self.got_req_line = false;
        self.method = 0;
        self.content_len = 0;
        self.bad_content_len = false;
        self.body_rx_got = 0;
        self.path_len = 0;
        self.ws_key_len = 0;
        self.ws_upgrade = false;
        self.host_len = 0;
        self.origin_len = 0;
        self.origin_seen = false;
        self.activity_ms = 0;
        self.hdr_len = 0;
        self.hdr_sent = 0;
        self.body = BodySrc::Static(b"");
        self.body_sent = 0;
        self.ws_tx_len = 0;
        self.ws_tx_sent = 0;
        self.ws_closing = false;
    }

    pub fn is_fast_xip_pending(&self) -> bool {
        matches!(self.mode, SlotMode::FastXipPending)
    }

    pub fn is_sending_api_sys(&self) -> bool {
        matches!(self.mode, SlotMode::SendingHttp) && matches!(self.body, BodySrc::ApiSys { .. })
    }

    pub fn is_sending_sd_cfg(&self) -> bool {
        matches!(self.mode, SlotMode::ReadingBody)
            || (matches!(self.mode, SlotMode::SendingHttp) && matches!(self.body, BodySrc::SdConfig))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn poll<S>(
        &mut self,
        slot_idx: usize,
        sock: &mut tcp::Socket,
        now_ms: i64,
        fast_arm_busy: bool,
        api_sys_busy: bool,
        sd_cfg_busy: bool,
        ws_owner: &mut Option<usize>,
        http_reqs: &mut u32,
        sd_status: &mut SdRuntimeStatus,
        mut get_sys: S,
    ) -> Option<FastXipArm>
    where
        S: FnMut(u32) -> SysSnapshot,
    {
        if !sock.is_open() {
            if *ws_owner == Some(slot_idx) {
                *ws_owner = None;
                // Disable CPU reply capture and flush FIFO when WebSocket owner disconnects
                unsafe { write_volatile(P9_CPU_IO, 0x300) };
            }
            sock.set_keep_alive(None);
            self.reset();
            let _ = sock.listen(HTTP_PORT);
            return None;
        }

        // Enforce idle timeout on ReadingHttp, ReadingBody, SendingHttp, and FastXipPending
        // so stalled clients or slow-loris POSTs cannot pin slots indefinitely.
        if matches!(
            self.mode,
            SlotMode::ReadingHttp | SlotMode::ReadingBody | SlotMode::SendingHttp | SlotMode::FastXipPending
        ) && sock.state() != TcpState::Listen
        {
            if self.activity_ms == 0 {
                self.activity_ms = now_ms.max(1);
            } else {
                let limit = if matches!(self.mode, SlotMode::SendingHttp) {
                    HTTP_SEND_TIMEOUT_MS
                } else {
                    HTTP_IDLE_TIMEOUT_MS
                };
                if now_ms.saturating_sub(self.activity_ms) > limit {
                    sock.abort();
                    self.reset();
                    return None;
                }
            }
        }

        match self.mode {
            SlotMode::ReadingHttp => {
                // Drain any buffered HTTP request bytes BEFORE checking CloseWait (half-close safe!)
                while sock.can_recv() && matches!(self.mode, SlotMode::ReadingHttp) {
                    let mut rx_tmp = [0u8; 128];
                    let n = match sock.recv_slice(&mut rx_tmp) {
                        Ok(n) if n > 0 => n,
                        _ => break,
                    };
                    self.activity_ms = now_ms.max(1);
                    let mut idx = 0usize;
                    while idx < n {
                        let b = rx_tmp[idx];
                        idx += 1;
                        if b == b'\r' {
                            continue;
                        }
                        if b == b'\n' {
                            if !self.got_req_line {
                                self.parse_request_line();
                                self.got_req_line = true;
                            } else if self.line_len == 0 {
                                // Empty line terminates HTTP headers
                                *http_reqs = http_reqs.wrapping_add(1);
                                if self.bad_content_len {
                                    self.prep_http(
                                        "400 Bad Request",
                                        "text/plain",
                                        false,
                                        false,
                                        false,
                                        BodySrc::Static(b"Bad Content-Length\n"),
                                    );
                                } else if self.method == 3 && self.content_len > 0 {
                                    if (self.content_len as usize) > SD_CFG_SIZE {
                                        self.prep_http(
                                            "413 Payload Too Large",
                                            "text/plain",
                                            false,
                                            false,
                                            false,
                                            BodySrc::Static(b"Body too large\n"),
                                        );
                                    } else if sd_cfg_busy {
                                        self.prep_http(
                                            "503 Service Unavailable",
                                            "text/plain",
                                            false,
                                            false,
                                            false,
                                            BodySrc::Static(b"Busy\n"),
                                        );
                                    } else {
                                        self.body_rx_got = 0;
                                        self.mode = SlotMode::ReadingBody;
                                        let rem = n - idx;
                                        if rem > 0 {
                                            let take = rem.min(self.content_len as usize);
                                            sd::post_body_buf_mut()[..take]
                                                .copy_from_slice(&rx_tmp[idx..idx + take]);
                                            self.body_rx_got = take as u16;
                                        }
                                        if self.body_rx_got >= self.content_len {
                                            self.handle_http_request(
                                                slot_idx,
                                                ws_owner,
                                                *http_reqs,
                                                api_sys_busy,
                                                sd_cfg_busy,
                                                sd_status,
                                                &mut get_sys,
                                            );
                                        }
                                    }
                                } else {
                                    self.handle_http_request(
                                        slot_idx,
                                        ws_owner,
                                        *http_reqs,
                                        api_sys_busy,
                                        sd_cfg_busy,
                                        sd_status,
                                        &mut get_sys,
                                    );
                                }
                                break;
                            } else if !self.line_overflow {
                                self.parse_header_line();
                            } else {
                                // Fail closed if an Origin or Host header overflowed the 96-byte line buffer.
                                let prefix = &self.buf[..self.line_len as usize];
                                if (prefix.len() >= 7 && prefix[..7].eq_ignore_ascii_case(b"origin:"))
                                    || (prefix.len() >= 5 && prefix[..5].eq_ignore_ascii_case(b"host:"))
                                {
                                    self.origin_seen = true;
                                    self.origin_len = 0;
                                }
                            }
                            self.line_len = 0;
                            self.line_overflow = false;
                        } else if (self.line_len as usize) < 96 {
                            self.buf[self.line_len as usize] = b;
                            self.line_len += 1;
                        } else {
                            self.line_overflow = true;
                        }
                    }
                }
                if matches!(self.mode, SlotMode::ReadingBody) {
                    self.pump_body_rx(
                        slot_idx,
                        sock,
                        now_ms,
                        ws_owner,
                        *http_reqs,
                        api_sys_busy,
                        sd_cfg_busy,
                        sd_status,
                        &mut get_sys,
                    );
                }
                if matches!(self.mode, SlotMode::SendingHttp) {
                    return self.pump_http_tx(slot_idx, sock, fast_arm_busy);
                }
                if sock.state() == TcpState::CloseWait && matches!(self.mode, SlotMode::ReadingHttp) {
                    sock.close();
                    self.reset();
                }
            }

            SlotMode::ReadingBody => {
                self.pump_body_rx(
                    slot_idx,
                    sock,
                    now_ms,
                    ws_owner,
                    *http_reqs,
                    api_sys_busy,
                    sd_cfg_busy,
                    sd_status,
                    &mut get_sys,
                );
                if matches!(self.mode, SlotMode::SendingHttp) {
                    return self.pump_http_tx(slot_idx, sock, fast_arm_busy);
                }
                if sock.state() == TcpState::CloseWait && matches!(self.mode, SlotMode::ReadingBody) {
                    sock.close();
                    self.reset();
                }
            }

            SlotMode::SendingHttp => {
                return self.pump_http_tx(slot_idx, sock, fast_arm_busy);
            }

            SlotMode::FastXipPending => {
                if sock.state() == TcpState::CloseWait {
                    sock.close();
                    self.reset();
                }
            }

            SlotMode::WebSocket => {
                if sock.keep_alive().is_none() {
                    sock.set_keep_alive(Some(smoltcp::time::Duration::from_secs(10)));
                }
                if sock.state() == TcpState::CloseWait && !sock.can_recv() {
                    if *ws_owner == Some(slot_idx) {
                        *ws_owner = None;
                        unsafe { write_volatile(P9_CPU_IO, 0x300) };
                    }
                    sock.close();
                    self.reset();
                    return None;
                }
                self.pump_websocket(slot_idx, sock, ws_owner);
            }
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    fn pump_body_rx<S>(
        &mut self,
        slot_idx: usize,
        sock: &mut tcp::Socket,
        now_ms: i64,
        ws_owner: &mut Option<usize>,
        http_reqs: u32,
        api_sys_busy: bool,
        sd_cfg_busy: bool,
        sd_status: &mut SdRuntimeStatus,
        get_sys: &mut S,
    ) where
        S: FnMut(u32) -> SysSnapshot,
    {
        while sock.can_recv() && self.body_rx_got < self.content_len {
            let start = self.body_rx_got as usize;
            let end = self.content_len as usize;
            match sock.recv_slice(&mut sd::post_body_buf_mut()[start..end]) {
                Ok(n) if n > 0 => {
                    self.activity_ms = now_ms.max(1);
                    self.body_rx_got += n as u16;
                }
                _ => break,
            }
        }
        if self.body_rx_got >= self.content_len {
            self.handle_http_request(
                slot_idx,
                ws_owner,
                http_reqs,
                api_sys_busy,
                sd_cfg_busy,
                sd_status,
                get_sys,
            );
        }
    }

    fn parse_request_line(&mut self) {
        let line = &self.buf[..self.line_len as usize];
        let mut parts = line.split(|&b| b == b' ');
        let method = parts.next().unwrap_or(b"");
        let target = parts.next().unwrap_or(b"");
        self.method = if method == b"GET" {
            1
        } else if method == b"HEAD" {
            2
        } else if method == b"POST" {
            3
        } else {
            0
        };
        let path = match target.iter().position(|&b| b == b'?') {
            Some(q) => &target[..q],
            None => target,
        };
        let plen = path.len().min(self.path_buf.len());
        self.path_buf[..plen].copy_from_slice(&path[..plen]);
        self.path_len = plen as u8;
    }

    fn parse_header_line(&mut self) {
        let line = &self.buf[..self.line_len as usize];
        let Some(colon) = line.iter().position(|&b| b == b':') else {
            return;
        };
        let name = &line[..colon];
        let mut val = &line[colon + 1..];
        while !val.is_empty() && (val[0] == b' ' || val[0] == b'\t') {
            val = &val[1..];
        }
        while !val.is_empty() && (val[val.len() - 1] == b' ' || val[val.len() - 1] == b'\t') {
            val = &val[..val.len() - 1];
        }

        if name.eq_ignore_ascii_case(b"sec-websocket-key") {
            let klen = val.len().min(self.ws_key.len());
            self.ws_key[..klen].copy_from_slice(&val[..klen]);
            self.ws_key_len = klen as u8;
        } else if name.eq_ignore_ascii_case(b"upgrade") {
            if val.eq_ignore_ascii_case(b"websocket") {
                self.ws_upgrade = true;
            }
        } else if name.eq_ignore_ascii_case(b"host") {
            let hlen = val.len().min(self.host_buf.len());
            self.host_buf[..hlen].copy_from_slice(&val[..hlen]);
            self.host_len = hlen as u8;
        } else if name.eq_ignore_ascii_case(b"origin") {
            self.origin_seen = true;
            let olen = val.len().min(self.origin_buf.len());
            self.origin_buf[..olen].copy_from_slice(&val[..olen]);
            self.origin_len = olen as u8;
        } else if name.eq_ignore_ascii_case(b"content-length") {
            if val.is_empty() {
                self.bad_content_len = true;
            } else {
                let mut n: u16 = 0;
                for &b in val {
                    if b.is_ascii_digit() {
                        match n.checked_mul(10).and_then(|v| v.checked_add((b - b'0') as u16)) {
                            Some(v) => n = v,
                            None => {
                                self.bad_content_len = true;
                                break;
                            }
                        }
                    } else {
                        self.bad_content_len = true;
                        break;
                    }
                }
                self.content_len = n;
            }
        }
    }

    fn origin_matches_host(&self) -> bool {
        if !self.origin_seen {
            return true; // Non-browser CLI/test clients omit Origin
        }
        if self.host_len == 0 || self.origin_len == 0 {
            return false;
        }
        let origin = &self.origin_buf[..self.origin_len as usize];
        let rest = if origin.len() > 7 && origin[..7].eq_ignore_ascii_case(b"http://") {
            &origin[7..]
        } else if origin.len() > 8 && origin[..8].eq_ignore_ascii_case(b"https://") {
            &origin[8..]
        } else {
            return false;
        };
        let authority = match rest.iter().position(|&b| b == b'/') {
            Some(slash) => &rest[..slash],
            None => rest,
        };
        authority.eq_ignore_ascii_case(&self.host_buf[..self.host_len as usize])
    }

    fn prep_inline(&mut self, status: &str, ct: &str, body: &[u8], head_only: bool) {
        let mut w = BufWriter::new(&mut self.buf);
        let _ = write!(
            w,
            "HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
            status,
            ct,
            body.len()
        );
        let hlen = w.len();
        if !head_only {
            let copy = body.len().min(self.buf.len().saturating_sub(hlen));
            self.buf[hlen..hlen + copy].copy_from_slice(&body[..copy]);
            self.hdr_len = hlen + copy;
        } else {
            self.hdr_len = hlen;
        }
        self.hdr_sent = 0;
        self.body = BodySrc::Static(b"");
        self.body_sent = 0;
        self.mode = SlotMode::SendingHttp;
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_http_request<S>(
        &mut self,
        slot_idx: usize,
        ws_owner: &mut Option<usize>,
        http_reqs: u32,
        api_sys_busy: bool,
        sd_cfg_busy: bool,
        sd_status: &mut SdRuntimeStatus,
        get_sys: &mut S,
    ) where
        S: FnMut(u32) -> SysSnapshot,
    {
        let method = self.method;
        let path_len = self.path_len as usize;
        let mut path_copy = [0u8; 64];
        path_copy[..path_len].copy_from_slice(&self.path_buf[..path_len]);
        let path = &path_copy[..path_len];

        // 1. WebSocket upgrade on /ws (with Origin==Host CSWSH check and single-owner lock)
        if method == 1 && path == b"/ws" {
            if !self.origin_matches_host() {
                self.prep_http("403 Forbidden", "text/plain", false, false, false, BodySrc::Static(b"Origin mismatch\n"));
                return;
            }
            if let Some(owner) = *ws_owner {
                if owner != slot_idx {
                    self.prep_http("409 Conflict", "text/plain", false, false, false, BodySrc::Static(b"WebSocket busy\n"));
                    return;
                }
            }
            if self.ws_key_len > 0 && self.ws_upgrade {
                let accept = compute_ws_accept(&self.ws_key[..self.ws_key_len as usize]);
                let mut w = BufWriter::new(&mut self.buf);
                let _ = write!(
                    w,
                    "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
                    core::str::from_utf8(&accept).unwrap_or("")
                );
                self.hdr_len = w.len();
                self.hdr_sent = 0;
                unsafe {
                    *core::ptr::addr_of_mut!(WS_RX) = WsRxFrame::new();
                }
                self.ws_tx_len = 0;
                self.ws_tx_sent = 0;
                self.ws_closing = false;
                *ws_owner = Some(slot_idx);
                // Flush FIFO, abort stale Port 0 command, and enable CPU reply capture (bit 10)
                unsafe { write_volatile(P9_CPU_IO, 0x700) };
                self.mode = SlotMode::WebSocket;
                return;
            }
            self.prep_http("400 Bad Request", "text/plain", false, false, false, BodySrc::Static(b"Invalid WebSocket upgrade\n"));
            return;
        }

        // 2. SoC telemetry JSON (includes SD defaults status)
        if (method == 1 || method == 2) && path == b"/api/sys" {
            if api_sys_busy {
                self.prep_http("503 Service Unavailable", "text/plain", false, false, method == 2, BodySrc::Static(b"Busy\n"));
                return;
            }
            self.handle_api_sys(method == 2, http_reqs, sd_status, get_sys);
            return;
        }

        // 2b. SD card defaults API (cold #[inline(never)] helpers to keep handle_http_request stack tiny)
        if (method == 1 || method == 2) && path == b"/api/sd/config" {
            if sd_cfg_busy {
                self.prep_http("503 Service Unavailable", "text/plain", false, false, method == 2, BodySrc::Static(b"Busy\n"));
                return;
            }
            self.handle_sd_config(method == 2);
            return;
        }

        if method == 3 && path == b"/api/sd/load" {
            if !self.origin_matches_host() {
                self.prep_http("403 Forbidden", "text/plain", false, false, false, BodySrc::Static(b"Origin mismatch\n"));
                return;
            }
            if sd_cfg_busy {
                self.prep_http("503 Service Unavailable", "text/plain", false, false, false, BodySrc::Static(b"Busy\n"));
                return;
            }
            self.handle_sd_load(sd_status, ws_owner.is_some());
            return;
        }

        if method == 3 && path == b"/api/sd/save" {
            if !self.origin_matches_host() {
                self.prep_http("403 Forbidden", "text/plain", false, false, false, BodySrc::Static(b"Origin mismatch\n"));
                return;
            }
            if sd_cfg_busy {
                self.prep_http("503 Service Unavailable", "text/plain", false, false, false, BodySrc::Static(b"Busy\n"));
                return;
            }
            self.handle_sd_save(sd_status, ws_owner.is_some());
            return;
        }

        // 3. Static asset from XIP NRBW bundle (0x0020_0000 -> flash 0x400000)
        if method == 1 || method == 2 {
            let head_only = method == 2;
            let lookup = if path == b"/" { b"/index.html" } else { path };
            if let Some(entry) = find_bundle_entry(lookup) {
                let ct = core::str::from_utf8(trim_nul(&entry.content_type)).unwrap_or("application/octet-stream");
                self.prep_http(
                    "200 OK",
                    ct,
                    entry.encoding == 1,
                    entry.cache_immutable != 0,
                    head_only,
                    BodySrc::Xip {
                        base: BUNDLE_BASE + entry.offset as usize,
                        len: entry.len as usize,
                    },
                );
                return;
            }
            if path == b"/" || path == b"/index.html" {
                self.prep_http("200 OK", "text/html; charset=utf-8", false, false, head_only, BodySrc::Static(FALLBACK_HTML));
                return;
            }
            if path == b"/favicon.ico" {
                self.prep_http("204 No Content", "image/x-icon", false, true, head_only, BodySrc::Static(b""));
                return;
            }
        }

        self.prep_http("404 Not Found", "text/plain", false, false, method == 2, BodySrc::Static(b"Not Found\n"));
    }

    #[inline(never)]
    fn handle_api_sys<S>(
        &mut self,
        head_only: bool,
        http_reqs: u32,
        sd_status: &mut SdRuntimeStatus,
        get_sys: &mut S,
    ) where
        S: FnMut(u32) -> SysSnapshot,
    {
        let st = get_sys(http_reqs);
        sd_status.card_present = sd::card_present();
        let jlen = {
            // Single-threaded bare-metal firmware: no concurrent access to API_SYS_BUF.
            let buf = unsafe { &mut *core::ptr::addr_of_mut!(API_SYS_BUF) };
            let mut w = BufWriter::new(buf);
            let _ = write!(
                w,
                "{{\"uptime_s\":{},\"clk_hz\":{},\"ip\":\"{}.{}.{}.{}\",\"mac\":\"{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}\",\"dhcp\":{},\"link_up\":{},\"ddr_stat\":{},\"rx_frames\":{},\"tx_frames\":{},\"crc_err\":{},\"rx_drops\":{},\"http_reqs\":{},\"p9_ok\":{},\"p9_err\":{},\"p9_replay\":{},\"icache_hits\":{},\"icache_misses\":{},\"icache_hit_pct\":{},\"led\":{},\"sd_present\":{},\"sd_loaded\":{},\"sd_bytes\":{},\"sd_chip\":\"{}\",\"sd_image\":\"{}\",\"sd_err\":\"{}\"}}",
                st.uptime_s, st.clk_hz,
                st.ip[0], st.ip[1], st.ip[2], st.ip[3],
                st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
                st.dhcp_bound, st.link_up, st.ddr_stat,
                st.rx_frames, st.tx_frames, st.crc_err, st.rx_drops,
                st.http_reqs, st.p9_ok, st.p9_err, st.p9_replay,
                st.icache_hits, st.icache_misses, st.icache_hit_pct, st.led,
                sd_status.card_present,
                sd_status.loaded,
                sd_status.image_bytes_loaded,
                sd_status.active_cfg.chip_name_str(),
                sd_status.active_cfg.image_filename_str(),
                sd_status.last_error
            );
            w.len()
        };
        self.prep_http(
            "200 OK",
            "application/json",
            false,
            false,
            head_only,
            BodySrc::ApiSys { len: jlen },
        );
    }

    #[inline(never)]
    fn handle_sd_config(&mut self, head_only: bool) {
        match sd::read_sd_config_raw() {
            Ok(()) => {
                self.prep_http(
                    "200 OK",
                    "application/octet-stream",
                    false,
                    false,
                    head_only,
                    BodySrc::SdConfig,
                );
            }
            Err(msg) => {
                let mut json_tmp = [0u8; 96];
                let jlen = {
                    let mut w = BufWriter::new(&mut json_tmp);
                    let _ = write!(w, "{{\"ok\":false,\"error\":\"{}\"}}", msg);
                    w.len()
                };
                self.prep_inline("404 Not Found", "application/json", &json_tmp[..jlen], head_only);
            }
        }
    }

    #[inline(never)]
    fn handle_sd_load(&mut self, sd_status: &mut SdRuntimeStatus, ws_active: bool) {
        let mut json_tmp = [0u8; 128];
        let (status_line, jlen) = match sd::apply_sd_defaults(sd_status, ws_active) {
            Ok(bytes) => {
                let mut w = BufWriter::new(&mut json_tmp);
                let _ = write!(w, "{{\"ok\":true,\"bytes\":{}}}", bytes);
                ("200 OK", w.len())
            }
            Err(msg) => {
                let mut w = BufWriter::new(&mut json_tmp);
                let _ = write!(w, "{{\"ok\":false,\"error\":\"{}\"}}", msg);
                ("500 Internal Server Error", w.len())
            }
        };
        self.prep_inline(status_line, "application/json", &json_tmp[..jlen], false);
    }

    #[inline(never)]
    fn handle_sd_save(&mut self, sd_status: &mut SdRuntimeStatus, ws_active: bool) {
        let body_len = self.body_rx_got as usize;
        let save_res = if body_len == 0 {
            sd::save_sd_defaults(None, sd_status, ws_active)
        } else if body_len == SD_CFG_SIZE {
            // Validate header in static post_body_buf before copying into SD_WORK_CFG (no aliased borrow)
            {
                let parsed = match SdDefaultsConfig::ref_from_bytes(&sd::post_body_buf_mut()[..SD_CFG_SIZE]) {
                    Ok(p) => p,
                    Err(_) => {
                        self.prep_inline(
                            "400 Bad Request",
                            "application/json",
                            b"{\"ok\":false,\"error\":\"bad config size\"}",
                            false,
                        );
                        return;
                    }
                };
                if parsed.magic != SD_CFG_MAGIC || parsed.version.get() != SD_CFG_VERSION {
                    self.prep_inline(
                        "400 Bad Request",
                        "application/json",
                        b"{\"ok\":false,\"error\":\"invalid config\"}",
                        false,
                    );
                    return;
                }
                if parsed.crc32.get() != 0 && parsed.validate().is_err() {
                    self.prep_inline(
                        "400 Bad Request",
                        "application/json",
                        b"{\"ok\":false,\"error\":\"invalid config\"}",
                        false,
                    );
                    return;
                }
            }
            sd::save_sd_from_post_buf(sd_status, ws_active)
        } else {
            self.prep_inline(
                "400 Bad Request",
                "application/json",
                b"{\"ok\":false,\"error\":\"expected 0 or 512 bytes\"}",
                false,
            );
            return;
        };

        let mut json_tmp = [0u8; 128];
        let (status_line, jlen) = match save_res {
            Ok(bytes) => {
                let mut w = BufWriter::new(&mut json_tmp);
                let _ = write!(w, "{{\"ok\":true,\"bytes\":{}}}", bytes);
                ("200 OK", w.len())
            }
            Err(msg) => {
                let mut w = BufWriter::new(&mut json_tmp);
                let _ = write!(w, "{{\"ok\":false,\"error\":\"{}\"}}", msg);
                ("500 Internal Server Error", w.len())
            }
        };
        self.prep_inline(status_line, "application/json", &json_tmp[..jlen], false);
    }

    fn prep_http(&mut self, status: &str, ct: &str, gzip: bool, immutable: bool, head_only: bool, body: BodySrc) {
        let len = match body {
            BodySrc::Static(s) => s.len(),
            BodySrc::Xip { len, .. } => len,
            BodySrc::SdConfig => SD_CFG_SIZE,
            BodySrc::ApiSys { len } => len,
        };
        let mut w = BufWriter::new(&mut self.buf);
        let _ = write!(
            w,
            "HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\n",
            status, ct, len
        );
        if gzip {
            let _ = write!(w, "Content-Encoding: gzip\r\n");
        }
        if immutable {
            let _ = write!(w, "Cache-Control: public, max-age=31536000, immutable\r\n");
        } else {
            let _ = write!(w, "Cache-Control: no-cache\r\n");
        }
        let _ = write!(w, "Connection: close\r\n\r\n");
        self.hdr_len = w.len();
        self.hdr_sent = 0;
        self.body = if head_only { BodySrc::Static(b"") } else { body };
        self.body_sent = 0;
        self.mode = SlotMode::SendingHttp;
    }

    fn pump_http_tx(
        &mut self,
        slot_idx: usize,
        sock: &mut tcp::Socket,
        fast_arm_busy: bool,
    ) -> Option<FastXipArm> {
        if !sock.can_send() {
            return None;
        }
        // If another slot is already using the `.text.hot` fast XIP TCP streamer,
        // wait before sending our HTTP 200 header so this large asset also gets
        // the fast streamer instead of falling back to slow smoltcp TX.
        if fast_arm_busy && matches!(self.body, BodySrc::Xip { len, .. } if len > 4096) {
            return None;
        }
        if self.hdr_sent < self.hdr_len {
            if let Ok(n) = sock.send_slice(&self.buf[self.hdr_sent..self.hdr_len]) {
                self.hdr_sent += n;
            }
            if self.hdr_sent < self.hdr_len {
                return None;
            }
        }

        // Large XIP static assets (> 4 KiB, e.g. .js / _bg.wasm) hand off to the
        // `.text.hot` zero-copy TCP streamer when no other handoff is already armed.
        if !fast_arm_busy {
            if let BodySrc::Xip { base, len } = self.body {
                if len > 4096 {
                    if let Some(ep) = sock.remote_endpoint() {
                        let smoltcp::wire::IpAddress::Ipv4(v4) = ep.addr;
                        self.mode = SlotMode::FastXipPending;
                        return Some(FastXipArm {
                            slot_idx,
                            peer_ip: v4.octets(),
                            peer_port: ep.port,
                            xip_base: base,
                            xip_len: len,
                            hdr_len: self.hdr_len,
                        });
                    }
                }
            }
        }

        let total = match self.body {
            BodySrc::Static(s) => s.len(),
            BodySrc::Xip { len, .. } => len,
            BodySrc::SdConfig => SD_CFG_SIZE,
            BodySrc::ApiSys { len } => len,
        };

        if self.body_sent < total && sock.can_send() {
            match self.body {
                BodySrc::Static(s) => {
                    if let Ok(n) = sock.send_slice(&s[self.body_sent..]) {
                        self.body_sent += n;
                    }
                }
                BodySrc::Xip { base, len } => {
                    let rem = len - self.body_sent;
                    let src = base + self.body_sent;
                    if let Ok(sent) = sock.send(|dst| {
                        let n = dst.len().min(rem);
                        copy_from_xip(src, &mut dst[..n]);
                        (n, n)
                    }) {
                        self.body_sent += sent;
                    }
                }
                BodySrc::SdConfig => {
                    let bytes = sd::staged_config_bytes();
                    if let Ok(n) = sock.send_slice(&bytes[self.body_sent..]) {
                        self.body_sent += n;
                    }
                }
                BodySrc::ApiSys { len } => {
                    let buf = unsafe { &*core::ptr::addr_of!(API_SYS_BUF) };
                    if let Ok(n) = sock.send_slice(&buf[self.body_sent..len]) {
                        self.body_sent += n;
                    }
                }
            }
        }

        if self.body_sent >= total {
            sock.close();
            self.reset();
        }
        None
    }

    fn close_websocket(&mut self, slot_idx: usize, sock: &mut tcp::Socket, ws_owner: &mut Option<usize>) {
        if *ws_owner == Some(slot_idx) {
            *ws_owner = None;
            unsafe { write_volatile(P9_CPU_IO, 0x300) };
        }
        sock.close();
        self.reset();
    }

    fn pump_websocket(&mut self, slot_idx: usize, sock: &mut tcp::Socket, ws_owner: &mut Option<usize>) {
        // 1. Finish sending 101 Switching Protocols response header first
        if self.hdr_sent < self.hdr_len {
            if sock.can_send() {
                if let Ok(n) = sock.send_slice(&self.buf[self.hdr_sent..self.hdr_len]) {
                    self.hdr_sent += n;
                }
            }
            return;
        }

        // 2. Drain any pending WS TX frame bytes
        if self.ws_tx_sent < self.ws_tx_len {
            if sock.can_send() {
                if let Ok(n) = sock.send_slice(&self.buf[self.ws_tx_sent..self.ws_tx_len]) {
                    self.ws_tx_sent += n;
                }
            }
            if self.ws_tx_sent < self.ws_tx_len {
                return;
            }
        }

        if self.ws_closing {
            self.close_websocket(slot_idx, sock, ws_owner);
            return;
        }

        // 3. Receive client WS frames (RFC 6455: masked required, 64-bit len bounded, Ping->Pong, Close->Close)
        if sock.can_recv() {
            let ws = unsafe { &mut *core::ptr::addr_of_mut!(WS_RX) };
            let mut rx_tmp = [0u8; 128];
            if let Ok(n) = sock.recv_slice(&mut rx_tmp) {
                let mut i = 0;
                while i < n {
                    if !ws.in_payload {
                        if ws.hdr_len < ws.hdr_buf.len() {
                            ws.hdr_buf[ws.hdr_len] = rx_tmp[i];
                            ws.hdr_len += 1;
                            i += 1;
                        }
                        if ws.hdr_len >= 2 {
                            let b0 = ws.hdr_buf[0];
                            let b1 = ws.hdr_buf[1];
                            let masked = (b1 & 0x80) != 0;
                            if !masked || (b0 & 0x70) != 0 {
                                // RFC 6455: client frames must be masked and RSV1-3 must be 0
                                self.buf[0] = 0x88;
                                self.buf[1] = 0x02;
                                self.buf[2] = 0x03; // 1002 protocol error
                                self.buf[3] = 0xEA;
                                self.ws_tx_sent = 0;
                                self.ws_tx_len = 4;
                                self.ws_closing = true;
                                return;
                            }
                            let len7 = (b1 & 0x7F) as usize;
                            let need = 2
                                + if len7 == 126 { 2 } else if len7 == 127 { 8 } else { 0 }
                                + 4;
                            if ws.hdr_len >= need {
                                let plen_u64: u64 = if len7 < 126 {
                                    len7 as u64
                                } else if len7 == 126 {
                                    u16::from_be_bytes([ws.hdr_buf[2], ws.hdr_buf[3]]) as u64
                                } else {
                                    u64::from_be_bytes([
                                        ws.hdr_buf[2], ws.hdr_buf[3],
                                        ws.hdr_buf[4], ws.hdr_buf[5],
                                        ws.hdr_buf[6], ws.hdr_buf[7],
                                        ws.hdr_buf[8], ws.hdr_buf[9],
                                    ])
                                };
                                if plen_u64 > 65536 {
                                    self.buf[0] = 0x88;
                                    self.buf[1] = 0x02;
                                    self.buf[2] = 0x03; // 1009 message too big
                                    self.buf[3] = 0xF1;
                                    self.ws_tx_sent = 0;
                                    self.ws_tx_len = 4;
                                    self.ws_closing = true;
                                    return;
                                }
                                let plen = plen_u64 as usize;
                                let mask_off = need - 4;
                                let op = b0 & 0x0F;
                                if op == 0x2 {
                                    ws.msg_is_binary = true;
                                } else if op == 0x1 {
                                    ws.msg_is_binary = false;
                                }
                                ws.opcode = op;
                                ws.masked = true;
                                ws.mask.copy_from_slice(&ws.hdr_buf[mask_off..need]);
                                ws.remaining = plen;
                                ws.pos = 0;
                                ws.hdr_len = 0;
                                ws.ping_len = 0;
                                ws.in_payload = plen > 0;

                                if op == 0x8 {
                                    // Reply with Close frame before closing TCP
                                    self.buf[0] = 0x88;
                                    self.buf[1] = 0x00;
                                    self.ws_tx_sent = 0;
                                    self.ws_tx_len = 2;
                                    self.ws_closing = true;
                                    return;
                                } else if op == 0x9 && plen == 0 && self.ws_tx_sent >= self.ws_tx_len {
                                    self.buf[0] = 0x8A;
                                    self.buf[1] = 0x00;
                                    self.ws_tx_len = 2;
                                    self.ws_tx_sent = 0;
                                }
                            }
                        }
                    } else {
                        let take = (n - i).min(ws.remaining);
                        for k in 0..take {
                            let b = rx_tmp[i + k] ^ ws.mask[(ws.pos + k) & 3];
                            if ws.opcode == 0x2 || (ws.opcode == 0x0 && ws.msg_is_binary) {
                                if !p9_cpu_write(b) {
                                    // Port 0 stalled — abort cleanly rather than dropping mid-command bytes
                                    self.close_websocket(slot_idx, sock, ws_owner);
                                    return;
                                }
                            } else if ws.opcode == 0x9 && (ws.ping_len as usize) < ws.ping_buf.len() {
                                ws.ping_buf[ws.ping_len as usize] = b;
                                ws.ping_len += 1;
                            }
                        }
                        ws.pos += take;
                        ws.remaining -= take;
                        i += take;
                        if ws.remaining == 0 {
                            ws.in_payload = false;
                            if ws.opcode == 0x9 && self.ws_tx_sent >= self.ws_tx_len {
                                let plen = ws.ping_len as usize;
                                self.buf[0] = 0x8A;
                                self.buf[1] = plen as u8;
                                self.buf[2..2 + plen].copy_from_slice(&ws.ping_buf[..plen]);
                                self.ws_tx_sent = 0;
                                self.ws_tx_len = 2 + plen;
                            }
                        }
                    }
                }
            }
        }

        // 4. Drain any reply bytes from glue Port 0 -> send as unmasked binary WS frame
        if self.ws_tx_sent >= self.ws_tx_len && sock.can_send() {
            let mut count = 0usize;
            while count < self.buf.len() - 4 {
                if let Some(b) = p9_cpu_try_read() {
                    self.buf[4 + count] = b;
                    count += 1;
                } else {
                    break;
                }
            }
            if count > 0 {
                if count < 126 {
                    self.buf[2] = 0x82; // FIN | Binary
                    self.buf[3] = count as u8;
                    self.ws_tx_sent = 2;
                    self.ws_tx_len = 4 + count;
                } else {
                    self.buf[0] = 0x82;
                    self.buf[1] = 126;
                    self.buf[2] = (count >> 8) as u8;
                    self.buf[3] = (count & 0xFF) as u8;
                    self.ws_tx_sent = 0;
                    self.ws_tx_len = 4 + count;
                }
                if let Ok(n) = sock.send_slice(&self.buf[self.ws_tx_sent..self.ws_tx_len]) {
                    self.ws_tx_sent += n;
                }
            }
        }
    }
}

/// Poll non-destructive `P9_CPU_STAT` bit 1 (`p9_rxd_ready`) before writing a byte
/// to `P9_CPU_IO`, so reply FIFO bytes are never popped while waiting to transmit.
#[inline]
fn p9_cpu_write(b: u8) -> bool {
    unsafe {
        let mut spins = 0u32;
        while (read_volatile(P9_CPU_STAT) & (1 << 1)) == 0 {
            spins += 1;
            if spins > 400_000 {
                return false;
            }
        }
        write_volatile(P9_CPU_IO, b as u32);
        true
    }
}

#[inline]
fn p9_cpu_try_read() -> Option<u8> {
    unsafe {
        if (read_volatile(P9_CPU_STAT) & 1) == 0 {
            return None;
        }
        let v = read_volatile(P9_CPU_IO);
        if (v & (1 << 8)) != 0 {
            Some((v & 0xFF) as u8)
        } else {
            None
        }
    }
}

// -----------------------------------------------------------------------------
// XIP Static Web Bundle (NRBW) Reader
// -----------------------------------------------------------------------------
struct BundleEntry {
    content_type: [u8; 32],
    encoding: u32,
    cache_immutable: u32,
    offset: u32,
    len: u32,
}

fn read_xip_u32(addr: usize) -> u32 {
    unsafe { read_volatile(addr as *const u32) }
}

fn read_xip_bytes(addr: usize, dst: &mut [u8]) {
    let src = unsafe { core::slice::from_raw_parts(addr as *const u8, dst.len()) };
    dst.copy_from_slice(src);
}

fn trim_nul(b: &[u8]) -> &[u8] {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..end]
}

fn find_bundle_entry(path: &[u8]) -> Option<BundleEntry> {
    // Check magic "NRBW" (little-endian: 0x5742_524E)
    if read_xip_u32(BUNDLE_BASE) != 0x5742_524E {
        return None;
    }
    let version = read_xip_u32(BUNDLE_BASE + 4);
    let count = read_xip_u32(BUNDLE_BASE + 8);
    let total_len = read_xip_u32(BUNDLE_BASE + 12) as usize;
    if version != 1 || count == 0 || count > 64 || total_len > BUNDLE_MAX_SIZE {
        return None;
    }

    let mut path_buf = [0u8; 48];
    for i in 0..count as usize {
        let ea = BUNDLE_BASE + 16 + i * BUNDLE_ENTRY_SIZE;
        read_xip_bytes(ea, &mut path_buf);
        if trim_nul(&path_buf) == path {
            let mut ct = [0u8; 32];
            read_xip_bytes(ea + 48, &mut ct);
            let encoding = read_xip_u32(ea + 80);
            let cache_immutable = read_xip_u32(ea + 84);
            let offset = read_xip_u32(ea + 88);
            let len = read_xip_u32(ea + 92);
            if (offset & 3) == 0 && (offset as usize).saturating_add(len as usize) <= total_len {
                return Some(BundleEntry {
                    content_type: ct,
                    encoding,
                    cache_immutable,
                    offset,
                    len,
                });
            }
        }
    }
    None
}

// -----------------------------------------------------------------------------
// RFC 6455 SHA-1 / Base64 Helpers
// -----------------------------------------------------------------------------
#[inline(never)]
fn compute_ws_accept(key: &[u8]) -> [u8; 28] {
    const GUID: &[u8] = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    let mut msg = [0u8; 128];
    let klen = key.len().min(64);
    msg[..klen].copy_from_slice(&key[..klen]);
    msg[klen..klen + GUID.len()].copy_from_slice(GUID);
    let digest = sha1(&msg[..klen + GUID.len()]);
    base64_20(&digest)
}

fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0];
    let bit_len = (data.len() as u64) * 8;

    let mut padded = [0u8; 128];
    padded[..data.len()].copy_from_slice(data);
    padded[data.len()] = 0x80;
    let total_len = if data.len() + 9 <= 64 { 64 } else { 128 };
    padded[total_len - 8..total_len].copy_from_slice(&bit_len.to_be_bytes());

    let mut off = 0;
    while off < total_len {
        let mut w = [0u32; 16];
        for i in 0..16 {
            let p = off + i * 4;
            w[i] = u32::from_be_bytes([padded[p], padded[p + 1], padded[p + 2], padded[p + 3]]);
        }
        let (mut a, mut b, mut c, mut d, mut e) = (h[0], h[1], h[2], h[3], h[4]);
        for i in 0..80 {
            let wi = if i < 16 {
                w[i]
            } else {
                let s = i & 15;
                let v = (w[(s + 13) & 15] ^ w[(s + 8) & 15] ^ w[(s + 2) & 15] ^ w[s]).rotate_left(1);
                w[s] = v;
                v
            };
            let (f, k) = match i {
                0..=19 => ((b & c) | ((!b) & d), 0x5A827999u32),
                20..=39 => (b ^ c ^ d, 0x6ED9EBA1u32),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1BBCDCu32),
                _ => (b ^ c ^ d, 0xCA62C1D6u32),
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        off += 64;
    }

    let mut out = [0u8; 20];
    for i in 0..5 {
        out[i * 4..i * 4 + 4].copy_from_slice(&h[i].to_be_bytes());
    }
    out
}

fn base64_20(src: &[u8; 20]) -> [u8; 28] {
    const TBL: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = [b'='; 28];
    let mut si = 0;
    let mut di = 0;
    while si + 3 <= 20 {
        let v = ((src[si] as u32) << 16) | ((src[si + 1] as u32) << 8) | (src[si + 2] as u32);
        out[di] = TBL[((v >> 18) & 63) as usize];
        out[di + 1] = TBL[((v >> 12) & 63) as usize];
        out[di + 2] = TBL[((v >> 6) & 63) as usize];
        out[di + 3] = TBL[(v & 63) as usize];
        si += 3;
        di += 4;
    }
    // Remaining 2 bytes (20 % 3 == 2)
    let v = ((src[18] as u32) << 16) | ((src[19] as u32) << 8);
    out[24] = TBL[((v >> 18) & 63) as usize];
    out[25] = TBL[((v >> 12) & 63) as usize];
    out[26] = TBL[((v >> 6) & 63) as usize];
    out[27] = b'=';
    out
}
