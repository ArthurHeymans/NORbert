#![no_std]
#![no_main]

use core::arch::global_asm;
use core::fmt::{self, Write};
use core::panic::PanicInfo;
use core::ptr::{read_volatile, write_volatile};

use smoltcp::iface::{Config, Interface, SocketSet, SocketStorage};
use smoltcp::phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken};
use smoltcp::socket::{dhcpv4, tcp};
use smoltcp::time::Instant;
use smoltcp::wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address, Ipv4Cidr};

mod http;
mod sd;

// -----------------------------------------------------------------------------
// Startup assembly (placed at 0x0000_0000 in SPI Flash XIP)
// -----------------------------------------------------------------------------
global_asm!(
    r#"
    .section .text.start, "ax"
    .globl _start
_start:
    la sp, _stack_top

    # Copy .data from XIP Flash (_sidata) to SRAM (_sdata.._edata)
    la a0, _sidata
    la a1, _sdata
    la a2, _edata
1:
    bgeu a1, a2, 2f
    lw t0, 0(a0)
    sw t0, 0(a1)
    addi a0, a0, 4
    addi a1, a1, 4
    j 1b
2:
    # Zero .bss (_sbss.._ebss)
    la a1, _sbss
    la a2, _ebss
3:
    bgeu a1, a2, 4f
    sw zero, 0(a1)
    addi a1, a1, 4
    j 3b
4:
    call rust_main
5:
    j 5b
"#
);

// -----------------------------------------------------------------------------
// MMIO Register Map
// -----------------------------------------------------------------------------
const UART_TX: *mut u32 = 0x2000_0000 as *mut u32;
const UART_RX: *const u32 = 0x2000_0004 as *const u32;
const UART_STAT: *const u32 = 0x2000_0008 as *const u32;

const SYS_CYCLES_LO: *const u32 = 0x2000_0100 as *const u32;
const SYS_CYCLES_HI: *const u32 = 0x2000_0104 as *const u32;
const SYS_ICACHE_HITS: *const u32 = 0x2000_0108 as *const u32;
const SYS_ICACHE_MISS: *const u32 = 0x2000_010C as *const u32;
const SYS_LED: *mut u32 = 0x2000_0110 as *mut u32;
const SYS_CLK_HZ: *const u32 = 0x2000_0114 as *const u32;
const SYS_DDR_STAT: *const u32 = 0x2000_0118 as *const u32;

const NIC_STATUS: *const u32 = 0x2000_0200 as *const u32;
const NIC_TX_CTRL: *mut u32 = 0x2000_0204 as *mut u32;
const NIC_RX_LEN: *mut u32 = 0x2000_0208 as *mut u32;
const NIC_RX_STATS: *const u32 = 0x2000_020C as *const u32;
const NIC_MDIO_CMD: *mut u32 = 0x2000_0210 as *mut u32;
const NIC_MDIO_DATA: *const u32 = 0x2000_0214 as *const u32;

const P9_CTRL_STAT: *mut u32 = 0x2000_0300 as *mut u32;
const P9_RX_CFG: *mut u32 = 0x2000_0304 as *mut u32;
const P9_TX_CFG: *mut u32 = 0x2000_0308 as *mut u32;

const NIC_TXBUF: *mut u8 = 0x2000_1000 as *mut u8;
const NIC_TXBUF16: *mut u16 = 0x2000_1000 as *mut u16;
const NIC_RXBUF: *const u8 = 0x2000_2000 as *const u8;
const NIC_TXBUF32: *mut u32 = 0x2000_1000 as *mut u32;
const NIC_RXBUF32: *const u32 = 0x2000_2000 as *const u32;

const P9_UDP_PORT: u16 = 5346;
const P9_MAGIC_VER: u8 = 0x4E;
const P9_FLAG_TERM_A0: u8 = 0x01;
const P9_FLAG_ONCE: u8 = 0x02;
const P9_HDR_OFF: usize = 50;
const P9_MAX_PAYLOAD: usize = 1464;

const OUR_MAC: [u8; 6] = [0x02, 0x4E, 0x4F, 0x52, 0x20, 0x4B];
const FALLBACK_IP: [u8; 4] = [192, 168, 1, 200];

// -----------------------------------------------------------------------------
// Debug UART Driver
// -----------------------------------------------------------------------------
struct Uart;

impl Uart {
    fn put_byte(b: u8) {
        unsafe {
            while (read_volatile(UART_STAT) & 1) == 0 {}
            write_volatile(UART_TX, b as u32);
        }
    }

    fn try_get_byte() -> Option<u8> {
        unsafe {
            let v = read_volatile(UART_RX);
            if (v & 0x100) != 0 {
                Some((v & 0xFF) as u8)
            } else {
                None
            }
        }
    }
}

impl Write for Uart {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for &b in s.as_bytes() {
            if b == b'\n' {
                Self::put_byte(b'\r');
            }
            Self::put_byte(b);
        }
        Ok(())
    }
}

macro_rules! uprintln {
    ($($arg:tt)*) => {{
        let _ = writeln!(Uart, $($arg)*);
    }};
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    uprintln!("\n[PANIC]");
    loop {}
}

// -----------------------------------------------------------------------------
// System & Cycle Timers
// -----------------------------------------------------------------------------
fn cycles() -> u64 {
    unsafe {
        loop {
            let hi1 = read_volatile(SYS_CYCLES_HI);
            let lo = read_volatile(SYS_CYCLES_LO);
            let hi2 = read_volatile(SYS_CYCLES_HI);
            if hi1 == hi2 {
                return ((hi1 as u64) << 32) | (lo as u64);
            }
        }
    }
}

fn clk_hz() -> u32 {
    unsafe { read_volatile(SYS_CLK_HZ) }
}

fn set_led(v: u32) {
    unsafe { write_volatile(SYS_LED, v) }
}

fn icache_stats() -> (u32, u32) {
    unsafe { (read_volatile(SYS_ICACHE_HITS), read_volatile(SYS_ICACHE_MISS)) }
}

// -----------------------------------------------------------------------------
// MDIO PHY Driver
// -----------------------------------------------------------------------------
fn mdio_wait() {
    unsafe {
        while (read_volatile(NIC_STATUS) & 4) != 0 {}
    }
}

fn mdio_read(phy: u8, reg: u8) -> u16 {
    mdio_wait();
    let cmd = (1u32 << 31) | ((phy as u32 & 0x1F) << 21) | ((reg as u32 & 0x1F) << 16);
    unsafe {
        write_volatile(NIC_MDIO_CMD, cmd);
    }
    mdio_wait();
    unsafe { (read_volatile(NIC_MDIO_DATA) & 0xFFFF) as u16 }
}

fn mdio_write(phy: u8, reg: u8, val: u16) {
    mdio_wait();
    let cmd = (1u32 << 31)
        | (1u32 << 30)
        | ((phy as u32 & 0x1F) << 21)
        | ((reg as u32 & 0x1F) << 16)
        | (val as u32);
    unsafe {
        write_volatile(NIC_MDIO_CMD, cmd);
    }
    mdio_wait();
}

fn configure_phy_100fd(phy: u8) {
    mdio_write(phy, 4, 0x0101); // ANAR: 100BASE-TX FD + IEEE 802.3 selector
    let bmcr = mdio_read(phy, 0);
    mdio_write(phy, 0, bmcr | 0x1200); // Enable + Restart Auto-Negotiation
}

fn probe_phy() -> Option<(u8, u16, u16)> {
    for phy in 0..32u8 {
        let id1 = mdio_read(phy, 2);
        let id2 = mdio_read(phy, 3);
        if id1 != 0xFFFF && id1 != 0x0000 {
            return Some((phy, id1, id2));
        }
    }
    None
}

fn print_phy_regs(phy: u8) {
    let bmcr = mdio_read(phy, 0);
    let _ = mdio_read(phy, 1);
    let bmsr = mdio_read(phy, 1);
    let id1 = mdio_read(phy, 2);
    let id2 = mdio_read(phy, 3);
    let anar = mdio_read(phy, 4);
    let anlpar = mdio_read(phy, 5);
    uprintln!(
        "[PHY @{}] ID={:04x}:{:04x} BMCR={:04x} BMSR={:04x} ANAR={:04x} ANLPAR={:04x} link={}",
        phy,
        id1,
        id2,
        bmcr,
        bmsr,
        anar,
        anlpar,
        if (bmsr & 0x0004) != 0 { "UP" } else { "DOWN" }
    );
}

// -----------------------------------------------------------------------------
// Zero-Copy Protocol 9 UDP Fast Path + smoltcp RMII NIC Device
// -----------------------------------------------------------------------------
fn internet_checksum(data: &[u8]) -> u16 {
    let mut sum: u32 = 0;
    let mut i = 0;
    while i + 1 < data.len() {
        sum += u16::from_be_bytes([data[i], data[i + 1]]) as u32;
        i += 2;
    }
    if i < data.len() {
        sum += (data[i] as u32) << 8;
    }
    while (sum >> 16) != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

fn put_be16(buf: &mut [u8], off: usize, v: u16) {
    let b = v.to_be_bytes();
    buf[off] = b[0];
    buf[off + 1] = b[1];
}

#[derive(Copy, Clone)]
struct FastXipReady {
    slot_idx: usize,
    peer_mac: [u8; 6],
    peer_ip: [u8; 4],
    peer_port: u16,
    base_seq: u32,
    peer_ack: u32,
    xip_base: usize,
    xip_len: usize,
}

struct RmiiNic {
    ip: [u8; 4],
    dhcp_bound: bool,
    rx_frames: u32,
    tx_frames: u32,
    p9_ok: u32,
    p9_err: u32,
    p9_replay: u32,
    once_valid: bool,
    once_ip: [u8; 4],
    once_port: u16,
    once_seq: u16,
    once_tx_len: usize,
    tx_buf_has_once: bool,
    fast_arm: Option<http::FastXipArm>,
    fast_ready: Option<FastXipReady>,
    suppress_rst: Option<([u8; 4], u16)>,
    ws_active: bool,
    tx_buf: [u8; 1536],
}

impl RmiiNic {
    const fn new() -> Self {
        Self {
            ip: FALLBACK_IP,
            dhcp_bound: false,
            rx_frames: 0,
            tx_frames: 0,
            p9_ok: 0,
            p9_err: 0,
            p9_replay: 0,
            once_valid: false,
            once_ip: [0; 4],
            once_port: 0,
            once_seq: 0,
            once_tx_len: 0,
            tx_buf_has_once: false,
            fast_arm: None,
            fast_ready: None,
            suppress_rst: None,
            ws_active: false,
            tx_buf: [0; 1536],
        }
    }

    /// Zero-copy, zero-call, zero-memcpy hot path for NORbert Protocol 9 UDP (port 5346).
    /// Placed in `.text.hot` (< 1 KiB contiguous) so it stays 100% resident in the 4 KiB
    /// direct-mapped I-Cache with zero conflict misses during sustained bulk transfers.
    /// Intercepts UDP :5346 frames before smoltcp ever sees them.
    #[unsafe(link_section = ".text.hot")]
    #[inline(never)]
    fn drain_p9_fast(&mut self) -> bool {
        let mut handled_any = false;
        let our_ip_le = u32::from_le_bytes(self.ip);
        let our_ip_hi = u16::from_be_bytes([self.ip[0], self.ip[1]]) as u32;
        let our_ip_lo = u16::from_be_bytes([self.ip[2], self.ip[3]]) as u32;
        let ip_csum_base: u32 = 0x4500 + 0x4011 + our_ip_hi + our_ip_lo;

        const MAC_HI16: u32 = 0x4E02;
        const MAC_LO32: u32 = 0x4B20_524F;

        unsafe {
            while (read_volatile(NIC_STATUS) & 2) != 0 {
                let frame_len = read_volatile(NIC_RX_LEN) as usize;
                if frame_len < P9_HDR_OFF {
                    break;
                }

                let w0 = read_volatile(NIC_RXBUF32.add(0));
                let w1 = read_volatile(NIC_RXBUF32.add(1));
                let w2 = read_volatile(NIC_RXBUF32.add(2));
                let w3 = read_volatile(NIC_RXBUF32.add(3));
                let w4 = read_volatile(NIC_RXBUF32.add(4));
                let w5 = read_volatile(NIC_RXBUF32.add(5));
                let w6 = read_volatile(NIC_RXBUF32.add(6));
                let w7 = read_volatile(NIC_RXBUF32.add(7));
                let w8 = read_volatile(NIC_RXBUF32.add(8));
                let w9 = read_volatile(NIC_RXBUF32.add(9));
                let w10 = read_volatile(NIC_RXBUF32.add(10));
                let w11 = read_volatile(NIC_RXBUF32.add(11));
                let _ = w0;

                if (w3 & 0x00FF_FFFF) != 0x0045_0008
                    || (w5 & 0xFF00_FF3F) != 0x1100_0000
                    || (w9 & 0xFFFF) != 0xE214
                    || ((w10 >> 16) & 0xFF) != (P9_MAGIC_VER as u32)
                {
                    break;
                }

                let dst_ip_le = (w7 >> 16) | (w8 << 16);
                if dst_ip_le != our_ip_le {
                    break;
                }

                handled_any = true;
                self.rx_frames = self.rx_frames.wrapping_add(1);

                let ip_total = ((w4 & 0xFF) << 8) | ((w4 >> 8) & 0xFF);
                let udp_len = (((w9 >> 16) & 0xFF) << 8) | ((w9 >> 24) & 0xFF);
                let flags = (w10 >> 24) as u8;
                let seq = (w11 & 0xFFFF) as u16;
                let term_a0 = (flags & P9_FLAG_TERM_A0) != 0;
                let once = (flags & P9_FLAG_ONCE) != 0;
                let resp_len = if term_a0 {
                    P9_MAX_PAYLOAD as u32
                } else {
                    (w11 >> 16) & 0xFFFF
                };

                let peer_ip_le = (w6 >> 16) | (w7 << 16);
                let peer_port_be = (w8 >> 16) as u16;

                if self.ws_active
                    || udp_len < 16
                    || (20 + udp_len) > ip_total
                    || (14 + ip_total as usize) > frame_len
                    || (34 + udp_len as usize) > frame_len
                    || resp_len > P9_MAX_PAYLOAD as u32
                {
                    write_volatile(NIC_RX_LEN, 1);
                    let mut hdr = [0u8; 52];
                    hdr[6..8].copy_from_slice(&(w1 >> 16).to_le_bytes()[..2]);
                    hdr[8..12].copy_from_slice(&w2.to_le_bytes());
                    hdr[26..30].copy_from_slice(&peer_ip_le.to_le_bytes());
                    hdr[34..36].copy_from_slice(&peer_port_be.to_le_bytes());
                    self.send_p9_header_only(&hdr, flags, seq, 3);
                    self.p9_err = self.p9_err.wrapping_add(1);
                    continue;
                }

                let p9_req_len = udp_len - 16;

                if once {
                    let peer_ip_bytes = peer_ip_le.to_le_bytes();
                    let peer_port = u16::from_be(peer_port_be);
                    if self.once_valid
                        && seq == self.once_seq
                        && peer_ip_bytes == self.once_ip
                        && peer_port == self.once_port
                    {
                        write_volatile(NIC_RX_LEN, 1);
                        if self.tx_buf_has_once {
                            while (read_volatile(NIC_STATUS) & (1 << 5)) != 0 {}
                            write_volatile(NIC_TX_CTRL, (1u32 << 31) | (self.once_tx_len as u32));
                            self.tx_frames = self.tx_frames.wrapping_add(1);
                            self.p9_replay = self.p9_replay.wrapping_add(1);
                            continue;
                        } else {
                            let mut hdr = [0u8; 52];
                            hdr[6..8].copy_from_slice(&(w1 >> 16).to_le_bytes()[..2]);
                            hdr[8..12].copy_from_slice(&w2.to_le_bytes());
                            hdr[26..30].copy_from_slice(&peer_ip_bytes);
                            hdr[34..36].copy_from_slice(&peer_port_be.to_le_bytes());
                            self.send_p9_header_only(&hdr, flags, seq, 2);
                            self.p9_err = self.p9_err.wrapping_add(1);
                            continue;
                        }
                    }
                }

                while (read_volatile(NIC_STATUS) & 1) != 0 {}
                self.tx_buf_has_once = false;

                write_volatile(P9_RX_CFG, (p9_req_len << 16) | (P9_HDR_OFF as u32));
                write_volatile(P9_TX_CFG, (resp_len << 16) | (P9_HDR_OFF as u32));
                write_volatile(P9_CTRL_STAT, 1u32 | if term_a0 { 4u32 } else { 0u32 });

                let stat = loop {
                    let s = read_volatile(P9_CTRL_STAT);
                    if (s & 2) != 0 {
                        break s;
                    }
                };

                let timed_out = (stat & 4) != 0;
                let tx_cap = (stat >> 16) & 0x7FF;
                if !timed_out
                    && tx_cap >= 1
                    && p9_req_len >= 9
                    && read_volatile(NIC_TXBUF.add(P9_HDR_OFF)) == 0x01
                {
                    let op = read_volatile(NIC_RXBUF.add(P9_HDR_OFF));
                    if op == 0x33 || op == 0x3C {
                        sniff_rxbuf_p9(p9_req_len as usize);
                    }
                }

                write_volatile(NIC_RX_LEN, 1);
                let status: u32 = if timed_out { 1 } else { 0 };
                let total_len = (P9_HDR_OFF as u32) + tx_cap;

                let reply_udp_len = 16 + tx_cap;
                let reply_ip_len = 20 + reply_udp_len;

                let peer_hi = (((w6 >> 16) & 0xFF) << 8) | ((w6 >> 24) & 0xFF);
                let peer_lo = ((w7 & 0xFF) << 8) | ((w7 >> 8) & 0xFF);
                let mut csum = ip_csum_base + reply_ip_len + peer_hi + peer_lo;
                csum = (csum & 0xFFFF) + (csum >> 16);
                csum = (csum & 0xFFFF) + (csum >> 16);
                let csum16 = (!csum) & 0xFFFF;
                let csum_le = ((csum16 & 0xFF) << 8) | (csum16 >> 8);
                let ip_len_le = ((reply_ip_len & 0xFF) << 8) | (reply_ip_len >> 8);
                let udp_len_le = ((reply_udp_len & 0xFF) << 8) | (reply_udp_len >> 8);

                let tx_w0 = (w1 >> 16) | (w2 << 16);
                let tx_w1 = (w2 >> 16) | (MAC_HI16 << 16);
                let tx_w2 = MAC_LO32;
                let tx_w3 = 0x0045_0008;
                let tx_w4 = ip_len_le;
                let tx_w5 = 0x1140_0000;
                let tx_w6 = csum_le | ((our_ip_le & 0xFFFF) << 16);
                let tx_w7 = (our_ip_le >> 16) | ((peer_ip_le & 0xFFFF) << 16);
                let tx_w8 = (peer_ip_le >> 16) | (0xE214 << 16);
                let tx_w9 = (peer_port_be as u32) | (udp_len_le << 16);
                let tx_w10 = ((flags as u32) << 24) | ((P9_MAGIC_VER as u32) << 16);
                let tx_w11 = (seq as u32) | (tx_cap << 16);

                write_volatile(NIC_TXBUF32.add(0), tx_w0);
                write_volatile(NIC_TXBUF32.add(1), tx_w1);
                write_volatile(NIC_TXBUF32.add(2), tx_w2);
                write_volatile(NIC_TXBUF32.add(3), tx_w3);
                write_volatile(NIC_TXBUF32.add(4), tx_w4);
                write_volatile(NIC_TXBUF32.add(5), tx_w5);
                write_volatile(NIC_TXBUF32.add(6), tx_w6);
                write_volatile(NIC_TXBUF32.add(7), tx_w7);
                write_volatile(NIC_TXBUF32.add(8), tx_w8);
                write_volatile(NIC_TXBUF32.add(9), tx_w9);
                write_volatile(NIC_TXBUF32.add(10), tx_w10);
                write_volatile(NIC_TXBUF32.add(11), tx_w11);
                write_volatile(NIC_TXBUF.add(48), status as u8);
                write_volatile(NIC_TXBUF.add(49), 0);

                write_volatile(NIC_TX_CTRL, total_len);
                self.tx_frames = self.tx_frames.wrapping_add(1);

                if timed_out {
                    self.p9_err = self.p9_err.wrapping_add(1);
                } else {
                    self.p9_ok = self.p9_ok.wrapping_add(1);
                }
                if once {
                    self.once_valid = true;
                    self.once_ip = peer_ip_le.to_le_bytes();
                    self.once_port = u16::from_be(peer_port_be);
                    self.once_seq = seq;
                    self.once_tx_len = total_len as usize;
                    self.tx_buf_has_once = true;
                }
            }
        }
        handled_any
    }

    fn send_p9_header_only(&mut self, rx_hdr: &[u8; 52], flags: u8, seq: u16, status: u16) {
        self.tx_buf_has_once = false;
        let mut out = [0u8; 52];
        out[0..6].copy_from_slice(&rx_hdr[6..12]);
        out[6..12].copy_from_slice(&OUR_MAC);
        out[12] = 0x08;
        out[13] = 0x00;

        let udp_len: u16 = 16;
        let ip_len: u16 = 20 + udp_len;
        out[14] = 0x45;
        put_be16(&mut out, 16, ip_len);
        out[22] = 64;
        out[23] = 17;
        out[26..30].copy_from_slice(&self.ip);
        out[30..34].copy_from_slice(&rx_hdr[26..30]);
        let ip_csum = internet_checksum(&out[14..34]);
        put_be16(&mut out, 24, ip_csum);

        put_be16(&mut out, 34, P9_UDP_PORT);
        out[36] = rx_hdr[34];
        out[37] = rx_hdr[35];
        put_be16(&mut out, 38, udp_len);
        put_be16(&mut out, 40, 0);

        out[42] = P9_MAGIC_VER;
        out[43] = flags;
        out[44..46].copy_from_slice(&seq.to_le_bytes());
        out[46..48].copy_from_slice(&0u16.to_le_bytes());
        out[48..50].copy_from_slice(&status.to_le_bytes());

        unsafe {
            while (read_volatile(NIC_STATUS) & 1) != 0 {}
            for w in 0..12usize {
                let word = u32::from_le_bytes([
                    out[w * 4],
                    out[w * 4 + 1],
                    out[w * 4 + 2],
                    out[w * 4 + 3],
                ]);
                write_volatile(NIC_TXBUF32.add(w), word);
            }
            write_volatile(NIC_TXBUF.add(48), out[48]);
            write_volatile(NIC_TXBUF.add(49), out[49]);
            write_volatile(NIC_TX_CTRL, P9_HDR_OFF as u32);
        }
        self.tx_frames = self.tx_frames.wrapping_add(1);
    }

    /// Zero-copy, I-Cache-resident `.text.hot` TCP streamer for large immutable XIP
    /// flash assets (.js / _bg.wasm). Runs after the peer ACKs smoltcp's HTTP 200
    /// response header, streaming 1460-byte TCP segments (up to 4 in flight) directly
    /// from XIP flash into hardware TX BRAM without smoltcp per-packet I-Cache thrashing.
    /// Returns `true` if the transfer and FIN/ACK completed cleanly.
    #[unsafe(link_section = ".text.hot")]
    #[inline(never)]
    fn run_xip_tcp_stream(&mut self, st: FastXipReady, hz: u64) -> bool {
        self.tx_buf_has_once = false;
        let peer_ip_le = u32::from_le_bytes(st.peer_ip);
        let peer_port_be = st.peer_port.to_be();
        let our_ip = self.ip;
        let our_ip_le = u32::from_le_bytes(our_ip);
        let xip_len = st.xip_len;

        // Precompute static header words (zero stack array, zero memcpy/memset!)
        let eth_w0 = u32::from_le_bytes([st.peer_mac[0], st.peer_mac[1], st.peer_mac[2], st.peer_mac[3]]);
        let eth_w1 = u32::from_le_bytes([st.peer_mac[4], st.peer_mac[5], OUR_MAC[0], OUR_MAC[1]]);
        let eth_w2 = u32::from_le_bytes([OUR_MAC[2], OUR_MAC[3], OUR_MAC[4], OUR_MAC[5]]);
        let eth_w3: u32 = 0x0045_0008; // ethertype 0x0800 + IPv4 0x45 0x00
        let ip_w5: u32 = 0x0640_0040;  // flags=DF(0x40,0x00), TTL=64(0x40), proto=TCP(0x06)
        let ip_w7 = (our_ip_le >> 16) | (peer_ip_le << 16);
        let ip_w8 = (peer_ip_le >> 16) | (0x5000u32 << 16); // peer_ip[2..4] + src_port=80 BE
        let ack_be = st.peer_ack.to_be();

        // Precompute static IPv4 header checksum base (excluding ip_len, ip_id, ip_csum)
        let ip_base_sum: u32 = 0x4500u32
            + 0x4000u32
            + 0x4006u32
            + u16::from_be_bytes([our_ip[0], our_ip[1]]) as u32
            + u16::from_be_bytes([our_ip[2], our_ip[3]]) as u32
            + u16::from_be_bytes([st.peer_ip[0], st.peer_ip[1]]) as u32
            + u16::from_be_bytes([st.peer_ip[2], st.peer_ip[3]]) as u32;

        // Precompute static TCP pseudo-header + fixed TCP header words
        let tcp_base_sum: u32 = u16::from_be_bytes([our_ip[0], our_ip[1]]) as u32
            + u16::from_be_bytes([our_ip[2], our_ip[3]]) as u32
            + u16::from_be_bytes([st.peer_ip[0], st.peer_ip[1]]) as u32
            + u16::from_be_bytes([st.peer_ip[2], st.peer_ip[3]]) as u32
            + 6u32
            + 80u32
            + (st.peer_port as u32)
            + (st.peer_ack >> 16)
            + (st.peer_ack & 0xFFFF)
            + 256u32; // our RX window

        let mut acked: usize = 0;
        let mut sent: usize = 0;
        let mut snd_max: usize = 0;
        let mut ip_id: u16 = 0x4E00;
        let mut win_limit: usize = 4 * 1460;
        let rto_cyc = hz / 6; // ~166 ms retransmit timeout
        let mut last_progress = cycles();
        let mut retries: u32 = 0;

        while acked <= xip_len {
            // 1. Transmit next data segment(s) or FIN while window & TX bank allow
            while sent <= xip_len && win_limit > 0 && sent.saturating_sub(acked) < win_limit {
                if unsafe { (read_volatile(NIC_STATUS) & 1) != 0 } {
                    break;
                }
                let is_fin = sent == xip_len;
                if is_fin && acked < xip_len {
                    break;
                }
                let rem_win = win_limit.saturating_sub(sent.saturating_sub(acked));
                let mut chunk = if is_fin { 0 } else { (xip_len - sent).min(1460).min(rem_win) };
                // Keep non-final chunks 4-byte aligned so `sent` stays word-aligned for XIP u32 reads
                if !is_fin && sent + chunk < xip_len && chunk > 4 {
                    chunk &= !3;
                }
                if !is_fin && chunk == 0 {
                    break;
                }
                let seq = st.base_seq.wrapping_add(sent as u32);
                let flags: u8 = if is_fin {
                    0x11 // FIN | ACK
                } else if sent + chunk == xip_len {
                    0x18 // PSH | ACK
                } else {
                    0x10 // ACK
                };
                let ip_len = (40 + chunk) as u16;
                let tcp_len = (20 + chunk) as u16;
                ip_id = ip_id.wrapping_add(1);

                let mut ip_sum = ip_base_sum + (ip_len as u32) + (ip_id as u32);
                while (ip_sum >> 16) != 0 {
                    ip_sum = (ip_sum & 0xFFFF) + (ip_sum >> 16);
                }
                let ip_csum = !(ip_sum as u16);

                // Stream payload from XIP flash (32-bit lw) -> NIC_TXBUF16 while summing checksum
                let mut pay_le_sum: u32 = 0;
                unsafe {
                    let words = chunk >> 2;
                    let src_ptr = (st.xip_base + sent) as *const u32;
                    let mut dst16 = NIC_TXBUF16.add(27); // offset 54 bytes
                    for k in 0..words {
                        let w = core::ptr::read(src_ptr.add(k));
                        let lo = (w & 0xFFFF) as u16;
                        let hi = (w >> 16) as u16;
                        write_volatile(dst16, lo);
                        write_volatile(dst16.add(1), hi);
                        dst16 = dst16.add(2);
                        pay_le_sum = pay_le_sum.wrapping_add(lo as u32).wrapping_add(hi as u32);
                    }
                    let tail_off = words << 2;
                    let tail = chunk - tail_off;
                    if tail > 0 {
                        let w = core::ptr::read(src_ptr.add(words));
                        let bytes = w.to_le_bytes();
                        for t in 0..tail {
                            write_volatile(NIC_TXBUF.add(54 + tail_off + t), bytes[t]);
                            if (t & 1) == 0 {
                                pay_le_sum = pay_le_sum.wrapping_add(bytes[t] as u32);
                            } else {
                                pay_le_sum = pay_le_sum.wrapping_add((bytes[t] as u32) << 8);
                            }
                        }
                    }

                    while (pay_le_sum >> 16) != 0 {
                        pay_le_sum = (pay_le_sum & 0xFFFF) + (pay_le_sum >> 16);
                    }
                    let pay_be = (pay_le_sum as u16).swap_bytes() as u32;

                    let mut tcp_sum = tcp_base_sum
                        + (tcp_len as u32)
                        + (seq >> 16)
                        + (seq & 0xFFFF)
                        + (0x5000u32 | (flags as u32))
                        + pay_be;
                    while (tcp_sum >> 16) != 0 {
                        tcp_sum = (tcp_sum & 0xFFFF) + (tcp_sum >> 16);
                    }
                    let tcp_csum_be = (!(tcp_sum as u16)).to_be();
                    let seq_be = seq.to_be();

                    // Write 54-byte Ethernet+IPv4+TCP header directly as words (no memcpy/memset!)
                    write_volatile(NIC_TXBUF32.add(0), eth_w0);
                    write_volatile(NIC_TXBUF32.add(1), eth_w1);
                    write_volatile(NIC_TXBUF32.add(2), eth_w2);
                    write_volatile(NIC_TXBUF32.add(3), eth_w3);
                    write_volatile(NIC_TXBUF32.add(4), (ip_len.to_be() as u32) | ((ip_id.to_be() as u32) << 16));
                    write_volatile(NIC_TXBUF32.add(5), ip_w5);
                    write_volatile(NIC_TXBUF32.add(6), (ip_csum.to_be() as u32) | ((our_ip_le & 0xFFFF) << 16));
                    write_volatile(NIC_TXBUF32.add(7), ip_w7);
                    write_volatile(NIC_TXBUF32.add(8), ip_w8);
                    write_volatile(NIC_TXBUF32.add(9), (peer_port_be as u32) | ((seq_be & 0xFFFF) << 16));
                    write_volatile(NIC_TXBUF32.add(10), (seq_be >> 16) | ((ack_be & 0xFFFF) << 16));
                    write_volatile(NIC_TXBUF32.add(11), (ack_be >> 16) | (0x50u32 << 16) | ((flags as u32) << 24));
                    write_volatile(NIC_TXBUF32.add(12), 0x0001u32 | ((tcp_csum_be as u32) << 16));
                    write_volatile(NIC_TXBUF16.add(26), 0u16); // urgent pointer
                    write_volatile(NIC_TX_CTRL, (54 + chunk) as u32);
                }

                self.tx_frames = self.tx_frames.wrapping_add(1);
                sent += if is_fin { 1 } else { chunk };
                if sent > snd_max {
                    snd_max = sent;
                }
            }

            // 2. Drain RX frames (process ACKs & window updates; keep UDP P9 alive)
            while unsafe { (read_volatile(NIC_STATUS) & 2) != 0 } {
                unsafe {
                    let rx_len = read_volatile(NIC_RX_LEN) as usize;
                    let w3 = read_volatile(NIC_RXBUF32.add(3));
                    let w5 = read_volatile(NIC_RXBUF32.add(5));
                    let is_ipv4 = (w3 & 0xFFFF) == 0x0008;
                    let proto = (w5 >> 24) as u8;

                    if rx_len >= 54 && is_ipv4 && proto == 6 {
                        let w6 = read_volatile(NIC_RXBUF32.add(6));
                        let w7 = read_volatile(NIC_RXBUF32.add(7));
                        let src_ip_le = (w6 >> 16) | (w7 << 16);
                        let w8 = read_volatile(NIC_RXBUF32.add(8));
                        let w9 = read_volatile(NIC_RXBUF32.add(9));
                        let src_port_be = (w8 >> 16) as u16;
                        let dst_port_be = (w9 & 0xFFFF) as u16;

                        if src_ip_le == peer_ip_le && src_port_be == peer_port_be && dst_port_be == 0x5000 {
                            let w10 = read_volatile(NIC_RXBUF32.add(10));
                            let w11 = read_volatile(NIC_RXBUF32.add(11));
                            let w12 = read_volatile(NIC_RXBUF32.add(12));
                            let ack_num = u32::from_be_bytes([
                                (w10 >> 16) as u8,
                                (w10 >> 24) as u8,
                                (w11 & 0xFF) as u8,
                                (w11 >> 8) as u8,
                            ]);
                            let tcp_flags = (w11 >> 24) as u8;
                            let peer_win = u16::from_be_bytes([(w12 & 0xFF) as u8, (w12 >> 8) as u8]) as usize;
                            write_volatile(NIC_RX_LEN, 1);
                            self.rx_frames = self.rx_frames.wrapping_add(1);

                            if (tcp_flags & 0x04) != 0 {
                                return false;
                            }
                            if (tcp_flags & 0x10) != 0 {
                                let delta = ack_num.wrapping_sub(st.base_seq) as usize;
                                if delta > acked && delta <= snd_max {
                                    acked = delta;
                                    last_progress = cycles();
                                    retries = 0;
                                }
                                win_limit = peer_win.min(4 * 1460);
                            }
                            continue;
                        }
                    } else if rx_len >= 50 && is_ipv4 && proto == 17 {
                        if self.drain_p9_fast() {
                            continue;
                        }
                    }

                    write_volatile(NIC_RX_LEN, 1);
                    self.rx_frames = self.rx_frames.wrapping_add(1);
                }
            }

            // 3. Retransmit timeout if an ACK or segment was lost
            let now = cycles();
            if now.wrapping_sub(last_progress) >= rto_cyc {
                last_progress = now;
                retries += 1;
                if retries > 18 {
                    return false;
                }
                // Round down to a 4-byte boundary so XIP u32 reads stay aligned even after partial ACKs
                sent = acked & !3;
                win_limit = 1460;
            }
        }
        true
    }
}

struct RmiiRxToken {
    len: usize,
}

impl RxToken for RmiiRxToken {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&[u8]) -> R,
    {
        // Zero-copy read directly from hardware RX BRAM (`NIC_RXBUF`), then pop ring slot.
        let slice = unsafe { core::slice::from_raw_parts(NIC_RXBUF, self.len) };
        let res = f(slice);
        unsafe { write_volatile(NIC_RX_LEN, 1) };
        res
    }
}

struct RmiiTxToken<'a> {
    buf: &'a mut [u8],
    tx_frames: &'a mut u32,
    tx_buf_has_once: &'a mut bool,
    fast_arm: &'a mut Option<http::FastXipArm>,
    fast_ready: &'a mut Option<FastXipReady>,
    suppress_rst: &'a mut Option<([u8; 4], u16)>,
}

impl<'a> TxToken for RmiiTxToken<'a> {
    fn consume<R, F>(self, len: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        let n = len.min(1518);
        let res = f(&mut self.buf[..n]);
        if n >= 14 {
            // Suppress smoltcp's single RST after our `.text.hot` XIP stream already sent FIN/ACK
            if let Some((sip, sport)) = *self.suppress_rst {
                if n >= 54
                    && self.buf[12] == 0x08
                    && self.buf[13] == 0x00
                    && self.buf[23] == 6
                    && self.buf[30..34] == sip
                    && u16::from_be_bytes([self.buf[36], self.buf[37]]) == sport
                    && (self.buf[47] & 0x04) != 0
                {
                    *self.suppress_rst = None;
                    return res;
                }
            }

            *self.tx_buf_has_once = false;
            unsafe {
                let t0 = cycles();
                while (read_volatile(NIC_STATUS) & 1) != 0 {
                    if cycles().wrapping_sub(t0) > 25_000_000 {
                        return res;
                    }
                }
                // 32-bit word writes into hardware TX BRAM (4x faster than byte writes)
                let words = n >> 2;
                for w in 0..words {
                    let off = w << 2;
                    let word = u32::from_le_bytes([
                        self.buf[off],
                        self.buf[off + 1],
                        self.buf[off + 2],
                        self.buf[off + 3],
                    ]);
                    write_volatile(NIC_TXBUF32.add(w), word);
                }
                for i in (words << 2)..n {
                    write_volatile(NIC_TXBUF.add(i), self.buf[i]);
                }
                write_volatile(NIC_TX_CTRL, n as u32);
            }
            *self.tx_frames = self.tx_frames.wrapping_add(1);

            // Latch TCP SEQ/ACK/MAC from the outgoing HTTP 200 header for `.text.hot` handoff
            if let Some(arm) = *self.fast_arm {
                if n >= 54 + arm.hdr_len
                    && self.buf[12] == 0x08
                    && self.buf[13] == 0x00
                    && self.buf[23] == 6
                    && self.buf[30..34] == arm.peer_ip
                    && u16::from_be_bytes([self.buf[36], self.buf[37]]) == arm.peer_port
                    && (self.buf[47] & 0x07) == 0
                {
                    let ip_hdr_len = ((self.buf[14] & 0x0F) as usize) * 4;
                    let tcp_hdr_len = ((self.buf[14 + ip_hdr_len + 12] >> 4) as usize) * 4;
                    let ip_tot_len = u16::from_be_bytes([self.buf[16], self.buf[17]]) as usize;
                    let payload_len = ip_tot_len.saturating_sub(ip_hdr_len + tcp_hdr_len);
                    if payload_len >= arm.hdr_len {
                        let seq = u32::from_be_bytes([
                            self.buf[14 + ip_hdr_len + 4],
                            self.buf[14 + ip_hdr_len + 5],
                            self.buf[14 + ip_hdr_len + 6],
                            self.buf[14 + ip_hdr_len + 7],
                        ]);
                        let ack = u32::from_be_bytes([
                            self.buf[14 + ip_hdr_len + 8],
                            self.buf[14 + ip_hdr_len + 9],
                            self.buf[14 + ip_hdr_len + 10],
                            self.buf[14 + ip_hdr_len + 11],
                        ]);
                        let mut pmac = [0u8; 6];
                        pmac.copy_from_slice(&self.buf[0..6]);
                        *self.fast_arm = None;
                        *self.fast_ready = Some(FastXipReady {
                            slot_idx: arm.slot_idx,
                            peer_mac: pmac,
                            peer_ip: arm.peer_ip,
                            peer_port: arm.peer_port,
                            base_seq: seq.wrapping_add(payload_len as u32),
                            peer_ack: ack,
                            xip_base: arm.xip_base,
                            xip_len: arm.xip_len,
                        });
                    }
                }
            }
        }
        res
    }
}

impl Device for RmiiNic {
    type RxToken<'a> = RmiiRxToken;
    type TxToken<'a> = RmiiTxToken<'a>;

    fn receive(&mut self, _timestamp: Instant) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        // Intercept any UDP :5346 Protocol 9 frames before smoltcp can consume/drop them.
        // Check rx_ready first so a frame arriving mid-call cannot bypass drain_p9_fast().
        unsafe {
            if (read_volatile(NIC_STATUS) & 2) == 0 {
                return None;
            }
            let _ = self.drain_p9_fast();
            if (read_volatile(NIC_STATUS) & 2) == 0 {
                return None;
            }
            let len = (read_volatile(NIC_RX_LEN) as usize).min(1536);
            self.rx_frames = self.rx_frames.wrapping_add(1);
            Some((
                RmiiRxToken { len },
                RmiiTxToken {
                    buf: &mut self.tx_buf,
                    tx_frames: &mut self.tx_frames,
                    tx_buf_has_once: &mut self.tx_buf_has_once,
                    fast_arm: &mut self.fast_arm,
                    fast_ready: &mut self.fast_ready,
                    suppress_rst: &mut self.suppress_rst,
                },
            ))
        }
    }

    fn transmit(&mut self, _timestamp: Instant) -> Option<Self::TxToken<'_>> {
        Some(RmiiTxToken {
            buf: &mut self.tx_buf,
            tx_frames: &mut self.tx_frames,
            tx_buf_has_once: &mut self.tx_buf_has_once,
            fast_arm: &mut self.fast_arm,
            fast_ready: &mut self.fast_ready,
            suppress_rst: &mut self.suppress_rst,
        })
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ethernet;
        caps.max_transmission_unit = 1514;
        caps.max_burst_size = Some(4);
        caps
    }
}

fn print_status(nic: &RmiiNic, http_reqs: u32, phy_addr: Option<u8>, link_up: bool) {
    let (hits, misses) = icache_stats();
    let total = hits.saturating_add(misses);
    let hit_pct = if total > 0 {
        let miss_pct = (misses.min(40_000_000) * 100) / total;
        100u32.saturating_sub(miss_pct)
    } else {
        0
    };
    let rx_stats = unsafe { read_volatile(NIC_RX_STATS) };
    let drops = rx_stats >> 16;
    let crc_err = rx_stats & 0xFFFF;
    let secs = (cycles() / clk_hz().max(1) as u64) as u32;
    let ddr_stat = unsafe { read_volatile(SYS_DDR_STAT) };
    uprintln!(
        "[STAT] up={}s ip={}.{}.{}.{}({}) link={} phy={:?} ddr={:x} rx={} tx={} http={} p9={}/{}/{} crc_err={} drop={}",
        secs,
        nic.ip[0], nic.ip[1], nic.ip[2], nic.ip[3],
        if nic.dhcp_bound { "dhcp" } else { "static" },
        if link_up { "UP" } else { "DOWN" },
        phy_addr,
        ddr_stat,
        nic.rx_frames, nic.tx_frames, http_reqs, nic.p9_ok, nic.p9_err, nic.p9_replay,
        crc_err, drops
    );
    uprintln!(
        "[XIP ] I-Cache hits={} misses={} ({}% hit rate)",
        hits, misses, hit_pct
    );
}

// Static smoltcp socket buffers (4 concurrent HTTP/WS sockets; large XIP assets bypass smoltcp via .text.hot)
static mut TCP_RX_0: [u8; 256] = [0; 256];
static mut TCP_TX_0: [u8; 512] = [0; 512];
static mut TCP_RX_1: [u8; 256] = [0; 256];
static mut TCP_TX_1: [u8; 512] = [0; 512];
static mut TCP_RX_2: [u8; 256] = [0; 256];
static mut TCP_TX_2: [u8; 512] = [0; 512];
static mut TCP_RX_3: [u8; 256] = [0; 256];
static mut TCP_TX_3: [u8; 512] = [0; 512];
static mut SD_STATUS: sd::SdRuntimeStatus = sd::SdRuntimeStatus::new();

#[inline(never)]
unsafe fn sniff_rxbuf_p9(len: usize) {
    let n = len.min(137);
    let mut tmp = [0u8; 137];
    for (i, slot) in tmp[..n].iter_mut().enumerate() {
        *slot = unsafe { read_volatile(NIC_RXBUF.add(P9_HDR_OFF + i)) };
    }
    let sd_status = unsafe { &mut *core::ptr::addr_of_mut!(SD_STATUS) };
    sd::sniff_p9_command(&tmp[..n], sd_status);
}

static mut HTTP_SLOTS: [http::HttpSlot; http::NUM_HTTP_SOCKETS] = [
    http::HttpSlot::new(),
    http::HttpSlot::new(),
    http::HttpSlot::new(),
    http::HttpSlot::new(),
];
static mut NIC_STATE: RmiiNic = RmiiNic::new();

// -----------------------------------------------------------------------------
// Main Entry Point
// -----------------------------------------------------------------------------
#[unsafe(no_mangle)]
pub extern "C" fn rust_main() -> ! {
    set_led(1);
    uprintln!("\n=== NORbert 20K RV32IM XIP + smoltcp + WebSocket P9 ===");
    uprintln!(
        "clk={} Hz  MAC={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        clk_hz(),
        OUR_MAC[0], OUR_MAC[1], OUR_MAC[2], OUR_MAC[3], OUR_MAC[4], OUR_MAC[5]
    );

    let hz = clk_hz().max(1) as u64;
    let t_boot = cycles();
    while cycles().wrapping_sub(t_boot) < hz / 10 {}

    // Wait briefly for DDR3 init before applying SD card defaults on reset
    let t_ddr = cycles();
    let mut ddr_ready = false;
    loop {
        if (unsafe { read_volatile(SYS_DDR_STAT) } & 1) != 0 {
            ddr_ready = true;
            break;
        }
        if cycles().wrapping_sub(t_ddr) >= hz * 2 {
            uprintln!("[DDR] init timeout before SD load");
            break;
        }
    }

    {
        let sd_status = unsafe { &mut *core::ptr::addr_of_mut!(SD_STATUS) };
        if !ddr_ready {
            sd_status.last_error = "ddr timeout";
            uprintln!("[SD] skipping boot defaults (DDR3 not ready)");
        } else if sd::card_present() {
            uprintln!("[SD] card detected, applying defaults...");
            match sd::apply_sd_defaults(sd_status, false) {
                Ok(bytes) => uprintln!(
                    "[SD] loaded {} B (chip='{}', img='{}' @ 0x{:08x})",
                    bytes,
                    sd_status.active_cfg.chip_name_str(),
                    sd_status.active_cfg.image_filename_str(),
                    sd_status.active_cfg.image_offset.get(),
                ),
                Err(e) => uprintln!("[SD] boot defaults skipped: {}", e),
            }
        } else {
            uprintln!("[SD] no card present");
        }
    }

    let mut phy_addr = match probe_phy() {
        Some((addr, id1, id2)) => {
            uprintln!("[PHY] detected at addr {} (ID={:04x}:{:04x})", addr, id1, id2);
            configure_phy_100fd(addr);
            print_phy_regs(addr);
            Some(addr)
        }
        None => {
            uprintln!("[PHY] no MDIO PHY responded on 0..31");
            None
        }
    };

    let nic = unsafe { &mut *core::ptr::addr_of_mut!(NIC_STATE) };

    let mut cfg = Config::new(HardwareAddress::Ethernet(EthernetAddress(OUR_MAC)));
    cfg.random_seed = cycles();
    let mut iface = Interface::new(cfg, nic, Instant::from_millis(0));
    iface.update_ip_addrs(|addrs| {
        let _ = addrs.push(IpCidr::Ipv4(Ipv4Cidr::new(
            Ipv4Address::from_octets(FALLBACK_IP),
            24,
        )));
    });

    let mut sock_storage: [SocketStorage; 5] = Default::default();
    let mut sockets = SocketSet::new(&mut sock_storage[..]);

    let dhcp_handle = sockets.add(dhcpv4::Socket::new());
    let tcp_handles = unsafe {
        let mut s0 = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_RX_0) as &mut [u8]),
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_TX_0) as &mut [u8]),
        );
        let mut s1 = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_RX_1) as &mut [u8]),
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_TX_1) as &mut [u8]),
        );
        let mut s2 = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_RX_2) as &mut [u8]),
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_TX_2) as &mut [u8]),
        );
        let mut s3 = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_RX_3) as &mut [u8]),
            tcp::SocketBuffer::new(&mut *core::ptr::addr_of_mut!(TCP_TX_3) as &mut [u8]),
        );
        for s in [&mut s0, &mut s1, &mut s2, &mut s3] {
            s.set_timeout(Some(smoltcp::time::Duration::from_secs(30)));
        }
        [
            sockets.add(s0),
            sockets.add(s1),
            sockets.add(s2),
            sockets.add(s3),
        ]
    };

    let mut last_poll = cycles();
    let mut link_up = false;
    let mut heartbeat = 0u32;
    let mut http_reqs = 0u32;
    let mut ws_owner: Option<usize> = None;

    uprintln!(
        "[HTTP] Web UI + WS(/ws) on http://{}.{}.{}.{}/",
        nic.ip[0], nic.ip[1], nic.ip[2], nic.ip[3]
    );
    uprintln!("[UART] commands: [s]tatus [p]hy [d]hcp [f]lush-icache [r]eload-sd [w]rite-sd [h]elp");

    loop {
        nic.ws_active = ws_owner.is_some();

        // 1. Hot path FIRST: drain all consecutive Protocol 9 UDP :5346 packets in `.text.hot`
        if unsafe { (read_volatile(NIC_STATUS) & 2) != 0 } {
            let _ = nic.drain_p9_fast();
        }

        // 2. Poll smoltcp (ARP, ICMP, DHCPv4, TCP HTTP + WebSocket /ws)
        let now_cyc = cycles();
        let now_ms = Instant::from_millis((now_cyc.saturating_mul(1000) / hz) as i64);
        iface.poll(now_ms, nic, &mut sockets);

        // 2b. Once the peer has ACKed smoltcp's HTTP 200 header (`send_queue() == 0`),
        //     stream the large XIP asset in `.text.hot` (~1.2 MiB/s), then free the socket.
        if let Some(st) = nic.fast_ready {
            let hdr_acked = {
                let sock = sockets.get_mut::<tcp::Socket>(tcp_handles[st.slot_idx]);
                sock.send_queue() == 0
            };
            if hdr_acked {
                nic.fast_ready = None;
                let clean = nic.run_xip_tcp_stream(st, hz);
                if clean {
                    nic.suppress_rst = Some((st.peer_ip, st.peer_port));
                }
                let sock = sockets.get_mut::<tcp::Socket>(tcp_handles[st.slot_idx]);
                sock.abort();
                let slots = unsafe { &mut *core::ptr::addr_of_mut!(HTTP_SLOTS) };
                slots[st.slot_idx].reset();
                // Flush suppressed RST (if clean) or real RST (if aborted) and re-listen
                iface.poll(now_ms, nic, &mut sockets);
                nic.suppress_rst = None;
                let sock = sockets.get_mut::<tcp::Socket>(tcp_handles[st.slot_idx]);
                let _ = sock.listen(http::HTTP_PORT);
            }
        }

        // 3. Handle DHCPv4 state changes
        if let Some(ev) = sockets.get_mut::<dhcpv4::Socket>(dhcp_handle).poll() {
            match ev {
                dhcpv4::Event::Configured(config) => {
                    let ip = config.address.address().octets();
                    nic.ip = ip;
                    nic.dhcp_bound = true;
                    iface.update_ip_addrs(|addrs| {
                        addrs.clear();
                        let _ = addrs.push(IpCidr::Ipv4(config.address));
                    });
                    if let Some(router) = config.router {
                        let _ = iface.routes_mut().add_default_ipv4_route(router);
                    }
                    uprintln!("[DHCP] BOUND IP = {}.{}.{}.{}", ip[0], ip[1], ip[2], ip[3]);
                }
                dhcpv4::Event::Deconfigured => {
                    if nic.dhcp_bound {
                        nic.ip = FALLBACK_IP;
                        nic.dhcp_bound = false;
                        iface.routes_mut().remove_default_ipv4_route();
                        iface.update_ip_addrs(|addrs| {
                            addrs.clear();
                            let _ = addrs.push(IpCidr::Ipv4(Ipv4Cidr::new(
                                Ipv4Address::from_octets(FALLBACK_IP),
                                24,
                            )));
                        });
                        uprintln!("[DHCP] lease lost, fallback 192.168.1.200");
                    }
                }
            }
        }

        // 4. Service HTTP static bundle & WebSocket /ws sockets
        let slots = unsafe { &mut *core::ptr::addr_of_mut!(HTTP_SLOTS) };
        for (i, &h) in tcp_handles.iter().enumerate() {
            let fast_arm_busy = nic.fast_arm.is_some() || nic.fast_ready.is_some();
            let api_sys_busy = slots
                .iter()
                .enumerate()
                .any(|(j, s)| j != i && s.is_sending_api_sys());
            let sd_cfg_busy = slots
                .iter()
                .enumerate()
                .any(|(j, s)| j != i && s.is_sending_sd_cfg());
            let sock = sockets.get_mut::<tcp::Socket>(h);
            let sd_status = unsafe { &mut *core::ptr::addr_of_mut!(SD_STATUS) };
            if let Some(arm) = slots[i].poll(
                i,
                sock,
                now_ms.total_millis(),
                fast_arm_busy,
                api_sys_busy,
                sd_cfg_busy,
                &mut ws_owner,
                &mut http_reqs,
                sd_status,
                |reqs| {
                let (hits, misses) = icache_stats();
                let total = hits.saturating_add(misses);
                let hit_pct = if total > 0 {
                    100u32.saturating_sub((misses.min(40_000_000) * 100) / total)
                } else {
                    0
                };
                let rx_stats = unsafe { read_volatile(NIC_RX_STATS) };
                let ddr_stat = unsafe { read_volatile(SYS_DDR_STAT) };
                let led = unsafe { read_volatile(SYS_LED) } & 0xF;
                http::SysSnapshot {
                    uptime_s: (cycles() / hz) as u32,
                    clk_hz: hz as u32,
                    ip: nic.ip,
                    mac: OUR_MAC,
                    dhcp_bound: nic.dhcp_bound,
                    link_up,
                    ddr_stat,
                    rx_frames: nic.rx_frames,
                    tx_frames: nic.tx_frames,
                    crc_err: rx_stats & 0xFFFF,
                    rx_drops: rx_stats >> 16,
                    http_reqs: reqs,
                    p9_ok: nic.p9_ok,
                    p9_err: nic.p9_err,
                    p9_replay: nic.p9_replay,
                    icache_hits: hits,
                    icache_misses: misses,
                    icache_hit_pct: hit_pct,
                    led,
                }
            }) {
                nic.fast_arm = Some(arm);
            }
            // If a FastXipPending slot timed out or closed, clear any orphaned fast handoff
            // so other large assets are never stranded waiting on fast_arm_busy.
            if !slots[i].is_fast_xip_pending() {
                if nic.fast_arm.map(|a| a.slot_idx == i).unwrap_or(false) {
                    nic.fast_arm = None;
                }
                if nic.fast_ready.map(|s| s.slot_idx == i).unwrap_or(false) {
                    nic.fast_ready = None;
                }
            }
        }

        // 5. Poll UART debug commands
        if let Some(ch) = Uart::try_get_byte() {
            match ch {
                b's' | b'S' => print_status(nic, http_reqs, phy_addr, link_up),
                b'p' | b'P' => {
                    if phy_addr.is_none() {
                        if let Some((addr, id1, id2)) = probe_phy() {
                            uprintln!("[PHY] detected at addr {} (ID={:04x}:{:04x})", addr, id1, id2);
                            phy_addr = Some(addr);
                        }
                    }
                    if let Some(phy) = phy_addr {
                        print_phy_regs(phy);
                    } else {
                        uprintln!("[PHY] none");
                    }
                }
                b'd' | b'D' => {
                    uprintln!("[DHCP] resetting client...");
                    sockets.get_mut::<dhcpv4::Socket>(dhcp_handle).reset();
                }
                b'f' | b'F' => {
                    unsafe { core::arch::asm!("fence.i") };
                    uprintln!("[XIP] I-Cache flushed");
                    print_status(nic, http_reqs, phy_addr, link_up);
                }
                b'r' | b'R' => {
                    if slots.iter().any(|s| s.is_sending_sd_cfg()) {
                        uprintln!("[SD] busy (HTTP SD request in progress)");
                    } else {
                        let sd_status = unsafe { &mut *core::ptr::addr_of_mut!(SD_STATUS) };
                        match sd::apply_sd_defaults(sd_status, ws_owner.is_some()) {
                            Ok(bytes) => uprintln!("[SD] reloaded {} B", bytes),
                            Err(e) => uprintln!("[SD] reload failed: {}", e),
                        }
                    }
                }
                b'w' | b'W' => {
                    if slots.iter().any(|s| s.is_sending_sd_cfg()) {
                        uprintln!("[SD] busy (HTTP SD request in progress)");
                    } else {
                        let sd_status = unsafe { &mut *core::ptr::addr_of_mut!(SD_STATUS) };
                        match sd::save_sd_defaults(None, sd_status, ws_owner.is_some()) {
                            Ok(bytes) => uprintln!("[SD] saved {} B", bytes),
                            Err(e) => uprintln!("[SD] save failed: {}", e),
                        }
                    }
                }
                b'h' | b'H' | b'?' => {
                    uprintln!("Commands: s=status, p=phy, d=dhcp, f=flush-icache, r=reload-sd, w=save-sd, h=help");
                }
                _ => {}
            }
        }

        // 6. Periodic 1 Hz PHY link check & heartbeat LED
        if now_cyc.wrapping_sub(last_poll) >= hz {
            last_poll = now_cyc;
            heartbeat ^= 1;

            if let Some(phy) = phy_addr {
                let _ = mdio_read(phy, 1);
                let bmsr = mdio_read(phy, 1);
                let new_link = (bmsr & 0x0004) != 0;
                if new_link != link_up {
                    link_up = new_link;
                    uprintln!("[PHY] link {}", if link_up { "UP" } else { "DOWN" });
                    if link_up {
                        print_phy_regs(phy);
                        sockets.get_mut::<dhcpv4::Socket>(dhcp_handle).reset();
                    }
                }
            }

            set_led((heartbeat & 1) | ((link_up as u32) << 1));
        }
    }
}
