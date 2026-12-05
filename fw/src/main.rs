#![no_std]
#![no_main]

use core::arch::global_asm;
use core::fmt::{self, Write};
use core::panic::PanicInfo;
use core::ptr::{read_volatile, write_volatile};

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
const DHCP_XID: [u8; 4] = [0x4E, 0x4F, 0x52, 0x20];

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
// RMII NIC + MDIO Driver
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

fn nic_send(frame: &[u8]) {
    let len = frame.len().min(1518);
    if len < 14 {
        return;
    }
    unsafe {
        while (read_volatile(NIC_STATUS) & 1) != 0 {}
        for (i, &b) in frame[..len].iter().enumerate() {
            write_volatile(NIC_TXBUF.add(i), b);
        }
        write_volatile(NIC_TX_CTRL, len as u32);
    }
}

fn nic_recv(buf: &mut [u8]) -> Option<usize> {
    unsafe {
        if (read_volatile(NIC_STATUS) & 2) == 0 {
            return None;
        }
        let len = (read_volatile(NIC_RX_LEN) as usize).min(buf.len());
        for i in 0..len {
            buf[i] = read_volatile(NIC_RXBUF.add(i));
        }
        // ACK and advance ping-pong bank
        write_volatile(NIC_RX_LEN, 1);
        Some(len)
    }
}

// -----------------------------------------------------------------------------
// Networking Helpers (Checksum, ARP, IPv4, ICMP, UDP, DHCP)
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

fn get_be16(buf: &[u8], off: usize) -> u16 {
    u16::from_be_bytes([buf[off], buf[off + 1]])
}

struct NetState {
    ip: [u8; 4],
    dhcp_bound: bool,
    dhcp_server: [u8; 4],
    rx_frames: u32,
    tx_frames: u32,
    arp_replies: u32,
    icmp_replies: u32,
    udp_replies: u32,
    p9_ok: u32,
    p9_err: u32,
    p9_replay: u32,
    // At-most-once replay tracking (keyed by peer IP + UDP port + seq)
    once_valid: bool,
    once_ip: [u8; 4],
    once_port: u16,
    once_seq: u16,
    once_tx_len: usize,
    tx_buf_has_once: bool,
}

impl NetState {
    const fn new() -> Self {
        Self {
            ip: [192, 168, 1, 200], // Fallback static IP until DHCP binds
            dhcp_bound: false,
            dhcp_server: [0, 0, 0, 0],
            rx_frames: 0,
            tx_frames: 0,
            arp_replies: 0,
            icmp_replies: 0,
            udp_replies: 0,
            p9_ok: 0,
            p9_err: 0,
            p9_replay: 0,
            once_valid: false,
            once_ip: [0; 4],
            once_port: 0,
            once_seq: 0,
            once_tx_len: 0,
            tx_buf_has_once: false,
        }
    }

    /// Zero-copy fast path for NORbert Protocol 9 UDP datagrams (port 5346).
    /// Returns true if the current RX bank was handled and released.
    fn try_handle_p9_fast(&mut self) -> bool {
        unsafe {
            if (read_volatile(NIC_STATUS) & 2) == 0 {
                return false;
            }
            let frame_len = read_volatile(NIC_RX_LEN) as usize;
            if frame_len < P9_HDR_OFF {
                return false;
            }

            // Peek first 52 bytes (13 words) directly from NIC_RXBUF
            let mut hdr = [0u8; 52];
            for w in 0..13usize {
                let v = read_volatile(NIC_RXBUF32.add(w));
                let b = v.to_le_bytes();
                hdr[w * 4..w * 4 + 4].copy_from_slice(&b);
            }

            // Fast filter: IPv4, IHL=5, non-fragmented, UDP, dst_port=5346, magic=0x4E
            if hdr[12] != 0x08
                || hdr[13] != 0x00
                || hdr[14] != 0x45
                || (get_be16(&hdr, 20) & 0x3FFF) != 0
                || hdr[23] != 17
                || get_be16(&hdr, 36) != P9_UDP_PORT
                || hdr[42] != P9_MAGIC_VER
            {
                return false;
            }

            // Must target our IP
            if hdr[30..34] != self.ip {
                return false;
            }

            self.rx_frames += 1;
            let udp_len = get_be16(&hdr, 38) as usize;
            if udp_len < 16 || 34 + udp_len > frame_len {
                write_volatile(NIC_RX_LEN, 1);
                self.p9_err += 1;
                return true;
            }

            let p9_req_len = udp_len - 16;
            let flags = hdr[43];
            let seq = u16::from_le_bytes([hdr[44], hdr[45]]);
            let mut resp_len = u16::from_le_bytes([hdr[46], hdr[47]]) as usize;
            let term_a0 = (flags & P9_FLAG_TERM_A0) != 0;
            let once = (flags & P9_FLAG_ONCE) != 0;

            if term_a0 {
                resp_len = P9_MAX_PAYLOAD;
            } else if resp_len > P9_MAX_PAYLOAD {
                write_volatile(NIC_RX_LEN, 1);
                self.p9_err += 1;
                return true;
            }

            // At-most-once duplicate check (keyed by peer IP + UDP src port + seq)
            let peer_ip = [hdr[26], hdr[27], hdr[28], hdr[29]];
            let peer_port = get_be16(&hdr, 34);
            if once
                && self.once_valid
                && seq == self.once_seq
                && peer_ip == self.once_ip
                && peer_port == self.once_port
            {
                write_volatile(NIC_RX_LEN, 1);
                if self.tx_buf_has_once {
                    while (read_volatile(NIC_STATUS) & 1) != 0 {}
                    // Bit 31: replay previous TX bank without flipping tx_cpu_bank
                    write_volatile(NIC_TX_CTRL, (1u32 << 31) | (self.once_tx_len as u32));
                    self.tx_frames += 1;
                    self.p9_replay += 1;
                    return true;
                } else {
                    // TX buffer was clobbered by ARP/ICMP/etc; report LOST (status=2)
                    self.send_p9_header_only(&hdr, flags, seq, 2);
                    self.p9_err += 1;
                    return true;
                }
            }

            // Wait for any previous Ethernet TX to finish before writing NIC_TXBUF
            while (read_volatile(NIC_STATUS) & 1) != 0 {}
            self.tx_buf_has_once = false;

            // Stream RX payload -> glue Port 0 and capture reply -> NIC_TXBUF[50..]
            write_volatile(
                P9_RX_CFG,
                ((p9_req_len as u32) << 16) | (P9_HDR_OFF as u32),
            );
            write_volatile(
                P9_TX_CFG,
                ((resp_len as u32) << 16) | (P9_HDR_OFF as u32),
            );
            write_volatile(P9_CTRL_STAT, 1u32 | if term_a0 { 4u32 } else { 0u32 });

            let stat = loop {
                let s = read_volatile(P9_CTRL_STAT);
                if (s & 2) != 0 {
                    break s;
                }
            };

            // Release RX bank as soon as streamer finishes
            write_volatile(NIC_RX_LEN, 1);

            let timed_out = (stat & 4) != 0;
            let tx_cap = ((stat >> 16) & 0x7FF) as usize;
            let status: u16 = if timed_out { 1 } else { 0 };
            let total_len = P9_HDR_OFF + tx_cap;

            // Build 50-byte reply header directly in NIC_TXBUF[0..50]
            self.write_p9_tx_header(&hdr, flags, seq, tx_cap as u16, status);
            write_volatile(NIC_TX_CTRL, total_len as u32);
            self.tx_frames += 1;

            if timed_out {
                self.p9_err += 1;
            } else {
                self.p9_ok += 1;
                if once {
                    self.once_valid = true;
                    self.once_ip = peer_ip;
                    self.once_port = peer_port;
                    self.once_seq = seq;
                    self.once_tx_len = total_len;
                    self.tx_buf_has_once = true;
                }
            }
            true
        }
    }

    fn write_p9_tx_header(
        &self,
        rx_hdr: &[u8; 52],
        flags: u8,
        seq: u16,
        resp_len: u16,
        status: u16,
    ) {
        let mut out = [0u8; 52];
        // Ethernet header: swap dst/src
        out[0..6].copy_from_slice(&rx_hdr[6..12]);
        out[6..12].copy_from_slice(&OUR_MAC);
        out[12] = 0x08;
        out[13] = 0x00;

        // IPv4 header
        let udp_len = (16 + resp_len) as u16;
        let ip_len = 20 + udp_len;
        out[14] = 0x45;
        put_be16(&mut out, 16, ip_len);
        out[22] = 64;
        out[23] = 17;
        out[26..30].copy_from_slice(&self.ip);
        out[30..34].copy_from_slice(&rx_hdr[26..30]);
        let ip_csum = internet_checksum(&out[14..34]);
        put_be16(&mut out, 24, ip_csum);

        // UDP header (swap ports, checksum = 0 legal on IPv4)
        put_be16(&mut out, 34, P9_UDP_PORT);
        out[36] = rx_hdr[34];
        out[37] = rx_hdr[35];
        put_be16(&mut out, 38, udp_len);
        put_be16(&mut out, 40, 0);

        // 8-byte NORbert UDP envelope
        out[42] = P9_MAGIC_VER;
        out[43] = flags;
        out[44..46].copy_from_slice(&seq.to_le_bytes());
        out[46..48].copy_from_slice(&resp_len.to_le_bytes());
        out[48..50].copy_from_slice(&status.to_le_bytes());

        unsafe {
            // Write first 48 bytes as 12 x 32-bit words, then bytes 48..49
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
        }
    }

    fn send_p9_header_only(&mut self, rx_hdr: &[u8; 52], flags: u8, seq: u16, status: u16) {
        unsafe {
            while (read_volatile(NIC_STATUS) & 1) != 0 {}
            self.write_p9_tx_header(rx_hdr, flags, seq, 0, status);
            write_volatile(NIC_TX_CTRL, P9_HDR_OFF as u32);
        }
        self.tx_frames += 1;
    }

    fn send_dhcp(&mut self, msg_type: u8, req_ip: Option<[u8; 4]>, server_ip: Option<[u8; 4]>) {
        let mut pkt = [0u8; 342];
        // Ethernet header (broadcast)
        pkt[0..6].copy_from_slice(&[0xFF; 6]);
        pkt[6..12].copy_from_slice(&OUR_MAC);
        put_be16(&mut pkt, 12, 0x0800);

        // BOOTP/DHCP payload starts at offset 42 (14 Eth + 20 IP + 8 UDP)
        let d = 42;
        pkt[d] = 1; // BOOTREQUEST
        pkt[d + 1] = 1; // Ethernet
        pkt[d + 2] = 6; // MAC len
        pkt[d + 4..d + 8].copy_from_slice(&DHCP_XID);
        put_be16(&mut pkt, d + 10, 0x8000); // Broadcast flag
        pkt[d + 28..d + 34].copy_from_slice(&OUR_MAC);
        // DHCP magic cookie
        pkt[d + 236..d + 240].copy_from_slice(&[99, 130, 83, 99]);

        let mut o = d + 240;
        // Option 53: DHCP Message Type
        pkt[o] = 53;
        pkt[o + 1] = 1;
        pkt[o + 2] = msg_type;
        o += 3;

        if let Some(ip) = req_ip {
            pkt[o] = 50; // Requested IP
            pkt[o + 1] = 4;
            pkt[o + 2..o + 6].copy_from_slice(&ip);
            o += 6;
        }
        if let Some(srv) = server_ip {
            pkt[o] = 54; // Server Identifier
            pkt[o + 1] = 4;
            pkt[o + 2..o + 6].copy_from_slice(&srv);
            o += 6;
        }
        // Option 55: Parameter Request List (subnet, router)
        pkt[o] = 55;
        pkt[o + 1] = 2;
        pkt[o + 2] = 1;
        pkt[o + 3] = 3;
        o += 4;
        // End option
        pkt[o] = 255;
        o += 1;

        let total_len = o.max(300);
        let udp_len = (total_len - 34) as u16;
        let ip_len = (total_len - 14) as u16;

        // IPv4 header (offset 14..34)
        pkt[14] = 0x45;
        put_be16(&mut pkt, 16, ip_len);
        pkt[22] = 64; // TTL
        pkt[23] = 17; // UDP
        pkt[26..30].copy_from_slice(&[0, 0, 0, 0]);
        pkt[30..34].copy_from_slice(&[255, 255, 255, 255]);
        let ip_csum = internet_checksum(&pkt[14..34]);
        put_be16(&mut pkt, 24, ip_csum);

        // UDP header (offset 34..42): 68 -> 67, checksum 0 (optional for IPv4)
        put_be16(&mut pkt, 34, 68);
        put_be16(&mut pkt, 36, 67);
        put_be16(&mut pkt, 38, udp_len);
        put_be16(&mut pkt, 40, 0);

        self.tx_buf_has_once = false;
        nic_send(&pkt[..total_len]);
        self.tx_frames += 1;
    }

    fn handle_frame(&mut self, rx: &[u8], tx: &mut [u8]) {
        if rx.len() < 14 {
            return;
        }
        self.rx_frames += 1;
        let ethertype = get_be16(rx, 12);

        match ethertype {
            0x0806 => self.handle_arp(rx, tx),
            0x0800 => self.handle_ipv4(rx, tx),
            _ => {}
        }
    }

    fn handle_arp(&mut self, rx: &[u8], tx: &mut [u8]) {
        if rx.len() < 42 {
            return;
        }
        let op = get_be16(rx, 20);
        if op != 1 || rx[38..42] != self.ip {
            return;
        }

        // Build 42-byte ARP reply
        tx[0..6].copy_from_slice(&rx[6..12]);
        tx[6..12].copy_from_slice(&OUR_MAC);
        put_be16(tx, 12, 0x0806);
        put_be16(tx, 14, 1); // Ethernet
        put_be16(tx, 16, 0x0800); // IPv4
        tx[18] = 6;
        tx[19] = 4;
        put_be16(tx, 20, 2); // ARP Reply
        tx[22..28].copy_from_slice(&OUR_MAC);
        tx[28..32].copy_from_slice(&self.ip);
        tx[32..38].copy_from_slice(&rx[22..28]);
        tx[38..42].copy_from_slice(&rx[28..32]);

        nic_send(&tx[..42]);
        self.tx_frames += 1;
        self.arp_replies += 1;
        uprintln!(
            "[ARP] replied to {}.{}.{}.{}",
            rx[28], rx[29], rx[30], rx[31]
        );
    }

    fn handle_ipv4(&mut self, rx: &[u8], tx: &mut [u8]) {
        if rx.len() < 34 || (rx[14] >> 4) != 4 {
            return;
        }
        let ihl = ((rx[14] & 0x0F) as usize) * 4;
        if ihl < 20 || rx.len() < 14 + ihl {
            return;
        }
        let ip_total = get_be16(rx, 16) as usize;
        if ip_total < ihl || rx.len() < 14 + ip_total {
            return;
        }
        let proto = rx[23];
        let dst_ip = [rx[30], rx[31], rx[32], rx[33]];
        let l4 = 14 + ihl;

        // ICMP Echo Request (Ping)
        if proto == 1 && dst_ip == self.ip && ip_total >= ihl + 8 && rx[l4] == 8 && rx[l4 + 1] == 0
        {
            let frame_len = (14 + ip_total).min(tx.len());
            tx[0..6].copy_from_slice(&rx[6..12]);
            tx[6..12].copy_from_slice(&OUR_MAC);
            put_be16(tx, 12, 0x0800);
            tx[14..frame_len].copy_from_slice(&rx[14..frame_len]);

            // Swap IP src/dst, reset TTL, recompute IP checksum
            tx[22] = 64;
            tx[24] = 0;
            tx[25] = 0;
            tx[26..30].copy_from_slice(&self.ip);
            tx[30..34].copy_from_slice(&rx[26..30]);
            let ip_csum = internet_checksum(&tx[14..14 + ihl]);
            put_be16(tx, 24, ip_csum);

            // ICMP Echo Reply (type = 0)
            tx[l4] = 0;
            tx[l4 + 2] = 0;
            tx[l4 + 3] = 0;
            let icmp_csum = internet_checksum(&tx[l4..frame_len]);
            put_be16(tx, l4 + 2, icmp_csum);

            nic_send(&tx[..frame_len]);
            self.tx_frames += 1;
            self.icmp_replies += 1;
            let seq = get_be16(rx, l4 + 6);
            uprintln!(
                "[ICMP] ping reply -> {}.{}.{}.{} seq={} len={}",
                rx[26], rx[27], rx[28], rx[29], seq, frame_len
            );
            return;
        }

        // UDP
        if proto == 17 && ip_total >= ihl + 8 {
            let src_port = get_be16(rx, l4);
            let dst_port = get_be16(rx, l4 + 2);
            let udp_len = get_be16(rx, l4 + 4) as usize;
            if udp_len < 8 || l4 + udp_len > 14 + ip_total {
                return;
            }

            // DHCP reply (67 -> 68)
            if src_port == 67 && dst_port == 68 && udp_len >= 248 {
                self.handle_dhcp(&rx[l4 + 8..l4 + udp_len]);
                return;
            }

            // UDP Echo on port 9000
            if dst_port == 9000 && dst_ip == self.ip {
                let frame_len = (14 + ip_total).min(tx.len());
                tx[0..6].copy_from_slice(&rx[6..12]);
                tx[6..12].copy_from_slice(&OUR_MAC);
                put_be16(tx, 12, 0x0800);
                tx[14..frame_len].copy_from_slice(&rx[14..frame_len]);

                tx[22] = 64;
                tx[24] = 0;
                tx[25] = 0;
                tx[26..30].copy_from_slice(&self.ip);
                tx[30..34].copy_from_slice(&rx[26..30]);
                let ip_csum = internet_checksum(&tx[14..14 + ihl]);
                put_be16(tx, 24, ip_csum);

                put_be16(tx, l4, dst_port);
                put_be16(tx, l4 + 2, src_port);
                put_be16(tx, l4 + 6, 0); // UDP checksum 0

                nic_send(&tx[..frame_len]);
                self.tx_frames += 1;
                self.udp_replies += 1;
                uprintln!(
                    "[UDP] echo {}:{} ({} bytes)",
                    rx[26],
                    src_port,
                    udp_len - 8
                );
            }
        }
    }

    fn handle_dhcp(&mut self, payload: &[u8]) {
        if payload.len() < 244
            || payload[0] != 2
            || payload[4..8] != DHCP_XID
            || payload[236..240] != [99, 130, 83, 99]
        {
            return;
        }
        let yiaddr = [payload[16], payload[17], payload[18], payload[19]];
        let mut msg_type = 0u8;
        let mut server_id = [0u8; 4];

        let mut i = 240;
        while i < payload.len() {
            let opt = payload[i];
            if opt == 255 {
                break;
            }
            if opt == 0 {
                i += 1;
                continue;
            }
            if i + 1 >= payload.len() {
                break;
            }
            let len = payload[i + 1] as usize;
            if i + 2 + len > payload.len() {
                break;
            }
            if opt == 53 && len >= 1 {
                msg_type = payload[i + 2];
            } else if opt == 54 && len >= 4 {
                server_id.copy_from_slice(&payload[i + 2..i + 6]);
            }
            i += 2 + len;
        }

        if msg_type == 2 && !self.dhcp_bound {
            // DHCPOFFER -> send DHCPREQUEST
            self.dhcp_server = server_id;
            uprintln!(
                "[DHCP] OFFER {}.{}.{}.{} from {}.{}.{}.{}",
                yiaddr[0], yiaddr[1], yiaddr[2], yiaddr[3],
                server_id[0], server_id[1], server_id[2], server_id[3]
            );
            self.send_dhcp(3, Some(yiaddr), Some(server_id));
        } else if msg_type == 5 {
            // DHCPACK -> bound!
            self.ip = yiaddr;
            self.dhcp_bound = true;
            uprintln!(
                "[DHCP] BOUND IP = {}.{}.{}.{}",
                yiaddr[0], yiaddr[1], yiaddr[2], yiaddr[3]
            );
        }
    }
}

fn print_phy_regs(phy: u8) {
    let bmcr = mdio_read(phy, 0);
    let _ = mdio_read(phy, 1); // clear latched link-down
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

fn print_status(net: &NetState, phy_addr: Option<u8>, link_up: bool) {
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
        "[STAT] up={}s ip={}.{}.{}.{}({}) link={} phy={:?} ddr={:x} rx={} tx={} p9={}/{}/{} crc_err={} drop={}",
        secs,
        net.ip[0], net.ip[1], net.ip[2], net.ip[3],
        if net.dhcp_bound { "dhcp" } else { "static" },
        if link_up { "UP" } else { "DOWN" },
        phy_addr,
        ddr_stat,
        net.rx_frames, net.tx_frames, net.p9_ok, net.p9_err, net.p9_replay,
        crc_err, drops
    );
    uprintln!(
        "[XIP ] I-Cache hits={} misses={} ({}% hit rate)",
        hits, misses, hit_pct
    );
}

// -----------------------------------------------------------------------------
// Main Entry Point
// -----------------------------------------------------------------------------
#[unsafe(no_mangle)]
pub extern "C" fn rust_main() -> ! {
    set_led(1);
    uprintln!("\n=== NORbert 20K RV32IM XIP + RMII NIC ===");
    uprintln!(
        "clk={} Hz  MAC={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        clk_hz(),
        OUR_MAC[0], OUR_MAC[1], OUR_MAC[2], OUR_MAC[3], OUR_MAC[4], OUR_MAC[5]
    );

    let hz = clk_hz().max(1) as u64;
    // Wait ~100 ms for RTL8201F PHY internal startup after hardware reset
    let t_boot = cycles();
    while cycles().wrapping_sub(t_boot) < hz / 10 {}

    let mut phy_addr = match probe_phy() {
        Some((addr, id1, id2)) => {
            uprintln!("[PHY] detected at addr {} (ID={:04x}:{:04x})", addr, id1, id2);
            print_phy_regs(addr);
            Some(addr)
        }
        None => {
            uprintln!("[PHY] no MDIO PHY responded on 0..31");
            None
        }
    };

    let mut net = NetState::new();
    let mut rx_buf = [0u8; 1536];
    let mut tx_buf = [0u8; 1536];

    let mut last_poll = cycles();
    let mut last_dhcp = 0u64;
    let mut link_up = false;
    let mut heartbeat = 0u32;

    uprintln!("[UART] commands: [s]tatus [p]hy [d]hcp [f]lush-icache [h]elp");

    loop {
        // 1. Poll NIC once: zero-copy fast path for NORbert P9 (UDP 5346), slow path otherwise
        if unsafe { (read_volatile(NIC_STATUS) & 2) != 0 } {
            if !net.try_handle_p9_fast() {
                if let Some(len) = nic_recv(&mut rx_buf) {
                    net.tx_buf_has_once = false;
                    net.handle_frame(&rx_buf[..len], &mut tx_buf);
                }
            }
        }

        // 2. Poll UART debug commands
        if let Some(ch) = Uart::try_get_byte() {
            match ch {
                b's' | b'S' => print_status(&net, phy_addr, link_up),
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
                    net.dhcp_bound = false;
                    uprintln!("[DHCP] sending DISCOVER...");
                    net.send_dhcp(1, None, None);
                    last_dhcp = cycles();
                }
                b'f' | b'F' => {
                    unsafe { core::arch::asm!("fence.i") };
                    uprintln!("[XIP] I-Cache flushed");
                    print_status(&net, phy_addr, link_up);
                }
                b'h' | b'H' | b'?' => {
                    uprintln!("Commands: s=status, p=phy, d=dhcp, f=flush-icache, h=help");
                }
                _ => {}
            }
        }

        // 3. Periodic 1 Hz link & DHCP maintenance
        let now = cycles();
        if now.wrapping_sub(last_poll) >= hz {
            last_poll = now;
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
                        if !net.dhcp_bound {
                            uprintln!("[DHCP] sending DISCOVER...");
                            net.send_dhcp(1, None, None);
                            last_dhcp = now;
                        }
                    }
                }
            }

            // Retry DHCP every 4 seconds while link is up and not yet bound
            if link_up && !net.dhcp_bound && now.wrapping_sub(last_dhcp) >= hz * 4 {
                uprintln!("[DHCP] retry DISCOVER...");
                net.send_dhcp(1, None, None);
                last_dhcp = now;
            }

            set_led((heartbeat & 1) | ((link_up as u32) << 1));
        }
    }
}
