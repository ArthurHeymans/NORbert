use core::cell::Cell;
use core::ptr::{read_volatile, write_volatile};

use embedded_sdmmc::{Block, BlockCount, BlockDevice, BlockIdx, Mode, TimeSource, Timestamp, VolumeIdx, VolumeManager};
use norbert_sd_config::{
    DEFAULT_CONFIG_FILENAME, MAX_DDR_SIZE, SD_CFG_SIZE, SD_FLAG_AUTOSTART, SD_FLAG_FILL_REST,
    SD_FLAG_HAS_CHIPCONFIG, SD_FLAG_HAS_CHIPPROFILE, SD_FLAG_HAS_IMAGE, SD_FLAG_HOLD,
    SD_FLAG_LOG_ENABLE, SdDefaultsConfig,
};
use zerocopy::IntoBytes;
use zerocopy::little_endian::U32;

// -----------------------------------------------------------------------------
// MMIO Register Map (sd_spi at 0x2000_0400, eth_p9_bridge CPU_IO at 0x2000_030C)
// -----------------------------------------------------------------------------
const SD_CTRL: *mut u32 = 0x2000_0400 as *mut u32;
const SD_XFER8: *mut u32 = 0x2000_0404 as *mut u32;
const SD_XFER32: *mut u32 = 0x2000_0408 as *mut u32;
const SD_STAT: *const u32 = 0x2000_040C as *const u32;

const SYS_CLK_HZ: *const u32 = 0x2000_0114 as *const u32;
const SYS_CYCLES_LO: *const u32 = 0x2000_0100 as *const u32;
const P9_CPU_IO: *mut u32 = 0x2000_030C as *mut u32;
const P9_CPU_STAT: *const u32 = 0x2000_0310 as *const u32;

// Protocol 9 opcodes
const CMD_READ: u8 = 0x31;
const CMD_WRITE: u8 = 0x32;
const CMD_CHIPCONFIG: u8 = 0x33;
const CMD_START: u8 = 0x34;
const CMD_STOP: u8 = 0x35;
const CMD_STATUS: u8 = 0x36;
const CMD_HOLDCTL: u8 = 0x37;
const CMD_LOGCTL: u8 = 0x38;
const CMD_CHIPPROFILE: u8 = 0x3C;

// -----------------------------------------------------------------------------
// Runtime SD Status (shared with main loop & /api/sys)
// -----------------------------------------------------------------------------
pub struct SdRuntimeStatus {
    pub card_present: bool,
    pub loaded: bool,
    pub image_bytes_loaded: u32,
    pub last_error: &'static str,
    pub active_cfg: SdDefaultsConfig,
}

impl SdRuntimeStatus {
    pub const fn new() -> Self {
        Self {
            card_present: false,
            loaded: false,
            image_bytes_loaded: 0,
            last_error: "",
            active_cfg: SdDefaultsConfig::new(),
        }
    }
}

// -----------------------------------------------------------------------------
// Low-level SPI Mode 0 Master Driver
// -----------------------------------------------------------------------------
pub fn card_present() -> bool {
    unsafe { (read_volatile(SD_STAT) & 0x02) != 0 }
}

#[inline(always)]
fn sd_wait_idle() {
    unsafe {
        while (read_volatile(SD_STAT) & 0x01) != 0 {}
    }
}

#[inline(always)]
fn sd_set_ctrl(cs_n: bool, clk_div: u8) {
    sd_wait_idle();
    let val = (cs_n as u32) | ((clk_div as u32) << 8);
    unsafe {
        write_volatile(SD_CTRL, val);
    }
}

#[inline(always)]
fn sd_xfer8(tx: u8) -> u8 {
    unsafe {
        write_volatile(SD_XFER8, tx as u32);
        loop {
            let v = read_volatile(SD_XFER8);
            if (v & 0x100) == 0 {
                return (v & 0xFF) as u8;
            }
        }
    }
}

#[inline(always)]
fn sd_xfer32(tx: u32) -> u32 {
    unsafe {
        write_volatile(SD_XFER32, tx);
        while (read_volatile(SD_STAT) & 0x01) != 0 {}
        read_volatile(SD_XFER32)
    }
}

#[inline(never)]
fn sd_read_sector_512(dst: &mut [u8; 512]) {
    let mut i = 0usize;
    while i < 512 {
        let w = sd_xfer32(0xFFFF_FFFF);
        let b = w.to_be_bytes();
        dst[i] = b[0];
        dst[i + 1] = b[1];
        dst[i + 2] = b[2];
        dst[i + 3] = b[3];
        i += 4;
    }
}

#[inline(never)]
fn sd_write_sector_512(src: &[u8; 512]) {
    let mut i = 0usize;
    while i < 512 {
        let w = u32::from_be_bytes([src[i], src[i + 1], src[i + 2], src[i + 3]]);
        let _ = sd_xfer32(w);
        i += 4;
    }
}

// -----------------------------------------------------------------------------
// SD Card SPI BlockDevice
// -----------------------------------------------------------------------------
#[derive(Clone, Copy, Debug)]
pub enum SdError {
    NoCard,
    Cmd0Failed,
    InitTimeout,
    CmdFailed,
    DataTokenTimeout,
    WriteRejected,
    WriteTimeout,
    CsdFailed,
}

pub struct SdCard {
    sdhc: Cell<bool>,
    clk_div: Cell<u8>,
    num_blocks: Cell<u32>,
}

impl SdCard {
    pub fn init() -> Result<Self, SdError> {
        if !card_present() {
            return Err(SdError::NoCard);
        }

        let clk_hz = unsafe { read_volatile(SYS_CLK_HZ) }.max(100_000);
        // Target <= 400 kHz during card identification: clk_hz / (2 * (div + 1)) <= 400_000
        let init_div = ((clk_hz / 800_000).clamp(1, 255)) as u8;
        let card = Self {
            sdhc: Cell::new(false),
            clk_div: Cell::new(init_div),
            num_blocks: Cell::new(0),
        };

        // >= 74 dummy clock cycles with CS# high and MOSI high
        sd_set_ctrl(true, init_div);
        for _ in 0..10 {
            let _ = sd_xfer8(0xFF);
        }

        // CMD0: GO_IDLE_STATE (CRC = 0x95)
        let mut r1 = 0xFF;
        for _ in 0..16 {
            r1 = card.send_cmd(0, 0, 0x95);
            card.deselect();
            if r1 == 0x01 {
                break;
            }
        }
        if r1 != 0x01 {
            return Err(SdError::Cmd0Failed);
        }

        // CMD8: SEND_IF_COND (0x000001AA, CRC = 0x87) -> detect SDv2
        let r1 = card.send_cmd(8, 0x0000_01AA, 0x87);
        let is_v2 = if r1 == 0x01 {
            let r7 = card.read_u32_be();
            card.deselect();
            (r7 & 0x0FFF) == 0x01AA
        } else {
            card.deselect();
            false
        };

        // ACMD41: SD_SEND_OP_COND until card leaves idle (R1 == 0x00)
        let hcs_arg = if is_v2 { 0x4000_0000 } else { 0 };
        let mut ready = false;
        for _ in 0..2000 {
            let r55 = card.send_cmd(55, 0, 0x65);
            card.deselect();
            if r55 > 0x01 {
                continue;
            }
            let r41 = card.send_cmd(41, hcs_arg, 0x77);
            card.deselect();
            if r41 == 0x00 {
                ready = true;
                break;
            }
        }
        if !ready {
            return Err(SdError::InitTimeout);
        }

        // CMD58: READ_OCR -> check CCS bit (bit 30) for SDHC/SDXC block addressing
        if is_v2 {
            let r58 = card.send_cmd(58, 0, 0xFD);
            let ocr = card.read_u32_be();
            card.deselect();
            if r58 == 0x00 && (ocr & 0x4000_0000) != 0 {
                card.sdhc.set(true);
            }
        }

        // For SDSC (byte-addressed) cards, explicitly set 512-byte block length
        if !card.sdhc.get() {
            let r16 = card.send_cmd(16, 512, 0xFF);
            card.deselect();
            if r16 != 0x00 {
                return Err(SdError::CmdFailed);
            }
        }

        // Switch to fast SPI clock (~16.6 MHz @ 99.56 MHz: div=2, 30 ns half-period > 14 ns tODLY)
        card.clk_div.set(2);
        sd_set_ctrl(true, 2);

        // Read CSD to determine card capacity (propagate failure instead of 0 capacity)
        let blocks = card.read_csd_blocks()?;
        card.num_blocks.set(blocks);

        Ok(card)
    }

    fn select(&self) {
        sd_set_ctrl(false, self.clk_div.get());
        // Wait for card ready (MISO high)
        for _ in 0..10_000 {
            if sd_xfer8(0xFF) == 0xFF {
                break;
            }
        }
    }

    fn deselect(&self) {
        sd_set_ctrl(true, self.clk_div.get());
        let _ = sd_xfer8(0xFF);
    }

    fn send_cmd(&self, cmd: u8, arg: u32, crc: u8) -> u8 {
        self.select();
        let _ = sd_xfer8(0x40 | (cmd & 0x3F));
        let _ = sd_xfer32(arg);
        let _ = sd_xfer8(crc | 0x01);
        for _ in 0..16 {
            let r = sd_xfer8(0xFF);
            if (r & 0x80) == 0 {
                return r;
            }
        }
        0xFF
    }

    fn read_u32_be(&self) -> u32 {
        sd_xfer32(0xFFFF_FFFF)
    }

    fn wait_data_token(&self) -> Result<(), SdError> {
        // SDHC read timeout spec is 100 ms; allow ~200 ms via hardware cycle counter.
        let hz = unsafe { read_volatile(SYS_CLK_HZ) }.max(100_000);
        let timeout_cyc = (hz / 5).max(20_000);
        let start = unsafe { read_volatile(SYS_CYCLES_LO) };
        let mut iters = 0u32;
        loop {
            let b = sd_xfer8(0xFF);
            if b == 0xFE {
                return Ok(());
            }
            if b != 0xFF {
                return Err(SdError::DataTokenTimeout);
            }
            iters = iters.wrapping_add(1);
            if iters >= 2_000 {
                let now = unsafe { read_volatile(SYS_CYCLES_LO) };
                if now.wrapping_sub(start) >= timeout_cyc {
                    return Err(SdError::DataTokenTimeout);
                }
            }
        }
    }

    fn read_csd_blocks(&self) -> Result<u32, SdError> {
        let r1 = self.send_cmd(9, 0, 0xFF);
        if r1 != 0x00 {
            self.deselect();
            return Err(SdError::CsdFailed);
        }
        if self.wait_data_token().is_err() {
            self.deselect();
            return Err(SdError::CsdFailed);
        }
        let mut csd = [0u8; 16];
        for b in &mut csd {
            *b = sd_xfer8(0xFF);
        }
        let _ = sd_xfer8(0xFF);
        let _ = sd_xfer8(0xFF);
        self.deselect();

        let ver = csd[0] >> 6;
        if ver == 1 {
            // CSD v2.0 (SDHC / SDXC)
            let c_size = (((csd[7] & 0x3F) as u32) << 16)
                | ((csd[8] as u32) << 8)
                | (csd[9] as u32);
            Ok(c_size.saturating_add(1).saturating_mul(1024))
        } else if ver == 0 {
            // CSD v1.0 (SDSC)
            let read_bl_len = csd[5] & 0x0F;
            let c_size = (((csd[6] & 0x03) as u32) << 10)
                | ((csd[7] as u32) << 2)
                | ((csd[8] >> 6) as u32);
            let c_size_mult = ((csd[9] & 0x03) << 1) | (csd[10] >> 7);
            let mult = 1u32 << (c_size_mult + 2);
            let blocknr = (c_size + 1) * mult;
            let block_len = 1u32 << read_bl_len;
            Ok((blocknr * (block_len / 512)).max(1))
        } else {
            Err(SdError::CsdFailed)
        }
    }

    fn read_single_block(&self, lba: u32, dst: &mut [u8; 512]) -> Result<(), SdError> {
        let addr = if self.sdhc.get() {
            lba
        } else {
            lba.checked_mul(512).ok_or(SdError::CmdFailed)?
        };
        let r1 = self.send_cmd(17, addr, 0xFF);
        if r1 != 0x00 {
            self.deselect();
            return Err(SdError::CmdFailed);
        }
        if let Err(e) = self.wait_data_token() {
            self.deselect();
            return Err(e);
        }
        sd_read_sector_512(dst);
        let _ = sd_xfer8(0xFF);
        let _ = sd_xfer8(0xFF);
        self.deselect();
        Ok(())
    }

    fn write_single_block(&self, lba: u32, src: &[u8; 512]) -> Result<(), SdError> {
        let addr = if self.sdhc.get() {
            lba
        } else {
            lba.checked_mul(512).ok_or(SdError::CmdFailed)?
        };
        let r1 = self.send_cmd(24, addr, 0xFF);
        if r1 != 0x00 {
            self.deselect();
            return Err(SdError::CmdFailed);
        }
        let _ = sd_xfer8(0xFF);
        let _ = sd_xfer8(0xFE);
        sd_write_sector_512(src);
        let _ = sd_xfer8(0xFF);
        let _ = sd_xfer8(0xFF);
        let resp = sd_xfer8(0xFF);
        if (resp & 0x1F) != 0x05 {
            self.deselect();
            return Err(SdError::WriteRejected);
        }
        // Wait for programming busy to finish (SDXC write busy spec up to 500 ms).
        let hz = unsafe { read_volatile(SYS_CLK_HZ) }.max(100_000);
        let timeout_cyc = (hz / 2).max(50_000);
        let start = unsafe { read_volatile(SYS_CYCLES_LO) };
        let mut iters = 0u32;
        let mut ok = false;
        loop {
            if sd_xfer8(0xFF) != 0x00 {
                ok = true;
                break;
            }
            iters = iters.wrapping_add(1);
            if iters >= 5_000 {
                let now = unsafe { read_volatile(SYS_CYCLES_LO) };
                if now.wrapping_sub(start) >= timeout_cyc {
                    break;
                }
            }
        }
        self.deselect();
        if ok {
            Ok(())
        } else {
            Err(SdError::WriteTimeout)
        }
    }
}

impl BlockDevice for SdCard {
    type Error = SdError;

    fn read(
        &self,
        blocks: &mut [Block],
        start_block_idx: BlockIdx,
        _reason: &str,
    ) -> Result<(), Self::Error> {
        let mut lba = start_block_idx.0;
        for blk in blocks.iter_mut() {
            self.read_single_block(lba, &mut blk.contents)?;
            lba = lba.wrapping_add(1);
        }
        Ok(())
    }

    fn write(&self, blocks: &[Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
        let mut lba = start_block_idx.0;
        for blk in blocks.iter() {
            self.write_single_block(lba, &blk.contents)?;
            lba = lba.wrapping_add(1);
        }
        Ok(())
    }

    fn num_blocks(&self) -> Result<BlockCount, Self::Error> {
        Ok(BlockCount(self.num_blocks.get()))
    }
}

struct DummyTimeSource;

impl TimeSource for DummyTimeSource {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp::from_calendar(2026, 1, 1, 0, 0, 0).unwrap()
    }
}

/// Pre-validate MBR + partition 0 FAT BPB before passing to `embedded-sdmmc`
/// so a malformed card with `sectors_per_cluster == 0` cannot trigger a divide-by-zero panic.
#[inline(never)]
fn prevalidate_fat_bpb(sd: &SdCard, sec: &mut [u8; 512]) -> Result<(), &'static str> {
    sd.read_single_block(0, sec).map_err(|_| "fat mount")?;
    if sec[510] != 0x55 || sec[511] != 0xAA {
        return Err("fat mount");
    }
    let part_type = sec[446 + 4];
    if !matches!(part_type, 0x01 | 0x04 | 0x06 | 0x0B | 0x0C | 0x0E) {
        return Err("fat mount");
    }
    let start_lba = u32::from_le_bytes([sec[454], sec[455], sec[456], sec[457]]);
    let part_secs = u32::from_le_bytes([sec[458], sec[459], sec[460], sec[461]]);
    if start_lba == 0 || part_secs == 0 {
        return Err("fat mount");
    }
    sd.read_single_block(start_lba, sec).map_err(|_| "fat mount")?;
    if sec[510] != 0x55 || sec[511] != 0xAA {
        return Err("fat mount");
    }
    let bps = u16::from_le_bytes([sec[11], sec[12]]);
    let spc = sec[13];
    let rsvd = u16::from_le_bytes([sec[14], sec[15]]);
    let num_fats = sec[16];
    let fat16_sz = u16::from_le_bytes([sec[22], sec[23]]);
    let fat32_sz = u32::from_le_bytes([sec[36], sec[37], sec[38], sec[39]]);
    if bps != 512 || spc == 0 || !spc.is_power_of_two() || rsvd == 0 || num_fats == 0 || (fat16_sz == 0 && fat32_sz == 0) {
        return Err("fat bpb");
    }
    Ok(())
}

// -----------------------------------------------------------------------------
// Direct CPU Protocol 9 Helpers (via eth_p9_bridge CPU_IO @ 0x2000_030C)
// -----------------------------------------------------------------------------
#[inline(always)]
fn p9_acquire() {
    // [8]=flush FIFO, [9]=abort stale Port 0 command, [10]=enable CPU reply capture
    unsafe {
        write_volatile(P9_CPU_IO, 0x700);
    }
}

#[inline(always)]
fn p9_release(ws_active: bool) {
    // Flush FIFO and leave CPU reply capture enabled only if a WebSocket session owns it.
    unsafe {
        write_volatile(P9_CPU_IO, if ws_active { 0x500 } else { 0x100 });
    }
}

#[inline(always)]
fn p9_flush() {
    // [8]=flush FIFO, [10]=enable CPU reply capture in eth_p9_bridge
    unsafe {
        write_volatile(P9_CPU_IO, 0x500);
    }
}

fn p9_push(b: u8) -> Result<(), &'static str> {
    let timeout = unsafe { read_volatile(SYS_CLK_HZ) }.max(100_000) / 4;
    let start = unsafe { read_volatile(SYS_CYCLES_LO) };
    unsafe {
        // Non-destructive poll of rxd_ready (bit 1 of P9_CPU_STAT) with cycle timeout
        while (read_volatile(P9_CPU_STAT) & 0x02) == 0 {
            if read_volatile(SYS_CYCLES_LO).wrapping_sub(start) >= timeout {
                return Err("p9 tx timeout");
            }
        }
        write_volatile(P9_CPU_IO, b as u32);
    }
    Ok(())
}

fn p9_pop(timeout_cycles: u32) -> Result<u8, &'static str> {
    let start = unsafe { read_volatile(SYS_CYCLES_LO) };
    loop {
        let v = unsafe { read_volatile(P9_CPU_IO) };
        if (v & 0x100) != 0 {
            return Ok((v & 0xFF) as u8);
        }
        let now = unsafe { read_volatile(SYS_CYCLES_LO) };
        if now.wrapping_sub(start) >= timeout_cycles {
            return Err("p9 timeout");
        }
    }
}

fn p9_read_ack() -> Result<u8, &'static str> {
    let timeout = unsafe { read_volatile(SYS_CLK_HZ) }.max(100_000) / 2;
    for _ in 0..=8 {
        let b = p9_pop(timeout)?;
        if b != 0x00 && b != 0xFF {
            return Ok(b);
        }
    }
    Err("p9 sync")
}

fn p9_expect_ack() -> Result<(), &'static str> {
    if p9_read_ack()? == 0x01 {
        Ok(())
    } else {
        Err("p9 nack")
    }
}

fn p9_cmd_stop() -> Result<(), &'static str> {
    p9_flush();
    p9_push(CMD_STOP)?;
    p9_expect_ack()
}

fn p9_cmd_start() -> Result<(), &'static str> {
    p9_flush();
    p9_push(CMD_START)?;
    p9_expect_ack()
}

fn p9_cmd_status() -> Result<bool, &'static str> {
    p9_flush();
    p9_push(CMD_STATUS)?;
    match p9_read_ack()? {
        0x01 => Ok(true),
        0x02 => Ok(false),
        _ => Err("p9 status"),
    }
}

fn p9_cmd_hold(enable: bool) -> Result<(), &'static str> {
    p9_flush();
    p9_push(CMD_HOLDCTL)?;
    p9_push(enable as u8)?;
    p9_expect_ack()
}

fn p9_cmd_log(enable: bool) -> Result<(), &'static str> {
    p9_flush();
    p9_push(CMD_LOGCTL)?;
    p9_push(enable as u8)?;
    p9_expect_ack()
}

fn p9_cmd_chipconfig(cfg: &SdDefaultsConfig) -> Result<(), &'static str> {
    let sfdp_len = cfg.sfdp_len.min(128);
    let eb = cfg.chip_erase_bursts.get();
    p9_flush();
    p9_push(CMD_CHIPCONFIG)?;
    p9_push(cfg.jedec_id[0])?;
    p9_push(cfg.jedec_id[1])?;
    p9_push(cfg.jedec_id[2])?;
    p9_push(cfg.addr_4byte)?;
    p9_push(((eb >> 16) & 0xFF) as u8)?;
    p9_push(((eb >> 8) & 0xFF) as u8)?;
    p9_push((eb & 0xFF) as u8)?;
    p9_push(sfdp_len)?;
    for &b in &cfg.sfdp[..sfdp_len as usize] {
        p9_push(b)?;
    }
    p9_expect_ack()
}

fn p9_cmd_chipprofile(profile: &[u8; 128]) -> Result<(), &'static str> {
    p9_flush();
    p9_push(CMD_CHIPPROFILE)?;
    for &b in profile {
        p9_push(b)?;
    }
    p9_expect_ack()
}

#[inline(never)]
fn p9_ramwrite_aligned(byte_offset: u32, data: &[u8]) -> Result<(), &'static str> {
    if data.is_empty() {
        return Ok(());
    }
    if (byte_offset & 7) != 0 || (data.len() & 7) != 0 {
        return Err("align");
    }
    let end = byte_offset
        .checked_add(data.len() as u32)
        .ok_or("ddr bounds")?;
    if end > MAX_DDR_SIZE {
        return Err("ddr bounds");
    }
    let burst_addr = byte_offset >> 3;
    let burst_len = (data.len() >> 3) as u16;
    p9_flush();
    p9_push(CMD_WRITE)?;
    p9_push(((burst_addr >> 16) & 0xFF) as u8)?;
    p9_push(((burst_addr >> 8) & 0xFF) as u8)?;
    p9_push((burst_addr & 0xFF) as u8)?;
    p9_push((burst_len >> 8) as u8)?;
    p9_push((burst_len & 0xFF) as u8)?;
    for &b in data {
        p9_push(b)?;
    }
    p9_expect_ack()
}

fn p9_ramwrite_fill(
    mut offset: u32,
    mut remaining: u32,
    fill_byte: u8,
    buf: &mut [u8; 512],
) -> Result<(), &'static str> {
    buf.fill(fill_byte);
    while remaining > 0 {
        let chunk = remaining.min(512) as usize;
        let aligned = chunk & !7;
        if aligned > 0 {
            p9_ramwrite_aligned(offset, &buf[..aligned])?;
        }
        offset = offset.checked_add(aligned as u32).ok_or("ddr bounds")?;
        remaining = remaining.saturating_sub(aligned as u32);
        if aligned == 0 {
            break;
        }
    }
    Ok(())
}

#[inline(never)]
fn p9_ramread_aligned(byte_offset: u32, dst: &mut [u8]) -> Result<(), &'static str> {
    if (byte_offset & 7) != 0 || (dst.len() & 7) != 0 {
        return Err("align");
    }
    let end = byte_offset
        .checked_add(dst.len() as u32)
        .ok_or("ddr bounds")?;
    if end > MAX_DDR_SIZE {
        return Err("ddr bounds");
    }
    // Chunk into <= 32 bytes (4 bursts) per CMD_RAMREAD so replies never
    // overflow eth_p9_bridge's 64-byte cpu_rx_fifo (p9_txd_ready is tied high).
    let timeout = unsafe { read_volatile(SYS_CLK_HZ) }.max(100_000) / 2;
    let mut done = 0usize;
    while done < dst.len() {
        let chunk = (dst.len() - done).min(32);
        let burst_addr = (byte_offset + done as u32) >> 3;
        let burst_len = (chunk >> 3) as u16;
        p9_flush();
        p9_push(CMD_READ)?;
        p9_push(((burst_addr >> 16) & 0xFF) as u8)?;
        p9_push(((burst_addr >> 8) & 0xFF) as u8)?;
        p9_push((burst_addr & 0xFF) as u8)?;
        p9_push((burst_len >> 8) as u8)?;
        p9_push((burst_len & 0xFF) as u8)?;
        for slot in &mut dst[done..done + chunk] {
            *slot = p9_pop(timeout)?;
        }
        done += chunk;
    }
    Ok(())
}

// -----------------------------------------------------------------------------
// High-Level SD Defaults Load / Save / Inspect / Sniff
// -----------------------------------------------------------------------------

/// Static staging config and sector buffer for SD operations (single-threaded bare-metal).
/// Keeps 1 KiB of large buffers off the RV32IM stack during deep FAT16/FAT32 create-file calls,
/// and also lets `GET /api/sd/config` stream card config without mutating `sd_status.active_cfg`.
static mut SD_WORK_CFG: SdDefaultsConfig = SdDefaultsConfig::new();
static mut SD_WORK_SEC: [u8; SD_CFG_SIZE] = [0u8; SD_CFG_SIZE];

/// Read-only view of the last config staged by `read_sd_config_raw`.
pub fn staged_config_bytes() -> &'static [u8] {
    unsafe { (&*core::ptr::addr_of!(SD_WORK_CFG)).as_bytes() }
}

/// Mutable 512-byte buffer for incoming `POST /api/sd/save` bodies (single-owner,
/// guarded by `sd_cfg_busy` so `HttpSlot::buf` can stay 256 B per slot).
pub fn post_body_buf_mut() -> &'static mut [u8; SD_CFG_SIZE] {
    unsafe { &mut *core::ptr::addr_of_mut!(SD_WORK_SEC) }
}

/// Apply `NORBERT.CFG` and its referenced flash image from the SD card to NORbert.
#[inline(never)]
pub fn apply_sd_defaults(status: &mut SdRuntimeStatus, ws_active: bool) -> Result<u32, &'static str> {
    status.card_present = card_present();
    if !status.card_present {
        status.last_error = "no card";
        return Err("no card");
    }

    let mut p9_acquired = false;
    let res = apply_sd_defaults_inner(status, &mut p9_acquired);
    if p9_acquired {
        p9_release(ws_active);
    }
    if let Err(e) = res {
        status.last_error = e;
    }
    res
}

#[inline(never)]
fn apply_sd_defaults_inner(
    status: &mut SdRuntimeStatus,
    p9_acquired: &mut bool,
) -> Result<u32, &'static str> {
    let sd = SdCard::init().map_err(sd_err_str)?;
    let sec = unsafe { &mut *core::ptr::addr_of_mut!(SD_WORK_SEC) };
    prevalidate_fat_bpb(&sd, sec)?;

    let mut vm: VolumeManager<SdCard, DummyTimeSource, 1, 1, 1> =
        VolumeManager::new_with_limits(sd, DummyTimeSource, 0);
    let mut vol = vm.open_volume(VolumeIdx(0)).map_err(|_| "fat mount")?;
    let mut root = vol.open_root_dir().map_err(|_| "root dir")?;

    // 1. Read & validate 512-byte zerocopy NORBERT.CFG into static SD_WORK_CFG
    {
        let mut f = root
            .open_file_in_dir(DEFAULT_CONFIG_FILENAME, Mode::ReadOnly)
            .map_err(|_| "no config")?;
        let mut got = 0usize;
        while got < SD_CFG_SIZE {
            let n = f.read(&mut sec[got..]).map_err(|_| "cfg read")?;
            if n == 0 {
                break;
            }
            got += n;
        }
        if got < SD_CFG_SIZE {
            return Err("cfg short");
        }
    }

    let parsed = SdDefaultsConfig::parse(sec).map_err(|_| "cfg invalid")?;
    let cfg = unsafe {
        let dst = &mut *core::ptr::addr_of_mut!(SD_WORK_CFG);
        *dst = *parsed;
        &*dst
    };

    // 2. Pre-validate image file existence, length, and DDR3 bounds BEFORE stopping emulation
    let img_offset = cfg.image_offset.get();
    let chip_size = cfg.chip_size.get();
    let target_len: u32 = if cfg.has_flag(SD_FLAG_HAS_IMAGE) {
        let img_name = cfg.image_filename_str();
        let f = root
            .open_file_in_dir(img_name, Mode::ReadOnly)
            .map_err(|_| "no image")?;
        let flen = f.length();
        let req_len = cfg.image_size.get();
        if req_len != 0 && flen < req_len {
            return Err("img short");
        }
        let eff_len = if req_len != 0 { req_len } else { flen };
        let padded = eff_len.checked_add(7).ok_or("ddr bounds")? & !7;
        let end = img_offset.checked_add(padded).ok_or("ddr bounds")?;
        if end > MAX_DDR_SIZE {
            return Err("ddr bounds");
        }
        if chip_size > 0 && img_offset.checked_add(eff_len).ok_or("ddr bounds")? > chip_size {
            return Err("ddr bounds");
        }
        eff_len
    } else {
        0
    };

    // 3. Acquire exclusive Protocol 9 bridge ownership and stop SPI emulation
    p9_acquire();
    *p9_acquired = true;
    p9_cmd_stop()?;
    status.loaded = false;
    status.image_bytes_loaded = 0;

    // 4. Apply chip config & profile
    if cfg.has_flag(SD_FLAG_HAS_CHIPCONFIG) {
        p9_cmd_chipconfig(cfg)?;
    }
    if cfg.has_flag(SD_FLAG_HAS_CHIPPROFILE) {
        p9_cmd_chipprofile(&cfg.profile)?;
    }

    // 5. Stream image (and/or fill regions) into DDR3
    let mut bytes_loaded: u32 = 0;
    if cfg.has_flag(SD_FLAG_HAS_IMAGE) {
        if cfg.has_flag(SD_FLAG_FILL_REST) && img_offset > 0 {
            p9_ramwrite_fill(0, img_offset, cfg.fill_byte, sec)?;
        }

        let img_name = cfg.image_filename_str();
        let mut f = root
            .open_file_in_dir(img_name, Mode::ReadOnly)
            .map_err(|_| "no image")?;
        let mut off = img_offset;
        let mut rem = target_len;
        while rem > 0 {
            let want = rem.min(512) as usize;
            let mut got = 0usize;
            while got < want {
                let n = f.read(&mut sec[got..want]).map_err(|_| "img read")?;
                if n == 0 {
                    break;
                }
                got += n;
            }
            if got < want {
                return Err("img short");
            }
            let padded = (got + 7) & !7;
            if padded > got {
                sec[got..padded].fill(cfg.fill_byte);
            }
            p9_ramwrite_aligned(off, &sec[..padded])?;
            off = off.checked_add(padded as u32).ok_or("ddr bounds")?;
            bytes_loaded = bytes_loaded.checked_add(got as u32).ok_or("ddr bounds")?;
            rem -= got as u32;
        }

        if cfg.has_flag(SD_FLAG_FILL_REST) {
            let img_end = (img_offset.checked_add(bytes_loaded).ok_or("ddr bounds")? + 7) & !7;
            if chip_size > img_end {
                p9_ramwrite_fill(img_end, chip_size - img_end, cfg.fill_byte, sec)?;
            }
        }
    } else if cfg.has_flag(SD_FLAG_FILL_REST) && chip_size > 0 {
        p9_ramwrite_fill(0, chip_size, cfg.fill_byte, sec)?;
    }

    // 6. Apply control flags (#HOLD, logger, autostart)
    p9_cmd_hold(cfg.has_flag(SD_FLAG_HOLD))?;
    p9_cmd_log(cfg.has_flag(SD_FLAG_LOG_ENABLE))?;
    if cfg.has_flag(SD_FLAG_AUTOSTART) {
        p9_cmd_start()?;
    }

    status.active_cfg = *cfg;
    if status.active_cfg.has_flag(SD_FLAG_HAS_IMAGE) && status.active_cfg.image_size.get() == 0 {
        status.active_cfg.image_size = U32::new(bytes_loaded);
    }
    status.loaded = true;
    status.image_bytes_loaded = bytes_loaded;
    status.last_error = "";
    Ok(bytes_loaded)
}

/// Save using the 512-byte config already staged in `SD_WORK_SEC` (from HTTP POST),
/// avoiding any aliased borrow of `SD_WORK_SEC` while `save_sd_inner` streams sectors.
#[inline(never)]
pub fn save_sd_from_post_buf(
    status: &mut SdRuntimeStatus,
    ws_active: bool,
) -> Result<u32, &'static str> {
    let copied = unsafe {
        let src = &*core::ptr::addr_of!(SD_WORK_SEC);
        let parsed = zerocopy::FromBytes::ref_from_bytes(src).map_err(|_| "bad config size")?;
        let dst = &mut *core::ptr::addr_of_mut!(SD_WORK_CFG);
        *dst = *parsed;
        dst.finalize_crc();
        dst.validate().map_err(|_| "cfg invalid")?;
        &*dst
    };
    save_sd_staged(copied, status, ws_active)
}

/// Save `cfg_override` (or the current `active_cfg`) plus live DDR3 image to SD card.
#[inline(never)]
pub fn save_sd_defaults(
    cfg_override: Option<&SdDefaultsConfig>,
    status: &mut SdRuntimeStatus,
    ws_active: bool,
) -> Result<u32, &'static str> {
    if cfg_override.is_none()
        && !status.loaded
        && !status
            .active_cfg
            .has_flag(SD_FLAG_HAS_CHIPCONFIG | SD_FLAG_HAS_IMAGE)
    {
        status.last_error = "no active cfg";
        return Err("no active cfg");
    }

    let cfg = unsafe {
        let dst = &mut *core::ptr::addr_of_mut!(SD_WORK_CFG);
        *dst = match cfg_override {
            Some(c) => *c,
            None => status.active_cfg,
        };
        dst.finalize_crc();
        if dst.validate().is_err() {
            status.last_error = "cfg invalid";
            return Err("cfg invalid");
        }
        &*dst
    };
    save_sd_staged(cfg, status, ws_active)
}

#[inline(never)]
fn save_sd_staged(
    cfg: &SdDefaultsConfig,
    status: &mut SdRuntimeStatus,
    ws_active: bool,
) -> Result<u32, &'static str> {
    status.card_present = card_present();
    if !status.card_present {
        status.last_error = "no card";
        return Err("no card");
    }

    p9_acquire();
    let was_running = match p9_cmd_status() {
        Ok(r) => r,
        Err(e) => {
            p9_release(ws_active);
            status.last_error = e;
            return Err(e);
        }
    };
    // Always send STOP before CMD_RAMREAD (idempotent; avoids host_protocol init-pending race).
    if let Err(e) = p9_cmd_stop() {
        p9_release(ws_active);
        status.last_error = e;
        return Err(e);
    }

    let res = save_sd_inner(cfg);

    let restart_res = if was_running {
        p9_cmd_start()
    } else {
        Ok(())
    };
    p9_release(ws_active);

    match (res, restart_res) {
        (Ok(bytes), Ok(())) => {
            status.active_cfg = *cfg;
            status.last_error = "";
            Ok(bytes)
        }
        (Err(e), _) | (Ok(_), Err(e)) => {
            status.last_error = e;
            Err(e)
        }
    }
}

#[inline(never)]
fn save_sd_inner(cfg: &SdDefaultsConfig) -> Result<u32, &'static str> {
    let sd = SdCard::init().map_err(sd_err_str)?;
    let sec = unsafe { &mut *core::ptr::addr_of_mut!(SD_WORK_SEC) };
    prevalidate_fat_bpb(&sd, sec)?;

    let mut vm: VolumeManager<SdCard, DummyTimeSource, 1, 1, 1> =
        VolumeManager::new_with_limits(sd, DummyTimeSource, 0);
    let mut vol = vm.open_volume(VolumeIdx(0)).map_err(|_| "fat mount")?;
    let mut root = vol.open_root_dir().map_err(|_| "root dir")?;

    // 1. Stream DDR3 -> image_filename FIRST (atomic commit: NORBERT.CFG is written last)
    let mut bytes_saved: u32 = 0;
    if cfg.has_flag(SD_FLAG_HAS_IMAGE) && cfg.image_size.get() > 0 {
        let img_name = cfg.image_filename_str();
        let mut f = root
            .open_file_in_dir(img_name, Mode::ReadWriteCreateOrTruncate)
            .map_err(|_| "img open")?;

        let mut off = cfg.image_offset.get();
        let mut rem = cfg.image_size.get();
        while rem > 0 {
            let want = rem.min(512) as usize;
            let aligned = (want + 7) & !7;
            p9_ramread_aligned(off, &mut sec[..aligned])?;
            f.write(&sec[..want]).map_err(|_| "img write")?;
            off = off.checked_add(aligned as u32).ok_or("ddr bounds")?;
            bytes_saved = bytes_saved.checked_add(want as u32).ok_or("ddr bounds")?;
            rem -= want as u32;
        }
        f.flush().map_err(|_| "img flush")?;
    }

    // 2. Overwrite 512-byte zerocopy NORBERT.CFG in place (no 0-byte truncate) after image is flushed
    {
        let mut f = root
            .open_file_in_dir(DEFAULT_CONFIG_FILENAME, Mode::ReadWriteCreateOrAppend)
            .map_err(|_| "cfg open")?;
        let _ = f.seek_from_start(0);
        f.write(cfg.as_bytes()).map_err(|_| "cfg write")?;
        f.flush().map_err(|_| "cfg flush")?;
    }

    Ok(bytes_saved)
}

/// Read the raw 512-byte `NORBERT.CFG` from SD card into `SD_WORK_CFG` (for `GET /api/sd/config`).
/// Does NOT mutate `sd_status.active_cfg`.
#[inline(never)]
pub fn read_sd_config_raw() -> Result<(), &'static str> {
    if !card_present() {
        return Err("no card");
    }
    let sd = SdCard::init().map_err(sd_err_str)?;
    let sec = unsafe { &mut *core::ptr::addr_of_mut!(SD_WORK_SEC) };
    prevalidate_fat_bpb(&sd, sec)?;
    let mut vm: VolumeManager<SdCard, DummyTimeSource, 1, 1, 1> =
        VolumeManager::new_with_limits(sd, DummyTimeSource, 0);
    let mut vol = vm.open_volume(VolumeIdx(0)).map_err(|_| "fat mount")?;
    let mut root = vol.open_root_dir().map_err(|_| "root dir")?;
    let mut f = root
        .open_file_in_dir(DEFAULT_CONFIG_FILENAME, Mode::ReadOnly)
        .map_err(|_| "no config")?;
    let mut got = 0usize;
    while got < SD_CFG_SIZE {
        let n = f.read(&mut sec[got..]).map_err(|_| "cfg read")?;
        if n == 0 {
            break;
        }
        got += n;
    }
    if got < SD_CFG_SIZE {
        return Err("cfg short");
    }
    let parsed = SdDefaultsConfig::parse(sec).map_err(|_| "cfg invalid")?;
    unsafe {
        *core::ptr::addr_of_mut!(SD_WORK_CFG) = *parsed;
    }
    Ok(())
}

/// Mirror `CMD_CHIPCONFIG` and `CMD_CHIPPROFILE` commands passing through the SoC
/// into `status.active_cfg` so a subsequent save without a body captures live state.
pub fn sniff_p9_command(payload: &[u8], status: &mut SdRuntimeStatus) {
    if payload.is_empty() {
        return;
    }
    match payload[0] {
        CMD_CHIPCONFIG if payload.len() >= 9 => {
            let sfdp_len = payload[8].min(128) as usize;
            if payload.len() >= 9 + sfdp_len {
                let cfg = &mut status.active_cfg;
                cfg.jedec_id = [payload[1], payload[2], payload[3]];
                cfg.addr_4byte = payload[4];
                let eb = ((payload[5] as u32) << 16)
                    | ((payload[6] as u32) << 8)
                    | (payload[7] as u32);
                cfg.chip_erase_bursts = U32::new(eb);
                cfg.chip_size = U32::new(eb.saturating_add(1).saturating_mul(8));
                cfg.sfdp_len = sfdp_len as u8;
                cfg.sfdp.fill(0xFF);
                cfg.sfdp[..sfdp_len].copy_from_slice(&payload[9..9 + sfdp_len]);
                cfg.set_flag(SD_FLAG_HAS_CHIPCONFIG, true);
            }
        }
        CMD_CHIPPROFILE if payload.len() >= 129 => {
            let cfg = &mut status.active_cfg;
            cfg.profile.copy_from_slice(&payload[1..129]);
            cfg.set_flag(SD_FLAG_HAS_CHIPPROFILE, true);
        }
        _ => {}
    }
}

fn sd_err_str(e: SdError) -> &'static str {
    match e {
        SdError::NoCard => "no card",
        SdError::Cmd0Failed => "cmd0",
        SdError::InitTimeout => "init timeout",
        SdError::CmdFailed => "cmd fail",
        SdError::DataTokenTimeout => "data timeout",
        SdError::WriteRejected => "write rej",
        SdError::WriteTimeout => "write timeout",
        SdError::CsdFailed => "csd fail",
    }
}
