//! End-to-end PR73 operations against the Verilated NORbert SPI/host engines.

use rflasher_core::programmer::{SpiFeatures, SpiMaster};
use rflasher_core::spi::SpiCommand;
use rflasher_core::{Error, Result};
use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

// Registers used here; `src/host_protocol.vh` documents them all.
pub const REG_BASE: u32 = 0x1000_0000;
pub const REG_ID: u32 = 0x00;
pub const REG_STATUS: u32 = 0x01;
pub const REG_RUN: u32 = 0x02;
pub const REG_FAULTS: u32 = 0x05;
pub const REG_NOR_CHIP: u32 = 0x09;
pub const REG_ERASE: u32 = 0x20;

pub struct RtlMaster {
    child: Child,
    input: ChildStdin,
    output: BufReader<ChildStdout>,
    pub opcodes: Vec<u8>,
}

pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

impl RtlMaster {
    pub fn new() -> Self {
        let executable = std::env::var("NORBERT_BRIDGE").expect("run make test-rflasher");
        let mut child = Command::new(executable)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("start Verilator bridge");
        let input = child.stdin.take().unwrap();
        let output = BufReader::new(child.stdout.take().unwrap());
        Self {
            child,
            input,
            output,
            opcodes: Vec::new(),
        }
    }

    pub fn request(&mut self, line: &str) -> Vec<u8> {
        writeln!(self.input, "{line}").expect("write bridge request");
        self.input.flush().unwrap();
        let mut response = String::new();
        assert_ne!(
            self.output
                .read_line(&mut response)
                .expect("read bridge response"),
            0,
            "bridge exited handling {line}"
        );
        let text = response.trim();
        assert_eq!(text.len() % 2, 0, "malformed bridge response: {text}");
        (0..text.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&text[i..i + 2], 16).expect("bridge response hex"))
            .collect()
    }

    /// One host bus frame: the data words of a read, or `None` if refused.
    fn frame(&mut self, op: u8, address: u32, count: u16, payload: &[u64]) -> Option<Vec<u64>> {
        const TAG: u8 = 0x5a;
        let header = u64::from(address) << 32 | u64::from(count) << 16 | u64::from(TAG) << 8;
        let request: Vec<u8> = std::iter::once(&(header | u64::from(op)))
            .chain(payload)
            .flat_map(|word| word.to_le_bytes())
            .collect();
        let reply = self.request(&format!("H {}", hex(&request)));
        let mut words: Vec<u64> = reply
            .as_chunks()
            .0
            .iter()
            .map(|word| u64::from_le_bytes(*word))
            .collect();
        let status = words.pop().expect("status word");
        assert_eq!(status & !(1 << 16), 0x5ab2, "status word");
        assert_eq!(words.len(), if op == 0xb0 { count.into() } else { 0 });
        (status >> 16 == 0).then_some(words)
    }
    /// Write DRAM bursts, or registers from [`REG_BASE`]. False if refused.
    pub fn bus_write(&mut self, address: u32, words: &[u64]) -> bool {
        self.frame(0xb1, address, words.len() as u16, words)
            .is_some()
    }
    pub fn register(&mut self, register: u32) -> u64 {
        self.frame(0xb0, REG_BASE + register, 1, &[]).unwrap()[0]
    }
    pub fn start(&mut self) -> bool {
        self.bus_write(REG_BASE + REG_RUN, &[1])
    }
    /// Stop and wait for accepted target work to drain.
    pub fn stop(&mut self) {
        assert!(self.bus_write(REG_BASE + REG_RUN, &[0]));
        while self.register(REG_STATUS) & 2 != 0 {}
    }
    pub fn raw(&mut self, bytes: &[u8], read: usize) -> Vec<u8> {
        self.opcodes.push(bytes[0]);
        let mut tx = bytes.to_vec();
        tx.resize(tx.len() + read, 0);
        let rx = self.request(&format!("S {}", hex(&tx)));
        assert_eq!(rx.len(), tx.len());
        rx[bytes.len()..].to_vec()
    }
    pub fn seed(&mut self, address: u32, bytes: &[u8]) {
        assert!(
            self.request(&format!("M {address} {}", hex(bytes)))
                .is_empty()
        );
    }
    pub fn memory(&mut self, address: u32, length: usize) -> Vec<u8> {
        self.request(&format!("R {address} {length}"))
    }
    /// Start the remote bitbang pin server; returns its `host:port`.
    pub fn listen(&mut self) -> String {
        let port = self.request("L");
        format!("127.0.0.1:{}", u16::from_be_bytes([port[0], port[1]]))
    }
    /// Bus faults since the last call: lanes driven by both sides, and
    /// flash outputs still enabled after CS# rose.
    pub fn bus_faults(&mut self) -> (u32, u32) {
        let e = self.request("E");
        let word = |i: usize| u32::from_be_bytes(e[i..i + 4].try_into().unwrap());
        (word(0), word(4))
    }
}
impl Default for RtlMaster {
    fn default() -> Self {
        Self::new()
    }
}
impl Drop for RtlMaster {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
impl SpiMaster for RtlMaster {
    fn features(&self) -> SpiFeatures {
        SpiFeatures::FOUR_BYTE_ADDR
    }
    fn max_read_len(&self) -> usize {
        512
    }
    fn max_write_len(&self) -> usize {
        256
    }
    async fn execute(&mut self, command: &mut SpiCommand<'_>) -> Result<()> {
        if command.read_buf.len() > self.max_read_len()
            || command.write_data.len() > self.max_write_len()
        {
            return Err(Error::ProgrammerError);
        }
        let frame = command.single_io_frame()?;
        let read = self.raw(&frame, command.read_buf.len());
        command.read_buf.copy_from_slice(&read);
        Ok(())
    }
    async fn delay_us(&mut self, us: u32) {
        assert!(self.request(&format!("D {us}")).is_empty());
    }
}
