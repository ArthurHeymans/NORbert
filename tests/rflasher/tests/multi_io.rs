//! rflasher's bitbang framing against the RTL pins through the bridge's
//! remote bitbang server: every dual/quad read and quad program the engine
//! implements, with the bridge flagging any lane both sides drive and any
//! flash output left enabled after CS# rises.

mod common;

use common::configured;
use futures_lite::future::block_on;
use norbert_rflasher_integration::RtlMaster;
use rflasher_core::flash::{FlashContext, FlashDevice, SpiFlashDevice};
use rflasher_core::programmer::SpiMaster;
use rflasher_core::protocol::{self, CommandAddressing};
use rflasher_core::spi::{IoMode, SpiAddress, SpiCommand};
use rflasher_programmers::remote_bitbang::RemoteBitbang;

fn pattern(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(29).wrapping_add(seed))
        .collect()
}

/// Configure `name` over the control channel and attach a pin-level master.
fn attach(name: &str) -> (SpiFlashDevice<RtlMaster>, SpiFlashDevice<RemoteBitbang>) {
    let mut control = configured(name);
    let address = control.master().listen();
    let pins = RemoteBitbang::connect(&address).expect("connect to the pin server");
    let ctx = FlashContext::new(control.context().chip.clone());
    (control, SpiFlashDevice::new(pins, ctx))
}

fn assert_clean_bus(control: &mut SpiFlashDevice<RtlMaster>, what: &str) {
    assert_eq!(control.master().bus_faults(), (0, 0), "{what}: bus faults");
}

/// Opcode, mode and the rflasher default dummy clocks of each read.
const READS_3B: [(u8, IoMode, u8); 4] = [
    (0x3b, IoMode::DualOut, 8),
    (0xbb, IoMode::DualIo, 4),
    (0x6b, IoMode::QuadOut, 8),
    (0xeb, IoMode::QuadIo, 6),
];
const READS_4B: [(u8, IoMode, u8); 4] = [
    (0x3c, IoMode::DualOut, 8),
    (0xbc, IoMode::DualIo, 4),
    (0x6c, IoMode::QuadOut, 8),
    (0xec, IoMode::QuadIo, 6),
];

#[test]
fn multi_io_reads_return_the_array() {
    block_on(async {
        for (name, address, addressing, reads) in [
            ("W25Q128.V", 0x12345, CommandAddressing::ThreeByte, READS_3B),
            (
                "MX25L25635F",
                0x6789a,
                CommandAddressing::ThreeByte,
                READS_3B,
            ),
            (
                "W25Q256JV_Q",
                0x0123_4567,
                CommandAddressing::FourByte,
                READS_4B,
            ),
        ] {
            let (mut control, mut pins) = attach(name);
            let data = pattern(301, address as u8);
            control.master().seed(address, &data);
            for (opcode, mode, dummy) in reads {
                let mut read = vec![0; data.len()];
                protocol::read_io_with_addressing(
                    pins.master(),
                    opcode,
                    address,
                    &mut read,
                    addressing,
                    mode,
                    dummy,
                )
                .await
                .unwrap_or_else(|e| panic!("{name} {opcode:02x}: {e:?}"));
                assert_eq!(read, data, "{name} {mode:?} read {opcode:02x}");
                assert_clean_bus(&mut control, &format!("{name} {opcode:02x}"));
            }
        }
    });
}

#[test]
fn micron_ten_clock_latency_is_clocked_exactly() {
    // Ten waits fill no whole byte on one or two lanes.
    block_on(async {
        let (mut control, mut pins) = attach("N25Q128");
        let address = 0x2345;
        let data = pattern(64, 9);
        control.master().seed(address, &data);
        // VCR[7:4]: ten dummy clocks for every fast read.
        control.master().raw(&[0x81, 0xab], 0);
        for (opcode, mode, _) in READS_3B {
            let mut read = vec![0; data.len()];
            protocol::read_io_with_addressing(
                pins.master(),
                opcode,
                address,
                &mut read,
                CommandAddressing::ThreeByte,
                mode,
                10,
            )
            .await
            .unwrap();
            assert_eq!(read, data, "{mode:?} read {opcode:02x}");
            assert_clean_bus(&mut control, &format!("{opcode:02x}"));
        }
    });
}

#[test]
fn quad_programs_and_single_driver_path_reach_the_array() {
    block_on(async {
        // 32h is 1-1-4 for both; Macronix 38h is 1-4-4.
        for (name, opcode, mode) in [
            ("W25Q128.V", 0x32, IoMode::QuadOut),
            ("MX25L25635F", 0x32, IoMode::QuadOut),
            ("MX25L25635F", 0x38, IoMode::QuadIo),
        ] {
            let (mut control, mut pins) = attach(name);
            let sector = 0x3000;
            control.master().seed(sector, &[0; 4096]);
            control.master().seed(sector + 4096, &[0x69; 8]);
            pins.erase(sector, 4096)
                .await
                .expect("driver erase over pins");
            assert_eq!(control.master().memory(sector, 4096), vec![0xff; 4096]);
            assert_eq!(control.master().memory(sector + 4096, 8), [0x69; 8]);

            let single = pattern(77, 3);
            pins.write(sector + 9, &single)
                .await
                .expect("driver page program over pins");
            let mut read = vec![0; single.len()];
            pins.read(sector + 9, &mut read).await.unwrap();
            assert_eq!(read, single);

            let quad = pattern(200, 0xa5);
            let page = sector + 0x100;
            let master = pins.master();
            protocol::write_enable(master).await.unwrap();
            master
                .execute(&mut SpiCommand {
                    opcode,
                    address: SpiAddress::ThreeByte(page + 0x20),
                    io_mode: mode,
                    dummy_cycles: 0,
                    write_data: &quad,
                    read_buf: &mut [],
                })
                .await
                .unwrap();
            protocol::wait_ready(master, 10, 100_000).await.unwrap();
            assert_eq!(
                control.master().memory(page + 0x20, quad.len()),
                quad,
                "{name} {mode:?} program {opcode:02x}"
            );
            assert_eq!(control.master().memory(page, 0x20), [0xff; 0x20]);
            assert_clean_bus(&mut control, &format!("{name} {opcode:02x}"));
        }
    });
}
