//! flashprog against the RTL pins through its remote_bitbang_spi programmer:
//! probe, then a layout-limited read and write, which flashprog runs in quad
//! I/O once it has found QE set. Opt in with
//! `FLASHPROG=<flashprog with remote_bitbang_spi> cargo test -- --ignored`.

mod common;

use common::configured;
use std::path::{Path, PathBuf};
use std::process::Command;

const START: usize = 0x12000;
const LEN: usize = 0x1000;

fn flashprog(server: &str, args: &[&str]) -> String {
    let binary = std::env::var("FLASHPROG").expect("FLASHPROG=<flashprog binary>");
    let output = Command::new(binary)
        .arg("-p")
        .arg(format!("remote_bitbang_spi:ip={server}"))
        .args(["-c", "W25Q128.V", "-V"])
        .args(args)
        .output()
        .expect("run flashprog");
    let log = String::from_utf8_lossy(&output.stdout).into_owned()
        + &String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "flashprog {args:?} failed:\n{log}");
    log
}

fn scratch(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("norbert-flashprog-{}-{name}", std::process::id()))
}

fn image(path: &Path, region: &[u8]) {
    let mut image = vec![0xff; 16 * 1024 * 1024];
    image[START..START + LEN].copy_from_slice(region);
    std::fs::write(path, image).unwrap();
}

#[test]
#[ignore = "needs FLASHPROG=<flashprog with remote_bitbang_spi>"]
fn flashprog_quad_read_and_write_reach_the_array() {
    let mut control = configured("W25Q128.V");
    let server = control.master().listen();
    let old: Vec<u8> = (0..LEN).map(|i| (i * 7 + 1) as u8).collect();
    let new: Vec<u8> = (0..LEN).map(|i| (i * 13 + 5) as u8).collect();
    control.master().seed(START as u32, &old);
    control.master().seed((START - 8) as u32, &[0x96; 8]);
    control.master().seed((START + LEN) as u32, &[0x69; 8]);

    let layout = scratch("layout");
    std::fs::write(
        &layout,
        format!("{START:08x}:{:08x} test\n", START + LEN - 1),
    )
    .unwrap();
    let layout = layout.to_str().unwrap();
    let read = scratch("read.bin");
    let log = flashprog(
        &server,
        &["-l", layout, "-i", "test", "-r", read.to_str().unwrap()],
    );
    assert!(log.contains("Quad-enable (QE) bit is set"), "{log}");
    assert_eq!(&std::fs::read(&read).unwrap()[START..START + LEN], old);
    assert_eq!(control.master().bus_faults(), (0, 0), "read bus faults");

    let write = scratch("write.bin");
    image(&write, &new);
    flashprog(
        &server,
        // -N: read and verify the included region only, not 16 MiB of pins.
        &[
            "-N",
            "-l",
            layout,
            "-i",
            "test",
            "-w",
            write.to_str().unwrap(),
        ],
    );
    assert_eq!(control.master().memory(START as u32, LEN), new);
    assert_eq!(control.master().memory((START - 8) as u32, 8), [0x96; 8]);
    assert_eq!(control.master().memory((START + LEN) as u32, 8), [0x69; 8]);
    assert_eq!(control.master().bus_faults(), (0, 0), "write bus faults");

    for path in [PathBuf::from(layout), read, write] {
        let _ = std::fs::remove_file(path);
    }
}
