use super::*;
#[cfg(feature = "ftdi")]
use zerocopy::{FromBytes, IntoBytes};

// ---------------------------------------------------------------------------
// Probe command -- ftdi-nusb backend
// ---------------------------------------------------------------------------

#[cfg(feature = "ftdi")]
pub(super) fn cmd_probe(cli: &Cli) -> Result<()> {
    eprintln!("Opening FT2232H for probe (ftdi-nusb)...");
    let mut dev = crate::transport::open_ft2232h(cli.ft_serial.as_deref())?;

    dev.usb_reset().context("FT2232H reset failed")?;
    dev.flush_all().context("FT2232H flush failed")?;
    dev.set_latency_timer(2)?;
    dev.set_read_timeout(Duration::from_millis(500));
    dev.set_write_timeout(Duration::from_secs(5));

    // Drain stale data
    let mut trash = [0u8; 4096];
    loop {
        match dev.read_data(&mut trash) {
            Ok(0) => break,
            Ok(_) => continue,
            Err(_) => break,
        }
    }

    let identify = Header::new(BUS_READ, 1, REG_BASE + u32::from(REG_ID), 1);
    let probes: [(&str, &[u8], usize); 4] = [
        ("noise 0x00", &[0x00], 0),
        ("noise 0x55", &[0x55], 0),
        ("noise 0xFF", &[0xff], 0),
        ("identify", identify.as_bytes(), 2 * WORD),
    ];

    println!("FT245 probe (ftdi-nusb): send, wait 200ms, read back\n");
    for (label, request, expected) in probes {
        // Flush and drain before each probe
        dev.flush_all().ok();
        thread::sleep(Duration::from_millis(50));
        while matches!(dev.read_data(&mut trash), Ok(count) if count > 0) {}

        dev.write_all(request).map_err(|e| anyhow!(e))?;
        thread::sleep(Duration::from_millis(200));
        let mut reply = [0; 32];
        let count = dev.read_data(&mut reply).unwrap_or(0);
        let answered = expected == 0
            || Identity::read_from_prefix(&reply).is_ok_and(|(identity, _)| identity.is_norbert());
        println!(
            "{:<4} {label:<12} sent {request:02x?}, got {:02x?}",
            if count == expected && answered {
                "OK"
            } else {
                "FAIL"
            },
            &reply[..count]
        );
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// FT-list command
// ---------------------------------------------------------------------------

#[cfg(feature = "ftdi")]
pub(super) fn cmd_ft_list() -> Result<()> {
    let devices = ftdi_nusb::find_devices(FTDI_VID, FT2232H_PID)
        .map_err(|e| anyhow!(e))
        .context("Failed to enumerate FTDI devices")?;

    if devices.is_empty() {
        println!("No FT2232H devices found");
        println!(
            "Hint: FT2232H has VID:PID {:04x}:{:04x}",
            FTDI_VID, FT2232H_PID
        );
        return Ok(());
    }

    println!("FT2232H devices ({} found):", devices.len());
    for (i, dev) in devices.iter().enumerate() {
        println!(
            "  [{}] bus={} addr={} vid={:04x} pid={:04x} serial={}",
            i,
            dev.busnum(),
            dev.device_address(),
            dev.vendor_id(),
            dev.product_id(),
            dev.serial_number().unwrap_or("<unavailable>"),
        );
    }
    println!();
    println!("Use --ft-serial <SERIAL> to select a specific device.");
    println!("Channel A is used by default for async FIFO.");
    Ok(())
}

#[cfg(not(feature = "ftdi"))]
pub(super) fn cmd_probe(_cli: &Cli) -> Result<()> {
    bail!("probe requires the 'ftdi' feature (build with --features ftdi)")
}

#[cfg(not(feature = "ftdi"))]
pub(super) fn cmd_ft_list() -> Result<()> {
    bail!("ft-list requires the 'ftdi' feature (build with --features ftdi)")
}
