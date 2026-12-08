use std::fs;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::path::Path;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use norbert_sd_config::{
    DEFAULT_CONFIG_FILENAME, DEFAULT_IMAGE_FILENAME, SD_FLAG_AUTOSTART, SD_FLAG_FILL_REST,
    SD_FLAG_HAS_CHIPCONFIG, SD_FLAG_HAS_CHIPPROFILE, SD_FLAG_HAS_IMAGE, SD_FLAG_HOLD,
    SD_FLAG_LOG_ENABLE, SdDefaultsConfig, validate_fat83_name,
};
use zerocopy::IntoBytes;
use zerocopy::little_endian::U32;

use crate::chip::{self, FlashChipExt};
use crate::cli::Cli;
use crate::profile::{ChipProfile, ChipState};
use crate::protocol::capacity_erase_bursts;
use crate::sfdp;

pub(crate) struct SdConfigParams<'a> {
    pub chip_db: Option<&'a Path>,
    pub chip: Option<&'a str>,
    pub offset: u32,
    pub size: Option<u32>,
    pub image_name: &'a str,
    pub autostart: bool,
    pub hold: bool,
    pub log: bool,
    pub fill: Option<u8>,
}

fn build_sd_config(
    params: &SdConfigParams<'_>,
    allow_chip_image: bool,
) -> Result<SdDefaultsConfig> {
    if (params.offset & 7) != 0 {
        bail!(
            "image offset 0x{:08x} must be 8-byte aligned",
            params.offset
        );
    }
    validate_fat83_name(params.image_name).map_err(|_| {
        anyhow::anyhow!(
            "invalid FAT 8.3 image filename '{}' (must be 8.3 ASCII and not {})",
            params.image_name,
            DEFAULT_CONFIG_FILENAME
        )
    })?;

    let mut cfg = SdDefaultsConfig::new();
    cfg.image_offset = U32::new(params.offset);
    cfg.set_image_filename(params.image_name);
    cfg.set_flag(SD_FLAG_AUTOSTART, params.autostart);
    cfg.set_flag(SD_FLAG_HOLD, params.hold);
    cfg.set_flag(SD_FLAG_LOG_ENABLE, params.log);
    if let Some(fill) = params.fill {
        cfg.fill_byte = fill;
        cfg.set_flag(SD_FLAG_FILL_REST, true);
    }

    if let Some(chip_name) = params.chip {
        let chips = chip::load_chip_db(params.chip_db)?;
        let chip = chip::find_chip_by_name(&chips, chip_name)?;
        let profile = ChipProfile::build(chip, ChipState::default())?;
        let sfdp = sfdp::generate_sfdp(chip)?;
        if sfdp.len() > 128 {
            bail!(
                "SFDP table for {} is {} bytes (max 128 bytes)",
                chip.name,
                sfdp.len()
            );
        }
        let erase_bursts = capacity_erase_bursts(chip.total_size)
            .with_context(|| format!("unsupported chip capacity {} bytes", chip.total_size))?;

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
        cfg.sfdp_len = sfdp.len() as u8;
        cfg.sfdp[..sfdp.len()].copy_from_slice(&sfdp);
        cfg.profile.copy_from_slice(profile.as_bytes());
        cfg.set_chip_name(&chip.name);
        cfg.set_flag(SD_FLAG_HAS_CHIPCONFIG | SD_FLAG_HAS_CHIPPROFILE, true);

        if allow_chip_image {
            let img_size = params
                .size
                .unwrap_or_else(|| chip.total_size.saturating_sub(params.offset));
            cfg.image_size = U32::new(img_size);
            cfg.set_flag(SD_FLAG_HAS_IMAGE, img_size > 0);
        }
    } else if let Some(img_size) = params.size {
        cfg.image_size = U32::new(img_size);
        cfg.set_flag(SD_FLAG_HAS_IMAGE, img_size > 0);
    }

    cfg.finalize_crc();
    cfg.validate()
        .map_err(|e| anyhow::anyhow!("invalid SD config: {e:?}"))?;
    Ok(cfg)
}

fn eth_http_host(cli: &Cli) -> Result<String> {
    let raw = cli
        .eth
        .as_deref()
        .context("this command requires --eth <HOST>")?;
    let host = if let Some(rest) = raw.strip_prefix('[') {
        rest.split_once(']')
            .map(|(addr, _)| format!("[{addr}]"))
            .unwrap_or_else(|| raw.to_string())
    } else if raw.matches(':').count() == 1 {
        raw.split_once(':')
            .map(|(h, _)| h)
            .unwrap_or(raw)
            .to_string()
    } else if raw.contains(':') {
        format!("[{raw}]")
    } else {
        raw.to_string()
    };
    Ok(host)
}

fn http_request(host: &str, method: &str, path: &str, body: &[u8]) -> Result<(u16, Vec<u8>)> {
    let addr = format!("{host}:80");
    let mut stream =
        TcpStream::connect(&addr).with_context(|| format!("failed to connect to {addr}"))?;
    stream.set_read_timeout(Some(Duration::from_secs(120)))?;
    stream.set_write_timeout(Some(Duration::from_secs(30)))?;

    write!(
        stream,
        "{method} {path} HTTP/1.1\r\nHost: {host}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    if !body.is_empty() {
        stream.write_all(body)?;
    }
    stream.flush()?;

    let mut resp = Vec::new();
    stream.read_to_end(&mut resp)?;
    let split = resp
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .context("malformed HTTP response (missing header terminator)")?;
    let header_str = std::str::from_utf8(&resp[..split]).context("non-UTF8 HTTP headers")?;
    let status = header_str
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|code| code.parse::<u16>().ok())
        .context("missing HTTP status code")?;
    Ok((status, resp[split + 4..].to_vec()))
}

pub(crate) fn cmd_sd_save(cli: &Cli, params: SdConfigParams<'_>) -> Result<()> {
    let host = eth_http_host(cli)?;
    let has_explicit = params.chip.is_some()
        || params.size.is_some()
        || params.offset != 0
        || params.image_name != DEFAULT_IMAGE_FILENAME
        || params.autostart
        || params.hold
        || params.log
        || params.fill.is_some();

    let body = if has_explicit {
        if params.chip.is_none() && params.size.is_none() {
            bail!(
                "sd-save with explicit options requires --chip or --size (omit all options to save active firmware state)"
            );
        }
        let cfg = build_sd_config(&params, true)?;
        eprintln!(
            "Saving SD defaults to {host} (chip='{}', img='{}' @ 0x{:08x}, {} B)...",
            cfg.chip_name_str(),
            cfg.image_filename_str(),
            cfg.image_offset.get(),
            cfg.image_size.get(),
        );
        cfg.as_bytes().to_vec()
    } else {
        eprintln!("Saving active NORbert defaults to {host} SD card...");
        Vec::new()
    };

    let (status, resp_body) = http_request(&host, "POST", "/api/sd/save", &body)?;
    let text = String::from_utf8_lossy(&resp_body);
    if status != 200 {
        bail!("SD save failed (HTTP {status}): {text}");
    }
    println!("SD save OK: {text}");
    Ok(())
}

pub(crate) fn cmd_sd_load(cli: &Cli) -> Result<()> {
    let host = eth_http_host(cli)?;
    eprintln!("Reloading SD defaults on {host}...");
    let (status, resp_body) = http_request(&host, "POST", "/api/sd/load", &[])?;
    let text = String::from_utf8_lossy(&resp_body);
    if status != 200 {
        bail!("SD load failed (HTTP {status}): {text}");
    }
    println!("SD load OK: {text}");
    Ok(())
}

pub(crate) fn cmd_sd_pack(
    out_dir: &Path,
    image: Option<&Path>,
    mut params: SdConfigParams<'_>,
) -> Result<()> {
    if let Some(img_path) = image {
        let meta = fs::metadata(img_path)
            .with_context(|| format!("failed to stat image {}", img_path.display()))?;
        let file_len = u32::try_from(meta.len()).context("image exceeds 4 GiB")?;
        if params.size.is_none() {
            params.size = Some(file_len);
        }
    }

    let cfg = build_sd_config(&params, image.is_some())?;

    fs::create_dir_all(out_dir)
        .with_context(|| format!("failed to create {}", out_dir.display()))?;

    // Copy the image FIRST so a partial failure never leaves a new NORBERT.CFG pointing at a missing/short image.
    if let Some(img_path) = image {
        let dst = out_dir.join(cfg.image_filename_str());
        let same_file = match (fs::canonicalize(img_path), fs::canonicalize(&dst)) {
            (Ok(a), Ok(b)) => a == b,
            _ => false,
        };
        if same_file {
            println!("Image already in place at {}", dst.display());
        } else {
            fs::copy(img_path, &dst).with_context(|| {
                format!("failed to copy {} -> {}", img_path.display(), dst.display())
            })?;
            println!("Copied {} -> {}", img_path.display(), dst.display());
        }
    }

    let cfg_path = out_dir.join(DEFAULT_CONFIG_FILENAME);
    fs::write(&cfg_path, cfg.as_bytes())
        .with_context(|| format!("failed to write {}", cfg_path.display()))?;
    println!("Wrote {} (512 bytes)", cfg_path.display());

    print_sd_config(&cfg);
    Ok(())
}

pub(crate) fn cmd_sd_inspect(cli: &Cli, file: Option<&Path>) -> Result<()> {
    let raw = if let Some(path) = file {
        fs::read(path).with_context(|| format!("failed to read {}", path.display()))?
    } else {
        let host = eth_http_host(cli)?;
        let (status, body) = http_request(&host, "GET", "/api/sd/config", &[])?;
        if status != 200 {
            bail!(
                "failed to fetch /api/sd/config (HTTP {status}): {}",
                String::from_utf8_lossy(&body)
            );
        }
        body
    };

    let cfg =
        SdDefaultsConfig::parse(&raw).map_err(|e| anyhow::anyhow!("invalid NORBERT.CFG: {e:?}"))?;
    print_sd_config(cfg);
    Ok(())
}

fn print_sd_config(cfg: &SdDefaultsConfig) {
    println!("NORbert SD Defaults (v{}):", cfg.version.get());
    println!(
        "  Chip:       {} (JEDEC {:02X} {:02X} {:02X}, 4B={}, size={} B)",
        cfg.chip_name_str(),
        cfg.jedec_id[0],
        cfg.jedec_id[1],
        cfg.jedec_id[2],
        cfg.addr_4byte != 0,
        cfg.chip_size.get(),
    );
    println!(
        "  Image:      {} (offset=0x{:08x}, size={} B, enabled={})",
        cfg.image_filename_str(),
        cfg.image_offset.get(),
        cfg.image_size.get(),
        cfg.has_flag(SD_FLAG_HAS_IMAGE),
    );
    println!(
        "  Flags:      autostart={} hold={} log={} fill_rest={} (fill=0x{:02x}) chipcfg={} profile={}",
        cfg.has_flag(SD_FLAG_AUTOSTART),
        cfg.has_flag(SD_FLAG_HOLD),
        cfg.has_flag(SD_FLAG_LOG_ENABLE),
        cfg.has_flag(SD_FLAG_FILL_REST),
        cfg.fill_byte,
        cfg.has_flag(SD_FLAG_HAS_CHIPCONFIG),
        cfg.has_flag(SD_FLAG_HAS_CHIPPROFILE),
    );
    println!("  SFDP len:   {} B", cfg.sfdp_len);
    println!("  CRC32:      0x{:08x}", cfg.crc32.get());
}
