#!/usr/bin/env python3
"""Generate a minimal FAT16 SD card hex image (first 64 sectors = 32 KiB)
containing NORBERT.CFG (512-byte zerocopy SdDefaultsConfig) and IMAGE.BIN (512 B)
for Verilator SoC simulation (tests/rv32_soc_tb.sv).
"""
import struct
import sys
import zlib

NUM_IMG_SECTORS = 64
PART_START_LBA = 1
RESERVED_SECTORS = 1
NUM_FATS = 2
SECTORS_PER_FAT = 17
ROOT_ENTRIES = 32
ROOT_SECTORS = (ROOT_ENTRIES * 32) // 512  # 2
DATA_CLUSTERS = 4100  # >= 4085 -> FAT16
PART_SECTORS = RESERVED_SECTORS + NUM_FATS * SECTORS_PER_FAT + ROOT_SECTORS + DATA_CLUSTERS

FAT1_LBA = PART_START_LBA + RESERVED_SECTORS                  # 2
FAT2_LBA = FAT1_LBA + SECTORS_PER_FAT                         # 19
ROOT_LBA = FAT2_LBA + SECTORS_PER_FAT                         # 36
DATA_LBA = ROOT_LBA + ROOT_SECTORS                            # 38 (cluster 2)


def make_norbert_cfg() -> bytes:
    # Matches sd-config/src/lib.rs SdDefaultsConfig (512 bytes exact)
    magic = b"NORBSD01"
    version = 1
    # AUTOSTART | HAS_CHIPCONFIG | HAS_CHIPPROFILE | HAS_IMAGE
    flags = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 4)
    image_offset = 0x100
    image_size = 512
    chip_size = 0x1000
    jedec_id = bytes([0xEF, 0x40, 0x18])
    addr_4byte = 0
    chip_erase_bursts = (chip_size // 8) - 1
    sfdp_len = 8
    fill_byte = 0xFF
    pad0 = b"\x00\x00"
    image_filename = b"IMAGE.BIN".ljust(32, b"\x00")
    chip_name = b"W25Q128JV".ljust(32, b"\x00")
    sfdp = (b"SFDP\x06\x01\x00\xFF" + b"\xFF" * 120)
    profile = bytes([2] + [0] * 127)
    reserved = b"\x00" * 152

    body = (
        magic
        + struct.pack("<HHIII", version, flags, image_offset, image_size, chip_size)
        + jedec_id
        + struct.pack("<BIBB", addr_4byte, chip_erase_bursts, sfdp_len, fill_byte)
        + pad0
        + image_filename
        + chip_name
        + sfdp
        + profile
        + reserved
    )
    assert len(body) == 508, len(body)
    crc = zlib.crc32(body) & 0xFFFF_FFFF
    return body + struct.pack("<I", crc)


def make_dir_entry(name11: bytes, attr: int, cluster: int, size: int) -> bytes:
    return struct.pack(
        "<11sBBBHHHHHHHL",
        name11,
        attr,
        0,     # ntres
        0,     # crt_time_tenth
        0,     # crt_time
        0x5A21,  # crt_date (2025-01-01)
        0x5A21,  # lst_acc_date
        (cluster >> 16) & 0xFFFF,
        0,     # wrt_time
        0x5A21,  # wrt_date
        cluster & 0xFFFF,
        size,
    )


def main() -> None:
    out_path = sys.argv[1] if len(sys.argv) > 1 else "fw/target/sd_test.hex"
    img = bytearray(NUM_IMG_SECTORS * 512)

    # 1. MBR at LBA 0: partition 0 (type 0x06 FAT16)
    part_entry = struct.pack(
        "<BBBBBBBBII",
        0x00, 0x00, 0x02, 0x00,  # boot, start CHS
        0x06,                    # FAT16
        0xFE, 0xFF, 0xFF,        # end CHS
        PART_START_LBA,
        PART_SECTORS,
    )
    img[446:462] = part_entry
    img[510:512] = b"\x55\xAA"

    # 2. FAT16 VBR at LBA 1
    vbr = bytearray(512)
    vbr[0:3] = b"\xEB\x3C\x90"
    vbr[3:11] = b"NORBERT "
    struct.pack_into(
        "<HBHBHHBHHHII",
        vbr,
        11,
        512,               # bytes per sector
        1,                 # sectors per cluster
        RESERVED_SECTORS,  # reserved sectors
        NUM_FATS,          # number of FATs
        ROOT_ENTRIES,      # root dir entries
        PART_SECTORS,      # total sectors (16-bit)
        0xF8,              # media descriptor
        SECTORS_PER_FAT,   # sectors per FAT
        63,                # sectors per track
        255,               # heads
        PART_START_LBA,    # hidden sectors
        0,                 # total sectors (32-bit)
    )
    vbr[36] = 0x80
    vbr[38] = 0x29
    struct.pack_into("<I", vbr, 39, 0x12345678)
    vbr[43:54] = b"NORBERT_SD "
    vbr[54:62] = b"FAT16   "
    vbr[510:512] = b"\x55\xAA"
    img[PART_START_LBA * 512 : (PART_START_LBA + 1) * 512] = vbr

    # 3. FAT1 & FAT2: cluster 0=0xFFF8, cluster 1=0xFFFF, cluster 2=EOC (NORBERT.CFG), cluster 3=EOC (IMAGE.BIN)
    for fat_lba in (FAT1_LBA, FAT2_LBA):
        off = fat_lba * 512
        struct.pack_into("<HHHH", img, off, 0xFFF8, 0xFFFF, 0xFFFF, 0xFFFF)

    # 4. Root directory at ROOT_LBA
    root_off = ROOT_LBA * 512
    img[root_off : root_off + 32] = make_dir_entry(b"NORBERT CFG", 0x20, 2, 512)
    img[root_off + 32 : root_off + 64] = make_dir_entry(b"IMAGE   BIN", 0x20, 3, 512)

    # 5. Cluster 2 (LBA 38): NORBERT.CFG
    cfg = make_norbert_cfg()
    img[DATA_LBA * 512 : (DATA_LBA + 1) * 512] = cfg

    # 6. Cluster 3 (LBA 39): IMAGE.BIN (known pattern)
    image_data = bytes((i ^ 0xA5) & 0xFF for i in range(512))
    img[(DATA_LBA + 1) * 512 : (DATA_LBA + 2) * 512] = image_data

    with open(out_path, "w") as f:
        for b in img:
            f.write(f"{b:02x}\n")
    print(f"Generated {out_path} ({len(img)} bytes, FAT16, NORBERT.CFG + IMAGE.BIN)")


if __name__ == "__main__":
    main()
