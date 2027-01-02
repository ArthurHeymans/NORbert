"""Pack a directory into the NRBW bundle that the Tang Primer 20K serves (docs/web-ui.md)."""

import gzip
from pathlib import Path
import re
import struct
import sys

TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "application/javascript",
    ".wasm": "application/wasm",
}
FINGERPRINTED = re.compile(r"-[0-9a-f]{16}(?:_bg)?\.(?:js|css|wasm)$")
ENTRY_BYTES = 96


def pack(root):
    files = sorted((p for p in root.rglob("*") if p.is_file()), key=Path.as_posix)
    if not 0 < len(files) <= 64:
        sys.exit(f"{root}: {len(files)} files, expected 1 to 64")
    offset = 16 + len(files) * ENTRY_BYTES
    entries, blobs = b"", b""
    for file in files:
        name = f"/{file.relative_to(root).as_posix()}"
        if len(name.encode()) >= 48:
            sys.exit(f"path too long: {name}")
        data = gzip.compress(file.read_bytes(), 9, mtime=0)
        content_type = TYPES.get(file.suffix, "application/octet-stream")
        immutable = FINGERPRINTED.search(name) is not None
        entries += struct.pack(
            "<48s32sIIII",
            name.encode(), content_type.encode(), 1, immutable, offset + len(blobs), len(data),
        )
        blobs += data + bytes(-len(data) % 4)
    size = offset + len(blobs)
    if size > 4 * 1024 * 1024:
        sys.exit(f"bundle size {size} exceeds 4 MiB")
    return struct.pack("<4sIII", b"NRBW", 1, len(files), size) + entries + blobs


if __name__ == "__main__":
    bundle = pack(Path(sys.argv[1]))
    Path(sys.argv[2]).write_bytes(bundle)
    print(f"{sys.argv[2]}: {len(bundle)} bytes")
