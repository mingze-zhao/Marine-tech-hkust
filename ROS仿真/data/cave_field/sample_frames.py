"""Download a few individually CRC-checked PNGs from the authors' indexed ZIP."""
import argparse
import bisect
import concurrent.futures
import json
import struct
import subprocess
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent
URL = "https://zenodo.org/records/7828405/files/frames.zip?download=1"
ARCHIVE_BYTES = 1785867843
START_NS = 1372687208633787631


def fetch(start, end):
    n = end - start + 1
    if n > 2_000_000:
        raise ValueError("Requested frame or ZIP index exceeds expected size")
    raw = subprocess.run(["curl", "-fsSL", "--retry", "1", "--max-time", "60",
                          "--range", f"{start}-{end}", "--max-filesize", str(n),
                          URL], check=True, capture_output=True).stdout
    if len(raw) != n:
        raise ValueError("Unexpected range length")
    return raw


def central_directory():
    trailer = fetch(ARCHIVE_BYTES - 22, ARCHIVE_BYTES - 1)
    sig, _, _, _, _, size, offset, _ = struct.unpack("<4s4H2LH", trailer)
    if sig != b"PK\x05\x06":
        raise ValueError("Missing end of central directory")
    raw = fetch(offset, offset + size - 1)
    entries, pos = {}, 0
    while pos < len(raw):
        h = struct.unpack_from("<4s6H3I5H2I", raw, pos)
        if h[0] != b"PK\x01\x02":
            raise ValueError("Unexpected central directory entry")
        name = raw[pos+46:pos+46+h[10]].decode("utf-8")
        entries[name] = (h[-1], h[8], h[7], h[4])
        pos += 46 + sum(h[10:13])
    return entries


def read_member(entry, name):
    offset, size, crc, method = entry
    # The local header and filename are shorter than 256 bytes in this archive.
    record = fetch(offset, offset + 256 + size - 1)
    h = struct.unpack_from("<4s5H3I2H", record)
    start = 30 + h[-2] + h[-1]
    if h[0] != b"PK\x03\x04" or record[30:30+h[-2]].decode() != "frames/" + name:
        raise ValueError("Incorrect member at indexed offset")
    data = record[start:start+size]
    if method == 8:
        data = zlib.decompress(data, -15)
    if method not in (0, 8) or zlib.crc32(data) != crc or not data.startswith(b"\x89PNG"):
        raise ValueError("Invalid PNG data")
    return data


def main(offsets):
    target = ROOT / "camera_samples"
    target.mkdir(exist_ok=True)
    frames = [line.split() for line in (ROOT / "frames_timestamps.txt").read_text().splitlines()]
    times = [float(t) for _, t in frames]
    index = central_directory()
    def get(t):
        after = bisect.bisect_left(times, START_NS / 1e9 + t)
        k = min(range(max(0, after-1), min(len(times), after+1)),
                key=lambda i: abs(times[i]-START_NS/1e9-t))
        name, stamp = frames[k]
        data = read_member(index["frames/" + name], name)
        (target / name).write_bytes(data)
        return dict(file=name, stamp_s=stamp, elapsed_s=round(float(stamp)-START_NS/1e9, 3),
                    crc32=f"{zlib.crc32(data):08x}")

    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        manifest = list(pool.map(get, offsets))
    (target / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("elapsed_seconds", nargs="+", type=float)
    main(parser.parse_args().elapsed_seconds)
