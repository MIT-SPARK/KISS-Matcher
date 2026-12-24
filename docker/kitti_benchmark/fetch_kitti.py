"""Fetch only the KITTI odometry files that the benchmark needs.

The 80 GB laser archive is public on the KITTI server and supports HTTP range requests, so single scans are read
out of it (about 2 MB each; the full list needs 1112 scans, 2.2 GB). Usage:

    fetch_kitti.py <pairs.txt> <output folder> [threads]

Writes <output>/<seq>/<frame>.bin, <output>/poses/<seq>.txt and <output>/calib/<seq>.txt. As in the authors' result
files (issue #32), the poses are those of SemanticKITTI for sequences 08 and 09 and the official ones for 10.
KITTI: CC BY-NC-SA 3.0, https://www.cvlibs.net/datasets/kitti/; SemanticKITTI: http://www.semantic-kitti.org/
"""
import io
import struct
import sys
import time
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import requests

BASE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"
POSES = BASE + "data_odometry_poses.zip"
CALIB = BASE + "data_odometry_calib.zip"
SCANS = BASE + "data_odometry_velodyne.zip"
SEMANTIC = "https://www.semantic-kitti.org/assets/data_odometry_labels.zip"


def get_range(url, first, last, tries=8):
    """Return bytes first..last (inclusive) of a file on the server."""
    for attempt in range(tries):
        try:
            answer = requests.get(
                url, headers={"Range": f"bytes={first}-{last}"}, timeout=60
            )
            if answer.status_code == 206 and len(answer.content) == last - first + 1:
                return answer.content
        except requests.RequestException as error:
            print("retry:", error, file=sys.stderr)
        time.sleep(2 * (attempt + 1))
    raise RuntimeError(f"cannot read {url} bytes {first}-{last}")


class RemoteFile(io.RawIOBase):
    """Read-only seekable view of a file on the server, for zipfile."""

    def __init__(self, url):
        super().__init__()
        self.url = url
        head = requests.head(url, timeout=60)
        head.raise_for_status()
        self.size = int(head.headers["Content-Length"])
        self.pos = 0

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = offset + (0, self.pos, self.size)[whence]
        return self.pos

    def read(self, count=-1):
        count = self.size - self.pos if count < 0 else min(count, self.size - self.pos)
        if count == 0:
            return b""
        data = get_range(self.url, self.pos, self.pos + count - 1)
        self.pos += count
        return data


def main():
    pairs = [line.split() for line in Path(sys.argv[1]).read_text().splitlines()]
    out = Path(sys.argv[2])
    threads = int(sys.argv[3]) if len(sys.argv) > 3 else 4
    wanted = sorted({(seq, int(k)) for seq, i, j in pairs for k in (i, j)})
    sequences = sorted({seq for seq, _ in wanted})

    for seq in sequences:
        pose = (POSES, f"dataset/poses/{seq}.txt")
        if seq in ("08", "09"):
            pose = (SEMANTIC, f"dataset/sequences/{seq}/poses.txt")
        calib = (CALIB, f"dataset/sequences/{seq}/calib.txt")
        for folder, (archive, member) in (("poses", pose), ("calib", calib)):
            target = out / folder / f"{seq}.txt"
            if not target.exists():
                target.parent.mkdir(parents=True, exist_ok=True)
                with zipfile.ZipFile(RemoteFile(archive)) as remote:
                    target.write_bytes(remote.read(member))

    missing = [(s, k) for s, k in wanted if not (out / s / f"{k:06d}.bin").exists()]
    print(f"[fetch] {len(wanted)} scans needed, {len(missing)} to download", flush=True)
    if not missing:
        return
    with zipfile.ZipFile(RemoteFile(SCANS)) as remote:
        index = {info.filename: info for info in remote.infolist()}

    def fetch(item):
        seq, frame = item
        info = index[f"dataset/sequences/{seq}/velodyne/{frame:06d}.bin"]
        header = get_range(SCANS, info.header_offset, info.header_offset + 29)
        start = info.header_offset + 30 + sum(struct.unpack("<HH", header[26:30]))
        data = get_range(SCANS, start, start + info.compress_size - 1)
        if info.compress_type == zipfile.ZIP_DEFLATED:
            data = zlib.decompress(data, -15)
        if zlib.crc32(data) != info.CRC:
            raise RuntimeError(f"checksum of {info.filename}")
        target = out / seq / f"{frame:06d}.bin"
        target.parent.mkdir(parents=True, exist_ok=True)
        part = target.with_suffix(".part")
        part.write_bytes(data)
        part.rename(target)

    with ThreadPoolExecutor(threads) as pool:
        list(pool.map(fetch, missing))
    print("[fetch] done", flush=True)


if __name__ == "__main__":
    main()
