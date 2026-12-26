"""Small, read-only Elodin 0.23 replay writer. Never open an existing DB to write."""

import struct
from pathlib import Path

import numpy as np


def varint(n):
    """Postcard encoding for unsigned integers and collection lengths."""
    if n < 0:
        raise ValueError("negative varint")
    out = bytearray()
    while n >= 128:
        out.append(128 | n & 127)
        n >>= 7
    out.append(n)
    return bytes(out)


def string(s):
    data = s.encode("utf-8")
    return varint(len(data)) + data


def component_id(name):
    value = 0xCBF29CE484222325
    for byte in name.encode():
        value = ((value ^ byte) * 0x100000001B3) & ((1 << 64) - 1)
    return value & ((1 << 63) - 1)


def log(path, extra, data):
    # AppendLog header counts committed bytes including itself. No pending head.
    with path.open("xb") as stream:
        stream.write(struct.pack("<QQQ", 24 + data.nbytes, 0, extra))
        stream.write(data.tobytes(order="C"))


class Recording:
    """Subset of libs/db and libs/impeller/wkt formats at elodin v0.23.0.

    Compact files have no space for appending. Always open with --read-only.
    """

    epoch = 1_000_000

    def __init__(self, path):
        self.path = Path(path)
        self.path.mkdir(parents=True, exist_ok=False)
        self.assets = self.path / "assets"
        self.assets.mkdir()

    def channel(self, name, seconds, values):
        t = np.asarray(seconds, dtype=float)
        data = np.asarray(values, dtype="<f8")
        if t.ndim != 1 or t.size < 2 or t[0] < 0 or not np.isfinite(t).all():
            raise ValueError(f"invalid timestamp array for {name}")
        stamps = np.rint(t * 1e6).astype("<i8") + self.epoch
        if not (np.diff(stamps) > 0).all():
            raise ValueError(f"non-increasing time for {name}")
        if data.ndim not in (1, 2) or len(data) != len(t) or not np.isfinite(data).all():
            raise ValueError(f"invalid values for {name}")
        if data.ndim == 1:
            data = data[:, None]
        width = data.shape[1]
        if not width:
            raise ValueError(name)
        key = component_id(name)
        folder = self.path / str(key)
        folder.mkdir()
        (folder / "schema").write_bytes(bytes([10, 1]) + varint(width))
        (folder / "metadata").write_bytes(varint(key) + string(name) + bytes([0]))
        log(folder / "index", int(stamps[0]), stamps)
        log(folder / "data", 8 * width, data)

    def finish(self):
        # DbConfig: recording, Duration(seconds,nanoseconds), string map.
        config = bytes([0, 0]) + varint(1_000_000) + varint(1)
        config += string("time.start_timestamp") + string(str(self.epoch))
        (self.path / "db_state").write_bytes(config)
