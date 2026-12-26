"""Headless validation of generated Elodin recordings and camera framing."""

import json
import re
import struct
from itertools import product
from math import radians, tan
from pathlib import Path

import numpy as np

from telemetry import component_id


def read_channel(db, name):
    channel = db / str(component_id(name))
    times = np.fromfile(channel / "index", dtype="<i8", offset=24)
    data = np.fromfile(channel / "data", dtype="<f8", offset=24).reshape(len(times), -1)
    if len(times) < 2 or np.any(np.diff(times) <= 0) or not np.isfinite(data).all():
        raise ValueError(f"Invalid samples in {db} {name}")
    return times, data


def bounds(asset):
    """Local bounding box of the single untransformed mesh written by airframe.py."""
    data = asset.read_bytes()
    size = struct.unpack_from("<I", data, 12)[0]
    glb = json.loads(data[20 : 20 + size])
    spans = [
        glb["accessors"][p["attributes"]["POSITION"]] for p in glb["meshes"][0]["primitives"]
    ]
    low = np.min([s["min"] for s in spans], axis=0)
    high = np.max([s["max"] for s in spans], axis=0)
    return np.array(list(product(*zip(low, high))))


def world_corners(pose, asset):
    points = bounds(asset)[None, :, :]
    q = pose[:, None, :3]
    if not np.allclose(np.linalg.norm(pose[:, :4], axis=1), 1, atol=1e-8, rtol=0):
        raise ValueError(f"Invalid orientation for {asset}")
    cross = 2 * np.cross(q, points)
    return pose[:, None, 4:] + points + pose[:, None, 3:4] * cross + np.cross(q, cross)


def check_camera(db, layout, aspect=1.2):
    """All bounding-box corners must fit throughout the comparison, even at flare."""
    line = next(row for row in layout.splitlines() if row.strip().startswith("viewport "))

    def offset(field):
        expr = line.split(field + '="')[1].split('"')[0]
        prefix = "delayed.world_pos + ("
        if not expr.startswith(prefix) or not expr.endswith(")"):
            raise ValueError(f"Unrecognized camera expression {expr}")
        return np.fromstring(expr[len(prefix) : -1], sep=",")[-3:]

    eye = offset("pos")
    forward = offset("look_at") - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    slope = tan(radians(float(line.split("fov=")[1].split()[0])) / 2)
    clock, target = read_channel(db, "delayed.world_pos")
    worst = 0.0
    for lane in ("baseline", "delayed", "corrected"):
        for part, asset in (("world_pos", lane), ("main", "main"), ("tail", "tail")):
            ticks, pose = read_channel(db, lane + "." + part)
            if not np.array_equal(clock, ticks):
                raise ValueError(f"Time mismatch for {lane}.{part}")
            corners = world_corners(pose, db / "assets" / (asset + ".glb"))
            rays = corners - target[:, None, 4:] - eye
            depth = rays @ forward
            if np.min(depth) < 0.05:
                raise ValueError(f"Camera crosses {lane}.{part}")
            u = np.abs(rays @ right) / (slope * depth * aspect)
            v = np.abs(rays @ up) / (slope * depth)
            worst = max(worst, np.max(u), np.max(v))
    print(f"{db}: {len(clock)} camera samples, {aspect:.2f} aspect, max extent {worst:.3f}")
    if worst >= 1:
        raise ValueError(f"Aircraft crosses the comparison frame in {db}")


def verify(db, schematic):
    source = Path(schematic).read_text(encoding="utf-8")
    for asset in re.findall(r'glb path="db:([^"]+)"', source):
        if not (db / "assets" / asset).is_file():
            raise FileNotFoundError(asset)
    for name in set(re.findall(r"\b[a-z_]+\.[a-z_]+\b", source)):
        if not name.endswith(".glb"):
            read_channel(db, name)
    if schematic == "compare.kdl":
        check_camera(db, source)


if __name__ == "__main__":
    for case in ("comparison", "wake_comparison"):
        verify(Path("build/run") / case / "db", "compare.kdl")
    for case in (
        "nominal",
        "height_delay",
        "height_predicted",
        "missed_raw",
        "missed_guard",
        "wake_nominal",
        "wake_delay",
        "wake_predicted",
    ):
        verify(Path("build/run") / case / "db", "landing.kdl")
    verify(Path("build/drop/db"), "drop.kdl")
