"""Digitize the eight vector panels in Figure 3 of Abbeel et al. (ISER 2008).

Only the report generator imports this module. Never use plot coordinates as
measurements, actuator input, or initial conditions in the flight loop.
"""

import csv
import hashlib
import json
from io import BytesIO
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from pypdf import PdfReader

URL = "https://ai.stanford.edu/~pabbeel/pubs/AbbeelCoatesHunterNg_aaoarch_iser2008.pdf"
SHA256 = "e382a6e2ac4dbda1426a5d7965a2da0b4ed968813f28b3c0a1b7df0e0bfcfc12"
# Panels appear by row, with the flight column first. Each has a separate scale.
SCALES = [(700, 1200), (750, 1200), (-5, 35), (0, 30), (0, 12), (0, 9), (-30, 20), (-25, 20)]
NAMES = ("rpm", "height_m", "forward_mps", "pitch_deg")
SERIES = ("flight", "stanford_sim")
VERTICES = (16893, 12764, 16585, 11472, 16957, 13100, 17154, 13233)


def fetch(path):
    if path.exists():
        data = path.read_bytes()
    else:
        with urlopen(URL, timeout=45) as source:
            data = source.read()
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise ValueError(
            "Unexpected Stanford PDF. Check the revision before changing plot scales."
        )
    if not path.exists():
        path.parent.mkdir(exist_ok=True, parents=True)
        path.write_bytes(data)
    return data


def strokes(pdf):
    panels = []
    for args, op in PdfReader(BytesIO(pdf)).pages[7].get_contents().operations:
        if op == b"f*":
            panels.append([])
        elif op == b"m":
            line = [tuple(map(float, args))]
        elif op == b"l":
            line.append(tuple(map(float, args)))
        elif op == b"S":
            panels[-1].append(line)
    if len(panels) != 8:
        raise ValueError("Expected eight Figure 3 axes")
    return panels


def curves(panel, index):
    """Join descending-time chunks by their common endpoints within each path."""
    (x0, y0), _, (x1, y1) = panel[0][:3]
    lo, hi = SCALES[index]
    paths = []
    direct = []
    for line in panel[1:]:
        if not all(x0 < x < x1 and y1 < y < y0 for x, y in line):
            continue  # borders, labels and tick marks
        chunk = [
            ((x - x0) * 10 / (x1 - x0) - 4, lo + (y - y0) * (hi - lo) / (y1 - y0))
            for x, y in line
        ]
        if index in (2, 3):
            # Intersect ungrouped strokes too, independent of path stitching.
            direct.extend(
                x + (9 - y) * (u - x) / (v - y)
                for (x, y), (u, v) in zip(chunk, chunk[1:])
                if y > 9 >= v
            )
        # Each new path starts with the final second before the flare. The
        # drawing orders earlier chunks backwards, then the post-flare chunks.
        if paths and paths[-1][0] == chunk[-1]:
            paths[-1] = chunk[:-1] + paths[-1]
        elif chunk[0][0] < -0.99 and -0.02 < chunk[-1][0] < 0:
            paths.append(chunk)
        else:
            paths[-1].extend(chunk)
    result = [np.array(sorted(set(p))) for p in paths]
    if len(result) != (26, 20)[index % 2] or sum(map(len, result)) != VERTICES[index]:
        raise ValueError(f"Unexpected path or vertex count in panel {index}")
    if any((np.diff(c[:, 0]) <= 0).any() for c in result):
        raise ValueError("Time reversal or duplicate time")
    if direct:
        np.testing.assert_allclose(sorted(direct), sorted(map(crossing, result)), atol=1e-8)
    return result


def crossing(c):
    x, y = c.T
    indices = np.flatnonzero((y[:-1] > 9) & (y[1:] <= 9))
    if len(indices) != 1:
        raise ValueError("Expected one downward crossing at 9 m per altitude path")
    i = indices[0]
    return x[i] + (9 - y[i]) * (x[i + 1] - x[i]) / (y[i + 1] - y[i])


def at(c, seconds):
    return np.interp(seconds, *c.T, left=np.nan, right=np.nan)


def stats(paths, t):
    values = np.array([at(c, t) for c in paths])
    values = values[np.isfinite(values)]
    if not values.size:
        return [0, None, None, None]
    return [len(values), *map(float, np.percentile(values, [0, 50, 100]))]


def extract(path=Path(".cache/stanford.pdf")):
    return [curves(p, i) for i, p in enumerate(strokes(fetch(path)))]


def summarize(panels):
    result = {
        "source": URL,
        "sha256": SHA256,
        "page": 8,
        "figure": 3,
        "reported_landings": 25,
        "plot_paths_per_channel": {"flight": 26, "stanford_sim": 20},
        "interpretation": "Vector paths, not raw telemetry. Trial identities unknown. Forward speed units follow section 4.3. Do not combine channel medians into a flight.",
        "vertices_in_row_order": list(VERTICES),
    }
    for name, panel in zip(SERIES, panels[2:4]):
        tc = np.array([crossing(c) for c in panel])
        adjusted = [at(c, t + 2) for c, t in zip(panel, tc)]
        result[name] = {
            "median_crossing_ms": float(np.median(tc) * 1000),
            "median_flare_height_m": stats(panel, 0)[2],
            "height_2s_after_flare_m": stats(panel, 2)[2],
            "height_2s_after_crossing_m": float(np.median(adjusted)),
        }
    for field in ("height_2s_after_flare_m", "height_2s_after_crossing_m"):
        result["gap_" + field] = result["stanford_sim"][field] - result["flight"][field]
    return result


def export(panels, folder):
    folder.mkdir(parents=True, exist_ok=True)
    report = summarize(panels)
    (folder / "reference.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    with (folder / "figure3.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["series", "channel", "flare_seconds", "paths", "min", "median", "max"])
        for j, paths in enumerate(panels):
            for tick in range(-80, 121):
                w.writerow([SERIES[j % 2], NAMES[j // 2], tick / 20, *stats(paths, tick / 20)])
    return report


if __name__ == "__main__":
    print(json.dumps(export(extract(), Path("build")), indent=2))
