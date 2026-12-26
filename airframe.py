"""Original, scale-aware meshes for the native Editor. Geometry in ENU metres."""

import json
import struct
from collections import defaultdict
from math import cos, sin, tau

import numpy as np

# Paint, glazing, bare aluminium, carbon, rubber and field markings.
PALETTE = {
    "orange": "F05B23",
    "white": "EBEDE6",
    "navy": "19364A",
    "glass": "235977",
    "glint": "82C6D4",
    "metal": "85959E",
    "black": "162128",
    "yellow": "FFBD3A",
    "grass": "526F55",
    "grass2": "486650",
    "strip": "39454D",
    "pale": "BBC8BC",
    "bark": "594638",
    "fir": "214C46",
    "fir2": "2D5C4F",
}


class Mesh:
    def __init__(self):
        self.parts = defaultdict(list)

    def tri(self, color, a, b, c):
        self.parts[color].append((a, b, c))

    def quad(self, color, a, b, c, d):
        self.tri(color, a, b, c)
        self.tri(color, a, c, d)

    def box(self, color, center, size):
        x, y, z = np.asarray(size) / 2
        c = np.array(center)
        a, b, d, e, f, g, h, i = [
            c + v
            for v in [
                (-x, -y, -z),
                (x, -y, -z),
                (x, y, -z),
                (-x, y, -z),
                (-x, -y, z),
                (x, -y, z),
                (x, y, z),
                (-x, y, z),
            ]
        ]
        for q in [
            (a, e, d, b),
            (f, g, h, i),
            (a, b, g, f),
            (b, d, h, g),
            (d, e, i, h),
            (e, a, f, i),
        ]:
            self.quad(color, *q)

    def tube(self, color, start, end, radius, end_radius=None, n=12):
        a, b = np.array(start), np.array(end)
        axis = (b - a) / np.linalg.norm(b - a)
        k = np.eye(3)[np.argmin(abs(axis))]
        u = np.cross(axis, k)
        u /= np.linalg.norm(u)
        v = np.cross(axis, u)

        def rim(i):
            return cos(tau * i / n) * u + sin(tau * i / n) * v

        r = radius if end_radius is None else end_radius
        for i in range(n):
            u1, u2 = rim(i), rim(i + 1)
            self.quad(color, a + radius * u1, a + radius * u2, b + r * u2, b + r * u1)
            self.tri(color, a, a + radius * u2, a + radius * u1)
            self.tri(color, b, b + r * u1, b + r * u2)

    def save(self, path, paint=None):
        binary = bytearray()
        views = []
        access = []
        materials = []
        primitives = []

        def vector(data):
            start = len(binary)
            a = np.ascontiguousarray(data, dtype="<f4").reshape((-1, 3))
            binary.extend(a.tobytes())
            views.append(dict(buffer=0, byteOffset=start, byteLength=a.nbytes, target=34962))
            access.append(
                dict(
                    bufferView=len(views) - 1,
                    componentType=5126,
                    count=len(a),
                    type="VEC3",
                    min=a.min(0).tolist(),
                    max=a.max(0).tolist(),
                )
            )
            return len(access) - 1

        for key, tris in self.parts.items():
            hex_value = paint if key == "orange" and paint else PALETTE[key]
            rgb = [(x / 255) ** 2.2 for x in bytes.fromhex(hex_value)]
            materials.append(
                dict(
                    name=key,
                    doubleSided=True,
                    pbrMetallicRoughness=dict(
                        baseColorFactor=rgb + [1.0],
                        metallicFactor=0.55 if key == "metal" else 0.04,
                        roughnessFactor=0.19 if key == "glass" else 0.68,
                    ),
                )
            )
            points = np.array(tris)
            normals = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
            if np.any(np.linalg.norm(normals, axis=1) < 1e-10):
                raise ValueError("degenerate geometry")
            normals /= np.linalg.norm(normals, axis=1)[:, None]
            primitives.append(
                dict(
                    attributes={
                        "POSITION": vector(points),
                        "NORMAL": vector(np.repeat(normals, 3, axis=0)),
                    },
                    material=len(materials) - 1,
                )
            )
        meta = dict(
            asset={"version": "2.0"},
            scene=0,
            scenes=[{"nodes": [0]}],
            nodes=[{"mesh": 0, "name": path.stem}],
            meshes=[{"primitives": primitives}],
            materials=materials,
            accessors=access,
            bufferViews=views,
            buffers=[{"byteLength": len(binary)}],
        )
        desc = json.dumps(meta, separators=(",", ":")).encode()
        desc += b" " * (-len(desc) % 4)
        with path.open("wb") as out:
            out.write(
                struct.pack(
                    "<4sIIII", b"glTF", 2, 28 + len(desc) + len(binary), len(desc), 0x4E4F534A
                )
            )
            out.write(desc)
            out.write(struct.pack("<II", len(binary), 0x004E4942))
            out.write(binary)


def fuselage(p):
    m = Mesh()
    # Cross sections from exposed mechanics to the nose of the canopy.
    sections = [
        (-0.23, 0.045, 0.052, 0.025),
        (-0.13, 0.086, 0.092, 0.009),
        (0.015, 0.107, 0.113, 0.009),
        (0.12, 0.106, 0.11, 0.003),
        (0.23, 0.088, 0.086, -0.009),
        (0.32, 0.055, 0.054, -0.029),
        (0.361, 0.009, 0.011, -0.031),
    ]

    def ring(sec, i):
        x, w, h, z = sec
        return (x, w * cos(tau * i / 24), z + h * sin(tau * i / 24))

    for k, (a, b) in enumerate(zip(sections, sections[1:])):
        for i in range(24):
            color = "orange"
            if 1 <= k <= 4 and 1 <= i <= 10:
                color = "glass" if k != 2 else "navy"
                if i == 4 and k in [3, 4]:
                    color = "glint"
            if 13 <= i <= 22:
                color = "white" if i in (13, 22) else "navy"
            m.quad(color, ring(a, i), ring(a, i + 1), ring(b, i + 1), ring(b, i))
    for sec in (sections[0], sections[-1]):
        for i in range(24):
            m.tri("orange", (sec[0], 0, sec[3]), ring(sec, i), ring(sec, i + 1))
    m.tube("metal", (0, 0, 0.09), (0, 0, p.hub), 0.009)
    m.tube("black", (0, 0, 0.132), (0, 0, 0.148), 0.036)
    m.tube("navy", (-0.19, 0, 0.026), (-p.tail_arm, 0, 0.08), 0.021, 0.013)
    m.tube("metal", (-p.tail_arm, -0.045, 0.08), (-p.tail_arm, 0.018, 0.08), 0.021)
    m.box("orange", (-p.tail_arm + 0.13, 0, 0.066), (0.081, 0.265, 0.009))
    for y in (-0.007, 0.007):
        m.quad(
            "orange",
            (-p.tail_arm + 0.08, y, -0.092),
            (-p.tail_arm + 0.055, y, 0.191),
            (-p.tail_arm - 0.03, y, 0.225),
            (-p.tail_arm, y, -0.092),
        )
        m.quad(
            "navy",
            (-p.tail_arm + 0.066, 1.04 * y, 0.126),
            (-p.tail_arm + 0.055, 1.04 * y, 0.168),
            (-p.tail_arm - 0.025, 1.04 * y, 0.18),
            (-p.tail_arm - 0.02, 1.04 * y, 0.148),
        )
    for sign in (-1, 1):
        y = 0.103 * sign
        z = -p.skid_depth + 0.006
        m.tube("black", (-p.skid_half, y, z), (p.skid_half, y, z), 0.006)
        m.tube("black", (p.skid_half, y, z), (p.skid_half + 0.043, y, z + 0.028), 0.006)
        m.tube("metal", (-0.13, 0.062 * sign, -0.052), (-0.59, 0.006 * sign, 0.06), 0.004)
        for x in (-0.1, 0.11):
            m.tube("metal", (x, 0.046 * sign, -0.054), (x, y, z), 0.008)
            m.tube("yellow", (x - 0.014, y, z), (x + 0.014, y, z), 0.0065)
    return m


def rotor(radius, chord, tail=False):
    m = Mesh()

    def orient(x, y, z):
        return (x, z, y) if tail else (x, y, z)

    for sign in (-1, 1):
        for lo, hi, col in [
            (0, 0.115, "metal"),
            (0.115, 0.81, "black"),
            (0.81, 0.87, "white"),
            (0.87, 0.91, "black"),
            (0.91, 1.0, "yellow" if sign == 1 else "orange"),
        ]:
            m.box(
                col,
                orient(sign * radius * (hi + lo) / 2, 0, 0),
                orient(radius * (hi - lo), chord, 0.004 if tail else 0.009),
            )
    return m


def field():
    m = Mesh()
    m.box("grass", (24, 0, -0.102), (165, 118, 0.2))
    m.box("strip", (32, 0, -0.02), (80, 6, 0.04))
    for sign in (-1, 1):
        m.box("pale", (32, 2.78 * sign, 0.002), (79, 0.063, 0.003))
    # Mark every five metres with paired distance ticks and a 4 m target at 46 m.
    for x in range(0, 71, 5):
        for sign in (-1, 1):
            m.box("white", (x, 2.40 * sign, 0.002), (0.11, 0.48, 0.003))
        if x < 43 or x > 49:
            m.box("pale", (x, 0, 0.002), (1.65, 0.07, 0.003))
    for i in range(48):

        def arc(j, r):
            return (46 + r * cos(tau * j / 48), r * sin(tau * j / 48), 0.005)

        m.quad("yellow", arc(i, 1.77), arc(i, 1.89), arc(i + 1, 1.89), arc(i + 1, 1.77))
    for dx in (-0.47, 0.47):
        m.box("white", (46 + dx, 0, 0.006), (0.19, 1.64, 0.003))
    m.box("white", (46, 0, 0.006), (0.9, 0.18, 0.003))
    for i in range(36):
        x = -16 + 2.7 * i
        y = 14 + 4 * sin(i * 73)
        h = 2.7 + 1.4 * cos(7 * i)
        m.tube("bark", (x, y, 0), (x, y, 0.48 * h), 0.10, n=6)
        m.tube("fir" if i % 3 else "fir2", (x, y, h * 0.21), (x, y, h), 0.26 * h, 0.014, n=7)
    # Physical 9 m scale in the background of the flare.
    for x in (30, 40, 50):
        for h in range(9):
            m.tube("orange" if h % 2 == 0 else "white", (x, 5, h), (x, 5, h + 1), 0.041, n=8)
        m.box("yellow", (x, 5, 9), (0.65, 0.08, 0.075))
    return m


def write_assets(folder, p):
    fuselage(p).save(folder / "airframe.glb")
    rotor(p.radius, p.chord).save(folder / "main.glb")
    rotor(p.tail_radius, p.tail_chord, True).save(folder / "tail.glb")
    field().save(folder / "field.glb")
