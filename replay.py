"""Pack a completed, unaltered trajectory into an offline Elodin recording."""

import numpy as np

from airframe import fuselage, write_assets
from telemetry import Recording


def poses(x, z, pitch, flap, phase, p):
    """ENU position. Elodin expects x,y,z,w quaternion, then translation.

    Positive nose-up rotates about -Y. Main turns clockwise from above.
    """
    zero = np.zeros_like(x)

    def about_y(angle, dx, dz):
        return np.column_stack(
            [zero, -np.sin(angle / 2), zero, np.cos(angle / 2), dx, zero, dz]
        )

    body = about_y(pitch, x, z)
    angle = pitch + flap
    sp, cp = np.sin(angle / 2), np.cos(angle / 2)
    ss, cs = np.sin(phase / 2), np.cos(phase / 2)
    main = np.column_stack(
        [
            sp * ss,
            -sp * cs,
            -cp * ss,
            cp * cs,
            x - p.hub * np.sin(pitch),
            zero,
            z + p.hub * np.cos(pitch),
        ]
    )
    tail = about_y(
        pitch + p.tail_ratio * phase,
        x - p.tail_arm * np.cos(pitch) - 0.08 * np.sin(pitch),
        z - p.tail_arm * np.sin(pitch) + 0.08 * np.cos(pitch),
    )
    tail[:, 5] = -0.045
    return body, main, tail


def record(run, folder, p):
    rows = run.rows
    t = np.array([r["time"] for r in rows])
    # At most one fractional final step can round to the prior microsecond.
    keep = np.r_[np.diff(np.rint(t * 1e6)) > 0, True]
    t = t[keep]

    def field(key):
        return np.array([r[key] for r in rows], dtype=float)[keep]

    pitch = np.deg2rad(field("pitch"))
    flap = np.deg2rad(field("flap"))
    db = Recording(folder)
    write_assets(db.assets, p)
    channels = poses(field("x"), field("height"), pitch, flap, field("phase"), p)
    for name, values in zip(("heli", "main", "tail"), channels):
        db.channel(name + ".world_pos", t, values)
    for key in rows[0]:
        if key == "time":
            continue
        data = field(key)
        ok = np.isfinite(data)
        if key != "rpm_seen" and not ok.all():
            raise ValueError(key)
        if ok.sum() >= 2:
            db.channel("heli." + key, t[ok], data[ok])
    zero = np.zeros_like(t)
    db.channel(
        "heli.lift",
        t,
        field("thrust")[:, None]
        * np.column_stack([-np.sin(pitch + flap), zero, np.cos(pitch + flap)]),
    )
    db.channel("heli.velocity", t, np.column_stack([field("vx"), zero, -field("sink")]))
    db.finish()


def comparison(flights, folder, p):
    """Show three experiments on a shared clock, cropped before first support."""
    db = Recording(folder)
    write_assets(db.assets, p)
    # Only one lane owns the fractional first-contact sample. Keep that
    # event in its single-flight replay and end here on the last shared tick.
    end = min(r.rows[-1]["time"] for r in flights.values())
    end = np.floor(end * 1000) / 1000
    common = None
    layout = (
        ("nominal", "baseline", 1.9, "EABD44"),
        ("height_delay", "delayed", 0.0, "F05B23"),
        ("height_predicted", "corrected", -1.9, "13B9B2"),
    )
    for name, label, lane, paint in layout:
        fuselage(p).save(db.assets / (label + ".glb"), paint)
        rows = [r for r in flights[name].rows if r["time"] <= end]

        def field(key, rows=rows):
            return np.array([r[key] for r in rows], dtype=float)

        t = field("time")
        if common is None:
            common = t
        elif not np.array_equal(t, common):
            raise ValueError(f"{name} does not share the comparison sample clock")
        parts = poses(
            field("x"),
            field("height"),
            np.deg2rad(field("pitch")),
            np.deg2rad(field("flap")),
            field("phase"),
            p,
        )
        for part, values in zip(("world_pos", "main", "tail"), parts):
            values[:, 5] += lane
            db.channel(label + "." + part, t, values)
        for key in ("height", "sink", "vx", "rpm", "pitch", "flare", "estimate", "range_m"):
            db.channel(label + "." + key, t, field(key))
    db.finish()
