"""Guided rotor drop, NACA TN 2870. SI units except original plot axes.

Figure 19 picks follow the Elodin #1113 primer. Figure 20 points are
independent readings of dashed lines from the scan identified in README.
Only initial conditions and apparatus parameters enter the integrator.
"""

import argparse
import csv
from dataclasses import dataclass, replace
from math import pi, radians, sqrt
from pathlib import Path

import numpy as np

from rotor import MIT, RPM, Aircraft, disk
from telemetry import Recording

GRAVITY = 9.80665
RADIUS = 4 * 0.3048


@dataclass(frozen=True)
class Rig:
    loading: float  # lbf/ft²
    inertia: float  # slug ft²
    duration: float  # s
    rpm: float  # approximate starting speed from Figure 15

    def rotor(self):
        return Aircraft(
            mass=self.loading * pi * 4**2 * 0.45359237,
            radius=RADIUS,
            chord=0.0796 * pi * RADIUS / 2,
            inertia=self.inertia * 1.355817948,
            slope=5.75,
            cd=0.010,
            wake=1.0,
            dynamic_inflow=True,
        )


# The 0.295 and 0.491 runs in Fig. 15 have slightly different pitch times.
# Treat their RPM readings as proxies, not synchronized measurements.
RIGS = {
    "light": Rig(0.295, 1.25, 0.26, 425),
    "heavy": Rig(0.855, 1.25, 0.25, 750),
    "holdout": Rig(0.491, 0.66, 0.20, 560),
    "flagged": Rig(0.246, 0.66, 0.23, 435),
}

# Positive down. Local y pixels at 0.2 s intervals. Figure 19 was rendered
# at 3060 px, offset (400, 1050). Figure 20 uses the full 1500 px page.
PICKS = {
    "light": (742, 60.75, [0, 375, 554, 645, 716, 797, 888, 955, 1011]),
    "heavy": (742, 60.75, [-545, -250, 70, 152, 210, 270, 331, 405, 492, 608, 540]),
    "holdout": (964, 36.2, [391, 625, 709, 727, 705, 652]),
    "flagged": (964, 36.2, [576, 837, 924, 983, 1031, 1069]),
}


def measurements(name):
    zero, scale, y = PICKS[name]
    return (zero - np.array(y)) * 0.3048 / scale


def run_drop(rig, start, seconds, hz=1000, curvature=1.0, scale_limit=False):
    """Integrate displacement, sink, shaft speed and wake using the flight disk.

    Force balance sets the initial induced velocity from zero-pitch blade
    loading. No trim constraint is applied after t=0. In particular a
    disagreement in initial torque or momentum flux is allowed to persist.
    """
    if not -1 <= curvature <= 1 or hz <= 0 or hz % 5 or seconds <= 0:
        raise ValueError("need monotone pitch, positive duration and a 0.2 s sample grid")
    p = rig.rotor()
    if scale_limit:
        # Hold blade loading CT/solidity fixed instead of the MIT disk coefficient.
        p = replace(p, max_ct=MIT.max_ct * p.solidity / MIT.solidity)
    omega = rig.rpm / RPM
    gain = p.slope * p.solidity / 4
    vi = start - p.mass * GRAVITY / (gain * p.density * p.area * omega * RADIUS)
    state = np.array([0.0, start, omega, vi])

    def rhs(t, y):
        _, v, w, induced = y
        f = min(t / rig.duration, 1.0)
        angle = 12.5 * (f + curvature * f * (1 - f))
        load = disk(p, w, 0.0, v, radians(angle), induced)
        rate = np.array(
            [v, GRAVITY - load.thrust / p.mass, -load.torque / p.inertia, load.induced_rate]
        )
        return rate, load, angle

    steps = round(seconds * hz)
    h = 1 / hz
    rows = []
    for k in range(steps + 1):
        t = k * h
        a, load, angle = rhs(t, state)
        x, v, w, induced = state
        rows.append((t, x, v, w * RPM, induced, angle, load.thrust, load.torque, load.capped))
        if k < steps:
            b = rhs(t + h / 2, state + h * a / 2)[0]
            c = rhs(t + h / 2, state + h * b / 2)[0]
            d = rhs(t + h, state + h * c)[0]
            state += h * (a + 2 * b + 2 * c + d) / 6
    return np.asarray(rows)


FIELDS = ("time", "travel", "sink", "rpm", "induced", "pitch", "thrust", "torque", "capped")


def turnaround(t, v):
    """First downward-to-upward crossing by linear interpolation."""
    for i in range(1, len(t)):
        if v[i - 1] > 0 >= v[i]:
            fraction = v[i - 1] / (v[i - 1] - v[i])
            return float(t[i - 1] + fraction * (t[i] - t[i - 1]))
    return None


def analyze(name, db, dest):
    observed = measurements(name)
    times = np.arange(len(observed)) * 0.2
    rig = RIGS[name]
    data = run_drop(rig, observed[0], times[-1])
    t, sink = data[:, 0], data[:, 2]
    predicted = np.interp(times, t, sink)
    # Initial speed is an input. Never count it as a successful prediction.
    rmse = sqrt(np.mean((predicted[1:] - observed[1:]) ** 2))
    for key, values in zip(FIELDS[1:], data.T[1:]):
        db.channel(name + "." + key, t, values)
    db.channel(name + ".observed", times, observed)
    np.savetxt(dest / f"{name}.csv", data, delimiter=",", header=",".join(FIELDS), comments="")
    with (dest / f"{name}_errors.csv").open("x", newline="") as f:
        table = csv.writer(f)
        table.writerow(("time_s", "observed_mps", "model_mps", "difference_mps", "band_mps"))
        band = 0.15 + 0.04 * abs(observed)
        table.writerows(zip(times, observed, predicted, predicted - observed, band))

    # Independent RPM check where Fig. 15 has the same duration as Fig. 19.
    if name == "heavy":
        rpm_y = np.array([223, 264, 310, 352, 390, 425])
        rpm = (773 - rpm_y) * 800 / (773 - 186)
        rpm_times = np.arange(len(rpm)) * 0.4
        db.channel(name + ".observed_rpm", rpm_times, rpm)
        error = np.interp(rpm_times, t, data[:, 3]) - rpm
        rms = sqrt(np.mean(error[1:] ** 2))
        print(f"heavy shaft RMSE={rms:.1f} rpm, end={error[-1]:+.1f} rpm")

    def impulse(speed):
        return rig.rotor().mass * (GRAVITY * times[-1] + speed[0] - speed[-1])

    def turn(time, values):
        when = turnaround(time, values)
        return "none" if when is None else f"{when:.3f}"

    # The exact flash timings were not tabulated. Reverse the curvature
    # with identical endpoints to show sensitivity to pitch history.
    late = run_drop(rig, observed[0], times[-1], curvature=-1.0)
    scaled = run_drop(rig, observed[0], times[-1], scale_limit=True)
    db.channel(name + ".scaled", t, scaled[:, 2])
    scaled_error = np.interp(times, t, scaled[:, 2]) - observed
    print(
        f"{name} scaled CT RMSE={sqrt(np.mean(scaled_error[1:] ** 2)):.3f} m/s, "
        f"minimum={min(scaled[:, 2]):.3f} m/s, reversal={turn(t, scaled[:, 2])} s"
    )
    print(
        f"{name} RMSE={rmse:.3f} m/s, reversal (data/model)={turn(times, observed)}/"
        f"{turn(t, sink)} s, min={min(observed):.3f}/{min(sink):.3f} m/s, "
        f"t_min={times[np.argmin(observed)]:.3f}/{t[np.argmin(sink)]:.3f} s, "
        f"travel={np.trapezoid(observed, times):.3f}/{data[-1, 1]:.3f} m, "
        f"impulse={impulse(observed):.2f}/{impulse(predicted):.2f} Ns, "
        f"capped={np.mean(data[:, -1]):.0%}, "
        f"late ramp changes final sink by {late[-1, 2] - sink[-1]:+.3f} m/s"
    )


def build(dest):
    dest.mkdir(parents=True, exist_ok=False)
    db = Recording(dest / "db")
    for name in RIGS:
        analyze(name, db, dest)
    db.finish()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("build/drop"))
    build(parser.parse_args().out)
