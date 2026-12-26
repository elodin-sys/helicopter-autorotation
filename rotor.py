"""Longitudinal research model. SI units, positive sink, nose-up pitch.

Gavrilets, Mettler & Feron, MIT X-Cell model, equations 3-7 and 11-12.
See README for the limits of using this inflow closure in descent.
"""

from dataclasses import dataclass
from math import cos, hypot, pi, sin, sqrt
from typing import NamedTuple

G = 9.81
RPM = 30 / pi


@dataclass(frozen=True)
class Aircraft:
    mass: float = 8.2
    radius: float = 0.775
    chord: float = 0.058
    slope: float = 5.5
    cd: float = 0.024
    density: float = 1.225
    wake: float = 0.90
    inertia: float = 0.0798  # includes reflected tail inertia
    engine_inertia: float = 0.0152  # referred to main shaft
    pitch_inertia: float = 0.34
    drag_x: float = 0.10
    drag_z: float = 0.15
    hub: float = 0.235
    hinge: float = 54.0
    tail_radius: float = 0.13
    tail_chord: float = 0.029
    tail_ratio: float = 4.66
    tail_arm: float = 0.91
    friction: float = 0.035
    rated: float = 167.0
    skid_depth: float = 0.18
    skid_half: float = 0.19
    limit: str = "coefficient"
    dynamic_inflow: bool = False
    max_ct: float = 0.0055

    @property
    def area(self):
        return pi * self.radius**2

    @property
    def solidity(self):
        return 2 * self.chord / (pi * self.radius)


MIT = Aircraft()
# Illustrative Tempest-size test article. These are design assumptions,
# not a reconstruction of Stanford's undisclosed parameters.
LAB = Aircraft(
    mass=5.1,
    radius=0.75,
    chord=0.052,
    cd=0.014,
    inertia=0.080,
    pitch_inertia=0.21,
    drag_x=0.060,
    drag_z=0.095,
    hub=0.19,
    hinge=40.0,
    rated=1700 / RPM,
    skid_depth=0.16,
    skid_half=0.17,
    friction=0.025,
)


class Load(NamedTuple):
    thrust: float
    torque: float
    induced: float
    profile_w: float
    residual: float | None
    capped: bool
    uncertain: bool
    induced_rate: float


def inverse(p, omega, forward, sink, thrust):
    """Independent steady-thrust calculation for trim and the sign bench only."""
    if thrust <= 0 or omega <= 0:
        raise ValueError("positive thrust and shaft speed required")
    tip = omega * p.radius
    ct = thrust / (p.density * p.area * tip**2)
    mu = forward / tip
    d = sink / tip
    lam = sqrt(ct / (2 * p.wake))
    for _ in range(100):
        old = lam
        lam = 0.5 * (lam + ct / (2 * p.wake * hypot(mu, lam - d)))
        if abs(lam - old) < 1e-13:
            break
    else:
        raise ArithmeticError("no inverse inflow convergence")
    return (2 * ct / (p.slope * p.solidity) - (d - lam) / 2) / (1 / 3 + mu**2 / 2)


def apparent_mass(p):
    """Carpenter-Fridovitch uniform inflow approximation, in kg."""
    return 0.637 * (4 / 3) * p.density * p.area * p.radius


def disk(p, omega, forward, sink, collective, induced=None):
    """Solve for the steady wake or evaluate loads at the current induced speed.

    Dynamic mode integrates the net force on the effective air mass. We extend
    the axial model to forward flight with the same throughflow magnitude and
    wake factor as the steady solver. Recirculating descent remains uncertain.
    """
    if omega <= 0:
        raise ValueError("stopped or reversed shaft outside domain")
    tip = p.radius * omega
    mu = abs(forward) / tip
    d = sink / tip
    factor = p.density * p.area * tip**2
    if p.limit == "coefficient":
        cap = p.max_ct
    elif p.limit == "weight":
        cap = 2.5 * p.mass * G / factor
    else:
        raise ValueError(p.limit)
    a = p.slope * p.solidity / 4
    intercept = 2 * collective * (1 / 3 + mu**2 / 2) + d
    if induced is None:
        lam = steady_wake(intercept, a, cap, mu, d, p.wake)
    else:
        lam = induced / tip
    ideal = a * (intercept - lam)
    ct = max(-cap, min(cap, ideal))
    flux = 2 * p.wake * lam * hypot(mu, lam - d)
    rate = 0.0 if induced is None else (ct - flux) * factor / apparent_mass(p)
    # In dynamic mode the wake is not in equilibrium. Check air momentum
    # by integration in the harness, not by subtracting this derivative.
    residual = flux - ct if induced is None else None
    vi = lam * tip
    thrust = ct * factor
    profile = tip * factor * p.cd * p.solidity / 8 * (1 + 7 * mu**2 / 3)
    torque = (thrust * (vi - sink) + profile) / omega
    vh = sqrt(p.mass * G / (2 * p.density * p.area))
    # Screening flags, not an empirical vortex-ring boundary.
    uncertain = mu > 0.15 or (abs(forward) < 1.5 * vh and sink > 0.25 * vh) or ct < 0
    return Load(thrust, torque, vi, profile, residual, abs(ideal) > cap, uncertain, rate)


def steady_wake(intercept, a, cap, mu, d, wake):
    """Bracket the induced speed between zero and zero blade loading."""
    lo, hi = sorted((0.0, intercept))
    lam = (lo + hi) / 2
    for _ in range(42):
        ideal = a * (intercept - lam)
        ct = max(-cap, min(cap, ideal))
        speed = hypot(mu, lam - d)
        residual = 2 * wake * lam * speed - ct
        if abs(residual) < 1e-12:
            return lam
        if residual > 0:
            hi = lam
        else:
            lo = lam
        slope = 2 * wake * (speed + lam * (lam - d) / speed) if speed else 0.0
        if abs(ideal) < cap:
            slope += a
        guess = lam - residual / slope if slope > 0 else lo
        lam = guess if lo < guess < hi else 0.5 * (lo + hi)
    raise ArithmeticError("inflow residual failed")


def bench():
    def case(sink, forward=12.0):
        pitch = inverse(MIT, 167.0, forward, sink, MIT.mass * G)
        load = disk(MIT, 167.0, forward, sink, pitch)
        return {
            "plane_mps": forward,
            "sink_mps": sink,
            "pitch_rad": pitch,
            "induced_mps": load.induced,
            "main_Nm": load.torque,
            "main_W": 167 * load.torque,
            "omega_dot": -(load.torque + 0.25) / MIT.inertia,
        }

    low, high = 10.0, 12.0
    for _ in range(36):
        mid = (low + high) / 2
        if case(mid)["omega_dot"] > 0:
            high = mid
        else:
            low = mid
    return {
        "balance_mps": mid,
        "stored_J": MIT.inertia * 167**2 / 2,
        "available_to_140_J": MIT.inertia * (167**2 - 140**2) / 2,
        "rows": [case(0.0, 0.0), case(8.0), case(10.0), case(12.0)],
    }


class State(NamedTuple):
    x: float
    height: float
    vx: float
    sink: float
    pitch: float
    rate: float
    omega: float
    phase: float
    collective: float
    servo_rate: float = 0.0
    flap: float = 0.0
    work: float = 0.0
    induced: float = 0.0


class Command(NamedTuple):
    collective: float
    flap: float


class Forces(NamedTuple):
    main: Load
    drive: float
    tail: float
    x: float
    down: float
    moment: float
    power: float


def tail_torque(p, omega, drive):
    """Geared tail. Trimmed yaw approximation, no yaw dynamics."""
    wt = p.tail_ratio * omega
    area = pi * p.tail_radius**2
    solidity = 2 * p.tail_chord / (pi * p.tail_radius)
    profile = p.density * area * (wt * p.tail_radius) ** 3 * 0.024 * solidity / 8
    thrust = drive / p.tail_arm
    induced = thrust * sqrt(thrust / (2 * p.density * area)) / p.wake
    return (profile + induced) / wt


def forces(p, s, powered, wind):
    tilt = s.pitch + s.flap
    u = s.vx - wind
    parallel = u * cos(tilt) - s.sink * sin(tilt)
    normal = u * sin(tilt) + s.sink * cos(tilt)
    main = disk(
        p, s.omega, parallel, normal, s.collective, s.induced if p.dynamic_inflow else None
    )
    # The simplified governor feeds forward hover load. No governor or
    # engine braking is connected after clutch release.
    drive = 0.0
    if powered:
        drive = max(
            0.0, min(2000 / s.omega, main.torque + p.friction + 0.6 * (p.rated - s.omega))
        )
        for _ in range(5):
            qtail = tail_torque(p, s.omega, drive)
            drive = max(
                0.0,
                min(
                    2000 / s.omega,
                    main.torque + p.friction + p.tail_ratio * qtail + 0.6 * (p.rated - s.omega),
                ),
            )
    tail = tail_torque(p, s.omega, drive)
    dx = -0.5 * p.density * p.drag_x * u * abs(u)
    dz = -0.5 * p.density * p.drag_z * s.sink * abs(s.sink)
    fx = dx - main.thrust * sin(tilt)
    down = dz - main.thrust * cos(tilt)
    moment = p.hinge * s.flap + p.hub * main.thrust * sin(s.flap) - 0.9 * s.rate
    # Power into translational, pitching and shaft motion. The thrust work
    # cancels its throughflow term (apart from the wind contribution).
    shaft_losses = (p.tail_ratio * tail + p.friction) * s.omega
    power = (
        drive * s.omega
        - shaft_losses
        - main.profile_w
        - main.thrust * main.induced
        + dx * s.vx
        + dz * s.sink
        - main.thrust * sin(tilt) * wind
        + moment * s.rate
    )
    return Forces(main, drive, tail, fx, down, moment, power)


def derivative(p, s, cmd, powered, wind):
    f = forces(p, s, powered, wind)
    inertia = p.inertia + (p.engine_inertia if powered else 0.0)
    torque = f.drive - f.main.torque - p.tail_ratio * f.tail - p.friction
    servo = 36**2 * (cmd.collective - s.collective) - 36 * s.servo_rate
    return (
        s.vx,
        -s.sink,
        f.x / p.mass,
        G + f.down / p.mass,
        s.rate,
        f.moment / p.pitch_inertia,
        torque / inertia,
        s.omega,
        s.servo_rate,
        servo,
        (cmd.flap - s.flap) / 0.045,
        f.power,
        f.main.induced_rate,
    )


def rk4(p, s, cmd, powered, wind, dt):
    def advance(rate, step):
        return State(*(a + step * b for a, b in zip(s, rate)))

    def slope(state):
        return derivative(p, state, cmd, powered, wind)

    a = slope(s)
    b = slope(advance(a, dt / 2))
    c = slope(advance(b, dt / 2))
    d = slope(advance(c, dt))
    return advance(((w + 2 * x + 2 * y + z) / 6 for w, x, y, z in zip(a, b, c, d)), dt)


def clearance(p, s):
    return s.height - p.skid_depth * cos(s.pitch) - p.skid_half * abs(sin(s.pitch))


def energy(p, s, powered):
    return (
        p.mass * (G * s.height + 0.5 * (s.vx**2 + s.sink**2))
        + 0.5 * p.pitch_inertia * s.rate**2
        + 0.5 * (p.inertia + (p.engine_inertia if powered else 0.0)) * s.omega**2
    )


def powered_trim(p=LAB, height=20.0, vx=8.0):
    """Balance drag and weight at zero vertical speed."""
    from math import atan2

    drag = 0.5 * p.density * p.drag_x * vx * abs(vx)
    pitch = -atan2(drag, p.mass * G)
    pitch0 = inverse(p, p.rated, vx * cos(pitch), vx * sin(pitch), hypot(drag, p.mass * G))
    vi = disk(p, p.rated, vx * cos(pitch), vx * sin(pitch), pitch0).induced
    return State(0.0, height, vx, 0.0, pitch, 0.0, p.rated, 0.0, pitch0, induced=vi)
