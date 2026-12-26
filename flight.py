"""Time-stepped experiments. The guidance law receives packets only."""

from collections import deque
from dataclasses import dataclass
from math import cos, degrees, isfinite, pi, radians, sin, sqrt
from random import Random
from statistics import median
from typing import NamedTuple

from rotor import (
    G,
    LAB,
    RPM,
    Aircraft,
    Command,
    apparent_mass,
    clearance,
    energy,
    forces,
    powered_trim,
    rk4,
)

TURN = 2 * pi


def clamp(x, low, high):
    return max(low, min(high, x))


class Tachometer:
    """One pickup per turn. A missed edge and a real slowdown are ambiguous.

    The guarded estimator provisionally treats a doubled period as a lost
    edge only once. Another long interval overrides that hypothesis.
    """

    def __init__(self, guard=True):
        self.guard = guard
        self.recent = deque(maxlen=4)
        self.last = None
        self.rpm = None
        self.suspect = False
        self.count = 0

    def edge(self, t_us):
        if self.last is not None:
            if t_us <= self.last:
                raise ValueError("non-increasing pulse timestamp")
            period = t_us - self.last
            baseline = median(self.recent) if self.recent else period
            if self.guard and not self.suspect and 1.7 < period / baseline < 2.3:
                self.suspect = True
                period /= 2
            else:
                if self.suspect and period > 1.6 * baseline:
                    self.recent.clear()
                self.suspect = False
            self.recent.append(period)
            self.rpm = 60e6 / period
        self.last = t_us
        self.count += 1


class Packet(NamedTuple):
    time: float
    height: float
    range_age: float
    sink: float
    speed: float
    pitch: float
    rate: float
    rpm: float
    age: float


class Guidance:
    """Exploratory controller for the laboratory surrogate only."""

    def __init__(self, trim, trigger=9.0, predict=False):
        self.trim = trim
        self.trigger = trigger
        self.flare = None
        self.predict = predict
        self.height_estimate = None
        self.velocities = deque()

    def estimate_height(self, m):
        """Advance an old height sample with the last few measured sink rates."""
        if not self.predict:
            return m.height
        self.velocities.append((m.time, m.sink))
        start = m.time - m.range_age
        while len(self.velocities) > 1 and self.velocities[1][0] <= start:
            self.velocities.popleft()
        t0, v0 = self.velocities[0]
        height = m.height
        for t1, v1 in list(self.velocities)[1:]:
            t = max(start, t0)
            v = v0 + (v1 - v0) * (t - t0) / (t1 - t0)
            height -= 0.5 * (v + v1) * (t1 - t)
            t0, v0 = t1, v1
        return height

    def update(self, m, released):
        self.height_estimate = self.estimate_height(m)
        if not released:
            return Command(self.trim, 0.0)
        if self.flare is None and self.height_estimate <= self.trigger:
            self.flare = m.time
        if self.flare is None:
            pitch_goal = radians(-2.7 + 2.5 * (m.speed - 8))
            sink_goal = 5.0
        else:
            above = max(0.0, self.height_estimate - 0.16)
            sink_goal = max(0.65, min(5.0, sqrt(2 * 1.56 * above)))
            pitch_goal = radians(clamp(8 * (m.speed - 0.10), -5, 18) * clamp(above / 1.1, 0, 1))
        flap = clamp(0.28 * (pitch_goal - m.pitch) - 0.054 * m.rate, -0.065, 0.065)
        rpm = clamp(m.rpm, 700, 2000)
        base = 5.6 * (1150 / rpm) ** 1.55 - 1.02 * (1150 / rpm) * sink_goal
        collective = base + 0.50 * (m.sink - sink_goal)
        if self.flare is not None:
            collective += (
                1.65 + 1.35 * (m.sink - sink_goal) + 2.75 * clamp((6 - m.speed) / 5, 0, 1)
            )
        return Command(radians(clamp(collective, -4, 15)), flap)


@dataclass(frozen=True)
class Scenario:
    airframe: Aircraft = LAB
    height: float = 28.0
    vx: float = 8.0
    release: float = 0.5
    delay_ms: int = 0
    predict: bool = False
    step_us: int = 1000
    wind: float = 0.0
    guard: bool = True
    drop_time: float | None = None
    timeout: float = 14.0
    sink_noise_mps: float = 0.0
    sensor_seed: int = 0


@dataclass
class Run:
    rows: list
    events: dict
    summary: dict


def simulate(case=Scenario()):
    p = case.airframe
    if not isfinite(case.sink_noise_mps) or case.sink_noise_mps < 0:
        raise ValueError("sink noise must be finite and nonnegative")
    rng = Random(case.sensor_seed)
    us = case.step_us
    if us <= 0 or 50_000 % us or 1000 % us or case.delay_ms < 0:
        raise ValueError("step must divide 1 ms. Delay must be nonnegative.")
    dt = us / 1e6
    release_us = round(case.release * 1e6)
    if release_us % us or release_us < 100_000:
        raise ValueError("release must align with a physics tick after sensor warmup")
    s = powered_trim(p, case.height, case.vx)
    ctrl = Guidance(s.collective, predict=case.predict)
    cmd = Command(s.collective, 0.0)
    sensor = Tachometer(case.guard)
    heights = deque([s.height], maxlen=case.delay_ms + 1)
    initial = energy(p, s, True)
    detached = 0.0
    rows = []
    events = {"release_s": case.release}
    reason = "timeout"
    max_error = 0.0
    max_residual = 0.0
    initial_vi = s.induced
    wake_impulse = 0.0
    previous_force = None
    previous_t = 0.0
    max_impulse_error = 0.0
    flagged = 0.0
    capped = 0.0
    terminal = False
    pulse = 0
    t = 0.0
    for tick in range(round(case.timeout / dt) + 1):
        clock = tick * us
        powered = t < case.release
        if clock == release_us:
            detached = 0.5 * p.engine_inertia * s.omega**2
            events["disconnected_engine_J"] = detached
        if clock % 1000 == 0 and not terminal:
            heights.append(s.height)
        age = (t - sensor.last / 1e6) if sensor.last is not None else t
        if clock % 50_000 == 0 and not terminal:
            # The first 100 ms are powered. No fake edge is sent to the estimator.
            if not powered and sensor.rpm is None:
                raise ValueError("no tachometer initialization")
            measured_sink = s.sink
            if case.sink_noise_mps:
                measured_sink += rng.gauss(0.0, case.sink_noise_mps)
            packet = Packet(
                t,
                heights[0],
                (len(heights) - 1) / 1000,
                measured_sink,
                s.vx,
                s.pitch,
                s.rate,
                sensor.rpm or 0.0,
                age,
            )
            cmd = ctrl.update(packet, not powered)
            if ctrl.flare is not None and "flare_s" not in events:
                events["flare_s"] = t
                events["flare_height_m"] = s.height
                events["trigger_reading_m"] = heights[0]
                events["trigger_estimate_m"] = ctrl.height_estimate
                events["collective_at_trigger_deg"] = degrees(s.collective)
        if (
            "flare_s" in events
            and "blade_response_s" not in events
            and abs(degrees(s.collective) - events["collective_at_trigger_deg"]) >= 0.1
        ):
            events["blade_response_s"] = t
        wind = case.wind if not powered else 0.0
        f = forces(p, s, powered, wind)
        margin = clearance(p, s)
        err = energy(p, s, powered) + detached - initial - s.work
        max_error = max(max_error, abs(err))
        if p.dynamic_inflow:
            # Integrate net air force independently on the physics clock.
            # The plant advances velocity at RK4 substages.
            tilt = s.pitch + s.flap
            through = s.induced - ((s.vx - wind) * sin(tilt) + s.sink * cos(tilt))
            across = (s.vx - wind) * cos(tilt) - s.sink * sin(tilt)
            flux = 2 * p.density * p.area * p.wake * s.induced * sqrt(through**2 + across**2)
            net = f.main.thrust - flux
            if previous_force is not None:
                wake_impulse += 0.5 * (previous_force + net) * (t - previous_t)
                error = wake_impulse - apparent_mass(p) * (s.induced - initial_vi)
                max_impulse_error = max(max_impulse_error, abs(error))
            previous_force, previous_t = net, t
        else:
            max_residual = max(max_residual, abs(f.main.residual))
        if clock % 1000 == 0 or terminal:
            rows.append(
                dict(
                    time=t,
                    x=s.x,
                    height=s.height,
                    skid=margin,
                    vx=s.vx,
                    sink=s.sink,
                    sink_sample=measured_sink,
                    pitch=degrees(s.pitch),
                    flap=degrees(s.flap),
                    rpm=s.omega * RPM,
                    phase=s.phase,
                    rpm_seen=sensor.rpm if sensor.rpm is not None else None,
                    age_ms=age * 1000,
                    edge=pulse,
                    suspect=int(sensor.suspect),
                    range_m=heights[0],
                    estimate=ctrl.height_estimate,
                    command=degrees(cmd.collective),
                    collective=degrees(s.collective),
                    thrust=f.main.thrust,
                    torque=f.main.torque,
                    drive=f.drive,
                    tail_reflected=p.tail_ratio * f.tail,
                    induced=f.main.induced,
                    induced_rate=f.main.induced_rate,
                    shaft_W=-f.main.torque * s.omega,
                    lift_margin_N=f.main.thrust * cos(s.pitch + s.flap) - p.mass * G,
                    rotor_J=0.5 * p.inertia * s.omega**2,
                    energy_error=err,
                    flare=int(ctrl.flare is not None),
                    uncertain=int(f.main.uncertain),
                    capped=int(f.main.capped),
                )
            )
            pulse = 0
        if terminal or clock >= round(case.timeout * 1e6):
            break
        if s.omega * RPM < 450:
            reason = "below model speed"
            break
        step = dt
        nxt = rk4(p, s, cmd, powered, wind, step)
        if clearance(p, nxt) <= 0:
            # Stop on the first end of the skid, before a contact force/reset.
            lo, hi = 0.0, step
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                if clearance(p, rk4(p, s, cmd, powered, wind, mid)) > 0:
                    lo = mid
                else:
                    hi = mid
            step = hi
            nxt = rk4(p, s, cmd, powered, wind, step)
            terminal = True
            reason = "first support"
        if s.height > 9 >= nxt.height and "crossing_s" not in events:
            events["crossing_s"] = t + step * (s.height - 9) / (s.height - nxt.height)
        if nxt.phase - s.phase >= TURN:
            raise ArithmeticError("increase physics rate")
        target = (int(s.phase / TURN) + 1) * TURN
        if nxt.phase >= target:
            edge_time = t + step * (target - s.phase) / (nxt.phase - s.phase)
            if (
                case.drop_time is not None
                and edge_time >= case.drop_time
                and "missed_s" not in events
            ):
                events["missed_s"] = edge_time
            else:
                sensor.edge(round(edge_time * 1e6))
                pulse = 1
        flagged += step * f.main.uncertain
        capped += step * f.main.capped
        t = t + step if terminal else (tick + 1) * us / 1e6
        s = nxt
    summary = dict(
        end=reason,
        duration_s=t,
        forward_mps=s.vx,
        sink_mps=s.sink,
        pitch_deg=degrees(s.pitch),
        min_rpm=min(r["rpm"] for r in rows),
        energy_error_J=max_error,
        uncertain_s=flagged,
        capped_s=capped,
        inflow_residual=None if p.dynamic_inflow else max_residual,
        air_impulse_error_Ns=max_impulse_error if p.dynamic_inflow else None,
        edges=sensor.count,
    )
    if terminal:
        sign = 1 if s.pitch >= 0 else -1
        summary["skid_sink_mps"] = s.sink + s.rate * (
            sign * p.skid_half * cos(s.pitch) - p.skid_depth * sin(s.pitch)
        )
        summary["skid_forward_mps"] = s.vx + s.rate * (
            sign * p.skid_half * sin(s.pitch) - p.skid_depth * cos(s.pitch)
        )
    return Run(rows, events, summary)
