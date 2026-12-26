"""Build deterministic experiments and compare against published curves offline."""

import argparse
import csv
import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from flight import Scenario, simulate
from replay import comparison, record
from rotor import LAB, MIT, bench

NOMINAL = Scenario()
WAKE = Scenario(airframe=replace(LAB, dynamic_inflow=True))
CASES = {
    "nominal": NOMINAL,
    "height_delay": replace(NOMINAL, delay_ms=200),
    "height_predicted": replace(NOMINAL, delay_ms=200, predict=True),
    "missed_raw": replace(NOMINAL, drop_time=5.72, guard=False),
    "missed_guard": replace(NOMINAL, drop_time=5.72),
    "half_step": replace(NOMINAL, step_us=500),
    "wake_nominal": WAKE,
    "wake_delay": replace(WAKE, delay_ms=200),
    "wake_predicted": replace(WAKE, delay_ms=200, predict=True),
    "wake_half_step": replace(WAKE, step_us=500),
    "weight_limit": replace(NOMINAL, airframe=replace(LAB, limit="weight")),
    "different_inertia": replace(NOMINAL, airframe=replace(LAB, inertia=0.072), wind=-1.25),
    "mit_power_loss": replace(NOMINAL, airframe=MIT, timeout=3.0),
}


def compare(run, panels, dest):
    from reference import NAMES, stats

    t = np.array([r["time"] for r in run.rows]) - run.events["flare_s"]
    result = {}
    with dest.open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(
            [
                "channel",
                "seconds",
                "surrogate",
                "flight_median",
                "flight_paths",
                "stanford_sim_median",
                "sim_paths",
                "minus_flight",
            ]
        )
        for j, key in enumerate(["rpm", "height", "vx", "pitch"]):
            series = [row[key] for row in run.rows]
            errors = []
            for tick in range(-20, 81):
                dt = tick / 20
                if not t[0] <= dt <= t[-1]:
                    continue
                n, _, meas, _ = stats(panels[2 * j], dt)
                m, _, sim, _ = stats(panels[2 * j + 1], dt)
                if n == 0:
                    continue
                value = float(np.interp(dt, t, series))
                errors.append(value - meas)
                writer.writerow([NAMES[j], dt, value, meas, n, sim, m, value - meas])
            result[NAMES[j]] = dict(
                samples=len(errors),
                rmse=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
            )
    return result


def build(out, with_reference=True):
    if out.exists():
        raise FileExistsError(f"Choose a new output directory, found {out}")
    out.mkdir(parents=True)
    summary = {"mit_inverse_bench": bench(), "runs": {}}
    baseline = None
    flights = {}
    wake_flights = {}
    counterparts = {
        "wake_nominal": "nominal",
        "wake_delay": "height_delay",
        "wake_predicted": "height_predicted",
    }
    for name, case in CASES.items():
        run = simulate(case)
        if name == "nominal":
            baseline = run
        if name in ("nominal", "height_delay", "height_predicted"):
            flights[name] = run
        if name in counterparts:
            wake_flights[counterparts[name]] = run
        folder = out / name
        folder.mkdir()
        with (folder / "flight.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(run.rows[0]))
            writer.writeheader()
            writer.writerows(run.rows)
        if name in (
            "nominal",
            "height_delay",
            "height_predicted",
            "missed_raw",
            "missed_guard",
            "wake_nominal",
            "wake_delay",
            "wake_predicted",
        ):
            record(run, folder / "db", case.airframe)
        summary["runs"][name] = {
            "configuration": asdict(case),
            "events": run.events,
            **run.summary,
        }
        s = run.summary
        contact = (
            f"skid={s['skid_sink_mps']:.4f} m/s down, {s['skid_forward_mps']:.4f} m/s forward"
            if s["end"] == "first support"
            else f"body sink={s['sink_mps']:.4f} m/s"
        )
        print(
            f"{name:20s} {s['end']:18s} {contact}, pitch={s['pitch_deg']:.3f} deg, "
            f"min={s['min_rpm']:.2f} rpm, capped={s['capped_s']:.3f} s",
            flush=True,
        )
    comparison(flights, out / "comparison" / "db", LAB)
    comparison(wake_flights, out / "wake_comparison" / "db", WAKE.airframe)
    if with_reference:
        import reference

        panels = reference.extract()
        reference.export(panels, out)
        summary["nominal_vs_flight_medians"] = compare(baseline, panels, out / "comparison.csv")
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    return summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path("build/run"))
    ap.add_argument(
        "--offline",
        action="store_true",
        help="Skip Stanford download and publication comparisons",
    )
    args = ap.parse_args()
    build(args.out, not args.offline)
