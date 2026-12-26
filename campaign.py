"""Small paired sensitivity study. No trajectory or coefficient fitting."""

import argparse
import csv
from dataclasses import replace
from pathlib import Path
from random import Random

from flight import Scenario, simulate
from rotor import LAB


def score(run):
    s = run.summary
    return (
        s["end"] == "first support"
        and 0 <= s["skid_sink_mps"] < 1.5
        and abs(s["skid_forward_mps"]) < 1
        and abs(s["pitch_deg"]) < 5
    )


def pair(seed):
    rng = Random(seed)
    case = Scenario(
        airframe=replace(LAB, inertia=rng.uniform(0.072, 0.088)),
        height=rng.uniform(25, 31),
        vx=rng.uniform(7.5, 8.5),
        wind=rng.uniform(-1.25, 1.25),
        delay_ms=rng.randint(100, 250),
    )
    result = dict(
        seed=seed,
        delay_ms=case.delay_ms,
        wind=case.wind,
        inertia=case.airframe.inertia,
        height=case.height,
        vx=case.vx,
    )
    for name, predict in [("raw", False), ("predicted", True)]:
        run = simulate(replace(case, predict=predict))
        result[name + "_screen"] = int(score(run))
        result[name + "_flare_s"] = run.events.get("flare_s")
        for key in (
            "end",
            "skid_sink_mps",
            "skid_forward_mps",
            "pitch_deg",
            "min_rpm",
            "uncertain_s",
            "capped_s",
        ):
            result[name + "_" + key] = run.summary.get(key)
    return result


def campaign(path, count=24, first=111300):
    if count < 1:
        raise ValueError("count must be positive")
    path.parent.mkdir(parents=True, exist_ok=True)
    totals = [0] * 4
    with path.open("x", newline="") as stream:
        for i in range(count):
            result = pair(first + i)
            if i == 0:
                table = csv.DictWriter(stream, fieldnames=list(result))
                table.writeheader()
            table.writerow(result)
            stream.flush()
            totals[2 * result["raw_screen"] + result["predicted_screen"]] += 1
    neither, gained, lost, both = totals
    print(
        f"Of {count} paired cases, raw met the screen in {lost + both}, predicted in {gained + both}."
    )
    print(f"Gained {gained}, lost {lost}, both {both}, neither {neither}.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("build/paired.csv"))
    parser.add_argument("--count", type=int, default=24)
    parser.add_argument("--first", type=int, default=111300)
    args = parser.parse_args()
    campaign(args.out, args.count, args.first)
