"""Unit checks and reproducible end-to-end tests (python -m unittest -v)."""

import json
import struct
import tempfile
import unittest
from dataclasses import replace
from math import pi
from pathlib import Path

import numpy as np

import reference
from campaign import score
from experiment import CASES
from flight import Scenario, Tachometer, simulate
from replay import comparison, record
from rotor import (
    LAB,
    MIT,
    Command,
    G,
    apparent_mass,
    bench,
    clearance,
    derivative,
    disk,
    energy,
    forces,
    inverse,
    powered_trim,
    rk4,
)
from telemetry import Recording, component_id


class Evidence(unittest.TestCase):
    def test_wrong_revision(self):
        with tempfile.TemporaryDirectory() as d:
            pdf = Path(d) / "fake.pdf"
            pdf.write_bytes(b"wrong")
            with self.assertRaises(ValueError):
                reference.extract(pdf)

    def test_no_extrapolation(self):
        path = np.array([[0.0, 1.0], [1.0, 0.0]])
        self.assertEqual(reference.stats([path], 2), [0, None, None, None])

    @unittest.skipUnless(
        Path(".cache/stanford.pdf").exists(), "Run reference.py to cache the paper"
    )
    def test_figure(self):
        traces = reference.extract()
        s = reference.summarize(traces)
        self.assertEqual([len(t) for t in traces], [26, 20] * 4)
        self.assertEqual(reference.stats(traces[0], 4)[0], 11)
        self.assertEqual(reference.stats(traces[3], 4)[0], 0)
        self.assertAlmostEqual(reference.stats(traces[0], 2)[2], 999.89, places=2)
        self.assertAlmostEqual(reference.stats(traces[1], 2)[2], 1001.59, places=2)
        self.assertAlmostEqual(s["gap_height_2s_after_flare_m"], 0.7263, places=4)
        self.assertAlmostEqual(s["gap_height_2s_after_crossing_m"], 0.5479, places=4)


class RotorMechanics(unittest.TestCase):
    def test_primer_torque(self):
        check = bench()
        np.testing.assert_allclose(
            [r["main_Nm"] for r in check["rows"]], [6.407, 1.202, 0.187, -0.828], atol=0.0005
        )
        self.assertAlmostEqual(check["balance_mps"], 10.8597, 4)
        self.assertAlmostEqual(check["stored_J"], 1112.77, 2)
        self.assertAlmostEqual(check["available_to_140_J"], 330.73, 2)

    def test_delivered_pitch_solves_for_thrust(self):
        for v, w in [(0, 0), (12, 8), (12, 10), (12, 12)]:
            blade = inverse(MIT, 167, v, w, MIT.mass * G)
            f = disk(MIT, 167, v, w, blade)
            self.assertAlmostEqual(f.thrust, MIT.mass * G, 6)
            self.assertLess(abs(f.residual), 1e-12)
            self.assertLess(f.thrust, disk(MIT, 167, v, w, blade + 0.002).thrust)

    def test_trim_and_release(self):
        for p in (LAB, MIT):
            s = powered_trim(p)
            c = Command(s.collective, 0.0)
            f = forces(p, s, True, 0.0)
            self.assertGreater(f.drive, 0.0)
            self.assertLess(f.drive * s.omega, 2000)
            self.assertLess(abs(f.down + p.mass * G), 1e-6)
            self.assertAlmostEqual(f.x, 0, places=6)
            self.assertEqual(forces(p, s, False, 0.0).drive, 0.0)
            self.assertLess(derivative(p, s, c, False, 0.0)[6], 0.0)
            self.assertAlmostEqual(
                energy(p, s, True) - energy(p, s, False), 0.5 * p.engine_inertia * s.omega**2, 8
            )

    def test_wake_starts_in_trim_and_lags_pitch(self):
        p = replace(LAB, dynamic_inflow=True)
        s = powered_trim(p, vx=0.0)
        trim = forces(p, s, True, 0).main
        self.assertAlmostEqual(trim.thrust, p.mass * G, places=6)
        self.assertAlmostEqual(trim.induced_rate, 0.0, places=6)
        pitch = s.collective + 0.01
        now = disk(p, s.omega, 0.0, 0.0, pitch, s.induced)
        steady = disk(p, s.omega, 0.0, 0.0, pitch)
        self.assertGreater(now.induced_rate, 0)
        self.assertGreater(now.thrust, steady.thrust)
        self.assertGreater(steady.induced, now.induced)
        self.assertAlmostEqual(
            now.thrust - trim.thrust, apparent_mass(p) * now.induced_rate, places=6
        )

    def test_no_loss_shaft_conserves_spin(self):
        p = replace(LAB, friction=0.0, cd=0.0, tail_ratio=1.0, tail_chord=0.0, density=1.225)
        s = powered_trim(p)._replace(sink=0.0, pitch=0.0, collective=0.0, vx=0.0)
        self.assertEqual(derivative(p, s, Command(0, 0), False, 0)[6], 0.0)

    def test_power_closure_under_wind(self):
        s = powered_trim(LAB)._replace(pitch=0.08, rate=0.12, sink=4.0, flap=-0.01)
        nxt = rk4(LAB, s, Command(0.05, -0.02), False, -1.1, 0.0005)
        self.assertAlmostEqual(energy(LAB, nxt, False) - energy(LAB, s, False), nxt.work, 7)

    def test_tilted_skid(self):
        s = powered_trim(LAB, height=LAB.skid_depth, vx=0.0)
        self.assertAlmostEqual(clearance(LAB, s), 0.0)
        self.assertLess(clearance(LAB, s._replace(pitch=0.15)), 0.0)

    def test_domain_and_limits(self):
        self.assertTrue(disk(LAB, 130, 0, 4, 0.05).uncertain)
        self.assertFalse(disk(LAB, 130, 8, 4, 0.05).uncertain)
        a = disk(LAB, 80, 6, 1, 0.32)
        b = disk(replace(LAB, limit="weight"), 80, 6, 1, 0.32)
        self.assertTrue(a.capped)
        self.assertLess(a.thrust, b.thrust)
        with self.assertRaises(ValueError):
            disk(LAB, 0, 0, 0, 0.1)


class Instruments(unittest.TestCase):
    def test_missing_vs_real_slowdown(self):
        # Same evidence through 200 ms. At 250 ms a normal pulse resolves
        # the dropout. A persistent slowdown instead produces one at 300 ms.
        for final, expected in ((250000, 1200), (300000, 600)):
            sensor = Tachometer()
            for edge in (0, 50000, 100000, 200000):
                sensor.edge(edge)
            self.assertTrue(sensor.suspect)
            self.assertEqual(sensor.rpm, 1200)
            sensor.edge(final)
            self.assertFalse(sensor.suspect)
            self.assertEqual(sensor.rpm, expected)

    def test_quantization(self):
        for scale in [1000, 1000000]:
            times = [round(k * 60 * scale / 1150) for k in range(20)]
            intervals = np.diff(times)
            if scale == 1000:
                self.assertEqual(list(intervals).count(52), 16)
                self.assertEqual(list(intervals).count(53), 3)
            else:
                self.assertLess(max(abs(60 * scale / intervals - 1150)), 0.021)
        raw = Tachometer(False)
        raw.edge(0)
        self.assertIsNone(raw.rpm)
        raw.edge(100000)
        self.assertEqual(raw.rpm, 600)
        with self.assertRaises(ValueError):
            raw.edge(100000)


class FlightChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = simulate()

    def test_energy_and_events(self):
        r = self.base
        self.assertEqual(r.summary["end"], "first support")
        self.assertTrue(score(r))
        self.assertLess(r.summary["energy_error_J"], 1e-5)
        self.assertGreater(r.summary["uncertain_s"], 0.0)
        self.assertGreater(r.summary["capped_s"], 0.0)
        self.assertLess(r.events["crossing_s"], r.events["flare_s"])
        self.assertLess(r.events["flare_s"], r.events["blade_response_s"])
        self.assertLess(abs(r.rows[-1]["skid"]), 1e-8)
        self.assertTrue(all(row["skid"] > 0 for row in r.rows[:-1]))
        self.assertTrue(all(row["drive"] == 0 for row in r.rows if row["time"] >= 0.5))
        self.assertLess(abs(r.rows[500]["rpm"] - r.rows[499]["rpm"]), 0.1)
        self.assertEqual(sum(r["edge"] for r in r.rows), int(r.rows[-1]["phase"] / (2 * pi)))

    def test_halving_dynamics_step(self):
        a = self.base.summary
        b = simulate(CASES["half_step"]).summary
        for key in ("skid_sink_mps", "skid_forward_mps"):
            self.assertLess(abs(a[key] - b[key]), 0.05)
        self.assertLess(abs(a["min_rpm"] / b["min_rpm"] - 1), 0.01)

    def test_dynamic_inflow_convergence(self):
        a = simulate(CASES["wake_nominal"])
        b = simulate(CASES["wake_half_step"])
        for trial in (a, b):
            self.assertEqual(trial.summary["end"], "first support")
            self.assertLess(trial.summary["energy_error_J"], 1e-5)
            self.assertLess(trial.summary["air_impulse_error_Ns"], 0.005)
            self.assertIsNone(trial.summary["inflow_residual"])
            self.assertTrue(all(r["drive"] == 0 for r in trial.rows if r["time"] >= 0.5))
        for key in ("skid_sink_mps", "skid_forward_mps"):
            self.assertLess(abs(a.summary[key] - b.summary[key]), 0.05)
        self.assertLess(abs(a.summary["min_rpm"] / b.summary["min_rpm"] - 1), 0.01)

    def test_delay_and_correction(self):
        a = simulate(CASES["height_delay"])
        b = simulate(CASES["height_predicted"])
        self.assertFalse(score(a))
        self.assertTrue(score(b))
        self.assertAlmostEqual(a.events["flare_s"] - b.events["flare_s"], 0.2, places=7)
        self.assertGreater(b.events["trigger_reading_m"], 9)
        self.assertLess(b.events["trigger_estimate_m"], 9)
        self.assertAlmostEqual(b.events["trigger_estimate_m"], b.events["flare_height_m"], 4)

    def test_paired_drop(self):
        a = simulate(CASES["missed_raw"])
        b = simulate(CASES["missed_guard"])
        self.assertEqual(a.events["missed_s"], b.events["missed_s"])
        self.assertEqual(a.rows[:5700], b.rows[:5700])
        for run, lo, hi in [(a, 500, 700), (b, 1100, 1350)]:
            speed = min(r["rpm_seen"] for r in run.rows[5700:5950])
            self.assertTrue(lo < speed < hi)
        self.assertLess(
            abs(b.summary["skid_sink_mps"] - self.base.summary["skid_sink_mps"]), 0.01
        )

    def test_noise_is_paired_on_the_sensor_clock(self):
        case = Scenario(sink_noise_mps=0.15, sensor_seed=40, timeout=0.8)
        a = simulate(case)
        b = simulate(replace(case, predict=True, step_us=500))
        c = simulate(replace(case, sensor_seed=41))
        self.assertNotEqual(a.rows[0]["sink_sample"], c.rows[0]["sink_sample"])
        self.assertNotEqual(a.rows[0]["sink_sample"], a.rows[0]["sink"])
        for i in range(0, len(a.rows), 50):
            x, y = a.rows[i], b.rows[i]
            self.assertAlmostEqual(x["sink_sample"] - x["sink"], y["sink_sample"] - y["sink"])
            if i + 49 < len(a.rows):
                self.assertEqual(x["sink_sample"], a.rows[i + 49]["sink_sample"])
        with self.assertRaises(ValueError):
            simulate(Scenario(sink_noise_mps=-0.1))

    def test_clocks(self):
        with self.assertRaises(ValueError):
            simulate(Scenario(step_us=750))

    def test_controller_replay_independent(self):
        import sys
        from unittest.mock import patch

        with patch.dict(sys.modules, {"reference": None}):
            trial = simulate()
        self.assertEqual(self.base.events, trial.events)
        self.assertEqual(self.base.rows, trial.rows)

    def test_late_sample_at_entry(self):
        r = simulate(Scenario(delay_ms=171, predict=True))
        self.assertLess(abs(r.events["trigger_estimate_m"] - r.events["flare_height_m"]), 0.01)
        self.assertGreater(r.events["trigger_reading_m"], r.events["flare_height_m"])


class RecordingChecks(unittest.TestCase):
    def test_native_layout(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "replay"
            run = simulate(Scenario(timeout=0.8))
            record(run, out, LAB)
            for part in ("heli", "main", "tail"):
                d = out / str(component_id(part + ".world_pos"))
                self.assertEqual((d / "schema").read_bytes(), bytes([10, 1, 7]))
                data = (d / "data").read_bytes()
                self.assertEqual(struct.unpack("<QQQ", data[:24]), (len(data), 0, 56))
                v = np.frombuffer(data, dtype="<f8", offset=24).reshape(-1, 7)
                self.assertEqual(len(v), len(run.rows))
                np.testing.assert_allclose(np.linalg.norm(v[:, :4], axis=1), 1.0, atol=1e-12)
                if part == "heli":
                    np.testing.assert_allclose(v[:, 6], [r["height"] for r in run.rows])
                idx = np.fromfile(d / "index", dtype="<i8", offset=24)
                self.assertTrue((np.diff(idx) > 0).all())
            self.assertEqual(len(list((out / "assets").glob("*.glb"))), 4)
            for model in (out / "assets").glob("*.glb"):
                data = model.read_bytes()
                magic, version, total, n, tag = struct.unpack("<4sIIII", data[:20])
                self.assertEqual(
                    (magic, version, total, tag), (b"glTF", 2, len(data), 0x4E4F534A)
                )
                js = json.loads(data[20 : 20 + n])
                self.assertEqual(js["buffers"][0]["byteLength"], len(data) - 28 - n)
            with self.assertRaises(FileExistsError):
                Recording(out)

    def test_comparison_ends_on_common_tick(self):
        with tempfile.TemporaryDirectory() as td:
            runs = {
                name: simulate(CASES[name])
                for name in ("nominal", "height_delay", "height_predicted")
            }
            end = min(r.rows[-1]["time"] for r in runs.values())
            db = Path(td) / "comparison"
            comparison(runs, db, LAB)
            expected = np.arange(int(end * 1000) + 1) * 1000 + Recording.epoch
            for lane in ("baseline", "delayed", "corrected"):
                for part in ("world_pos", "main", "tail", "height", "flare"):
                    index = db / str(component_id(f"{lane}.{part}")) / "index"
                    times = np.fromfile(index, dtype="<i8", offset=24)
                    np.testing.assert_array_equal(times, expected)
            self.assertEqual(min(r.rows[-1]["time"] for r in runs.values()), end)

    def test_invalid_time(self):
        with tempfile.TemporaryDirectory() as td:
            db = Recording(Path(td) / "db")
            with self.assertRaises(ValueError):
                db.channel("heli.bad", [1, 1.0000001], [1, 2])
