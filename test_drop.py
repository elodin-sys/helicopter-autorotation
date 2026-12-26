"""Checks against the scan calibration and independent numerical identities."""

import unittest

import numpy as np

from drop import GRAVITY, RIGS, measurements, run_drop, turnaround


class DropTests(unittest.TestCase):
    def test_figure_19_scales(self):
        for name, mass, distance, impulse in [
            ("light", 6.726, 0.50, 139.65),
            ("heavy", 19.494, 4.79, 407.30),
        ]:
            m = RIGS[name].rotor().mass
            v = measurements(name)[:9]
            self.assertAlmostEqual(m, mass, delta=0.001)
            self.assertAlmostEqual(np.trapezoid(v, dx=0.2), distance, delta=0.01)
            self.assertAlmostEqual(m * (GRAVITY * 1.6 + v[0] - v[-1]), impulse, delta=0.03)
        self.assertAlmostEqual(turnaround(np.arange(9) * 0.2, measurements("light")), 0.864, 3)

    def test_impulse_and_rotation(self):
        for name, rig in RIGS.items():
            p = rig.rotor()
            rows = run_drop(rig, measurements(name)[0], 1.0)
            t, x, v, rpm, _, pitch, thrust, torque, _ = rows.T
            self.assertAlmostEqual(thrust[0], p.mass * GRAVITY, places=6)
            self.assertAlmostEqual(np.trapezoid(v, t), x[-1], delta=1e-4)
            self.assertAlmostEqual(
                np.trapezoid(thrust, t), p.mass * (GRAVITY + v[0] - v[-1]), delta=0.01
            )
            self.assertAlmostEqual(
                np.trapezoid(torque, t), p.inertia * (rpm[0] - rpm[-1]) * np.pi / 30,
                delta=0.001,
            )
            self.assertEqual(pitch[0], 0)
            self.assertEqual(pitch[-1], 12.5)
            self.assertTrue(np.all(np.diff(pitch) >= 0))
            self.assertTrue(np.all(rpm > 0))

    def test_reversal_and_reacceleration(self):
        light = run_drop(RIGS["light"], measurements("light")[0], 1.6)
        heavy = run_drop(RIGS["heavy"], measurements("heavy")[0], 2.0)
        self.assertIsNotNone(turnaround(light[:, 0], light[:, 2]))
        self.assertGreater(heavy[:, 2].min(), 0)
        self.assertGreater(heavy[-1, 2], heavy[:, 2].min())
        refined = run_drop(RIGS["heavy"], measurements("heavy")[0], 2.0, hz=2000)
        np.testing.assert_allclose(heavy[:, 2], refined[::2, 2], atol=1e-4)
