"""Lifecycle, saturation and local sampled stability checks."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from controllers import LQR
from dynamics import Params
from sampled_controllers import SampledPID, SampledLQR
from trajectory import simulate_trajectory


class SampledControllerTests(unittest.TestCase):
    def test_explicit_dt_and_reset(self):
        pid = SampledPID(kp=0, kd=0, ki=2)
        state = [0, 0, .5, 0]
        self.assertAlmostEqual(pid(state, .1), .1)
        self.assertAlmostEqual(pid(state, .2), .3)
        pid.reset()
        self.assertAlmostEqual(pid(state, .1), .1)

    def test_conditional_integration_both_signs(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                pid = SampledPID(kp=4, ki=1, kd=0, actuator_limit=1)
                for _ in range(50):
                    self.assertAlmostEqual(pid([0, 0, sign*.5, 0], .01), sign*2)
                self.assertEqual(pid.integral, 0.)

    def test_unwinding_and_no_integration_when_ki_zero(self):
        pid = SampledPID(kp=0, ki=1, kd=0, kx=1, actuator_limit=1)
        pid([0, 0, .5, 0], 1.)
        self.assertAlmostEqual(pid.integral, .5)
        pid([2, 0, -.2, 0], 1.)
        self.assertAlmostEqual(pid.integral, .3)
        pd = SampledPID()
        pd([0, 0, .1, 0], .1)
        self.assertEqual(pd.integral, 0.)

    def test_simulator_limit_consistency_and_disturbance(self):
        pid = SampledPID(kp=0, ki=1, kd=0, actuator_limit=1)
        with self.assertRaises(ValueError):
            simulate_trajectory(pid, np.zeros(4), Params(), u_max=2)
        result = simulate_trajectory(pid, np.zeros(4), Params(), duration=.01,
                                     dt=.01, u_max=1, push=(0,.01,5))
        np.testing.assert_array_equal(result.applied_force, [0])
        np.testing.assert_array_equal(result.disturbance, [5])

    def test_lqr_equivalence_and_sampled_linear_stability(self):
        p = Params()
        controller = SampledLQR(p)
        np.testing.assert_allclose(controller.K, LQR(p).K, rtol=1e-10, atol=1e-12)
        for dt in (.005, .01, .02):
            self.assertLess(controller.sampled_spectral_radius(dt), 1.)
        result = simulate_trajectory(controller, [0,0,np.deg2rad(10),0], p)
        self.assertEqual(result.termination, "completed")
        self.assertLess(abs(result.states[-1, 2]), .02)

    def test_invalid_configuration(self):
        for kwargs in ({"ki": -1}, {"kp": float("nan")}, {"actuator_limit": 0}):
            with self.assertRaises(ValueError):
                SampledPID(**kwargs)
        for kwargs in ({"r": 0}, {"q_diag": [1,2]}, {"q_diag": [1,2,3,float("inf")]}):
            with self.assertRaises(ValueError):
                SampledLQR(Params(), **kwargs)
        for dt in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                SampledPID()(np.zeros(4), dt)


if __name__ == "__main__":
    unittest.main()
