import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from dynamics import Params, rk4_step
from trajectory import simulate_trajectory


class TrajectoryTests(unittest.TestCase):
    def test_endpoint_and_single_controller_call(self):
        calls = []
        initial = np.array([0.1, -0.1, 0.04, 0.0])
        def controller(state, dt):
            calls.append((state.copy(), dt))
            state[:] = 999
            return 1.0
        result = simulate_trajectory(controller, initial, Params(), duration=.04, dt=.01)
        self.assertEqual(result.termination, "completed")
        self.assertEqual(len(calls), 4)
        np.testing.assert_allclose(result.times, [0, .01, .02, .03, .04])
        expected = initial.copy()
        for i, (state, dt) in enumerate(calls):
            np.testing.assert_allclose(state, expected)
            self.assertEqual(dt, .01)
            expected = rk4_step(expected, 1., Params(), .01)
        np.testing.assert_allclose(result.states[-1], expected)
        self.assertEqual(len(result.states), len(result.applied_force) + 1)

    def test_initial_limits_do_not_call_controller(self):
        def unexpected(*_):
            self.fail("Controller called outside the permitted initial region")
        for state, reason in (([2.4, 0, 0, 0], "track_limit"),
                              ([0, 0, -math.pi/2, 0], "angle_limit")):
            result = simulate_trajectory(unexpected, state, Params())
            self.assertEqual(result.termination, reason)
            self.assertEqual(result.crossing_bracket, (0., 0.))
            self.assertEqual(len(result.states), 1)
            self.assertEqual(len(result.applied_force), 0)

    def test_detected_endpoint_without_padding(self):
        result = simulate_trajectory(lambda *_: 0., [2.399, 1., 0., 0.], Params(),
                                     duration=.1, dt=.01)
        self.assertEqual(result.termination, "track_limit")
        self.assertEqual(result.crossing_bracket, (0., .01))
        self.assertEqual(len(result.states), 2)
        self.assertGreaterEqual(result.states[-1, 0], 2.4)

    def test_saturation_and_disturbance_recorded_separately(self):
        result = simulate_trajectory(lambda *_: 100., np.zeros(4), Params(),
                                     duration=.5, dt=.125, u_max=1., push=(.125,.125,2.))
        np.testing.assert_allclose(result.requested_force, [100]*4)
        np.testing.assert_allclose(result.applied_force, [1]*4)
        np.testing.assert_allclose(result.disturbance, [0,2,0,0])
        np.testing.assert_allclose(result.total_force, [1,3,1,1])

    def test_invalid_inputs(self):
        for options in ({"duration": .035, "dt": .01}, {"dt": 0}, {"u_max": float("nan")},
                        {"track_limit": -1}, {"push": (0, 0, 1)}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                simulate_trajectory(lambda *_: 0., np.zeros(4), Params(), **options)
        for initial in ([0,0], [0,0,float("inf"),0]):
            with self.assertRaises(ValueError):
                simulate_trajectory(lambda *_: 0., initial, Params())
        with self.assertRaises(ValueError):
            simulate_trajectory(lambda *_: 0., np.zeros(4), Params(M=0))
        with self.assertRaises(FloatingPointError):
            simulate_trajectory(lambda *_: float("nan"), np.zeros(4), Params())


if __name__ == "__main__":
    unittest.main()
