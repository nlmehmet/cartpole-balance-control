"""Check smooth held-force integration, independently of the legacy fixtures."""
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.integrate import solve_ivp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from dynamics import Params, nonlinear_rhs, rk4_step


class RK4ConvergenceTests(unittest.TestCase):
    def test_fourth_order_convergence_with_constant_force(self):
        p = Params()
        initial = np.array([0.1, -0.2, 0.12, 0.05])
        horizon = 0.4
        for force in (0.0, 1.5):
            with self.subTest(force=force):
                reference = solve_ivp(
                    lambda _, state: nonlinear_rhs(state, force, p),
                    (0.0, horizon), initial, method="DOP853",
                    rtol=1e-12, atol=1e-14,
                )
                self.assertTrue(reference.success)
                exact = reference.y[:, -1]
                errors = []
                for steps in (10, 20, 40):
                    state = initial.copy()
                    for _ in range(steps):
                        state = rk4_step(state, force, p, horizon / steps)
                    errors.append(np.linalg.norm(state - exact))
                for coarse, fine in zip(errors, errors[1:]):
                    self.assertGreater(fine, 0.0)
                    self.assertGreater(coarse / fine, 10.0)
                    self.assertLess(coarse / fine, 22.0)
                self.assertLess(errors[-1], 1e-5)


if __name__ == "__main__":
    unittest.main()
