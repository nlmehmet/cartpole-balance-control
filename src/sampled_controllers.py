"""Controllers for the explicit sampled trajectory API; legacy API unchanged."""
import math

import numpy as np
from scipy.linalg import solve_continuous_are
from scipy.signal import cont2discrete

if __package__:
    from .dynamics import linearized_matrices
else:
    from dynamics import linearized_matrices


def _sample(state, dt):
    state = np.asarray(state, dtype=float)
    if state.shape != (4,) or not np.isfinite(state).all():
        raise ValueError("Expected four finite state components")
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Control interval must be positive and finite")
    return state


class SampledPID:
    """Conditional integration against actuator saturation, not external force."""

    def __init__(self, *, kp=60., ki=0., kd=10., kx=0., kv=0.,
                 actuator_limit=30.):
        values = (kp, ki, kd, kx, kv)
        if not all(math.isfinite(v) and v >= 0 for v in values):
            raise ValueError("PID gains must be finite and nonnegative")
        if not math.isfinite(actuator_limit) or actuator_limit <= 0:
            raise ValueError("Actuator limit must be positive and finite")
        self.kp, self.ki, self.kd, self.kx, self.kv = values
        self.actuator_limit = float(actuator_limit)
        self.reset()

    def reset(self):
        self.integral = 0.

    def __call__(self, state, dt):
        x, xd, th, thd = _sample(state, dt)
        base = self.kp * th + self.kd * thd + self.kx * x + self.kv * xd
        candidate = self.integral + th * dt if self.ki else self.integral
        proposed = base + self.ki * candidate
        delta = self.ki * (candidate - self.integral)
        if not all(math.isfinite(v) for v in (candidate, proposed, delta)):
            raise FloatingPointError("Non-finite PID calculation")
        # Freeze only if the proposed integral drives saturation further.
        # Opposite-sign increments are allowed to unwind stored integral.
        if not ((proposed > self.actuator_limit and delta > 0) or
                (proposed < -self.actuator_limit and delta < 0)):
            self.integral = candidate
        return float(base + self.ki * self.integral)


class SampledLQR:
    """Continuous Riccati gain evaluated once per sample."""

    def __init__(self, params, *, q_diag=(1., 1., 10., 1.), r=.1):
        q = np.asarray(q_diag, dtype=float)
        if q.shape != (4,) or not np.isfinite(q).all() or np.any(q <= 0):
            raise ValueError("Q diagonal must contain four positive finite values")
        if not math.isfinite(r) or r <= 0:
            raise ValueError("R must be positive and finite")
        if not all(math.isfinite(v) and v > 0 for v in
                   (params.M, params.m, params.l, params.g)):
            raise ValueError("Physical parameters must be positive and finite")
        if not math.isfinite(params.b) or params.b < 0:
            raise ValueError("Friction must be finite and nonnegative")
        self.A, self.B = linearized_matrices(params)
        self.Q, self.R = np.diag(q), np.array([[r]])
        p = solve_continuous_are(self.A, self.B, self.Q, self.R)
        self.K = np.linalg.solve(self.R, self.B.T @ p).ravel()

    def reset(self):
        """No controller history."""

    def __call__(self, state, dt):
        return float(-self.K @ _sample(state, dt))

    def sampled_spectral_radius(self, dt):
        """Local linear zero-order-hold stability diagnostic, not a nonlinear guarantee."""
        _sample(np.zeros(4), dt)
        ad, bd, _, _, _ = cont2discrete(
            (self.A, self.B, np.eye(4), np.zeros((4, 1))), dt)
        return float(np.max(np.abs(np.linalg.eigvals(ad - bd @ self.K[None, :]))))
