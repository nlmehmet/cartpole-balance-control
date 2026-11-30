"""Explicit sampled-control trajectories; legacy simulate() is retained unchanged."""
from dataclasses import dataclass
import math

import numpy as np

if __package__:
    from .dynamics import Params, rk4_step
else:
    from dynamics import Params, rk4_step


@dataclass(frozen=True)
class Trajectory:
    times: np.ndarray
    states: np.ndarray
    requested_force: np.ndarray
    applied_force: np.ndarray
    disturbance: np.ndarray
    termination: str
    crossing_bracket: tuple[float, float] | None = None

    @property
    def total_force(self):
        return self.applied_force + self.disturbance


def simulate_trajectory(controller, initial_state, params: Params, *,
                        duration=10.0, dt=0.005, u_max=30.0,
                        track_limit=2.4, push=None) -> Trajectory:
    """Sample controller(state_copy, dt) once per interval.

    Inputs are held over the RK4 stages. Boundaries are inclusive at sampled
    endpoints, not continuous event detection. Use a fresh controller per trial.
    Non-finite controller outputs or integrated states raise FloatingPointError.
    """
    if not all(math.isfinite(v) and v > 0
               for v in (duration, dt, u_max, track_limit, params.M, params.m,
                         params.l, params.g)):
        raise ValueError("Positive finite duration, step, limits and physical parameters required")
    if not math.isfinite(params.b) or params.b < 0:
        raise ValueError("Friction must be finite and nonnegative")
    limit = getattr(controller, "actuator_limit", None)
    if limit is not None and limit != u_max:
        raise ValueError("Controller actuator limit must match simulation u_max")
    ratio = duration / dt
    if not math.isfinite(ratio) or ratio > 1_000_000:
        raise ValueError("At most 1,000,000 intervals are supported")
    n = round(ratio)
    if n < 1 or not math.isclose(ratio, n, rel_tol=0, abs_tol=1e-9):
        raise ValueError("Duration must contain a whole positive number of time steps")
    state = np.array(initial_state, dtype=float, copy=True)
    if state.shape != (4,) or not np.isfinite(state).all():
        raise ValueError("Initial state must be four finite values")
    if push is not None:
        start, length, force = map(float, push)
        if not all(map(math.isfinite, (start, length, force, start + length))) or start < 0 or length <= 0:
            raise ValueError("Disturbance requires finite start >= 0, duration > 0 and force")
        push = (start, start + length, force)

    def boundary(s):
        if abs(s[0]) >= track_limit:
            return "track_limit"
        if abs(s[2]) >= math.pi / 2:
            return "angle_limit"
        return None

    times = [0.0]
    states = [state.copy()]
    requested, applied, disturbances = [], [], []
    reason = boundary(state)
    bracket = None
    if reason:
        bracket = (0.0, 0.0)
    else:
        for i in range(n):
            t = i * dt
            raw = np.asarray(controller(state.copy(), dt), dtype=float)
            if raw.shape != () or not np.isfinite(raw):
                raise FloatingPointError("Controller must return a finite scalar")
            command = float(raw)
            actual = float(np.clip(command, -u_max, u_max))
            external = push[2] if push is not None and push[0] <= t < push[1] else 0.0
            state = rk4_step(state, actual + external, params, dt)
            if not np.isfinite(state).all():
                raise FloatingPointError("Integration produced a non-finite state")
            requested.append(command)
            applied.append(actual)
            disturbances.append(external)
            times.append((i + 1) * dt)
            states.append(state.copy())
            reason = boundary(state)
            if reason:
                bracket = (t, times[-1])
                break
    return Trajectory(np.asarray(times), np.asarray(states), np.asarray(requested),
                      np.asarray(applied), np.asarray(disturbances),
                      reason or "completed", bracket)
