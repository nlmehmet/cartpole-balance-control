"""Explicit finite-horizon metrics for the sampled trajectory contract."""
import math

import numpy as np


def summarize(trajectory, *, limits=(.1, .1, .02, .1), hold_seconds=1.):
    """Success requires completed trajectory and all four states within SI limits
    at sampled endpoints over a terminal hold window. Not continuous-time proof.
    """
    limits = np.asarray(limits, dtype=float)
    if limits.shape != (4,) or not np.isfinite(limits).all() or np.any(limits <= 0):
        raise ValueError("Four positive finite equilibrium limits required")
    if not math.isfinite(hold_seconds) or hold_seconds <= 0:
        raise ValueError("Hold window must be positive and finite")
    t, states = trajectory.times, trajectory.states
    enough = t[-1] - t[0] >= hold_seconds
    start = max(0, int(np.searchsorted(t, t[-1] - hold_seconds, side="right")) - 1)
    settled = bool(enough and np.all(np.abs(states[start:]) <= limits))
    requested, applied = trajectory.requested_force, trajectory.applied_force
    peak = float(np.max(np.abs(applied))) if applied.size else 0.
    return {
        "termination": trajectory.termination,
        "crossing_bracket_s": trajectory.crossing_bracket,
        "elapsed_s": float(t[-1] - t[0]),
        "samples": int(len(t)),
        "intervals": int(len(applied)),
        "peak_applied_force_n": peak,
        "saturated_intervals": int(np.count_nonzero(requested != applied)),
        "final_state": states[-1].tolist(),
        "peak_absolute_state": np.max(np.abs(states), axis=0).tolist(),
        "equilibrium_limits": limits.tolist(),
        "hold_seconds": hold_seconds,
        "success": bool(trajectory.termination == "completed" and settled),
    }
