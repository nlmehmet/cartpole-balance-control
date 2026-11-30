# Explicit trajectory API

This review candidate implements ADR-0001's timing, sampled-force and termination contracts in a separate module. The legacy simulator and historical figures remain unchanged, so the old characterization fixtures are still meaningful. The CLI continues to use the legacy experiment definitions.

- Each interval has one controller call, with an explicit dt and a copy of the state.
- A trajectory has one more state than input intervals and includes the final detected endpoint.
- The requested actuator force, clipped force and external disturbance are separate.
- Initial states on or beyond a boundary terminate immediately. The proposed endpoint policy treats equality as a limit violation (track first if both are violated).
- A crossing bracket reports adjacent sampled times, not an exact crossing time. Intra-step crossings are not localized.
- Nonintegral horizons, nonfinite inputs and invalid physical parameters are rejected. Numerical nonfinite results raise an exception rather than manufacturing continuation samples.
- Use fresh/reset controllers for each trial. Controller lifecycle and anti-windup remain later work.

```python
from cartpole_balance.dynamics import Params
from cartpole_balance.controllers import LQR
from cartpole_balance.trajectory import simulate_trajectory

p = Params()
controller = LQR(p)
result = simulate_trajectory(lambda state, dt: controller(state),
                             [0, 0, 0.1, 0], p)
print(result.termination, result.times[-1])
```

Run the existing and new tests with `python -B -m unittest discover -s tests -v`.
No revised success rates, new figure baselines or physical validation are claimed.
