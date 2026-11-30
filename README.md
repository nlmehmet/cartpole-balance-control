# Cart-Pole Balance Control — PD and LQR

[![Numerical characterization](https://github.com/nlmehmet/cartpole-balance-control/actions/workflows/characterization.yml/badge.svg?branch=main)](https://github.com/nlmehmet/cartpole-balance-control/actions/workflows/characterization.yml)

[Verified development CI](https://github.com/nlmehmet/cartpole-balance-control/actions/runs/46375791304) · Current main status is shown by the badge.

Nonlinear inverted-pendulum simulation and feedback-control comparison implemented with NumPy and SciPy. The project investigates how cart-position feedback and full-state optimal control improve upright balancing in a simplified robotics benchmark.

[Turkish documentation / Türkçe](README.tr.md) · [Architecture and equations](docs/architecture.md) · [Engineering roadmap](docs/roadmap.md)

![LQR balance simulation](results/lqr_balance.gif)

## Results at a glance

Reported finite-horizon simulation results from the existing experiments and [characterization baseline](tests/fixtures/README.md):

| Controller | Largest successful tested initial angle | Successful trials |
| --- | ---: | ---: |
| Angle-only PD | 6° | 3/30 |
| Angle PD + cart-position PD | 46° | 23/30 |
| LQR | 50° | 25/30 |

The angle sweep uses 2° increments from 2° through 60°, zero initial velocities, a 10 s nominal horizon, and a 5 ms integration step. Success is the legacy simulator's criterion: no recorded boundary failure and final stored absolute pole angle below 0.02 rad. It is not a guarantee of full-state convergence, continuous-time safety or a global region of attraction.

## Model and implementation

- State: `[x, x_dot, theta, theta_dot]` in SI units; zero angle denotes upright.
- Plant: point mass on a massless rod, nonlinear coupled dynamics and cart viscous friction.
- Numerical integration: fixed-step fourth-order Runge–Kutta with held input.
- Actuator: ±30 N saturation; external disturbance is added separately; cart track half-length is 2.4 m.
- Control: angle PID implementation operated with zero integral gain in the reported trials (PD), optional position/velocity feedback, and continuous-time LQR using the upright linearization and Riccati equation.

```mermaid
flowchart LR
    S["Measured state"] --> C["PD / position PD / LQR"]
    C --> A["Actuator saturation"]
    A --> F["Sum of forces"]
    D["External disturbance"] --> F
    F --> P["Nonlinear plant + RK4"]
    P --> S
    P --> R["Trajectory and metrics"]
```

## Experiments

### 1. Recovery from 10° initial tilt

![Comparison of PD and LQR](results/compare_pid_lqr.png)

The angle-only controller initially straightens the pole but does not regulate cart position; the cart leaves the track at approximately 6.4 s in the reported run. Position feedback and LQR avoid this failure in the same experiment.

### 2. Disturbance rejection

![Disturbance response](results/disturbance.png)

A 15 N external force acts for 0.2 s starting at t = 3 s.

### 3. Initial-angle sweep

![Finite-horizon sweep](results/basin.png)

The success counts above characterize the sampled initial conditions and selected gains, not an analytically established basin of attraction.

### 4. LQR weighting

![LQR angle weight tuning](results/lqr_tuning.png)

The default LQR uses Q = diag(1, 1, 10, 1) and R = 0.1. Increasing the angle weight from 1 to 1000 increases the reported peak actuator force from about 7.7 N to 21.5 N.

## Getting started

From a disposable checkout, create a virtual environment (Python 3.12 is the historical fixture environment):

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -B -m unittest discover -s tests -v
```

The package can also be installed locally with visualization dependencies:

```bash
python -m pip install '.[visualization]'
cartpole-experiments --output-dir runs/experiment-01
cartpole-animate --output-dir runs/experiment-01
```

The direct script commands remain available with the same `--output-dir` option. Outputs default to `runs/`, not the archived `results/` directory. Each CLI refuses to overwrite existing named outputs; choose a fresh directory for another run. The archived experiment commands retain legacy numerical contracts; the explicit trajectory and evidence APIs are available on main.

## Engineering validation

The existing suite checks the upright equilibrium, force signs, translation invariance, finite-difference linearization, CARE residuals and legacy trajectory fixtures. It exercises all 90 angle-sweep cases and documents existing timing and controller-state behavior.

- [Architecture and numerical contracts](docs/architecture.md)
- [Proposed ADR-0001](docs/decisions/ADR-0001-simulation-contracts.md)
- [Immutable numerical fixtures and tolerances](tests/fixtures/README.md)
- [Development roadmap](docs/roadmap.md)

## Limitations and next steps

This is a simulation study, not a validated physical controller. Full-state sensing is assumed; measurement noise and estimation are absent. Gains are hand tuned, pivot friction is omitted, and nonlinear stability is not established. The legacy simulator omits the final integrated state, pads failed trajectories and has no PID reset or anti-windup API. These documented legacy behaviors are not future requirements. The separate sampled API implements explicit contracts, controller lifecycle and reproducible outputs. State estimation and swing-up remain future work.

No license has been selected in this repository.

## Explicit trajectory API

See [the corrected sampled-trajectory contract](docs/explicit-trajectory.md). The new API preserves the final state and separates force inputs without changing the legacy experiment fixtures.

## Sampled controller extension

The explicit trajectory API supports `SampledPID` (elapsed interval, reset, conditional integral anti-windup) and `SampledLQR` (validated positive weights and zero-order-hold local linear stability diagnostic). Match the PID actuator limit to the simulator's `u_max`; external disturbances do not enter the anti-windup calculation. Use a fresh controller or reset it explicitly for each trial. Legacy controllers and historical experiments remain unchanged. The spectral radius diagnostic applies only to the unsaturated local linear model; it is not a physical, nonlinear or global stability guarantee.

## Numerical evidence (new trajectory API)

After installing the package, run `cartpole-evidence --output-dir runs/evidence-01` with a nonexistent output directory. The report includes scenario parameters, source hashes, dependency versions, and hashes of separate state and interval-force CSV files. The example uses a fresh LQR controller and an explicit disturbance. The proposed success metric requires a completed run and all four state magnitudes within (0.1 m, 0.1 m/s, 0.02 rad, 0.1 rad/s) over the final one-second sampled window. These thresholds are proposed engineering choices, not calibrated acceptance criteria. This report must not be compared directly with the archived angle-only success masks. It is not proof of continuous or global stability.
