"""Generate a fresh numerical report, with source and dependency provenance."""
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform

import numpy as np
import scipy

if __package__:
    from .dynamics import Params
    from .metrics import summarize
    from .sampled_controllers import SampledLQR
    from .trajectory import simulate_trajectory
else:
    from dynamics import Params
    from metrics import summarize
    from sampled_controllers import SampledLQR
    from trajectory import simulate_trajectory


def generate(directory):
    path = Path(directory)
    path.mkdir(parents=True, exist_ok=False)
    params = Params()
    q_diag, r = (1., 1., 10., 1.), .1
    controller = SampledLQR(params, q_diag=q_diag, r=r)
    initial = [0., 0., float(np.deg2rad(10)), 0.]
    config = dict(duration=10., dt=.005, u_max=30., track_limit=2.4, push=(3., .2, 15.))
    result = simulate_trajectory(controller, initial, params, **config)
    with (path / "states.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "x_m", "velocity_m_s", "theta_rad", "angular_velocity_rad_s"])
        writer.writerows(zip(result.times, *result.states.T))
    with (path / "forces.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["start_s", "end_s", "requested_n", "applied_n", "disturbance_n"])
        writer.writerows(zip(result.times[:-1], result.times[1:], result.requested_force,
                             result.applied_force, result.disturbance))
    root = Path(__file__).resolve().parent
    source = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(root.glob("*.py"))}
    report = {
        "schema_version": 1,
        "state_order": ["x_m", "velocity_m_s", "theta_rad", "angular_velocity_rad_s"],
        "scenario": {"physical_parameters": asdict(params), "initial_state": initial,
                     "controller": {"kind": "SampledLQR", "q_diag": q_diag, "r": r},
                     "simulation": config},
        "versions": {"python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__},
        "source_sha256": source,
        "artifact_sha256": {name: hashlib.sha256((path / name).read_bytes()).hexdigest()
                            for name in ("states.csv", "forces.csv")},
        "metrics": summarize(result),
    }
    with (path / "report.json").open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False, sort_keys=True)
        stream.write("\n")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args(argv)
    try:
        generate(args.output_dir)
    except FileExistsError:
        parser.error("Choose a fresh, nonexistent output directory")
    print("Saved numerical evidence to", args.output_dir)


if __name__ == "__main__":
    main()
