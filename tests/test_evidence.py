import csv
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from dynamics import Params
from evidence import generate
from metrics import summarize
from trajectory import Trajectory, simulate_trajectory


class EvidenceTests(unittest.TestCase):
    def test_metrics_on_equilibrium(self):
        t = simulate_trajectory(lambda *_: 0., np.zeros(4), Params(), duration=2., dt=.01)
        m = summarize(t)
        self.assertTrue(m["success"])
        self.assertEqual(m["samples"], 201)
        self.assertEqual(m["intervals"], 200)
        self.assertEqual(m["peak_applied_force_n"], 0.)

    def test_angle_only_does_not_qualify_and_short_window_fails(self):
        t = Trajectory(np.array([0.,1.,2.]), np.array([[1.,0,0,0]]*3),
                       np.zeros(2), np.zeros(2), np.zeros(2), "completed")
        self.assertFalse(summarize(t)["success"])
        self.assertFalse(summarize(t, limits=(2.,1.,1.,1.), hold_seconds=3.)["success"])

    def test_boundary_failure_never_success(self):
        t = simulate_trajectory(lambda *_: 0., [2.4,0,0,0], Params())
        m = summarize(t)
        self.assertFalse(m["success"])
        self.assertEqual(m["intervals"], 0)
        self.assertEqual(m["peak_applied_force_n"], 0.)

    def test_export_provenance_and_nonoverwrite(self):
        with TemporaryDirectory() as root:
            directory = Path(root) / "new"
            generate(directory)
            report = json.loads((directory / "report.json").read_text())
            self.assertEqual(report["metrics"]["samples"], report["metrics"]["intervals"] + 1)
            for name in ("states.csv", "forces.csv"):
                self.assertEqual(hashlib.sha256((directory / name).read_bytes()).hexdigest(),
                                 report["artifact_sha256"][name])
            with (directory / "states.csv").open() as stream:
                self.assertEqual(len(list(csv.reader(stream))) - 1, report["metrics"]["samples"])
            with (directory / "forces.csv").open() as stream:
                self.assertEqual(len(list(csv.reader(stream))) - 1, report["metrics"]["intervals"])
            with self.assertRaises(FileExistsError):
                generate(directory)
            self.assertIn("trajectory.py", report["source_sha256"])


if __name__ == "__main__":
    unittest.main()
