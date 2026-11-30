from pathlib import Path
import os
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CLIContractTests(unittest.TestCase):
    def run_child(self, args, directory):
        env = dict(os.environ, PYTHONPATH=str(ROOT / "src"), PYTHONDONTWRITEBYTECODE="1")
        return subprocess.run([sys.executable, "-B", *args], cwd=directory, env=env,
                              text=True, capture_output=True, timeout=30)

    def test_imports_do_not_render_or_write(self):
        with TemporaryDirectory() as directory:
            result = self.run_child(["-c", "import sys; import animate, run_experiments; "
                                     "assert 'matplotlib.pyplot' not in sys.modules"], directory)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_help_creates_no_output(self):
        with TemporaryDirectory() as directory:
            for script in ("animate.py", "run_experiments.py"):
                result = self.run_child([str(ROOT / "src" / script), "--help"], directory)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("--output-dir", result.stdout)
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_existing_outputs_are_not_overwritten(self):
        with TemporaryDirectory() as directory:
            for script, name in (("animate.py", "lqr_balance.gif"),
                                 ("run_experiments.py", "compare_pid_lqr.png")):
                output = Path(directory) / name
                output.write_bytes(b"existing evidence")
                result = self.run_child([str(ROOT / "src" / script), "--output-dir", directory], directory)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("Output already exists", result.stderr)
                self.assertEqual(output.read_bytes(), b"existing evidence")


if __name__ == "__main__":
    unittest.main()
