"""Exercise the benchmark CLI without installing the Euphoria toolchain."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class BenchmarkRunnerTest(unittest.TestCase):
    def run_bench(self, status):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            tools = root / "tools"
            tools.mkdir()
            shutil.copy2(ROOT / "tools/test_runner.py", tools / "test_runner.py")
            interpreter = tools / "eu_runner.py"
            interpreter.write_text(
                "#!/bin/sh\nprintf '%s\\n' \"$1\"\n"
                "exit \"$MOONPOOL_FIXTURE_STATUS\"\n", encoding="utf-8"
            )
            interpreter.chmod(0o755)
            return subprocess.run(
                [sys.executable, str(tools / "test_runner.py"), "--bench"],
                cwd=root,
                env=dict(os.environ, MOONPOOL_FIXTURE_STATUS=str(status)),
                capture_output=True,
                text=True,
                timeout=10,
            )

    def test_compiler_failure_stops_benchmark_and_returns_nonzero(self):
        result = self.run_bench(7)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("bench_alloc.ex exited with code 7", result.stdout)
        self.assertNotIn("bench_ray.ex", result.stdout)
        self.assertNotIn("All selected test suites passed", result.stdout)

    def test_success_runs_all_three_benchmarks(self):
        result = self.run_bench(0)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        for script in ("bench_alloc.ex", "bench_ray.ex", "bench_ekf.ex"):
            self.assertIn(script, result.stdout)


if __name__ == "__main__":
    unittest.main()
