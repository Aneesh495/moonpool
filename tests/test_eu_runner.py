"""Exercise the runner from a directory outside its checkout."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class RunnerPathTest(unittest.TestCase):
    def test_script_is_relative_to_caller_but_includes_stay_checkout_relative(self):
        with tempfile.TemporaryDirectory() as tmp:
            outer = Path(tmp)
            checkout = outer / "checkout"
            caller = outer / "caller"
            caller.mkdir()
            (checkout / "tools").mkdir(parents=True)
            (checkout / "src").mkdir()
            shutil.copy2(ROOT / "tools/eu_runner.py", checkout / "tools/eu_runner.py")
            # Versioned bootstrap is not involved. The stand-in prints the selected
            # input and verifies that the script still receives its unchanged args.
            eui = checkout / ".euphoria/bin/eui"
            eui.parent.mkdir(parents=True)
            eui.write_text("#!/bin/sh\ncat \"$6\"\nprintf '%s\\n' \"$7\"\n", encoding="utf-8")
            eui.chmod(0o755)
            (checkout / "sample.ex").write_text("checkout copy\n", encoding="utf-8")
            (caller / "sample.ex").write_text("caller copy\n", encoding="utf-8")
            completed = subprocess.run(
                [sys.executable, str(checkout / "tools/eu_runner.py"), "sample.ex", "one arg"],
                cwd=caller, env=os.environ.copy(), capture_output=True, text=True, timeout=10,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertEqual(completed.stdout, "caller copy\none arg\n")

    def test_relative_path_interpreter_survives_the_checkout_directory_switch(self):
        with tempfile.TemporaryDirectory() as tmp:
            outer = Path(tmp)
            checkout = outer / "checkout"
            caller = outer / "caller"
            (checkout / "tools").mkdir(parents=True)
            (caller / "tool-bin").mkdir(parents=True)
            shutil.copy2(ROOT / "tools/eu_runner.py", checkout / "tools/eu_runner.py")
            eui = caller / "tool-bin" / "eui"
            eui.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\"\n", encoding="utf-8")
            eui.chmod(0o755)
            (caller / "sample.ex").touch()
            completed = subprocess.run(
                [sys.executable, str(checkout / "tools/eu_runner.py"), "sample.ex", "argument"],
                cwd=caller, env={**os.environ, "PATH": "tool-bin"},
                capture_output=True, text=True, timeout=10,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertEqual(completed.stdout.splitlines()[-2:], [str(caller / "sample.ex"), "argument"])

    def test_packaged_interpreter_is_found_without_external_which(self):
        with tempfile.TemporaryDirectory() as tmp:
            caller = Path(tmp)
            bins = caller / "isolated-path"
            bins.mkdir()
            system_eui = bins / "eui"
            system_eui.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\"\n", encoding="utf-8")
            system_eui.chmod(0o755)
            (caller / "sample.ex").write_text("", encoding="utf-8")
            checkout = caller / "checkout"
            (checkout / "tools").mkdir(parents=True)
            shutil.copy2(ROOT / "tools/eu_runner.py", checkout / "tools/eu_runner.py")
            completed = subprocess.run(
                [sys.executable, str(checkout / "tools/eu_runner.py"), "sample.ex", "one arg"],
                cwd=caller, env={**os.environ, "PATH": str(bins)}, capture_output=True,
                text=True, timeout=10,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertEqual(completed.stdout.splitlines()[-2:], [str(caller / "sample.ex"), "one arg"])


if __name__ == "__main__":
    unittest.main()
