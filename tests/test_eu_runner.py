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


if __name__ == "__main__":
    unittest.main()
