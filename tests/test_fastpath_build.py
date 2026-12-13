"""Build the documented native library path and load the actual artifact."""
import ctypes
from pathlib import Path
import platform
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(platform.system() in ("Linux", "Darwin"), "supported native targets only")
class FastpathBuildTest(unittest.TestCase):
    def test_documented_native_library_is_loadable(self):
        suffix = ".dylib" if platform.system() == "Darwin" else ".so"
        with tempfile.TemporaryDirectory() as scratch:
            output = Path(scratch) / "native"
            artifact = output / ("libfastpath" + suffix)
            build = subprocess.run(
                ["make", f"BIN_DIR={output}", str(artifact)],
                cwd=ROOT, capture_output=True, text=True, timeout=30,
            )
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            self.assertTrue(artifact.is_file(), artifact)
            library = ctypes.CDLL(str(artifact))
            library.fastpath_init.argtypes = []
            library.fastpath_init.restype = ctypes.c_int
            self.assertEqual(library.fastpath_init(), 1)
            self.assertEqual(list(output.iterdir()), [artifact])


if __name__ == "__main__":
    unittest.main()
