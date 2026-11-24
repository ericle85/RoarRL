import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from tesla_setup_header import vec


class TeslaSetupHeaderTest(unittest.TestCase):
    def test_carla_to_snippet_basis(self):
        self.assertEqual(vec([1, -2, 3]), "PxVec3(-2.000000000000e+00f, 3.000000000000e+00f, 1.000000000000e+00f)")
        with self.assertRaises(ValueError):
            vec([1, 2, float("nan")])

    def test_header_contains_captured_geometry(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "tesla_setup.h"
            subprocess.run([sys.executable, str(Path(__file__).with_name("tesla_setup_header.py")), str(output)], check=True)
            lines = output.read_text(encoding="utf-8").splitlines()
        self.assertEqual(lines[0].count("PxVec3("), 58)
        self.assertEqual(lines[3].count("PxVec3("), 4)
        self.assertIn("-6.364868022501e-05f, 4.120669555664e-01f, 3.361036682129e-01f", lines[1])


if __name__ == "__main__":
    unittest.main()
