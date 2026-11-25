import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class PrepareVehicleSnippetTest(unittest.TestCase):
    def test_four_wheels_and_distinct_filters(self):
        script = Path(__file__).with_name("prepare_vehicle_snippet.py")
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "source.cpp"
            output = Path(directory) / "output.cpp"
            source.write_text("const PxU32 nbWheels = 6;\nvehicleDesc.chassisSimFilterData = PxFilterData(COLLISION_FLAG_WHEEL, COLLISION_FLAG_WHEEL_AGAINST, 0, 0);\n", encoding="utf-8")
            subprocess.run([sys.executable, str(script), str(source), str(output)], check=True)
            prepared = output.read_text(encoding="utf-8")
            self.assertIn("const PxU32 nbWheels = 4;", prepared)
            self.assertIn("vehicleDesc.wheelSimFilterData = PxFilterData(COLLISION_FLAG_WHEEL, COLLISION_FLAG_WHEEL_AGAINST, 0, 0);", prepared)
            source.write_text("invalid", encoding="utf-8")
            result = subprocess.run([sys.executable, str(script), str(source), str(output)], capture_output=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(output.read_text(encoding="utf-8"), prepared)


if __name__ == "__main__":
    unittest.main()
