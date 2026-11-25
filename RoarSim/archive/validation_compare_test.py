import math
from pathlib import Path
import unittest

from validation_compare import compare, read_recording, run_replay

ROOT = Path(__file__).resolve().parent.parent


class CompareTest(unittest.TestCase):
    def test_local_frame_and_wrapped_yaw(self):
        recording = [{"x": "10", "y": "20", "yaw": str(math.pi / 2), "next_x": "10", "next_y": "22",
                      "next_yaw": str(-math.pi + math.pi / 2), "next_speed": "3"}]
        simulation = [{"x_m": "2", "y_m": "0", "yaw_rad": str(-math.pi), "speed_m_per_s": "3"}]
        result = compare(recording, simulation)
        for value in result.values():
            self.assertAlmostEqual(value["max_abs"], 0.0)

    def test_rejects_length_mismatch(self):
        with self.assertRaisesRegex(ValueError, "Step count mismatch"):
            compare([{}], [])

    def test_carla_right_maps_to_local_left_negative(self):
        recording = [{"x": "10", "y": "20", "yaw": "0", "next_x": "12", "next_y": "21",
                      "next_yaw": "0.25", "next_speed": "3"}]
        simulation = [{"x_m": "2", "y_m": "-1", "yaw_rad": "-0.25", "speed_m_per_s": "3"}]
        result = compare(recording, simulation)
        for value in result.values():
            self.assertAlmostEqual(value["max_abs"], 0.0)

    def test_recorded_episodes_replay(self):
        data = ROOT / "monza_research" / "trajectories.csv"
        executable = ROOT / "opus_work" / "build" / "epic_native" / "physx_tesla"
        with data.open(newline="", encoding="utf-8") as stream:
            episodes = sorted({row["episode"] for row in __import__("csv").DictReader(stream)})
        for episode in episodes:
            with self.subTest(episode=episode):
                recording = read_recording(data, episode)
                simulation = run_replay(ROOT / "monza_research", recording, executable)
                self.assertEqual(len(recording), len(simulation))
                self.assertTrue(all(math.isfinite(float(row["x_m"])) for row in simulation))
                if episode.startswith(("left_", "right_")):
                    ref_yaw = float(recording[100]["next_yaw"]) - float(recording[0]["yaw"])
                    sim_yaw = float(simulation[100]["yaw_rad"])
                    self.assertLess(ref_yaw * sim_yaw, 0)


if __name__ == "__main__":
    unittest.main()
