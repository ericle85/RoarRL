import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from validation_compare import compare, read_recording, run_replay

ROOT = HERE.parents[1]
EPISODES = ("accelerate_half", "accelerate_full", "brake_half", "brake_full",
            "left_small", "right_small", "left_large", "right_large")


def first_moving(speeds):
    return next((i for i, v in enumerate(speeds) if v > 0.05), None)


def episode(executable, name):
    recording = read_recording(ROOT / "monza_research/trajectories.csv", name)
    simulation = run_replay(ROOT / "monza_research", recording, executable, 0.15, 1.8 * 1.4)
    return {
        "errors": compare(recording, simulation),
        "first_moving_step": first_moving([float(r["speed_m_per_s"]) for r in simulation]),
        "carla_first_moving_step": first_moving([float(r["next_speed"]) for r in recording]),
    }


def main():
    executable = Path(sys.argv[1])
    report = {name: episode(executable, name) for name in EPISODES}
    (HERE / "comparison.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({n: (round(r["errors"]["speed_m_per_s"]["rmse"], 3), r["first_moving_step"], r["carla_first_moving_step"])
                      for n, r in report.items()}))


if __name__ == "__main__":
    main()
