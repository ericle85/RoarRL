import json
import math
import sys
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[2] / "monza_research"
sys.path.insert(0, str(RESEARCH))

from tesla_compare import load, run_standalone, standalone_inputs

DRAG_AREA_M2 = 1.80 * 1.40
HORIZON = 40
STARTS = (40, 60, 80, 100, 120)


def window(directory, values, reference, start, drag):
    carla = [float(row["next_speed"]) for row in reference[start:start + HORIZON]]
    sim = run_standalone(directory, values, float(reference[start]["speed"]), HORIZON, drag, DRAG_AREA_M2)
    assert len(sim) == HORIZON and all(map(math.isfinite, sim))
    accel = lambda xs: (xs[-1] - xs[0]) / ((len(xs) - 1) * 0.05)
    return {"start_step": start, "start_speed": float(reference[start]["speed"]),
            "rmse": math.sqrt(sum((a - b) ** 2 for a, b in zip(sim, carla)) / HORIZON),
            "final_error": sim[-1] - carla[-1], "sim_accel": accel(sim), "carla_accel": accel(carla)}


def main():
    directory = RESEARCH
    physics, reference = load(directory, "accelerate_full")
    values = standalone_inputs(physics)
    result = {f"drag_{label}": [window(directory, values, reference, s, drag) for s in STARTS]
              for label, drag in (("off", 0.0), ("on", physics["drag_coefficient"]))}
    (Path(__file__).resolve().parents[1] / "data" / "midrace_comparison.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
