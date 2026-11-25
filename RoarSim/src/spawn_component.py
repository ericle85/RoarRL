import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "pipelines" / "oracle"))
from read import records


def spawn_component(path, run):
    seen = []
    for record in records(path):
        car = record["vehicles"][0]
        if car["pointer"] not in seen:
            seen.append(car["pointer"])
        if len(seen) == run + 1 and not record["phase"]:
            return car["component"]
    raise SystemExit(f"run {run} not found")


if __name__ == "__main__":
    Path(sys.argv[3]).write_bytes(struct.pack("<16f", *spawn_component(sys.argv[1], int(sys.argv[2]))))
