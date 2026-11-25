import collections
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "pipelines" / "oracle"))
from read import records


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def main():
    seen = []
    previous = None
    substeps = 0
    mismatches = collections.Counter()
    first = None
    frames = 0
    run = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    for record in records(sys.argv[1]):
        if record["phase"]:
            continue
        car = record["vehicles"][0]
        if car["pointer"] not in seen:
            seen.append(car["pointer"])
        if len(seen) != run + 1 or car["pointer"] != seen[run]:
            continue
        current = car["component"][4:7]
        if previous is not None and substeps % 10 == 0:
            frames += 1
            for axis, (old, pose, expected) in enumerate(zip(previous, car["pose"][4:7], current)):
                actual = f32(old + f32(pose - old))
                if struct.pack("<f", actual) != struct.pack("<f", expected):
                    mismatches[axis] += 1
                    if first is None:
                        first = (substeps, axis, old, pose, actual, expected)
        previous = current
        substeps += 1
    print(f"run={run} frames={frames} mismatches_by_axis={dict(mismatches)} first={first}")
    if not frames or mismatches:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
