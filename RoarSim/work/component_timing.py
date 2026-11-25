import collections
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "pipelines" / "oracle"))
from read import records


def main():
    seen = []
    previous = None
    changes = collections.Counter()
    substeps = 0
    run = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    for record in records(sys.argv[1]):
        if record["phase"]:
            continue
        car = record["vehicles"][0]
        if car["pointer"] not in seen:
            seen.append(car["pointer"])
        if len(seen) != run + 1 or car["pointer"] != seen[run]:
            continue
        component = car["component"][:12]
        if previous is not None and component != previous:
            changes[substeps % 10] += 1
        previous = component
        substeps += 1
    print(f"run={run} substeps={substeps} component_changes_by_phase={dict(changes)}")
    if not substeps or not changes or set(changes) != {0}:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
