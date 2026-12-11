import argparse

import numpy as np

from monza_env.env import default_paths
from RoarSim import Sim


def replay(path):
    with np.load(path) as capture:
        actions = np.asarray(capture["actions"], dtype="<f4")
        expected = np.asarray(capture["states"], dtype="<f4")
        prestart = np.asarray(capture.get("prestart", [(0, 1, 0, False, True)] * 20), dtype="<f4")
    if (actions.ndim != 2 or actions.shape[1] != 5 or expected.shape != (len(actions) + 1, 21)
            or prestart.ndim != 2 or prestart.shape[1] != 5):
        raise ValueError("expected five controls and 21 state values per tick")
    if not all(np.isfinite(values).all() for values in (actions, expected, prestart)):
        raise ValueError("replay contains non-finite values")

    sim = Sim(*default_paths())
    try:
        for action in prestart:
            sim.frame(*action)
        for tick, row in enumerate(expected):
            state = np.asarray(sim.state, dtype="<f4")
            mismatch = np.flatnonzero(state.view("<u4") != row.view("<u4"))
            if mismatch.size:
                field = mismatch[0]
                raise ValueError(f"tick {tick}, state field {field}: {state[field]} != {row[field]} (float32 bits)")
            if tick < len(actions):
                sim.frame(*actions[tick])
    finally:
        sim.close()
    return len(expected)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("capture")
    count = replay(parser.parse_args().capture)
    print(f"{count} frames × 21 float32 state fields match bit for bit")
