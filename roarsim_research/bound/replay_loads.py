import argparse
from pathlib import Path

import numpy as np

from RoarSim import SimBatch

REST_G = np.array([548.894, 548.811, 413.689, 413.606]) * 9.8
MONZA_PRESTART = [(0, 1, 0, False, True)] * 20


def main(root, capture, out):
    out = Path(out)
    if out.suffix != ".npz":
        out = out.with_name(out.name + ".npz")
    if Path(capture).resolve() == out.resolve():
        raise ValueError("output must not overwrite the telemetry capture")

    with np.load(capture) as data:
        expected = np.asarray(data["states"], dtype="<f4")
        actions = np.asarray(data["actions"])
        prestart = np.asarray(data.get("prestart", MONZA_PRESTART))
    if (actions.ndim != 2 or actions.shape[1] != 5 or not len(actions)
            or expected.shape != (len(actions) + 1, 21)
            or prestart.ndim != 2 or prestart.shape[1] != 5):
        raise ValueError("expected five controls per action and 21 state values per frame")
    if not all(np.isfinite(values).all() for values in (expected, actions, prestart)):
        raise ValueError("replay contains non-finite values")

    data = Path(root) / "RoarSim" / "data"
    paths = tuple(str(data / name) for name in (
        "linux/libroarsim.so", "linux/track.bin", "setup_0.bin", "friction_0.txt", "spawn_0.bin"
    ))
    batch = SimBatch(paths, 1, 1)
    try:
        sim = batch.sims[0]
        for steer, throttle, brake, reverse, handbrake in prestart:
            sim.frame(steer, throttle, brake, bool(reverse), handbrake >= 0.5)

        tires = np.empty((len(actions), 8), dtype=np.float32)
        for tick, row in enumerate(expected):
            state = np.asarray(sim.state, dtype="<f4")
            mismatch = np.flatnonzero(state.view("<u4") != row.view("<u4"))
            if mismatch.size:
                field = mismatch[0]
                raise ValueError(f"tick {tick}, state field {field}: {state[field]} != {row[field]} (float32 bits)")
            if tick < len(actions):
                steer, throttle, brake, reverse, handbrake = actions[tick]
                sim.frame(*np.clip((steer, throttle, brake), -1, 1), bool(reverse), handbrake >= 0.5)
                tires[tick] = batch.tire_state([0])[0]
    finally:
        batch.close()

    loads = 1e3 * tires[:, 4:]
    np.savez(out, states=expected, loads=loads, n=loads / REST_G, lat_slip=tires[:, :4])
    print(f"{len(expected)} states match bit for bit; saved {len(loads)} wheel-load samples")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("root", "capture", "out"):
        parser.add_argument(name)
    main(**vars(parser.parse_args()))
