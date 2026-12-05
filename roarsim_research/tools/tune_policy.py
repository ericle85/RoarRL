import argparse
import asyncio
import hashlib
import json
import math
import sys
from dataclasses import asdict, dataclass
from itertools import product
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch
from torch import nn

from monza_env.action_parser import SteeringBlend
from monza_env.batch import BatchMonzaEnv
from monza_env.env import waypoints_path

ROOT = Path(__file__).resolve().parents[2]
REVERSE_BRAKE = -2.0


@dataclass(frozen=True)
class Settings:
    frames: int = 2
    radius: float = .26
    steer: float = 1.
    throttle: float = 1.
    brake: float = 1.


BASELINE = Settings()
PRESETS = (
    BASELINE, Settings(brake=.93), Settings(1, .4), Settings(1, .4, .97),
    Settings(1, .26, 1.12, 1.06, .98), Settings(1, .4, 1.1, 1., .94), Settings(1, .4, 1.12),
)


def load_checkpoint(path):
    archive = torch.load(path / "PPO_POLICY.pt", map_location="cpu", weights_only=True)
    stats = json.loads((path / "BOOK_KEEPING_VARS.json").read_text())
    stats = stats["obs_running_stats"]
    mean = np.asarray(stats["mean"], dtype=np.float32)
    variance = np.asarray(stats["var"], dtype=np.float64)
    count = stats["count"]
    if mean.shape not in ((557,), (565,)) or variance.shape != mean.shape or count < 2:
        raise ValueError("Expected a Sophy checkpoint with matching observation statistics")
    if not np.isfinite(mean).all() or not np.isfinite(variance).all() or np.any(variance < 0):
        raise ValueError("Invalid observation statistics")
    std = np.sqrt(np.where(variance == 0, 1, variance / (count - 1))).astype(np.float32)
    outputs = archive["model.8.bias"].numel()
    drives = (-1, -.5, 0, .5, 1)
    if outputs == 54:
        drives = (REVERSE_BRAKE, *drives)
    elif outputs != 45:
        raise ValueError(f"Unsupported action table: {outputs} actions; expected 45 or 54")
    grid = np.array(list(product((-1, -.5, -.25, -.1, 0, .1, .25, .5, 1), drives)), dtype=np.float32)
    layers = [layer for width in (mean.size, 512, 512, 512) for layer in (nn.Linear(width, 512), nn.ReLU())]
    model = nn.Sequential(*layers, nn.Linear(512, outputs), nn.Softmax(dim=-1)).eval().requires_grad_(False)
    model.load_state_dict({key.removeprefix("model."): value for key, value in archive.items()})
    return model, mean, std, grid


def make_blend(grid, radius):
    blend = SteeringBlend(grid)
    steer, drive = grid.T
    neighborhoods = [np.flatnonzero(row) for row in
                     (drive[:, None] == drive) & (np.abs(steer[:, None] - steer) <= radius)]
    width = max(map(len, neighborhoods))
    blend.indices = np.array([np.pad(row, (0, width - len(row))) for row in neighborhoods])
    blend.valid = np.arange(width) < np.array(list(map(len, neighborhoods)))[:, None]
    blend.steering = steer[blend.indices]
    return blend


def controls(action, settings):
    steer, drive = action
    reverse = drive <= REVERSE_BRAKE
    return np.array([[np.clip(steer * settings.steer, -1, 1),
                      1. if reverse else min(1., max(drive, 0) * settings.throttle),
                      1. if reverse else min(1., max(-drive, 0) * settings.brake),
                      reverse, False]], dtype=np.float32)


class ReferenceCar:
    def __init__(self, simulator):
        self.sim = simulator

    def get_3d_location(self):
        x, y, z = self.sim.state[:3]
        return np.array([x, -y, z], dtype=np.float32)

    def get_roll_pitch_yaw(self):
        pitch, yaw, roll = self.sim.state[3:6]
        return np.deg2rad([roll, -pitch, -yaw])


async def competition_start(env):
    sys.path[:0] = [str(ROOT / "RoarSim/tests/data" / folder) for folder in ("roar_py", "competition")]
    from competition_runner import RoarCompetitionRule
    from roar_py_interface import RoarPyWaypoint

    sim = env.sim.sims[0]
    for _ in range(20):
        sim.frame(0., 1., 0., False, True)
    waypoints = RoarPyWaypoint.load_waypoint_list(np.load(waypoints_path))
    rule = RoarCompetitionRule(waypoints * 3, ReferenceCar(sim), None)
    rule.initialize_race()
    p, _, velocity, _, _, _ = env.read(np.asarray([sim.state], dtype=np.float32))
    _, env.segments[:], env.progress[:], _ = env.project(p, env.track_segments)
    env.velocity[:] = velocity
    for reverse in (True, False):
        await rule.tick()
        launch = np.array([[0., 1., 0., reverse, False]], dtype=np.float32)
        _, _, _, _, _, features = env.advance(env.indices, launch)
        sim.read()
    return rule, env.observe(*features)


async def evaluate(settings):
    model, mean, std, grid = policy
    env = BatchMonzaEnv(1, 1, 123, features="sophy-tires" if mean.size == 565 else "sophy", race_launch=True)
    blend = make_blend(grid, settings.radius)
    try:
        rule = None
        if rules == "competition":
            rule, obs = await competition_start(env)
        else:
            obs = env.reset(competition_spawn=True)
        peak, reverse_frames, status = 0., 0, None
        sim = env.sim.sims[0]
        while status is None:
            probabilities = model(torch.from_numpy(np.clip((obs - mean) / std, -5, 5))).numpy()
            action = controls(blend(probabilities, probabilities.argmax(axis=1))[0], settings)
            for _ in range(settings.frames):
                if rule is not None:
                    await rule.tick()
                    if rule.lap_finished():
                        status = "finished"
                        break
                _, done, truncated, crashed, finished, features = env.advance(env.indices, action)
                sim.read()
                impulse = math.hypot(*sim.state[9:12])
                peak = max(peak, impulse)
                reverse_frames += int(action[0, 3])
                if rule is None and (done.item() or truncated.item()):
                    status = "finished" if finished.item() else "collision" if crashed.item() else "dnf"
                elif rule is not None and impulse > 100.:
                    status = "collision"
                elif env.steps[0] >= env.env.max_steps:
                    status = "dnf"
                if status is not None:
                    break
            if status is None:
                obs = env.observe(*features)
        return dict(settings=asdict(settings), seconds=round(int(env.steps[0]) * .05, 2),
                    status=status, peak_impulse=round(peak, 6), reverse_frames=reverse_frames)
    finally:
        env.close()


def run(settings):
    return asyncio.run(evaluate(settings))


def main():
    parser = argparse.ArgumentParser(description="Rank PPO settings on a saved checkpoint; no training or Wine required.")
    parser.add_argument("checkpoint", type=Path, help="directory containing PPO_POLICY.pt and BOOK_KEEPING_VARS.json")
    parser.add_argument("--rules", choices=("competition", "training"), default="competition")
    parser.add_argument("--workers", type=int, default=4)
    batch = parser.add_mutually_exclusive_group()
    batch.add_argument("--sweep", action="store_true", help="test the full cadence, steering and pedal grid")
    batch.add_argument("--grid", type=Path, help="JSON array of settings objects to test alongside the baseline")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")

    global policy, rules
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    policy, rules = load_checkpoint(args.checkpoint), args.rules
    jobs = PRESETS
    if args.sweep:
        jobs += tuple(Settings(*values) for values in product(
            (1, 2), (.26, .4), (.97, 1., 1.1, 1.12), (1., 1.06), (.94, .98, 1.)))
    elif args.grid:
        jobs = (BASELINE, *(Settings(**entry) for entry in json.loads(args.grid.read_text())))
    if any(type(job.frames) is not int or not 1 <= job.frames <= 8
           or not all(math.isfinite(value) and 0 <= value <= 2
                      for value in (job.radius, job.steer, job.throttle, job.brake)) for job in jobs):
        parser.error("settings require 1–8 frames per decision and finite radius and gains in [0, 2]")

    baseline = run(BASELINE)
    print("BASELINE", json.dumps(baseline), flush=True)
    results = [baseline]
    with Pool(args.workers) as pool:
        for result in pool.imap_unordered(run, [job for job in dict.fromkeys(jobs) if job != BASELINE], chunksize=1):
            results.append(result)
            print("RESULT", json.dumps(result), flush=True)
    clean = sorted((r for r in results if r["status"] == "finished" and r["peak_impulse"] == 0),
                   key=lambda r: (r["seconds"], r is not baseline, tuple(r["settings"].values())))
    best = clean[0] if clean else None
    if best is not None and run(Settings(**best["settings"])) != best:
        raise RuntimeError("The winning settings did not reproduce on a fresh simulator")
    files = (args.checkpoint / filename for filename in ("PPO_POLICY.pt", "BOOK_KEEPING_VARS.json"))
    fingerprints = {file.name: hashlib.sha256(file.read_bytes()).hexdigest() for file in files}
    print("SUMMARY", json.dumps(dict(rules=rules, checkpoint=args.checkpoint.name, sha256=fingerprints,
                                     tried=len(results), clean=len(clean), baseline=baseline, best=best)))


if __name__ == "__main__":
    main()
