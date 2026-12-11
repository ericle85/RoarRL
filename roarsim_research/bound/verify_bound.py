import argparse
import asyncio
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from shoot_bound import DT, PRESTART, reference, replay


async def official_finish(states, waypoints):
    fixtures = Path(__file__).resolve().parents[2] / 'RoarSim/tests/data'
    sys.path[:0] = [str(fixtures / 'roar_py'), str(fixtures / 'competition')]
    import roar_py_interface
    from competition_runner import RoarCompetitionRule

    with np.load(waypoints) as source:
        route = roar_py_interface.RoarPyWaypoint.load_waypoint_list(source)
    locations = states[:, :3] * np.array([1, -1, 1], dtype=states.dtype)
    location = locations[0]
    vehicle = SimpleNamespace(get_3d_location=lambda: location, get_roll_pitch_yaw=lambda: np.zeros(3))
    rule = RoarCompetitionRule(route * 3, vehicle, None)
    rule.initialize_race()
    for tick, location in enumerate(locations):
        await rule.tick()
        if rule.lap_finished():
            return tick
    return None


def tracking_errors(states, targets, yaw):
    velocity = targets[:, 2:]
    direction = np.deg2rad(yaw)
    tangent = np.c_[np.cos(direction), np.sin(direction)]
    speed = np.linalg.norm(velocity, axis=1)
    moving = speed > .05
    tangent[moving] = velocity[moving] / speed[moving, None]
    offset = states[:, :2] - targets[:, :2]
    return np.c_[
        np.sum(offset * tangent, axis=1),
        np.sum(offset * tangent[:, ::-1] * [-1, 1], axis=1),
        np.linalg.norm(states[:, 6:8] - velocity, axis=1),
    ]


def verify(corridor, waypoints, solution, replay_path):
    with np.load(replay_path) as capture:
        actions = capture['actions']
    if (actions.ndim != 2 or actions.shape[1] != 5 or not len(actions)
            or not np.isfinite(actions).all() or not (np.abs(actions[:, :3]) <= 1).all()
            or not np.isin(actions[:, 3:], [0, 1]).all()):
        raise ValueError('expected finite, legal five-field actions')
    with np.load(solution) as data:
        launch = data.get('launch_actions')
        launch_states = data.get('launch_states')
        if 'targets' in data:
            targets, duration = data['targets'], float(data['reference_seconds'])
        else:
            duration, targets = reference(corridor, solution, 1.)
    if (targets.ndim != 2 or targets.shape[1] != 4 or not len(targets)
            or not np.isfinite(targets).all() or not np.isfinite(duration) or duration <= 0):
        raise ValueError('expected finite time-aligned XY and planar velocity targets')
    states = replay(PRESTART, actions)
    if launch is not None:
        np.testing.assert_array_equal(actions[:len(launch)], launch)
    if launch_states is not None:
        np.testing.assert_array_equal(states[:len(launch_states)].view('u4'), launch_states.astype(np.float32).view('u4'))
    finish = asyncio.run(official_finish(states, waypoints))
    audited = min(len(states), len(targets), finish + 1 if finish is not None else len(states))
    errors = np.abs(tracking_errors(states[:audited], targets[:audited], states[:audited, 4]))
    hits = np.flatnonzero(np.linalg.norm(states[:finish + 1 if finish is not None else len(states), 9:12], axis=1) > 100)
    misses = np.flatnonzero(np.any(errors > [.05, .05, .10], axis=1))
    print(f'Official finish tick={finish}, target={duration:.4f}s, audited ticks={audited}, major hits={len(hits)}')
    print(f'Max along/cross/velocity errors={errors.max(axis=0)}, first tolerance miss={misses[0] if len(misses) else None}')
    return (finish is not None and audited == finish + 1 and abs(finish * DT - duration) <= DT + 1e-9
            and not len(hits) and not len(misses))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    for name in ('corridor', 'waypoints', 'solution', 'replay_path'):
        parser.add_argument(name)
    raise SystemExit(0 if verify(**vars(parser.parse_args())) else 1)
