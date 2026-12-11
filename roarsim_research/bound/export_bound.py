import argparse
from pathlib import Path
from unittest.mock import patch

import numpy as np
import shadow
from RoarSim import Sim


def race_progress(points, positions):
    n = len(points)
    start = (np.argmin(np.linalg.norm(points - positions[0], axis=1)) + 1) % n
    progress = 0
    for previous, position in zip(positions[:-1], positions[1:]):
        delta = position - previous
        length = np.linalg.norm(delta)
        direction = delta / length if length > 1e-5 else np.zeros(3)
        idx = (start + progress + np.arange(min(15, 3 * n - progress))) % n
        residuals = points[idx] - position
        progress += np.argmin(np.linalg.norm(residuals - np.clip(residuals @ direction, 0, length)[:, None] * direction, axis=1))
        if progress >= 3 * n - 5:
            return progress
    return progress


def finish(capture):
    if str(capture['status']) != 'finished':
        raise ValueError('expected the shooting solver to reach the end of the reference')
    points = shadow.MonzaEnv(paths=('carla',)).points
    goal = 3 * len(points) - 5
    states, actions = list(capture['states']), list(capture['actions'])
    sim = Sim(*shadow.default_paths())
    try:
        for action in (*capture['prestart'], *actions):
            sim.frame(*action)
        np.testing.assert_array_equal(np.asarray(sim.state, dtype=np.float32).view('u4'),
                                      np.asarray(states[-1], dtype=np.float32).view('u4'))
        for _ in range(21):
            if race_progress(points, np.asarray(states)[:, :3] * [1, -1, 1]) >= goal:
                return dict(capture, states=np.asarray(states, dtype=np.float32),
                            actions=np.asarray(actions), target=np.concatenate((capture['target'],
                            np.repeat(capture['target'][-1:], len(states) - len(capture['states']), axis=0))))
            action = (0., 0., 0., False, False)
            sim.frame(*action)
            if np.linalg.norm(sim.state[9:12]) > 100:
                break
            states.append(sim.state)
            actions.append(action)
    finally:
        sim.close()
    raise ValueError('coasting past the end of the reference did not reach the official finish')


def export(capture):
    if str(capture['status']) != 'finished':
        raise ValueError('training export requires a complete rollout')
    states = np.asarray(capture['states'], dtype=np.float32)
    actions = np.asarray(capture['actions'], dtype=np.float32)
    if len(states) != len(actions) + 1 or np.any(np.linalg.norm(states[:, 9:12], axis=1) > 100):
        raise ValueError('expected a complete collision-free replay')
    inputs = []
    driver = shadow.Controller()
    points = driver.env.points
    progress = race_progress(points, states[:, :3] * [1, -1, 1])
    if progress < 3 * len(points) - 5:
        driver.twin.close()
        raise ValueError(f'official waypoint check did not finish: {progress}/{3 * len(points)}')

    def hook(_, args, _prediction):
        inputs.append(args[0][0].numpy().copy())

    def decode(_):
        steer, throttle, brake, reverse, hand_brake = action
        return dict(steer=float(steer), throttle=float(throttle), brake=float(brake),
                    reverse=bool(reverse), hand_brake=float(hand_brake))

    def verify(expected):
        np.testing.assert_array_equal(np.array(driver.reference.state, dtype=np.float32).view('u4'),
                                      expected.view('u4'))

    handle = shadow.model.register_forward_hook(hook)
    try:
        with patch.object(shadow, 'decode_action', decode):
            for raw, action in zip(states, actions):
                verify(raw)
                state = np.r_[raw[:3] * [1, -1, 1], raw[6:9] * [1, -1, 1],
                              np.deg2rad(raw[[5, 3, 4]].astype(float) * [1, -1, -1]),
                              np.deg2rad(raw[13:16].astype(float) * [1, -1, -1])]
                driver.step(state, False)
            verify(states[-1])
    finally:
        handle.remove()
        driver.twin.close()
    inputs = np.stack(inputs)
    labels = np.c_[actions[2:, 0], actions[2:, 1] - actions[2:, 2], actions[2:, 3]]
    if inputs.shape != (len(labels), 565) or not np.isfinite(inputs).all():
        raise ValueError('failed to reproduce policy observations')
    return inputs, labels


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('capture', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--finish-replay', type=Path)
    args = parser.parse_args()
    with np.load(args.capture) as data:
        capture = finish(data) if args.finish_replay else data
        inputs, actions = export(capture)
        if args.finish_replay:
            with args.finish_replay.open('xb') as file:
                np.savez_compressed(file, **capture)
            print(f'OFFICIAL FINISH {len(capture["actions"]) * .05:.2f}s', flush=True)
    with args.output.open('xb') as file:
        np.savez_compressed(file, inputs=inputs, actions=actions)
    print(f'EXPORTED {len(inputs)} observation/control pairs', flush=True)


if __name__ == '__main__':
    main()
