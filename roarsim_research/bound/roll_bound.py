import argparse
from pathlib import Path

import numpy as np

from shoot_bound import (DT, PRESTART, Sim, controls, default_paths, fit, fork_evaluate,
                         metrics, reference, replay)


def tangents(window):
    velocity = window[:, 2:]
    return velocity / np.maximum(np.linalg.norm(velocity, axis=1)[:, None], 1e-6)


def blend_reference(target, capture, blend):
    with np.load(capture) as data:
        states = data['states']
    xy = states[:, :2]
    match = []
    k = 0
    for point in target[:, :2]:
        indices = np.arange(max(k - 2, 0), min(k + 32, len(xy) - 1))
        segments = xy[indices + 1] - xy[indices]
        fractions = np.clip(((point - xy[indices]) * segments).sum(axis=1)
                            / np.maximum((segments ** 2).sum(axis=1), 1e-8), 0., 1.)
        projected = xy[indices] + fractions[:, None] * segments
        best = np.argmin(np.sum((projected - point) ** 2, axis=1))
        k = indices[best]
        match.append(projected[best])
    weight = blend * np.clip(np.arange(len(target)) / 100., 0, 1)
    pos = target[:, :2] + weight[:, None] * (np.asarray(match) - target[:, :2])
    kernel = np.array([1, 2, 3, 4, 3, 2, 1]) / 16.
    pos = np.column_stack([np.convolve(np.pad(axis, 3, mode='edge'), kernel, mode='valid') for axis in pos.T])
    direction = np.gradient(pos, axis=0)
    velocity = direction * (np.linalg.norm(target[:, 2:], axis=1)
                            / np.maximum(np.linalg.norm(direction, axis=1), 1e-6))[:, None]
    return np.c_[pos, velocity]


def steering_proposal(start, window, block, yaw):
    look = window[min(block - 1, len(window) - 1), :2] - start[:2]
    speed = np.linalg.norm(start[2:])
    heading = np.arctan2(start[3], start[2]) if speed > 3. else np.deg2rad(yaw)
    alpha = np.arctan2(look[1], look[0]) - heading
    return np.clip(np.arctan2(6.00928 * np.sin(alpha), max(np.linalg.norm(look), 3.)) / .6073, -.9, .9)


def recover_reference(target, shipped, failed, slowdown, width):
    end = failed['states'][-1, :2]
    elapsed = len(failed['actions'])
    lo, hi = max(0, elapsed - 650), min(len(target), elapsed + 650)
    index = lo + np.argmin(np.linalg.norm(target[lo:hi, :2] - end, axis=1))
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(target[:, :2], axis=0), axis=1))]
    influence = np.exp(-.5 * ((distance - distance[index]) / width) ** 2)
    position = target[:, :2] + influence[:, None] * (shipped[:, :2] - target[:, :2])
    factor = 1. - (1. - slowdown) * influence
    times = np.r_[0., np.cumsum(DT / factor[1:])]
    clocks = DT * np.arange(int(times[-1] / DT) + 1)
    pos = np.column_stack([np.interp(clocks, times, axis) for axis in position.T])
    direction = np.gradient(pos, axis=0)
    speed = np.interp(clocks, times, np.linalg.norm(target[:, 2:], axis=1) * factor)
    return np.c_[pos, direction * (speed / np.maximum(np.linalg.norm(direction, axis=1), 1e-6))[:, None]]


def run(target, seconds, resume=None):
    if len(list(Path('/proc/self/task').iterdir())) != 1:
        raise RuntimeError('fork requires one thread; set OPENBLAS_NUM_THREADS=1')
    sim = Sim(*default_paths())
    actions = [(0., 1., 0., True, False), (0., 1., 0., False, False)]
    try:
        for action in PRESTART:
            sim.frame(*action)
        matched_prefix = None
        if resume is not None:
            previous, rewind = resume
            actions = list(previous['actions'][:rewind])
            matched_prefix = previous['target'][:rewind + 1]
        states = [sim.state]
        for action in actions:
            sim.frame(*action)
            states.append(sim.state)
        if resume is not None:
            np.testing.assert_array_equal(np.array(states, dtype=np.float32).view('u4'),
                                          previous['states'][:len(states)].astype(np.float32).view('u4'))
        last = actions[-1]
        seed = np.tile([last[0], last[1] - last[2]], 2)
        progress = 0
        if matched_prefix is not None:
            lo, hi = max(0, len(actions) - 650), min(len(target), len(actions) + 650)
            progress = lo + np.argmin(np.linalg.norm(target[lo:hi, :2] - sim.state[:2], axis=1))
        matched = [0, 0, 0] if matched_prefix is None else []
        status = 'timeout'
        block, commit = 10, 5
        fields = [0, 1, 6, 7]
        while len(actions) * DT < seconds:
            candidates = target[max(0, progress - 6):progress + 41]
            index = max(0, progress - 6) + int(np.argmin(np.linalg.norm(candidates[:, :2] - sim.state[:2], axis=1)))
            if index >= len(target) - 2:
                status = 'finished'
                break
            if np.linalg.norm(target[index, :2] - sim.state[:2]) > 4.:
                status = 'left_line'
                break
            future = np.minimum(index + np.arange(1, 2 * block + 1), len(target) - 1)
            window = target[future]
            start = np.asarray(sim.state)[fields]
            speed = np.linalg.norm(start[2:])
            wanted = np.linalg.norm(target[index, 2:])
            if speed + 1 < wanted:
                distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(target[index:future[-1] + 1, :2], axis=0), axis=1))]
                lead = np.minimum(distance[-1], DT * np.arange(1, len(future) + 1) * (speed + 1.5))
                table = target[index:future[-1] + 1]
                window = np.column_stack([np.interp(lead, distance, feature) for feature in table.T])
            seed = fit(lambda plans: fork_evaluate(sim, plans), window, seed, block, 4,
                       fields, [2., .22, 1.4, .70], actions[-1][0], tangents(window),
                       steering_proposal(start, window, block, sim.state[4]))
            plan = controls(np.repeat(seed.reshape(-1, 2), block, axis=0)[:commit])
            prediction = fork_evaluate(sim, plan[:, None, :])[:, 0]
            n = len(actions)
            for action, expected in zip(plan, prediction):
                sim.frame(*action)
                state = np.asarray(sim.state, dtype=np.float32)
                np.testing.assert_array_equal(state.view('u4'), expected.view('u4'))
                actions.append(action)
                states.append(sim.state)
                near = target[max(0, index - 3):index + 15]
                progress = max(0, index - 3) + int(np.argmin(np.linalg.norm(near[:, :2] - state[:2], axis=1)))
                matched.append(progress)
                if np.linalg.norm(state[9:12]) > 100:
                    status = 'collision'
                    break
            if status == 'collision':
                break
            if n // 100 != len(actions) // 100:
                print('PROGRESS', round(len(actions) * DT, 2), 'reference index', progress,
                      'of', len(target), 'speed', round(float(np.linalg.norm(sim.state[6:8])), 1), flush=True)
        points = target[matched]
        if matched_prefix is not None:
            points = np.concatenate((matched_prefix, points))
        return status, np.asarray(actions), np.array(states, dtype=np.float32), points
    finally:
        sim.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bound', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--pace', type=float, default=.90)
    parser.add_argument('--seconds', type=float, default=420.)
    parser.add_argument('--margin', type=float, default=1.5)
    parser.add_argument('--capture', type=Path)
    parser.add_argument('--blend', type=float, default=.6)
    parser.add_argument('--recover', type=Path)
    parser.add_argument('--slowdown', type=float, default=.72)
    parser.add_argument('--width', type=float, default=100.)
    args = parser.parse_args()
    if not 0 < args.pace <= 1 or not .1 < args.seconds <= 900 or not 0 <= args.margin <= 3:
        parser.error('invalid pace or run limit')
    args.output.mkdir()
    duration, target = reference(args.bound / 'corridor.npz', args.bound / 'sol_h2_brake.npz', args.pace, args.margin)
    if args.capture:
        if not 0 <= args.blend <= 1:
            parser.error('blend must be between zero and one')
        target = blend_reference(target, args.capture, args.blend)
    resume = None
    if args.recover:
        if not args.capture or not 0 < args.slowdown < 1 or not 15 <= args.width <= 250:
            parser.error('recovery requires a shipped capture, slowdown in (0, 1), and width in [15, 250]')
        with np.load(args.recover) as capture:
            failed = {key: capture[key] for key in ('states', 'actions', 'target')}
        clean_line = blend_reference(target, args.capture, 1.)
        target = recover_reference(target, clean_line, failed, args.slowdown, args.width)
        rewind = max(2, len(failed['actions']) - 360)
        print('RECOVER FROM', rewind * DT, 'AFTER FAILURE AT', len(failed['actions']) * DT, flush=True)
        resume = failed, rewind
    status, actions, states, matched = run(target, args.seconds, resume)
    verified = replay(PRESTART, actions)
    np.testing.assert_array_equal(states.view('u4'), verified.view('u4'))
    report = metrics(states, matched)
    print('REPLAY', status, len(actions) * DT, report, 'bit_exact', flush=True)
    np.savez_compressed(args.output / 'replay.npz', states=states, actions=actions, prestart=PRESTART,
                        target=matched, pace=args.pace, margin=args.margin, blend=args.blend if args.capture else 0., reference_seconds=duration, status=status)


if __name__ == '__main__':
    main()
