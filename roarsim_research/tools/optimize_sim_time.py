import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from finetune_bound import rollout, shadow
from shoot_bound import PRESTART, replay


def braking_zones(capture, points):
    with np.load(capture) as data:
        states, actions = data['states'], data['actions']
    positions = states[:, :2] * [1, -1]
    scores = np.zeros(len(points))
    speed = np.linalg.norm(states[:, 6:8], axis=1)
    for pos, brake, v in zip(positions, actions[:, 2], speed):
        if brake > .12 and v > 26.:
            j = np.argmin(np.sum((points[:, :2] - pos) ** 2, axis=1))
            scores[j] += brake * v
    width = 25
    scores = np.convolve(np.pad(scores, width, mode='wrap'), np.ones(2 * width + 1), mode='valid')
    positions = []
    for _ in range(10):
        i = int(np.argmax(scores))
        if scores[i] <= 0:
            break
        positions.append(i)
        scores[(i + np.arange(-65, 66)) % len(points)] = 0
    if not positions:
        raise ValueError('no braking zones found in the baseline race')
    return np.asarray(positions)


def profile(zones, params, n):
    j = np.arange(n)[:, None]
    delta = (j - zones[None, :] + n // 2) % n - n // 2
    weight = np.maximum(1. - np.abs(delta) / 40., 0.) ** 2
    return weight @ params


def evaluate(job, record=None):
    zones, params, n = job
    values = profile(zones, params, n)

    def adjust(segment, action):
        steer, drive = values[segment]
        if action['reverse'] or (steer == 0. and drive == 0.):
            return action
        pedal = np.clip(action['throttle'] - action['brake'] + drive, -1., 1.)
        return dict(action, steer=float(np.clip(action['steer'] + steer, -1., 1.)),
                    throttle=float(max(pedal, 0.)), brake=float(max(-pedal, 0.)))

    return rollout(adjust=adjust, record=record, collect=False, budget=6400)[0]


def save_verified(job, expected, path):
    trace = ([], [])
    actual = evaluate(job, trace)
    if actual != expected:
        raise RuntimeError(f'candidate did not reproduce: {actual} != {expected}')
    states, actions = np.array(trace[0], dtype=np.float32), np.array(trace[1], dtype=np.float32)
    np.testing.assert_array_equal(states.view('u4'), replay(PRESTART, actions).view('u4'))
    with path.open('xb') as file:
        np.savez_compressed(file, states=states, actions=actions, prestart=PRESTART,
                            zones=job[0], parameters=job[1], seconds=actual['seconds'])
    print('VERIFIED', actual['seconds'], path.name, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('capture', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--workers', type=int, default=6)
    parser.add_argument('--rounds', type=int, default=6)
    args = parser.parse_args()
    args.out.mkdir()
    n = len(points := shadow.MonzaEnv(paths=('carla',)).points)
    zones = braking_zones(args.capture, points)
    best = np.zeros((len(zones), 2))
    baseline = evaluate((zones, best, n))
    print('BASELINE', baseline, 'ZONES', zones.tolist(), flush=True)
    if baseline['status'] != 'finished' or baseline['seconds'] != 308.5:
        raise SystemExit('expected a verified 308.50 s baseline')
    fastest = baseline['seconds']
    rng = np.random.default_rng(29844)
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context('spawn')) as pool, (args.out / 'trials.jsonl').open('x', buffering=1) as log:
        for generation in range(args.rounds):
            size = 1. if generation < 3 else .60
            initial = best.copy()
            mutants = []
            for index in range(len(zones)):
                for axis, magnitude in enumerate((.0035, .095)):
                    for sign in (-1., 1.):
                        candidate = initial.copy()
                        candidate[index, axis] += size * sign * magnitude
                        mutants.append(candidate)
            if generation:
                noise = rng.normal(size=(20, *initial.shape)) * [size * .0017, size * .040]
                noise *= (rng.random((20, len(zones), 1)) < .30)
                mutants.extend(initial + noise)
            for index, (candidate, row) in enumerate(zip(mutants, pool.map(evaluate, ((zones, p, n) for p in mutants)))):
                log.write(json.dumps(dict(row, generation=generation, trial=index, parameters=candidate.tolist())) + '\n')
                if row['status'] == 'finished' and row['seconds'] < fastest:
                    fastest, best = row['seconds'], candidate
                    save_verified((zones, best, n), row, args.out / f'best-{fastest:.2f}.npz')
            print('ROUND', generation + 1, 'best', fastest, flush=True)
    print('COMPLETE', fastest, flush=True)


if __name__ == '__main__':
    main()
