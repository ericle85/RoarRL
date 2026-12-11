import argparse
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
from unittest.mock import patch

import numpy as np

from finetune_bound import rollout, shadow
from inverse_controls import Sim, default_paths, inverse_step


def compare(job):
    mode, tick, trace = job
    with np.load(trace) as data:
        states, targets, actions, prestart = (data[k] for k in ('states', 'targets', 'actions', 'prestart'))
    sim = Sim(*default_paths())
    try:
        predicted, residual = inverse_step(sim, [*prestart, *actions[:tick]], states[tick], targets[tick])
    finally:
        sim.close()
    return mode, tick, actions[tick, :3], np.asarray(predicted[:3]), residual


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--per-mode', type=int, default=8)
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--capture', type=Path)
    parser.add_argument('--ticks', type=int, nargs='+')
    args = parser.parse_args()
    if args.per_mode < 1:
        parser.error('--per-mode must be positive')

    states, actions, targets = [], [], []
    step = shadow.Controller.step
    prestart = [(0., 1., 0., False, True)] * 20

    def record(driver, *inputs):
        states.append(driver.reference.state)
        action = step(driver, *inputs)
        actions.append(driver.reference_action + (False,))
        targets.append(driver.reference.state)
        return action

    args.output.mkdir()
    trace = args.capture or args.output / 'race.npz'
    if args.capture:
        with np.load(trace) as data:
            actions = data['actions']
    else:
        with patch.object(shadow.Controller, 'step', record):
            race, _ = rollout()
        print('RACE', race, flush=True)
        if race['status'] != 'finished' or race['seconds'] != 308.5:
            raise SystemExit('expected the shipped 308.50 s race')

        states, actions, targets = map(np.asarray, (states, actions, targets))
        np.testing.assert_array_equal(states[1:], targets[:-1])
        np.savez_compressed(trace, states=states, targets=targets,
                            actions=actions, prestart=prestart)
    drive = actions[:, 1] - actions[:, 2]
    eligible = (~actions[:, 3:].astype(bool).any(axis=1)) & (np.arange(len(actions)) >= 2)
    jobs = []
    for mode, mask in (('throttle', drive > 0), ('brake', drive < 0), ('coast', drive == 0)):
        choices = np.flatnonzero(eligible & mask)
        samples = choices[np.linspace(0, len(choices) - 1, min(args.per_mode, len(choices)), dtype=int)]
        jobs.extend((mode, tick, trace) for tick in samples)
    if args.ticks:
        jobs = [job for job in jobs if job[1] in args.ticks]
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context('spawn')) as pool:
        for mode, tick, expected, recovered, residual in pool.map(compare, jobs):
            rows.append((tick, *expected, *recovered, residual))
            print(mode, tick, 'expected', expected.round(4), 'recovered', recovered.round(4),
                  'residual', round(residual, 6), flush=True)
    for mode in ('throttle', 'brake', 'coast'):
        result = np.array([row for job, row in zip(jobs, rows) if job[0] == mode])
        if not len(result):
            continue
        errors = np.abs(result[:, 1:4] - result[:, 4:7])
        print('SUMMARY', mode, len(result), 'MAE', errors.mean(axis=0).round(4),
              'all_within_.05', int((errors <= .05).all(axis=1).sum()),
              'state_residual_below_.01', int((result[:, -1] < .01).sum()), flush=True)
    np.savez_compressed(args.output / 'inverse.npz', rows=np.asarray(rows))


if __name__ == '__main__':
    main()
