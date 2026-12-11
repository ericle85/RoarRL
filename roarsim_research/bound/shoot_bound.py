import argparse
import os
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicHermiteSpline

from RoarSim import Sim, SimBatch
from monza_env.env import default_paths


PRESTART = [(0., 1., 0., False, True)] * 20
DT = .05


def controls(commands):
    steer, drive = commands.T
    return np.column_stack((steer, np.maximum(drive, 0), np.maximum(-drive, 0),
                           np.zeros((len(commands), 2))))


def reference(corridor_path, solution_path, pace, margin=0.):
    with np.load(corridor_path) as corridor, np.load(solution_path) as solution:
        time, station, state = (solution[k] for k in ('time', 's', 'x'))
        path, tangents, normals = (corridor[k] for k in ('p', 't', 'n'))
        length = float(solution['length'])
        spacing = float(corridor.get('spacing', length / len(path)))
        arc = spacing * np.arange(len(path))
        if not np.isfinite(spacing) or spacing <= 0 or not arc[-1] < length:
            raise ValueError('expected corridor samples inside one lap')
        along = (station + solution['s0']) % length
        project = lambda values: np.column_stack(
            [np.interp(along, arc, axis, period=length) for axis in values.T])
        normal = project(normals)
        offset = state[0]
        if margin:
            left, right = [np.interp(along, arc, corridor[key], period=length) for key in ('left', 'right')]
            inset = np.minimum(margin, (left - right) / 2)
            shift = np.clip(offset, right + inset, left - inset) - offset
            uniform = np.arange(int(station[-1]) + 1)
            kernel = np.exp(-.5 * (np.arange(-24, 25) / 7.) ** 2)
            smooth = np.convolve(np.interp(uniform, station, shift), kernel / kernel.sum(), mode='same')
            offset = offset + np.interp(station, uniform, smooth) * np.minimum(station / 35., 1.)
        pos = project(path) + offset[:, None] * normal
        tangent = project(tangents)
        heading = np.arctan2(tangent[:, 1], tangent[:, 0]) + state[1]
        if margin:
            derivative = np.gradient(pos, station, axis=0)
            heading = np.arctan2(derivative[:, 1], derivative[:, 0])
        velocity = np.column_stack((np.cos(heading), np.sin(heading))) * state[2, :, None]
        if not np.isfinite(np.c_[time, pos, velocity]).all() or not (np.diff(time) > 0).all():
            raise ValueError('expected a finite, time-ordered reference trajectory')
        clocks = time[0] + DT * pace * np.arange(int((time[-1] - time[0]) / (DT * pace)) + 1)
        trajectory = CubicHermiteSpline(time, pos, velocity)
        targets = np.c_[trajectory(clocks), trajectory(clocks, 1) * pace]
        if "launch_states" in solution:
            launch = solution["launch_states"]
            targets = np.vstack((launch[:, [0, 1, 6, 7]], targets[1:]))
        return float(time[-1]), targets


def batch_evaluate(batch, prefix, plans):
    idx = np.arange(plans.shape[1])
    for i in idx:
        batch.sims[i].reset()
    for action in prefix:
        batch.step_batch(idx, np.broadcast_to(action, (len(idx), 5)))
    return np.stack([batch.step_batch(idx, actions) for actions in plans])


def fork_evaluate(sim, plans, feedback=None):
    jobs = []
    width = 21 if feedback is None else 26
    for actions in plans.transpose(1, 0, 2):
        read_fd, write_fd = os.pipe()
        pid = os.fork()
        if pid == 0:
            os.close(read_fd)
            try:
                result = np.empty((len(actions), width), dtype=np.float32)
                for tick, action in enumerate(actions):
                    if feedback is not None:
                        action = feedback(tick, actions, sim.state)
                        result[tick, 21:] = action
                    sim.frame(*action)
                    result[tick, :21] = sim.state
                with os.fdopen(write_fd, 'wb') as pipe:
                    pipe.write(result.tobytes())
            except BaseException:
                os._exit(1)
            os._exit(0)
        os.close(write_fd)
        jobs.append((pid, read_fd))
    results = []
    for pid, read_fd in jobs:
        with os.fdopen(read_fd, 'rb') as pipe:
            data = pipe.read()
        _, status = os.waitpid(pid, 0)
        if status or len(data) != len(plans) * width * 4:
            results.append(None)
        else:
            results.append(np.frombuffer(data, dtype=np.float32).reshape(len(plans), width))
    if any(result is None for result in results):
        raise RuntimeError('RoarSim fork failed')
    return np.stack(results, axis=1)


def fit(evaluate, targets, seed, repeats, iterations, fields, scales, previous, tangent=None, proposal=None):
    k = len(seed)
    low, high = -np.ones(k), np.ones(k)

    def score(candidates):
        plans = np.stack([controls(np.repeat(command.reshape(-1, 2), repeats, axis=0))
                          for command in candidates], axis=1)
        states = evaluate(plans)
        error = states[:, :, fields] - targets[:, None, :]
        if tangent is not None:
            for start in (0, 2):
                xy = error[:, :, start:start + 2].copy()
                error[:, :, start] = (xy * tangent[:, None, :]).sum(axis=2)
                error[:, :, start + 1] = (xy * (tangent * [1, -1])[:, None, ::-1]).sum(axis=2)
        error /= scales
        hit = np.linalg.norm(states[:, :, 9:12], axis=2) > 100.
        track = np.concatenate((error, hit[:, :, None] * 30.), axis=2).transpose(1, 0, 2).reshape(len(candidates), -1)
        steering = candidates[:, ::2]
        smooth = np.diff(np.column_stack((np.full(len(candidates), previous), steering)), axis=1)
        return np.c_[track, (.25 if repeats > 1 else 0.) * smooth]

    drive_seeds = np.tile(seed, (4, 1))
    drive_seeds[1:, 1::2] = np.array([1., 0., -1.])[:, None]
    if proposal is not None:
        trials = drive_seeds.copy()
        trials[:, ::2] = proposal
        drive_seeds = np.r_[drive_seeds, trials]
    errors = score(drive_seeds)
    best = np.argmin(np.linalg.norm(errors, axis=1))
    command, err = drive_seeds[best], errors[best]
    for _ in range(iterations):
        steps = np.full(k, .025)
        if proposal is not None:
            steps[::2] = .004
        positive = np.minimum(command + np.diag(steps), high)
        negative = np.maximum(command - np.diag(steps), low)
        slopes = score(np.r_[positive, negative])
        jac = ((slopes[:k] - slopes[k:]) / np.diag(positive - negative)[:, None]).T
        change = np.linalg.lstsq(np.r_[jac, .04 * np.eye(k)], np.r_[-err, np.zeros(k)], rcond=1e-5)[0]
        candidates = np.clip(command + np.array([1., .5, .25, .125])[:, None] * change, low, high)
        errors = score(candidates)
        best = np.argmin(np.linalg.norm(errors, axis=1))
        if np.linalg.norm(errors[best]) >= np.linalg.norm(err) - 1e-7:
            break
        command, err = candidates[best], errors[best]
    return command


def replay(prefix, actions):
    sim = Sim(*default_paths())
    try:
        for action in prefix:
            sim.frame(*action)
        states = [sim.state]
        for action in actions:
            sim.frame(*action)
            states.append(sim.state)
        return np.array(states, dtype=np.float32)
    finally:
        sim.close()


def metrics(states, targets):
    xy = np.linalg.norm(states[:, :2] - targets[:, :2], axis=1)
    velocity = np.linalg.norm(states[:, 6:8] - targets[:, 2:4], axis=1)
    return dict(xy_p95=round(float(np.quantile(xy, .95)), 4), xy_max=round(float(xy.max()), 4),
                velocity_p95=round(float(np.quantile(velocity, .95)), 4),
                hits=int((np.linalg.norm(states[:, 9:12], axis=1) > 100).sum()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bound', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--solution', type=Path)
    parser.add_argument('--ticks', type=int, default=120)
    parser.add_argument('--capture', type=Path)
    parser.add_argument('--pace', type=float, default=1.)
    args = parser.parse_args()
    if args.ticks < 2 or not 0 < args.pace <= 1:
        parser.error('expected at least two ticks and a pace in (0, 1]')
    args.output.mkdir()
    fields = [0, 1, 6, 7]
    scales = [.25, .25, .75, .75]
    batch = SimBatch(default_paths(), 16, 8)
    try:
        if args.capture:
            with np.load(args.capture) as capture:
                for tick in (1129, 2029, 3145, 4512):
                    prefix = [*capture['prestart'], *capture['actions'][:tick]]
                    end = tick + 4
                    target = capture['targets'][tick:end]
                    full = [0, 1, 6, 7, 13, 14, 15, 16, 17, 18, 19, 20]
                    plan = fit(lambda plans: batch_evaluate(batch, prefix, plans),
                               target[:, full], np.zeros(8), 1, 12, full,
                               [.1] * 2 + [.2] * 2 + [1.] * 7 + [2.], prefix[-1][0])
                    actions = controls(plan.reshape(-1, 2))
                    recovered = replay(prefix, actions)[1:]
                    print('POLICY WINDOW', tick, metrics(recovered, target[:, fields]),
                          'control_mae', np.mean(np.abs(actions[:, :3] - capture['actions'][tick:end, :3]), axis=0),
                          flush=True)
        solution = args.solution or args.bound / 'sol_h2_brake.npz'
        duration, target = reference(args.bound / 'corridor.npz', solution, args.pace)
        with np.load(solution) as data:
            actions = list(data.get('launch_actions', [(0., 1., 0., True, False), (0., 1., 0., False, False)]))
        seed = np.array([0., 1., 0., 1.])
        horizon, commit = 12, 6
        limit = min(args.ticks, len(target) - 1)
        actions = actions[:limit]
        print('TARGET', duration, 'pace', args.pace, 'segment_seconds', limit * DT, flush=True)
        for tick in range(len(actions), limit, commit):
            window = target[np.minimum(np.arange(tick + 1, tick + horizon + 1), len(target) - 1)]
            seed = fit(lambda plans: batch_evaluate(batch, [*PRESTART, *actions], plans),
                       window, seed, commit, 7, fields, scales, actions[-1][0])
            applied = controls(np.repeat(seed.reshape(-1, 2), commit, axis=0)[:min(commit, limit - tick)])
            actions.extend(applied)
            seed = np.tile(seed[-2:], 2)
        states = replay(PRESTART, actions)
        report = metrics(states[1:], target[1:limit + 1])
        print('BOUND REPLAY', report, flush=True)
        np.savez_compressed(args.output / 'replay.npz', states=states, actions=np.asarray(actions),
                            target=target[:limit + 1], prestart=PRESTART, reference_seconds=duration, pace=args.pace)
        if report['hits'] or report['xy_p95'] > .5 or report['velocity_p95'] > 1.:
            raise SystemExit('Tracking gate failed; replay is diagnostic only')
    finally:
        batch.close()


if __name__ == '__main__':
    main()
