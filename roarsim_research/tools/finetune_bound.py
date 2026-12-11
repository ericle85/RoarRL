import argparse
from pathlib import Path
from unittest.mock import patch

import numpy as np
import torch
from torch.nn import functional as F

import shadow


def rollout(teacher=None, budget=11000, *, adjust=None, record=None, collect=True):
    driver = shadow.Controller()
    sim = driver.reference
    points = driver.env.points
    n = len(points)
    previous = np.asarray(sim.state[:3]) * [1, -1, 1]
    start = (np.argmin(np.linalg.norm(points - previous, axis=1)) + 1) % n
    progress, errors, samples = 0, [], []
    decode = shadow.decode_action
    state = None

    def act(prediction):
        action = decode(prediction)
        if adjust is not None:
            return adjust(driver.segment, action)
        if teacher is None:
            return action
        path, speeds, pace = teacher
        position = state[:2]
        speed = np.linalg.norm(state[3:5])
        j = driver.segment
        idx = (j + np.arange(-10, 16)) % n
        k = idx[np.argmin(np.sum((path[idx] - position) ** 2, axis=1))]
        errors.append(np.linalg.norm(path[k] - position))
        ahead = (k + max(4, round(speed * .36))) % n
        dx, dy = path[ahead] - position
        heading = np.arctan2(state[4], state[3]) if speed > 5 else state[8]
        angle = np.arctan2(dy, dx) - heading
        steer = np.clip(-np.arctan2(6.00928 * np.sin(angle), np.hypot(dx, dy)) / .6073, -1, 1)
        horizon = (k + np.arange(max(2, round(speed * .40)))) % n
        distance = np.arange(len(horizon)) * 2.
        target = np.sqrt(np.min((speeds[horizon] * pace) ** 2 + 2 * 7 * distance))
        drive = np.clip(.27 * (target - speed) + .12, -1, 1)
        label = np.array([steer, drive, 0.], dtype=np.float32)
        return decode(label - np.array([0., 0., 1.], dtype=np.float32))

    def capture(_, inputs, prediction):
        samples.append((inputs[0][0].numpy().copy(), prediction[0].numpy().copy()))

    hook = shadow.model.register_forward_hook(capture) if collect else None
    try:
        with patch.object(shadow, 'decode_action', act):
            for tick in range(budget):
                native = np.asarray(sim.state)
                if record is not None:
                    record[0].append(native.copy())
                pos = native[:3] * [1, -1, 1]
                delta = pos - previous
                length = np.linalg.norm(delta)
                direction = delta / length if length > 1e-5 else np.zeros(3)
                candidates = points[(start + progress + np.arange(min(15, 3*n - progress))) % n]
                residuals = candidates - pos
                progress += np.argmin(np.linalg.norm(residuals - np.clip(residuals @ direction, 0, length)[:, None] * direction, axis=1))
                if np.linalg.norm(native[9:12]) > 100:
                    status = 'collision'
                    break
                if progress >= 3*n - 5:
                    status = 'finished'
                    break
                state = np.r_[pos, native[6:9] * [1, -1, 1],
                              np.deg2rad(native[[5, 3, 4]] * [1, -1, -1]),
                              np.deg2rad(native[13:16] * [1, -1, -1])]
                action = driver.step(state, False)
                if record is not None:
                    record[1].append((*driver.reference_action, False))
                if teacher is not None and tick >= 2:
                    x, _ = samples[-1]
                    samples[-1] = x, np.array([action['steer'], action['throttle'] - action['brake'], -1.], np.float32)
                previous = pos
            else:
                status = 'timeout'
    finally:
        if hook is not None:
            hook.remove()
        driver.twin.close()
    result = dict(status=status, seconds=tick * .05, progress=int(progress),
                  error_p95=round(float(np.quantile(errors, .95)), 2) if errors else None)
    return result, samples


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bound', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--dataset', type=Path)
    parser.add_argument('--steering-only', action='store_true')
    parser.add_argument('--epochs', type=int, default=8)
    args = parser.parse_args()
    args.out.mkdir()
    baseline, anchor = rollout()
    print('BASELINE', baseline, flush=True)
    if baseline['status'] != 'finished':
        raise SystemExit('Shipped checkpoint did not finish the simulator baseline')
    if args.dataset:
        with np.load(args.dataset) as capture:
            demo_x, demo_y = (torch.from_numpy(np.asarray(capture[key], dtype=np.float32))
                              for key in ('inputs', 'actions'))
    else:
        env = shadow.MonzaEnv(paths=('carla',))
        offsets = np.loadtxt(args.bound / 'racing_line_bound.csv')
        speeds = np.loadtxt(args.bound / 'racing_speed_bound.csv')
        assert offsets.shape == speeds.shape == (len(env.points),)
        assert np.isfinite(offsets).all() and np.isfinite(speeds).all() and (speeds > 0).all()
        path = env.points[:, :2] + offsets[:, None] * env.tangents[:, ::-1] * [-1, 1]
        demos = []
        for pace in (.60, .70, .80, .90, 1.):
            row, samples = rollout((path, speeds, pace))
            print('TEACHER', pace, row, flush=True)
            if row['status'] == 'finished' and row['error_p95'] < 1.5:
                demos.extend(samples)
        if not demos:
            raise SystemExit('No clean bound-line demonstrations; checkpoint unchanged')
        demo_x, demo_y = map(lambda a: torch.from_numpy(np.stack(a)), zip(*demos))
    anchor_x, anchor_y = map(lambda a: torch.from_numpy(np.stack(a)), zip(*anchor))
    assert demo_x.shape == (len(demo_y), 565) and demo_y.shape == (len(demo_x), 3)
    assert len(demo_x) and torch.isfinite(demo_x).all() and torch.isfinite(demo_y).all()
    np.savez_compressed(args.out / 'demonstrations.npz', inputs=demo_x.numpy(), actions=demo_y.numpy())
    rng = torch.Generator().manual_seed(30850)
    optimizer = torch.optim.AdamW(shadow.model.parameters(), lr=2e-6 if args.steering_only else 1e-5)
    if args.steering_only:
        with torch.no_grad():
            longitudinal = torch.cat([shadow.model(rows)[:, 1:] for rows in demo_x.split(512)])
    best = baseline['seconds']
    for epoch in range(1, args.epochs + 1):
        for d in torch.randperm(len(demo_x), generator=rng).split(512):
            a = torch.randint(len(anchor_x), (len(d),), generator=rng)
            student = shadow.model(demo_x[d])
            loss = 16 * F.mse_loss(student[:, 0], demo_y[d, 0])
            if args.steering_only:
                loss += 2 * F.mse_loss(student[:, 1:], longitudinal[d])
            else:
                loss += F.mse_loss(student[:, 1], demo_y[d, 1])
                loss += .1 * F.softplus(student[:, 2]).mean()
            loss += 2 * F.mse_loss(shadow.model(anchor_x[a]), anchor_y[a])
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            optimizer.step()
        row, _ = rollout(budget=int(baseline['seconds'] / .05) + 400)
        print('STUDENT', epoch, row, flush=True)
        torch.save(dict(shadow.checkpoint, model=shadow.model.state_dict()), args.out / f'epoch-{epoch}.pt')
        if row['status'] == 'finished' and row['seconds'] < best:
            best = row['seconds']
            torch.save(dict(shadow.checkpoint, model=shadow.model.state_dict()), args.out / 'best.pt')


if __name__ == '__main__':
    main()
