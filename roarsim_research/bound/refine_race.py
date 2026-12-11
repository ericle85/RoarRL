import argparse
from pathlib import Path

import casadi as ca
import numpy as np

from shoot_bound import DT, PRESTART, Sim, default_paths, fork_evaluate, replay
from verify_bound import official_finish, tracking_errors


FIELDS = [0, 1, 6, 7]
GATE = np.array([.05, .05, .10])
MAJOR_IMPULSE = 100.


def action_basis(actions):
    columns = []
    for start in range(0, len(actions), 15):
        end = min(start + 15, len(actions))
        phase = np.sin(np.pi * (np.arange(end - start) + .5) / (end - start))
        for channel, scale in ((0, .025), (1, .08), (2, .06)):
            base = actions[start:end, channel]
            if channel and not ((base > .001) & (base < .999)).any():
                continue
            column = np.zeros(actions.shape)
            column[start:end, channel] = phase * scale
            columns.append(column)
    return np.stack(columns, axis=-1)


def sensitivity(evaluate, actions, basis, states):
    dimensions = basis.shape[-1]
    step = .05
    plus = actions[:, None, :] + step * basis.transpose(0, 2, 1)
    minus = actions[:, None, :] - step * basis.transpose(0, 2, 1)
    plans = np.concatenate((plus, minus), axis=1)
    plans[:, :, :3] = plans[:, :, :3].clip(-1, 1)
    sampled = evaluate(plans)[:, :, :21]
    xy_velocity = sampled[:, :, FIELDS].astype(float)
    positive, negative = xy_velocity[:, :dimensions], xy_velocity[:, dimensions:]
    collision = (np.linalg.norm(sampled[:, :, 9:12], axis=2) > MAJOR_IMPULSE).any(axis=0)
    inconsistency = np.max(np.abs((positive + negative) / 2 - states[:, None, FIELDS]), axis=(0, 2))
    usable = ~(collision[:dimensions] | collision[dimensions:]) & (inconsistency < .15)
    if not usable.any():
        raise RuntimeError('no collision-free, locally consistent perturbations')
    print(f'locally consistent controls={usable.sum()}/{dimensions}', flush=True)
    jacobian = ((positive[:, usable] - negative[:, usable]) / (2 * step)).transpose(0, 2, 1)
    return basis[:, :, usable], jacobian


def finish_margin(positions, waypoints):
    displacement = positions[1] - positions[0]
    offset = waypoints - positions[1]
    fraction = np.clip(offset @ displacement / max(displacement @ displacement, 1e-10), 0, 1)
    distances = np.linalg.norm(offset - fraction[:, None] * displacement, axis=1)
    return distances[0] - distances[1]


def finish_gradient(positions, waypoints):
    step = .001
    perturb = np.eye(4).reshape(4, 2, 2) * step
    return np.array([(finish_margin(positions + q, waypoints) - finish_margin(positions - q, waypoints))
                     / (2 * step) for q in perturb]).reshape(2, 2)


def fit_step(actions, basis, states, derivatives, objective_tick, radius, finish_waypoints):
    dimensions = basis.shape[-1]
    variables = ca.MX.sym('step', dimensions)
    planar = states[:, FIELDS].astype(float)
    jac = derivatives.reshape(-1, dimensions)
    motion = ca.reshape(ca.DM(jac) @ variables, 4, len(actions))
    input_change = ca.DM(basis[:, :3].reshape(-1, dimensions)) @ variables
    nominal = actions[:, :3].ravel()
    lower = np.tile([-1, 0, 0], len(actions)) - nominal
    upper = np.tile(1., len(nominal)) - nominal
    heading = np.deg2rad(states[:, 4])
    cross = (-ca.DM(np.sin(heading)).T * motion[0, :] + ca.DM(np.cos(heading)).T * motion[1, :]).T
    def margin_change(tick):
        gradient = finish_gradient(planar[tick - 1:tick + 1, :2], finish_waypoints)
        return ca.sum1(ca.sum2(ca.DM(gradient.T) * motion[:2, tick - 1:tick + 1]))

    progress = margin_change(objective_tick)
    finish_buffer = finish_margin(planar[-2:, :2], finish_waypoints)
    loss = -progress + .035 * ca.sumsqr(variables) + .02 * ca.sumsqr(cross)
    problem = dict(x=variables, f=loss, g=ca.vertcat(input_change, cross, margin_change(len(actions) - 1)))
    solver = ca.nlpsol('refinement', 'ipopt', problem, {
        'ipopt.print_level': 0, 'ipopt.sb': 'yes', 'ipopt.max_iter': 100, 'print_time': False,
    })
    result = solver(x0=np.zeros(dimensions), lbx=-radius, ubx=radius,
                    lbg=np.r_[lower, np.full(len(actions), -.35), -max(finish_buffer, 0.)],
                    ubg=np.r_[upper, np.full(len(actions), .35), np.inf])
    if not solver.stats()['success']:
        raise RuntimeError(solver.stats()['return_status'])
    step = result['x'].full().ravel()
    proposal = actions + basis @ step
    proposal[:, :3] = np.clip(proposal[:, :3], [-1, 0, 0], 1)
    return proposal, planar + derivatives @ step


def steering_feedback(reference_states):
    xy = reference_states[:, :2]
    yaw = np.unwrap(np.deg2rad(reference_states[:, 4].astype(float)))
    velocity = reference_states[:, 6:8].astype(float)
    speed = np.maximum(np.linalg.norm(velocity, axis=1), .001)
    tangent = velocity / speed[:, None]

    def adjust(tick, plan, state):
        position = np.asarray(state[:2])
        along = (position - xy[tick]) @ tangent[tick]
        phase = np.clip(tick + np.clip(along / (speed[tick] * DT), -2., 2.), 0., len(plan) - 1.)
        lo = int(phase)
        hi = min(lo + 1, len(plan) - 1)
        fraction = phase - lo
        blend = lambda values: (1. - fraction) * values[lo] + fraction * values[hi]
        direction = blend(tangent)
        offset = (position - blend(xy)) @ np.array([-direction[1], direction[0]])
        yaw_error = (np.deg2rad(state[4]) - blend(yaw) + np.pi) % (2 * np.pi) - np.pi
        nominal = blend(plan[:, :3])
        steering = np.clip(nominal[0] - .025 * offset - .28 * yaw_error, -1, 1)
        return np.r_[steering, nominal[1:], plan[tick, 3:]]

    return adjust


def save_candidate(output, original, base_states, start, actions, target, finish_waypoints, finish):
    margins = np.array([finish_margin(target[tick - 1:tick + 1, :2], finish_waypoints)
                        for tick in range(1, len(target))])
    crossings = np.flatnonzero((margins[:-1] < 0) & (margins[1:] >= 0))
    if not len(crossings):
        return False
    lower = crossings[-1]
    fraction = -margins[lower] / (margins[lower + 1] - margins[lower])
    target_seconds = (start + lower + 2 + fraction) * DT
    if abs(finish * DT - target_seconds) > DT:
        return False
    targets = np.vstack((base_states[:start + 1, FIELDS], target))
    np.savez(output, actions=actions, targets=targets, reference_seconds=target_seconds,
             baseline_ticks=len(original), launch_actions=original[:2], launch_states=base_states[:3])
    return True


async def refine(capture_path, waypoints, output, start, iterations, checkpoint):
    with np.load(capture_path) as capture:
        original = capture['actions'].astype(float)
        base_states = capture['states'].astype(np.float32)
    np.testing.assert_array_equal(replay(PRESTART, original).view('u4'), base_states.view('u4'))
    initial_finish = await official_finish(base_states, waypoints)
    if initial_finish != len(original) or not 0 <= start < initial_finish - 2:
        raise ValueError('expected a complete race and an optimization window before the finish')
    native = Sim(*default_paths())
    prefix = original[:start]
    actions = original[start:].copy()
    try:
        for action in (*PRESTART, *prefix):
            native.frame(*action)
        np.testing.assert_array_equal(np.asarray(native.state, dtype=np.float32), base_states[start])
        states = base_states[start + 1:]
        feedback = steering_feedback(base_states[start:-1])
        evaluate = lambda plans: fork_evaluate(native, plans, feedback)
        np.testing.assert_array_equal(evaluate(actions[:, None, :])[:, 0, :21], states)
        objective_tick = len(actions) - 2
        with np.load(waypoints) as source:
            route = source['locations'].astype(float) * [1, -1, 1]
        nearest = np.argmin(np.linalg.norm(route - base_states[0, :3], axis=1))
        finish_waypoints = route[(nearest + np.array([-5, -4])) % len(route), :2]
        for iteration in range(iterations):
            basis = action_basis(actions)
            basis, jac = sensitivity(evaluate, actions, basis, states)
            improved = False
            for radius in (.5, .25, .125, .0625, .03125, .015625, .0078125):
                trial, target = fit_step(actions, basis, states, jac, objective_tick, radius, finish_waypoints)
                response = evaluate(trial[:, None, :])[:, 0]
                actual, executed = response[:, :21], response[:, 21:]
                errors = np.abs(tracking_errors(actual, target, actual[:, 4]))
                window = slice(objective_tick - 1, objective_tick + 1)
                gain = (finish_margin(actual[window, :2], finish_waypoints)
                        - finish_margin(states[window, :2], finish_waypoints))
                hit = (np.linalg.norm(actual[:, 9:12], axis=1) > MAJOR_IMPULSE).any()
                print(f'iteration={iteration} radius={radius} finish_margin_gain={gain:.4f} max_errors={errors.max(axis=0)} hit={hit}', flush=True)
                if hit or gain <= .002 or np.any(errors > GATE):
                    continue
                full_actions = np.vstack((prefix, executed))
                measured = replay(PRESTART, full_actions)
                np.testing.assert_array_equal(measured[start + 1:].view('u4'), actual.view('u4'))
                finish = await official_finish(measured, waypoints)
                print(f'baseline_tick={initial_finish} actual_tick={finish}', flush=True)
                if finish is None or finish > initial_finish:
                    continue
                if finish < initial_finish and save_candidate(
                        output, original, base_states, start, full_actions, target, finish_waypoints, finish):
                    return
                if checkpoint:
                    save_candidate(checkpoint, original, base_states, start, full_actions, target, finish_waypoints, finish)
                actions, states = trial, actual
                improved = True
                break
            if not improved:
                break
    finally:
        native.close()
    raise SystemExit('No earlier official finish verified in this refinement')


if __name__ == '__main__':
    import asyncio

    parser = argparse.ArgumentParser()
    parser.add_argument('capture_path', type=Path)
    parser.add_argument('waypoints', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--start', type=int, required=True)
    parser.add_argument('--iterations', type=int, default=8)
    parser.add_argument('--checkpoint', type=Path)
    asyncio.run(refine(**vars(parser.parse_args())))
