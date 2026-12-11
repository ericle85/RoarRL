import numpy as np

from monza_env.env import default_paths
from RoarSim import Sim


def controls(command):
    steer, drive = command
    return float(steer), float(max(drive, 0)), float(max(-drive, 0)), False, False


def inverse_step(sim, prefix, current, target, seed=(0., .5)):
    prefix = tuple(prefix)
    current, target = (np.asarray(state, dtype=np.float32) for state in (current, target))
    if any(state.shape != (21,) or not np.isfinite(state).all() for state in (current, target)):
        raise ValueError('expected two finite 21-field native simulator states')
    fields = np.r_[0:9, 13:21]
    scales = np.array([.02] * 3 + [.2] * 3 + [.2] * 3 + [2.] * 3 + [.5] * 4 + [1.])

    def residual(command):
        sim.reset()
        for action in prefix:
            sim.frame(*action)
        if not np.array_equal(np.asarray(sim.state, dtype=np.float32), current):
            raise ValueError('prefix does not reproduce the current state')
        sim.frame(*controls(command))
        actual = np.asarray(sim.state)
        error = actual[fields] - target[fields]
        error[3:6] = (error[3:6] + 180) % 360 - 180
        return error / scales

    def rank(candidates):
        return sorted(((command, residual(command)) for command in candidates),
                      key=lambda pair: np.linalg.norm(pair[1]))

    def refine(ranked, best=None, best_error=float('inf')):
        for command, err in ranked:
            drive = command[1]
            low, high = ([-1, 0], [1, 1]) if drive >= 0 else ([-1, -1], [1, 0])
            for _ in range(12):
                score = np.linalg.norm(err)
                if score < best_error:
                    best, best_error = command, score
                if score < .00002:
                    return best, best_error
                steps = np.where(command > np.asarray(high) - .005, -.005, .005)
                jacobian = np.column_stack([(residual(command + d) - err) / step
                                            for d, step in zip(np.diag(steps), steps)])
                change = np.linalg.lstsq(jacobian, -err, rcond=1e-4)[0]
                for fraction in (1., .5, .25, .125):
                    candidate = np.clip(command + fraction * change, low, high)
                    fit = residual(candidate)
                    if np.linalg.norm(fit) < score:
                        command, err = candidate, fit
                        break
                else:
                    break
            if np.linalg.norm(err) < best_error:
                best, best_error = command, np.linalg.norm(err)
        return best, best_error

    pedals = tuple(dict.fromkeys((0., 1., -1., seed[1], -.05, .3, -.3, .65, -.65)))
    best, best_error = refine(rank(np.array([seed[0], d]).clip(-1, 1) for d in pedals)[:4])
    if best_error > .005:
        previous = prefix[-1][0] if prefix else seed[0]
        steering = np.unique(np.clip([previous - .125, previous, previous + .125,
                                     previous - .11, previous + .11,
                                     -.5, -.25, -.125, .125, .25, .5], -1, 1))
        drive = tuple(dict.fromkeys((0., best[1], -1., 1., -.3, -.65)))
        candidates = (np.array([s, d]) for s in steering for d in drive)
        best, best_error = refine(rank(candidates)[:8], best, best_error)
    return controls(best), best_error


def main():
    sim = Sim(*default_paths())
    prefix = [(0., 1., 0., False, True)] * 20 + [controls((0., 1.))] * 70
    try:
        for expected in ((.064, .22), (-.051, -.47)):
            sim.reset()
            for action in prefix:
                sim.frame(*action)
            current = sim.state
            sim.frame(*controls(expected))
            target = sim.state
            action, error = inverse_step(sim, prefix, current, target)
            assert abs(action[0] - expected[0]) < .005, (action, expected)
            assert error < .01, error
            print(f'expected={controls(expected)[:3]} recovered={action[:3]} residual={error:.6g}')
    finally:
        sim.close()


if __name__ == '__main__':
    main()
