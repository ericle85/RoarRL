import argparse
import os
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.optimize import brentq
from scipy.spatial import cKDTree

M = 1845.0
G_ACC = 9.8
MU = 2.45
REST = np.array([548.894, 548.811, 413.689, 413.606])
MIN_F = 0.230800003
SLOPE = (3.0 - MIN_F) / 3.0
A_TIRE = MU * G_ACC * (MIN_F * REST.sum() + SLOPE * M) / M
DRAG = 0.23625
R = 0.37
BRAKE_T = 12000.0  # sum of per-wheel brake torque, Nm: 1500+1500+4500+4500
GEAR = 8.0
K_CLUTCH = 10.0
C_WHEEL = 0.25
C_ENGINE = 0.15
I_ENGINE = 1.0
T_PEAK = 500.0
OMEGA_MAX = 1570.7964
OMEGA_KNEE = 0.126051 * OMEGA_MAX
V_MIN = 0.5
DT = 0.05
LAUNCH_PROBE_DISTANCE = 5.0
LAUNCH_STEERING_RAMP = 0.25
LAUNCH_FINE_DISTANCE = 8.0


def track(corridor):
    c = np.load(corridor)
    return c["p"], c["t"], c["n"], c["kappa"], float(c["length"]), c["left"], c["right"]


def finish_s(p, waypoints, back):
    way = np.load(waypoints)["locations"].astype(np.float64)[:, :2] * [1, -1]
    return cKDTree(p).query(way[len(way) - back])[1] * 1.0


def grid(total, fine, h_fine, h):
    head = np.arange(0, min(fine, total), h_fine)
    tail = np.arange(head[-1] + h_fine, total, h) if total > fine else np.array([])
    s = np.r_[head, tail, total]
    return np.unique(s)


def at(s, s0, length, values):
    q = np.mod(s0 + s, length)
    x = np.r_[np.arange(len(values)), len(values)] * (length / len(values))
    return np.interp(q, x, np.r_[values, values[:1]])


def station(xy, p, t, length):
    spacing = length / len(p)
    centre = np.argmin(np.linalg.norm(p - xy, axis=1)) * spacing

    def longitudinal(s):
        point, tangent = (np.array([at(s, 0, length, v) for v in a.T]) for a in (p, t))
        return (xy - point) @ tangent

    return brentq(longitudinal, centre - spacing, centre + spacing) % length


def race_geometry(p, t, n, length, waypoints, handoff):
    spawn_path = Path(__file__).resolve().parents[2] / "RoarSim/data/spawn_0.bin"
    spawn = np.fromfile(spawn_path, dtype="<f4").astype(float)
    xyz = spawn[4:7] / 100
    s0 = station(handoff[:2], p, t, length)
    point, tangent, normal = (np.array([at(0, s0, length, v) for v in a.T]) for a in (p, t, n))
    offset = (handoff[:2] - point) @ normal / (normal @ normal)
    direction = np.arctan2(handoff[7], handoff[6])
    heading = (direction - np.arctan2(tangent[1], tangent[0]) + np.pi) % (2 * np.pi) - np.pi
    way = np.load(waypoints)["locations"].astype(float) * [1, -1, 1]
    closest = np.argmin(np.linalg.norm(way - xyz, axis=1))
    finish = (closest + 1 - 5) % len(way)
    sf = station(way[finish, :2], p, t, length)
    return s0, offset, heading, 2 * length + (sf - s0) % length


def seed(states, p, t, n, length, s0, s):
    xy, vel = states[:, :2], states[:, 6:8]
    j = cKDTree(p).query(xy)[1]
    raw = j * (length / len(p))
    lap = np.cumsum(np.r_[0, np.diff(raw) < -length / 2])
    along = raw + lap * length - s0
    along -= np.round(along[0] / length) * length
    along = np.maximum.accumulate(along)
    off = ((xy - p[j]) * n[j]).sum(1)
    speed = np.maximum(np.linalg.norm(vel, axis=1), V_MIN)
    head = np.arctan2(vel[:, 1], vel[:, 0]) - np.arctan2(t[j, 1], t[j, 0])
    head = np.where(speed > 1.0, np.angle(np.exp(1j * head)), 0.0)
    omega = states[:, 20]
    return [np.interp(s, along, x) for x in (off, head, speed, omega)]


def centre_seed(k_, l_, r_, N):
    v = np.minimum(70.0, np.sqrt(A_TIRE / np.maximum(np.abs(k_), 1e-6)))
    v = np.convolve(np.r_[np.full(50, v[0]), v, np.full(50, v[-1])], np.ones(101) / 101, "valid")
    return [0.5 * (l_ + r_), np.zeros(N), np.maximum(v, V_MIN), np.clip(GEAR * v / R + 30, 0, OMEGA_MAX)]


def launch_speed_bounds(stations, probes, p, t, length, s0):
    probe_stations = np.array([
        [(station(xy, p, t, length) - s0 + length / 2) % length - length / 2 for xy in run[:, :2]]
        for run in probes
    ])
    if not (np.diff(probe_stations, axis=1) > 0).all():
        raise ValueError("expected forward-moving launch probes")
    nodes = np.searchsorted(stations, probe_stations[:, -1].min(), side="right")
    probe_speeds = np.linalg.norm(probes[:, :, 6:8], axis=2)
    speeds = np.array([np.interp(stations[:nodes], dist, speed) for dist, speed in zip(probe_stations, probe_speeds)])
    first_accel = (probe_speeds[:, 1] - probe_speeds[:, 0]) / DT
    slowest, fastest = speeds.min(axis=0), speeds.max(axis=0)
    room = fastest - slowest
    return slowest + room * 0.2, fastest - room * 0.1, first_accel.min(), first_accel.max()


def solve(corridor, waypoints, telemetry, out, h=2.0, start="tele", envelope="data/bound/envelope.npz",
          launch="data/bound/launch_roarsim.npz", warm_start=None, response_limits=None):
    p, t, n, kappa, length, left, right = track(corridor)
    states = np.load(telemetry)["states"]
    with np.load(launch) as capture:
        launch_states, launch_actions = (capture[key] for key in ("states", "actions"))
        launch_curvature = float(capture["max_curvature"])
        probes = capture["forward_probes"].astype(float)
        jerk_lo, jerk_hi = capture["launch_jerk"]
        full_drive = capture["full_drive_probe"].astype(float)
        straight_drive = capture["straight_drive_probe"].astype(float)
    launch_ticks = len(launch_actions)
    if (launch_ticks < 2 or launch_actions.shape != (launch_ticks, 5)
            or launch_states.shape != (launch_ticks + 1, 21)
            or not np.isfinite(launch_states).all() or not np.isfinite(launch_actions).all()
            or not np.isfinite(launch_curvature) or launch_curvature <= 0
            or not np.isfinite([jerk_lo, jerk_hi]).all() or not jerk_lo < 0 < jerk_hi
            or not np.array_equal(launch_states[:3], states[:3])
            or tuple(launch_states[:3, 12]) != (0, -1, 1) or launch_states[-1, 12] != 1):
        raise ValueError("expected a measured forward-gear handoff matching the verified race launch")
    handoff = launch_states[-1]
    launch_speed = np.linalg.norm(handoff[6:8].astype(float))
    if not V_MIN <= launch_speed <= 80:
        raise ValueError("launch handoff speed is outside the spatial model bounds")
    s0, off0, head0, total = race_geometry(p, t, n, length, waypoints, handoff)
    s = grid(total, 60.0, 0.1, h)
    straight_distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(straight_drive[:, :2], axis=0), axis=1))]
    fine_end = np.ceil(straight_distance[-1])
    s = np.r_[np.arange(0, LAUNCH_FINE_DISTANCE, 0.05), s[(s >= LAUNCH_FINE_DISTANCE) & (s < 60.)],
              np.arange(60., fine_end, .5), s[s >= fine_end]]
    ds = np.diff(s)
    k_, l_, r_ = (at(s, s0, length, v) for v in (kappa, left, right))
    N = len(s)
    print(f"A_tire {A_TIRE:.4f} total {total:.2f} m nodes {N}", flush=True)

    env = np.load(envelope)
    table = ca.interpolant("phi", "bspline", [env["fn"], env["d"]], env["phi"].ravel(order="F"))
    lo_d, hi_d = float(env["d"][0]), float(env["d"][-1])

    def phi(an, tau, v):
        fn = ca.fmin(ca.sqrt(an ** 2 + 1e-8) / A_TIRE, 1.0)
        d = ca.fmax(lo_d, ca.fmin(hi_d, (GEAR * tau - 4 * C_WHEEL * v / R) / R / (M * A_TIRE)))
        return table.map(N)(ca.vertcat(fn, d))

    X = ca.MX.sym("x", 4, N)
    U = ca.MX.sym("u", 4, N)
    nn, xi, v, om = X[0, :], X[1, :], X[2, :], X[3, :]
    at_, an, tau, te = U[0, :], U[1, :], U[2, :], U[3, :]
    kap = ca.DM(k_).T
    sdot = v * ca.cos(xi) / (1 - nn * kap)
    f = ca.vertcat(
        (1 - nn * kap) * ca.tan(xi),
        an / (v * sdot) - kap,
        (at_ - DRAG * v ** 2 / M) / sdot,
        (te - C_ENGINE * om - tau) / I_ENGINE / sdot,
    )
    integrate = lambda a: (a[:, :-1] + a[:, 1:]) / 2
    D = ca.DM(ds).T
    defect = X[:, 1:] - X[:, :-1] - integrate(f) * ca.repmat(D, 4, 1)
    dT = integrate(1 / sdot) * D
    g = [
        defect[0, :], defect[1, :], defect[2, :],
        defect[3, :] / 100,
        (at_ ** 2 + an ** 2) / A_TIRE ** 2 - 1,
        (M * at_ * R - (GEAR * tau - 4 * C_WHEEL * v / R)) / (M * A_TIRE * R),
        (tau - K_CLUTCH * (om - GEAR * v / R)) / T_PEAK,
        (te - T_PEAK * (0.8 + 0.2 * om / OMEGA_KNEE)) / T_PEAK,
        at_ / A_TIRE - phi(an, tau, v),
        (at_ + (BRAKE_T / R + DRAG * v ** 2) / M) / A_TIRE,
    ]
    lbg = [np.zeros(N - 1)] * 3 + [-np.inf * np.ones(N - 1)] + [-np.inf * np.ones(N)] * 5 + [np.zeros(N)]
    ubg = [np.zeros(N - 1)] * 3 + [np.zeros(N - 1)] + [np.zeros(N)] * 5 + [np.full(N, np.inf)]
    launch_nodes = np.searchsorted(s, LAUNCH_PROBE_DISTANCE, side="right")
    curvature_limit = ca.DM(launch_curvature * np.minimum(s[:launch_nodes] / LAUNCH_STEERING_RAMP, 1)).T
    lateral_limit = curvature_limit * v[:, :launch_nodes] ** 2
    g.extend([an[:, :launch_nodes] - lateral_limit, -an[:, :launch_nodes] - lateral_limit])
    lbg.extend([np.full(launch_nodes, -np.inf)] * 2)
    ubg.extend([np.zeros(launch_nodes)] * 2)
    longitudinal = at_ - DRAG * v ** 2 / M
    accel_change = longitudinal[:, 1:] - longitudinal[:, :-1]
    g.extend([accel_change - jerk_hi * dT, jerk_lo * dT - accel_change])
    lbg.extend([np.full(N - 1, -np.inf)] * 2)
    ubg.extend([np.zeros(N - 1)] * 2)
    straight_nodes = np.searchsorted(s, straight_distance[-1], side="right")
    straight_accel = np.diff(np.linalg.norm(straight_drive[:, 6:8], axis=1)) / DT
    straight_cap = np.interp(s[:straight_nodes], (straight_distance[:-1] + straight_distance[1:]) / 2, straight_accel)
    g.append(longitudinal[:, :straight_nodes] - ca.DM(straight_cap).T)
    lbg.append(np.full(straight_nodes, -np.inf))
    ubg.append(np.zeros(straight_nodes))
    top_speed = 80.
    if response_limits:
        with np.load(response_limits) as data:
            speed_knots, drive_cap, brake_direction, brake_cap = (
                data[key] for key in ("speed_knots", "drive_cap", "brake_direction", "brake_cap"))
            top_speed = float(data["top_speed"])
        if (speed_knots.ndim != 1 or drive_cap.shape != speed_knots.shape or len(speed_knots) < 2
                or not (np.diff(speed_knots) > 0).all()
                or brake_direction.ndim != 2 or brake_direction.shape != (len(brake_cap), 2)
                or brake_cap.ndim != 1 or not all(np.isfinite(a).all() for a in
                    (speed_knots, drive_cap, brake_direction, brake_cap))
                or not V_MIN < top_speed <= speed_knots[-1]):
            raise ValueError("invalid measured response limits")
        power_cap = ca.interpolant("drive_cap", "linear", [speed_knots], drive_cap)
        g.append(longitudinal - power_cap.map(N)(v))
        for (forward, side), limit in zip(brake_direction, brake_cap):
            g.extend([-forward * longitudinal + side * an - limit,
                      -forward * longitudinal - side * an - limit])
        added = 1 + 2 * len(brake_cap)
        lbg.extend([np.full(N, -np.inf)] * added)
        ubg.extend([np.zeros(N)] * added)
    nlp = {"x": ca.vertcat(ca.vec(X), ca.vec(U)), "f": ca.sum2(dT), "g": ca.horzcat(*g).T}

    big = 1e9
    lbx = np.zeros((4, N)), np.zeros((4, N))
    ubx = np.zeros((4, N)), np.zeros((4, N))
    lbx[0][:] = np.array([r_, -np.full(N, 1.2), np.full(N, V_MIN), np.zeros(N)])
    ubx[0][:] = np.array([l_, np.full(N, 1.2), np.full(N, top_speed), np.full(N, OMEGA_MAX)])
    lbx[1][:] = np.array([-np.full(N, A_TIRE), -np.full(N, A_TIRE), -np.full(N, big), -np.full(N, big)])
    ubx[1][:] = np.array([np.full(N, A_TIRE), np.full(N, A_TIRE), np.full(N, big), np.full(N, T_PEAK)])
    v_lo, v_hi, a_lo, a_hi = launch_speed_bounds(s, probes, p, t, length, s0)
    lbx[0][2, :len(v_lo)] = v_lo
    ubx[0][2, :len(v_hi)] = v_hi
    lbx[1][0, 0] = a_lo + DRAG * launch_speed ** 2 / M
    ubx[1][0, 0] = a_hi + DRAG * launch_speed ** 2 / M
    drive_position = full_drive[:, :2]
    drive_distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(drive_position, axis=0), axis=1))]
    drive_accel = np.diff(np.linalg.norm(full_drive[:, 6:8], axis=1)) / DT
    if (not np.array_equal(full_drive[0], handoff) or not np.isfinite(drive_accel).all()
            or not (np.diff(drive_distance) > 0).all()):
        raise ValueError("expected a measured forward full-throttle continuation")
    drive_nodes = np.searchsorted(s, drive_distance[-1], side="right")
    drive_cap = np.interp(s[:drive_nodes], (drive_distance[:-1] + drive_distance[1:]) / 2, drive_accel)
    ubx[1][0, :drive_nodes] = drive_cap + DRAG * np.linalg.norm(full_drive[:, 6:8], axis=1).max() ** 2 / M
    ubx[1][0, 0] = min(ubx[1][0, 0], a_hi + DRAG * launch_speed ** 2 / M)
    lbx[0][:, 0] = ubx[0][:, 0] = [off0, head0, launch_speed, handoff[20]]

    sn, sx, sv, so = seed(states, p, t, n, length, s0, s) if start == "tele" else centre_seed(k_, l_, r_, N)
    x0 = np.array([np.clip(sn, r_ + 0.01, l_ - 0.01), np.clip(sx, -1.1, 1.1), np.maximum(sv, V_MIN), np.clip(so, 0, OMEGA_MAX)])
    x0[:, 0] = lbx[0][:, 0]
    u0 = np.zeros((4, N))
    u0[3] = T_PEAK
    u0[2] = np.minimum(K_CLUTCH * (x0[3] - GEAR * x0[2] / R), 300)
    if warm_start:
        with np.load(warm_start) as previous:
            old_s = previous["s"]
            if float(previous["s0"]) != s0 or old_s[-1] != s[-1]:
                raise ValueError("warm-start endpoints do not match this race")
            x0, u0 = (np.array([np.interp(s, old_s, row) for row in previous[key]]) for key in ("x", "u"))
    x0, u0 = (np.clip(values, lo, hi) for values, lo, hi in zip((x0, u0), lbx, ubx))
    flat = lambda a, b: np.r_[a.T.ravel(), b.T.ravel()]
    solver = ca.nlpsol("s", "ipopt", nlp, {"ipopt": {"max_iter": int(os.environ.get("MAX_ITER", 3000)), "tol": 1e-8, "linear_solver": "mumps", "mumps_mem_percent": 4000, "print_frequency_iter": 1, "output_file": out + ".ipopt", "file_print_level": 5}, "print_time": True})
    res = solver(x0=flat(x0, u0), lbx=flat(*lbx), ubx=flat(*ubx), lbg=np.concatenate(lbg), ubg=np.concatenate(ubg))
    z = np.array(res["x"]).ravel()
    xs = z[: 4 * N].reshape(N, 4).T
    us = z[4 * N:].reshape(N, 4).T
    elapsed = ca.Function("elapsed", [X], [dT])(xs).full().ravel()
    time = launch_ticks * DT + np.r_[0, np.cumsum(elapsed)]
    laps = np.interp(total - length * np.arange(2, -1, -1), s, time).tolist()
    print(f"status {solver.stats()['return_status']} time {time[-1]:.4f} s  ticks {np.ceil(time[-1] / DT - 1e-9):.0f}  lap marks {laps}", flush=True)
    np.savez(out, s=s, x=xs, u=us, time=time, s0=s0, length=length,
             launch_states=launch_states, launch_actions=launch_actions)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("corridor", "waypoints", "telemetry", "out"):
        parser.add_argument(name)
    parser.add_argument("h", type=float)
    parser.add_argument("start", choices=("tele", "centre"))
    parser.add_argument("--warm-start")
    parser.add_argument("--response-limits")
    solve(**vars(parser.parse_args()))
