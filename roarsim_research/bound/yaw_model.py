import sys

import numpy as np

M = 1845.0
IZ = float.fromhex("0x1.da7c1ep+24") * 1e-4
G = 9.8
MU = 2.45
MIN_F = 0.230800003
SLOPE = (3.0 - MIN_F) / 3.0
REST = np.array([548.894, 548.811, 413.689, 413.606])
SPRING = np.array([47732.7, 47725.2, 35530.4, 35522.9])
WX = np.array([1.28214, 1.28214, -1.72251, -1.72251])
WY = np.array([-0.709855, 0.709982, -0.709855, 0.709982])
ZA = -0.0439121
RADIUS = 0.37
MAX_STEER = 1.22173
TRACK = 1.41984
AXLE = 3.00464
DRAG = 0.23625
LAT_Y = 20.0
LONG_STIFF = 3000.0 * G
MIN_LAT_SPEED = 1.0
SLIP_PAD = 0.1


def smooth(k):
    return np.where(k < 3.0, k - (k * 0.33333) * k + (k * k) * (k * 0.037037), 1.0)


def tire_force(filt, rest, t, s):
    cap = MU * filt * rest * G
    lat_stiff = rest * G * LAT_Y * smooth(filt)
    k = np.hypot(lat_stiff * t, LONG_STIFF * s) / cap
    ratio = lat_stiff / LONG_STIFF
    nu = np.where(k <= 2 * np.pi, 0.5 * (1 + ratio - (1 - ratio) * np.cos(k * 0.5)), 1.0)
    f = smooth(k) * cap / np.maximum(np.hypot(s, nu * t), 1e-12)
    return f * s, -f * nu * t


def steer_table(v):
    return np.interp(np.abs(v) * 3.6, [0, 20, 60, 120], [1.0, 0.9, 0.8, 0.7])


def ackermann(steer):
    a = np.abs(steer) * MAX_STEER
    inner = a
    outer = np.arctan(AXLE * np.tan(a) / np.maximum(TRACK * np.tan(a) + AXLE, 1e-9))
    left = np.where(steer >= 0, outer, -inner)
    right = np.where(steer >= 0, inner, -outer)
    return left, right


def rate(current, target, rise, fall, dt):
    up = np.where(current < 0, fall, rise)
    down = np.where(current > 0, fall, rise)
    zero = np.where(current > 0, np.maximum(current - fall * dt, 0.0), np.minimum(current + fall * dt, 0.0))
    move = np.where(current < target, np.minimum(current + up * dt, target), np.maximum(current - down * dt, target))
    return np.where(target == 0, zero, move)


def interpolate(current, target, rise, fall):
    delta = target - current
    rising = ((delta > 0) == (current > 0)) | ((delta != 0) & (current == 0))
    m = 0.05 * (rise if rising else fall)
    return current + np.clip(delta, -m, m)


def steer_history(actions, states):
    raw, analog, out = 0.0, 0.0, []
    for a, s in zip(actions, states):
        raw = interpolate(raw, a[0], 2.5, 5.0)
        yaw = np.radians(s[4])
        fwd = s[6] * np.cos(yaw) + s[7] * np.sin(yaw)
        sub = []
        for _ in range(10):
            analog = float(rate(analog, raw * steer_table(fwd), 2.5, 5.0, 0.005))
            sub.append(analog)
        out.append(sub)
    return np.array(out)


def loads(fx, fy):
    a = np.vstack([np.ones(4), WY, WX, [1 / SPRING[0], -1 / SPRING[1], -1 / SPRING[2], 1 / SPRING[3]]])
    b = np.stack([np.full(len(fx), M * G), ZA * fy.sum(1), ZA * fx.sum(1), np.zeros(len(fx))], 1)
    return np.linalg.solve(a, b.T).T


def wheel_forces(vx, vy, r, steer, omega, n_load):
    left, right = ackermann(steer)
    delta = np.stack([left, right, 0 * left, 0 * left], 1)
    ux = vx[:, None] - r[:, None] * WY
    uy = vy[:, None] + r[:, None] * WX
    c, s_ = np.cos(delta), np.sin(delta)
    vl = c * ux + s_ * uy
    vt = -s_ * ux + c * uy
    t = vt / (np.abs(vl) + MIN_LAT_SPEED)
    ws = omega * RADIUS
    slip = (ws - vl) / (np.maximum(np.abs(vl), np.abs(ws)) + SLIP_PAD)
    filt = np.clip(MIN_F + SLOPE * n_load / (REST * G), MIN_F, 3.0)
    fl, ft = tire_force(filt, REST, t, slip)
    bx = c * fl - s_ * ft
    by = s_ * fl + c * ft
    return bx, by


def body(vx, vy, r, steer, omega):
    n = np.tile(REST * G * (M / REST.sum()), (len(vx), 1))
    for _ in range(20):
        bx, by = wheel_forces(vx, vy, r, steer, omega, n)
        n = loads(bx, by)
    mz = (WX * by - WY * bx).sum(1)
    return bx.sum(1), by.sum(1), mz, n


def main(telemetry, sign):
    d = np.load(telemetry)
    st, ac = d["states"], d["actions"]
    steer = float(sign) * steer_history(ac, st).mean(1)
    yaw = np.radians(st[:, 4])
    c, s = np.cos(yaw), np.sin(yaw)
    vx = c * st[:, 6] + s * st[:, 7]
    vy = -s * st[:, 6] + c * st[:, 7]
    r = st[:, 15]
    mid = lambda x: 0.5 * (x[1:] + x[:-1])
    fx, fy, mz, n = body(mid(vx), mid(vy), mid(r), steer, mid(st[:, 16:20]))
    dvw = np.diff(st[:, 6:8], axis=0) / 0.05
    cm, sm = np.cos(mid(yaw)), np.sin(mid(yaw))
    ax = cm * dvw[:, 0] + sm * dvw[:, 1]
    ay = -sm * dvw[:, 0] + cm * dvw[:, 1]
    sp = np.hypot(mid(vx), mid(vy))
    obs_x = M * ax + DRAG * sp * mid(vx)
    obs_y = M * ay + DRAG * sp * mid(vy)
    obs_mz = IZ * np.diff(r) / 0.05
    m = sp > 10
    for name, p, o in (("Fx", fx, obs_x), ("Fy", fy, obs_y), ("Mz", mz, obs_mz)):
        e = (p - o)[m]
        print(f"{name}: obs rms {np.sqrt(np.mean(o[m] ** 2)):9.1f}  resid rms {np.sqrt(np.mean(e ** 2)):9.1f}  resid mean {e.mean():8.1f}  corr {np.corrcoef(p[m], o[m])[0, 1]:.4f}")
    print("load n quantiles", np.quantile(n[m] / (REST * G), [0, .5, 1], axis=0).round(3))


if __name__ == "__main__":
    main(*sys.argv[1:3])
