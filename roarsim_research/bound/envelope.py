import sys

import numpy as np
from scipy.spatial import ConvexHull

MU = 2.45
G = 9.8
MIN_F = 0.230800003
LAT_X, LAT_Y = 3.0, 20.0
LONG_PER_G = 3000.0


def smooth(k):
    return np.minimum(1.0, k - (k * 0.33333) * k + (k * k) * (k * 0.037037))


def tire(filt, rest, t, s):
    cap = MU * filt * rest * G
    lat_stiff = rest * G * LAT_Y * smooth(filt * 3.0 / LAT_X)
    long_stiff = LONG_PER_G * G
    k = np.hypot(lat_stiff * t, long_stiff * s) / cap
    ratio = lat_stiff / long_stiff
    nu = np.where(k <= 2 * np.pi, 0.5 * (1 + ratio - (1 - ratio) * np.cos(k * 0.5)), 1.0)
    norm = np.maximum(np.hypot(s, nu * t), 1e-12)
    f = smooth(k) / norm
    return f * s, f * nu * t


def points(rest):
    filt = np.linspace(MIN_F, 3.0, 24)[:, None, None]
    t = np.tan(np.radians(np.linspace(0, 80, 321)))[None, :, None]
    s = np.r_[np.linspace(-1, 0, 101), np.geomspace(1e-3, 1, 300)][None, None, :]
    fl, fy = tire(filt, rest, t, s)
    a = np.arctan(t)
    ft = fl * np.cos(a) - fy * np.sin(a)
    fn = fl * np.sin(a) + fy * np.cos(a)
    q = np.stack(np.broadcast_arrays(fn, fl, ft), -1).reshape(-1, 3)
    return q[np.isfinite(q).all(1)]


def frontier(q, bins=200):
    key = np.floor(q[:, 0] * bins).astype(int) * 100000 + np.floor((q[:, 1] + 1.5) * bins).astype(int)
    order = np.lexsort((-q[:, 2], key))
    first = np.r_[True, key[order][1:] != key[order][:-1]]
    return q[order[first]]


def envelope(fn_grid, d_grid):
    q = np.vstack([points(r) for r in (548.894, 413.606)])
    q = frontier(q)
    mirror = q * [-1, 1, 1]
    spill = np.c_[q[:, 0], np.full(len(q), 1.5), q[:, 2]]
    base = np.vstack([q, mirror, spill, spill * [-1, 1, 1]])
    floor = np.c_[base[:, :2], np.full(len(base), -2.0)]
    hull = ConvexHull(np.vstack([base, floor]))
    e = hull.equations
    up = e[e[:, 2] > 1e-9]
    X, D = np.meshgrid(fn_grid, d_grid, indexing="ij")
    phi = np.min(-(up[:, 0] * X[..., None] + up[:, 1] * D[..., None] + up[:, 3]) / up[:, 2], axis=-1)
    return phi


def main(out):
    fn_grid = np.linspace(0, 1, 101)
    d_grid = np.linspace(-0.2, 1.0, 121)
    phi = envelope(fn_grid, d_grid)
    for fn in (0.0, 0.5, 0.8, 0.9, 0.95, 1.0):
        i = int(round(fn * 100))
        print(f"fn {fn:4.2f}  phi(d=0) {np.interp(0, d_grid, phi[i]):+.4f}  phi(d=0.115) {np.interp(0.115, d_grid, phi[i]):+.4f}  phi(d=0.3) {np.interp(0.3, d_grid, phi[i]):+.4f}  circle {np.sqrt(max(0, 1 - fn * fn)):.4f}")
    np.savez(out, fn=fn_grid, d=d_grid, phi=phi)


if __name__ == "__main__":
    main(sys.argv[1])
