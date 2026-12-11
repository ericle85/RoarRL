import sys

import numpy as np
from scipy.interpolate import splev, splprep
from scipy.spatial import ConvexHull, cKDTree

COM = np.array([float.fromhex(h) for h in ("0x1.0ce208p+5", "-0x1.a120c4p-8", "0x1.49a75p+5")]) / 100
REACH = 12.0
DZ = 0.02
DXY = 0.04
CELL = 0.02
NEIGHBOURS = 8


def log(*a):
    print(*a, flush=True)


def load(path):
    t = np.fromfile(path, dtype="<f4").reshape(-1, 10)
    return t[t[:, 0] == 70, 1:].reshape(-1, 3, 3).astype(np.float64) / 100, t[t[:, 0] == 11, 1:4].astype(np.float64) / 100


def slice_radius(hull_points):
    e = ConvexHull(hull_points).equations
    h = np.hypot(e[:, 0], e[:, 1])
    m = h > 1e-9
    return np.vectorize(lambda z: max(0.0, np.min(-(e[m, 0] * COM[0] + e[m, 1] * COM[1] + e[m, 2] * z + e[m, 3]) / h[m])))


def level_segments(tris, z):
    a, b = tris, np.roll(tris, -1, axis=1)
    za, zb = a[..., 2], b[..., 2]
    cross = (za - z) * (zb - z) < 0
    w = np.where(cross, (z - za) / np.where(cross, zb - za, 1), 0)
    p = a[..., :2] + w[..., None] * (b[..., :2] - a[..., :2])
    keep = cross.sum(1) == 2
    idx = np.argsort(~cross[keep], axis=1, kind="stable")[:, :2]
    q = np.take_along_axis(p[keep], idx[..., None], axis=1)
    return q[:, 0], q[:, 1]


def flat_edges(tris, lo, hi):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    flat = np.abs(n[:, 2]) > 0.9 * np.linalg.norm(n, axis=1)
    z = tris[:, :, 2].mean(1)
    f = tris[flat & (z >= lo) & (z <= hi)]
    return f[:, :, :2].reshape(-1, 2), np.roll(f, -1, axis=1)[:, :, :2].reshape(-1, 2), np.repeat(f[:, :, 2].mean(1), 3)


def sample(a, b, z):
    k = np.maximum(1, np.ceil(np.linalg.norm(b - a, axis=1) / DXY)).astype(int)
    seg = np.repeat(np.arange(len(a)), k + 1)
    u = np.arange(len(seg)) - np.repeat(np.cumsum(k + 1) - (k + 1), k + 1)
    w = (u / np.repeat(k, k + 1))[:, None]
    return a[seg] + w * (b[seg] - a[seg]), z[seg]


def obstacle_points(tris, hull):
    lo, hi = hull[:, 2].min(), hull[:, 2].max()
    radius = slice_radius(hull)
    zl, zh = tris[:, :, 2].min(1), tris[:, :, 2].max(1)
    tris = tris[(zh >= lo) & (zl <= hi)]
    pts, rs = [], []
    for z in np.arange(lo + 1e-4, hi, DZ):
        a, b = level_segments(tris, z)
        p, _ = sample(a, b, np.full(len(a), z))
        pts.append(p)
        rs.append(np.full(len(p), float(radius(z))))
    a, b, zf = flat_edges(tris, lo, hi)
    p, zz = sample(a, b, zf)
    pts.append(p)
    rs.append(radius(zz))
    p, r = np.vstack(pts), np.concatenate(rs)
    keep = r > 0
    p, r = p[keep], r[keep]
    key = np.floor(p / CELL).astype(np.int64)
    key = key[:, 0] * 10_000_000 + key[:, 1]
    order = np.lexsort((-r, key))
    first = np.r_[True, key[order][1:] != key[order][:-1]]
    sel = order[first]
    centre = (np.floor(p[sel] / CELL) + 0.5) * CELL
    return centre, r[sel] - CELL * np.sqrt(0.5)


def reference(waypoints, spacing):
    tck, _ = splprep(waypoints.T, s=len(waypoints) * 0.05, per=1)
    dense = np.array(splev(np.linspace(0, 1, 400000, endpoint=False), tck)).T
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.vstack([dense, dense[:1]]), axis=0), axis=1))]
    length = arc[-1]
    u = np.interp(np.arange(0, length - spacing / 2, spacing), arc, np.linspace(0, 1, len(arc)))
    p, d, dd = (np.array(splev(u, tck, der=k)).T for k in (0, 1, 2))
    kappa = (d[:, 0] * dd[:, 1] - d[:, 1] * dd[:, 0]) / np.linalg.norm(d, axis=1) ** 3
    t = d / np.linalg.norm(d, axis=1, keepdims=True)
    return p, t, np.c_[-t[:, 1], t[:, 0]], kappa, length


def intervals(c, t, n, pts, r):
    m = len(c)
    near = cKDTree(c).query(pts)[1]
    js, los, his = [], [], []
    for k in range(-NEIGHBOURS, NEIGHBOURS + 1):
        j = (near + k) % m
        d = pts - c[j]
        tt, nn = (d * t[j]).sum(1), (d * n[j]).sum(1)
        ok = (np.abs(tt) < r) & (np.abs(nn) < REACH + r)
        h = np.sqrt(r[ok] ** 2 - tt[ok] ** 2)
        js.append(j[ok]), los.append(nn[ok] - h), his.append(nn[ok] + h)
    return np.concatenate(js), np.concatenate(los), np.concatenate(his)


def free(m, j, lo, hi, n0):
    left = np.full(m, REACH)
    right = np.full(m, -REACH)
    blocked = np.zeros(m, bool)
    a = n0[j]
    above, below = lo >= a, hi <= a
    np.minimum.at(left, j[above], lo[above])
    np.maximum.at(right, j[below], hi[below])
    np.logical_or.at(blocked, j[~above & ~below], True)
    return right, left, blocked


def main(tris_path, waypoints_path, telemetry_path, out_path, spacing=1.0):
    tris, hull = load(tris_path)
    way = np.load(waypoints_path)["locations"].astype(np.float64) * [1, -1, 1]
    c, t, n, kappa, length = reference(way[:, :2], spacing)
    log(f"reference length {length:.3f} stations {len(c)} min radius {1 / np.abs(kappa).max():.2f}")
    tris = tris[cKDTree(c).query(tris.mean(1)[:, :2])[0] < REACH + 8]
    pts, r = obstacle_points(tris, hull)
    log(f"obstacle points {len(pts)} radius q {np.quantile(r, [0, .05, .5, 1])}")
    pts, r = pts[cKDTree(c).query(pts)[0] < REACH + 2], r[cKDTree(c).query(pts)[0] < REACH + 2]
    xy = np.load(telemetry_path)["states"][:, :2]
    k = cKDTree(xy).query(c)[1]
    n0 = ((xy[k] - c) * n).sum(1)
    j, lo, hi = intervals(c, t, n, pts, r)
    log(f"intervals {len(j)}")
    right, left, blocked = free(len(c), j, lo, hi, n0)
    s = cKDTree(c).query(xy)[1]
    off = ((xy - c[s]) * n[s]).sum(1)
    margin = np.minimum(off - right[s], left[s] - off)
    log(f"stations blocked at telemetry offset {blocked.sum()}")
    log(f"telemetry margin min {margin.min():.3f} q01 {np.quantile(margin, .01):.3f} frames below 0: {(margin < 0).sum()}")
    log(f"width q {np.quantile(left - right, [0, .01, .5, 1])} saturated {((left >= REACH) | (right <= -REACH)).sum()}")
    np.savez(out_path, p=c, t=t, n=n, kappa=kappa, length=length, left=left, right=right, spacing=spacing, blocked=blocked)


if __name__ == "__main__":
    main(*sys.argv[1:5])
