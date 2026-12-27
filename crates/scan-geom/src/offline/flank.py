import numpy as np
from scipy import ndimage as ndi
from scipy.optimize import least_squares

from volume import area, solve


def fit_arc(p, n):
    if (
        len(p) < 60
        or np.ptp(p[:, 2]) < 3
        or np.linalg.eigvalsh(np.cov(n[:, :2].T))[0] < 0.02
    ):
        return None
    a = np.stack([2 * p[:, 0], 2 * p[:, 1], np.ones(len(p))], axis=1)
    b = (p[:, :2] ** 2).sum(1)
    x, y, r = np.linalg.lstsq(a, b, rcond=None)[0]
    r = np.sqrt(max(0.0, r + x * x + y * y))
    e = least_squares(
        lambda m: np.linalg.norm(p[:, :2] - m[:2], axis=1) - m[2] - m[3] * p[:, 2],
        [x, y, r, 0.0],
        loss="soft_l1",
        f_scale=0.075,
    )
    if np.percentile(abs(e.fun), 75) > 0.22 or abs(e.x[3]) > 0.1 or e.x[2] < 1:
        return None
    return e.x


def samples(v, f, floor, weight=1.0, arc=True):
    tri = v[f]
    p = tri.mean(1)
    N = area(tri) * weight
    sel = p[:, 2] >= floor
    p = p[sel]
    N = N[sel]
    n = N / np.linalg.norm(N, axis=1)[:, None]
    if not arc:
        return p, N, None
    # Region selected on the observed end of this part. No fixed radius or angle.
    end = p[:, 0].max()
    roi = (p[:, 0] > end - 25.5) & (n[:, 0] > 0.25) & (abs(n[:, 2]) < 0.25)
    m = fit_arc(p[roi], n[roi])
    if m is None:
        return p, N, None
    xy = m[:2]
    r, k = m[2:]
    t = p[roi]
    t = t[abs(np.linalg.norm(t[:, :2] - xy, axis=1) - r - k * t[:, 2]) < 0.25]
    theta = np.arctan2(t[:, 1] - xy[1], t[:, 0] - xy[0])
    lo, hi = np.percentile(theta, [0.3, 99.7])
    top = np.percentile(t[:, 2], 99.7)
    h = 0.22
    u, z = np.meshgrid(np.arange(lo, hi, h / r), np.arange(floor + h / 2, top, h))
    z = z.ravel()
    d = np.c_[np.cos(u.ravel()), np.sin(u.ravel())]
    a = np.c_[xy + d * (r + k * z[:, None]), z]
    b = np.c_[d, -k * np.ones(len(a))] * h * h
    # Restore the missing area fraction by comparing observed and expected flux per surface bin.
    size = 0.3
    ts = np.c_[theta * r, t[:, 2]]
    s = np.c_[u.ravel() * r, z]
    base = np.minimum(s.min(0), ts.min(0)) - 0.5
    shape = np.ceil((np.maximum(s.max(0), ts.max(0)) - base + 0.5) / size).astype(int)
    hist = np.zeros(shape)
    real = p[roi]
    q = abs(np.linalg.norm(real[:, :2] - xy, axis=1) - r - k * real[:, 2]) < 0.25
    np.add.at(
        hist,
        tuple(((ts - base) / size).astype(int).T),
        np.linalg.norm(N[roi][q], axis=1) / size**2,
    )
    density = ndi.gaussian_filter(hist, 0.65 / size)
    aweight = np.clip(
        1 - ndi.map_coordinates(density, ((s - base) / size - 0.5).T, order=1), 0, 1
    )
    valid = aweight > 0.04
    return np.vstack([p, a[valid]]), np.vstack([N, b[valid] * aweight[valid, None]]), m


def screen(a, o, h, P, N, scale=1.6, strength=0.92):
    # Estimate local offsets of the 0.5 isosurface from observed area; bounded extrapolation.
    p = (P - o) / h
    res = np.clip(
        0.5 - ndi.map_coordinates(a, p.T, order=1, mode="nearest"), -0.38, 0.38
    )
    w = np.linalg.norm(N, axis=1)
    step = max(1, round(0.75 / h))
    shape = np.ceil(np.array(a.shape) / step).astype(int) + 1
    weight = np.zeros(shape, np.float32)
    b = np.zeros_like(weight)
    ix = tuple(np.rint(p / step).astype(int).T)
    np.add.at(weight, ix, w)
    np.add.at(b, ix, w * res)
    sigma = scale / (step * h)
    filt = lambda x: ndi.gaussian_filter(x, sigma)
    t = filt(weight)
    offset = filt(b) / np.maximum(0.012, t)
    return a + strength * ndi.affine_transform(
        offset, np.eye(3) / step, output_shape=a.shape, order=1
    )


def reconstruct(
    v, f, h=0.4, floor=-12.75, weight=1.0, arc=True, adjust=True, bounds=None, blur=0.53
):
    p, n, m = samples(v, f, floor, weight, arc)
    if bounds is None:
        bounds = np.array([v.min(0) - 9, v.max(0) + 9])
    a, o = solve(p, n, h, floor, bounds, blur)
    if adjust:
        a = screen(a, o, h, p, n)
    return a, o, m
