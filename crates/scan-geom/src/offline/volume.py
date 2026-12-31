"""Conservative flux from oriented triangles, Neumann completion at the base plane."""

import igl
import numpy as np
from scipy import ndimage as ndi
from scipy.fft import dctn, idctn, next_fast_len


def area(t):
    return np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]) * 0.5


def flux(points, weights, shape, axis):
    p = points.copy()
    p[:, axis] -= 0.5
    lo = np.floor(p).astype(int)
    d = p - lo
    out = np.zeros(shape, np.float32)
    for i in np.ndindex(2, 2, 2):
        x = lo + i
        valid = x[:, 2] >= 0
        np.add.at(
            out,
            tuple(x[valid].T),
            (weights * np.prod(np.where(i, d, 1 - d), axis=1))[valid],
        )
    return out


def solve(P, N, h, floor, bounds=None, blur=0.53):
    if bounds is None:
        bounds = np.array([P.min(0) - 4, P.max(0) + 4])
    origin = bounds[0].copy()
    origin[2] = floor + h * 0.5
    shape = tuple(next_fast_len(int(np.ceil(s)) + 1) for s in (bounds[1] - origin) / h)
    b = np.zeros(shape, np.float32)
    p = (P - origin) / h
    lam = np.zeros_like(b)
    for axis, n in enumerate(shape):
        v = flux(p, N[:, axis] / h**2, shape, axis)
        v.swapaxes(axis, 0)[-1] = 0
        b += v - np.roll(v, 1, axis=axis)
        z = 4 * np.sin(np.arange(n) * np.pi / (2 * n)) ** 2
        lam.swapaxes(axis, 2)[:] += z
    lam[0, 0, 0] = 1
    u = dctn(b, norm="ortho", workers=4)
    u /= lam
    u[0, 0, 0] = 0
    a = idctn(u, norm="ortho", workers=4)
    a -= np.median(a[:, :, -1])
    return ndi.gaussian_filter(a, blur), origin


def field(v, f, h, floor, bounds=None, blur=0.53):
    t = v[f]
    p = t.mean(1)
    k = p[:, 2] >= floor
    return solve(p[k], area(t[k]), h, floor, bounds, blur)


def stats(v, f):
    import trimesh

    m = trimesh.Trimesh(v, f, process=False)
    _e, c = np.unique(m.edges_sorted, axis=0, return_counts=True)
    return {
        "vertices": len(v),
        "faces": len(f),
        "components": int(igl.facet_components(f)[0]),
        "open": int(sum(c == 1)),
        "multiple": int(sum(c > 2)),
        "bad_vertices": int(sum(~igl.is_vertex_manifold(f))),
        "euler": int(m.euler_number),
        "winding": m.is_winding_consistent,
        "volume": float(m.volume),
        "area": float(m.area),
        "tiny": int(sum(m.area_faces < 1.0e-10)),
    }


def extract(a, o, h, level=0.5, dominant=True):
    z = a.astype(float) - level
    if dominant:
        l, _n = ndi.label(z > 0)
        main = np.argmax(np.bincount(l.ravel())[1:]) + 1
        z[(l != main) & (z > 0)] = -1.0e-3
        inside = ndi.binary_fill_holes(z > 0)
        z[inside & (z <= 0)] = 0.1
    if max(z[[0, -1]].max(), z[:, [0, -1]].max(), z[:, :, -1].max()) >= 0:
        raise ValueError("field reaches grid boundary")
    z = np.where(z >= 0, np.maximum(0.004, z), np.minimum(-0.004, z))
    z = np.concatenate([-abs(z[:, :, :1]), z], axis=2)
    base = o - np.array([0.0, 0.0, h])
    grid = np.indices(z.shape, dtype=np.float64).reshape(3, -1).T
    grid *= h
    grid += base
    v, f, _ = igl.marching_cubes(z.ravel(), grid, *z.shape[::-1], 0.0)
    if np.sum(area(v[f]) * v[f[:, 0]]) < 0:
        f = f[:, ::-1].copy()
    return v, f
