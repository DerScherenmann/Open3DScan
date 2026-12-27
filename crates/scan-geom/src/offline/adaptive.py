import numpy as np
from scipy.spatial import cKDTree


def vectors(t):
    return 0.5 * np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])


def bridge(p, flux, limit, h):
    """Follow distinct sheets in longitudinal sections; cubic Hermite if the slopes agree."""
    length = np.linalg.norm(flux, axis=1)
    n = flux / np.maximum(length[:, None], 1e-14)
    out = []
    normals = []
    step = max(0.4, h)
    for ax in [1, 2]:
        y = 3 - ax
        for sign in (-1, 1):
            keep = (n[:, ax] * sign > 0.73) & (abs(n[:, 0]) < 0.62)
            if keep.sum() < 6:
                continue
            v = p[keep]
            m = n[keep]
            weight = length[keep]
            bin_id = np.rint(v[:, y] / step).astype(int)
            order = np.lexsort((v[:, 0], bin_id))
            l = order[:-1]
            r = order[1:]
            dx = v[r, 0] - v[l, 0]
            sel = (
                (bin_id[l] == bin_id[r])
                & (dx > max(1.45, 2.7 * h))
                & (dx <= limit + 1.0)
            )
            if not sel.any():
                continue
            l, r = l[sel], r[sel]
            tree = cKDTree(v)
            ids = np.r_[l, r]
            d, idx = tree.query(v[ids], k=min(len(v), 36))
            wt = (
                weight[idx]
                * np.exp(-d * d / 0.85)
                * (np.sum(m[idx] * m[ids, None, :], axis=2) > 0.86)
            )
            normal = (m[idx] * wt[:, :, None]).sum(1)
            normal /= np.linalg.norm(normal, axis=1)[:, None]
            base = v[ids].copy()
            base[:, y] = bin_id[ids] * step
            base[:, ax] += (
                (v[idx] - base[:, None, :]) * normal[:, None, :] * wt[:, :, None]
            ).sum((1, 2)) / (wt.sum(1) * normal[:, ax])
            a, b = np.split(base, 2)
            na, nb = np.split(normal, 2)
            span = b[:, 0] - a[:, 0]
            slope = (b[:, ax] - a[:, ax]) / span
            sa = -na[:, 0] / na[:, ax]
            sb = -nb[:, 0] / nb[:, ax]
            valid = (
                (abs((sa + sb) * 0.5 - slope) < 0.17)
                & (abs(sa - sb) < 0.56)
                & (np.sum(na * nb, 1) > 0.80)
            )
            for i in np.flatnonzero(valid):
                k = int(np.ceil(span[i] / step))
                t = np.arange(1, k) / k
                q = a[i] + t[:, None] * (b[i] - a[i])
                q[:, ax] += (
                    span[i]
                    * t
                    * (1 - t)
                    * ((sa[i] - slope[i]) * (1 - t) - (sb[i] - slope[i]) * t)
                )
                norm = na[i] + t[:, None] * (nb[i] - na[i])
                norm *= step * span[i] / k / abs(norm[:, ax, None])
                out.append(q)
                normals.append(norm)
    if not out:
        return p[:0], flux[:0]
    q = np.vstack(out)
    m = np.vstack(normals)
    d = cKDTree(p).query(q)[0]
    keep = d > 0.47
    return q[keep], m[keep]
