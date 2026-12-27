import numpy as np
from scipy import ndimage as ndi


def channels(a, u, h, w, g):
    """Through-clear vertical core, supported by observed walls at several depths."""
    material = (a > 0.5).any(2)
    void = ndi.binary_fill_holes(material) & ~material
    labels, count = ndi.label(void)
    tri = w[g]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    q = tri.mean(1)
    side = abs(n[:, 2]) < 0.45 * np.linalg.norm(n, axis=1)
    q = q[side]
    n = n[side, :2]
    result = np.zeros_like(void)
    if not len(q) or not count:
        return result
    # Rasterize inward-facing walls, counting axial coverage rather than face count.
    ij = np.rint(
        (q[:, :2] - u[:2]) / h + 1.5 * n / np.linalg.norm(n, axis=1)[:, None]
    ).astype(int)
    ij = np.clip(ij, 0, np.array(void.shape) - 1)
    low = np.full(void.shape, np.inf)
    high = np.full(void.shape, -np.inf)
    np.minimum.at(low, tuple(ij.T), q[:, 2])
    np.maximum.at(high, tuple(ij.T), q[:, 2])
    ranges = ndi.maximum_filter(high, 5) - ndi.minimum_filter(low, 5)
    rim = void & ndi.binary_dilation(material)
    depth = min(2.0, np.ptp(w[:, 2]) * 0.35)
    full = np.bincount(labels[rim], minlength=count + 1)
    votes = np.bincount(labels[rim & (ranges >= depth)], minlength=count + 1)
    ok = (votes >= 0.72 * full) & (full >= 8)
    ok[0] = False
    return ok[labels]


def base(a, u, h, thickness, w, g, preserve, extra=0.0):
    if not thickness:
        return a
    foot = a[:, :, 0] > 0.5
    outline = ndi.binary_fill_holes(foot)
    inside = outline & ~foot
    if not inside.any():
        raise ValueError("Kein geschlossener Innenrand in der Bodenebene")
    clear = channels(a, u, h, w, g) if preserve else np.zeros_like(inside)
    b = a.copy()
    z = (np.arange(a.shape[2]) + 0.5) * h
    # Exact level crossing in the free slab; blend only where the scan meets it.
    plate = 0.5 + np.clip((thickness - z) / h, -0.5, 0.5)
    mask = inside & ~clear
    b[mask] = np.maximum(b[mask], plate)
    interior = ndi.distance_transform_edt(inside) * h
    radius = max(3 * h, min(6.0, interior.max() * 0.30))
    core = (interior > radius) & (
        a[:, :, z > z[(a > 0.5).any((0, 1))].max() * 0.7] > 0.5
    ).any(2)
    if core.any():
        blend = (ndi.distance_transform_edt(~core) * h <= radius + extra) & ~clear
        b[blend] = np.maximum.accumulate(b[blend][:, ::-1], axis=1)[:, ::-1]
    if clear.any() and (b[clear] > 0.5).any():
        raise ValueError("Geschützter Durchgang verdeckt")
    return b
