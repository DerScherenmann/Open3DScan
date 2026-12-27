import igl
import numpy as np
from scipy import ndimage as ndi

from adaptive import bridge, vectors
from channels import base, channels
from fidelity import anchor, certified, simplify
from flank import samples, screen
from repair import patch_small
from volume import extract, solve


def rebuild(v, f, h, floor, bounds=None, weight=1.0, gap=9.0, preserve=False, end_arc=False):
    if bounds is None:
        bounds = np.array([v.min(0) - 9, v.max(0) + 9])
    dims = np.ceil((bounds[1] - bounds[0]) / h) + 1
    if np.prod(dims) > 24000000:
        raise ValueError("Raster zu groß. Gröbere Auflösung wählen.")
    p, n, _m = samples(v, f, floor, weight, arc=end_arc and not preserve)
    if not len(p):
        raise ValueError("Keine Flächen oberhalb der Bodenebene")
    added = 0
    if gap and weight <= 1.0:
        q, d = bridge(p, n, gap, h)
        added = len(q)
        if added:
            p = np.vstack([p, q])
            n = np.vstack([n, d])
    a, u = solve(p, n, h, floor, bounds)
    a = screen(a, u, h, p, n)
    return a, u, added


def finish(a, u, h, thickness, v, f, preserve, ratio, project=True):
    bottom = u[2] - 0.5 * h
    clear = channels(a, u, h, v, f) if preserve else np.zeros(a.shape[:2], bool)
    holes = ndi.label(clear)[1]
    b = base(a, u, h, thickness, v, f, preserve)
    # Only the slab transition may change on retry. Do not blanket-close features.
    for size in (1, 3, 5, 7):
        y = b.copy()
        if size > 1:
            if not thickness:
                raise ValueError("Kein eindeutiger Abschluss ohne Boden")
            stop = int(np.ceil(thickness / h)) + 6
            y[:, :, :stop] = ndi.grey_closing(b, size=(1, 1, size))[:, :, :stop]
        if clear.any() and (y[clear] > 0.5).any():
            continue
        labels, _ = ndi.label(y > 0.5)
        counts = np.bincount(labels.ravel())[1:]
        if not len(counts) or counts.sum() - counts.max() > max(
            16, counts.sum() * 0.001
        ):
            continue
        w, g = extract(y, u, h)
        if len(w) * 2 - len(g) == 4 - 4 * holes and igl.facet_components(g)[0] == 1:
            break
    else:
        raise ValueError(
            "Keine sichere Bodenverbindung: Durchgänge oder getrennte Körper. Raster und Stärke prüfen."
        )
    if len(w) * 2 - len(g) != 4 - 4 * holes:
        raise ValueError("Unerwartete Topologie")
    snap = lambda t: t.astype(np.float32).astype(float)
    w = snap(w)
    moved = 0
    if not certified(w, g):
        raise ValueError("Netz nicht geschlossen oder Selbstschnitt")
    if project:
        candidate = snap(anchor(w, g, v, f, min(0.14, h * 0.35), bottom + thickness))
        if certified(candidate, g):
            moved = int((candidate != w).any(1).sum())
            w = candidate
    before = len(g)
    w, g = simplify(w, g, ratio, 0.10)
    return (
        w,
        g,
        {
            "channels": holes,
            "closing": size,
            "projected": moved,
            "before": before,
            "after": len(g),
            "discarded": int(counts.sum() - counts.max()),
        },
    )


def complete(v, f, h, thickness, trim, preserve, ratio, pca, gap=9.0, end_arc=False):
    if not (
        0.2 <= h <= 1.5
        and (thickness == 0 or 2 * h <= thickness <= 10)
        and 0 <= trim <= 20
        and 0.2 <= ratio <= 1
        and 0 <= gap <= 15
    ):
        raise ValueError("Ungültige Parameter: Boden mindestens zwei Rasterzellen")
    if not len(f) or not np.isfinite(v).all() or f.min() < 0 or f.max() >= len(v):
        raise ValueError("Ungültiges Eingangsnetz")
    # Compact only valid faces so orphan vertices cannot skew PCA or grid bounds.
    f = f[np.linalg.norm(vectors(v[f]), axis=1) > 1.0e-10]
    if not len(f):
        raise ValueError("Eingangsnetz ohne gültige Dreiecke")
    used, index = np.unique(f, return_inverse=True)
    f = index.reshape(-1, 3)
    v = v[used]
    if certified(v, f):
        w, g = simplify(v, f, ratio, 0.10)
        return w, g, {"closed": True, "before": len(f), "after": len(g)}
    if not thickness and not trim:
        local = patch_small(v, f, gap)
        if local is not None:
            w, g, log = local
            w, g = simplify(w, g, ratio, 0.10)
            log["after"] = len(g)
            return w, g, log
    o = v.mean(0)
    T = np.eye(3)
    if pca:
        T = np.linalg.eigh(np.cov(v.T))[1][:, ::-1].copy()
        if T[abs(T[:, 2]).argmax(), 2] < 0:
            T[:, 2] *= -1
        if T[2, 0] > 0.5 or (abs(T[2, 0]) <= 0.5 and T[0, 0] < 0):
            T[:, 0] *= -1
        if np.linalg.det(T) < 0:
            T[:, 1] *= -1
    v = (v - o) @ T
    floor = v[:, 2].min() + trim
    if v[:, 2].max() - floor <= thickness + h:
        raise ValueError("Netz zu flach oder Beschnitt zu groß")
    a, u, added = rebuild(v, f, h, floor, gap=gap, preserve=preserve, end_arc=end_arc)
    w, g, log = finish(a, u, h, thickness, v, f, preserve, ratio)
    log["samples"] = added
    out = (w @ T.T + o).astype(np.float32).astype(float)
    if not certified(out, g):
        raise ValueError("Ungültiges Netz nach Rücktransformation")
    return out, g, log
