"""Offline case study only. Run in a private audit_wave_replay output directory.
Requires numpy, scipy, matplotlib. Fixed ROI for the documented 0.5 mm case.
Frame-block validation uses a common scene-derived ROI, not blind metrology.
"""

import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def load(k):
    return np.fromfile(k, "<f4").reshape(-1, 3).astype(float)


l = load("live")
raw = load("raw")
print(np.percentile(l, [0, 10, 50, 90, 100], axis=0))
tree = cKDTree(l)
raw = raw[tree.query(raw)[0] < 0.65]
patches = []
for x in np.arange(-186, -9, 12):
    for z in np.arange(-126, -8, 12):
        p = raw[(abs(raw[:, 0] - x) < 6) & (abs(raw[:, 2] - z) < 6)]
        if len(p) < 180:
            continue
        for _ in range(3):
            A = np.c_[p[:, 0] - x, p[:, 2] - z, np.ones(len(p))]
            coef = np.linalg.lstsq(A, p[:, 1], rcond=None)[0]
            e = p[:, 1] - A @ coef
            mask = abs(e) < 0.35
            if mask.sum() < 150:
                break
            p = p[mask]
        if mask.sum() < 150 or np.linalg.norm(coef[:2]) > 0.65 or np.std(e) > 0.2:
            continue
        coverage = len(np.unique(np.floor(p[:, [0, 2]]).astype(int), axis=0))
        if coverage >= 85:
            patches.append((x, z, coef))
print("patches", len(patches))
u, v = np.meshgrid(np.arange(-5.875, 6, 0.25), np.arange(-5.875, 6, 0.25))
u = u.ravel()
v = v.ravel()
A = np.c_[u, v, np.ones(len(u))]
Q = np.c_[A, u * u, v * v, u * v]
pts = np.array([np.c_[u + x, A @ c, v + z] for x, z, c in patches])
query = pts.reshape(-1, 3)
mods = ["ray", "balance", "robust", "normal", "both"]


def sample(k, query=query, rows=None, synthetic=False):
    p = load(k)
    tri = p[np.fromfile(k + ".tri", "<u4").reshape(-1, 3)]
    cent = tri.mean(axis=1)
    if not synthetic:
        keep = tree.query(cent)[0] < 0.8
        tri = tri[keep]
        cent = cent[keep]
    out = np.full(len(query), np.nan)
    t = cKDTree(cent[:, [0, 2]])
    for start in range(0, len(query), 5000):
        q = query[start : start + 5000]
        hits = t.query_ball_point(q[:, [0, 2]], 1.15)
        i = np.repeat(np.arange(len(q)), [len(h) for h in hits])
        j = np.concatenate(hits).astype(int)
        a, b, c = tri[j].transpose(1, 0, 2)
        b -= a
        c -= a
        d = q[i] - a

        def cross(x, y):
            return x[:, 0] * y[:, 2] - x[:, 2] * y[:, 0]

        den = cross(b, c)
        den[abs(den) < 1e-10] = np.nan
        s = cross(d, c) / den
        r = cross(b, d) / den
        dy = s * b[:, 1] + r * c[:, 1] - d[:, 1]
        ok = (s >= 0) & (r >= 0) & (r + s <= 1) & (abs(dy) < 0.6)
        ii = i[ok]
        vv = dy[ok]
        order = np.argsort(-abs(vv))
        out[start + ii[order]] = vv[order]
    return out.reshape(len(pts) if rows is None else rows, -1)


H = np.array([[sample(m + "_" + h) for h in ("0", "0.25")] for m in mods])
common = np.isfinite(H).all((0, 1))
sel = common.mean(1) > 0.65
print("n", sel.sum(), common[sel].sum(), common[sel].size)
print("coverage", np.isfinite(H[:, :, sel]).mean((2, 3)))


def rms(x):
    return np.sqrt(np.mean(x * x, axis=-1))


stats = []
for i in np.flatnonzero(sel):
    mask = common[i]
    B = Q[mask]
    h = H[:, :, i, mask].reshape(10, -1).T
    res = (h - B @ np.linalg.lstsq(B, h, rcond=None)[0]).T.reshape(5, 2, -1)
    t = pts[i, mask, 1] * 4 * np.pi
    S = np.c_[np.sin(t), np.cos(t)]
    S -= B @ np.linalg.lstsq(B, S, rcond=None)[0]
    diff = res[:, 0] - res[:, 1]
    amp = np.linalg.lstsq(S, diff.T / 2, rcond=None)[0].T
    stats.append(
        np.c_[
            rms(res[:, 0]),
            rms(res[:, 1]),
            rms(diff),
            rms(res.mean(1)),
            np.linalg.norm(amp, axis=1),
            amp,
        ]
    )
R = np.array(stats) * 1000
print("median um", np.round(np.median(R, 0), 2))
print("beat ray", np.sum(R[:, :, 2] < R[:, 0:1, 2], 0))
print("phase mean", R[:, :, 5:].mean(0))
print("rms less", np.sum(R[:, :, 0] < R[:, 0:1, 0], 0))
saved = sample("saved")
print("saved vs replay (common, median of tile rms in um)")
deltas = []
wobble = []
for i in np.flatnonzero(sel):
    mask = common[i] & np.isfinite(saved[i])
    B = Q[mask]
    h = np.array([saved[i, mask], H[0, 0, i, mask]]).T
    deltas.append(rms(h[:, 0] - h[:, 1]))
    wobble.append(rms((h - B @ np.linalg.lstsq(B, h, rcond=None)[0]).T))
print(np.median(deltas) * 1000, np.median(wobble, axis=0) * 1000)
# Estimate y locally in x,z. All four fits share neighbours and eligibility.
sizes = np.fromfile("frames", "<u4")
ids = np.repeat(np.arange(len(sizes)), sizes)[tree.query(load("raw"))[0] < 0.65]
if len(sys.argv) == 3 and sys.argv[1] == "--repeat":
    from wave_progress import topology

    root = Path(sys.argv[2])
    for key in ("frames", "raw", "live"):
        if Path(key).read_bytes() != (root / key).read_bytes():
            raise ValueError(f"different source: {key}")
    q = pts[sel].reshape(-1, 3)
    print("repeat vs ray: new lost RMS/p95 um area boundary overused")
    for phase in ('0', '0.25'):
        for mode in ('ray', 'early', 'late'):
            name = str(root / f'{mode}_{phase}')
            height = sample(name, q, 1, synthetic=True)[0]
            if mode == 'ray':
                ref = height
            valid = np.isfinite(height)
            before = np.isfinite(ref)
            delta = (height-ref)[valid & before]*1000
            print(mode, phase, (valid & ~before).sum(), (~valid & before).sum(),
                  *np.round([rms(delta), np.percentile(abs(delta), 95),
                             *topology(name, load)], 3))
    raise SystemExit(0)
if len(sys.argv) in (3, 4) and sys.argv[1] == "--loss":
    import wave_loss

    root = Path(sys.argv[2])
    for key in ("frames", "raw", "live"):
        if Path(key).read_bytes() != (root / key).read_bytes():
            raise ValueError(f"different source: {key}")
    wave_loss.score(root, pts[sel].reshape(-1, 3), sample, load,
                    Path(sys.argv[3]) if len(sys.argv) == 4 else None)
    raise SystemExit(0)
if len(sys.argv) in (3, 4) and sys.argv[1] == "--progress":
    import wave_progress

    wave_progress.score(Path(sys.argv[2]), sel, pts, sizes, sample, load,
                        Path(sys.argv[3]) if len(sys.argv) == 4 else None)
    raise SystemExit(0)
if len(sys.argv) == 3 and sys.argv[1] in ("--capture-check", "--spatial-check", "--rigid-check"):
    import wave_capture

    wave_capture.score(Path(sys.argv[2]), patches, sel, raw, ids, tree, load,
                       spatial=sys.argv[1] == "--spatial-check", rigid=sys.argv[1] == "--rigid-check")
    raise SystemExit(0)
if sys.argv[1:] == ["--check-spectrum"]:
    import wave_compare

    wave_compare.spectrum_check(patches, sel, raw, ids)
    raise SystemExit(0)
if len(sys.argv) == 3 and sys.argv[1] == "--compare-real":
    import wave_compare

    wave_compare.compare(patches, sel, raw, ids, pts, H[0], Path(sys.argv[2]))
    raise SystemExit(0)
if len(sys.argv) == 3 and sys.argv[1] == "--tangent":
    import wave_tangent

    wave_tangent.score(Path(sys.argv[2]), sel)
    raise SystemExit(0)
if len(sys.argv) == 3 and sys.argv[1] == "--grid-disks":
    import wave_surfels

    wave_surfels.grid_score(Path(sys.argv[2]), sel, sample)
    raise SystemExit(0)
if len(sys.argv) == 3 and sys.argv[1] in ("--prepare-disks", "--score-disks"):
    import wave_surfels

    wave_surfels.run(Path(sys.argv[2]), sys.argv[1] == "--prepare-disks", patches, sel, raw, ids, sample)
    raise SystemExit(0)
if sys.argv[1:] == ["--score-features"]:
    import wave_features

    wave_features.score(patches, sel, raw, ids)
    raise SystemExit(0)
res = []
tested = 0
holdout = len(sys.argv) == 3 and sys.argv[1] == "--score-holdout"
requests = []
for i in np.flatnonzero(sel):
    x, z, c = patches[i]
    ix = (abs(raw[:, 0] - x) < 7.5) & (abs(raw[:, 2] - z) < 7.5)
    p = raw[ix]
    idx = ids[ix]
    dx = p[:, 0] - x
    dz = p[:, 2] - z
    e = p[:, 1] - np.c_[dx, dz, np.ones(len(p))] @ c
    err = []
    for fold in range(5):
        test = (idx // 10) % 5 == fold
        tr = ~test & (abs(e) < 0.6)
        tt = test & (abs(dx) < 6) & (abs(dz) < 6) & (abs(e) < 0.6)
        tested += tt.sum()
        if holdout:
            predicted = np.full((len(p), 4), np.nan)
        X = np.c_[dx, dz]
        kt = cKDTree(X[tr])
        density = kt.query_ball_point(X[tr], 0.45, return_length=True)
        for q0 in np.where(tt)[0]:
            j = kt.query_ball_point(X[q0], 1.2)
            if len(j) < 6:
                continue
            d = X[tr][j] - X[q0]
            F = np.c_[np.ones(len(j)), d]
            y = e[tr][j]
            w = np.exp(-np.sum(d * d, 1) / (2 * 0.55**2))
            f = idx[tr][j]
            _, inv, count = np.unique(f, return_inverse=True, return_counts=True)
            if len(count) < 3 or np.linalg.cond(F) > 10:
                continue

            def fit(w, F=F, y=y):
                return np.linalg.solve((F.T * w) @ F, (F.T * w) @ y)

            area = w / density[j]
            fr = w / count[inv]
            rob = fit(area)
            for _ in range(3):
                rob = fit(
                    area * np.minimum(1, 0.10 / np.maximum(abs(y - F @ rob), 1e-8))
                )
            err.append(np.array([fit(w)[0], fit(area)[0], fit(fr)[0], rob[0]]) - e[q0])
            if holdout:
                predicted[q0] = err[-1]
        if holdout:
            # Select the same sheet using the shared ROI plane, not the test height.
            ref = p[tt].copy()
            ref[:, 1] -= e[tt]
            from wave_tangent import oriented

            disks = oriented(p[tr], X[tt] + [x, z], 0.45) - p[tt, 1:2]
            requests.append(np.c_[np.full(tt.sum(), i), idx[tt], ref, e[tt], predicted[tt], disks])
    if err:
        res.append(np.array(err))
r = np.abs(np.vstack(res)) * 1000
print("cv", len(r), tested, np.percentile(r, [50, 90, 95], axis=0))
bytile = np.array([np.median(abs(a), axis=0) for a in res])
print("tile wins", np.sum(bytile < bytile[:, :1], axis=0))

if holdout:
    directory = Path(sys.argv[2])
    for key in ("frames", "live", "raw"):
        if Path(key).read_bytes() != (directory / key).read_bytes():
            raise ValueError(f"different source: {key}")
    data = np.vstack(requests)
    mesh = np.full(len(data), np.nan)
    folds = data[:, 1].astype(int) // 10 % 5
    for fold in range(5):
        pick = folds == fold
        mesh[pick] = sample(str(directory / f"fold{fold}_0"), data[pick, 2:5], 1)[0] - data[pick, 5]
    errors = 1000 * abs(np.c_[mesh, data[:, 6:10]])
    disk_errors = 1000 * abs(np.c_[mesh, data[:, 6], data[:, 10:]])
    print("mesh Gaussian horizontal tangent guarded", np.isfinite(disk_errors).sum(0))
    for count in (4, 5):
        subset = disk_errors[:, :count]
        joint = np.isfinite(subset).all(1)
        print("joint", joint.sum(), "p50/90/95", np.percentile(subset[joint], [50, 90, 95], axis=0))
        for group in (data[:, 0], folds):
            medians = np.array([np.median(subset[joint & (group == g)], 0) for g in np.unique(group[joint])])
            print("wins vs mesh", len(medians), (medians < medians[:, :1]).sum(0))
    valid = np.isfinite(errors).all(axis=1)
    print("mesh, gaussian, density, frame, robust")
    print("support", np.isfinite(errors).sum(0), "common", valid.sum(), "total", tested)
    print("median p90 p95 um", np.percentile(errors[valid], [50, 90, 95], axis=0))
    for label, groups in [("tile", data[:, 0]), ("fold", folds)]:
        med = np.array([np.median(errors[valid & (groups == g)], 0) for g in np.unique(groups[valid])])
        print(label, len(med), "wins", (med < med[:, :1]).sum(0), "delta", np.median(med - med[:, :1], 0))
        if label == "fold":
            print(med)
    raise SystemExit(0)

# Spatial harmonics across tiles: 2D least squares on common support.
k = np.array(
    [
        (a, b)
        for a in range(13)
        for b in range(-12, 13)
        if 2 <= np.hypot(a, b) <= 12 and (a or b > 0)
    ]
)


def spectrum(x, z, h):
    B = np.c_[x, z, np.ones(len(x)), x * x, z * z, x * z]
    err = h - B @ np.linalg.lstsq(B, h, rcond=None)[0]
    phase = np.c_[x, z] @ k.T * (2 * np.pi / 12)
    return 2 * (np.exp(-1j * phase).T @ err) / len(err)


sp = []
for i in np.flatnonzero(sel):
    x, z, c = patches[i]
    mask = common[i]
    s = spectrum(u[mask], v[mask], H[0, :, i, mask])
    ix = (abs(raw[:, 0] - x) < 6) & (abs(raw[:, 2] - z) < 6)
    p = raw[ix]
    idx = ids[ix]
    dx = p[:, 0] - x
    dz = p[:, 2] - z
    e = p[:, 1] - np.c_[dx, dz, np.ones(len(p))] @ c
    for fold in [0, 1]:
        keep = (idx // 10 % 2 == fold) & (abs(e) < 0.6)
        s = np.column_stack([s, spectrum(dx[keep], dz[keep], e[keep])])
    sp.append(s)
sp = np.array(sp)
amp = np.median(abs(sp), 0) * 1000
for j in np.argsort(-amp[:, 0])[:5]:
    print(
        "harmonic",
        k[j],
        12 / np.linalg.norm(k[j]),
        amp[j],
        np.median(np.cos(np.angle(sp[:, j, 0] * sp[:, j, 1].conj()))),
        np.median(np.cos(np.angle(sp[:, j, 2] * sp[:, j, 3].conj()))),
    )

from collections import defaultdict

by_frame = defaultdict(list)
for i in np.flatnonzero(sel):
    x, z, c = patches[i]
    ix = (abs(raw[:, 0] - x) < 6) & (abs(raw[:, 2] - z) < 6)
    p = raw[ix]
    idx = ids[ix]
    dx = p[:, 0] - x
    dz = p[:, 2] - z
    e = p[:, 1] - np.c_[dx, dz, np.ones(len(p))] @ c
    cells = (dx + 6).astype(int) * 12 + (dz + 6).astype(int)
    for cell in np.unique(cells):
        keep = (cells == cell) & (abs(e) < 0.6)
        f = idx[keep]
        values = e[keep]
        uniq = np.unique(f)
        if len(uniq) < 5:
            continue
        means = np.array([np.median(values[f == a]) for a in uniq])
        for j, a in enumerate(uniq):
            by_frame[a].append((i, means[j] - np.median(np.delete(means, j))))

# Opt-in second pass only. Never apply experimental corrections to a project.
if len(sys.argv) > 1:
    import wave_pose_check

    if sys.argv[1:] == ["--prepare-poses"]:
        wave_pose_check.prepare(patches, by_frame, sizes)
    elif (len(sys.argv) == 3 and sys.argv[1] == "--score-poses") or (
        len(sys.argv) >= 3 and sys.argv[1] == "--score-views"
    ):
        wave_pose_check.score(
            sys.argv[2:], patches, H, sample, load, sel, common, Q, rms, u, v,
            views=sys.argv[1] == "--score-views",
        )
    else:
        raise SystemExit("expected --prepare-poses, --score-poses DIR or --score-views DIR ...")

for axis in [0, 1]:
    pairs = []
    errors = []
    frame_numbers = []
    for a, items in sorted(by_frame.items()):
        groups = [[], []]
        for i, dy in items:
            groups[(patches[i][axis] // 12) % 2].append(dy)
        if min(map(len, groups)) < 5:
            continue
        frame_numbers.append(a + 1)
        pairs.append([np.median(g) for g in groups])
        for j in [0, 1]:
            for dy in groups[j]:
                errors.append(
                    [
                        dy,
                        dy - np.median(groups[1 - j]),
                        dy - 0.5 * np.median(groups[1 - j]),
                    ]
                )
    print(
        "split",
        axis,
        len(pairs),
        len(errors),
        np.corrcoef(np.array(pairs).T)[0, 1],
        np.percentile(np.abs(errors), [50, 90], axis=0) * 1000,
    )

    if axis == 0:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(
            2,
            1,
            figsize=(11, 6),
            layout="constrained",
            gridspec_kw={"height_ratios": [1.4, 1]},
        )
        fig.suptitle(
            "Welligkeit · Messungen und Raster getrennt geprüft",
            fontsize=16,
            fontweight="bold",
        )
        traces = np.array(pairs) * 1000
        for j, color in enumerate(["#0069a6", "#cc5800"]):
            ax[0].plot(
                frame_numbers,
                traces[:, j],
                lw=1.1,
                color=color,
                label=["Flächengruppe A", "Flächengruppe B"][j],
            )
        ax[0].set(
            title="Höhenversatz gegenüber anderen Frames an denselben Stellen",
            ylabel="Median pro Frame (µm)",
            xlabel="Aufnahme-Frame",
        )
        ax[0].legend(ncol=2)
        ax[0].axhline(0, color="k", alpha=0.3)
        for j, label in enumerate(
            [
                "Standard",
                "Ein Treffer",
                "Huber",
                "Lokale Normalen",
                "Normalen + ein Treffer",
            ]
        ):
            y = np.median(R[:, j, 2])
            ax[1].barh(label, y, color="#0069a6" if j == 0 else "#408b89")
            ax[1].text(y + 0.2, j, f"{y:.2f}", va="center")
        ax[1].set(
            xlim=(0, 23),
            xlabel="Median der RMS-Differenzen in 30 Ausschnitten (µm) · kleiner ist stabiler",
            title="Konturänderung, wenn nur das Raster um 0,25 mm verschoben wird",
        )
        ax[1].invert_yaxis()
        fig.savefig("wellen.png", dpi=145)
        for lag in (1, 2, 5, 10, 20):
            print("lag", lag, np.corrcoef(traces[:-lag, 0], traces[lag:, 1])[0, 1])
