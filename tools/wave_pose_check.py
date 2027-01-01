"""Spatial cross-validation helpers for fusion_waviness.py, diagnostic only."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def prepare(patches, by_frame, sizes):

    # Spatial cross-fit. Only rotations around X/Z and a local Y translation are identifiable here.

    def fold(i):
        return (patches[i][0] // 12) % 2

    def pose_fit(items, test, tilt):
        samples = [
            (patches[i][0], patches[i][1], e) for i, e in items if fold(i) != test
        ]
        if len(samples) < 8:
            return np.eye(3, 4)
        x, z, e = np.asarray(samples).T
        center = np.array([x.mean(), -30.0, z.mean()])
        A = np.c_[np.ones(len(x)), (x - center[0]) / 50, (z - center[2]) / 50]
        b = np.array([np.median(e), 0.0, 0.0])
        if tilt:
            for _ in range(5):
                w = np.minimum(1.0, 0.1 / np.maximum(np.abs(e - A @ b), 1e-8))
                b = np.linalg.solve((A.T * w) @ A + np.diag([0, 20, 20]), (A.T * w) @ e)
        # Half-step, bounded. Rotation acts on both positions and sight rays.
        b = np.clip(b, -0.2, 0.2) * 0.5
        rot = Rotation.from_rotvec([b[2] / 50, 0.0, -b[1] / 50]).as_matrix()
        return np.column_stack((rot, center - rot @ center - [0, b[0], 0]))

    for name in ["offset", "tilt"]:
        for test in [0, 1]:
            poses = np.array(
                [pose_fit(by_frame[a], test, name == "tilt") for a in range(len(sizes))]
            )
            assert np.isfinite(poses).all()
            with open(f"{name}{test}.pose", "xb") as f:
                poses.astype("<f8").tofile(f)


def score(directories, patches, H, sample, load, sel, common, Q, rms, u, v, *, views=False):
    out = Path(directories[0])
    for directory in directories:
        for key in [
            "live",
            "raw",
            "frames",
            "ray_0",
            "ray_0.tri",
            "ray_0.25",
            "ray_0.25.tri",
        ]:
            if Path(key).read_bytes() != (Path(directory) / key).read_bytes():
                raise ValueError(f"not a matched replay: {key}")

    def topology(key):
        p = load(key)
        tri = np.fromfile(key + ".tri", "<u4").reshape(-1, 3)
        edges = np.sort(
            np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]), axis=1
        )
        ed, n = np.unique(edges, axis=0, return_counts=True)
        a, bp = ed[n == 1].T
        print(
            key,
            "boundary_mm,overused",
            np.linalg.norm(p[a] - p[bp], axis=1).sum(),
            (n > 2).sum(),
        )

    topology("ray_0")
    folds = np.array([(x // 12) % 2 for x, z, _ in patches])
    H2 = [H[0]]
    if views:
        for directory in directories:
            out = Path(directory)
            for mode in ["view5", "view10", "view20", "half10"]:
                topology(str(out / f"{mode}_0"))
                H2.append(np.array([sample(str(out / f"{mode}_{s}")) for s in ["0", "0.25"]]))
    else:
        for mode in ["offset", "tilt"]:
            data = np.empty_like(H[0])
            for b in [0, 1]:
                for j, shift in enumerate(["0", "0.25"]):
                    key = str(out / f"{mode}{b}_{shift}")
                    data[j, folds == b] = sample(key)[folds == b]
                    if j == 0:
                        topology(key)
            H2.append(data)
    H2 = np.array(H2)
    print("coverage", np.isfinite(H2[:, :, sel]).mean((2, 3)))
    joint = common & np.isfinite(H2).all((0, 1))
    print("common", joint[sel].sum())
    rows = []
    for i in np.flatnonzero(sel):
        m = joint[i]
        B = Q[m]
        h = H2[:, :, i, m].reshape(2 * len(H2), -1).T
        res = (h - B @ np.linalg.lstsq(B, h, rcond=None)[0]).T.reshape(len(H2), 2, -1)
        t = (2 * u[m] + v[m]) * np.pi / 6
        S = np.c_[np.sin(t), np.cos(t)]
        S -= B @ np.linalg.lstsq(B, S, rcond=None)[0]
        amp = np.linalg.norm(np.linalg.lstsq(S, res[:, 0].T, rcond=None)[0], axis=0)
        rows.append(
            np.c_[
                rms(res[:, 0]),
                rms(res[:, 1]),
                rms(res[:, 0] - res[:, 1]),
                amp,
                np.percentile(abs(res[:, 0]), 95, axis=1),
            ]
        )
    D = np.array(rows) * 1000
    print("RMS,shift RMS,diff,amp,p95", np.median(D, 0))
    print("wins", np.sum(D < D[:, :1], 0))
    print("median paired", np.median(D - D[:, :1], 0))
