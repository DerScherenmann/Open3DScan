"""Paired wave comparison on measured patches, not an absolute error estimate."""

import numpy as np
from wave_features import predict
from wave_tangent import oriented


def transfer(xz, y, group, modes):
    """Bidirectional fractional SSE gain over a quadratic trend, one mode at a time."""
    halves = []
    for k in (0, 1):
        mask = group == k
        x, z = xz[mask].T
        trend = np.c_[x, z, np.ones(len(x)), x*x, z*z, x*z]
        if len(x) < 30 or np.linalg.matrix_rank(trend) < 6:
            raise ValueError("insufficient spatial support")
        phase = xz[mask] @ modes.T * np.pi / 6
        a = np.c_[y[mask], np.sin(phase), np.cos(phase)]
        a -= trend @ np.linalg.lstsq(trend, a, rcond=None)[0]
        basis = a[:, 1:].reshape(len(x), 2, -1).transpose(2, 0, 1)
        gram = basis.transpose(0, 2, 1) @ basis
        if np.any(np.linalg.cond(gram) > 100):
            raise ValueError("ill-conditioned wave")
        rhs = basis.transpose(0, 2, 1) @ a[:, 0]
        halves.append((basis, a[:, 0], np.linalg.solve(gram, rhs[:, :, None])))
    loss = 0
    base = 0
    for k, (basis, residual, _) in enumerate(halves):
        pred = (basis @ halves[1-k][2])[:, :, 0]
        loss += np.sum((residual - pred)**2, axis=1)
        base += residual @ residual
    if base < 1e-18:
        raise ValueError("no residual signal")
    return 1 - loss / base


def spectrum_check(patches, sel, raw, ids):
    scales = np.arange(12, 29) / 16
    angles = np.arange(8) * np.pi / 8 + np.arctan2(1, 2)
    axes = np.c_[np.cos(angles), np.sin(angles)] * np.sqrt(5)
    modes = (axes[:, None, :] * scales[None, :, None]).reshape(-1, 2)
    center = int(np.flatnonzero(scales == 1)[0])
    for block in (1, 5, 10, 20):
        rows = []
        sizes = []
        injected = []
        for i in np.flatnonzero(sel):
            x, z, c = patches[i]
            d = raw[:, [0, 2]] - [x, z]
            e = raw[:, 1] - d @ c[:2] - c[2]
            mask = (abs(d).max(axis=1) < 6) & (abs(e) < 0.6)
            group = ids[mask] // block % 2
            sizes.append(np.bincount(group, minlength=2).min())
            rows.append(transfer(d[mask], e[mask], group, modes))
            # Positive controls on the same sampling and noise, not extra measurements.
            phase = d[mask] @ modes[center] * np.pi / 6 + i * 2.39996323
            injected.append([transfer(d[mask], e[mask] + amp*np.sin(phase), group,
                                      modes[center:center+1])[0] for amp in (0.02, 0.04)])
        gain = 100 * np.array(rows)
        control = 100 * np.array(injected)
        print("controls 20/40 um median gain", np.median(control, 0), "positive", (control > 0).sum(0))
        med = np.median(gain, axis=0)
        best = med.argmax()
        print("block", block, "tiles", len(rows), "min points", min(sizes), "modes", len(modes))
        print("target quartiles", np.percentile(gain[:, center], [25, 50, 75]),
              "positive", (gain[:, center] > 0).sum(), "rank", 1 + (med > med[center]).sum())
        print("best angle offset deg, period, gain", (best // len(scales))*22.5,
              12 / np.linalg.norm(modes[best]), med[best])
        print("same direction", np.round(med[:len(scales)], 3))
        print("local max tiles", ((gain[:, center] > gain[:, center-1]) &
                                  (gain[:, center] > gain[:, center+1])).sum())


def harmonic(x, z, y):
    trend = np.c_[x, z, np.ones(len(x)), x*x, z*z, x*z]
    t = (2*x + z) * np.pi / 6
    basis = np.c_[np.sin(t), np.cos(t)]
    residual = y - trend @ np.linalg.lstsq(trend, y, rcond=None)[0]
    basis -= trend @ np.linalg.lstsq(trend, basis, rcond=None)[0]
    if np.linalg.matrix_rank(basis) != 2 or np.linalg.matrix_rank(trend) != 6:
        raise ValueError("underconstrained patch")
    return np.linalg.lstsq(basis, residual, rcond=None)[0], residual


def compare(patches, sel, raw, ids, pts, tsdf, output):
    stats, counts, splits, coverage = [], [], [], []
    for i in np.flatnonzero(sel):
        x, z, c = patches[i]
        d = raw[:, [0, 2]] - [x, z]
        e = raw[:, 1] - d @ c[:2] - c[2]
        use = (abs(d).max(axis=1) < 7.5) & (abs(e) < 0.6)
        p, frames = raw[use], ids[use]
        q = pts[i][:, [0, 2]]
        base = pts[i, :, 1:2]
        split = []
        for k in (0, 1):
            mask = use & (abs(d).max(axis=1) < 6) & (ids // 10 % 2 == k)
            split.append(harmonic(*d[mask].T, e[mask, None])[0][:, 0])
        splits.append(split)
        methods = []
        for phase in (0, 1):
            # Half the local cell width along the acquisition height axis only.
            gauss = predict(p[:, [0, 2]], frames, p[:, 1] + phase*0.25, q)[:, :1] - phase*0.25
            disks = oriented(p + [0, phase*0.125, 0], q, 0.45)[:, :2] - phase*0.125
            methods.append(np.c_[tsdf[phase, i], gauss - base, disks - base])
        y = np.stack(methods, axis=2)
        coverage.append(np.isfinite(y).mean(0))
        valid = np.isfinite(y).all((1, 2))
        counts.append(valid.sum())
        coef, res = harmonic(*(q[valid] - [x, z]).T, y[valid].reshape(-1, 8))
        res = res.reshape(-1, 4, 2)
        coef = coef.reshape(2, 4, 2)
        stats.append(np.c_[np.sqrt(np.mean(res[:, :, 0]**2, axis=0)),
                           np.sqrt(np.mean((res[:, :, 0] - res[:, :, 1])**2, axis=0)),
                           np.linalg.norm(coef, axis=0),
                           np.linalg.norm(coef[:, :, 0] - coef[:, :, 1], axis=0)])
    a = np.array(stats)*1000
    b = np.array(splits)*1000
    coherence = (b[:, 0]*b[:, 1]).sum(1) / np.prod(np.linalg.norm(b, axis=2), axis=1)
    print("paired", len(a), sum(counts), min(counts), "coverage", np.mean(coverage, 0))
    print("TSDF Gaussian disk tangent: rms, shift diff, amplitudes, coefficient delta", np.median(a, 0))
    print("lower than TSDF", (a < a[:, :1]).sum(0), "paired delta", np.median(a - a[:, :1], 0))
    print("split amplitudes", np.median(np.linalg.norm(b, axis=2), 0), "median cosine", np.median(coherence),
          "within 45 degrees", (coherence > np.sqrt(0.5)).sum())
    plot(a, output)


def plot(a, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(11, 5.2))
    fig.subplots_adjust(left=0.16, right=0.97, top=0.73, bottom=0.23, wspace=0.16)
    fig.text(0.04, 0.9, "Konturwelle und Einfluss des Rasters", fontsize=18, weight="bold")
    fig.text(0.04, 0.83, f"{len(a)} Ausschnitte · ein Punkt je Ausschnitt · schwarzer Strich = Median", fontsize=11)
    for j, (ax, col, title) in enumerate(zip(axes, [2, 1], ["Wellenamplitude bei 5,37 mm", "Änderung bei Rasterversatz (RMS)"] , strict=True)):
        for k, color in enumerate(["#145989", "#0b8966", "#bd6415", "#804eb9"]):
            values = a[:, k, col]
            ax.scatter(values, k + np.linspace(-0.15, 0.15, len(a)), s=15, color=color, alpha=0.62)
            ax.vlines(np.median(values), k-0.24, k+0.24, color="black", linewidth=2)
        ax.set_title(title, fontsize=11)
        ax.set_yticks(range(4), ["TSDF", "Gauß", "Horizontal", "Geneigt"] if j == 0 else [""]*4)
        ax.set_ylim(3.55, -0.55)
        ax.set_xlim(left=-1)
        ax.set_xlabel("µm")
        ax.grid(axis="x", alpha=0.25)
        ax.spines[:].set_visible(False)
    fig.text(0.04, 0.06, "Halbe Zelle in Höhenrichtung · Gauß ohne Voxelraster · kein Vergleich mit einer Sollgeometrie", fontsize=10)
    with output.open("xb") as f:
        fig.savefig(f, format="png", dpi=150)
    plt.close(fig)
