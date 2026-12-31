"""Track projected support in a fixed region, not the live display point count."""

from pathlib import Path

import numpy as np


def changes(h):
    seen = np.isfinite(h)
    prev = np.zeros_like(seen)
    prev[1:] = seen[:-1]
    ever = np.logical_or.accumulate(prev)
    motion = np.full(h.shape, np.nan)
    motion[1:] = np.abs(np.diff(h, axis=0))
    return ((seen & ~ever).sum(1), (prev & ~seen).sum(1),
            (seen & ~prev & ever).sum(1), motion)


def topology(key, load):
    p = load(key)
    tri = np.fromfile(key + ".tri", "<u4").reshape(-1, 3)
    a, b, c = p[tri].transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b-a, c-a), axis=1).sum() / 2
    edges = np.sort(np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]), axis=1)
    unique, n = np.unique(edges, axis=0, return_counts=True)
    i, j = unique[n == 1].T
    return area, np.linalg.norm(p[i]-p[j], axis=1).sum(), (n > 2).sum()


def score(root, sel, pts, sizes, sample, load, control=None):
    ends = [*range(30, len(sizes), 30), len(sizes)]
    for key in ("frames", "raw", "live", "ray_0", "ray_0.tri"):
        name = key.replace("ray_0", f"prefix_{ends[-1]}")
        if Path(key).read_bytes() != (root / name).read_bytes():
            raise ValueError(f"different source or final mesh: {key}")
    q = pts[sel].reshape(-1, 3)
    keys = [str(root / f"prefix_{n}") for n in ends]
    # No final support cloud filter; keep the same +/-0.6 mm sheet test throughout.
    h = np.vstack([sample(key, q, 1, synthetic=True) for key in keys])
    new, lost, back, move = changes(h)
    count = np.isfinite(h).sum(1)
    np.testing.assert_array_equal(np.cumsum(new + back - lost), count)
    print("frames points covered new lost back median/p95 um area boundary mm overused")
    for i, n in enumerate(ends):
        delta = np.nanpercentile(move[i], [50, 95])*1000 if i else [0, 0]
        print(n, sizes[:n].sum(), count[i], new[i], lost[i], back[i],
              *np.round(delta, 2), *np.round(topology(keys[i], load), 2))
    seen = np.isfinite(h)
    print("total ever missing-final", h.shape[1], seen.any(0).sum(),
          (seen.any(0) & ~seen[-1]).sum())
    print("net negative tiles per step", (np.diff(seen.reshape(len(ends), sel.sum(), -1).sum(2), axis=0)<0).sum(1))
    if control is not None:
        for name in ("frames", "raw", "live"):
            if (control / name).read_bytes() != (root / name).read_bytes():
                raise ValueError(f"different source: {name}")
        previous = np.zeros(len(q), dtype=bool)
        for i, n in enumerate(ends):
            key = str(control / f"prefix_{n}")
            other = np.isfinite(sample(key, q, 1, synthetic=True)[0])
            print("control", n, "extra/missing/lost", (other & ~seen[i]).sum(),
                  (seen[i] & ~other).sum(), (previous & ~other).sum(),
                  "saved losses", (seen[i-1] & ~seen[i] & other).sum() if i else 0,
                  "net negative tiles", (other.reshape(sel.sum(), -1).sum(1) <
                                         previous.reshape(sel.sum(), -1).sum(1)).sum(),
                  "topology", np.round(topology(key, load), 2))
            previous = other
    if not (root / "abdeckung.png").exists():
        plot(root, ends, count, new, lost, back, h.shape[1])


def plot(root, ends, count, new, lost, back, total):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (a, b) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    fig.subplots_adjust(top=0.82, bottom=0.17, hspace=0.15)
    fig.text(0.08, 0.92, "Wo kommt Fläche hinzu, wo verschwindet sie?", fontsize=17, weight="bold")
    fig.text(0.08, 0.86, f"{total:,} feste Prüfstellen · 30 Ausschnitte · TSDF 0,50 mm".replace(",", "."))
    x = np.arange(len(ends))
    a.plot(x, count*100/total, "o-", color="#165486")
    a.set_ylabel("Abgedeckt (%)")
    a.set_ylim(0, 100)
    for i, v in enumerate(count*100/total):
        a.text(i, v+5, f"{v:.1f}".replace(".", ","), ha="center")
    b.bar(x, new, label="Erstmals sichtbar", color="#178064")
    b.bar(x, back, bottom=new, label="Wieder sichtbar", color="#4c99cc")
    b.bar(x, -lost, label="Verschwunden", color="#be4435")
    b.axhline(0, color="#36414d", lw=0.8)
    b.set_xticks(x, ends)
    b.set_xlabel("Integrierte Frames")
    b.set_ylabel("Prüfstellen je Schritt")
    b.legend(loc="upper right", frameon=False)
    for ax in (a, b):
        ax.grid(axis="y", alpha=0.18)
        ax.spines[:].set_visible(False)
    fig.text(0.08, 0.035, "Projektion auf die Prüfflächen, keine Aussage über Maßhaltigkeit oder das gesamte Bauteil.", fontsize=10)
    with (root / "abdeckung.png").open("xb") as f:
        fig.savefig(f, format="png", dpi=150)
    plt.close(fig)
