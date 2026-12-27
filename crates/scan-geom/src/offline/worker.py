"""Stdin and stdout are raw indexed triangles; no external paths or pickle."""

import struct
import sys

import numpy as np

from fidelity import certified
from workflow import complete


def run():
    grid, base, trim, keep, gap = map(float, sys.argv[1:6])
    preserve, pca, end_arc = (arg == "1" for arg in sys.argv[6:])
    raw = sys.stdin.buffer.read()
    nv, nf = struct.unpack_from("<II", raw)
    if len(raw) != 8 + (nv + nf) * 12:
        raise ValueError("Unvollständige Netzdaten")
    v = np.frombuffer(raw, "<f4", nv * 3, 8).reshape(-1, 3).astype(float)
    f = np.frombuffer(raw, "<u4", nf * 3, 8 + nv * 12).reshape(-1, 3).astype(np.int64)
    w, g, log = complete(v, f, grid, base, trim, preserve, keep, pca, gap, end_arc)
    w = w.astype("<f4")
    if not certified(w.astype(float), g):
        raise ValueError("Ungültiges Netz in Exportgenauigkeit")
    method = ("bereits geschlossen" if log.get("closed") else
              "lokal ergänzt" if log.get("local") else "Volumen neu aufgebaut")
    a, b, c = (w.astype(float) - w.mean(0, dtype=float))[g].transpose(1, 0, 2)
    volume = np.einsum('ij,ij->', np.cross(b - a, c - a), a) / 6000
    genus = (4 - 2 * len(w) + len(g)) // 4
    print(f"{method} · geschlossen · 1 Körper · keine Selbstschnitte · {volume:.3f} cm³ · "
          f"{len(f)} → {len(g)} Dreiecke · topologische Tunnel: {genus} · entfernte Rasterzellen: {log.get('discarded', 0)}", file=sys.stderr)
    out = sys.stdout.buffer
    out.write(struct.pack("<II", len(w), len(g)))
    out.write(w.tobytes())
    out.write(g.astype("<u4").tobytes())


try:
    run()
except (ValueError, RuntimeError, IndexError, MemoryError) as error:
    sys.exit(str(error) or "Berechnung fehlgeschlagen")
