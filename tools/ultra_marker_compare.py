"""Local 6 mm marker hypothesis, not marker detection or camera replay.
Usage: python ultra_marker_compare.py Markerregionen.csv Keep30.ply Remove30.ply probe [probe ...]
Use obscan_patches centers from a separate filter setting and ultra_reference.rs probes.
"""
import io
import subprocess
import sys

import igl
import numpy as np
from scipy.spatial import cKDTree


def evaluate(regions, source, target, *probes):
    centers = np.loadtxt(regions, delimiter=',', skiprows=1, usecols=(1, 2, 3), ndmin=2)[:8]
    v, f = igl.read_triangle_mesh(source)
    t, _ = igl.read_triangle_mesh(target)
    normals = igl.per_vertex_normals(v, f)
    src, dst = cKDTree(v), cKDTree(t)
    print('probe,region,reference_vertices,within_50um,p95_mm,fill')
    for i, center in enumerate(centers):
        ids = src.query_ball_point(center, 9.)
        xyz = v[ids] - center
        # Fit coordinates only from source; never register to the target.
        basis = np.linalg.svd(xyz, full_matrices=False)[2].T
        if np.dot(basis[:, 2], normals[ids].mean(axis=0)) < 0:
            basis[:, 2] *= -1
        basis[:, 0] = np.cross(basis[:, 1], basis[:, 2])
        xyz = xyz @ basis
        # Simulate the missing reflective core only. Retain the printed border.
        keep = np.linalg.norm(xyz[:, :2], axis=1) > 3.
        buf = io.BytesIO()
        np.savetxt(buf, np.column_stack((xyz, normals[ids] @ basis))[keep])
        q = (t[dst.query_ball_point(center, 3.)] - center) @ basis
        for probe in probes:
            run = subprocess.run([probe, '--positive-support', '--marker-6mm',
                                  '0.05', '0.2', '0.15'], input=buf.getvalue(),
                                 capture_output=True, check=True)
            verts = np.frombuffer(run.stdout, '<f4').reshape(-1, 3).astype(float)
            faces = np.arange(len(verts), dtype=np.int32).reshape(-1, 3)
            distances = (np.sqrt(igl.point_mesh_squared_distance(q, verts, faces)[0])
                         if len(faces) else np.full(len(q), np.inf))
            p95 = np.quantile(distances, .95, method='higher') if len(q) else np.nan
            print(probe, i, len(q), (distances <= .05).sum(), p95,
                  run.stderr.decode().strip(), sep=',')


if __name__ == '__main__':
    if len(sys.argv) < 5:
        raise SystemExit(__doc__)
    evaluate(*sys.argv[1:])
