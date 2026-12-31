"""Experimental oriented OBMC export. Model is optional, used only for scoring."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from obscan_lom import load, oriented
from obscan_model import read_model


def compare(points, model):
    with model.open('rb') as stream:
        ref, intensity = read_model(stream)
    d, i = cKDTree(points[:, :3]).query(ref[:, :3], workers=4)
    e, j = cKDTree(ref[:, :3]).query(points[:, :3], workers=4)
    near = d <= .0001
    pairs = near & (j[i] == np.arange(len(ref)))
    tag = intensity[pairs] == points[i[pairs], 3]
    error = np.linalg.norm(ref[pairs, 3:] - points[i[pairs], 4:], axis=1)
    return dict(reference=len(ref), model_hits=int(near.sum()), candidate_hits=int((e <= .0001).sum()),
                mutual=int(pairs.sum()), tag_equal=int(tag.sum()), normal_close=int((error <= 1e-6).sum()),
                both=int((tag & (error <= 1e-6)).sum()),
                normal_p95=float(np.quantile(error, .95)) if len(error) else None)


def run(path, min_weight, model=None, output=None, tag_source='lower'):
    points, report = oriented(*load(path), min_weight, tag_source=tag_source)
    if not len(points):
        raise ValueError(f'no oriented points: {report}')
    if model is not None:
        report.update(compare(points, model))
    if output is not None:
        with output.open('xb') as stream:
            stream.write(('ply\nformat binary_little_endian 1.0\n'
                          f'comment OBMC central differences lower weight >= {min_weight}\n'
                          f'comment experimental tag source {tag_source}\n'
                          f'element vertex {len(points)}\n' + ''.join('property float '+s+'\n'
                          for s in 'x y z intensity nx ny nz'.split())+'end_header\n').encode('ascii'))
            points.astype('<f4').tofile(stream)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--min-weight', required=True, type=float, help='0 disables weight threshold')
    parser.add_argument('--model', type=Path)
    parser.add_argument('--tag-source', choices=('lower', 'block-cube'), default='lower',
                        help='experimental intensity field only; no effect on geometry')
    parser.add_argument('--output', type=Path)
    print(json.dumps(run(**vars(parser.parse_args()))))
