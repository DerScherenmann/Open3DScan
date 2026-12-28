#!/usr/bin/env python3
"""Plot real height samples without joining gaps or conflating plot panels.

SVG generation uses only the standard library. Optional raster conversion is a
separate, explicit renderer operation. Grey cells mean no plotted height samples;
they do not imply that a mesh face cannot cover the cell.
"""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from statistics import median


CASES = (
    ("measured", "capture-20931299862/selected-points.csv"),
    ("r020", "capture-20931299862/r020-surface.csv"),
    ("r050", "capture-20931299862/r050-surface.csv"),
    ("normal6", "capture-20931299862-estimate6/r020-surface.csv"),
    ("normal12", "capture-20931299862-estimate12/r020-surface.csv"),
)
LOW, HIGH = -25.0, 25.0
HEIGHT_LIMIT = 0.8
BIN_MM = 0.5


def read_samples(path):
    with path.open(newline="") as handle:
        rows = csv.DictReader(handle)
        for row in rows:
            point = tuple(float(row[key]) for key in ("u_mm", "v_mm", "height_mm"))
            if not all(math.isfinite(value) for value in point):
                raise ValueError(f"Non-finite height sample in {path}")
            if LOW <= point[0] <= HIGH and LOW <= point[1] <= HIGH:
                yield point


def colour(height):
    fraction = min(abs(height) / HEIGHT_LIMIT, 1.0)
    end = (205, 40, 40) if height >= 0.0 else (35, 75, 210)
    rgb = tuple(round(250 + fraction * (component - 250)) for component in end)
    return "#%02x%02x%02x" % rgb


def svg_document(width, height, content):
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">'
        '<style>text{font-family:DejaVu Sans,sans-serif;font-size:15px;fill:#222}</style>'
        '<rect width="100%" height="100%" fill="white"/>'
        + content
        + '</svg>\n'
    )


def height_map(name, points):
    bins = defaultdict(list)
    count = round((HIGH - LOW) / BIN_MM)
    for u, v, height in points:
        i = min(math.floor((u - LOW) / BIN_MM), count - 1)
        j = min(math.floor((v - LOW) / BIN_MM), count - 1)
        bins[i, j].append(height)
    size = 620.0
    step = size / count
    cells = ''.join(
        f'<rect x="{90 + i * step:.3f}" y="{55 + (count - 1 - j) * step:.3f}" '
        f'width="{step:.3f}" height="{step:.3f}" fill="{colour(median(values))}"/>'
        for (i, j), values in sorted(bins.items())
    )
    labels = ''.join(
        f'<text x="{90 + (tick - LOW) / (HIGH - LOW) * size:.1f}" y="702" '
        f'text-anchor="middle">{tick:g}</text>'
        f'<text x="76" y="{55 + (HIGH - tick) / (HIGH - LOW) * size:.1f}" '
        f'text-anchor="end">{tick:g}</text>'
        for tick in (-25.0, 0.0, 25.0)
    )
    return svg_document(1050, 800, (
        f'<text x="90" y="28">{name}: signed heights, fixed 50 x 50 mm ROI</text>'
        '<rect x="90" y="55" width="620" height="620" fill="#ddd"/>'
        + cells + labels
        + '<rect x="90" y="55" width="620" height="620" fill="none" stroke="#444"/>'
        '<defs><linearGradient id="height-scale" x1="0" y1="1" x2="0" y2="0">'
        '<stop offset="0%" stop-color="#234bd2"/>'
        '<stop offset="50%" stop-color="#fafafa"/>'
        '<stop offset="100%" stop-color="#cd2828"/>'
        '</linearGradient></defs>'
        '<rect x="755" y="100" width="30" height="400" fill="url(#height-scale)"/>'
        '<text x="800" y="110">+0.8 mm</text><text x="800" y="305">0 mm</text>'
        '<text x="800" y="505">-0.8 mm</text>'
        '<text x="755" y="550">Saturation beyond scale</text>'
        '<text x="755" y="590">Grey: no height samples</text>'
        '<text x="755" y="615">Not zero / not face coverage</text>'
        '<text x="90" y="735">u (mm); vertical axis v (mm)</text>'
        f'<text x="90" y="765">Median per {BIN_MM:g} mm sample cell; '
        f'{len(points)} samples; {len(bins)} occupied cells; no display decimation</text>'
    ))


def section_plot(name, points):
    selected = [(u, height) for u, v, height in points if abs(v) <= 0.25]
    marks = ''.join(
        f'<circle class="section-sample" cx="{90 + (u - LOW) / (HIGH - LOW) * 620:.3f}" '
        f'cy="{55 + (HEIGHT_LIMIT - height) / (2 * HEIGHT_LIMIT) * 270:.3f}" '
        'r="1.7" fill="#222"/>'
        for u, height in selected
    )
    return svg_document(1000, 450, (
        f'<text x="90" y="28">{name}: real samples in v = 0 +/- 0.25 mm</text>'
        '<defs><clipPath id="section-axes"><rect x="90" y="55" width="620" height="270"/>'
        '</clipPath></defs>'
        '<rect x="90" y="55" width="620" height="270" fill="#eee" stroke="#444"/>'
        '<path d="M90 190 H710" stroke="#aaa" fill="none"/>'
        '<g clip-path="url(#section-axes)">' + marks + '</g>'
        '<text x="80" y="65" text-anchor="end">+0.8</text>'
        '<text x="80" y="195" text-anchor="end">0</text>'
        '<text x="80" y="325" text-anchor="end">-0.8</text>'
        '<text x="90" y="355">-25</text><text x="400" y="355">0</text>'
        '<text x="700" y="355">25</text><text x="760" y="100">Height (mm)</text>'
        '<text x="90" y="390">u (mm). Unconnected points: no bridging of missing support.</text>'
        f'<text x="90" y="420">{len(selected)} real section samples; values outside '
        'the common vertical scale are clipped, not discarded from analysis.</text>'
    ))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    output = args.output_dir or args.root / "plots"
    output.mkdir(parents=True, exist_ok=True)
    for name, relative in CASES:
        points = list(read_samples(args.root / relative))
        (output / (name + ".svg")).write_text(height_map(name, points), encoding="utf-8")
        (output / (name + "-section.svg")).write_text(section_plot(name, points), encoding="utf-8")
        print(f"{name}: {len(points)} samples, map and separate unconnected section")


if __name__ == "__main__":
    main()
