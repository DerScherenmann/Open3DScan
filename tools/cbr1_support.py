"""Spatial coverage of fixed replay controls; not solver fit support or accuracy."""

import argparse
import csv
import math
from collections import defaultdict


def coverage(rows):
    controls = defaultdict(list)
    cases = defaultdict(list)
    for r in rows:
        if r["kind"] != "both" or r["same_pair"] != 1:
            continue
        if abs(r["error"]) <= 1:
            controls[r["line"]].append(r)
        elif abs(r["error"]) > 10 and abs(r["dz"]) <= 1:
            cases[r["pose"], r["line"]].append(r)

    def distance(a, b):
        limits = (("primary_u", 100), ("row", 100), ("board_z_mm", 25))
        offsets = [abs(a[k] - b[k]) / bound for k, bound in limits]
        return max(offsets) if all(map(math.isfinite, offsets)) else math.inf

    result = {}
    for (pose, line), points in cases.items():
        other = [b for b in controls[line] if b["pose"] != pose]
        nearest = [min((distance(a, b) for b in other), default=math.inf) for a in points]
        hits = [sum(d <= scale for d in nearest) for scale in (0.5, 1, 2)]
        result[pose, line] = [len(points), *hits]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path")
    with open(parser.parse_args().csv_path, newline="", encoding="utf-8") as f:
        report = coverage({k: v if k == "kind" else float(v) for k, v in row.items()}
                          for row in csv.DictReader(f))
    print("pose,line,cases,50px_12.5mm,100px_25mm,200px_50mm")
    for (pose, line), counts in sorted(report.items()):
        print(int(pose), int(line), *counts, sep=",")
