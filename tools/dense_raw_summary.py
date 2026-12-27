#!/usr/bin/env python3
"""Summarize actual dense cases, provenance and measured per-process resources."""

import argparse
import csv
import hashlib
import json
from pathlib import Path


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def resources(path):
    result = {}
    for line in path.read_text().splitlines():
        label = line.strip()
        if label.startswith("Elapsed (wall clock) time"):
            parts = label.rsplit(": ", 1)[1].split(":")
            seconds = 0.0
            for part in parts:
                seconds = seconds * 60.0 + float(part)
            result["wall_seconds"] = seconds
        elif label.startswith("Maximum resident set size"):
            result["peak_rss_kib"] = int(label.rsplit(":", 1)[1])
        elif label.startswith("Exit status"):
            result["exit_code"] = int(label.rsplit(":", 1)[1])
    if set(result) != {"wall_seconds", "peak_rss_kib", "exit_code"}:
        raise ValueError(f"Incomplete resource measurements: {path}")
    if result["exit_code"] != 0:
        raise ValueError(f"Failed case, not a successful measurement: {path}")
    return result


def raw_manifest(path):
    values = {}
    for line in path.read_text().splitlines():
        value, name = line.split(maxsplit=1)
        if len(value) != 64 or any(c not in "0123456789abcdef" for c in value):
            raise ValueError(f"Invalid SHA-256 manifest entry: {name}")
        values[Path(name.lstrip("*"))] = value
    return values


def geometry_identity(path):
    value = hashlib.sha256()
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            value.update((",".join(row[key] for key in (
                "segment", "sequence", "u_mm", "v_mm", "height_mm")) + "\n").encode())
    return value.hexdigest()


def summarize(root, manifest, binary, source_commit, expected):
    raw = raw_manifest(manifest)
    rows = []
    details = []
    seen = set()
    geometry_by_capture = {}
    binary_hash = digest(binary)
    for folder in sorted(root.glob("capture-*")):
        if not folder.is_dir():
            continue
        selection_path = folder / "selection.json"
        selection = json.loads(selection_path.read_text())
        capture = folder.name.split("-", 2)[1]
        normal = selection["normal_method"]
        matches = [(path, value) for path, value in raw.items()
                   if path.name.endswith("-" + capture + ".raptor-raw")]
        if len(matches) != 1:
            raise ValueError(f"Expected exactly one original Raw identity for {capture}")
        raw_path, raw_hash = matches[0]
        provenance = {
            "capture": capture, "normal_method": normal,
            "raw_name": raw_path.name, "raw_sha256": raw_hash,
            "cache_sha256": selection["cache_sha256"],
            "selection_sha256": digest(folder / "selection.bin")
                if (folder / "selection.bin").exists() else None,
            "geometry_selection_sha256": geometry_identity(folder / "selected-points.csv")
                if (folder / "selected-points.csv").exists() else None,
            "benchmark_binary_sha256": binary_hash,
            "benchmark_source_commit": source_commit,
        }
        identity = provenance["geometry_selection_sha256"]
        if identity is not None:
            previous = geometry_by_capture.setdefault(capture, identity)
            if identity != previous:
                raise ValueError(f"Normal variants changed geometry selection for {capture}")
        for path in sorted(folder.glob("*.json")):
            case = json.loads(path.read_text())
            if "case" not in case:
                continue
            key = (capture, normal, case["case"])
            if key in seen:
                raise ValueError(f"Duplicate case identity: {key}")
            seen.add(key)
            if case["selected_points"] != selection["selected_points"]:
                raise ValueError(f"Case point support differs from selection: {path}")
            if case["frames"] != selection["selected_frames"]:
                raise ValueError(f"Case frame support differs from selection: {path}")
            timing = resources(folder / (case["case"] + "-time-v.txt"))
            row = {**provenance, **case, **timing}
            if "roi_half_mm" in selection:
                area = (2 * float(selection["roi_half_mm"])) ** 2
                if area <= 0:
                    raise ValueError(f"Invalid ROI area: {selection_path}")
                row["roi_area_mm2"] = area
                row["input_samples_per_roi_mm2"] = case["selected_points"] / area
                row["triangles_per_roi_mm2"] = case["triangles"] / area
                if "vertices" in case:
                    row["vertices_per_roi_mm2"] = case["vertices"] / area
                if "coverage_bin_mm" in case:
                    cell_area = float(case["coverage_bin_mm"]) ** 2
                    row["measured_input_cell_area_mm2"] = case["measured_support_cells"] * cell_area
                    row["measured_input_area_fraction_of_roi"] = row["measured_input_cell_area_mm2"] / area
                    row["covered_measured_cell_area_mm2"] = case["covered_measured_cells"] * cell_area
                row["density_semantics"] = "retained samples across original frame groups; not independent measurements"
            rows.append(row)
            details.append({"case_file": str(path), "selection": selection, **row})
    if len(rows) != expected:
        raise ValueError(f"Expected {expected} unique completed cases, found {len(rows)}")
    return {
        "completed_cases": len(rows),
        "source_identity_note": "Benchmark source revision and binary hash are explicit; "
            "this does not certify a clean full-workspace build.",
        "rows": rows, "details": details,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--raw-manifest", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--source-commit", required=True)
    parser.add_argument("--expected-cases", type=int, required=True)
    args = parser.parse_args()
    try:
        result = summarize(args.root, args.raw_manifest, args.binary,
                           args.source_commit, args.expected_cases)
        text = json.dumps(result, indent=2, allow_nan=False)
        (args.root / "summary.json").write_text(text + "\n")
        columns = list(dict.fromkeys(key for row in result["rows"] for key in row))
        with (args.root / "summary.csv").open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=columns)
            writer.writeheader()
            for row in result["rows"]:
                writer.writerow({key: json.dumps(value) if isinstance(value, (list, dict))
                                 else value for key, value in row.items()})
        print(f"Verified {result['completed_cases']} unique successful cases with resources/provenance")
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(1, f"dense summary: {exc}\n")


if __name__ == "__main__":
    main()
