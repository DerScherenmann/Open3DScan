"""Synthetic regression gates for complete, unique benchmark resource summaries."""

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPT = Path(__file__).with_name("dense_raw_summary.py")


class SummaryCliTests(unittest.TestCase):
    def fixture(self, root):
        folder = root / "capture-111"
        folder.mkdir()
        (folder / "selection.json").write_text(json.dumps({
            "cache_sha256": "a" * 64, "normal_method": "live",
            "selected_points": 3, "selected_frames": 2, "roi_half_mm": 1,
        }))
        case = {"case": "r020", "voxel_mm": 0.2, "selected_points": 3,
                "frames": 2, "triangles": 1, "covered_measured_fraction": 0.5,
                "median_centered_rms_mm": 0.1}
        (folder / "r020.json").write_text(json.dumps(case))
        (folder / "r020-time-v.txt").write_text(
            "Elapsed (wall clock) time (h:mm:ss or m:ss): 0:01.00\n"
            "Maximum resident set size (kbytes): 1234\nExit status: 0\n")
        manifest = root / "SHA256SUMS"
        manifest.write_text("b" * 64 + "  /synthetic/capture-fixture-111.raptor-raw\n")
        binary = root / "synthetic-binary"
        binary.write_bytes(b"not an executable; identity fixture only")
        return folder, manifest, binary

    def run_summary(self, root, manifest, binary):
        return subprocess.run([
            sys.executable, str(SCRIPT), str(root), "--raw-manifest", str(manifest),
            "--binary", str(binary), "--source-commit", "synthetic-source",
            "--expected-cases", "1",
        ], capture_output=True, text=True)

    def test_summary_has_actual_resources_and_raw_provenance(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _, manifest, binary = self.fixture(root)
            result = self.run_summary(root, manifest, binary)
            self.assertEqual(result.returncode, 0, result.stderr)
            with (root / "summary.csv").open(newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["wall_seconds"], "1.0")
            self.assertEqual(rows[0]["peak_rss_kib"], "1234")
            self.assertEqual(rows[0]["raw_sha256"], "b" * 64)
            self.assertEqual(float(rows[0]["input_samples_per_roi_mm2"]), 3 / (2 * 1) ** 2)

    def test_duplicate_case_is_rejected_not_silently_counted_twice(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder, manifest, binary = self.fixture(root)
            (folder / "duplicate.json").write_bytes((folder / "r020.json").read_bytes())
            result = self.run_summary(root, manifest, binary)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("duplicate", result.stderr.lower())


if __name__ == "__main__":
    unittest.main()
