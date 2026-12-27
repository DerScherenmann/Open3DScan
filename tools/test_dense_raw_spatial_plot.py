"""Synthetic CLI regressions for scientific plotting, without sensor fixtures."""

import csv
import pathlib
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET


SCRIPT = pathlib.Path(__file__).with_name("dense_raw_spatial_plot.py")
SOURCES = (
    ("measured", "capture-20931299862/selected-points.csv"),
    ("r020", "capture-20931299862/r020-surface.csv"),
    ("r050", "capture-20931299862/r050-surface.csv"),
    ("normal6", "capture-20931299862-estimate6/r020-surface.csv"),
    ("normal12", "capture-20931299862-estimate12/r020-surface.csv"),
)
NS = {"s": "http://www.w3.org/2000/svg"}


class ScientificPlotCliTests(unittest.TestCase):
    def test_sections_do_not_connect_unsorted_samples_or_missing_support(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            # Unsorted disjoint supports: a connecting line would invent geometry.
            samples = [(20, 0, 0.2), (-20, 0, -0.2), (0, 10, 0.1)]
            for _, relative in SOURCES:
                path = root / relative
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open("w", newline="") as handle:
                    writer = csv.writer(handle)
                    writer.writerow(["u_mm", "v_mm", "height_mm"])
                    writer.writerows(samples)
            subprocess.run([sys.executable, str(SCRIPT), str(root)], check=True)
            for name, _ in SOURCES:
                section = root / "plots" / (name + "-section.svg")
                self.assertTrue(section.is_file(), "section must have its own axes/panel")
                doc = ET.parse(section)
                self.assertEqual(doc.findall(".//s:polyline", NS), [])
                marks = [x for x in doc.findall(".//s:circle", NS)
                         if x.attrib.get("class") == "section-sample"]
                self.assertEqual(len(marks), 2)
                plot = ET.parse(root / "plots" / (name + ".svg"))
                self.assertTrue(plot.findall(".//s:linearGradient", NS),
                                "legend must represent the actual signed colour scale")
                self.assertEqual(plot.findall(".//s:polyline", NS), [])


if __name__ == "__main__":
    unittest.main()
