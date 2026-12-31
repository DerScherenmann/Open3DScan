# Offline temperature and dimensional error — Raptor FW 1.5.9

Scope: `GET_STRUCT_PROP` **1003** (`0x03eb`) only. The observed reader returned
42 bytes: ten complete little-endian `f32` slots followed by two uninterpreted
bytes. Slots 0–5 and 7 varied at idle; 6, 8 and 9 remained zero. These are
slot indices, not verified physical sensor assignments. Do not extrapolate to
another firmware or assign SDK field names. The tool consumes exported CSV,
not wire data. It never contacts hardware or applies a correction.

## Run from the repository root

```sh
python3 tools/thermal_precision.py Raptor-Kanaele.csv
python3 tools/thermal_precision.py Raptor-Kanaele.csv --gauges gauge.csv --reference-mm 100
python3 -B -m unittest discover -s tools -p test_thermal_precision.py
```

Python 3.8+ standard library. JSON goes to stdout. Keep captures and gauge
records outside source control. Use UTF-8 comma-separated files with headers:

```text
seconds,slot_0_C,slot_1_C,slot_2_C,slot_3_C,slot_4_C,slot_5_C,slot_6_C,slot_7_C,slot_8_C,slot_9_C
```

Optional gauge file: `seconds,measured_mm`. Use one positive reference length
(100 mm is an example) and repeated positive measurements of the same feature.
Both files need strictly increasing, nonnegative elapsed seconds with the same
origin and clock. Timestamp the measurement, not export. Keep mode, mounting,
distance and reconstruction settings fixed; record ambient conditions and
repeat across independent warm-up cycles. Analyze distinct runs separately.

## Interpreting the report

- Zero and blank temperatures count as missing for this indoor log format;
  a wholly missing column is listed as disabled, not proof of absent hardware.
  A constant nonzero column stays active. Nonfinite numbers are rejected.
- Missing values split that slot's segments; intervals over `--gap 6` seconds
  split all slots. Each segment reports sample count, extent, extrema and an
  ordinary least squares slope against actual time (°C/min; null for one row).
- Each trailing `--window 300` seconds includes the nearest sample at or before
  its left boundary, with at least three samples in one segment. A pass requires
  absolute slope ≤ `--rate 0.02` °C/min **and** range ≤ `--span 0.5` °C.
  Joint stability requires all active slots; insufficient coverage yields null.
  `first_stable_end_s` is the first passing window end, not a sustained plateau.
  `stable_at_end` tests the final window independently. Defaults are exploratory,
  not manufacturer tolerances or a scanner readiness signal.
- Gauge pairing uses exact samples or linear interpolation between adjacent
  valid samples within the gap limit. No extrapolation. Check paired/unpaired
  counts and temperature span per slot. Each fit pools that slot's valid pairs
  across segments. Error is measured minus reference in mm; mean and sample SD
  describe bias and scatter over the paired observations, including drift.
- With at least three pairs and varying temperature, the separate linear fits
  with intercept report mm/°C and one model-based slope standard error:
  `sqrt(sum(residual²) / ((n − 2) × sum((T − mean(T))²)))`. Otherwise both
  are null. This assumes independent, equal-variance errors and exact predictors.
  Serial correlation, shared time trends, correlated slots, a narrow temperature
  range, clock offsets and gauge expansion can mislead. The SE excludes reference
  and sensor uncertainty; even zero SE does not establish accuracy or causality.

## Evidence from one Raptor-Kanaele.csv run

Default settings: 3,757 samples from 2.001 to 7518.452 s, no gaps over 6 s,
slots 6, 8 and 9 all zero. Slopes below are rounded to five decimal places.

| Slot | Range °C | Full run °C/min | Final window °C/min |
|---:|---:|---:|---:|
| 0 | 31.2–38.7 | 0.04218 | −0.05334 |
| 1 | 30.7–39.3 | 0.04671 | 0.00000 |
| 2 | 31.1–38.4 | 0.04626 | −0.02623 |
| 3 | 32.8–41.2 | 0.04428 | −0.05357 |
| 4 | 30.3–38.0 | 0.04847 | −0.02275 |
| 5 | 30.4–38.1 | 0.04840 | −0.01442 |
| 7 | 30.8–38.7 | 0.04891 | −0.01357 |

The first joint pass ended at 7356.364 s. Only slots 1, 5 and 7 passed at
the end. No gauge series accompanied the log, so this run establishes neither
dimensional drift nor a warm-up prescription. Gauge tests use synthetic data.
