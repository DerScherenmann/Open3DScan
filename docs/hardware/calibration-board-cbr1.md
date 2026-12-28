# Creality High-Precision Calibration Board (`Model: CBR1`)

## Physical Layout
- **Nominal Grid**: `7 × 6` circles on a **30.0 mm** pitch (`x ∈ [0, 180] mm`, `y ∈ [0, 150] mm`).
- **Asymmetric Orientation Cutouts** (38 active fiducial circles total):
  - Row `y = 0 mm`: 7 dots (`x = 0, 30, 60, 90, 120, 150, 180`)
  - Row `y = 30 mm`: 7 dots (`x = 0, 30, 60, 90, 120, 150, 180`)
  - Row `y = 60 mm`: 5 dots (`x = 0, 30, 60, 150, 180` — `90, 120` omitted)
  - Row `y = 90 mm`: 5 dots (`x = 0, 30, 90, 150, 180` — `60, 120` omitted)
  - Row `y = 120 mm`: 7 dots (`x = 0, 30, 60, 90, 120, 150, 180`)
  - Row `y = 150 mm`: 7 dots (`x = 0, 30, 60, 90, 120, 150, 180`)

## QR Code Payload Format
Plain-text, whitespace-separated ASCII tokens (81 tokens total):
1. **Tokens `0..76` (`38 × 2` floats)**: CMM-measured `(x, y)` coordinates in **millimeters** (0.0001 mm precision) for each of the 38 fiducial circle centers in row-major order.
2. **Tokens `76..80` (4 floats)**: Board reference / stereo-scale parameters (approx. `-138.3 mm`, likely 4 corner reference offsets or stereo baseline/scale check values).
3. **Token `80` (string)**: Unique board serial number (e.g. `BCDH...`).

Because each board is individually measured at the factory, scanning the QR code supplies sub-micron ground-truth 2D/3D target coordinates (`z = 0`) for intrinsic + stereo extrinsic + laser-plane bundle adjustment.

## Wizard raw archive

The guided wizard saves each accepted manual or automatic pose before marking its slot complete, independently of the Studio capture profile. This is not a continuous recording: preview, rejected frames and Quick Health Check do not produce pose files. The wizard shows the session directory under `$XDG_DATA_HOME/open3dscan/calibration-captures/` (default `~/.local/share/open3dscan/calibration-captures/`). The directory contains scanner and board identifiers and camera data; keep it private.

- `pose-SS-RRRR.raptor-raw`: sealed, checksummed `RawWriter` recording of the exact IR1 and IR2 transport payloads selected for this pose. Includes per-camera sequences and timing, factory calibration blobs and the effective `ACTCAL01` snapshot. Use `RawReader` and `CaptureConfig::decode`; `context` is UTF-8 JSON with schema `CBR1-POSE-1`.
- `session` contains scanner/driver, board serial, measured coordinates, reference values and requested gain/laser power. Exposure is a requested setting, not a sensor-confirmed timestamp. `dots` entries contain `[index, board_mm, ir1_cal_uv, ir2_cal_uv]`. `samples` stores **all** laser observations as `[plane_index, ir1_cal_uv, ir2_cal_uv, ir1_ray, glass_point_ir1_mm, board_xy_mm, plane_signed_error_mm, depth_signed_error_mm]`; select every `solver_stride`-th sample starting at zero to reproduce the solver subset.
- `current.json`: nine active slot filenames or null. Retakes create new files. Clearing slots or resetting changes the index without deleting earlier measurements. `solve-RRRR.json` records the input selection and stereo-refinement flag for each solve attempt, not a success or activation verdict.

Preserve the entire directory for offline analysis. The separate `.cal` result cannot restore images from older sessions. Missing original buffers or failed writes are reported instead of accepting an unarchived pose. Calibration activation is still a separate action.

## Review and retake

Use **Letzten RAW-Satz prüfen** to re-evaluate the latest complete nine-pose set for this scanner and board without starting the emitters. This read-only analysis uses factory stereo. The final table compares laser depth RMS on the solver samples for each pose, not the entire unthinned stripe set. Yellow identifies the highest new RMS and clipping above 10% in either camera; it is not a safety-gate verdict.

Select **Position wiederholen** for the highest RMS or **Neu aufnehmen** on any row. Confirm **Kamera und Laser starten** only with the board ready. The wizard checks device identity, board coordinates and factory calibration before streaming, copies the eight retained RAW files into a new session and leaves the original set untouched. After the missing pose is captured the full set is solved again. Review the validation report before explicitly activating a replacement.
