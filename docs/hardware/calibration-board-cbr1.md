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
