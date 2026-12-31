# Open3DScan Hardware Benchmark Target (`triangle-v1`)

Standardized, support-free 3D-printed target for repeatable cross-device live scanner benchmarking (Tier 3).

## Files

All three variants share the same compact rounded scalene triangle footprint (`44.6 × 39.3 × 18.0 mm`, `~13.2 cm³`, ~15–20 min print, zero supports, smooth 72-segment beveled marker pockets, units in mm):

- `bench-target-v1-6mm.stl` / `.json` (also `bench-target-v1.stl`) — **9 × 6 mm** markers (`6.4 mm` seat × `0.5 mm` deep, 6,958 triangles).
- `bench-target-v1-3mm.stl` / `.json` — **12 × 3 mm** markers (`3.4 mm` seat × `0.4 mm` deep, 9,124 triangles; 3 top + 3 per sloped face).
- `bench-target-v1-mixed.stl` / `.json` — **4 × 6 mm + 5 × 3 mm** mixed markers (6,958 triangles; every view sees both marker diameters).
- `generate_bench_target_v1.py` — zero-dependency Python 3 generator that reproduces all STLs/JSONs and verifies manifold watertightness, pocket clearance, and constellation asymmetry.

## Recommended Print Settings

- **Orientation:** Flat on the triangular base (`Z = 0`), **no supports**.
- **Material:** Matte gray or matte white PLA (avoid glossy or dark black filaments, which reduce blue-laser SNR).
- **Layer height:** `0.2 mm`
- **Infill:** `15%` gyroid (or grid), 3 perimeters.
- **Scale:** `100%` (verify overall width ≈ `44.6 mm`, height `18.0 mm`; prints in ~15–20 min, ~16 g PLA).

## Marker Placement

Apply **9 × 6 mm matte retro-reflective tracking markers** centered inside the 9 smooth beveled circular pockets (`6.4 mm` flat seat × `0.5 mm` deep):

- **Front sloped face:** 2 markers (`id` 1–2)
- **Right sloped face:** 2 markers (`id` 3–4)
- **Left sloped face:** 2 markers (`id` 5–6)
- **Top deck:** 3 markers (`id` 7–9)

Because both the triangle footprint and the pocket layout are strictly asymmetric (minimum pairwise distance-signature separation `0.88 mm` RMS, > 4× Raptor marker noise), Open3DScan uniquely locks the 6-DoF object pose without flip ambiguity.

## Guided Benchmark Path (`waypoints` 1–7)

1. **Start / Front Lock** (`300 mm`, front, `42°` elevation)
2. **Right-Front Sweep** (`300 mm`, `+60°` azimuth, `40°` elevation)
3. **Right-Back Sweep** (`300 mm`, `+135°` azimuth, `45°` elevation)
4. **Left-Back Sweep** (`300 mm`, `-135°` azimuth, `45°` elevation)
5. **Left-Front Sweep** (`300 mm`, `-60°` azimuth, `40°` elevation)
6. **Top Close-Up** (`230 mm`, overhead `78°` elevation)
7. **Loop Closure / Finish** (return to Start / Front Lock)

## Regenerate

```bash
python3 benchmarks/targets/generate_bench_target_v1.py
```
