# CR-Scan Raptor — Orbbec RLE Frame Format (`1920×1200` Laser Mode)

When `Laser Lines Scan` streams `1920×1200` over the UVC `MJPG` descriptor (`fmt_idx=3`, `frm_idx=5`, `max_frame=4,608,000`), the MX6600 ASIC transmits a custom **16-bit byte-swapped RLE** stream (not JPEG).

## 1. Stream Decoding (`OB_FORMAT_RLE`)
1. **16-bit Byte Swap**: Swap every adjacent byte pair `(raw[2k], raw[2k+1]) -> (raw[2k+1], raw[2k])`.
2. **Run-Length Decode** until `0x00` terminator or end of buffer:
   - Control byte `b` with `(b & 0x80) != 0`: repeat the following byte `b & 0x7F` times.
   - Control byte `b` with `(b & 0x80) == 0` and `b > 0`: copy the following `b` literal bytes verbatim.
   - `b == 0x00`: end of RLE payload (followed by zero padding to UVC packet boundary).

## 2. Unpacked Row Layout (`3360 × 1200` = `4,032,000` bytes)
Each of the `1200` rows is `3360` bytes wide:
- `0..1920` (1920 B): **8-bit greyscale IR image** (upper 8 bits of 10-bit sensor pixel).
- `1920..2880` (960 B): Reserved / laser mask region (all `0x00` when laser off).
- `2880..3360` (480 B): **Lower 2 bits per pixel** (`1920 × 2 bits = 480 bytes`) for full 10-bit sensor dynamic range.
