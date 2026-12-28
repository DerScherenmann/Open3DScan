//! Shared by scan-driver and scan-io via #[path]; no decoder dependencies.

/// Unpacked row stride for `1920x1200` Orbbec RLE laser-mode frames:
/// `1920` (8-bit MSB gray) + `960` (aux/mask) + `480` (2-bit LSBs = 10-bit sensor data).
pub const RLE_ROW_STRIDE_1920: usize = 3360;

/// Visit complete tokens in logical (word-swapped) order. The callback gets
/// the source offset, run value (None for literals) and expanded count.
/// Return the logical padding offset, or expanded byte count on error.
#[inline]
pub fn walk(
    raw: &[u8],
    expected: usize,
    mut visit: impl FnMut(usize, Option<u8>, usize),
) -> Result<usize, usize> {
    if !raw.len().is_multiple_of(2) {
        return Err(0);
    }
    let mut i = 0;
    let mut decoded = 0;
    while i < raw.len() {
        let ctrl = raw[i ^ 1];
        if ctrl == 0 {
            break;
        }
        i += 1;
        let count = usize::from(ctrl & 0x7f);
        let run = ctrl & 0x80 != 0;
        let consumed = if run { 1 } else { count };
        if count == 0 || consumed > raw.len() - i {
            return Err(decoded);
        }
        if count > expected - decoded {
            return Err(decoded.saturating_add(count));
        }
        visit(i, run.then(|| raw[i ^ 1]), count);
        decoded += count;
        i += consumed;
    }
    if decoded == expected {
        Ok(i)
    } else {
        Err(decoded)
    }
}
