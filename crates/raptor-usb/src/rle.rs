//! Decoder for the Orbbec MX6600 16-bit byte-swapped RLE frame format (`3360 x 1200`).

/// Unpacked row stride for `1920x1200` Orbbec RLE laser-mode frames:
/// `1920` (8-bit MSB gray) + `960` (aux/mask) + `480` (2-bit LSBs = 10-bit sensor data).
pub const RLE_ROW_STRIDE_1920: usize = 3360;

/// Decode a 16-bit byte-swapped Orbbec RLE frame into raw unpacked bytes.
pub fn decode_rle_bytes(raw: &[u8], expected_len: usize) -> Vec<u8> {
    let n = raw.len() & !1;
    let mut out = Vec::with_capacity(expected_len);

    let byte_at = |idx: usize| -> u8 { raw[idx ^ 1] };

    let mut i = 0usize;
    while i < n {
        let ctrl = byte_at(i);
        i += 1;
        if ctrl == 0 {
            break;
        }
        if (ctrl & 0x80) != 0 {
            let count = (ctrl & 0x7f) as usize;
            if i >= n {
                break;
            }
            let val = byte_at(i);
            i += 1;
            out.resize(out.len() + count, val);
        } else {
            let count = ctrl as usize;
            let avail = (n - i).min(count);
            for k in 0..avail {
                out.push(byte_at(i + k));
            }
            i += avail;
        }
    }
    out
}

/// Extract the `1920x1200` 8-bit greyscale image from an unpacked `3360x1200` Orbbec RLE frame.
pub fn extract_gray8_from_rle(raw: &[u8], width: usize, height: usize) -> Result<Vec<u8>, String> {
    let expected = RLE_ROW_STRIDE_1920 * height;
    let unpacked = decode_rle_bytes(raw, expected);
    if unpacked.len() < expected {
        return Err(format!(
            "RLE decoded {} bytes, expected at least {expected} ({}x{height})",
            unpacked.len(),
            RLE_ROW_STRIDE_1920
        ));
    }
    let mut gray = Vec::with_capacity(width * height);
    for y in 0..height {
        let row_start = y * RLE_ROW_STRIDE_1920;
        gray.extend_from_slice(&unpacked[row_start..row_start + width]);
    }
    Ok(gray)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_byte_swapped_rle_tokens() {
        // Logical stream: [0x02, 0xAA, 0xBB, 0x84, 0x11, 0x00]
        // 16-bit byte-swapped on the wire: [0xAA, 0x02, 0x84, 0xBB, 0x00, 0x11]
        let wire = [0xAA, 0x02, 0x84, 0xBB, 0x00, 0x11];
        let decoded = decode_rle_bytes(&wire, 6);
        assert_eq!(decoded, vec![0xAA, 0xBB, 0x11, 0x11, 0x11, 0x11]);
    }
}
