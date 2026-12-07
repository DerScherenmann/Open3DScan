//! Decoder for the Orbbec MX6600 16-bit byte-swapped RLE frame format (`3360 x 1200`).

/// Unpacked row stride for `1920x1200` Orbbec RLE laser-mode frames:
/// `1920` (8-bit MSB gray) + `960` (aux/mask) + `480` (2-bit LSBs = 10-bit sensor data).
pub const RLE_ROW_STRIDE_1920: usize = 3360;

/// Decode a 16-bit byte-swapped Orbbec RLE frame into raw unpacked bytes.
/// Stops early if a corrupted stream exceeds `expected_len + 64` bytes.
pub fn decode_rle_bytes(raw: &[u8], expected_len: usize) -> Vec<u8> {
    let n = raw.len() & !1;
    let max_len = expected_len.saturating_add(64);
    let mut out = Vec::with_capacity(expected_len);

    let byte_at = |idx: usize| -> u8 { raw[idx ^ 1] };

    let mut i = 0usize;
    while i < n && out.len() <= max_len {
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
            let take = count.min(max_len.saturating_sub(out.len()) + 1);
            out.resize(out.len() + take, val);
        } else {
            let count = ctrl as usize;
            let avail = (n - i)
                .min(count)
                .min(max_len.saturating_sub(out.len()) + 1);
            for k in 0..avail {
                out.push(byte_at(i + k));
            }
            i += avail;
        }
    }
    out
}

/// The laser MJPG descriptor carries RLE on IR1 and JPEG on IR2 (FW 1.5.7).
/// Select by the JPEG signature, validating dimensions before allocating pixels.
pub fn decode_mjpg_gray(raw: &[u8], width: usize, height: usize) -> Result<Vec<u8>, String> {
    if !raw.starts_with(&[0xff, 0xd8, 0xff]) {
        return extract_gray8_from_rle(raw, width, height);
    }
    if width == 0 || height == 0 || width > 4096 || height > 4096 {
        return Err("unsupported JPEG image dimensions".into());
    }
    use zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions};
    let options = DecoderOptions::default()
        .set_max_width(width)
        .set_max_height(height)
        .jpeg_set_out_colorspace(ColorSpace::Luma);
    let mut decoder = zune_jpeg::JpegDecoder::new_with_options(ZCursor::new(raw), options);
    decoder.decode_headers().map_err(|e| e.to_string())?;
    let info = decoder.info().ok_or("missing JPEG header")?;
    if info.width as usize != width || info.height as usize != height {
        return Err("JPEG dimensions differ from negotiated camera format".into());
    }
    let gray = decoder.decode().map_err(|e| e.to_string())?;
    if gray.len() != width * height {
        return Err("incorrect JPEG pixel count".into());
    }
    Ok(gray)
}

/// Extract an 8-bit greyscale image from an unpacked Orbbec RLE frame (`1920x1200` with
/// stride `3360` or `960x600` with stride `1680`; GREY frames must be decoded by their declared format).
/// Rejects truncated or desynchronized/overshot USB frames that would otherwise render as static.
pub fn extract_gray8_from_rle(raw: &[u8], width: usize, height: usize) -> Result<Vec<u8>, String> {
    if width == 0 || height == 0 || width > 4096 || height > 4096 {
        return Err("unsupported RLE image dimensions".into());
    }
    let row_stride = if width == 1920 {
        RLE_ROW_STRIDE_1920
    } else {
        (width * 7) / 4
    };
    let expected = row_stride * height;
    let total_gray = width * height;
    let n = raw.len() & !1;
    let max_len = expected.saturating_add(64);
    let mut gray = Vec::with_capacity(total_gray);

    let mut i = 0usize;
    let mut decoded = 0usize;
    let mut col = 0usize;

    while i < n && decoded <= max_len {
        let ctrl = raw[i ^ 1];
        i += 1;
        if ctrl == 0 {
            break;
        }
        if (ctrl & 0x80) != 0 {
            let count = (ctrl & 0x7f) as usize;
            if i >= n {
                break;
            }
            let val = raw[i ^ 1];
            i += 1;
            let mut rem = count.min(max_len.saturating_sub(decoded) + 1);
            decoded += rem;
            while rem > 0 {
                if col < width {
                    let take = rem.min(width - col);
                    let cap_left = total_gray.saturating_sub(gray.len());
                    let write = take.min(cap_left);
                    if write > 0 {
                        gray.resize(gray.len() + write, val);
                    }
                    col += take;
                    rem -= take;
                } else {
                    let skip = rem.min(row_stride - col);
                    col += skip;
                    rem -= skip;
                }
                if col == row_stride {
                    col = 0;
                }
            }
        } else {
            let count = ctrl as usize;
            let mut rem = (n - i).min(count).min(max_len.saturating_sub(decoded) + 1);
            decoded += rem;
            while rem > 0 {
                if col < width {
                    let take = rem.min(width - col);
                    let cap_left = total_gray.saturating_sub(gray.len());
                    let write = take.min(cap_left);
                    if write > 0 {
                        let mut k = 0usize;
                        if (i & 1) != 0 {
                            gray.push(raw[i ^ 1]);
                            i += 1;
                            k += 1;
                        }
                        let pair_bytes = (write - k) & !1;
                        if pair_bytes > 0 {
                            let (pairs, _) = raw[i..i + pair_bytes].as_chunks::<2>();
                            for &[b0, b1] in pairs {
                                gray.push(b1);
                                gray.push(b0);
                            }
                            i += pair_bytes;
                            k += pair_bytes;
                        }
                        if k < write {
                            gray.push(raw[i ^ 1]);
                            i += 1;
                        }
                        i += take - write;
                    } else {
                        i += take;
                    }
                    col += take;
                    rem -= take;
                } else {
                    let skip = rem.min(row_stride - col);
                    i += skip;
                    col += skip;
                    rem -= skip;
                }
                if col == row_stride {
                    col = 0;
                }
            }
        }
    }

    if decoded != expected {
        return Err(format!(
            "corrupted/truncated RLE frame: decoded {decoded} bytes, expected exact {expected} ({row_stride}x{height})",
        ));
    }
    Ok(gray)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mjpg_keeps_rle_support_without_using_payload_length_as_a_format_guess() {
        // 224 unpacked bytes = 8 rows at stride 28 for a 16-pixel image.
        let wire = [70, 255, 70, 225, 0, 0];
        assert_eq!(decode_mjpg_gray(&wire, 16, 8).unwrap(), vec![70; 128]);
        assert!(decode_mjpg_gray(&wire[..2], 16, 8).is_err());
    }
    #[test]
    fn mjpg_decodes_synthetic_jpeg_and_rejects_bad_dimensions_and_truncation() {
        let jpeg = include_bytes!("../../tests/data/gray.jpg");
        let gray = decode_mjpg_gray(jpeg, 16, 8).unwrap();
        assert_eq!(gray.len(), 128);
        assert!(gray.iter().all(|&v| v.abs_diff(70) <= 1));
        assert!(decode_mjpg_gray(jpeg, 8, 8).is_err());
        assert!(decode_mjpg_gray(&jpeg[..20], 16, 8).is_err());
    }
    #[test]
    fn decodes_byte_swapped_rle_tokens() {
        // Logical stream: [0x02, 0xAA, 0xBB, 0x84, 0x11, 0x00]
        // 16-bit byte-swapped on the wire: [0xAA, 0x02, 0x84, 0xBB, 0x00, 0x11]
        let wire = [0xAA, 0x02, 0x84, 0xBB, 0x00, 0x11];
        let decoded = decode_rle_bytes(&wire, 6);
        assert_eq!(decoded, vec![0xAA, 0xBB, 0x11, 0x11, 0x11, 0x11]);
    }
}
