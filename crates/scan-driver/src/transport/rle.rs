//! Decoder for the Orbbec MX6600 16-bit byte-swapped RLE frame format (`3360 x 1200`).

#[path = "../../../scan-io/src/capture_integrity/rle_tokens.rs"]
mod rle_tokens;
pub use rle_tokens::RLE_ROW_STRIDE_1920;
mod recovery;
pub use recovery::{PartialIr1, recover_ir1};

#[test]
fn partial_ir1_stride_four_uses_sensor_coordinates() {
    use scan_cal::triangulate::VerticalStripePeak;
    let mut peaks: Vec<_> = (0..300).map(|i| vec![VerticalStripePeak {
        row: 4*i, subpixel_col: 7.0, peak_intensity: 100,
    }]).collect();
    mask_ir1_gap(&mut peaks, &(384..392));
    assert_eq!(peaks.len(), 300);
    assert_eq!(peaks[95][0].row, 380);
    assert!(peaks[96].is_empty() && peaks[97].is_empty());
    assert_eq!(peaks[98][0].row, 392);
    assert_eq!(peaks.iter().flatten().count(), 298);
}

pub fn mask_ir1_gap(rows: &mut [Vec<scan_cal::triangulate::VerticalStripePeak>], gap: &std::ops::Range<usize>) {
    // Outer indices are sampled rows, not sensor Y. Preserve their correspondence.
    for row in rows {
        row.retain(|peak| !gap.contains(&(peak.row as usize)));
    }
}

/// A marker cut by a missing band is not a valid ellipse centroid.
pub fn outside_gap(blob: &scan_cal::board::DetectedBlob, gap: &std::ops::Range<usize>) -> bool {
    let guard = blob.semi_major_px.max((blob.area_px as f64).sqrt()) + 2.0;
    blob.v + guard < gap.start as f64 || blob.v - guard >= gap.end as f64
}

/// Expand complete tokens up to the diagnostic limit.
pub fn decode_rle_bytes(raw: &[u8], expected_len: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(expected_len);
    let _ = rle_tokens::walk(raw, expected_len.saturating_add(64), |i, value, count| {
        if let Some(val) = value {
            out.resize(out.len() + count, val);
        } else {
            out.extend((i..i + count).map(|k| raw[k ^ 1]));
        }
    });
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
    // The tolerant JPEG decoder can synthesize pixels after an early EOF.
    // Search backwards: EOI is normally last, but UVC may append padding.
    if !raw.windows(2).rev().any(|pair| pair == [0xff, 0xd9]) {
        return Err("truncated JPEG frame: missing EOI".into());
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
    decode_planes::<false>(raw, width, height).map(|(gray, _)| gray)
}

/// Single-pass IR1 decode for live extraction: gray8 and four low-bit pairs
/// per byte, leftmost pixel in bits 7:6. No expanded u16 frame is required.
pub fn extract_gray8_with_low2_from_rle(
    raw: &[u8],
    width: usize,
    height: usize,
) -> Result<(Vec<u8>, Vec<u8>), String> {
    decode_planes::<true>(raw, width, height)
}

/// Decode IR1 in sensor order, one right-aligned 0..=1023 sample per pixel.
pub fn decode_raptor_ir1_10bit(
    raw: &[u8],
    width: usize,
    height: usize,
) -> Result<Vec<u16>, String> {
    let (gray, low) = extract_gray8_with_low2_from_rle(raw, width, height)?;
    Ok(gray
        .iter()
        .enumerate()
        .map(|(i, &v)| (u16::from(v) << 2) | u16::from((low[i / 4] >> (6 - 2 * (i % 4))) & 3))
        .collect())
}

fn decode_planes<const LOW: bool>(
    raw: &[u8],
    width: usize,
    height: usize,
) -> Result<(Vec<u8>, Vec<u8>), String> {
    if LOW && !width.is_multiple_of(4) {
        return Err("IR1 low bits require four-pixel groups".into());
    }
    if width == 0 || height == 0 || width > 4096 || height > 4096 {
        return Err("unsupported RLE image dimensions".into());
    }
    let row_stride = if width == 1920 {
        RLE_ROW_STRIDE_1920
    } else {
        (width * 7) / 4
    };
    let expected = row_stride * height;
    // Every complete token costs at least two bytes and expands to at most 127.
    // Reject impossible payloads before allocating a full image; still walk all
    // candidates, even when their length exactly matches this lower bound.
    let minimum = 2 * expected.div_ceil(127);
    if raw.len() < minimum {
        return Err(format!(
            "corrupted/truncated RLE frame: {} wire bytes, minimum {minimum} for {expected} unpacked bytes",
            raw.len()
        ));
    }
    let total_gray = width * height;
    let mut gray = Vec::with_capacity(total_gray);
    let mut low = Vec::with_capacity(if LOW { total_gray / 4 } else { 0 });
    let mut col = 0;
    let result = rle_tokens::walk(raw, expected, |mut i, value, mut rem| {
        while rem > 0 {
            let take = rem.min(row_stride - col);
            let write = take.min(width.saturating_sub(col));
            if write > 0 {
                if let Some(val) = value {
                    gray.resize(gray.len() + write, val);
                } else {
                    let mut pos = i;
                    let mut k = 0usize;
                    if (pos & 1) != 0 {
                        gray.push(raw[pos ^ 1]);
                        pos += 1;
                        k += 1;
                    }
                    let pair_bytes = (write - k) & !1;
                    if pair_bytes > 0 {
                        let (pairs, _) = raw[pos..pos + pair_bytes].as_chunks::<2>();
                        for &[b0, b1] in pairs {
                            gray.push(b1);
                            gray.push(b0);
                        }
                        pos += pair_bytes;
                        k += pair_bytes;
                    }
                    if k < write {
                        gray.push(raw[pos ^ 1]);
                    }
                }
            }
            if LOW {
                let skip = (row_stride - width / 4).saturating_sub(col);
                if skip < take {
                    if let Some(val) = value {
                        low.resize(low.len() + take - skip, val);
                    } else {
                        low.extend((i + skip..i + take).map(|k| raw[k ^ 1]));
                    }
                }
            }
            i += take;
            col += take;
            rem -= take;
            if col == row_stride {
                col = 0;
            }
        }
    });
    result.map_err(|decoded| {
        let mut message = format!("corrupted/truncated RLE frame: decoded {decoded} bytes, expected exact {expected} ({row_stride}x{height})");
        if (width, height) == (1920, 1200)
            && let Some((start, offset)) = repeated_span(raw)
        {
            message.push_str(&format!("; repeat256={start}+{offset}"));
        }
        message
    })?;
    Ok((gray, low))
}

/// Diagnostic only: a repeated, non-periodic span in the original wire order.
/// Never use this heuristic to accept, repair or reject an image.
fn repeated_span(raw: &[u8]) -> Option<(usize, usize)> {
    for offset in [12_276, 24_552] {
        let Some(tail) = raw.get(offset..) else {
            continue;
        };
        for start in (0..tail.len().saturating_sub(255)).step_by(64) {
            let a = &raw[start..start + 256];
            if a == &tail[start..start + 256]
                && ![1, 2, 4, 8, 16, 32, 64, 128]
                    .into_iter()
                    .any(|d| a[d..] == a[..256 - d])
                && a.windows(2).filter(|w| w[0] != w[1]).count() >= 128
            {
                return Some((start, offset));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ir1_10bit_skips_aux_and_unpacks_msb_first_across_rows() {
        // Literal row followed by a run covering all three planes.
        let wire = [0, 7, 128, 1, 0xaa, 255, 0x1b, 0xbb, 0xe4, 0x87];
        let pixels = decode_raptor_ir1_10bit(&wire, 4, 2).unwrap();
        assert_eq!(pixels, [0, 5, 514, 1023, 915, 914, 913, 912]);
        let (gray, low) = extract_gray8_with_low2_from_rle(&wire, 4, 2).unwrap();
        assert_eq!(gray, extract_gray8_from_rle(&wire, 4, 2).unwrap());
        assert_eq!(low, [0x1b, 0xe4]);
        assert!(decode_raptor_ir1_10bit(&wire[..8], 4, 2).is_err());
        assert!(decode_raptor_ir1_10bit(&wire, 4, 1).is_err());
        assert!(decode_raptor_ir1_10bit(&[1, 0x83], 2, 1).is_err());
    }

    #[test]
    fn repeated_payload_hint_does_not_replace_validation() {
        let mut wire = vec![0; 65_000];
        let decode = |bytes: &[u8]| extract_gray8_from_rle(bytes, 1920, 1200).unwrap_err();
        assert!(!decode(&wire).contains("repeat256"));
        for shift in [12_276, 24_552] {
            wire.fill(0);
            for i in 0..256 {
                wire[64 + i] = i as u8;
            }
            wire.copy_within(64..320, 64 + shift);
            wire[shift + 63] = 1; // No matching window starting before 64.
            let error = decode(&wire);
            assert!(error.contains(&format!("repeat256=64+{shift}")), "{error}");
            wire[shift + 200] ^= 1;
            assert!(!decode(&wire).contains("repeat256"));
        }
    }

    #[test]
    fn impossible_rle_size_is_distinguished_from_a_bad_token() {
        // Even a buffer consisting entirely of maximum-length runs is too short.
        let short = [70, 255].repeat(36_646 / 2);
        let error = extract_gray8_from_rle(&short, 1920, 1200).unwrap_err();
        assert!(error.contains("36646 wire bytes, minimum 63498"), "{error}");

        // Exactly two runs can cover 224 bytes; length alone never proves validity.
        assert_eq!(
            extract_gray8_from_rle(&[70, 255, 70, 225], 16, 8).unwrap(),
            vec![70; 128]
        );
        assert!(extract_gray8_from_rle(&[70, 255, 70, 224], 16, 8).is_err());
    }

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
        assert!(decode_mjpg_gray(&jpeg[..jpeg.len() - 2], 16, 8).is_err());
    }
    #[test]
    fn decodes_byte_swapped_rle_tokens() {
        // Logical stream: [0x02, 0xAA, 0xBB, 0x84, 0x11, 0x00]
        // 16-bit byte-swapped on the wire: [0xAA, 0x02, 0x84, 0xBB, 0x00, 0x11]
        let wire = [0xAA, 0x02, 0x84, 0xBB, 0x00, 0x11];
        let decoded = decode_rle_bytes(&wire, 6);
        assert_eq!(decoded, vec![0xAA, 0xBB, 0x11, 0x11, 0x11, 0x11]);
    }

    #[test]
    fn literal_must_be_complete_even_when_available_bytes_fill_last_row() {
        // Logical [8,1,2,3,4,5,6,7]: stride 7 is filled but token is short.
        assert!(extract_gray8_from_rle(&[1, 8, 3, 2, 5, 4, 7, 6], 4, 1).is_err());
        assert_eq!(
            extract_gray8_from_rle(&[1, 7, 3, 2, 5, 4, 7, 6], 4, 1).unwrap(),
            [1, 2, 3, 4]
        );
    }
}
