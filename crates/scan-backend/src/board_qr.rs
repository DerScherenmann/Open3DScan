//! QR reading only: never write configuration or start a scanner session.
use scan_driver::v4l2::{FOURCC_MJPG, FOURCC_YUYV, StreamFormat};
pub use scan_driver::webcam::{Webcam, list as webcams};
use std::{io::Cursor, path::Path, sync::atomic::AtomicBool, time::Instant};

fn luma(fmt: StreamFormat, bytes: &[u8]) -> Option<GrayImage> {
    if !(1..=1920).contains(&fmt.width) || !(1..=1200).contains(&fmt.height) {
        return None;
    }
    match fmt.pixelformat {
        FOURCC_MJPG => {
            let mut reader = ImageReader::with_format(Cursor::new(bytes), image::ImageFormat::Jpeg);
            let mut limits = Limits::default();
            limits.max_image_width = Some(fmt.width);
            limits.max_image_height = Some(fmt.height);
            reader.limits(limits);
            Some(reader.decode().ok()?.into_luma8())
        }
        FOURCC_YUYV => {
            let stride = fmt.bytesperline.max(2 * fmt.width) as usize;
            let rows = bytes.get(..stride.checked_mul(fmt.height as usize)?)?;
            Some(GrayImage::from_fn(fmt.width, fmt.height, |x, y| {
                image::Luma([rows[y as usize * stride + 2 * x as usize]])
            }))
        }
        _ => None,
    }
}

pub fn camera(
    device: &Webcam,
    stop: &AtomicBool,
    deadline: Instant,
) -> std::io::Result<Option<String>> {
    let mut found = None;
    device.read_until(stop, deadline, |frame| {
        found = luma(frame.format, &frame.data).and_then(|gray| decode(&gray));
        found.is_some()
    })?;
    Ok(found)
}

use image::{GrayImage, ImageReader, Limits};

fn decode(gray: &GrayImage) -> Option<String> {
    let symbol = rxing::helpers::detect_in_luma_slice(
        gray,
        gray.width(),
        gray.height(),
        Some(rxing::BarcodeFormat::QR_CODE),
    )
    .ok()?;
    let text = symbol.getText();
    let board = scan_cal::CalibrationBoard::from_qr_payload(text).ok()?;
    board
        .points_mm
        .iter()
        .flatten()
        .chain(&board.reference_values)
        .all(|n| n.is_finite())
        .then(|| text.trim().to_owned())
}

pub fn photo(path: &Path) -> Option<String> {
    if !path.is_file() || path.metadata().ok()?.len() > 32 * 1024 * 1024 {
        return None;
    }
    let mut reader = ImageReader::open(path).ok()?.with_guessed_format().ok()?;
    let mut limits = Limits::default();
    limits.max_image_width = Some(8192);
    limits.max_image_height = Some(8192);
    limits.max_alloc = Some(160 * 1024 * 1024);
    reader.limits(limits);
    let gray = reader.decode().ok()?.into_luma8();
    if gray.width().min(gray.height()) < 64 {
        return None;
    }
    // Reducing high-resolution photos also helps isolate the dense plate symbol from small labels.
    let small = image::imageops::thumbnail(&gray, gray.width() / 2, gray.height() / 2);
    decode(&small).or_else(|| decode(&gray))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn padded_camera_rows_and_short_buffers() {
        let format = scan_driver::v4l2::StreamFormat {
            width: 2,
            height: 2,
            pixelformat: scan_driver::v4l2::FOURCC_YUYV,
            bytesperline: 6,
            sizeimage: 12,
        };
        assert!(luma(format, &[1, 2]).is_none());
        let frame = luma(format, &[1, 0, 2, 0, 9, 9, 3, 0, 4, 0, 9, 9]).unwrap();
        assert_eq!(frame.into_raw(), [1, 2, 3, 4]);
    }

    #[test]
    #[ignore = "requires local calibration photo"]
    fn original_plate_photo() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../docs/calibration/20261206_185855.jpg");
        let text = photo(&path).expect("CBR1 code not read");
        assert!(scan_cal::CalibrationBoard::from_qr_payload(&text).is_ok());
        // Simulate the same plate framed in both supported UVC formats.
        let crop = image::open(path)
            .unwrap()
            .crop_imm(420, 1010, 900, 1030)
            .into_luma8();
        let mut bytes = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut bytes, 90)
            .encode_image(&crop)
            .unwrap();
        let fmt = StreamFormat {
            width: 900,
            height: 1030,
            pixelformat: FOURCC_MJPG,
            bytesperline: 0,
            sizeimage: bytes.len() as u32,
        };
        assert!(decode(&luma(fmt, &bytes).unwrap()).as_ref() == Some(&text));
        let packed = crop
            .as_raw()
            .iter()
            .flat_map(|&y| [y, 128])
            .collect::<Vec<_>>();
        assert!(
            decode(
                &luma(
                    StreamFormat {
                        pixelformat: FOURCC_YUYV,
                        ..fmt
                    },
                    &packed
                )
                .unwrap()
            )
            .as_ref()
                == Some(&text)
        );
    }
}
