//! Ambient-light RGB keyframe capture and YUYV 4:2:2 -> RGB8 decoding.
//!
//! Illumination evidence (live emitter probes, 2026-12-08, FW 1.5.7):
//! - props 192/239 (written by the official app during ~430 ms capture events)
//!   produce NO visible emission on this firmware — accepted but inert; likely
//!   laser/projector current control. Not used for illumination here.
//! - prop 157 (flood) DOES reach the RGB camera (+4.9 mean brightness over
//!   ambient), but writing it after the sync config (prop 5) is applied is
//!   destructive to the blue laser: 157=0 permanently collapses laser output to
//!   ~10% (live L2/L6), 157=0 + 3=0 kills projection outright (M1/M3), and a
//!   157 pulse (1 -> hold -> 0) kills it even harder (T2q). The flood therefore
//!   stays at its firmware default (0) for the whole session.
//! - The official CrealityScan app never enables prop 157 (usbmon trace
//!   2026-12-06): it captures RGB keyframes under ambient light. We do the same;
//!   dark rooms yield dark keyframes (accepted limitation — the firmware offers
//!   no safe mid-session white fill).
//!
//! The blue laser (prop 158) is left untouched: the official app captures RGB
//! keyframes with the laser pattern on (laser–texture fusion).

use std::io;

use crate::transport::v4l2::{FOURCC_YUYV, V4l2Camera};

#[derive(Debug, Clone)]
pub struct RgbKeyframe {
    pub width: u32,
    pub height: u32,
    pub timestamp_us: i64,
    /// Packed `R, G, B` bytes (`width * height * 3`).
    pub rgb8: Vec<u8>,
}

/// Convert packed `YUYV` (4:2:2, 2 bytes/pixel) into packed `RGB8` (3 bytes/pixel) using BT.601.
pub fn yuyv_to_rgb8(yuyv: &[u8], width: u32, height: u32) -> Vec<u8> {
    let pixels = (width as usize) * (height as usize);
    let mut rgb = vec![0u8; pixels * 3];
    let pairs = (pixels / 2).min(yuyv.len() / 4);

    let (src_chunks, _) = yuyv[..pairs * 4].as_chunks::<4>();
    let (dst_chunks, _) = rgb[..pairs * 6].as_chunks_mut::<6>();
    for (src, dst) in src_chunks.iter().zip(dst_chunks.iter_mut()) {
        let c0 = (src[0] as i32 - 16).max(0) * 298;
        let u = src[1] as i32 - 128;
        let c1 = (src[2] as i32 - 16).max(0) * 298;
        let v = src[3] as i32 - 128;

        let rv = 409 * v + 128;
        let guv = -100 * u - 208 * v + 128;
        let bu = 516 * u + 128;

        dst[0] = ((c0 + rv) >> 8).clamp(0, 255) as u8;
        dst[1] = ((c0 + guv) >> 8).clamp(0, 255) as u8;
        dst[2] = ((c0 + bu) >> 8).clamp(0, 255) as u8;
        dst[3] = ((c1 + rv) >> 8).clamp(0, 255) as u8;
        dst[4] = ((c1 + guv) >> 8).clamp(0, 255) as u8;
        dst[5] = ((c1 + bu) >> 8).clamp(0, 255) as u8;
    }
    rgb
}

/// Capture one ambient-lit `RGB8` keyframe.
///
/// Grabs 3 frames after the format switch (early frames may predate the RGB
/// auto-exposure converging; the last is used). No emitter is touched: prop 157
/// writes after the sync config permanently damage laser output (see module
/// docs), and the official app captures keyframes under ambient light too.
pub fn capture_rgb_keyframe(
    rgb_cam: &V4l2Camera,
    width: u32,
    height: u32,
) -> io::Result<RgbKeyframe> {
    let fmt = rgb_cam.set_format(width, height, FOURCC_YUYV)?;

    let frames = rgb_cam.capture_frames(3)?;
    let frame = frames
        .last()
        .ok_or_else(|| io::Error::other("no RGB frame captured"))?;
    let rgb8 = yuyv_to_rgb8(&frame.data, fmt.width, fmt.height);

    Ok(RgbKeyframe {
        width: fmt.width,
        height: fmt.height,
        timestamp_us: frame.timestamp_us,
        rgb8,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn yuyv_neutral_gray_converts_cleanly() {
        // Y=128, U=128, V=128 -> mid-gray (~130)
        let yuyv = [128u8, 128, 235, 128];
        let rgb = yuyv_to_rgb8(&yuyv, 2, 1);
        assert_eq!(rgb.len(), 6);
        assert!((rgb[0] as i32 - 130).abs() <= 2);
        assert_eq!(rgb[0], rgb[1]);
        assert_eq!(rgb[1], rgb[2]);
        assert!(rgb[3] >= 253 && rgb[4] >= 253 && rgb[5] >= 253);
    }
}
