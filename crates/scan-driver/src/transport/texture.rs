//! Pulsed white-LED RGB keyframe capture and YUYV 4:2:2 -> RGB8 decoding.
//!
//! Designed for "Blue Laser + Color Texture" scanning: briefly pulses `prop 157` (12 white
//! texture LEDs) while suppressing the blue laser, grabs a clean `1280x800 YUYV` keyframe,
//! and immediately restores `prop 157 = 0` so laser contrast is never degraded.

use std::io;
use std::thread;
use std::time::Duration;

use crate::transport::orbbec_xu::{OrbbecXuClient, PROP_IR_LED_ENABLE, PROP_LASER_ENABLE};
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

    for p in 0..pairs {
        let base = p * 4;
        let y0 = yuyv[base] as i32;
        let u = yuyv[base + 1] as i32 - 128;
        let y1 = yuyv[base + 2] as i32;
        let v = yuyv[base + 3] as i32 - 128;

        let c0 = yuv_to_rgb(y0, u, v);
        let c1 = yuv_to_rgb(y1, u, v);

        let o = p * 6;
        rgb[o] = c0[0];
        rgb[o + 1] = c0[1];
        rgb[o + 2] = c0[2];
        rgb[o + 3] = c1[0];
        rgb[o + 4] = c1[1];
        rgb[o + 5] = c1[2];
    }
    rgb
}

#[inline]
fn yuv_to_rgb(y: i32, u: i32, v: i32) -> [u8; 3] {
    let c = (y - 16).max(0);
    let r = (298 * c + 409 * v + 128) >> 8;
    let g = (298 * c - 100 * u - 208 * v + 128) >> 8;
    let b = (298 * c + 516 * u + 128) >> 8;
    [
        r.clamp(0, 255) as u8,
        g.clamp(0, 255) as u8,
        b.clamp(0, 255) as u8,
    ]
}

/// Briefly pulse the 12 white texture LEDs (`prop 157 = 1`) while pausing the blue laser,
/// capture one clean RGB keyframe, and guarantee `prop 157 = 0` afterward.
pub fn capture_pulsed_rgb_keyframe(
    xu: &OrbbecXuClient<'_>,
    rgb_cam: &V4l2Camera,
    width: u32,
    height: u32,
    restore_laser_after: bool,
) -> io::Result<RgbKeyframe> {
    let fmt = rgb_cam.set_format(width, height, FOURCC_YUYV)?;

    // Suppress blue laser during RGB exposure so texture is color-accurate, pulse white LEDs
    let _ = xu.set_int(PROP_LASER_ENABLE, 0);
    let _ = xu.set_int(PROP_IR_LED_ENABLE, 1);
    thread::sleep(Duration::from_millis(35));

    // Grab 2 frames (frame 0 may be pre-pulse; frame 1 is cleanly white-lit)
    let capture_res = rgb_cam.capture_frames(2);

    // Always turn white LEDs off immediately and restore laser if requested
    let _ = xu.set_int(PROP_IR_LED_ENABLE, 0);
    if restore_laser_after {
        let _ = xu.set_int(PROP_LASER_ENABLE, 1);
    }

    let frames = capture_res?;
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
