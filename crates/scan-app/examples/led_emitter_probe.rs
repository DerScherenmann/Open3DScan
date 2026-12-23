//! Which emitters actually fire? Brightness comparison on IR1 and RGB cameras
//! for: ambient, prop 157 (IR flood), prop 192=4+239=1 (official "white" pair),
//! and the 192/239 pair tested in each work mode.
//!
//! Usage: led_emitter_probe   (scanner connected; pulses LEDs < 10 s)
use scan_driver::orbbec_xu::{
    OrbbecXuClient, WorkMode, PROP_IR_LED_ENABLE, PROP_AUX_ENABLE, PROP_AUX_LEVEL,
};
use scan_driver::v4l2::{FOURCC_GREY, FOURCC_YUYV, V4l2Camera};
use scan_driver::xu::XuHandle;
use scan_driver::{CameraRole, ScannerRegistry};
use std::time::Duration;

fn gray_mean(data: &[u8]) -> f64 {
    if data.is_empty() {
        return 0.0;
    }
    data.iter().map(|&b| b as u64).sum::<u64>() as f64 / data.len() as f64
}

fn rgb_mean(data: &[u8], w: u32, h: u32) -> f64 {
    let rgb = scan_driver::texture::yuyv_to_rgb8(data, w, h);
    if rgb.is_empty() {
        return 0.0;
    }
    let mut sum = 0u64;
    for px in rgb.as_chunks::<3>().0 {
        sum += (px[0] as u64 + px[1] as u64 + px[2] as u64) / 3;
    }
    sum as f64 / (rgb.len() / 3) as f64
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = registry
        .discover_all()?
        .first()
        .ok_or("no scanner connected")?
        .clone();
    let ir1_path = dev.camera(CameraRole::Ir1).unwrap().dev_path.clone();
    let rgb_path = dev.camera(CameraRole::Rgb).unwrap().dev_path.clone();

    let xu_handle = XuHandle::open(&ir1_path)?;
    let xu = OrbbecXuClient::new(&xu_handle);
    let ir1 = V4l2Camera::open(&ir1_path)?;
    let rgb = V4l2Camera::open(&rgb_path)?;

    // IR1 at native resolution GREY; enough for brightness probes.
    let capture_rgb = |rgb: &V4l2Camera| -> Result<f64, Box<dyn std::error::Error>> {
        rgb.set_format(1280, 800, FOURCC_YUYV)?;
        let frames = rgb.capture_frames(3)?;
        Ok(frames
            .last()
            .map(|f| rgb_mean(&f.data, f.format.width, f.format.height))
            .unwrap_or(0.0))
    };

    let mut results: Vec<(&str, f64, f64)> = Vec::new();
    // IR1 native resolution per work mode (GREY).
    let ir_res = |mode: WorkMode| match mode {
        WorkMode::LaserLines => (1920u32, 1200u32),
        WorkMode::ChipScaleSpeckle => (1280, 800),
        WorkMode::SensorBinnedSpeckle => (960, 600),
    };
    for mode in [
        WorkMode::LaserLines,
        WorkMode::ChipScaleSpeckle,
        WorkMode::SensorBinnedSpeckle,
    ] {
        xu.set_work_mode_by_name(mode.as_str(), mode)?;
        std::thread::sleep(Duration::from_millis(500));

        // All emitters off: baseline.
        let _ = xu.set_int(PROP_IR_LED_ENABLE, 0);
        let _ = xu.set_int(PROP_AUX_LEVEL, 0);
        let _ = xu.set_int(PROP_AUX_ENABLE, 0);
        std::thread::sleep(Duration::from_millis(300));
        let (w, h) = ir_res(mode);
        let ir_off = {
            ir1.set_format(w, h, FOURCC_GREY)?;
            let frames = ir1.capture_frames(3)?;
            frames.last().map(|f| gray_mean(&f.data)).unwrap_or(0.0)
        };
        let rgb_off = capture_rgb(&rgb)?;

        // prop 157 (IR flood).
        let _ = xu.set_int(PROP_IR_LED_ENABLE, 1);
        std::thread::sleep(Duration::from_millis(400));
        let ir_157 = {
            let frames = ir1.capture_frames(3)?;
            frames.last().map(|f| gray_mean(&f.data)).unwrap_or(0.0)
        };
        let rgb_157 = capture_rgb(&rgb)?;
        let _ = xu.set_int(PROP_IR_LED_ENABLE, 0);

        // prop 192=4 + 239=1 (official pair).
        let _ = xu.set_int(PROP_AUX_LEVEL, 4);
        let _ = xu.set_int(PROP_AUX_ENABLE, 1);
        std::thread::sleep(Duration::from_millis(400));
        let ir_192 = {
            let frames = ir1.capture_frames(3)?;
            frames.last().map(|f| gray_mean(&f.data)).unwrap_or(0.0)
        };
        let rgb_192 = capture_rgb(&rgb)?;
        let _ = xu.set_int(PROP_AUX_LEVEL, 0);
        let _ = xu.set_int(PROP_AUX_ENABLE, 0);

        println!(
            "{mode:?}: IR1 off={ir_off:6.2} 157={ir_157:6.2} 192/239={ir_192:6.2} | RGB off={rgb_off:5.2} 157={rgb_157:5.2} 192/239={rgb_192:5.2}",
        );
        results.push(("157", ir_157 - ir_off, rgb_157 - rgb_off));
        results.push(("192/239", ir_192 - ir_off, rgb_192 - rgb_off));
    }

    // Safety: everything off.
    let _ = xu.set_int(PROP_AUX_LEVEL, 0);
    let _ = xu.set_int(PROP_AUX_ENABLE, 0);
    let _ = xu.set_int(PROP_IR_LED_ENABLE, 0);

    println!("\nDelta over ambient (IR1 grey / RGB mean):");
    for (name, ir_d, rgb_d) in &results {
        println!("  {name:8}: IR1 {ir_d:+7.2}  RGB {rgb_d:+7.2}");
    }
    Ok(())
}
