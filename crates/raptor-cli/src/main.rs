mod tui_scan;

use std::env;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;
use std::process::ExitCode;
use std::thread;
use std::time::Duration;

use raptor_cal::orbbec_flash;
use raptor_cal::triangulate::{extract_vertical_stripes_gray_gravity, triangulate_laser_pixel};
use raptor_io::mesh_export::{write_dxf_cross_section, write_obj_mesh, write_ply_points, write_stl_binary};
use raptor_io::raw_recording::{RawRecord, RawWriter, StreamKind};
use raptor_slam::{Pose3, TsdfVolume, metrology};
use raptor_usb::discovery::{self, CameraRole, RaptorDevice};
use raptor_usb::hid::HidImu;
use raptor_usb::orbbec_xu::{
    self, OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_LASER_ENABLE, PROP_LASER_EXPOSURE,
    PROP_LASER_POWER, PROP_LASER_STREAM_SYNC, PROP_LASER_STROBE, PROP_LED_LEVEL, PROP_RAW_BASELINE,
    PROP_RAW_CALIB_TABLE, PROP_RAW_IMU_CFG, PROP_VERSION_INFO, PROP_WORK_MODE, WorkMode,
};
use raptor_usb::rle;
use raptor_usb::v4l2::{FOURCC_GREY, FOURCC_MJPG, V4l2Camera, fourcc_to_string};
use raptor_usb::xu::XuHandle;

fn print_usage() {
    eprintln!(
        "raptor-cli — Creality CR-Scan Raptor Linux hardware & headless pipeline tool\n\
         \n\
         Usage:\n\
         \x20 raptor-cli survey\n\
         \x20 raptor-cli info                  # Firmware version, active work mode, emitter state\n\
         \x20 raptor-cli mode laser|nir|binned # Switch Raptor firmware work mode\n\
         \x20 raptor-cli dump-cal [OUT_DIR]    # Dump factory calibration & flash blocks (read-only)\n\
         \x20 raptor-cli parse-cal [CAL_DIR]   # Parse dumped flash_0x200000.bin into intrinsics & 7 laser planes\n\
         \x20 raptor-cli scan [--out PREFIX] [--seconds S] # Stage 1: live scan -> point cloud -> post-scan mesh menu\n\
         \x20 raptor-cli mesh <INPUT.ply> [--out PREFIX]     # Stage 2/3: interactive mesh & export of a point cloud\n\
         \x20 raptor-cli calibrate [--qr PAYLOAD] # Live CBR1 38-dot & laser flatness verification (read-only)\n\
         \x20 raptor-cli scan-frame [OUT.ply]  # Capture 1 blue-laser RLE frame, unpack & triangulate -> PLY\n\
         \x20 raptor-cli record <OUT.raptor-raw> [--frames N] # Record raw IR1 frames for offline replay\n\
         \x20 raptor-cli demo-pipeline [DIR]   # Offline end-to-end TSDF -> C++20 mesh/smooth -> PLY/STL/OBJ/DXF\n\
         \x20 raptor-cli laser on|off          # Toggle blue laser emitter safely\n\
         \x20 raptor-cli prop get|set <ID> [V] # Read or write a single Orbbec XU int property\n\
         \x20 raptor-cli xu-probe [--cam ir1|ir2|rgb] [--read-cur]\n\
         \x20 raptor-cli hid-info [--packets N]\n\
         \x20 raptor-cli button-sniff [EVENTS]   # Log hardware button HID packets (pkt[0]==0x02)\n\
         \x20 raptor-cli grab [--cam ir1|ir2|rgb] [--frames N] [--out FILE]\n"
    );
}

fn require_device() -> Result<RaptorDevice, String> {
    let devices = discovery::discover().map_err(|e| format!("USB discovery failed: {e}"))?;
    devices
        .into_iter()
        .next()
        .ok_or_else(|| "No CR-Scan Raptor (2bc5:06a8) found on USB.".to_string())
}

fn parse_role(s: &str) -> Result<CameraRole, String> {
    match s {
        "ir1" => Ok(CameraRole::Ir1),
        "ir2" => Ok(CameraRole::Ir2),
        "rgb" => Ok(CameraRole::Rgb),
        _ => Err(format!("Unknown camera role '{s}' (expected ir1, ir2, rgb)")),
    }
}

fn fmt_hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn cmd_survey() -> Result<(), String> {
    let dev = require_device()?;
    println!(
        "Found: {} {} (VID:PID {:04x}:{:04x}) Bus {:03} Dev {:03} @ {} Mbps",
        dev.manufacturer,
        dev.product,
        raptor_usb::RAPTOR_VID,
        raptor_usb::RAPTOR_PID,
        dev.bus_num,
        dev.dev_num,
        dev.speed_mbps
    );
    println!("Sysfs: {}", dev.usb_sysfs_dir.display());
    println!("\nCameras:");
    for cam in &dev.cameras {
        let fmt_desc = match V4l2Camera::open(&cam.dev_path).and_then(|c| c.get_format()) {
            Ok(f) => format!(
                "{}x{} {} ({} bytes)",
                f.width,
                f.height,
                fourcc_to_string(f.pixelformat),
                f.sizeimage
            ),
            Err(e) => format!("(unavailable: {e})"),
        };
        println!(
            "  [{:3}] {} (if={}, XU unit={:2}) -> {}",
            cam.role.as_str(),
            cam.dev_path.display(),
            cam.interface_num,
            cam.role.xu_unit_id(),
            fmt_desc
        );
    }
    println!(
        "\nHID IMU: {}",
        dev.hidraw_path
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "(not found)".into())
    );
    Ok(())
}

fn cmd_xu_probe(args: &[String]) -> Result<(), String> {
    let mut role_filter: Option<CameraRole> = None;
    let mut read_cur = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--cam" => {
                i += 1;
                let v = args.get(i).ok_or("--cam requires a value")?;
                role_filter = Some(parse_role(v)?);
            }
            "--read-cur" => read_cur = true,
            other => return Err(format!("Unknown flag '{other}'")),
        }
        i += 1;
    }

    let dev = require_device()?;
    let roles: Vec<CameraRole> = match role_filter {
        Some(r) => vec![r],
        None => vec![CameraRole::Ir1, CameraRole::Ir2, CameraRole::Rgb],
    };

    for role in roles {
        let Some(cam) = dev.camera(role) else {
            println!("[{}] not present", role.as_str());
            continue;
        };
        let unit = role.xu_unit_id();
        let max_sel = match unit {
            4 => 20,
            8 => 8,
            12 => 32,
            _ => 16,
        };
        println!(
            "=== XU Probe: {} ({}, unit {}, selectors 1..={}) ===",
            role.as_str(),
            cam.dev_path.display(),
            unit,
            max_sel
        );
        let handle = XuHandle::open(&cam.dev_path)
            .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
        let probes = handle.probe_unit(unit, max_sel, read_cur);
        if probes.is_empty() {
            println!("  (no responding selectors)");
        }
        for p in probes {
            let flags = format!(
                "{}{}{}{}",
                if p.info.supports_get() { "R" } else { "-" },
                if p.info.supports_set() { "W" } else { "-" },
                if p.info.auto_update() { "A" } else { "-" },
                if p.info.async_ctrl() { "S" } else { "-" },
            );
            print!(
                "  sel {:2}: len={:4} info=0x{:02x} [{}]",
                p.selector, p.length, p.info.raw, flags
            );
            if let Some(ref cur) = p.cur_sample {
                let preview = &cur[..cur.len().min(32)];
                print!(" cur=[{}]", fmt_hex(preview));
                if cur.len() > 32 {
                    print!(" (+{}B)", cur.len() - 32);
                }
            }
            println!();
        }
    }
    Ok(())
}

fn cmd_button_sniff(args: &[String]) -> Result<(), String> {
    let target: usize = args
        .first()
        .and_then(|s| s.parse().ok())
        .unwrap_or(10);
    let dev = require_device()?;
    let path = dev
        .hidraw_path
        .ok_or("No hidraw device found for CR-Scan Raptor")?;
    let mut hid = HidImu::open_readonly(&path).map_err(|e| format!("open {}: {e}", path.display()))?;
    println!(
        "Listening on {} for {target} button/event packets (pkt[0] != 0x01)...",
        path.display()
    );
    println!("Press: Start/Pause, Zoom +, Zoom -, Brightness +, Brightness -");
    let mut buf = [0u8; 256];
    let mut seen = 0usize;
    while seen < target {
        let n = hid.read_packet(&mut buf).map_err(|e| e.to_string())?;
        if n > 0 && buf[0] != 0x01 {
            seen += 1;
            println!("  event {seen:02} ({n} B): {}", fmt_hex(&buf[..n.min(32)]));
        }
    }
    Ok(())
}

fn cmd_hid_info(args: &[String]) -> Result<(), String> {
    let mut packets: usize = 0;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--packets" => {
                i += 1;
                let v = args.get(i).ok_or("--packets requires a number")?;
                packets = v
                    .parse::<usize>()
                    .map_err(|_| format!("Invalid packet count '{v}'"))?;
            }
            other => return Err(format!("Unknown flag '{other}'")),
        }
        i += 1;
    }

    let dev = require_device()?;
    let path = dev
        .hidraw_path
        .ok_or("No hidraw device found for CR-Scan Raptor (check udev rules)")?;
    println!("HID device: {}", path.display());
    let mut hid = HidImu::open_readonly(&path)
        .map_err(|e| format!("Failed to open {} (install tools/udev/99-creality-raptor.rules?): {e}", path.display()))?;
    let desc = hid
        .report_descriptor()
        .map_err(|e| format!("HIDIOCGRDESC failed: {e}"))?;
    println!("Report descriptor ({} bytes):\n  {}", desc.len(), fmt_hex(&desc));

    if packets > 0 {
        println!("\nReading {packets} HID packets...");
        let mut buf = [0u8; 256];
        for idx in 0..packets {
            let n = hid
                .read_packet(&mut buf)
                .map_err(|e| format!("HID read failed: {e}"))?;
            let preview = &buf[..n.min(48)];
            println!("  pkt {idx:02} ({n:3} B): {}", fmt_hex(preview));
        }
    }
    Ok(())
}

fn cmd_grab(args: &[String]) -> Result<(), String> {
    let mut role = CameraRole::Ir1;
    let mut frames: usize = 1;
    let mut out: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--cam" => {
                i += 1;
                let v = args.get(i).ok_or("--cam requires a value")?;
                role = parse_role(v)?;
            }
            "--frames" => {
                i += 1;
                let v = args.get(i).ok_or("--frames requires a number")?;
                frames = v
                    .parse::<usize>()
                    .map_err(|_| format!("Invalid frame count '{v}'"))?;
            }
            "--out" => {
                i += 1;
                let v = args.get(i).ok_or("--out requires a path")?;
                out = Some(PathBuf::from(v));
            }
            other => return Err(format!("Unknown flag '{other}'")),
        }
        i += 1;
    }

    let dev = require_device()?;
    let cam = dev
        .camera(role)
        .ok_or_else(|| format!("Camera '{}' not found", role.as_str()))?;
    let v4l = V4l2Camera::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let captured = v4l
        .capture_frames(frames)
        .map_err(|e| format!("Capture failed: {e}"))?;

    for (idx, f) in captured.iter().enumerate() {
        let min_v = f.data.iter().copied().min().unwrap_or(0);
        let max_v = f.data.iter().copied().max().unwrap_or(0);
        let sum: u64 = f.data.iter().map(|&b| b as u64).sum();
        let mean = if f.data.is_empty() {
            0.0
        } else {
            sum as f64 / f.data.len() as f64
        };
        println!(
            "frame {idx}: seq={} ts={}us {}x{} {} ({} bytes) min={} max={} mean={:.1}",
            f.sequence,
            f.timestamp_us,
            f.format.width,
            f.format.height,
            fourcc_to_string(f.format.pixelformat),
            f.data.len(),
            min_v,
            max_v,
            mean
        );
    }

    if let (Some(path), Some(last)) = (out, captured.last()) {
        let mut file = File::create(&path)
            .map_err(|e| format!("Failed to create {}: {e}", path.display()))?;
        if last.format.pixelformat == FOURCC_GREY
            && path.extension().and_then(|e| e.to_str()) == Some("pgm")
        {
            write!(file, "P5\n{} {}\n255\n", last.format.width, last.format.height)
                .map_err(|e| format!("Write header failed: {e}"))?;
        }
        file.write_all(&last.data)
            .map_err(|e| format!("Write data failed: {e}"))?;
        println!("Saved last frame to {}", path.display());
    }
    Ok(())
}

fn extract_cstr(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).to_string()
}

fn cmd_info() -> Result<(), String> {
    let dev = require_device()?;
    let cam = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera (/dev/video0) not found")?;
    let xu = XuHandle::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let client = OrbbecXuClient::new(&xu);

    let ver = client
        .get_struct(PROP_VERSION_INFO)
        .map_err(|e| format!("GET_VERSION failed: {e}"))?;
    let fw = extract_cstr(&ver[0..ver.len().min(16)]);
    let hw = if ver.len() >= 32 {
        extract_cstr(&ver[16..32])
    } else {
        String::new()
    };
    let sdk = if ver.len() >= 48 {
        extract_cstr(&ver[32..48])
    } else {
        String::new()
    };
    println!("Firmware: {fw}  Hardware: {hw}  SDK: {sdk}");

    if let Ok(mode) = client.get_struct_ext(PROP_WORK_MODE)
        && mode.len() > 18
    {
        println!("Work mode: {}", extract_cstr(&mode[18..]));
    }
    if let Ok(v) = client.get_int(PROP_LASER_ENABLE) {
        println!("Laser enable (prop 239): {v}");
    }
    if let Ok(v) = client.get_int(PROP_LASER_POWER) {
        println!("Laser power  (prop 192): {v}");
    }
    if let Ok(v) = client.get_int(PROP_LED_LEVEL) {
        println!("LED level    (prop 164): {v}");
    }
    let _ = orbbec_xu::PROP_EMITTER_ENABLE;
    Ok(())
}

fn cmd_dump_cal(args: &[String]) -> Result<(), String> {
    let out_dir = PathBuf::from(args.first().map(String::as_str).unwrap_or("captures/calib"));
    std::fs::create_dir_all(&out_dir)
        .map_err(|e| format!("Failed to create {}: {e}", out_dir.display()))?;

    let dev = require_device()?;
    let cam = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera (/dev/video0) not found")?;
    let xu = XuHandle::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let client = OrbbecXuClient::new(&xu);

    for (name, prop) in [
        ("prop_4027_calib_table.bin", PROP_RAW_CALIB_TABLE),
        ("prop_4026_baseline.bin", PROP_RAW_BASELINE),
        ("prop_4024_imu_cfg.bin", PROP_RAW_IMU_CFG),
    ] {
        let data = client
            .read_raw_data(prop)
            .map_err(|e| format!("read_raw_data({prop}) failed: {e}"))?;
        let p = out_dir.join(name);
        std::fs::write(&p, &data).map_err(|e| format!("write {}: {e}", p.display()))?;
        println!("Wrote {} ({} bytes)", p.display(), data.len());
    }

    for (name, addr, len) in [
        ("flash_0x0b0000.bin", 0x0b_0000u32, 8192usize),
        ("flash_0x200000.bin", 0x20_0000u32, 8192usize),
        ("flash_0x204000.bin", 0x20_4000u32, 8192usize),
        ("flash_0x20a000.bin", 0x20_a000u32, 8192usize),
    ] {
        let data = client
            .read_flash(addr, len)
            .map_err(|e| format!("read_flash(0x{addr:06x}) failed: {e}"))?;
        let p = out_dir.join(name);
        std::fs::write(&p, &data).map_err(|e| format!("write {}: {e}", p.display()))?;
        println!("Wrote {} ({} bytes)", p.display(), data.len());
    }
    Ok(())
}

fn cmd_parse_cal(args: &[String]) -> Result<(), String> {
    let dir = PathBuf::from(args.first().map(String::as_str).unwrap_or("captures/calib"));
    let flash_path = dir.join("flash_0x200000.bin");
    let raw = std::fs::read(&flash_path)
        .map_err(|e| format!("Failed to read {}: {e}", flash_path.display()))?;
    let entries = orbbec_flash::parse_laser_flash_blob(&raw)?;
    println!(
        "Parsed {} calibration profiles from {}:",
        entries.len(),
        flash_path.display()
    );
    for (idx, cal) in entries.iter().enumerate() {
        let t = cal.ir1_to_ir2.translation;
        let baseline = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
        println!(
            "\n--- Profile {idx}: IR {}x{}, RGB {}x{} (baseline {:.2} mm, {} laser planes) ---",
            cal.ir1_intrinsics.width,
            cal.ir1_intrinsics.height,
            cal.rgb_intrinsics.width,
            cal.rgb_intrinsics.height,
            baseline,
            cal.laser_planes.len()
        );
        println!(
            "  IR1: fx={:.2} fy={:.2} cx={:.2} cy={:.2} k1={:.4} k2={:.4}",
            cal.ir1_intrinsics.fx,
            cal.ir1_intrinsics.fy,
            cal.ir1_intrinsics.cx,
            cal.ir1_intrinsics.cy,
            cal.ir1_distortion.k1,
            cal.ir1_distortion.k2
        );
        println!(
            "  IR2: fx={:.2} fy={:.2} cx={:.2} cy={:.2} k1={:.4} k2={:.4}",
            cal.ir2_intrinsics.fx,
            cal.ir2_intrinsics.fy,
            cal.ir2_intrinsics.cx,
            cal.ir2_intrinsics.cy,
            cal.ir2_distortion.k1,
            cal.ir2_distortion.k2
        );
        println!(
            "  RGB: fx={:.2} fy={:.2} cx={:.2} cy={:.2} k1={:.4} k2={:.4}",
            cal.rgb_intrinsics.fx,
            cal.rgb_intrinsics.fy,
            cal.rgb_intrinsics.cx,
            cal.rgb_intrinsics.cy,
            cal.rgb_distortion.k1,
            cal.rgb_distortion.k2
        );
        for p in &cal.laser_planes {
            println!(
                "  Laser {}: {:+.5}*x {:+.5}*y {:+.5}*z {:+.3} = 0",
                p.index, p.a, p.b, p.c, p.d
            );
        }
    }
    Ok(())
}

fn cmd_scan_frame(args: &[String]) -> Result<(), String> {
    let out_ply = PathBuf::from(
        args.first()
            .map(String::as_str)
            .unwrap_or("captures/first_scan.ply"),
    );
    let out_pgm = out_ply.with_extension("pgm");
    if let Some(parent) = out_ply.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("Failed to create {}: {e}", parent.display()))?;
    }

    // Load 1920x1200 calibration profile (Profile 0 — matches CrealityScan VS_COMMIT frm_idx=5)
    let flash_raw = std::fs::read("captures/calib/flash_0x200000.bin")
        .map_err(|e| format!("Run `raptor-cli dump-cal` first: {e}"))?;
    let profiles = orbbec_flash::parse_laser_flash_blob(&flash_raw)?;
    let cal = profiles
        .iter()
        .find(|p| p.ir1_intrinsics.width == 1920 && p.ir1_intrinsics.height == 1200)
        .unwrap_or(&profiles[0]);

    let dev = require_device()?;
    let cam = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera (/dev/video0) not found")?;

    // Configure IR1 to 1920x1200 MJPG (exact CrealityScan Laser Lines Scan VS_COMMIT format!)
    let v4l = V4l2Camera::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let fmt = v4l
        .set_format(
            cal.ir1_intrinsics.width,
            cal.ir1_intrinsics.height,
            FOURCC_MJPG,
        )
        .map_err(|e| format!("set_format failed: {e}"))?;

    // Enable 7-line blue laser (exact captured sequence: 192, 158, 2026, 2020, 239)
    let xu = XuHandle::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open XU {}: {e}", cam.dev_path.display()))?;
    let client = OrbbecXuClient::new(&xu);
    let _ = client.set_int(PROP_LASER_STROBE, 0);
    let _ = client.set_int(PROP_LASER_POWER, 4);
    let _ = client.set_int(PROP_BLUE_LASER_MODE, 1);
    let _ = client.set_int(PROP_LASER_EXPOSURE, 2403);
    let _ = client.set_int(PROP_LASER_STREAM_SYNC, 1);
    let _ = client.set_int(PROP_LASER_ENABLE, 1);
    thread::sleep(Duration::from_millis(60));

    let capture_res = v4l.capture_frames(5);

    // Always disable laser immediately after capture
    let _ = client.set_int(PROP_LASER_STREAM_SYNC, 0);
    let _ = client.set_int(PROP_BLUE_LASER_MODE, 0);
    let _ = client.set_int(PROP_LASER_ENABLE, 0);
    let _ = client.set_int(PROP_LASER_POWER, 0);

    let frames = capture_res.map_err(|e| format!("V4L2 capture failed: {e}"))?;
    for (idx, f) in frames.iter().enumerate() {
        let fmax = f.data.iter().copied().max().unwrap_or(0);
        println!("  raw frame {idx}: {} B (max={fmax})", f.data.len());
    }
    let frame = frames
        .iter()
        .filter(|f| f.data.len() == fmt.sizeimage as usize)
        .max_by_key(|f| f.data.iter().copied().max().unwrap_or(0))
        .or_else(|| frames.last())
        .ok_or("No frame captured")?;

    // Unpack Orbbec RLE if MJPG descriptor was used
    let gray_data: Vec<u8> = if fmt.pixelformat == FOURCC_MJPG {
        rle::extract_gray8_from_rle(&frame.data, fmt.width as usize, fmt.height as usize)
            .map_err(|e| format!("Orbbec RLE decode failed: {e}"))?
    } else {
        frame.data.clone()
    };

    {
        let mut f = File::create(&out_pgm)
            .map_err(|e| format!("Failed to create {}: {e}", out_pgm.display()))?;
        write!(f, "P5\n{} {}\n255\n", fmt.width, fmt.height)
            .map_err(|e| format!("PGM header write failed: {e}"))?;
        f.write_all(&gray_data)
            .map_err(|e| format!("PGM data write failed: {e}"))?;
    }

    let max_val = gray_data.iter().copied().max().unwrap_or(0);
    let mean_val =
        gray_data.iter().map(|&b| b as f64).sum::<f64>() / gray_data.len().max(1) as f64;
    println!(
        "Unpacked {}x{} ({} B -> {} B gray8) max={} mean={:.1} -> {}",
        fmt.width,
        fmt.height,
        frame.data.len(),
        gray_data.len(),
        max_val,
        mean_val,
        out_pgm.display()
    );

    // Adaptive threshold above background
    let thresh = ((mean_val + 45.0).clamp(50.0, 180.0)) as u8;
    let rows = extract_vertical_stripes_gray_gravity(&gray_data, fmt.width, fmt.height, thresh, 2);

    let mut rows_with_7 = 0usize;
    let mut rows_with_any = 0usize;
    let mut points: Vec<[f32; 3]> = Vec::new();
    let mut colors: Vec<[u8; 3]> = Vec::new();

    for row_peaks in &rows {
        if !row_peaks.is_empty() {
            rows_with_any += 1;
        }
        if row_peaks.len() != cal.laser_planes.len() {
            continue;
        }
        rows_with_7 += 1;
        for (plane, peak) in cal.laser_planes.iter().zip(row_peaks.iter()) {
            if let Some(pt) = triangulate_laser_pixel(
                peak.subpixel_col,
                peak.row as f64,
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
                plane,
            ) && pt[2] > 100.0
                && pt[2] < 600.0
            {
                points.push([pt[0] as f32, pt[1] as f32, pt[2] as f32]);
                let i = peak.peak_intensity;
                colors.push([0, i / 2, i]);
            }
        }
    }

    println!(
        "Stripe extraction (thresh={thresh}): {rows_with_any} active rows, {rows_with_7} full 7-line rows -> {} 3D points",
        points.len()
    );

    if !points.is_empty() {
        let mut min_p = [f32::INFINITY; 3];
        let mut max_p = [f32::NEG_INFINITY; 3];
        for p in &points {
            for k in 0..3 {
                min_p[k] = min_p[k].min(p[k]);
                max_p[k] = max_p[k].max(p[k]);
            }
        }
        println!(
            "Bounds (mm): X=[{:.1}, {:.1}] Y=[{:.1}, {:.1}] Z=[{:.1}, {:.1}]",
            min_p[0], max_p[0], min_p[1], max_p[1], min_p[2], max_p[2]
        );
        let ply = File::create(&out_ply)
            .map_err(|e| format!("Failed to create {}: {e}", out_ply.display()))?;
        write_ply_points(ply, &points, None, Some(&colors))
            .map_err(|e| format!("PLY write failed: {e}"))?;
        println!("Saved 3D point cloud to {}", out_ply.display());
    }
    Ok(())
}

fn cmd_mode(args: &[String]) -> Result<(), String> {
    let mode_str = args
        .first()
        .map(String::as_str)
        .ok_or("Usage: raptor-cli mode laser|nir|binned")?;
    let mode = match mode_str {
        "laser" => WorkMode::LaserLines,
        "nir" => WorkMode::ChipScaleSpeckle,
        "binned" => WorkMode::SensorBinnedSpeckle,
        _ => return Err(format!("Unknown mode '{mode_str}' (expected laser, nir, binned)")),
    };
    let dev = require_device()?;
    let cam = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera (/dev/video0) not found")?;
    let xu = XuHandle::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let client = OrbbecXuClient::new(&xu);
    client
        .set_work_mode(mode)
        .map_err(|e| format!("set_work_mode failed: {e}"))?;
    println!("Switched work mode to: {}", mode.as_str());
    Ok(())
}

fn cmd_record(args: &[String]) -> Result<(), String> {
    let out_path = PathBuf::from(
        args.first()
            .map(String::as_str)
            .ok_or("Usage: raptor-cli record <OUT.raptor-raw> [--frames N]")?,
    );
    let mut frames_n: usize = 30;
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--frames" {
            i += 1;
            frames_n = args
                .get(i)
                .ok_or("--frames requires a number")?
                .parse()
                .map_err(|_| "invalid frame count")?;
        }
        i += 1;
    }

    let dev = require_device()?;
    let cam = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera (/dev/video0) not found")?;
    let v4l = V4l2Camera::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let captured = v4l
        .capture_frames(frames_n)
        .map_err(|e| format!("Capture failed: {e}"))?;

    if let Some(parent) = out_path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let file = File::create(&out_path).map_err(|e| e.to_string())?;
    let mut writer = RawWriter::create(file).map_err(|e| e.to_string())?;
    for f in &captured {
        writer
            .write_record(&RawRecord {
                kind: StreamKind::Ir1,
                width: f.format.width as u16,
                height: f.format.height as u16,
                fourcc: f.format.pixelformat,
                sequence: f.sequence,
                timestamp_us: f.timestamp_us,
                payload: f.data.clone(),
            })
            .map_err(|e| e.to_string())?;
    }
    writer.flush().map_err(|e| e.to_string())?;
    println!("Recorded {} IR1 frames -> {}", captured.len(), out_path.display());
    Ok(())
}

fn cmd_demo_pipeline(args: &[String]) -> Result<(), String> {
    let out_dir = PathBuf::from(args.first().map(String::as_str).unwrap_or("captures/demo_out"));
    std::fs::create_dir_all(&out_dir).map_err(|e| e.to_string())?;

    // Synthesize a scanned hemisphere, fuse into TSDF, extract Surface Nets mesh,
    // fill holes & Taubin smooth in C++20, slice equator DXF, and export PLY/STL/OBJ/DXF.
    let mut pts = Vec::new();
    let mut nrms = Vec::new();
    let r = 30.0f64;
    for i in 0..40 {
        let theta = (i as f64 / 40.0) * std::f64::consts::TAU;
        for j in 1..20 {
            let phi = (j as f64 / 20.0) * std::f64::consts::FRAC_PI_2;
            let nx = phi.sin() * theta.cos();
            let ny = phi.cos();
            let nz = phi.sin() * theta.sin();
            pts.push([nx * r, ny * r, nz * r]);
            nrms.push([nx, ny, nz]);
        }
    }

    let mut vol = TsdfVolume::new(2.0);
    vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
    let mut mesh = vol.extract_mesh(1.0);
    let holes_filled = raptor_geom_cpp::fill_holes(&mut mesh.vertices, &mut mesh.indices, 150.0);
    raptor_geom_cpp::taubin_smooth(&mut mesh.vertices, &mesh.indices, 3, 0.5, -0.53);
    let normals = raptor_geom_cpp::recompute_normals(&mesh.vertices, &mesh.indices);

    let slice = metrology::slice_cross_section_2d(&pts, [0.0, 1.0, 0.0], 15.0, 1.5);

    write_ply_points(
        File::create(out_dir.join("cloud.ply")).map_err(|e| e.to_string())?,
        &mesh.vertices,
        Some(&normals),
        None,
    )
    .map_err(|e| e.to_string())?;
    write_stl_binary(
        File::create(out_dir.join("mesh.stl")).map_err(|e| e.to_string())?,
        &mesh.vertices,
        &mesh.indices,
    )
    .map_err(|e| e.to_string())?;
    write_obj_mesh(
        File::create(out_dir.join("mesh.obj")).map_err(|e| e.to_string())?,
        &mesh.vertices,
        Some(&normals),
        &mesh.indices,
    )
    .map_err(|e| e.to_string())?;
    write_dxf_cross_section(
        File::create(out_dir.join("slice.dxf")).map_err(|e| e.to_string())?,
        &slice,
    )
    .map_err(|e| e.to_string())?;

    println!(
        "Pipeline complete -> {} ({} verts, {} tris, {} hole-fill tris, {} DXF slice pts)",
        out_dir.display(),
        mesh.vertices.len(),
        mesh.indices.len(),
        holes_filled,
        slice.len()
    );
    Ok(())
}

fn cmd_prop(args: &[String]) -> Result<(), String> {
    let op = args.first().map(String::as_str).ok_or("Usage: raptor-cli prop get|set <ID> [VAL]")?;
    let id: u32 = args
        .get(1)
        .ok_or("Missing property ID")?
        .parse()
        .map_err(|_| "Invalid property ID")?;
    let dev = require_device()?;
    let cam = dev.camera(CameraRole::Ir1).ok_or("IR1 camera not found")?;
    let xu = XuHandle::open(&cam.dev_path).map_err(|e| e.to_string())?;
    let client = OrbbecXuClient::new(&xu);
    match op {
        "get" => {
            let v = client.get_int(id).map_err(|e| e.to_string())?;
            println!("prop {id} = {v}");
        }
        "set" => {
            let val: i32 = args
                .get(2)
                .ok_or("Missing value")?
                .parse()
                .map_err(|_| "Invalid integer value")?;
            client.set_int(id, val).map_err(|e| e.to_string())?;
            println!("prop {id} <- {val}");
        }
        _ => return Err("Expected 'get' or 'set'".into()),
    }
    Ok(())
}

fn cmd_laser(args: &[String]) -> Result<(), String> {
    let state = args
        .first()
        .map(String::as_str)
        .ok_or("Usage: raptor-cli laser on|off")?;
    let en = match state {
        "on" => 1,
        "off" => 0,
        _ => return Err("Expected 'on' or 'off'".into()),
    };

    let dev = require_device()?;
    let cam = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera (/dev/video0) not found")?;
    let xu = XuHandle::open(&cam.dev_path)
        .map_err(|e| format!("Failed to open {}: {e}", cam.dev_path.display()))?;
    let client = OrbbecXuClient::new(&xu);

    // Keep white LEDs (prop 192) OFF in blue-laser mode (matches CrealityScan [267.854s])
    client
        .set_int(PROP_LASER_POWER, 0)
        .map_err(|e| format!("set white LEDs off failed: {e}"))?;
    if en == 1 {
        let _ = client.set_int(PROP_LASER_EXPOSURE, 2403);
        let _ = client.set_int(PROP_LED_LEVEL, 0);
    }
    client
        .set_int(PROP_BLUE_LASER_MODE, en)
        .map_err(|e| format!("set blue laser mode failed: {e}"))?;
    client
        .set_int(PROP_LASER_STREAM_SYNC, en)
        .map_err(|e| format!("set laser stream sync failed: {e}"))?;
    client
        .set_int(PROP_LASER_ENABLE, 0)
        .map_err(|e| format!("set prop 239 off failed: {e}"))?;
    if en == 0 {
        client.stop_emitters();
        println!("All emitters turned off cleanly.");
        return Ok(());
    }
    println!("Blue laser set to {state} (prop 158={en}, white LEDs prop 192=0)");
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let Some(cmd) = args.first().map(String::as_str) else {
        print_usage();
        return ExitCode::SUCCESS;
    };

    let res = match cmd {
        "survey" => cmd_survey(),
        "info" => cmd_info(),
        "mode" => cmd_mode(&args[1..]),
        "dump-cal" => cmd_dump_cal(&args[1..]),
        "parse-cal" => cmd_parse_cal(&args[1..]),
        "scan" => tui_scan::cmd_scan(&args[1..]),
        "mesh" => tui_scan::cmd_mesh(&args[1..]),
        "calibrate" => tui_scan::cmd_calibrate(&args[1..]),
        "scan-frame" => cmd_scan_frame(&args[1..]),
        "record" => cmd_record(&args[1..]),
        "demo-pipeline" => cmd_demo_pipeline(&args[1..]),
        "laser" => cmd_laser(&args[1..]),
        "prop" => cmd_prop(&args[1..]),
        "xu-probe" => cmd_xu_probe(&args[1..]),
        "hid-info" => cmd_hid_info(&args[1..]),
        "button-sniff" => cmd_button_sniff(&args[1..]),
        "grab" => cmd_grab(&args[1..]),
        "-h" | "--help" | "help" => {
            print_usage();
            Ok(())
        }
        other => Err(format!("Unknown subcommand '{other}'")),
    };

    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
