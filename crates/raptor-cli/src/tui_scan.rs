//! Interactive ANSI terminal HUD for staged scanning (`raptor-cli scan`),
//! post-scan meshing (`raptor-cli mesh`), and CBR1 calibration verification (`raptor-cli calibrate`).

use std::fs::File;
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use raptor_cal::board::{CalibrationBoard, detect_bright_blobs};
use raptor_cal::orbbec_flash;
use raptor_cal::texture::sample_rgb_for_ir1_points;
use raptor_cal::triangulate::{extract_vertical_stripes_gray_gravity, triangulate_row_peaks};
use raptor_geom_cpp::{
    SmoothStrength, decimate_qem_to_target, fill_holes, recompute_normals, taubin_smooth_preset,
};
use raptor_io::mesh_export::{write_glb_mesh, write_obj_mesh, write_ply_points, write_stl_binary};
use raptor_io::mesh_import::read_ply_points;
use raptor_slam::multiscan::estimate_normals;
use raptor_slam::{
    DistanceTelemetry, DistanceZone, FrameTrackingObs, Pose3, TrackingMonitor,
    TrackingMonitorConfig, TrackingState, TsdfVolume, evaluate_distance_z, metrology,
};
use raptor_usb::discovery::{self, CameraRole};
use raptor_usb::hid::RaptorButton;
use raptor_usb::orbbec_xu::{
    OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_IR_LED_ENABLE, PROP_LASER_EXPOSURE,
    PROP_LASER_POWER, WorkMode,
};
use raptor_usb::session::{ScanSession, ScanSessionConfig, SessionPacket};
use raptor_usb::texture::capture_pulsed_rgb_keyframe;
use raptor_usb::v4l2::V4l2Camera;
use raptor_usb::xu::XuHandle;

const STDIN_FD: i32 = 0;
const TCSANOW: i32 = 0;
const ICANON: u32 = 0x2;
const ECHO: u32 = 0x8;
const F_GETFL: i32 = 3;
const F_SETFL: i32 = 4;
const O_NONBLOCK: i32 = 0x800;

#[repr(C)]
#[derive(Clone, Copy)]
struct Termios {
    c_iflag: u32,
    c_oflag: u32,
    c_cflag: u32,
    c_lflag: u32,
    _rest: [u8; 44],
}

unsafe extern "C" {
    fn tcgetattr(fd: i32, termios_p: *mut Termios) -> i32;
    fn tcsetattr(fd: i32, optional_actions: i32, termios_p: *const Termios) -> i32;
    fn fcntl(fd: i32, cmd: i32, ...) -> i32;
}

/// RAII raw non-blocking stdin guard; restores terminal flags unconditionally on drop.
struct RawTermGuard {
    orig_termios: Option<Termios>,
    orig_flags: Option<i32>,
}

impl RawTermGuard {
    fn enter() -> Self {
        let mut orig_t: Termios = unsafe { std::mem::zeroed() };
        let orig_termios = if unsafe { tcgetattr(STDIN_FD, &mut orig_t) } == 0 {
            let mut raw = orig_t;
            raw.c_lflag &= !(ICANON | ECHO);
            unsafe {
                tcsetattr(STDIN_FD, TCSANOW, &raw);
            }
            Some(orig_t)
        } else {
            None
        };

        let flags = unsafe { fcntl(STDIN_FD, F_GETFL) };
        let orig_flags = if flags >= 0 {
            unsafe {
                fcntl(STDIN_FD, F_SETFL, flags | O_NONBLOCK);
            }
            Some(flags)
        } else {
            None
        };

        print!("\x1b[?1049h\x1b[2J\x1b[H\x1b[?25l");
        let _ = io::stdout().flush();

        Self {
            orig_termios,
            orig_flags,
        }
    }

    fn poll_key(&self) -> Option<u8> {
        let mut b = [0u8; 1];
        match io::stdin().read(&mut b) {
            Ok(1) => Some(b[0]),
            _ => None,
        }
    }
}

impl Drop for RawTermGuard {
    fn drop(&mut self) {
        if let Some(ref orig) = self.orig_termios {
            unsafe {
                tcsetattr(STDIN_FD, TCSANOW, orig);
            }
        }
        if let Some(flags) = self.orig_flags {
            unsafe {
                fcntl(STDIN_FD, F_SETFL, flags);
            }
        }
        print!("\x1b[?25h\x1b[0m\x1b[?1049l");
        let _ = io::stdout().flush();
    }
}

fn render_distance_bar(tel: &DistanceTelemetry) -> String {
    const WIDTH: usize = 40;
    let Some(z) = tel.median_mm.map(f64::from) else {
        return format!("\x1b[90m[{}]   NO TARGET\x1b[0m", ".".repeat(WIDTH));
    };
    let clamped = z.clamp(100.0, 500.0);
    let pos = (((clamped - 100.0) / 400.0) * (WIDTH - 1) as f64).round() as usize;
    let (color, label) = match tel.zone {
        DistanceZone::TooNear => ("\x1b[31m", "TOO NEAR "),
        DistanceZone::Optimal => ("\x1b[32m", "OPTIMAL  "),
        DistanceZone::TooFar => ("\x1b[34m", "TOO FAR  "),
        DistanceZone::NoTarget => ("\x1b[90m", "NO TARGET"),
    };
    let mut bar = String::with_capacity(WIDTH);
    for i in 0..WIDTH {
        if i == pos {
            bar.push('█');
        } else if (5..=30).contains(&i) {
            bar.push('─');
        } else {
            bar.push('·');
        }
    }
    format!(
        "{color}[{bar}] {z:5.1} mm  {label} ({:3.0}% in-range)\x1b[0m",
        tel.optimal_ratio * 100.0
    )
}

fn prompt_line(label: &str, default: &str) -> String {
    print!("{label} [{default}]: ");
    let _ = io::stdout().flush();
    let mut line = String::new();
    if io::stdin().read_line(&mut line).is_ok() {
        let t = line.trim();
        if !t.is_empty() {
            return t.to_string();
        }
    }
    default.to_string()
}

/// Stage 1: Interactive live point-cloud scanner. Prompts for scan mode first,
/// builds raw point cloud, and opens meshing settings only after scan finishes.
pub fn cmd_scan(args: &[String]) -> Result<(), String> {
    let mut out_prefix = PathBuf::from("captures/live_scan");
    let mut max_seconds: f64 = 0.0;
    let mut mode_arg: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => {
                i += 1;
                out_prefix = PathBuf::from(args.get(i).ok_or("--out requires a path prefix")?);
            }
            "--mode" => {
                i += 1;
                mode_arg = Some(args.get(i).ok_or("--mode requires a value")?.clone());
            }
            "--seconds" => {
                i += 1;
                max_seconds = args
                    .get(i)
                    .ok_or("--seconds requires duration")?
                    .parse()
                    .map_err(|_| "invalid --seconds")?;
            }
            other => {
                return Err(format!(
                    "unknown flag '{other}' (meshing settings open interactively after finishing the scan)"
                ));
            }
        }
        i += 1;
    }

    let mode_choice = match mode_arg {
        Some(m) => m,
        None => {
            println!("=== Select Scanning Mode ===");
            println!("  [1] Blue Laser (7-line + Markers)       — 0.02 mm metrology, blue marker LEDs ON");
            println!("  [2] Blue Laser (7-line Markerless)      — 0.02 mm geometry/IMU, marker LEDs OFF");
            println!("  [3] Blue Laser (7-line + Color Texture) — 0.02 mm + pulsed white-LED RGB color");
            println!("  [4] NIR Structured Light (Full-Res)     — markerless medium/large objects");
            println!("  [5] NIR Structured Light (Binned Fast)  — fast overview / face & body");
            prompt_line("Mode (1-5)", "1")
        }
    };

    let mut color_mapping = false;
    let mut cfg = match mode_choice.to_lowercase().as_str() {
        "1" | "laser" | "laser-markers" => ScanSessionConfig {
            mode: WorkMode::LaserLines,
            enable_blue_markers: true,
            enable_white_leds: false,
            start_armed: true,
            ..Default::default()
        },
        "2" | "laser-geo" | "laser-markerless" => ScanSessionConfig {
            mode: WorkMode::LaserLines,
            enable_blue_markers: false,
            enable_white_leds: false,
            start_armed: true,
            ..Default::default()
        },
        "3" | "laser-color" | "color" => {
            color_mapping = true;
            ScanSessionConfig {
                mode: WorkMode::LaserLines,
                enable_blue_markers: true,
                enable_white_leds: false,
                start_armed: true,
                ..Default::default()
            }
        }
        "4" | "nir" | "nir-full" => ScanSessionConfig {
            mode: WorkMode::ChipScaleSpeckle,
            enable_blue_markers: false,
            enable_white_leds: false,
            start_armed: true,
            ..Default::default()
        },
        "5" | "nir-binned" | "binned" => ScanSessionConfig {
            mode: WorkMode::SensorBinnedSpeckle,
            enable_blue_markers: false,
            enable_white_leds: false,
            start_armed: true,
            ..Default::default()
        },
        other => {
            return Err(format!(
                "unknown scan mode '{other}' (expected 1..5, laser-markers, laser-geo, laser-color, nir, nir-binned)"
            ));
        }
    };

    let flash_raw = std::fs::read("captures/calib/flash_0x200000.bin")
        .map_err(|e| format!("Run `raptor-cli dump-cal` first: {e}"))?;
    let profiles = orbbec_flash::parse_laser_flash_blob(&flash_raw)?;
    let cal = profiles
        .iter()
        .find(|p| p.ir1_intrinsics.width == 1920 && p.ir1_intrinsics.height == 1200)
        .unwrap_or(&profiles[0]);

    let dev = discovery::discover()
        .map_err(|e| e.to_string())?
        .into_iter()
        .next()
        .ok_or("No CR-Scan Raptor (2bc5:06a8) found")?;
    let ir1_path = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera missing")?
        .dev_path
        .clone();

    let mut session =
        ScanSession::start(&dev, cfg.clone()).map_err(|e| format!("ScanSession start failed: {e}"))?;
    let xu = XuHandle::open(&ir1_path).map_err(|e| e.to_string())?;
    let xu_client = OrbbecXuClient::new(&xu);

    let term = RawTermGuard::enter();

    let mut raw_points: Vec<[f32; 3]> = Vec::new();
    let mut scanning = false; // Armed standby (solid green ring) until Raptor Start button (or 's' / Space)
    let mut ever_started = false;
    let mut zoom_level = 1.0f32;
    let mut last_button_msg = String::from("none (press Raptor Start button to begin)");
    let mut laser_frames = 0u64;
    let mut marker_frames = 0u64;
    let mut imu_packets = 0u64;
    let mut last_markers = 0usize;
    let mut last_dist = DistanceTelemetry::default();
    let mut tracker = TrackingMonitor::new(TrackingMonitorConfig {
        require_markers: cfg.enable_blue_markers,
        ..Default::default()
    });

    let t_start = Instant::now();
    let mut last_draw = Instant::now();
    let mut fps_frames = 0u32;
    let mut fps_display = 0.0f64;
    let mut fps_timer = Instant::now();

    loop {
        if max_seconds > 0.0 && ever_started && t_start.elapsed().as_secs_f64() >= max_seconds {
            break;
        }

        while let Some(key) = term.poll_key() {
            match key {
                b'q' | b'Q' | b'\n' | b'\r' | 27 => {
                    drop(term);
                    session.stop();
                    print_scan_summary(
                        cfg.mode.as_str(),
                        t_start.elapsed().as_secs_f64(),
                        laser_frames,
                        marker_frames,
                        imu_packets,
                        raw_points.len(),
                        &tracker,
                    );
                    let colors = capture_optional_colors(color_mapping, &dev, &xu_client, cal, &raw_points);
                    return post_scan_workflow(&out_prefix, &raw_points, colors.as_deref());
                }
                b's' | b'S' | b'p' | b'P' | b' ' => {
                    scanning = !scanning;
                    if scanning {
                        ever_started = true;
                    }
                    let _ = session.set_emitters_active(scanning);
                }
                b'[' => {
                    cfg.exposure_us = cfg.exposure_us.saturating_sub(200).max(200);
                    let _ = xu_client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
                }
                b']' => {
                    cfg.exposure_us = (cfg.exposure_us + 200).min(6000);
                    let _ = xu_client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
                }
                b'-' => {
                    cfg.laser_power = cfg.laser_power.saturating_sub(1);
                    let _ = xu_client.set_int(PROP_LASER_POWER, cfg.laser_power as i32);
                }
                b'+' | b'=' => {
                    cfg.laser_power = (cfg.laser_power + 1).min(4);
                    let _ = xu_client.set_int(PROP_LASER_POWER, cfg.laser_power as i32);
                }
                b'b' | b'B' => {
                    cfg.enable_blue_markers = !cfg.enable_blue_markers;
                    let _ = xu_client
                        .set_int(PROP_BLUE_LASER_MODE, i32::from(cfg.enable_blue_markers));
                }
                b'w' | b'W' => {
                    cfg.enable_white_leds = !cfg.enable_white_leds;
                    let _ = xu_client.set_int(PROP_IR_LED_ENABLE, i32::from(cfg.enable_white_leds));
                }
                _ => {}
            }
        }

        let mut got_packet = false;
        while let Ok(pkt) = session.try_recv() {
            got_packet = true;
            match pkt {
                SessionPacket::Imu(_) => imu_packets += 1,
                SessionPacket::Button(ev) => match ev.button {
                    RaptorButton::StartPause => {
                        scanning = !scanning;
                        if scanning {
                            ever_started = true;
                        }
                        let _ = session.set_emitters_active(scanning);
                        last_button_msg = format!(
                            "Start/Pause (#{}) -> {}",
                            ev.sequence,
                            if scanning { "SCANNING" } else { "PAUSED" }
                        );
                    }
                    RaptorButton::BrightnessUp => {
                        cfg.exposure_us = (cfg.exposure_us + 200).min(6000);
                        let _ = xu_client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
                        last_button_msg =
                            format!("Brightness + (#{}) -> {} us", ev.sequence, cfg.exposure_us);
                    }
                    RaptorButton::BrightnessDown => {
                        cfg.exposure_us = cfg.exposure_us.saturating_sub(200).max(200);
                        let _ = xu_client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
                        last_button_msg =
                            format!("Brightness - (#{}) -> {} us", ev.sequence, cfg.exposure_us);
                    }
                    RaptorButton::ZoomIn => {
                        zoom_level = (zoom_level + 0.25).min(4.0);
                        last_button_msg = format!("Zoom + (#{}) -> {zoom_level:.2}x", ev.sequence);
                    }
                    RaptorButton::ZoomOut => {
                        zoom_level = (zoom_level - 0.25).max(0.25);
                        last_button_msg = format!("Zoom - (#{}) -> {zoom_level:.2}x", ev.sequence);
                    }
                },
                SessionPacket::Ir1 {
                    width,
                    height,
                    gray8,
                    is_laser_frame,
                    ..
                } => {
                    fps_frames += 1;
                    if !scanning {
                        continue;
                    }
                    if is_laser_frame {
                        laser_frames += 1;
                        let rows =
                            extract_vertical_stripes_gray_gravity(&gray8, width, height, 55, 2);
                        let mut zs = Vec::new();
                        let mut frame_pts = Vec::new();
                        for row_peaks in &rows {
                            for pt in triangulate_row_peaks(
                                row_peaks,
                                &cal.ir1_intrinsics,
                                &cal.ir1_distortion,
                                &cal.laser_planes,
                                100.0,
                                550.0,
                            ) {
                                zs.push(pt[2]);
                                frame_pts.push([pt[0] as f32, pt[1] as f32, pt[2] as f32]);
                            }
                        }
                        last_dist = if zs.is_empty() {
                            DistanceTelemetry::default()
                        } else {
                            evaluate_distance_z(&zs)
                        };
                        let was_lost = tracker.is_lost();
                        let fuse_ok = tracker.update_frame(
                            laser_frames,
                            t_start.elapsed().as_secs_f64(),
                            FrameTrackingObs {
                                valid_points: frame_pts.len(),
                                markers_seen: last_markers,
                                in_working_range: last_dist.zone == DistanceZone::Optimal
                                    || last_dist.optimal_ratio >= 0.25,
                                icp_rms_mm: None,
                                motion_delta_mm: None,
                            },
                        );
                        if !was_lost && tracker.is_lost() {
                            print!("\x07");
                        }
                        if fuse_ok {
                            let room = 2_000_000usize.saturating_sub(raw_points.len());
                            raw_points.extend_from_slice(&frame_pts[..frame_pts.len().min(room)]);
                        }
                    } else {
                        marker_frames += 1;
                        let blobs = detect_bright_blobs(&gray8, width, height, 200, 12, 4000);
                        last_markers = blobs.len();
                    }
                }
                SessionPacket::Ir2 { .. } => {}
            }
        }

        if fps_timer.elapsed() >= Duration::from_secs(1) {
            fps_display = fps_frames as f64 / fps_timer.elapsed().as_secs_f64();
            fps_frames = 0;
            fps_timer = Instant::now();
        }

        if last_draw.elapsed() >= Duration::from_millis(100) {
            last_draw = Instant::now();
            let status_badge = if !scanning && !ever_started {
                "\x1b[1;33mARMED — press Raptor Start button (or 's') to scan\x1b[0m"
            } else if !scanning {
                "\x1b[33mPAUSED — press Raptor Start button (or 's') to resume\x1b[0m"
            } else if tracker.is_lost() {
                "\x1b[1;31mTRACKING LOST (holding cloud — aim back to relocalize)\x1b[0m"
            } else {
                "\x1b[32mSCANNING\x1b[0m"
            };
            let track_line = match tracker.state() {
                TrackingState::Idle => "\x1b[90mIDLE (waiting for target)\x1b[0m".to_string(),
                TrackingState::Locked => "\x1b[32mLOCKED\x1b[0m".to_string(),
                TrackingState::Degraded(r) => format!("\x1b[33mDEGRADED ({r})\x1b[0m"),
                TrackingState::Lost(r) => {
                    format!("\x1b[1;31mLOST ({r}) — aim back at scanned area/markers\x1b[0m")
                }
            };
            let recent_trace: String = tracker
                .trace
                .iter()
                .rev()
                .take(3)
                .rev()
                .map(|ev| {
                    format!(
                        "  [{:5.1}s f#{}] {}\x1b[K\n",
                        ev.timestamp_secs, ev.frame_index, ev.message
                    )
                })
                .collect();
            print!(
                "\x1b[H\
                 \x1b[1;36m=== CrealityRaptorReverse — Stage 1: Live Point-Cloud Scan ({}) ===\x1b[0m\x1b[K\n\
                 State   : {status_badge}  |  FPS: {fps_display:4.1}  |  Elapsed: {:5.1}s\x1b[K\n\
                 Tracking: {track_line}  (lost={} reloc={} dropped={})\x1b[K\n\
                 Distance: {}\x1b[K\n\
                 Frames  : laser={laser_frames}  marker={marker_frames}  imu={imu_packets}  markers_seen={last_markers}\x1b[K\n\
                 Cloud   : {} raw points captured\x1b[K\n\
                 Hardware: exposure={}us  laser_pwr={}/4  blue_leds={}  white_leds={}  zoom={zoom_level:.2}x\x1b[K\n\
                 Button  : {last_button_msg}\x1b[K\n\
                 \x1b[90mControls: Raptor buttons OR s/p start/pause | [ / ] exposure | - / + laser | b/w LEDs | q finish\x1b[0m\x1b[K\n\
                 \x1b[90mTracking Trace (recent):\x1b[0m\x1b[K\n\
                 {recent_trace}\x1b[J",
                cfg.mode.as_str(),
                t_start.elapsed().as_secs_f64(),
                tracker.lost_count,
                tracker.relocalized_count,
                tracker.dropped_frames,
                render_distance_bar(&last_dist),
                raw_points.len(),
                cfg.exposure_us,
                cfg.laser_power,
                if cfg.enable_blue_markers { "ON " } else { "OFF" },
                if cfg.enable_white_leds { "ON " } else { "OFF" },
            );
            let _ = io::stdout().flush();
        }

        if !got_packet {
            thread::sleep(Duration::from_millis(5));
        }
    }

    drop(term);
    session.stop();
    print_scan_summary(
        cfg.mode.as_str(),
        t_start.elapsed().as_secs_f64(),
        laser_frames,
        marker_frames,
        imu_packets,
        raw_points.len(),
        &tracker,
    );
    let colors = capture_optional_colors(color_mapping, &dev, &xu_client, cal, &raw_points);
    post_scan_workflow(&out_prefix, &raw_points, colors.as_deref())
}

fn print_scan_summary(
    mode: &str,
    elapsed_s: f64,
    laser_frames: u64,
    marker_frames: u64,
    imu_packets: u64,
    points: usize,
    tracker: &TrackingMonitor,
) {
    println!("=== Scan Summary ({mode}) ===");
    println!("  Elapsed : {elapsed_s:.1}s");
    println!("  Frames  : laser={laser_frames}  marker={marker_frames}  imu={imu_packets}");
    println!("  Cloud   : {points} raw points captured");
    if tracker.lost_count > 0 || !tracker.trace.is_empty() {
        println!(
            "  Tracking: losses={}, relocalizations={}, frozen_frames={}",
            tracker.lost_count, tracker.relocalized_count, tracker.dropped_frames
        );
        for ev in tracker.trace.iter().rev().take(10).rev() {
            println!(
                "    [{:5.1}s frame #{}] {}",
                ev.timestamp_secs, ev.frame_index, ev.message
            );
        }
    }
}

fn capture_optional_colors(
    enabled: bool,
    dev: &raptor_usb::discovery::RaptorDevice,
    xu_client: &OrbbecXuClient<'_>,
    cal: &raptor_cal::RaptorCalibration,
    raw_points: &[[f32; 3]],
) -> Option<Vec<[u8; 3]>> {
    if !enabled || raw_points.is_empty() {
        return None;
    }
    let rgb_node = dev.camera(CameraRole::Rgb)?;
    let rgb_cam = V4l2Camera::open(&rgb_node.dev_path).ok()?;
    match capture_pulsed_rgb_keyframe(xu_client, &rgb_cam, 1280, 800, false) {
        Ok(kf) => {
            let pts64: Vec<[f64; 3]> = raw_points
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            let cols = sample_rgb_for_ir1_points(&pts64, &kf.rgb8, kf.width, kf.height, cal, [180, 180, 180]);
            println!("Captured pulsed RGB texture keyframe ({}x{}) and colorized {} points.", kf.width, kf.height, cols.len());
            Some(cols)
        }
        Err(e) => {
            eprintln!("Warning: RGB keyframe capture failed ({e}); saving uncolored cloud.");
            None
        }
    }
}

fn post_scan_workflow(
    out_prefix: &Path,
    raw_points: &[[f32; 3]],
    raw_colors: Option<&[[u8; 3]]>,
) -> Result<(), String> {
    if let Some(parent) = out_prefix.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }

    let ply_path = out_prefix.with_extension("ply");
    if raw_points.is_empty() {
        println!("Scan finished with 0 points (try aiming 150-400 mm at target).");
        return Ok(());
    }

    let f = File::create(&ply_path).map_err(|e| e.to_string())?;
    write_ply_points(f, raw_points, None, raw_colors).map_err(|e| e.to_string())?;
    println!(
        "\nSaved raw point cloud ({} points) -> {}",
        raw_points.len(),
        ply_path.display()
    );

    let choice = prompt_line(
        "Open meshing settings now? (y = mesh & export, n = stop here to edit cloud in UI)",
        "n",
    );
    if !matches!(choice.to_lowercase().as_str(), "y" | "yes") {
        println!(
            "Done. Edit {} in the UI or run `raptor-cli mesh {}` later.",
            ply_path.display(),
            ply_path.display()
        );
        return Ok(());
    }

    interactive_mesh_prompt(raw_points, out_prefix)
}

/// Stage 2/3: Interactive meshing & export of any saved or UI-edited PLY point cloud.
pub fn cmd_mesh(args: &[String]) -> Result<(), String> {
    let input_ply = PathBuf::from(
        args.first()
            .map(String::as_str)
            .ok_or("Usage: raptor-cli mesh <INPUT.ply> [--out PREFIX]")?,
    );
    let mut out_prefix = input_ply.with_extension("");
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--out" {
            i += 1;
            out_prefix = PathBuf::from(args.get(i).ok_or("--out requires a path prefix")?);
        }
        i += 1;
    }

    let file = File::open(&input_ply)
        .map_err(|e| format!("Failed to open {}: {e}", input_ply.display()))?;
    let cloud = read_ply_points(file).map_err(|e| format!("Failed to read PLY: {e}"))?;
    println!(
        "Loaded {} points from {}",
        cloud.positions.len(),
        input_ply.display()
    );

    interactive_mesh_prompt(&cloud.positions, &out_prefix)
}

fn interactive_mesh_prompt(points_f32: &[[f32; 3]], out_prefix: &Path) -> Result<(), String> {
    println!("\n=== Stage 2: Meshing & Export Settings ===");
    let voxel_mm: f32 = prompt_line("Mesh resolution / voxel size (mm, 0.05..2.0)", "0.5")
        .parse()
        .unwrap_or(0.5);
    let hole_mm: f32 = prompt_line("Max hole-fill perimeter (mm, 0 = off)", "80.0")
        .parse()
        .unwrap_or(80.0);
    let smooth_str = prompt_line("Smoothing strength (none|low|medium|high)", "medium");
    let smooth = match smooth_str.to_lowercase().as_str() {
        "none" => None,
        "low" => Some(SmoothStrength::Low),
        "high" => Some(SmoothStrength::High),
        _ => Some(SmoothStrength::Medium),
    };
    let tris_str = prompt_line("Target triangle count (0 = keep full resolution)", "0");
    let target_tris = tris_str.parse::<usize>().ok().filter(|&n| n > 0);
    let fmt = prompt_line("Export format (stl|obj|glb|all)", "all");

    let pts64: Vec<[f64; 3]> = points_f32
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    let nrms64 = estimate_normals(&pts64, (voxel_mm as f64 * 3.0).max(1.5));

    let mut tsdf = TsdfVolume::new(voxel_mm);
    tsdf.integrate_points(&pts64, &nrms64, None, &Pose3::identity());
    let mut mesh = tsdf.extract_mesh(1.0);
    if mesh.indices.is_empty() {
        return Err("No TSDF triangles extracted—try a slightly larger voxel size.".into());
    }

    let filled = if hole_mm > 0.0 {
        fill_holes(&mut mesh.vertices, &mut mesh.indices, hole_mm)
    } else {
        0
    };
    if let Some(strength) = smooth {
        taubin_smooth_preset(&mut mesh.vertices, &mesh.indices, strength);
    }
    if let Some(target) = target_tris {
        let (dv, dt) = decimate_qem_to_target(&mesh.vertices, &mesh.indices, target);
        mesh.vertices = dv;
        mesh.indices = dt;
    }
    let normals = recompute_normals(&mesh.vertices, &mesh.indices);

    let want = fmt.to_lowercase();
    if want == "stl" || want == "all" {
        let p = out_prefix.with_extension("stl");
        write_stl_binary(
            File::create(&p).map_err(|e| e.to_string())?,
            &mesh.vertices,
            &mesh.indices,
        )
        .map_err(|e| e.to_string())?;
        println!("Exported STL -> {}", p.display());
    }
    if want == "obj" || want == "all" {
        let p = out_prefix.with_extension("obj");
        write_obj_mesh(
            File::create(&p).map_err(|e| e.to_string())?,
            &mesh.vertices,
            Some(&normals),
            &mesh.indices,
        )
        .map_err(|e| e.to_string())?;
        println!("Exported OBJ -> {}", p.display());
    }
    if want == "glb" || want == "all" {
        let p = out_prefix.with_extension("glb");
        write_glb_mesh(
            File::create(&p).map_err(|e| e.to_string())?,
            &mesh.vertices,
            Some(&normals),
            &mesh.indices,
        )
        .map_err(|e| e.to_string())?;
        println!("Exported GLB -> {}", p.display());
    }
    println!(
        "Meshing complete: {} verts, {} tris (+{} hole-fill tris).",
        mesh.vertices.len(),
        mesh.indices.len(),
        filled
    );
    Ok(())
}

/// Read-only live CBR1 calibration board verification wizard (never writes scanner flash).
pub fn cmd_calibrate(args: &[String]) -> Result<(), String> {
    let mut qr_board: Option<CalibrationBoard> = None;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--qr" {
            i += 1;
            let payload = args.get(i).ok_or("--qr requires CBR1 QR payload string")?;
            qr_board = Some(CalibrationBoard::from_qr_payload(payload)?);
        }
        i += 1;
    }

    let flash_raw = std::fs::read("captures/calib/flash_0x200000.bin")
        .map_err(|e| format!("Run `raptor-cli dump-cal` first: {e}"))?;
    let profiles = orbbec_flash::parse_laser_flash_blob(&flash_raw)?;
    let cal = profiles
        .iter()
        .find(|p| p.ir1_intrinsics.width == 1920 && p.ir1_intrinsics.height == 1200)
        .unwrap_or(&profiles[0]);

    let dev = discovery::discover()
        .map_err(|e| e.to_string())?
        .into_iter()
        .next()
        .ok_or("No CR-Scan Raptor (2bc5:06a8) found")?;

    let cfg = ScanSessionConfig {
        mode: WorkMode::LaserLines,
        enable_blue_markers: true,
        enable_white_leds: false,
        ..Default::default()
    };
    let mut session = ScanSession::start(&dev, cfg).map_err(|e| e.to_string())?;
    let term = RawTermGuard::enter();

    let mut dots_seen = 0usize;
    let mut flatness_rms: Option<f64> = None;
    let mut last_dist = DistanceTelemetry::default();
    let mut last_draw = Instant::now();

    loop {
        if let Some(b'q' | b'Q' | 27 | b'\n' | b'\r') = term.poll_key() {
            break;
        }
        while let Ok(pkt) = session.try_recv() {
            if let SessionPacket::Ir1 {
                width,
                height,
                gray8,
                is_laser_frame,
                ..
            } = pkt
            {
                if is_laser_frame {
                    let rows = extract_vertical_stripes_gray_gravity(&gray8, width, height, 55, 2);
                    let mut pts = Vec::new();
                    for rp in &rows {
                        pts.extend(triangulate_row_peaks(
                            rp,
                            &cal.ir1_intrinsics,
                            &cal.ir1_distortion,
                            &cal.laser_planes,
                            120.0,
                            500.0,
                        ));
                    }
                    if pts.len() >= 30
                        && let Some((plane, _)) =
                            raptor_slam::editing::remove_dominant_plane(&pts, 2.0, 40)
                    {
                        let (_, stats) = metrology::compute_plane_deviations(
                            &pts,
                            [plane[0], plane[1], plane[2]],
                            plane[3],
                            0.1,
                        );
                        flatness_rms = Some(stats.rms_mm);
                        let zs: Vec<f64> = pts.iter().map(|p| p[2]).collect();
                        last_dist = evaluate_distance_z(&zs);
                    }
                } else {
                    let blobs = detect_bright_blobs(&gray8, width, height, 190, 15, 5000);
                    dots_seen = blobs.iter().filter(|b| b.circularity > 0.65).count();
                }
            }
        }

        if last_draw.elapsed() >= Duration::from_millis(120) {
            last_draw = Instant::now();
            let board_tag = qr_board
                .as_ref()
                .map(|b| format!("CBR1 {} ({} pts)", b.serial, b.points_mm.len()))
                .unwrap_or_else(|| "CBR1 (38 fiducials expected)".into());
            let rms_str = flatness_rms
                .map(|r| format!("{r:.4} mm"))
                .unwrap_or_else(|| "—".into());
            print!(
                "\x1b[H\
                 \x1b[1;35m=== CrealityRaptorReverse — Calibration Verification (Read-Only) ===\x1b[0m\x1b[K\n\
                 Board   : {board_tag}\x1b[K\n\
                 Fiducial: {dots_seen:2} / 38 circular dots detected\x1b[K\n\
                 Distance: {}\x1b[K\n\
                 Flatness: Laser-plane RMS on board = {rms_str}\x1b[K\n\
                 \x1b[90mPress q or Enter to exit (never writes to scanner flash).\x1b[0m\x1b[K\n",
                render_distance_bar(&last_dist),
            );
            let _ = io::stdout().flush();
        }
        thread::sleep(Duration::from_millis(5));
    }

    drop(term);
    session.stop();
    println!(
        "Calibration check finished (last dots={dots_seen}/38, flatness_rms={flatness_rms:?} mm)."
    );
    Ok(())
}
