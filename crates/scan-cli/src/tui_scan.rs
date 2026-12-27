//! Interactive ANSI terminal HUD for staged scanning (`raptor-cli scan`),
//! post-scan meshing (`raptor-cli mesh`), and CBR1 calibration verification (`raptor-cli calibrate`).

use std::ffi::c_void;
use std::fs::File;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use scan_api::{ScanMode, TrackingMode};
use scan_cal::board::{
    CalibrationBoard, DetectedBlob, RetroDetectorTuning, detect_retro_markers,
    triangulate_stereo_markers,
};
use scan_cal::texture::sample_rgb_for_ir1_points;
use scan_cal::triangulate::{
    SpeckleMatchGates, extract_vertical_stripes_adaptive, stereo_speckle_to_points, triangulate_stereo_laser,
};
use scan_driver::hid::RaptorButton;
use scan_driver::orbbec_xu::{
    OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_EMITTER_DRIVE_MIN,
    PROP_LASER_EXPOSURE, WorkMode,
};
use scan_driver::texture::capture_rgb_keyframe;
use scan_driver::v4l2::V4l2Camera;
use scan_driver::xu::XuHandle;
use scan_driver::{CameraRole, DiscoveredScanner, ScannerRegistry, SessionConfig, SessionPacket};
use scan_geom::{
    SmoothStrength, decimate_qem_to_target, fill_holes, recompute_normals, taubin_smooth_preset,
};
use scan_io::mesh_export::{write_glb_mesh, write_obj_mesh, write_ply_points, write_stl_binary};
use scan_io::mesh_import::read_ply_points;
use scan_slam::multiscan::estimate_normals;
use scan_slam::{
    DistanceTelemetry, DistanceZone, FrameTrackingObs, GlobalMarkerMap, Pose3, TrackingMonitor,
    TrackingMonitorConfig, TrackingState, TsdfVolume, evaluate_distance_z,
};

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
    fn read(fd: i32, buf: *mut c_void, count: usize) -> isize;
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
        let mut b = 0u8;
        let n = unsafe { read(STDIN_FD, (&raw mut b).cast::<c_void>(), 1) };
        if n == 1 { Some(b) } else { None }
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
    let mut auto_start = false;
    let mut load_markers_path: Option<PathBuf> = None;
    let mut save_markers_path: Option<PathBuf> = None;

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
            "--load-markers" => {
                i += 1;
                load_markers_path = Some(PathBuf::from(
                    args.get(i).ok_or("--load-markers requires a file path")?,
                ));
            }
            "--save-markers" => {
                i += 1;
                save_markers_path = Some(PathBuf::from(
                    args.get(i).ok_or("--save-markers requires a file path")?,
                ));
            }
            "--auto-start" => {
                auto_start = true;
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
            println!(
                "  [1] Blue Laser (7-line + Markers)       — 0.02 mm metrology, blue marker LEDs ON"
            );
            println!(
                "  [2] Blue Laser (7-line Markerless)      — 0.02 mm geometry/IMU, marker LEDs OFF"
            );
            println!(
                "  [3] Blue Laser (7-line + Color Texture) — 0.02 mm + pulsed white-LED RGB color"
            );
            println!("  [4] NIR Structured Light (Full-Res)     — markerless medium/large objects");
            println!("  [5] NIR Structured Light (Binned Fast)  — fast overview / face & body");
            prompt_line("Mode (1-5)", "1")
        }
    };

    let mut color_mapping = false;
    #[derive(Clone)]
    struct TuiScanCfg {
        mode: WorkMode,
        scan_mode: ScanMode,
        enable_blue_markers: bool,
        enable_white_leds: bool,
        exposure_us: u32,
        laser_power: u8,
    }
    let mut cfg = match mode_choice.to_lowercase().as_str() {
        "1" | "laser" | "laser-markers" => TuiScanCfg {
            mode: WorkMode::LaserLines,
            scan_mode: ScanMode::BlueLaser7Line,
            enable_blue_markers: true,
            enable_white_leds: false,
            exposure_us: 2403,
            laser_power: 4,
        },
        "2" | "laser-geo" | "laser-markerless" => TuiScanCfg {
            mode: WorkMode::LaserLines,
            scan_mode: ScanMode::BlueLaser7Line,
            enable_blue_markers: false,
            enable_white_leds: false,
            exposure_us: 2403,
            laser_power: 4,
        },
        "3" | "laser-color" | "color" => {
            color_mapping = true;
            TuiScanCfg {
                mode: WorkMode::LaserLines,
                scan_mode: ScanMode::BlueLaser7Line,
                enable_blue_markers: true,
                // Color mapping streams the RGB camera for ambient-light keyframes.
                // A white flood pulse is NOT possible: prop 157 writes after the
                // sync config permanently collapse laser output (sweep 2026-12-08).
                enable_white_leds: true,
                exposure_us: 2403,
                laser_power: 4,
            }
        }
        "4" | "nir" | "nir-full" => TuiScanCfg {
            mode: WorkMode::ChipScaleSpeckle,
            scan_mode: ScanMode::NirStructuredLight,
            enable_blue_markers: false,
            enable_white_leds: false,
            exposure_us: 2403,
            laser_power: 4,
        },
        "5" | "nir-binned" | "binned" => TuiScanCfg {
            mode: WorkMode::SensorBinnedSpeckle,
            scan_mode: ScanMode::NirBinned,
            enable_blue_markers: false,
            enable_white_leds: false,
            exposure_us: 2403,
            laser_power: 4,
        },
        other => {
            return Err(format!(
                "unknown scan mode '{other}' (expected 1..5, laser-markers, laser-geo, laser-color, nir, nir-binned)"
            ));
        }
    };

    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = registry
        .discover_all()
        .map_err(|e| e.to_string())?
        .into_iter()
        .next()
        .ok_or("No supported 3D scanner found")?;
    let driver = registry
        .driver_for(&dev.info.driver_id)
        .ok_or_else(|| format!("Driver '{}' not registered", dev.info.driver_id))?;
    let ir1_path = dev
        .camera(CameraRole::Ir1)
        .ok_or("IR1 camera missing")?
        .dev_path
        .clone();

    let session_cfg = SessionConfig {
        scan_mode: cfg.scan_mode,
        blue_marker_light: None,
        tracking_mode: if cfg.enable_blue_markers {
            TrackingMode::Marker
        } else {
            TrackingMode::Geometry
        },
        exposure_us: cfg.exposure_us,
        gain: 1000,
        laser_power: cfg.laser_power,
        enable_rgb: cfg.enable_white_leds,
        enable_imu: dev.info.capabilities.has_imu,
        start_armed: true,
    };
    let mut session = driver
        .start_session(&dev, session_cfg)
        .map_err(|e| format!("Session start failed: {e}"))?;
    let xu = XuHandle::open(&ir1_path).map_err(|e| e.to_string())?;
    let xu_client = OrbbecXuClient::new(&xu);
    let (cal_owned, _) = driver.load_calibration(&dev, cfg.scan_mode)?;
    let cal = &cal_owned;
    let mut synchronizer = scan_driver::sync::StereoSynchronizer::default();
    let mut registration = scan_slam::live::LiveRegistration::default();
    let mut marker_timestamp: Option<i64> = None;

    let term = RawTermGuard::enter();

    let mut raw_points: Vec<[f32; 3]> = Vec::new();
    let mut scanning = auto_start;
    let mut ever_started = auto_start;
    if auto_start {
        let _ = session.set_emitters_active(true);
    }
    let mut zoom_level = 1.0f32;
    let mut last_button_msg = String::from("none (press Raptor Start button to begin)");
    let mut laser_frames = 0u64;
    let mut marker_frames = 0u64;
    let mut imu_packets = 0u64;
    let mut last_markers = 0usize;
    let mut last_marker_seen = Instant::now() - Duration::from_secs(10);
    let mut marker_map = if let Some(ref p) = load_markers_path {
        let m = GlobalMarkerMap::load_from_file(p)
            .map_err(|e| format!("Failed to load global markers {}: {e}", p.display()))?;
        println!(
            "Loaded {} frozen global markers from {}",
            m.len(),
            p.display()
        );
        m
    } else {
        GlobalMarkerMap::new()
    };
    let mut current_pose: Option<Pose3> = None;
    let mut last_ir2_blobs: Vec<DetectedBlob> = Vec::new();
    let mut last_ir2_gray: Option<(u32, u32, Vec<u8>)> = None;
    let mut last_matched_known = 0usize;
    let mut last_matched_time = Instant::now() - Duration::from_secs(10);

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
                    let colors =
                        capture_optional_colors(color_mapping, &dev, cal, &raw_points);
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
                    cfg.exposure_us = cfg.exposure_us.saturating_sub(200).max(PROP_EMITTER_DRIVE_MIN);
                    let _ = xu_client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
                }
                b']' => {
                    cfg.exposure_us = (cfg.exposure_us + 200).min(6000);
                    let _ = xu_client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
                }
                b'-' => {
                    cfg.laser_power = cfg.laser_power.saturating_sub(1);
                    last_button_msg = "Laser power control is unverified and disabled".into();
                }
                b'+' | b'=' => {
                    cfg.laser_power = (cfg.laser_power + 1).min(4);
                    last_button_msg = "Laser power control is unverified and disabled".into();
                }
                b'b' | b'B' => {
                    cfg.enable_blue_markers = !cfg.enable_blue_markers;
                    let _ =
                        xu_client.set_int(PROP_BLUE_LASER_MODE, i32::from(cfg.enable_blue_markers));
                }
                b'w' | b'W' => {
                    cfg.enable_white_leds = !cfg.enable_white_leds;
                    // No XU write: prop 157 after the sync config permanently
                    // collapses laser output (sweep 2026-12-08, L2/T2q). The flag
                    // only gates RGB keyframe capture (ambient light).
                    last_button_msg = format!(
                        "White LEDs: {} (ambient RGB keyframes; 157 writes disabled)",
                        if cfg.enable_white_leds { "on" } else { "off" }
                    );
                }
                _ => {}
            }
        }

        let mut got_packet = false;
        let mut handled = 0usize;
        while handled < 8
            && let Some(pkt) = session.try_recv()
        {
            handled += 1;
            got_packet = true;
            if let Some(error) = session.health().fatal_error {
                return Err(error);
            }
            let pkt = if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. }) {
                let Some(pair) = synchronizer.push(pkt) else {
                    continue;
                };
                if let SessionPacket::Ir2 {
                    width,
                    height,
                    gray8,
                    ..
                } = pair.ir2
                {
                    last_ir2_blobs = if cfg.mode == WorkMode::LaserLines {
                        detect_retro_markers(
                            &gray8,
                            width,
                            height,
                            &RetroDetectorTuning::default(),
                            scan_cal::StripeOrientation::Vertical,
                        )
                    } else {
                        scan_cal::board::detect_nir_markers(
                            &gray8,
                            width,
                            height,
                            Some(cal),
                            150.0,
                            650.0,
                        )
                    };
                    last_ir2_gray = Some((width, height, gray8));
                }
                pair.ir1
            } else {
                pkt
            };
            match pkt {
                SessionPacket::Imu(_) => imu_packets += 1,
                SessionPacket::Rgb(_) => {}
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
                        cfg.exposure_us = cfg.exposure_us.saturating_sub(200).max(PROP_EMITTER_DRIVE_MIN);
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
                    timestamp_us,
                    ..
                } => {
                    fps_frames += 1;
                    if !is_laser_frame {
                        let previous_pose = current_pose.take();
                        last_matched_known = 0;
                        let blobs = if cfg.mode == WorkMode::LaserLines {
                            detect_retro_markers(
                                &gray8,
                                width,
                                height,
                                &RetroDetectorTuning::default(),
                                scan_cal::StripeOrientation::Vertical,
                            )
                        } else {
                            scan_cal::board::detect_nir_markers(
                                &gray8,
                                width,
                                height,
                                Some(cal),
                                150.0,
                                650.0,
                            )
                        };
                        if !blobs.is_empty() {
                            last_markers = blobs.len();
                            last_marker_seen = Instant::now();
                            if scanning && cfg.enable_blue_markers {
                                let m3d = if cfg.mode == WorkMode::LaserLines {
                                    triangulate_stereo_markers(
                                        &blobs,
                                        &last_ir2_blobs,
                                        cal,
                                        2.,
                                        100.,
                                        550.,
                                    )
                                } else {
                                    scan_cal::board::triangulate_nir_markers(
                                        &blobs,
                                        &last_ir2_blobs,
                                        cal,
                                        150.0,
                                        650.0,
                                    )
                                };
                                let tol = 2.5;
                                if let Some(m) = marker_map.track_or_relocalize(
                                    &m3d,
                                    previous_pose,
                                    tol,
                                    tol,
                                    3,
                                    3.0,
                                ) {
                                    current_pose = Some(m.pose);
                                    marker_timestamp = Some(timestamp_us);
                                    last_matched_known = m.matched_known;
                                    last_matched_time = Instant::now();
                                } else if last_matched_time.elapsed() > Duration::from_millis(350) {
                                    last_matched_known = 0;
                                }
                            }
                        } else if !is_laser_frame
                            && last_marker_seen.elapsed() > Duration::from_millis(300)
                        {
                            last_markers = 0;
                            last_matched_known = 0;
                        }
                    }
                    if is_laser_frame || cfg.mode != WorkMode::LaserLines {
                        laser_frames += 1;
                        let pts64 = if cfg.mode == WorkMode::LaserLines {
                            if let Some((w2, h2, ref g2)) = last_ir2_gray {
                                let rows = extract_vertical_stripes_adaptive(
                                    &gray8, width, height, 4, 2, 24,
                                );
                                let rows2 = extract_vertical_stripes_adaptive(g2, w2, h2, 4, 2, 24);
                                triangulate_stereo_laser(&rows, &rows2, cal)
                            } else {
                                Vec::new()
                            }
                        } else if let Some((w2, h2, ref g2)) = last_ir2_gray
                            && w2 == width
                            && h2 == height
                        {
                            stereo_speckle_to_points(
                                &gray8,
                                g2,
                                width,
                                height,
                                cal,
                                if width <= 960 { 12 } else { 20 },
                                150.,
                                650.,
                                SpeckleMatchGates::default(),
                            )
                        } else {
                            Vec::new()
                        };
                        let front_offset_mm = dev.info.capabilities.optical_to_front_mm as f64;
                        let zs: Vec<f64> = pts64
                            .iter()
                            .map(|&p| {
                                (cal.scanner_forward_distance_mm(p) - front_offset_mm).max(0.0)
                            })
                            .collect();
                        last_dist = if zs.len() < 15 {
                            DistanceTelemetry::default()
                        } else {
                            evaluate_distance_z(&zs)
                        };
                        if !scanning {
                            continue;
                        }
                        let was_lost = tracker.is_lost();
                        let matched_known_markers =
                            if cfg.enable_blue_markers && !marker_map.is_empty() {
                                Some(last_matched_known)
                            } else {
                                None
                            };
                        let fuse_ok = tracker.update_frame(
                            laser_frames,
                            t_start.elapsed().as_secs_f64(),
                            FrameTrackingObs {
                                valid_points: pts64.len(),
                                markers_seen: last_markers,
                                matched_known_markers,
                                in_working_range: last_dist.zone == DistanceZone::Optimal
                                    || last_dist.median_mm.is_some(),
                                icp_rms_mm: None,
                                motion_delta_mm: None,
                            },
                        );
                        if !was_lost && tracker.is_lost() {
                            print!("\x07");
                        }
                        let pose = current_pose.filter(|_| {
                            marker_timestamp
                                .is_some_and(|t| timestamp_us >= t && timestamp_us - t <= 40_000)
                        });
                        if fuse_ok
                            && let Some(frame) =
                                registration.register(&pts64, pose, cfg.enable_blue_markers)
                        {
                            let pose = frame.pose;
                            let room = 2_000_000usize.saturating_sub(raw_points.len());
                            for p in pts64.iter().take(room) {
                                let w = pose.transform_point(*p);
                                raw_points.push([w[0] as f32, w[1] as f32, w[2] as f32]);
                            }
                        }
                    } else {
                        marker_frames += 1;
                    }
                }
                SessionPacket::Ir2 { .. } => unreachable!(),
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
                if cfg.enable_blue_markers {
                    "ON "
                } else {
                    "OFF"
                },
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
    if let Some(ref p) = save_markers_path
        && !marker_map.is_empty()
    {
        marker_map
            .save_to_file(p)
            .map_err(|e| format!("Failed to save global markers {}: {e}", p.display()))?;
        println!(
            "Saved {} global markers -> {}",
            marker_map.len(),
            p.display()
        );
    }
    print_scan_summary(
        cfg.mode.as_str(),
        t_start.elapsed().as_secs_f64(),
        laser_frames,
        marker_frames,
        imu_packets,
        raw_points.len(),
        &tracker,
    );
    let colors = capture_optional_colors(color_mapping, &dev, cal, &raw_points);
    if auto_start {
        return save_raw_cloud_only(&out_prefix, &raw_points, colors.as_deref());
    }
    post_scan_workflow(&out_prefix, &raw_points, colors.as_deref())
}

fn save_raw_cloud_only(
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
        println!("Scan finished with 0 points.");
        return Ok(());
    }
    let f = File::create(&ply_path).map_err(|e| e.to_string())?;
    write_ply_points(f, raw_points, None, raw_colors).map_err(|e| e.to_string())?;
    println!(
        "Saved raw point cloud ({} points) -> {}",
        raw_points.len(),
        ply_path.display()
    );
    Ok(())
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
    dev: &DiscoveredScanner,
    cal: &scan_cal::ScannerCalibration,
    raw_points: &[[f32; 3]],
) -> Option<Vec<[u8; 3]>> {
    if !enabled || raw_points.is_empty() {
        return None;
    }
    let rgb_node = dev.camera(CameraRole::Rgb)?;
    let rgb_cam = V4l2Camera::open(&rgb_node.dev_path).ok()?;
    match capture_rgb_keyframe(&rgb_cam, 1280, 800) {
        Ok(kf) => {
            let pts64: Vec<[f64; 3]> = raw_points
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            let cols = sample_rgb_for_ir1_points(
                &pts64,
                &kf.rgb8,
                kf.width,
                kf.height,
                cal,
                [180, 180, 180],
            );
            println!(
                "Captured pulsed RGB texture keyframe ({}x{}) and colorized {} points.",
                kf.width,
                kf.height,
                cols.len()
            );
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
        println!(
            "Scan finished with 0 points (try aiming {}-{} mm at target).",
            scan_slam::distance::OPTIMAL_MIN_MM,
            scan_slam::distance::OPTIMAL_MAX_MM
        );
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
    let requested_voxel: f32 = prompt_line("Mesh resolution / voxel size (mm, 0.02..2.0)", "0.5")
        .parse()
        .unwrap_or(0.5);
    let voxel = scan_api::resolution::normalize_voxel_mm(requested_voxel);
    let voxel_mm = voxel.effective_mm;
    if voxel.clamped {
        println!(
            "  note: requested {:.2} mm outside supported 0.02–2.00 mm — using {voxel_mm:.2} mm",
            voxel.requested_mm
        );
    }
    if voxel.experimental {
        println!(
            "  note: {voxel_mm:.2} mm is experimental (< 0.10 mm): accuracy benefit and performance are not yet validated"
        );
    }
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

/// Load CBR1 QR payload from `--qr`, `~/.config/open3dscan/cbr1_qr.txt`, or `captures/calib/cbr1_qr.txt`.
fn load_default_cbr1_board(explicit_qr: Option<&str>) -> Result<CalibrationBoard, String> {
    if let Some(payload) = explicit_qr {
        return CalibrationBoard::from_qr_payload(payload);
    }
    let mut candidates = Vec::new();
    if let Ok(home) = std::env::var("HOME") {
        candidates.push(PathBuf::from(&home).join(".config/open3dscan/cbr1_qr.txt"));
    }
    candidates.push(PathBuf::from("captures/calib/cbr1_qr.txt"));
    for path in candidates {
        if let Ok(raw) = std::fs::read_to_string(&path) {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                return CalibrationBoard::from_qr_payload(trimmed);
            }
        }
    }
    Err(
        "No CBR1 QR payload supplied. Pass `--qr \"<81 tokens>\"` or save it in ~/.config/open3dscan/cbr1_qr.txt"
            .into(),
    )
}

/// Read-only live CBR1 calibration board verification & factory health check (never writes scanner flash).
pub fn cmd_calibrate(args: &[String]) -> Result<(), String> {
    let mut explicit_qr: Option<String> = None;
    let mut health_check = false;
    let mut exposure_us: u32 = 1800;
    let mut explicit_exposure = false;
    let mut white_led_lvl: u8 = 0;
    let mut duration_secs: f64 = 4.0;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--qr" => {
                i += 1;
                explicit_qr = Some(
                    args.get(i)
                        .ok_or("--qr requires CBR1 QR payload string")?
                        .clone(),
                );
            }
            "--health-check" => health_check = true,
            "--exposure" => {
                i += 1;
                exposure_us = args
                    .get(i)
                    .ok_or("--exposure requires microseconds")?
                    .parse()
                    .map_err(|e| format!("invalid --exposure: {e}"))?;
                explicit_exposure = true;
            }
            "--white-led" => {
                i += 1;
                white_led_lvl = args
                    .get(i)
                    .ok_or("--white-led requires 0..4")?
                    .parse()
                    .map_err(|e| format!("invalid --white-led: {e}"))?;
            }
            "--seconds" => {
                i += 1;
                duration_secs = args
                    .get(i)
                    .ok_or("--seconds requires float")?
                    .parse()
                    .map_err(|e| format!("invalid --seconds: {e}"))?;
            }
            other => return Err(format!("Unknown calibrate flag '{other}'")),
        }
        i += 1;
    }

    let board = load_default_cbr1_board(explicit_qr.as_deref())?;
    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = registry
        .discover_all()
        .map_err(|e| e.to_string())?
        .into_iter()
        .next()
        .ok_or("No supported 3D scanner found")?;
    let driver = registry
        .driver_for(&dev.info.driver_id)
        .ok_or_else(|| format!("Driver '{}' not registered", dev.info.driver_id))?;

    let (cal, _) = driver.load_calibration(&dev, ScanMode::BlueLaser7Line)?;

    let cfg = SessionConfig {
        scan_mode: ScanMode::BlueLaser7Line,
        tracking_mode: TrackingMode::Marker,
        exposure_us,
        gain: 1000,
        enable_rgb: false,
        start_armed: false,
        ..Default::default()
    };
    let mut session = driver.start_session(&dev, cfg).map_err(|e| e.to_string())?;
    let _ = session.set_white_led_level(white_led_lvl);

    if health_check {
        let res = run_headless_cbr1_health_check(
            &mut *session,
            &cal,
            &board,
            exposure_us,
            !explicit_exposure,
            white_led_lvl,
            duration_secs,
        );
        session.stop();
        return res;
    }

    let term = RawTermGuard::enter();
    let mut sync = scan_driver::sync::StereoSynchronizer::with_tolerance_us(15_000);
    let mut frames_seen = 0u64;
    let mut laser_enabled = true;
    let mut last_eval: Option<scan_cal::cbr1::StereoCbr1Evaluation> = None;
    let mut last_laser: Option<scan_cal::cbr1::LaserBoardEvaluation> = None;
    let mut last_draw = Instant::now();

    loop {
        if let Some(key) = term.poll_key() {
            match key {
                b'q' | b'Q' | 27 | b'\n' | b'\r' => break,
                b'+' | b'=' => {
                    exposure_us = (exposure_us + 300).min(12000);
                    let _ = session.set_exposure_us(exposure_us);
                }
                b'-' | b'_' => {
                    exposure_us = exposure_us.saturating_sub(300).max(300);
                    let _ = session.set_exposure_us(exposure_us);
                }
                b'l' | b'L' => {
                    white_led_lvl = (white_led_lvl + 1) % 5;
                    let _ = session.set_white_led_level(white_led_lvl);
                }
                b'b' | b'B' => {
                    laser_enabled = !laser_enabled;
                    let _ = session.set_laser_enabled(laser_enabled);
                }
                _ => {}
            }
        }

        let mut cal_handled = 0usize;
        while cal_handled < 8
            && let Some(pkt) = session.try_recv()
        {
            cal_handled += 1;
            if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. })
                && let Some(pair) = sync.push(pkt)
            {
                let (
                    SessionPacket::Ir1 {
                        width,
                        height,
                        gray8: g1,
                        ..
                    },
                    SessionPacket::Ir2 { gray8: g2, .. },
                ) = (pair.ir1, pair.ir2)
                else {
                    continue;
                };
                frames_seen += 1;
                let eval =
                    scan_cal::cbr1::evaluate_cbr1_stereo_frame(&g1, &g2, width, height, &cal, &board);
                if laser_enabled
                    && let Some(ref pose) = eval.board_to_ir1
                {
                    last_laser = Some(scan_cal::cbr1::evaluate_cbr1_laser_on_board(
                        &g1, &g2, width, height, &cal, &board, pose,
                    ));
                }
                last_eval = Some(eval);
            }
        }

        if last_draw.elapsed() >= Duration::from_millis(120) {
            last_draw = Instant::now();
            let (ir1_info, ir2_info, stereo_info, cmm_str, scale_str, reproj_str, pose_str) =
                if let Some(ref ev) = last_eval {
                    (
                        format!(
                            "{:2}/38 indexed ({:2} blobs, 4-big={})",
                            ev.ir1.indexed_dots.len(),
                            ev.ir1.all_blobs.len(),
                            if ev.ir1.large_fiducials_raw_uv.is_some() { "LOCK" } else { "no" }
                        ),
                        format!(
                            "{:2}/38 indexed ({:2} blobs, 4-big={})",
                            ev.ir2.indexed_dots.len(),
                            ev.ir2.all_blobs.len(),
                            if ev.ir2.large_fiducials_raw_uv.is_some() { "LOCK" } else { "no" }
                        ),
                        format!("{:2}/38 CMM stereo dots", ev.stereo_dots.len()),
                        if ev.board_to_ir1.is_some() {
                            format!("{:.4} mm (max {:.4} mm)", ev.cmm_rms_3d_mm, ev.cmm_max_3d_mm)
                        } else {
                            "—".into()
                        },
                        if ev.board_to_ir1.is_some() {
                            format!("{:+.3} mm / 180 mm ({:.5}x)", ev.scale_error_180mm_mm, ev.scale_factor)
                        } else {
                            "—".into()
                        },
                        if ev.board_to_ir1.is_some() {
                            format!(
                                "stereo {:.3} px | model {:.3} px | skew {:.3} mm",
                                ev.stereo_reproj_rms_px, ev.model_reproj_rms_px, ev.max_ray_skew_mm
                            )
                        } else {
                            "—".into()
                        },
                        if ev.board_to_ir1.is_some() {
                            format!(
                                "dist {:.1} mm | tilt {:.1}° (X {:+.1}°, Y {:+.1}°)",
                                ev.board_distance_mm,
                                ev.board_tilt_deg,
                                ev.board_tilt_xy_deg[0],
                                ev.board_tilt_xy_deg[1]
                            )
                        } else {
                            "—".into()
                        },
                    )
                } else {
                    ("—".into(), "—".into(), "—".into(), "—".into(), "—".into(), "—".into(), "—".into())
                };
            let laser_str = if let Some(ref le) = last_laser {
                format!(
                    "RMS {:.4} mm | depth RMS {:.4} mm ({} samples)",
                    le.overall_rms_offset_mm,
                    le.overall_rms_depth_mm,
                    le.samples.len()
                )
            } else {
                "—".into()
            };

            print!(
                "\x1b[H\
                 \x1b[1;35m=== Open3DScan — Topological CBR1 Factory Health Check (Read-Only) ===\x1b[0m\x1b[K\n\
                 Board     : CBR1 {} (38 CMM + 4 fiducials)\x1b[K\n\
                 Stream    : {frames_seen} pairs | Exp={exposure_us} us | WhiteLED={white_led_lvl}/4 | Laser={}\x1b[K\n\
                 IR1 Grid  : {ir1_info}\x1b[K\n\
                 IR2 Grid  : {ir2_info}\x1b[K\n\
                 Stereo    : {stereo_info}\x1b[K\n\
                 3D CMM RMS: {cmm_str}\x1b[K\n\
                 Scale 180 : {scale_str}\x1b[K\n\
                 Reproj    : {reproj_str}\x1b[K\n\
                 Board Pose: {pose_str}\x1b[K\n\
                 7-Lasers  : {laser_str}\x1b[K\n\
                 \x1b[90mKeys: +/- Exposure | l White LED (0..4) | b Toggle Laser | q/Enter exit.\x1b[0m\x1b[K\n",
                board.serial,
                if laser_enabled { "ON" } else { "OFF" }
            );
            let _ = io::stdout().flush();
        }
        thread::sleep(Duration::from_millis(5));
    }

    drop(term);
    session.stop();
    Ok(())
}

fn run_headless_cbr1_health_check(
    session: &mut dyn scan_driver::ScannerSession,
    cal: &scan_cal::ScannerCalibration,
    board: &CalibrationBoard,
    mut exposure_us: u32,
    auto_expose: bool,
    white_led_lvl: u8,
    duration_secs: f64,
) -> Result<(), String> {
    let mut sync = scan_driver::sync::StereoSynchronizer::with_tolerance_us(15_000);
    let half_dur = Duration::from_secs_f64((duration_secs * 0.5).max(1.2));

    // Phase 1: Laser OFF (pure dot centroids without laser stripes)
    let _ = session.set_laser_enabled(false);
    thread::sleep(Duration::from_millis(160));
    while session.try_recv().is_some() {}

    // Optional fast 2-step exposure trim so dot peaks sit in 160..245 DN without saturating background.
    if auto_expose {
        for _ in 0..2 {
            let mut got_frame = None;
            let t_ae = Instant::now();
            while t_ae.elapsed() < Duration::from_millis(220) {
                if let Some(pkt) = session.try_recv() {
                    if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. })
                        && let Some(pair) = sync.push(pkt)
                        && let (
                            SessionPacket::Ir1 { gray8: g1, .. },
                            SessionPacket::Ir2 { gray8: g2, .. },
                        ) = (pair.ir1, pair.ir2)
                    {
                        got_frame = Some((g1, g2));
                        break;
                    }
                } else {
                    thread::sleep(Duration::from_millis(2));
                }
            }
            let Some((g1, g2)) = got_frame else { break };
            let mut h1 = [0u32; 256];
            for &b in g1.iter().step_by(16) {
                h1[usize::from(b)] += 1;
            }
            let _ = g2;
            let total: u32 = h1.iter().sum();
            let mut acc = 0u32;
            let mut p50 = 0u8;
            let mut p995 = 0u8;
            for (v, &c) in h1.iter().enumerate() {
                acc += c;
                if p50 == 0 && acc >= total / 2 {
                    p50 = v as u8;
                }
                if acc >= (total * 995) / 1000 {
                    p995 = v as u8;
                    break;
                }
            }
            let next_exp = if p50 > 95 || h1[253..].iter().sum::<u32>() * 100 > total * 2 {
                (exposure_us * 3 / 5).max(350)
            } else if p995 < 140 {
                (exposure_us * 3 / 2).min(6500)
            } else {
                break;
            };
            if next_exp == exposure_us {
                break;
            }
            exposure_us = next_exp;
            let _ = session.set_exposure_us(exposure_us);
            thread::sleep(Duration::from_millis(120));
            while session.try_recv().is_some() {}
        }
    }

    println!(
        "=== CBR1 Factory Health Check — Board {} (Exp={} us, WhiteLED={}/4) ===",
        board.serial, exposure_us, white_led_lvl
    );

    let t1 = Instant::now();
    let mut dot_evals = Vec::new();
    let mut best_dot_eval: Option<scan_cal::cbr1::StereoCbr1Evaluation> = None;
    let mut raw_stats = (0u8, 0u8, 0u32, 0u32);
    while t1.elapsed() < half_dur {
        if let Some(pkt) = session.try_recv() {
            if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. })
                && let Some(pair) = sync.push(pkt)
            {
                let (
                    SessionPacket::Ir1 {
                        width,
                        height,
                        gray8: g1,
                        ..
                    },
                    SessionPacket::Ir2 { gray8: g2, .. },
                ) = (pair.ir1, pair.ir2)
                else {
                    continue;
                };
                let max1 = g1.iter().copied().max().unwrap_or(0);
                let max2 = g2.iter().copied().max().unwrap_or(0);
                let mean1 = (g1.iter().step_by(64).map(|&b| u64::from(b)).sum::<u64>()
                    / (g1.len() / 64).max(1) as u64) as u32;
                let mean2 = (g2.iter().step_by(64).map(|&b| u64::from(b)).sum::<u64>()
                    / (g2.len() / 64).max(1) as u64) as u32;
                raw_stats = (max1, max2, mean1, mean2);

                let ev =
                    scan_cal::cbr1::evaluate_cbr1_stereo_frame(&g1, &g2, width, height, cal, board);
                if best_dot_eval
                    .as_ref()
                    .is_none_or(|b| ev.stereo_dots.len() > b.stereo_dots.len())
                {
                    best_dot_eval = Some(ev.clone());
                }
                if ev.board_to_ir1.is_some() {
                    dot_evals.push(ev);
                }
            }
        } else {
            thread::sleep(Duration::from_millis(2));
        }
    }

    println!(
        "[Phase 1: Laser OFF] cam1 mean/peak={}/{} DN | cam2 mean/peak={}/{} DN | locked frames={}",
        raw_stats.2,
        raw_stats.0,
        raw_stats.3,
        raw_stats.1,
        dot_evals.len()
    );
    if let Some(ref b) = best_dot_eval {
        println!(
            "  Best detection : IR1 blobs={} indexed={}/38 (4-big={}) | IR2 blobs={} indexed={}/38 (4-big={}) | Stereo={}/38",
            b.ir1.all_blobs.len(),
            b.ir1.indexed_dots.len(),
            b.ir1.large_fiducials_raw_uv.is_some(),
            b.ir2.all_blobs.len(),
            b.ir2.indexed_dots.len(),
            b.ir2.large_fiducials_raw_uv.is_some(),
            b.stereo_dots.len()
        );
        if b.board_to_ir1.is_some() {
            println!(
                "  3D CMM Metrology: RMS = {:.4} mm | Max = {:.4} mm | Scale(180mm) = {:+.3} mm ({:.5}x)",
                b.cmm_rms_3d_mm, b.cmm_max_3d_mm, b.scale_error_180mm_mm, b.scale_factor
            );
            println!(
                "  Stereo Health   : Stereo Reproj = {:.3} px | Rigid Model Reproj = {:.3} px | Max Skew = {:.3} mm",
                b.stereo_reproj_rms_px, b.model_reproj_rms_px, b.max_ray_skew_mm
            );
            println!(
                "  Board Pose      : Distance = {:.1} mm | Tilt = {:.1}° (X {:+.1}°, Y {:+.1}°) | Clipped dots = {:.0}%",
                b.board_distance_mm,
                b.board_tilt_deg,
                b.board_tilt_xy_deg[0],
                b.board_tilt_xy_deg[1],
                100.0 * b.ir1.clipped_dot_fraction.max(b.ir2.clipped_dot_fraction)
            );
        }
    }

    // Phase 2: Laser ON (7 blue laser lines evaluated against CMM glass plane)
    let _ = session.set_laser_enabled(true);
    thread::sleep(Duration::from_millis(160));
    while session.try_recv().is_some() {}

    let anchor_pose = best_dot_eval.as_ref().and_then(|e| e.board_to_ir1);
    let t2 = Instant::now();
    let mut best_laser_dot_eval: Option<scan_cal::cbr1::StereoCbr1Evaluation> = None;
    let mut best_laser: Option<scan_cal::cbr1::LaserBoardEvaluation> = None;
    let mut laser_dot_locks = 0usize;
    while t2.elapsed() < half_dur {
        if let Some(pkt) = session.try_recv() {
            if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. })
                && let Some(pair) = sync.push(pkt)
            {
                let (
                    SessionPacket::Ir1 {
                        width,
                        height,
                        gray8: g1,
                        ..
                    },
                    SessionPacket::Ir2 { gray8: g2, .. },
                ) = (pair.ir1, pair.ir2)
                else {
                    continue;
                };
                let ev =
                    scan_cal::cbr1::evaluate_cbr1_stereo_frame(&g1, &g2, width, height, cal, board);
                if ev.board_to_ir1.is_some() {
                    laser_dot_locks += 1;
                    if best_laser_dot_eval
                        .as_ref()
                        .is_none_or(|b| ev.stereo_dots.len() > b.stereo_dots.len())
                    {
                        best_laser_dot_eval = Some(ev.clone());
                    }
                }
                if let Some(pose) = ev.board_to_ir1.or(anchor_pose) {
                    let le = scan_cal::cbr1::evaluate_cbr1_laser_on_board(
                        &g1, &g2, width, height, cal, board, &pose,
                    );
                    if best_laser
                        .as_ref()
                        .is_none_or(|bl| le.samples.len() > bl.samples.len())
                    {
                        best_laser = Some(le);
                    }
                }
            }
        } else {
            thread::sleep(Duration::from_millis(2));
        }
    }

    println!("[Phase 2: Laser ON ] simultaneous dot-locked frames={laser_dot_locks}");
    if let Some(ref b) = best_laser_dot_eval {
        println!(
            "  Best detection  : IR1 blobs={} indexed={}/38 | IR2 blobs={} indexed={}/38 | Stereo={}/38",
            b.ir1.all_blobs.len(),
            b.ir1.indexed_dots.len(),
            b.ir2.all_blobs.len(),
            b.ir2.indexed_dots.len(),
            b.stereo_dots.len()
        );
        println!(
            "  3D CMM Metrology: RMS = {:.4} mm | Max = {:.4} mm | Scale(180mm) = {:+.3} mm ({:.5}x)",
            b.cmm_rms_3d_mm, b.cmm_max_3d_mm, b.scale_error_180mm_mm, b.scale_factor
        );
        println!(
            "  Stereo Health   : Stereo Reproj = {:.3} px | Rigid Model Reproj = {:.3} px | Max Skew = {:.3} mm",
            b.stereo_reproj_rms_px, b.model_reproj_rms_px, b.max_ray_skew_mm
        );
        println!(
            "  Board Pose      : Distance = {:.1} mm | Tilt = {:.1}° (X {:+.1}°, Y {:+.1}°) | Clipped dots = {:.0}%",
            b.board_distance_mm,
            b.board_tilt_deg,
            b.board_tilt_xy_deg[0],
            b.board_tilt_xy_deg[1],
            100.0 * b.ir1.clipped_dot_fraction.max(b.ir2.clipped_dot_fraction)
        );
    }
    if let Some(ref le) = best_laser
        && !le.samples.is_empty()
    {
        println!(
            "  7-Plane Overall : Plane Offset RMS = {:.4} mm | Depth Z RMS = {:.4} mm ({} stereo-verified glass pts)",
            le.overall_rms_offset_mm,
            le.overall_rms_depth_mm,
            le.samples.len()
        );
        for p in &le.per_plane {
            println!(
                "    Plane {} : {:4} pts | mean offset = {:+.4} mm (RMS {:.4} mm) | mean dZ = {:+.4} mm (RMS {:.4} mm)",
                p.plane_index,
                p.sample_count,
                p.mean_signed_offset_mm,
                p.rms_offset_mm,
                p.mean_depth_error_mm,
                p.rms_depth_error_mm
            );
        }
    } else {
        println!("  7-Plane Overall : (no CBR1 board pose locked yet — aim scanner ~26-34 cm at CBR1 plate)");
    }
    Ok(())
}
