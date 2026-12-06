//! Multi-threaded 50/60 fps live capture session (`ir1` + optional `ir2` + `hidraw` IMU)
//! with bounded backpressure queues and RAII emitter shutdown on drop.

use std::io;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread::{self, JoinHandle};

use crate::discovery::{CameraRole, RaptorDevice};
use crate::hid::{ButtonEvent, HidImu, ImuSample};
use crate::orbbec_xu::{
    OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_BUTTON_LED, PROP_EMITTER_ENABLE, PROP_IR_LED_ENABLE,
    PROP_LASER_ENABLE, PROP_LASER_EXPOSURE, PROP_LASER_POWER, PROP_LASER_STREAM_SYNC,
    PROP_LASER_STROBE, PROP_LED_LEVEL, PROP_SYNC_CONFIG, WorkMode,
};
use crate::rle;
use crate::v4l2::{FOURCC_MJPG, V4l2Camera};
use crate::xu::XuHandle;

#[derive(Debug, Clone)]
pub struct ScanSessionConfig {
    pub mode: WorkMode,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub enable_blue_markers: bool,
    pub enable_white_leds: bool,
    pub laser_power: u8,
    pub exposure_us: u32,
    pub enable_ir2: bool,
    pub enable_imu: bool,
    /// When `true`, start V4L2 + HID buttons in standby with laser/emitters OFF until
    /// `ScanSession::set_emitters_active(true)` is called (e.g. on physical Start button press).
    pub start_armed: bool,
}

impl Default for ScanSessionConfig {
    fn default() -> Self {
        Self {
            mode: WorkMode::LaserLines,
            width: 1920,
            height: 1200,
            fps: 50,
            enable_blue_markers: true,
            enable_white_leds: false,
            laser_power: 4,
            exposure_us: 2403,
            enable_ir2: false,
            enable_imu: true,
            start_armed: false,
        }
    }
}

#[derive(Debug, Clone)]
pub enum SessionPacket {
    Ir1 {
        sequence: u32,
        timestamp_us: i64,
        width: u32,
        height: u32,
        gray8: Vec<u8>,
        /// True when compressed RLE size indicates a dark-background 7-line laser frame
        /// (vs a brighter marker/speckle frame in alternating strobe mode).
        is_laser_frame: bool,
    },
    Ir2 {
        sequence: u32,
        timestamp_us: i64,
        width: u32,
        height: u32,
        gray8: Vec<u8>,
    },
    Imu(ImuSample),
    Button(ButtonEvent),
}

/// Active multi-threaded Raptor capture session. Dropping it cleanly stops all threads
/// and turns off all laser/LED emitters.
pub struct ScanSession {
    stop: Arc<AtomicBool>,
    ir1_dev_path: PathBuf,
    cfg: ScanSessionConfig,
    rx: Receiver<SessionPacket>,
    workers: Vec<JoinHandle<()>>,
}

impl ScanSession {
    /// Start a live capture session on `dev` with the given [`ScanSessionConfig`].
    pub fn start(dev: &RaptorDevice, cfg: ScanSessionConfig) -> io::Result<Self> {
        let ir1_path = dev
            .camera(CameraRole::Ir1)
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "IR1 camera missing"))?
            .dev_path
            .clone();

        // 1. Switch firmware work mode and wait ~350 ms for MX6600 mode reload (matches CrealityScan)
        let xu = XuHandle::open(&ir1_path)?;
        let client = OrbbecXuClient::new(&xu);
        client.set_work_mode(cfg.mode)?;
        thread::sleep(std::time::Duration::from_millis(360));

        // 2. Pre-stream sensor & illumination configuration
        let _ = client.set_int(85, 0);
        let _ = client.set_int(81, 0);
        let _ = client.set_int(PROP_SYNC_CONFIG, 0x4743_5000);
        let _ = client.set_int(160, 25);
        let _ = client.set_int(161, 20);
        let _ = client.set_int(PROP_IR_LED_ENABLE, i32::from(cfg.enable_white_leds));
        let _ = client.set_int(PROP_BLUE_LASER_MODE, i32::from(cfg.enable_blue_markers));
        let _ = client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
        if cfg.mode == WorkMode::LaserLines {
            let _ = client.set_int(PROP_LASER_POWER, cfg.laser_power.min(4) as i32);
        } else {
            let _ = client.set_int(PROP_LASER_POWER, 0);
        }

        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::sync_channel::<SessionPacket>(32);
        let mut workers = Vec::new();

        // 3. Start V4L2 IR1 streaming FIRST so Class I laser interlock sees active frames
        {
            let stop_c = Arc::clone(&stop);
            let tx_c = tx.clone();
            let path = ir1_path.clone();
            let (w, h, fps) = (cfg.width, cfg.height, cfg.fps);
            let strobe_markers = cfg.enable_blue_markers && cfg.mode == WorkMode::LaserLines;
            workers.push(thread::spawn(move || {
                let Ok(cam) = V4l2Camera::open(&path) else {
                    return;
                };
                if cam.set_format(w, h, FOURCC_MJPG).is_err() {
                    return;
                }
                let _ = cam.set_fps(fps);
                let mut prev_mean: Option<f32> = None;
                let _ = cam.stream_loop(&stop_c, |frame| {
                    if frame.data.len() < 100_000 {
                        return;
                    }
                    if let Ok(gray8) =
                        rle::extract_gray8_from_rle(&frame.data, w as usize, h as usize)
                    {
                        let is_laser_frame = if !strobe_markers {
                            true
                        } else {
                            let sample_count = (gray8.len() / 256).max(1);
                            let sum: u64 = gray8.iter().step_by(256).map(|&b| u64::from(b)).sum();
                            let mean = sum as f32 / sample_count as f32;
                            let res = match prev_mean {
                                Some(pm) if (mean - pm).abs() > 1.5 => mean < pm,
                                _ => frame.sequence.is_multiple_of(2),
                            };
                            prev_mean = Some(mean);
                            res
                        };
                        let _ = tx_c.try_send(SessionPacket::Ir1 {
                            sequence: frame.sequence,
                            timestamp_us: frame.timestamp_us,
                            width: w,
                            height: h,
                            gray8,
                            is_laser_frame,
                        });
                    }
                });
            }));
        }

        // 4. Post-STREAMON laser/strobe activation (exact CrealityScan sequence [219.687s..219.694s])
        thread::sleep(std::time::Duration::from_millis(120));
        let _ = client.set_int(2022, 8);
        let _ = client.set_int(2024, 2);
        if !cfg.start_armed {
            Self::apply_emitters(&client, &cfg, true);
        } else {
            Self::apply_emitters(&client, &cfg, false);
        }

        // Worker 2 (optional): Continuous IR2 V4L2 stereo stream
        if cfg.enable_ir2
            && let Some(ir2) = dev.camera(CameraRole::Ir2)
        {
            let stop_c = Arc::clone(&stop);
            let tx_c = tx.clone();
            let path = ir2.dev_path.clone();
            let (w, h, fps) = (cfg.width, cfg.height, cfg.fps);
            workers.push(thread::spawn(move || {
                let Ok(cam) = V4l2Camera::open(&path) else {
                    return;
                };
                if cam.set_format(w, h, FOURCC_MJPG).is_err() {
                    return;
                }
                let _ = cam.set_fps(fps);
                let _ = cam.stream_loop(&stop_c, |frame| {
                    if frame.data.len() < 400_000 {
                        return;
                    }
                    if let Ok(gray8) =
                        rle::extract_gray8_from_rle(&frame.data, w as usize, h as usize)
                    {
                        let _ = tx_c.try_send(SessionPacket::Ir2 {
                            sequence: frame.sequence,
                            timestamp_us: frame.timestamp_us,
                            width: w,
                            height: h,
                            gray8,
                        });
                    }
                });
            }));
        }

        // Worker 3 (optional): HID IMU + physical button reader
        if cfg.enable_imu
            && let Some(hr_path) = dev.hidraw_path.clone()
        {
            let stop_c = Arc::clone(&stop);
            let tx_c = tx;
            workers.push(thread::spawn(move || {
                let Ok(mut hid) = HidImu::open_readonly(&hr_path) else {
                    return;
                };
                let mut buf = [0u8; 256];
                while !stop_c.load(Ordering::Relaxed) {
                    match hid.read_packet(&mut buf) {
                        Ok(n) if n >= 20 && buf[0] == 0x02 => {
                            if let Some(ev) = ButtonEvent::decode_raw(&buf[..n]) {
                                let _ = tx_c.try_send(SessionPacket::Button(ev));
                            }
                        }
                        Ok(n) if n >= 36 && buf[0] == 0x01 => {
                            if let Some(sample) = ImuSample::decode_raw(&buf[..n]) {
                                let _ = tx_c.try_send(SessionPacket::Imu(sample));
                            }
                        }
                        Ok(_) => {}
                        Err(_) => break,
                    }
                }
            }));
        }

        Ok(Self {
            stop,
            ir1_dev_path: ir1_path,
            cfg,
            rx,
            workers,
        })
    }

    fn apply_emitters(client: &OrbbecXuClient<'_>, cfg: &ScanSessionConfig, active: bool) {
        if !active {
            let _ = client.set_int(PROP_LASER_STREAM_SYNC, 0);
            let _ = client.set_int(PROP_LASER_STROBE, 0);
            let _ = client.set_int(PROP_LASER_ENABLE, 0);
            let _ = client.set_int(PROP_EMITTER_ENABLE, 0);
            let _ = client.set_int(PROP_BLUE_LASER_MODE, 0);
            let _ = client.set_int(PROP_IR_LED_ENABLE, 0);
            // Constant green ring in armed/standby mode (no flashing)
            let _ = client.set_int(PROP_BUTTON_LED, 1);
            let _ = client.set_int(PROP_LED_LEVEL, 3);
            return;
        }
        let _ = client.set_int(PROP_IR_LED_ENABLE, i32::from(cfg.enable_white_leds));
        let _ = client.set_int(PROP_BLUE_LASER_MODE, i32::from(cfg.enable_blue_markers));
        let _ = client.set_int(PROP_LASER_STREAM_SYNC, 1);
        let _ = client.set_int(PROP_BUTTON_LED, 1);
        match cfg.mode {
            WorkMode::LaserLines => {
                // Constant blue ring while scanning in blue-laser mode
                let _ = client.set_int(PROP_LED_LEVEL, 4);
                // Exact CrealityScan Laser Lines activation: prop 3=1, prop 239=1, prop 151=1
                let _ = client.set_int(PROP_LASER_POWER, cfg.laser_power.min(4) as i32);
                let _ = client.set_int(PROP_EMITTER_ENABLE, 1);
                let _ = client.set_int(PROP_LASER_ENABLE, 1);
                let _ = client.set_int(PROP_LASER_STROBE, 1);
            }
            WorkMode::ChipScaleSpeckle | WorkMode::SensorBinnedSpeckle => {
                // Constant purple ring while scanning in infrared mode
                let _ = client.set_int(PROP_LED_LEVEL, 6);
                let _ = client.set_int(PROP_LASER_ENABLE, 0);
                let _ = client.set_int(PROP_LASER_STROBE, 0);
                let _ = client.set_int(PROP_EMITTER_ENABLE, 1);
            }
        }
    }

    /// Enable or disable the active scan emitters (blue laser / NIR projector + marker LEDs)
    /// while keeping V4L2 frames and HID buttons alive.
    pub fn set_emitters_active(&self, active: bool) -> io::Result<()> {
        let xu = XuHandle::open(&self.ir1_dev_path)?;
        let client = OrbbecXuClient::new(&xu);
        Self::apply_emitters(&client, &self.cfg, active);
        Ok(())
    }

    /// Non-blocking poll for the next decoded camera or IMU packet.
    pub fn try_recv(&self) -> Result<SessionPacket, TryRecvError> {
        self.rx.try_recv()
    }

    /// Stop all streaming threads and immediately shut down all emitters.
    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for handle in self.workers.drain(..) {
            let _ = handle.join();
        }
        if let Ok(xu) = XuHandle::open(&self.ir1_dev_path) {
            OrbbecXuClient::new(&xu).stop_emitters();
        }
    }
}

impl Drop for ScanSession {
    fn drop(&mut self) {
        self.stop();
    }
}
