//! Multi-threaded 50/60 fps live capture session (`ir1` + optional `ir2` + `hidraw` IMU)
//! with bounded backpressure queues and RAII emitter shutdown on drop.

use std::io;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread::{self, JoinHandle};

use crate::discovery::{CameraRole, RaptorDevice};
use crate::hid::{HidImu, ImuSample};
use crate::orbbec_xu::{
    OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_EMITTER_ENABLE, PROP_IR_LED_ENABLE,
    PROP_LASER_ENABLE, PROP_LASER_EXPOSURE, PROP_LASER_POWER, PROP_LASER_STREAM_SYNC,
    PROP_LASER_STROBE, PROP_SYNC_CONFIG, WorkMode,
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
}

/// Active multi-threaded Raptor capture session. Dropping it cleanly stops all threads
/// and turns off all laser/LED emitters.
pub struct ScanSession {
    stop: Arc<AtomicBool>,
    ir1_dev_path: PathBuf,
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

        // Configure firmware work mode & emitters on Unit 4
        let xu = XuHandle::open(&ir1_path)?;
        let client = OrbbecXuClient::new(&xu);
        client.set_work_mode(cfg.mode)?;
        let _ = client.set_int(PROP_SYNC_CONFIG, 0x4743_5000);
        let _ = client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us as i32);
        let _ = client.set_int(PROP_IR_LED_ENABLE, i32::from(cfg.enable_white_leds));
        let _ = client.set_int(PROP_BLUE_LASER_MODE, i32::from(cfg.enable_blue_markers));

        match cfg.mode {
            WorkMode::LaserLines => {
                let _ = client.set_int(PROP_EMITTER_ENABLE, 0);
                let _ = client.set_int(PROP_LASER_POWER, cfg.laser_power.min(4) as i32);
                let _ = client.set_int(PROP_LASER_STREAM_SYNC, 1);
                let _ = client.set_int(PROP_LASER_ENABLE, 1);
                let _ = client.set_int(PROP_LASER_STROBE, 1);
            }
            WorkMode::ChipScaleSpeckle | WorkMode::SensorBinnedSpeckle => {
                let _ = client.set_int(PROP_LASER_ENABLE, 0);
                let _ = client.set_int(PROP_LASER_POWER, 0);
                let _ = client.set_int(PROP_LASER_STREAM_SYNC, 1);
                let _ = client.set_int(PROP_EMITTER_ENABLE, 1);
            }
        }

        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::sync_channel::<SessionPacket>(32);
        let mut workers = Vec::new();

        // Worker 1: Continuous IR1 V4L2 ring-buffer stream + on-the-fly RLE decode
        {
            let stop_c = Arc::clone(&stop);
            let tx_c = tx.clone();
            let path = ir1_path.clone();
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
                    let is_laser_frame = frame.data.len() < 1_750_000;
                    if let Ok(gray8) =
                        rle::extract_gray8_from_rle(&frame.data, w as usize, h as usize)
                    {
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

        // Worker 3 (optional): HID IMU reader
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
                        Ok(n) if n >= 36 => {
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
            rx,
            workers,
        })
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
