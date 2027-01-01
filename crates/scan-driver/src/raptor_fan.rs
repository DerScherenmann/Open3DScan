//! CR-Scan Raptor, FW 1.5.9 only. Mode feedback is not tachometer feedback.
use crate::{CameraRole, DiscoveredScanner, RAPTOR_PID, RAPTOR_VID, orbbec_xu::*, xu::XuHandle};
use std::{
    fs, io,
    path::Path,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::Duration,
};

const FAN: u32 = 62;
const TEMPERATURE: u32 = 1003;
const NORMAL: i32 = 2;
const QUIET: i32 = 0;
// Conservative host policy, not a published thermal rating.
const IDLE_LIMIT_C: f32 = 50.;

fn raptor(dev: &DiscoveredScanner) -> bool {
    dev.info.driver_id == "creality-raptor"
        && (dev.usb.vid, dev.usb.pid) == (RAPTOR_VID, RAPTOR_PID)
}

fn verify_node(usb: &Path, path: &Path, number: &str) -> io::Result<()> {
    let name = path.file_name().ok_or_else(|| io::Error::other("Missing IR node"))?;
    for entry in fs::read_dir(usb)? {
        let entry = entry?;
        if !entry.file_type()?.is_dir() {
            continue;
        }
        let interface = entry.path();
        let video = interface.join("video4linux").join(name);
        if video.is_dir()
            && fs::read_to_string(interface.join("bInterfaceNumber"))?.trim() == "00"
            && fs::read_to_string(video.join("index"))?.trim() == "0"
            && fs::read_to_string(video.join("dev"))?.trim() == number
        {
            return Ok(());
        }
    }
    Err(io::Error::other("Raptor IR device changed"))
}

fn verify_ir(dev: &DiscoveredScanner, xu: &XuHandle) -> io::Result<()> {
    let ir = dev.camera(CameraRole::Ir1).ok_or_else(|| io::Error::other("Missing IR1"))?;
    if ir.interface_num != 0
        || !dev.usb.video_nodes.iter().any(|v| v.interface_num == 0 && v.dev_path == ir.dev_path)
        || !crate::usb::enumerate_usb_devices()?.contains(&dev.usb)
    {
        return Err(io::Error::other("Raptor changed"));
    }
    verify_node(&dev.usb.sysfs_dir, &ir.dev_path, &xu.device_number()?)
}

fn confirm(mode: i32, read: io::Result<i32>) -> io::Result<()> {
    if read? != mode {
        return Err(io::Error::other("Raptor fan mode not confirmed"));
    }
    Ok(())
}

fn set(c: &OrbbecXuClient<'_>, mode: i32) -> io::Result<()> {
    c.set_int(FAN, mode)?;
    confirm(mode, c.get_int(FAN))
}

/// Shared by live, physical Start, resume and calibration. No emitter or stream
/// may be started if we cannot establish the normal fan mode on this firmware.
pub(crate) fn before_capture(dev: &DiscoveredScanner, xu: &XuHandle, unit: u8) -> io::Result<()> {
    if !raptor(dev) {
        return Ok(());
    }
    verify_ir(dev, xu)?;
    let c = OrbbecXuClient::with_unit(xu, unit);
    let verified = if dev.firmware_version.is_empty() {
        c.get_struct(PROP_VERSION_INFO)?.starts_with(b"1.5.9\0")
    } else {
        dev.firmware_version == "1.5.9"
    };
    if verified {
        set(&c, NORMAL)?;
    }
    Ok(())
}

fn check_temperature(data: &[u8]) -> io::Result<[f32; 10]> {
    // FW 1.5.9: ten float slots and two trailing bytes. Optional slots read zero.
    let invalid = || io::Error::other("Raptor temperature too high or unavailable");
    if data.len() != 42 {
        return Err(invalid());
    }
    let words = data.as_chunks::<4>().0;
    let slots = std::array::from_fn(|i| f32::from_le_bytes(words[i]));
    if slots.iter().enumerate().any(|(i, &t)| {
        !(i >= 6 && t == 0. || (0.1..IDLE_LIMIT_C).contains(&t))
    }) {
        return Err(invalid());
    }
    Ok(slots)
}

fn idle(c: &OrbbecXuClient<'_>) -> io::Result<[f32; 10]> {
    let temperatures = check_temperature(&c.get_struct(TEMPERATURE)?)?;
    for id in [
        PROP_EMITTER_ENABLE,
        PROP_LASER_STROBE,
        PROP_LASER_ENABLE_V14,
        PROP_BLUE_LASER_MODE,
        PROP_IR_LED_ENABLE,
        PROP_BUTTON_LED,
        PROP_AUX_ENABLE,
    ] {
        if c.get_int(id)? != 0 {
            return Err(io::Error::other("Raptor illumination not idle"));
        }
    }
    Ok(temperatures)
}

// Keep the same open FD through restoration: never reopen a reused video node.
struct Lease {
    xu: XuHandle,
    restored: AtomicBool,
    leave_idle: AtomicBool,
}

impl Lease {
    fn restore(&self) -> io::Result<()> {
        if self.restored.load(Ordering::Acquire) {
            return Ok(());
        }
        set(&OrbbecXuClient::new(&self.xu), NORMAL)?;
        self.restored.store(true, Ordering::Release);
        Ok(())
    }
}
impl Drop for Lease {
    fn drop(&mut self) {
        if self.leave_idle.load(Ordering::Acquire) {
            return;
        }
        if let Err(e) = self.restore() {
            eprintln!("Raptor cooling restore failed: {e}");
        }
    }
}

#[derive(Debug, PartialEq)]
enum Stop {
    Restore,
    CloseIdle,
}

// Per lease, never shared across devices. Diagnostics may miss a sample rather
// than delay either the cooling guard or the backend snapshot.
#[derive(Default)]
struct History(Mutex<Arc<Vec<scan_api::IdleTemperature>>>);

impl History {
    fn record(&self, slots_c: [f32; 10]) {
        if let Ok(mut history) = self.0.try_lock() {
            let samples = Arc::make_mut(&mut history);
            if samples.len() == 60 {
                samples.remove(0);
            }
            samples.push(scan_api::IdleTemperature { at: std::time::Instant::now(), slots_c });
        }
    }
}

pub struct QuietFan {
    history: Arc<History>,
    lease: Arc<Lease>,
    stop: mpsc::Sender<Stop>,
    worker: Option<thread::JoinHandle<io::Result<()>>>,
}

impl QuietFan {
    /// Keep `slot` even on error: it owns the pinned FD if rollback failed.
    pub fn start(dev: &DiscoveredScanner, slot: &mut Option<Self>) -> io::Result<()> {
        if slot.is_some() {
            return Err(io::Error::other("Restore the existing fan lease first"));
        }
        // Passive discovery has no version. Verify on the pinned FD below, not at launch.
        if !raptor(dev) || !matches!(dev.firmware_version.as_str(), "" | "—" | "1.5.9") {
            return Err(io::Error::other("Unsupported Raptor firmware"));
        }
        let ir = dev
            .camera(CameraRole::Ir1)
            .ok_or_else(|| io::Error::other("Missing IR1"))?;
        let xu = XuHandle::open(&ir.dev_path)?;
        verify_ir(dev, &xu)?;
        let c = OrbbecXuClient::new(&xu);
        if !c.get_struct(PROP_VERSION_INFO)?.starts_with(b"1.5.9\0") {
            return Err(io::Error::other("Fan control requires Raptor firmware 1.5.9"));
        }
        idle(&c)?;
        let mode = c.get_int(FAN)?;
        if mode != QUIET {
            confirm(NORMAL, Ok(mode))?;
        }
        Self::activate(xu, slot, mode == QUIET)
    }

    fn activate(xu: XuHandle, slot: &mut Option<Self>, already_quiet: bool) -> io::Result<()> {
        let (stop, rx) = mpsc::channel();
        // A failed SET/readback may already have changed the hardware.
        let fan = slot.insert(Self {
            history: Arc::default(),
            lease: Arc::new(Lease { xu, restored: AtomicBool::new(false), leave_idle: AtomicBool::new(false) }),
            stop,
            worker: None,
        });
        if let Err(start) = fan.enable_and_monitor(rx, already_quiet) {
            if let Err(restore) = Self::release(slot, false) {
                return Err(io::Error::other(format!("{start}; restore failed: {restore}")));
            }
            return Err(start);
        }
        Ok(())
    }

    fn enable_and_monitor(&mut self, rx: mpsc::Receiver<Stop>, already_quiet: bool) -> io::Result<()> {
        let lease = Arc::clone(&self.lease);
        let history = Arc::clone(&self.history);
        if !already_quiet {
            set(&OrbbecXuClient::new(&lease.xu), QUIET)?;
        }
        let worker = thread::Builder::new()
            .name("raptor-idle".into())
            .spawn(move || {
                let c = OrbbecXuClient::new(&lease.xu);
                let result = (|| {
                    loop {
                        match rx.recv_timeout(Duration::from_secs(2)) {
                            Ok(Stop::CloseIdle) => {
                                confirm(QUIET, c.get_int(FAN))?;
                                idle(&c)?;
                                lease.leave_idle.store(true, Ordering::Release);
                                return Ok(());
                            }
                            Ok(Stop::Restore) | Err(mpsc::RecvTimeoutError::Disconnected) => return Ok(()),
                            Err(mpsc::RecvTimeoutError::Timeout) => {}
                        }
                        confirm(QUIET, c.get_int(FAN))?;
                        history.record(idle(&c)?);
                    }
                })();
                // Return the restore failure to the UI; Drop is a fallback on unwinding.
                if !lease.leave_idle.load(Ordering::Acquire) {
                    lease.restore()?;
                }
                result
            })?;
        self.worker = Some(worker);
        Ok(())
    }

    /// Only physical removal permits abandoning an unconfirmed restore.
    pub fn release(slot: &mut Option<Self>, disconnected: bool) -> io::Result<()> {
        let Some(fan) = slot.as_mut() else { return Ok(()); };
        let result = fan.restore();
        if disconnected || fan.restored() {
            *slot = None;
        }
        result
    }

    pub fn temperatures(&self) -> Option<Arc<Vec<scan_api::IdleTemperature>>> {
        if self.worker.as_ref()?.is_finished() || self.restored() {
            return None;
        }
        self.history.0.try_lock().ok().map(|samples| Arc::clone(&samples))
    }

    pub fn finished(&self) -> bool {
        self.worker.as_ref().is_some_and(|w| w.is_finished())
    }

    /// A monitoring error can be returned even after mode 2 was confirmed.
    pub fn restored(&self) -> bool {
        self.lease.restored.load(Ordering::Acquire)
    }

    pub fn restore(&mut self) -> io::Result<()> {
        self.finish(Stop::Restore)
    }

    /// Only a confirmed, manually selected idle mode survives normal app exit.
    pub fn close_idle(mut self) -> io::Result<()> {
        self.finish(Stop::CloseIdle)
    }

    fn finish(&mut self, reason: Stop) -> io::Result<()> {
        if let Some(worker) = self.worker.take() {
            let _ = self.stop.send(reason);
            worker
                .join()
                .map_err(|_| io::Error::other("Raptor cooling worker failed"))??;
            if self.lease.leave_idle.load(Ordering::Acquire) {
                return Ok(());
            }
        }
        self.lease.restore()
    }
}
impl Drop for QuietFan {
    fn drop(&mut self) {
        if self.worker.is_some() {
            let _ = self.restore();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closing_ui_stops_monitor_without_requesting_normal_mode() {
        let (stop, rx) = mpsc::channel();
        let lease = Arc::new(Lease {
            xu: XuHandle::open(Path::new("/dev/null")).unwrap(),
            restored: AtomicBool::new(false),
            leave_idle: AtomicBool::new(false),
        });
        let observed = lease.clone();
        let worker = thread::spawn(move || {
            assert_eq!(rx.recv().unwrap(), Stop::CloseIdle);
            observed.leave_idle.store(true, Ordering::Release);
            Ok(())
        });
        let fan = QuietFan { history: Arc::default(), lease: lease.clone(), stop, worker: Some(worker) };
        assert!(fan.temperatures().unwrap().is_empty());
        fan.close_idle().unwrap();
        assert!(!lease.restored.load(Ordering::Acquire));
        assert_eq!(Arc::strong_count(&lease), 1);
    }

    #[test]
    fn activation_and_rollback_failure_keep_selection_locked_until_disconnect() {
        let path = std::env::temp_dir().join(format!("fan-start-{}", std::process::id()));
        fs::File::create_new(&path).unwrap();
        let xu = XuHandle::open(&path).unwrap();
        fs::remove_file(path).unwrap();
        let mut slot = None;
        let err = QuietFan::activate(xu, &mut slot, false).unwrap_err();
        assert!(err.to_string().contains("restore failed"));
        let fan = slot.as_ref().unwrap();
        assert!(!fan.restored() && !fan.finished());
        let pinned = Arc::downgrade(&fan.lease);
        assert!(QuietFan::release(&mut slot, false).is_err());
        assert!(Arc::ptr_eq(&slot.as_ref().unwrap().lease, &pinned.upgrade().unwrap()));
        assert!(QuietFan::release(&mut slot, true).is_err());
        assert!(slot.is_none());
    }

    #[test]
    fn failed_restore_is_not_polled_again_or_mistaken_for_success() {
        let (stop, _) = mpsc::channel();
        // An unlinked regular file keeps the FD alive but cannot confirm an XU write.
        let path = std::env::temp_dir().join(format!("fan-{}", std::process::id()));
        std::fs::File::create_new(&path).unwrap();
        let xu = XuHandle::open(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        assert!(xu.device_number().is_err());
        let lease = Arc::new(Lease { xu, restored: AtomicBool::new(false), leave_idle: AtomicBool::new(false) });
        let worker_lease = Arc::clone(&lease);
        let mut fan = QuietFan {
            history: Arc::default(),
            lease,
            stop,
            worker: Some(thread::spawn(move || worker_lease.restore())),
        };
        assert!(fan.restore().is_err());
        assert!(!fan.finished());
        assert!(fan.temperatures().is_none());
        assert!(fan.restore().is_err());
        assert!(!fan.restored());
    }

    #[test]
    fn ir_requires_matching_usb_interface_capture_index_and_open_device() {
        let root = std::env::temp_dir().join(format!("fan-usb-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let interface = root.join("1-2:1.0");
        let video = interface.join("video4linux/video7");
        std::fs::create_dir_all(&video).unwrap();
        std::fs::write(interface.join("bInterfaceNumber"), "00\n").unwrap();
        std::fs::write(video.join("index"), "0\n").unwrap();
        std::fs::write(video.join("dev"), "81:7\n").unwrap();
        let path = Path::new("/dev/video7");
        assert!(verify_node(&root, path, "81:7").is_ok());
        assert!(verify_node(&root, path, "81:8").is_err());
        assert!(verify_node(&root, Path::new("/dev/video8"), "81:7").is_err());
        assert!(verify_node(&root.join("other"), path, "81:7").is_err());
        std::fs::write(video.join("index"), "1").unwrap();
        assert!(verify_node(&root, path, "81:7").is_err());
        std::fs::write(video.join("index"), "0").unwrap();
        std::fs::write(interface.join("bInterfaceNumber"), "02").unwrap();
        assert!(verify_node(&root, path, "81:7").is_err());
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn reject_missing_or_wrong_mode() {
        assert!(confirm(NORMAL, Ok(QUIET)).is_err());
        assert!(confirm(NORMAL, Err(io::Error::other("offline"))).is_err());
        assert!(confirm(NORMAL, Ok(NORMAL)).is_ok());
    }
    #[test]
    fn raptor_diagnostics_preserve_slots_and_bound_history_without_waiting() {
        let mut data = [0; 42];
        for i in [0, 1, 2, 3, 4, 5, 8] {
            data[i*4..i*4+4].copy_from_slice(&(30. + i as f32).to_le_bytes());
        }
        let slots = check_temperature(&data).unwrap();
        assert_eq!(slots, [30.,31.,32.,33.,34.,35.,0.,0.,38.,0.]);
        let history = History::default();
        for _ in 0..65 {
            history.record(slots);
        }
        let guard = history.0.lock().unwrap();
        assert_eq!(guard.len(), 60);
        history.record(slots); // busy reader cannot delay the safety loop
        data[36..40].copy_from_slice(&50f32.to_le_bytes());
        assert!(check_temperature(&data).is_err());
    }

    #[test]
    fn use_absolute_temperature_not_elapsed_time_or_delta() {
        let mut data = [0; 42];
        for b in data[..24].chunks_exact_mut(4) {
            b.copy_from_slice(&35f32.to_le_bytes());
        }
        for (t, ok) in [
            (35., true),
            (40., true),
            (49.9, true),
            (50., false),
            (0., false),
            (f32::NAN, false),
        ] {
            data[12..16].copy_from_slice(&t.to_le_bytes());
            assert_eq!(check_temperature(&data).is_ok(), ok);
        }
        assert!(check_temperature(&data[..20]).is_err());
    }
}
