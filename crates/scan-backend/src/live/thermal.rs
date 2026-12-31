use super::*;
use scan_cal::raptor_temperature::{
    BACKUP, CURRENT, UPDATE, USER, changed, snapshot, temperatures,
};
use std::sync::mpsc::{self, TryRecvError};

pub(super) struct Controller {
    base: ScannerCalibration,
    next: Instant,
    pending: Option<mpsc::Receiver<std::io::Result<Vec<u8>>>>,
    failed: bool,
}

impl Controller {
    pub(super) fn new(base: ScannerCalibration) -> Self {
        Self {
            base,
            next: Instant::now() + Duration::from_secs(1),
            pending: None,
            failed: false,
        }
    }

    fn poll(&mut self, session: &dyn ScannerSession) -> Result<Option<Vec<u8>>, String> {
        if let Some(rx) = &self.pending {
            let result = match rx.try_recv() {
                Err(TryRecvError::Empty) => return Ok(None),
                Err(TryRecvError::Disconnected) => Err("USB control disconnected".into()),
                Ok(result) => result.map(Some).map_err(|e| e.to_string()),
            };
            self.pending = None;
            return result;
        }
        if Instant::now() >= self.next {
            self.next = Instant::now() + Duration::from_secs(1);
            let (tx, rx) = mpsc::sync_channel(1);
            session.request_temperature(tx).map_err(|e| e.to_string())?;
            self.pending = Some(rx);
        }
        Ok(None)
    }
}

impl LiveScannerBackend {
    pub(super) fn poll_temperature(&mut self, timestamp_us: i64) {
        let (Some(ctrl), Some(session)) = (&mut self.thermal, self.session.as_deref()) else {
            return;
        };
        let result = ctrl.poll(session).and_then(|sample| {
            let Some(sample) = sample else {
                return Ok(None);
            };
            let records = &self.calibration_records;
            let index = |id| {
                records
                    .iter()
                    .position(|(key, _)| *key == id)
                    .ok_or("Missing thermal record")
            };
            let current = index(CURRENT)?;
            let update = if changed(&records[current].1, &sample)? {
                let cal = snapshot(
                    &ctrl.base,
                    &records[index(USER)?].1,
                    &records[index(BACKUP)?].1,
                    &sample,
                )?;
                Some((temperatures(&sample)?, sample, current, cal))
            } else {
                None
            };
            if ctrl.failed {
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Info,
                    "Raptor temperature readings restored",
                );
                ctrl.failed = false;
            }
            Ok(update)
        });
        match result {
            Err(e) if !ctrl.failed => {
                ctrl.failed = true;
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Warn,
                    format!("Raptor temperature: {e}; keeping last valid calibration"),
                );
            }
            Ok(Some(([l, r], sample, current, cal))) => {
                if let Some(sink) = &self.raw_sink {
                    let mut payload = sample.clone();
                    payload.extend(scan_cal::capture::encode_active_calibration(&cal));
                    if let Err(e) = sink.submit(RawRecord {
                        kind: StreamKind::CalibBlob,
                        width: 0,
                        height: 0,
                        fourcc: 0,
                        sequence: UPDATE,
                        timestamp_us,
                        payload,
                    }) {
                        sink.fail(format!("Thermal history: {e}"));
                        return;
                    }
                }
                self.calibration_records[current].1 = sample;
                self.calibration = Some(cal);
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Info,
                    format!("Raptor thermal update IR1={timestamp_us} us: {l:.2}/{r:.2} °C"),
                );
            }
            _ => {}
        }
    }
}

#[test]
#[ignore = "requires private Raptor flash copies, no hardware"]
fn thermal_capture_roundtrip() {
    use scan_cal::capture::{ACTIVE_CALIBRATION_RECORD_ID, decode_active_calibration};
    use scan_cal::raptor_temperature::History;
    use scan_io::raw_recording::RawReader;
    let root = std::path::PathBuf::from(std::env::var_os("ODS_FLASH_DIR").unwrap());
    let load = |id| std::fs::read(root.join(format!("live-{id:06x}.bin"))).unwrap();
    let base = scan_cal::orbbec_flash::parse_laser_flash_blob(&load(0x200000))
        .unwrap()
        .remove(0);
    let (u, b) = (load(USER), load(BACKUP));
    let sample = |t: f32| {
        let mut bytes = vec![0; 44];
        bytes[2..6].copy_from_slice(&t.to_le_bytes());
        bytes[6..10].copy_from_slice(&(t + 0.3).to_le_bytes());
        bytes
    };
    let initial = snapshot(&base, &u, &b, &sample(28.)).unwrap();
    let warm = snapshot(&base, &u, &b, &sample(34.)).unwrap();
    let mut backend = LiveScannerBackend::offline();
    backend.session = Some(super::capture_rc_tests::connected_session());
    backend.calibration = Some(initial.clone());
    backend.calibration_records = vec![(USER, u), (BACKUP, b), (CURRENT, sample(28.))];
    backend.thermal = Some(Controller::new(base));
    backend.state.device.scan_mode = ScanMode::BlueLaser7Line;
    backend.state.device.session_state = ScanSessionState::Scanning;
    let dir =
        std::env::temp_dir().join(format!("thermal-{}-{}", std::process::id(), monotonic_us()));
    std::fs::create_dir(&dir).unwrap();
    let path = dir.join("thermal.raptor-raw");
    backend.start_recording(path.clone()).unwrap();
    for (time, s, expected) in [
        (1, sample(28.1), &initial),
        (2, vec![], &initial),
        (3, sample(34.), &warm),
        (4, sample(28.), &initial),
    ] {
        let (tx, rx) = mpsc::sync_channel(1);
        backend.thermal.as_mut().unwrap().pending = Some(rx);
        backend.poll_temperature(time);
        tx.send(Ok(s)).unwrap();
        backend.poll_temperature(time);
        assert_eq!(backend.calibration.as_ref(), Some(expected));
    }
    backend.stop_recording().unwrap();
    let mut history = History::default();
    let mut reader = RawReader::open(std::fs::File::open(path).unwrap()).unwrap();
    let mut count = 0;
    while let Some(r) = reader.next_record().unwrap() {
        if r.kind != StreamKind::CalibBlob {
            continue;
        }
        match r.sequence {
            ACTIVE_CALIBRATION_RECORD_ID => history
                .start(&sample(28.), decode_active_calibration(&r.payload).unwrap())
                .unwrap(),
            UPDATE => {
                history.push(r.timestamp_us, &r.payload).unwrap();
                count += 1;
            }
            _ => {}
        }
    }
    assert_eq!(count, 2);
    assert_eq!(history.at(2), None);
    assert_eq!(history.at(3), Some(&warm));
    assert_eq!(history.at(4), Some(&initial));
    println!(
        "RAW updates={count} Tx mm {} -> {} -> {}",
        initial.ir1_to_ir2.translation[0],
        warm.ir1_to_ir2.translation[0],
        initial.ir1_to_ir2.translation[0]
    );
    std::fs::remove_dir_all(dir).unwrap();
}
