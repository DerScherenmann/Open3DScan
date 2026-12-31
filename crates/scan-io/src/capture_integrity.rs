//! Offline, bounded-memory capture validation. Replay scope is explicitly record-level.
//! No image bytes are rewritten and no scanner/reconstruction dependency is introduced.
use crate::raw_recording::*;
use std::{
    fs::File,
    io::{self, BufReader},
    path::Path,
};
mod derived_report;
mod json;
mod metadata;
mod rle_tokens;

pub use derived_report::DerivedReport;
pub use metadata::{ACTIVE_CALIBRATION_FOURCC, ACTIVE_CALIBRATION_ID, ACTIVE_CALIBRATION_SCHEMA};

// Observed laser transport: N * (12 KiB - 12) + 4 bytes, with zero
// fill after the final token/EOI. Only relax framing for this envelope.
const BLOCK: usize = 12_276;
fn block_padded(len: usize) -> bool {
    len > BLOCK && len % BLOCK == 4
}

// A block-sized JPEG may be unpadded. Ignore marker bytes inside segments,
// but never let a second EOI hide a corrupt transport tail after the first.
fn terminal_eoi(mut data: &[u8]) -> bool {
    while let Some(i) = data.iter().position(|&b| b == 0xff) {
        let Some((&marker, rest)) = data[i + 1..].split_first() else {
            return false;
        };
        match marker {
            0xd9 => return rest.is_empty(),
            0xff => data = &data[i + 1..],
            0 | 1 | 0xd0..=0xd8 => data = rest,
            _ => {
                let [hi, lo, ..] = rest else {
                    return false;
                };
                let len = usize::from(u16::from_be_bytes([*hi, *lo]));
                if !(2..=rest.len()).contains(&len) {
                    return false;
                }
                data = &rest[len..];
            }
        }
    }
    false
}

// P6 IR2 is a single baseline greyscale scan. Walk length-delimited
// headers (APP data can contain FF D9), then require a real scan end.
fn padded_ir2(rec: &RawRecord) -> bool {
    let raw = &rec.payload;
    if !raw.starts_with(&[0xff, 0xd8]) {
        return false;
    }
    let mut data = &raw[2..];
    let mut sof = false;
    loop {
        let [0xff, marker, hi, lo, ..] = data else {
            return false;
        };
        let len = usize::from(u16::from_be_bytes([*hi, *lo]));
        let Some(segment) = data.get(4..2 + len) else {
            return false;
        };
        data = &data[2 + len..];
        match marker {
            0xe0..=0xef | 0xdb | 0xc4 | 0xdd => (),
            0xc0 if !sof
                && segment.len() == 9
                && segment[0] == 8
                && segment[1..3] == rec.height.to_be_bytes()
                && segment[3..5] == rec.width.to_be_bytes()
                && segment[5..] == [1, 1, 0x11, 0] =>
            {
                sof = true
            }
            0xda if sof && segment == [1, 1, 0, 0, 63, 0] => break,
            _ => return false,
        }
    }
    let mut i = 0;
    while i + 1 < data.len() {
        if data[i] != 0xff {
            i += 1;
            continue;
        }
        match data[i + 1] {
            0 | 0xd0..=0xd7 => i += 2,
            0xff | 0xd9 if i > 0 => {
                // JPEG permits FF fill before markers; P6 uses 2–6 before EOI.
                let Some(end) = data[i + 1..].iter().position(|&b| b != 0xff) else {
                    return false;
                };
                if data[i + 1 + end] != 0xd9 {
                    return false;
                }
                let tail = &data[i + 2 + end..];
                // Zero fill to the block boundary, then the four-byte short EOF.
                return (4..BLOCK + 4).contains(&tail.len()) && tail.iter().all(|&b| b == 0);
            }
            _ => return false,
        }
    }
    false
}

#[derive(Debug, Clone, Default)]
pub struct TimingReport {
    pub count: u64,
    pub first_us: Option<i128>,
    pub last_us: Option<i128>,
    pub nonmonotonic: u64,
    pub long_gaps: u64,
    pub max_gap_us: i128,
}
impl TimingReport {
    fn observe(&mut self, time: i128, gap_limit: i128) {
        if let Some(last) = self.last_us {
            let delta = time - last;
            if delta <= 0 {
                self.nonmonotonic += 1;
            }
            if delta > gap_limit {
                self.long_gaps += 1;
            }
            self.max_gap_us = self.max_gap_us.max(delta);
        }
        self.first_us.get_or_insert(time);
        self.last_us = Some(time);
        self.count += 1;
    }
    pub fn duration_us(&self) -> Option<i128> {
        Some(self.last_us? - self.first_us?)
    }
    pub fn frequency_hz(&self) -> Option<f64> {
        let duration = self.duration_us()?;
        (duration > 0 && self.count > 1 && self.nonmonotonic == 0)
            .then(|| (self.count - 1) as f64 * 1_000_000.0 / duration as f64)
    }
}
#[derive(Debug, Clone)]
pub struct StreamReport {
    pub name: &'static str,
    pub expected: bool,
    pub records: u64,
    /// Raw-header host/kernel clock, not a calibrated device exposure timestamp.
    pub host_timing: TimingReport,
    pub receipt_timing: TimingReport,
    pub transport_timing: TimingReport,
    pub sequence_gaps: u64,
    pub sequence_nonmonotonic: u64,
    pub invalid_payloads: u64,
    pub unsupported_layouts: u64,
    last_sequence: Option<u32>,
    timing_pending: bool,
}
#[derive(Debug, Clone, Default)]
pub struct CaptureIntegrityReport {
    pub derived: DerivedReport,
    pub raw_size_bytes: u64,
    pub raw_crc32: Option<u32>,
    pub streams: Vec<StreamReport>,
    pub total_records: u64,
    pub imu_samples: u64,
    pub imu_device_timing: TimingReport,
    /// Raptor ~200 Hz: prolonged intervals above 1.5 nominal periods, excluding long_gaps.
    pub imu_intervals_7500_to_15000_us: u64,
    pub imu_equal_timestamps: u64,
    pub imu_backwards_timestamps: u64,
    pub imu_first_nonmonotonic: Option<String>,
    pub raw_record_replay_passed: bool,
    pub raw_checksums_verified: bool,
    pub complete: bool,
    pub errors: Vec<String>,
    pub error_count: u64,
    pub warnings: Vec<String>,
    pub warning_count: u64,
    pub settings_changes: u64,
    pub config_records: u64,
    pub calibration_blobs: u64,
    pub calibration_4026_present: bool,
    pub calibration_4027_present: bool,
    pub calibration_laser_present: bool,
    /// Formatted active calibration validated separately from opaque factory blobs.
    pub active_calibration_validated: bool,
    pub active_calibration_source: Option<String>,
    pub sensor_records_without_config: u64,
    pub sensor_records_without_active_calibration: u64,
    pub declared_dropped_frames: u64,
    pub gap_events: u64,
    pub rejected_frames: u64,
    pub fatal_recording_events: u64,
    pub session_events: u64,
    /// Bounded context change log (first 64), with total counters above.
    pub context_events: Vec<String>,
    mode: Option<u8>,
    active_supports_laser: bool,
}
impl CaptureIntegrityReport {
    pub fn passed(&self) -> bool {
        self.error_count == 0
            && self.warning_count == 0
            && self.complete
            && self.raw_record_replay_passed
            && self.streams.iter().all(|s| !s.expected || s.records > 0)
    }
    pub fn to_text(&self) -> String {
        let mut text = format!(
            "Capture integrity: {}\n",
            if self.passed() {
                "PASS"
            } else {
                "FAIL / INCOMPLETE"
            }
        );
        for s in &self.streams {
            text.push_str(&format!("{}: {} ({} records; expected={}); raw header duration {:?} us, frequency {:?} Hz, nonmonotonic {}, long gaps {}, max gap {} us; sequence lost {}, reordered {}, invalid payloads {}, unsupported layouts {}\n", s.name, if s.records == 0 { "MISSING" } else { "present" }, s.records, s.expected, s.host_timing.duration_us(), s.host_timing.frequency_hz(), s.host_timing.nonmonotonic, s.host_timing.long_gaps, s.host_timing.max_gap_us, s.sequence_gaps, s.sequence_nonmonotonic, s.invalid_payloads, s.unsupported_layouts));
        }
        for s in self.streams.iter().take(3) {
            text.push_str(&format!("{} camera timing: host receipt {:?} Hz ({} records), transport/kernel {:?} Hz ({} records); device exposure clock: UNAVAILABLE (not inferred from host time)\n", s.name, s.receipt_timing.frequency_hz(), s.receipt_timing.count, s.transport_timing.frequency_hz(), s.transport_timing.count));
        }
        text.push_str(&format!("IMU samples: {}; device duration {:?} us, frequency {:?} Hz, nonmonotonic {}, gaps {}\nRaw deterministic record replay: {} (not scanner reconstruction)\nRaw CRC bitflip verification: {}\nClean end: {}; records: {}\nCalibration: {} blobs; 4026={}, 4027={}, laser={}; active validated={} (blob presence is not calibration validity)\nConfig records: {}; setting changes: {}; session events: {}; gap events: {}; declared drops: {}; rejected: {}; fatal events: {}\n", self.imu_samples, self.imu_device_timing.duration_us(), self.imu_device_timing.frequency_hz(), self.imu_device_timing.nonmonotonic, self.imu_device_timing.long_gaps, self.raw_record_replay_passed, self.raw_checksums_verified, self.complete, self.total_records, self.calibration_blobs, self.calibration_4026_present, self.calibration_4027_present, self.calibration_laser_present, self.active_calibration_validated, self.config_records, self.settings_changes, self.session_events, self.gap_events, self.declared_dropped_frames, self.rejected_frames, self.fatal_recording_events));
        text.push_str(&format!("Derived: available={}; frames={}, points={}, normals={}, known sigma={}, UNKNOWN sigma={}, tracked={}, lost={}, invalid={}; raw reference matches={}; actual record roundtrip replay={} (not scanner reconstruction)\nScanner reconstruction/depth/tracking replay: NOT RUN by IO inspector\n", self.derived.available, self.derived.frames, self.derived.points, self.derived.normals, self.derived.known_sigma_points, self.derived.unknown_sigma_points, self.derived.tracked_frames, self.derived.lost_tracking_frames, self.derived.invalid_values, self.derived.raw_reference_matches, self.derived.replay_passed));
        text.push_str(&format!("Active calibration source: {:?}; sensor records without config={}, without active calibration={}\n", self.active_calibration_source, self.sensor_records_without_config, self.sensor_records_without_active_calibration));
        text.push_str(&format!(
            "IMU device timestamps: equal={}, backwards={}, intervals (7500, 15000] us={}\n",
            self.imu_equal_timestamps,
            self.imu_backwards_timestamps,
            self.imu_intervals_7500_to_15000_us
        ));
        if let Some(first) = &self.imu_first_nonmonotonic {
            text.push_str(&format!("First nonmonotonic IMU timestamp: {first}\n"));
        }
        for event in &self.context_events {
            text.push_str(&format!("Context: {event}\n"));
        }
        for error in &self.errors {
            text.push_str(&format!("ERROR: {error}\n"));
        }
        for warning in &self.warnings {
            text.push_str(&format!("WARNING: {warning}\n"));
        }
        text.push_str(&format!(
            "Totals: {} errors, {} warnings (details capped at 64 each)\n",
            self.error_count, self.warning_count
        ));
        text
    }
    fn error(&mut self, message: impl Into<String>) {
        self.error_count += 1;
        if self.errors.len() < 64 {
            self.errors.push(message.into());
        }
    }
    fn warn(&mut self, message: impl Into<String>) {
        self.warning_count += 1;
        if self.warnings.len() < 64 {
            self.warnings.push(message.into());
        }
    }
    fn context(&mut self, rec: &RawRecord, detail: impl std::fmt::Debug) {
        if self.context_events.len() < 64 {
            self.context_events.push(format!(
                "{} us {:?}: {:?}",
                rec.timestamp_us, rec.kind, detail
            ));
        }
    }
    fn observe(&mut self, rec: &RawRecord) {
        self.total_records += 1;
        let kind = rec.kind as usize;
        if (1..=4).contains(&kind) {
            if self.mode.is_none() {
                self.sensor_records_without_config += 1;
            }
            if !self.active_calibration_validated {
                self.sensor_records_without_active_calibration += 1;
            }
            let s = &mut self.streams[kind - 1];
            s.records += 1;
            s.host_timing.observe(i128::from(rec.timestamp_us), 100_000);
            if let Some(last) = s.last_sequence {
                let delta = rec.sequence.wrapping_sub(last);
                if delta == 0 || delta > i32::MAX as u32 {
                    s.sequence_nonmonotonic += 1;
                } else {
                    s.sequence_gaps += u64::from(delta - 1);
                }
            }
            s.last_sequence = Some(rec.sequence);
            s.timing_pending = kind <= 3;
            if rec.timestamp_us <= 0 {
                self.error("invalid host timestamp");
            }
        }
        match rec.kind {
            StreamKind::Ir1 | StreamKind::Ir2 | StreamKind::Rgb => self.image(rec),
            StreamKind::Imu => self.hid(rec),
            StreamKind::CaptureTiming => match CaptureTiming::decode(&rec.payload) {
                Ok(t) => {
                    let s = &mut self.streams[t.stream as usize - 1];
                    s.receipt_timing
                        .observe(i128::from(t.host_receipt_us), 100_000);
                    s.transport_timing
                        .observe(i128::from(t.transport_timestamp_us), 100_000);
                    // The writer submits image then companion under the same sink lock.
                    let paired = s.timing_pending
                        && s.last_sequence == Some(t.sequence)
                        && s.host_timing.last_us == Some(i128::from(t.transport_timestamp_us));
                    s.timing_pending = false;
                    if !paired
                        || rec.sequence != t.sequence
                        || rec.timestamp_us != t.host_receipt_us
                    {
                        self.error(format!(
                            "{:?} #{}: CaptureTiming image/header mismatch",
                            t.stream, t.sequence
                        ));
                    }
                    if t.host_receipt_us <= 0 || t.transport_timestamp_us <= 0 {
                        self.error("invalid CaptureTiming host/kernel timestamp");
                    }
                }
                Err(e) => self.error(e.to_string()),
            },
            StreamKind::RecordingEnd => self.complete = true,
            StreamKind::CalibBlob => {
                self.calibration_blobs += 1;
                if rec.sequence == ACTIVE_CALIBRATION_ID {
                    self.active_supports_laser = metadata::validate(&rec.payload, true).is_ok();
                    match metadata::validate(&rec.payload, matches!(self.mode, Some(0 | 3))) {
                        Ok(source) => {
                            self.active_calibration_validated = true;
                            self.active_calibration_source = Some(source);
                        }
                        Err(e) => {
                            self.active_calibration_validated = false;
                            self.error(e);
                        }
                    }
                }
                if !rec.payload.is_empty() {
                    match rec.sequence {
                        4026 => self.calibration_4026_present = true,
                        4027 => self.calibration_4027_present = true,
                        0 | 0x200000 => self.calibration_laser_present = true,
                        _ => {}
                    }
                }
                self.context(rec, (rec.sequence, rec.payload.len()));
            }
            StreamKind::CaptureConfig => {
                self.config_records += 1;
                match CaptureConfig::decode(&rec.payload) {
                    Ok(config) => {
                        if self.mode.is_some_and(|mode| mode != config.mode) {
                            self.active_calibration_validated = false;
                        }
                        self.mode = Some(config.mode);
                        if let Some(mask) = config.expected_streams {
                            for (i, stream) in self.streams.iter_mut().enumerate() {
                                stream.expected = mask & (1 << i) != 0;
                            }
                        }
                        if matches!(config.mode, 0 | 3)
                            && self.active_calibration_validated
                            && !self.active_supports_laser
                        {
                            self.active_calibration_validated = false;
                            self.error("active calibration does not contain laser planes for selected mode");
                        }
                        self.context(
                            rec,
                            (
                                config.mode,
                                config.marker_tracking,
                                config.expected_streams,
                                String::from_utf8_lossy(
                                    &config.context[..config.context.len().min(4096)],
                                ),
                            ),
                        );
                    }
                    Err(e) => {
                        self.error(format!("invalid CaptureConfig: {e}"));
                        self.context(rec, &rec.payload[..rec.payload.len().min(16)]);
                    }
                }
            }
            StreamKind::ScannerMeta => {
                if rec.payload.len() > 65536 {
                    self.error("ScannerMeta exceeds 64 KiB");
                } else if let Ok(text) = std::str::from_utf8(&rec.payload) {
                    for line in text.lines() {
                        if let Some(expected) = line.strip_prefix("expected_streams=") {
                            let mut mask = [false; 4];
                            let mut valid = !expected.is_empty();
                            for name in expected.split(',') {
                                match name {
                                    "IR1" => mask[0] = true,
                                    "IR2" => mask[1] = true,
                                    "RGB" => mask[2] = true,
                                    "HID" | "IMU" => mask[3] = true,
                                    _ => valid = false,
                                }
                            }
                            if valid {
                                for (s, expected) in self.streams.iter_mut().zip(mask) {
                                    s.expected = expected;
                                }
                            } else {
                                self.error("invalid expected_streams metadata; default requirements retained");
                            }
                        }
                    }
                } else {
                    self.error("ScannerMeta not UTF-8");
                }
            }
            StreamKind::SettingsChanged => {
                self.settings_changes += 1;
                match SettingsEvent::decode(&rec.payload) {
                    Ok(event) => {
                        if event.field == SettingsField::ScanMode {
                            match event.value {
                                SettingsValue::U32(value) if value <= 3 => {
                                    let mode = value as u8;
                                    if self.mode != Some(mode) {
                                        self.active_calibration_validated = false;
                                    }
                                    self.mode = Some(mode);
                                }
                                _ => {
                                    self.active_calibration_validated = false;
                                    self.error("invalid ScanMode setting value");
                                }
                            }
                        }
                        self.context(rec, event);
                    }
                    Err(e) => self.error(e.to_string()),
                }
            }
            StreamKind::FrameGap => {
                self.gap_events += 1;
                match FrameGapRecord::decode(&rec.payload) {
                    Ok(event) => {
                        self.declared_dropped_frames += u64::from(event.frames_lost());
                        self.context(rec, event);
                    }
                    Err(e) => self.error(e.to_string()),
                }
            }
            StreamKind::FrameRejected => {
                self.rejected_frames += 1;
                match FrameRejectedRecord::decode(&rec.payload) {
                    Ok(event) => self.context(rec, event),
                    Err(e) => self.error(e.to_string()),
                }
            }
            StreamKind::SessionEvent => {
                self.session_events += 1;
                match SessionEventRecord::decode(&rec.payload) {
                    Ok(event) => {
                        if matches!(
                            event.reason,
                            SessionReason::QueueOverflow | SessionReason::Error
                        ) {
                            self.fatal_recording_events += 1;
                            self.error(format!("fatal recording event: {:?}", event.reason));
                        }
                        self.context(rec, event);
                    }
                    Err(e) => self.error(e.to_string()),
                }
            }
        }
    }
    fn image(&mut self, rec: &RawRecord) {
        let pixels = usize::from(rec.width) * usize::from(rec.height);
        let code = rec.fourcc.to_le_bytes();
        let valid = match &code {
            b"GREY" => Some(pixels > 0 && rec.payload.len() == pixels),
            b"YUYV" | b"UYVY" | b"Y16 " => Some(
                pixels > 0
                    && rec.payload.len() == pixels * 2
                    && (code == *b"Y16 " || rec.width.is_multiple_of(2)),
            ),
            b"RGB3" | b"BGR3" => Some(pixels > 0 && rec.payload.len() == pixels * 3),
            b"MJPG" if rec.kind == StreamKind::Ir2 && (rec.width, rec.height) == (1920, 1200) => {
                let raw = &rec.payload;
                let block = block_padded(raw.len());
                Some(if !raw.starts_with(&[0xff, 0xd8, 0xff]) {
                    false
                } else if raw.ends_with(&[0xff, 0xd9]) {
                    !block || terminal_eoi(raw)
                } else {
                    block && padded_ir2(rec)
                })
            }
            b"MJPG"
                if rec.kind == StreamKind::Ir1
                    && (rec.width, rec.height) == (1920, 1200)
                    && !rec.payload.starts_with(&[0xff, 0xd8, 0xff]) =>
            {
                let raw = &rec.payload;
                let expected = rle_tokens::RLE_ROW_STRIDE_1920 * usize::from(rec.height);
                Some(
                    rle_tokens::walk(raw, expected, |_, _, _| {}).is_ok_and(|end| {
                        end == raw.len()
                            || (block_padded(raw.len())
                                // The separate short EOF contributes four zeros in
                                // addition to the unused part of the last data block.
                                && raw.len() - end < BLOCK + 4
                                && (end..raw.len()).all(|i| raw[i ^ 1] == 0))
                    }),
                )
            }
            // Unknown non-JPEG IR1 modes remain unsupported, never guessed by size.
            b"MJPG"
                if rec.kind == StreamKind::Ir1 && !rec.payload.starts_with(&[0xff, 0xd8, 0xff]) =>
            {
                None
            }
            // Container-level compressed framing only: not a JPEG decode/reconstruction claim.
            b"MJPG" | b"JPEG" => Some(
                pixels > 0
                    && rec.payload.starts_with(&[0xff, 0xd8])
                    && rec.payload.ends_with(&[0xff, 0xd9]),
            ),
            _ => None,
        };
        let s = &mut self.streams[rec.kind as usize - 1];
        match valid {
            Some(false) => {
                s.invalid_payloads += 1;
                self.error(format!(
                    "{:?}: malformed original transport layout {:?}",
                    rec.kind, code
                ));
            }
            None => {
                s.unsupported_layouts += 1;
                self.warn(format!(
                    "{:?}: unsupported FOURCC {:?}; bytes preserved, layout not validated",
                    rec.kind, code
                ));
            }
            Some(true) => {}
        }
    }
    fn hid(&mut self, rec: &RawRecord) {
        let p = &rec.payload;
        // Button reports are preserved but do not count as IMU samples.
        if p.first() != Some(&1) {
            return;
        }
        if p.len() < 8
            || p[2] < 24
            || p[3] == 0
            // Count is an on-wire u8; the declared stride/count must fit the
            // preserved report. Ten 24-byte samples fit a 248-byte report.
            || 8 + usize::from(p[2]) * usize::from(p[3]) > p.len()
        {
            self.streams[3].invalid_payloads += 1;
            self.error("truncated/invalid HID IMU batch");
            return;
        }
        for i in 0..usize::from(p[3]) {
            let off = 8 + i * usize::from(p[2]);
            let ts = u64::from_le_bytes(p[off + 16..off + 24].try_into().unwrap());
            if let Some(previous) = self.imu_device_timing.last_us {
                let delta = i128::from(ts) - previous;
                if (7_501..=15_000).contains(&delta) {
                    self.imu_intervals_7500_to_15000_us += 1;
                }
                if delta <= 0 {
                    if delta == 0 {
                        self.imu_equal_timestamps += 1;
                    } else {
                        self.imu_backwards_timestamps += 1;
                    }
                    self.imu_first_nonmonotonic.get_or_insert_with(|| {
                        format!(
                            "sequence={}, slot={i}, previous_us={previous}, device_us={ts}",
                            rec.sequence
                        )
                    });
                }
            }
            self.imu_device_timing.observe(i128::from(ts), 15_000);
            self.imu_samples += 1;
            if ts == 0 {
                self.error("zero IMU device timestamp");
            }
        }
    }
    fn finish(&mut self) {
        if !self.complete {
            self.error("missing clean RecordingEnd");
        }
        if self.config_records == 0 {
            self.error("missing capture config");
        }
        if self.sensor_records_without_config > 0 {
            self.error("sensor records lack preceding valid capture config");
        }
        if self.sensor_records_without_active_calibration > 0 {
            self.error(
                "sensor records lack preceding valid active calibration (including mode changes)",
            );
        }
        if !self.active_calibration_validated {
            self.error("active calibration validation unavailable/missing (opaque blob presence is insufficient)");
        }
        if matches!(self.mode, Some(1 | 2))
            && !(self.calibration_4026_present && self.calibration_4027_present)
        {
            self.error("missing NIR calibration 4026/4027");
        }
        if matches!(self.mode, Some(0 | 3)) && !self.calibration_laser_present {
            self.error("missing laser calibration blob");
        }
        // A legacy recording can lack camera companions altogether.
        if self.streams.iter().any(|s| s.receipt_timing.count > 0) {
            for i in 0..3 {
                let s = &self.streams[i];
                if s.receipt_timing.count != s.records {
                    self.error(format!(
                        "{}: CaptureTiming count {} for {} images",
                        s.name, s.receipt_timing.count, s.records
                    ));
                }
            }
        }
        for i in 0..self.streams.len() {
            let s = &self.streams[i];
            if s.expected && s.records == 0 {
                self.error(format!("{}: MISSING expected stream", self.streams[i].name));
            }
            if self.streams[i].host_timing.nonmonotonic > 0 {
                self.error(format!(
                    "{}: nonmonotonic host timestamp",
                    self.streams[i].name
                ));
            }
            if self.streams[i].sequence_gaps > 0
                || self.streams[i].sequence_nonmonotonic > 0
                || self.streams[i].host_timing.long_gaps > 0
            {
                self.warn(format!(
                    "{}: observed sequence/time gaps or reordering",
                    self.streams[i].name
                ));
            }
        }
        if self.streams[3].expected && self.imu_samples == 0 {
            self.error("HID present/missing but no decoded IMU samples");
        }
        if self.imu_device_timing.nonmonotonic > 0 {
            self.error("nonmonotonic IMU device timestamp");
        }
        if self.imu_intervals_7500_to_15000_us > 0 {
            self.warn("IMU device timestamp intervals: 7500 < delta <= 15000 us");
        }
        if self.imu_device_timing.long_gaps > 0 {
            self.warn("IMU device timestamp gaps > 15 ms");
        }
        if self.rejected_frames > 0 || self.gap_events > 0 {
            self.warn("recorded rejection/gap events (declared and observed drops are not added together)");
        }
    }
}
/// Read-only inspection; file access errors are returned, malformed contents become report errors.
/// Holds at most two bounded raw records concurrently; no per-frame history is retained.
pub fn inspect_capture(raw: &Path, derived: Option<&Path>) -> io::Result<CaptureIntegrityReport> {
    let mut report = CaptureIntegrityReport {
        streams: ["IR1", "IR2", "RGB", "HID/IMU"]
            .into_iter()
            .map(|name| StreamReport {
                name,
                expected: true,
                records: 0,
                host_timing: TimingReport::default(),
                receipt_timing: TimingReport::default(),
                transport_timing: TimingReport::default(),
                sequence_gaps: 0,
                sequence_nonmonotonic: 0,
                invalid_payloads: 0,
                unsupported_layouts: 0,
                last_sequence: None,
                timing_pending: false,
            })
            .collect(),
        ..CaptureIntegrityReport::default()
    };
    let input = File::open(raw)?;
    report.raw_size_bytes = input.metadata()?.len();
    let result = (|| -> io::Result<()> {
        let mut first = RawReader::open(BufReader::new(input))?;
        let checksummed = first.checksummed();
        if !checksummed {
            report.warn(
                "legacy raw: persisted checksum unavailable; bitflip verification NOT AVAILABLE",
            );
        }
        let mut replay = RawReader::open(BufReader::new(File::open(raw)?))?;
        while let Some(rec) = first.next_record()? {
            if replay.next_record()?.as_ref() != Some(&rec) {
                return Err(io::Error::other("raw record replay mismatch"));
            }
            report.observe(&rec);
        }
        report.raw_record_replay_passed = replay.next_record()?.is_none();
        report.raw_checksums_verified = checksummed && report.raw_record_replay_passed;
        Ok(())
    })();
    if let Err(e) = result {
        report.error(format!("raw integrity/replay: {e}"));
    }
    report.finish();
    derived_report::inspect(&mut report, raw, derived);
    Ok(report)
}
#[cfg(test)]
mod transport_tests {
    use super::*;

    fn image(kind: StreamKind, payload: Vec<u8>) -> RawRecord {
        RawRecord {
            kind,
            width: 1920,
            height: 1200,
            fourcc: u32::from_le_bytes(*b"MJPG"),
            sequence: 1,
            timestamp_us: 1,
            payload,
        }
    }

    fn inspect(rec: &RawRecord) -> StreamReport {
        let path = std::env::temp_dir().join(format!(
            "p6-{}-{:?}.raw",
            std::process::id(),
            std::thread::current().id()
        ));
        let mut writer = RawWriter::create(File::create_new(&path).unwrap()).unwrap();
        writer.write_record(rec).unwrap();
        drop(writer);
        let report = inspect_capture(&path, None).unwrap();
        std::fs::remove_file(path).unwrap();
        let stream = &report.streams[rec.kind as usize - 1];
        assert_eq!(stream.records, 1);
        stream.clone()
    }

    #[test]
    fn ir2_rejects_unpadded_mjpg_without_marker_prefix() {
        let rec = image(StreamKind::Ir2, vec![0xff, 0xd8, 0, 0xff, 0xd9]);
        assert_eq!(inspect(&rec).invalid_payloads, 1);
    }

    #[test]
    fn ir2_accepts_unpadded_block_length_jpeg_with_comment() {
        let mut jpeg = include_bytes!("../../scan-driver/tests/data/gray.jpg").to_vec();
        let extra = BLOCK + 4 - jpeg.len();
        let mut comment = vec![0xff, 0xfe];
        comment.extend_from_slice(&((extra - 2) as u16).to_be_bytes());
        comment.extend_from_slice(&[0xff, 0xd9]); // Data, not the scan end.
        comment.resize(extra, b'x');
        jpeg.splice(2..2, comment);
        let rec = image(StreamKind::Ir2, jpeg);
        assert_eq!(inspect(&rec).invalid_payloads, 0);
    }

    #[test]
    fn ir2_padding_excludes_short_eof() {
        let mut jpeg = include_bytes!("../../scan-driver/tests/data/gray.jpg").to_vec();
        jpeg[94..98].copy_from_slice(&[4, 176, 7, 128]);
        let extra = BLOCK + 2 - jpeg.len();
        let mut app = vec![0xff, 0xe1];
        app.extend_from_slice(&((extra - 2) as u16).to_be_bytes());
        app.resize(extra, 0);
        jpeg.splice(2..2, app);
        jpeg.resize(2 * BLOCK + 4, 0);
        let mut rec = image(StreamKind::Ir2, jpeg);
        assert_eq!(inspect(&rec).invalid_payloads, 0);
        *rec.payload.last_mut().unwrap() = 1;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        *rec.payload.last_mut().unwrap() = 0;
        rec.payload.resize(3 * BLOCK + 4, 0);
        assert_eq!(inspect(&rec).invalid_payloads, 1);
    }

    #[test]
    fn ir2_accepts_only_framed_jpeg_with_bounded_zero_padding() {
        let mut jpeg = include_bytes!("../../scan-driver/tests/data/gray.jpg").to_vec();
        // Synthetic SOF dimensions; this is a framing check, not a JPEG decode.
        jpeg[94..98].copy_from_slice(&[4, 176, 7, 128]);
        let eoi = jpeg.len() - 2;
        jpeg.splice(eoi..eoi, [0xff; 5]);
        let end = jpeg.len();
        jpeg.resize(12280, 0);
        let mut rec = image(StreamKind::Ir2, jpeg);
        assert_eq!(inspect(&rec).invalid_payloads, 0);
        rec.kind = StreamKind::Rgb;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.kind = StreamKind::Ir2;
        let n = rec.payload.len();
        rec.payload[n - 2..].copy_from_slice(&[0xff, 0xd9]);
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[n - 2..].fill(0);
        rec.payload[end] = 1;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[end] = 0;
        rec.payload[end - 1] = 0;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[end - 1] = 0xd9;
        rec.payload[97] = 0;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[97] = 128;
        rec.payload.resize(24556, 0);
        assert_eq!(inspect(&rec).invalid_payloads, 1);
    }

    #[test]
    fn ir1_padding_excludes_four_byte_usb_eof() {
        // Same alignment as IR1 #328: one encoded byte in the last full block.
        let runs = 3360 * 1200 / 120;
        let split = (6 * BLOCK - 2 * runs - 2) / 2;
        let mut logical = [0x80 | 60, 70].repeat(2 * split);
        logical.extend([0x80 | 120, 70].repeat(runs - split - 1));
        logical.extend([2, 70, 70, 0x80 | 118, 70]);
        assert_eq!(logical.len(), 6 * BLOCK + 1);
        logical.resize(7 * BLOCK + 4, 0);
        for pair in logical.chunks_exact_mut(2) {
            pair.swap(0, 1);
        }
        let mut rec = image(StreamKind::Ir1, logical);
        assert_eq!(inspect(&rec).invalid_payloads, 0);
        rec.payload[6 * BLOCK] = 1;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[6 * BLOCK] = 0;
        rec.payload.extend([0; BLOCK]);
        assert_eq!(inspect(&rec).invalid_payloads, 1);
    }

    #[test]
    fn ir1_checks_exact_rle_expansion_and_logical_tail() {
        let mut wire = [70, 0x80 | 120].repeat(3360 * 1200 / 120);
        let end = wire.len();
        wire.resize(6 * 12276 + 4, 0);
        let mut rec = image(StreamKind::Ir1, wire);
        let stream = inspect(&rec);
        assert_eq!(
            (stream.invalid_payloads, stream.unsupported_layouts),
            (0, 0)
        );
        rec.payload[end + 2] = 7;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[end + 2] = 0;
        rec.payload[1] += 1;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload[1] -= 2;
        assert_eq!(inspect(&rec).invalid_payloads, 1);
        rec.payload.truncate(end - 2);
        assert_eq!(inspect(&rec).invalid_payloads, 1);
    }
}
