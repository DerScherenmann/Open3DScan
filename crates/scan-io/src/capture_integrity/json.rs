use super::{CaptureIntegrityReport, TimingReport};
use std::{
    fs::OpenOptions,
    io::{self, Write},
    path::Path,
};
fn quote(text: &str) -> String {
    let mut out = String::from("\"");
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c < '\u{20}' => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}
fn strings(values: &[String]) -> String {
    format!(
        "[{}]",
        values
            .iter()
            .map(|s| quote(s))
            .collect::<Vec<_>>()
            .join(",")
    )
}
fn timing(t: &TimingReport) -> String {
    format!("{{\"count\":{},\"first_us\":{},\"last_us\":{},\"duration_us\":{},\"frequency_hz\":{},\"nonmonotonic\":{},\"long_gaps\":{},\"max_gap_us\":{}}}", t.count, t.first_us.map_or("null".into(), |v| v.to_string()), t.last_us.map_or("null".into(), |v| v.to_string()), t.duration_us().map_or("null".into(), |v| v.to_string()), t.frequency_hz().map_or("null".into(), |v| v.to_string()), t.nonmonotonic, t.long_gaps, t.max_gap_us)
}
impl CaptureIntegrityReport {
    /// Dependency-free JSON schema 1. Unknown/unavailable fields remain explicit.
    pub fn to_json(&self) -> String {
        let streams = self.streams.iter().map(|s| format!("{{\"name\":{},\"expected\":{},\"available\":{},\"records\":{},\"host_timing\":{},\"receipt_timing\":{},\"transport_timing\":{},\"device_exposure_clock\":\"unavailable\",\"sequence_gaps\":{},\"sequence_nonmonotonic\":{},\"invalid_payloads\":{},\"unsupported_layouts\":{}}}", quote(s.name), s.expected, s.records > 0, s.records, timing(&s.host_timing), timing(&s.receipt_timing), timing(&s.transport_timing), s.sequence_gaps, s.sequence_nonmonotonic, s.invalid_payloads, s.unsupported_layouts)).collect::<Vec<_>>().join(",");
        let imu_anomalies = format!(
            "{{\"equal\":{},\"backwards\":{},\"intervals_7500_to_15000_us\":{},\"first_nonmonotonic\":{}}}",
            self.imu_equal_timestamps,
            self.imu_backwards_timestamps,
            self.imu_intervals_7500_to_15000_us,
            self.imu_first_nonmonotonic
                .as_deref()
                .map_or_else(|| "null".into(), quote),
        );
        let d = &self.derived;
        let derived = format!("{{\"available\":{},\"raw_reference_matches\":{},\"record_roundtrip_replay_passed\":{},\"frames\":{},\"points\":{},\"normals\":{},\"known_sigma_points\":{},\"unknown_sigma_points\":{},\"tracked_frames\":{},\"lost_tracking_frames\":{},\"invalid_values\":{}}}", d.available, d.raw_reference_matches, d.replay_passed, d.frames, d.points, d.normals, d.known_sigma_points, d.unknown_sigma_points, d.tracked_frames, d.lost_tracking_frames, d.invalid_values);
        format!("{{\"schema_version\":1,\"passed\":{},\"complete\":{},\"raw_checksums_verified\":{},\"raw_record_replay_passed\":{},\"scanner_reconstruction_replay\":\"not_run\",\"raw_size_bytes\":{},\"raw_crc32\":{},\"total_records\":{},\"streams\":[{}],\"imu_samples\":{},\"imu_device_timing\":{},\"imu_timestamp_anomalies\":{imu_anomalies},\"calibration\":{{\"blobs\":{},\"id_4026_present\":{},\"id_4027_present\":{},\"laser_present\":{},\"active_validated\":{}}},\"config_records\":{},\"settings_changes\":{},\"session_events\":{},\"gap_events\":{},\"declared_dropped_frames\":{},\"rejected_frames\":{},\"fatal_recording_events\":{},\"derived\":{},\"error_count\":{},\"warning_count\":{},\"errors\":{},\"warnings\":{},\"context_events\":{},\"text\":{}}}\n", self.passed(), self.complete, self.raw_checksums_verified, self.raw_record_replay_passed, self.raw_size_bytes, self.raw_crc32.map_or("null".into(), |c| c.to_string()), self.total_records, streams, self.imu_samples, timing(&self.imu_device_timing), self.calibration_blobs, self.calibration_4026_present, self.calibration_4027_present, self.calibration_laser_present, self.active_calibration_validated, self.config_records, self.settings_changes, self.session_events, self.gap_events, self.declared_dropped_frames, self.rejected_frames, self.fatal_recording_events, derived, self.error_count, self.warning_count, strings(&self.errors), strings(&self.warnings), strings(&self.context_events), quote(&self.to_text()))
    }
    /// Creates a new sidecar only; cannot overwrite the recording or any existing artifact.
    pub fn write_json(&self, path: &Path) -> io::Result<()> {
        let mut file = OpenOptions::new().write(true).create_new(true).open(path)?;
        file.write_all(self.to_json().as_bytes())?;
        file.sync_all()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn json_escapes_control_characters_and_quotes() {
        assert_eq!(quote("a\n\"\\\u{1}ß"), "\"a\\n\\\"\\\\\\u0001ß\"");
    }
}
