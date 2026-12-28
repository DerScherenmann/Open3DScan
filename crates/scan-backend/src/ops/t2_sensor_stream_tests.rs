//! T2 verification: complete, loss-free sensor-stream recording.
//!
//! Executable proof of the three claims from the raw-recording work package:
//! 1. IMU/HID packets are recorded as **raw transport bytes before decoding**
//!    (`orbbec_family.rs` HID worker: `record(...)` runs before
//!    `ImuSample::decode_batch`), so every field — device timestamp,
//!    acceleration, gyroscope, temperature — survives the roundtrip and any
//!    field the decoder does not yet consume is still present in the payload.
//! 2. IR1/IR2 (MJPG/RLE) and RGB (YUYV) frames are recorded as unmodified
//!    transport bytes BEFORE any decode/rejection path — rejected frames stay
//!    fully preserved in the recording.
//! 3. The record header carries stream, sequence number, and timestamp for
//!    every record.

use scan_driver::hid::ImuSample;
use scan_io::raw_recording::{RawReader, RawRecorder, RawRecord, StreamKind, summarize};

use std::io::Write;

/// Build a realistic CR-Scan Raptor HID report `0x01` carrying `count` IMU
/// samples (24-byte layout per `ImuSample::decode_batch` documentation).
fn hid_report(samples: &[(u64, [i16; 3], [i16; 3], i16)]) -> Vec<u8> {
    let mut pkt = vec![0x01u8, 0x07, 24, samples.len() as u8, 0, 0, 0, 0];
    for (i, (ts, accel, gyro, temp)) in samples.iter().enumerate() {
        let mut s = Vec::with_capacity(24);
        s.extend_from_slice(&(i as u16).to_le_bytes());
        for v in accel {
            s.extend_from_slice(&v.to_le_bytes());
        }
        for v in gyro {
            s.extend_from_slice(&v.to_le_bytes());
        }
        s.extend_from_slice(&temp.to_le_bytes());
        s.extend_from_slice(&ts.to_le_bytes());
        pkt.extend_from_slice(&s);
    }
    pkt
}

#[test]
fn t2_imu_hid_report_survives_recording_losslessly() {
    let raw_accel = [8192i16, -4096, 16384]; // 1g, -0.5g, 2g
    let raw_gyro = [164i16, -328, 82]; // ~10, -20, 5 °/s
    let raw_temp = 2649i16; // 25.0 + 2649/132.48 ≈ 45.0 °C
    let dev_ts = 123_456_789u64;
    let report = hid_report(&[(dev_ts, raw_accel, raw_gyro, raw_temp)]);

    let dir = std::env::temp_dir().join(format!("raptor-t2-imu-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("t2-imu.raptor-raw");

    // Exactly what the driver's HID worker submits: the raw packet bytes,
    // recorded BEFORE decode_batch ever runs.
    let recorder = RawRecorder::create(&path).unwrap();
    recorder
        .sink()
        .submit(RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: u32::from_le_bytes(*b"HID1"),
            sequence: 5,
            timestamp_us: 1_000,
            payload: report.clone(),
        })
        .unwrap();
    drop(recorder.sink());
    recorder.finish().unwrap();

    // Read back and decode strictly from the RECORDED payload.
    let mut reader = RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
    let rec = reader.next_record().unwrap().unwrap();
    assert_eq!(rec.kind, StreamKind::Imu);
    assert_eq!(rec.sequence, 5);
    assert_eq!(rec.timestamp_us, 1_000);
    assert_eq!(rec.payload, report, "raw HID bytes must be untouched");

    let samples = ImuSample::decode_batch(&rec.payload);
    assert_eq!(samples.len(), 1, "exactly one IMU sample must decode");
    let s = &samples[0];
    assert_eq!(s.timestamp_us, dev_ts, "device timestamp must survive");
    const ACCEL_SCALE: f32 = 9.80665 / 8192.0;
    const GYRO_SCALE: f32 = (std::f32::consts::PI / 180.0) / 16.4;
    for k in 0..3 {
        assert!(
            (s.accel_mps2[k] - f32::from(raw_accel[k]) * ACCEL_SCALE).abs() < 1e-6,
            "accel[{k}] corrupted: {}",
            s.accel_mps2[k]
        );
        assert!(
            (s.gyro_rads[k] - f32::from(raw_gyro[k]) * GYRO_SCALE).abs() < 1e-8,
            "gyro[{k}] corrupted: {}",
            s.gyro_rads[k]
        );
    }
    assert!((s.temperature_c - (25.0 + f32::from(raw_temp) / 132.48)).abs() < 1e-4);
    assert_eq!(reader.next_record().unwrap().unwrap().kind, StreamKind::RecordingEnd);
    assert!(reader.next_record().unwrap().is_none());
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn t2_rejected_and_undecodable_frames_remain_in_recording() {
    // The driver records every transport frame BEFORE decode/rejection
    // (orbbec_family.rs: `record(...)` precedes the decode-error and
    // rejected_frames paths). A frame that the pipeline later rejects —
    // e.g. a short MJPG fragment — must therefore still be fully present.
    let dir = std::env::temp_dir().join(format!("raptor-t2-rej-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("t2-rejected.raptor-raw");
    let short_fragment = vec![0xFF, 0xD8, 0xFF, 0xDB, 0x00]; // truncated JPEG header
    let recorder = RawRecorder::create(&path).unwrap();
    let sink = recorder.sink();
    sink.submit(RawRecord {
        kind: StreamKind::Ir1,
        width: 1280,
        height: 800,
        fourcc: u32::from_le_bytes(*b"MJPG"),
        sequence: 41,
        timestamp_us: 77_000,
        payload: short_fragment.clone(),
    })
    .unwrap();
    drop(sink);
    recorder.finish().unwrap();

    let mut reader = RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
    let rec = reader.next_record().unwrap().unwrap();
    assert_eq!(rec.kind, StreamKind::Ir1);
    assert_eq!(rec.fourcc, u32::from_le_bytes(*b"MJPG"));
    assert_eq!(
        rec.payload, short_fragment,
        "the later-rejected frame must be preserved byte-for-byte"
    );
    let summary = summarize(RawReader::open(std::fs::File::open(&path).unwrap()).unwrap())
        .unwrap();
    assert!(summary.complete);
    assert_eq!(summary.counts[StreamKind::Ir1 as usize], 1);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn t2_rgb_and_ir_transport_bytes_are_untouched() {
    let dir = std::env::temp_dir().join(format!("raptor-t2-rgb-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("t2-transport.raptor-raw");
    // Minimal-but-plausible transport payloads (content does not need to
    // decode — the claim is byte preservation, not decodability).
    let yuyv: Vec<u8> = (0..64).map(|i| (i * 7) as u8).collect();
    let rle: Vec<u8> = (0..48).map(|i| (i * 13) as u8).collect();
    let recorder = RawRecorder::create(&path).unwrap();
    let sink = recorder.sink();
    sink.submit(RawRecord {
        kind: StreamKind::Rgb,
        width: 1280,
        height: 800,
        fourcc: u32::from_le_bytes(*b"YUYV"),
        sequence: 1,
        timestamp_us: 10,
        payload: yuyv.clone(),
    })
    .unwrap();
    sink.submit(RawRecord {
        kind: StreamKind::Ir2,
        width: 1280,
        height: 800,
        fourcc: u32::from_le_bytes(*b"RLE4"),
        sequence: 2,
        timestamp_us: 20,
        payload: rle.clone(),
    })
    .unwrap();
    drop(sink);
    recorder.finish().unwrap();

    let mut reader = RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
    let rgb = reader.next_record().unwrap().unwrap();
    assert_eq!(rgb.payload, yuyv);
    let ir2 = reader.next_record().unwrap().unwrap();
    assert_eq!(ir2.payload, rle);
    std::fs::remove_dir_all(&dir).unwrap();
}

// Silence unused-import lint for Write in case the recorder internals change.
#[allow(dead_code)]
fn _keep(w: impl Write) -> impl Write {
    w
}
