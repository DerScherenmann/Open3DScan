use super::*;
use std::sync::mpsc;
use std::time::Duration;

fn event(phase: SessionPhase) -> RawRecord {
    SessionEventRecord {
        phase,
        reason: SessionReason::UserRequest,
    }
    .to_record(0)
}

fn frame(kind: StreamKind, sequence: u32, pixels: usize) -> Vec<RawRecord> {
    let camera = RawRecord {
        kind,
        sequence,
        width: 1920,
        height: 1200,
        fourcc: u32::from_le_bytes(*b"GREY"),
        timestamp_us: i64::from(sequence) * 20_000,
        payload: vec![sequence as u8; pixels],
    };
    let timing = CaptureTiming {
        stream: kind,
        sequence,
        host_receipt_us: camera.timestamp_us,
        transport_timestamp_us: camera.timestamp_us,
        transport_flags: 0,
        uvc_pts: None,
        v4l2_pts: None,
    }
    .to_record();
    vec![camera, timing]
}

// Freeze the first write until exactly the arrivals for this stall have
// accumulated. No OS scheduling or wall-clock throughput assumptions.
fn stall(ms: usize, pixels: usize) {
    let output = SharedOutput(Default::default());
    let (entered, waiting) = mpsc::channel();
    let (resume, release) = mpsc::channel();
    let recorder = RawRecorder::with_writer(
        GatedOutput {
            output: output.clone(),
            entered,
            release,
            gated: false,
            fail: false,
        },
        1024,
    )
    .unwrap();
    let sink = recorder.sink();
    sink.submit(event(SessionPhase::Resume)).unwrap();
    waiting.recv_timeout(Duration::from_secs(2)).unwrap();
    let pairs = ms / 20;
    for i in 0..pairs {
        for kind in [StreamKind::Ir1, StreamKind::Ir2] {
            sink.submit_batch(frame(kind, i as u32, pixels)).unwrap();
            sink.submit(sample()).unwrap();
        }
    }
    sink.submit(event(SessionPhase::Pause)).unwrap();
    sink.submit(event(SessionPhase::Stop)).unwrap();
    let (bytes, peak, budget, rate) = sink.queue_stats();
    assert!(bytes >= pairs * 2 * pixels && bytes <= budget);
    assert_eq!(peak, bytes);
    assert_eq!(rate, 0.0);
    assert_eq!(sink.queue_records(), (pairs * 6 + 2, pairs * 6 + 2, 1024));
    resume.send(()).unwrap();
    recorder.finish_at(42).unwrap();
    assert_eq!(sink.queue_records(), (0, pairs * 6 + 2, 1024));
    let (current, high, _, rate) = sink.queue_stats();
    assert_eq!((current, high), (0, peak));
    assert!(rate.is_finite() && rate > 0.0);
    let data = output.0.lock().unwrap();
    let mut reader = RawReader::open(data.as_slice()).unwrap();
    assert!(reader.checksummed());
    assert_eq!(
        reader.next_record().unwrap(),
        Some(event(SessionPhase::Resume))
    );
    for i in 0..pairs {
        for kind in [StreamKind::Ir1, StreamKind::Ir2] {
            for record in frame(kind, i as u32, pixels) {
                assert_eq!(reader.next_record().unwrap(), Some(record));
            }
            assert_eq!(reader.next_record().unwrap(), Some(sample()));
        }
    }
    for phase in [SessionPhase::Pause, SessionPhase::Stop] {
        assert_eq!(reader.next_record().unwrap(), Some(event(phase)));
    }
    let end = reader.next_record().unwrap().unwrap();
    assert_eq!((end.kind, end.timestamp_us), (StreamKind::RecordingEnd, 42));
    assert!(reader.next_record().unwrap().is_none());
}

#[test]
fn stalled_writer_preserves_batches_crc_and_control_order() {
    for ms in [100, 500, 2000] {
        stall(ms, 256);
    }
}

#[test]
#[ignore = "full 50 Hz GREY stereo + 100 Hz IMU; allocates a large in-memory archive"]
fn full_grey_stalls() {
    for ms in [100, 500, 2000] {
        stall(ms, 1920 * 1200);
    }
}
