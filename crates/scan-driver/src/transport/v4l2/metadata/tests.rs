use super::*;

#[test]
fn opt_in_is_lazy_and_missing_companion_is_not_fatal() {
    let mut camera = V4l2Camera::open_streaming(Path::new("/dev/null")).unwrap();
    assert!(!camera.raptor_metadata);
    camera.enable_raptor_metadata();
    assert!(camera.raptor_metadata);
    assert!(Companion::start(&camera.file).is_none());
}

#[test]
fn bounded_drain_does_not_wait_or_accept_flagged_metadata() {
    let mut pending = Pending::default();
    let mut calls = 0;
    assert_eq!(
        pending
            .drain(10, 0, || {
                calls += 1;
                Ok((10, buffer_pts(0x40, &record(0x84, 99))))
            })
            .unwrap(),
        None
    );
    assert_eq!(calls, BUFFERS);
    let mut batch = [(11, Some(123)), (10, Some(345))].into_iter();
    assert_eq!(
        pending
            .drain(10, 0, || batch
                .next()
                .ok_or(io::ErrorKind::WouldBlock.into()))
            .unwrap(),
        Some(345)
    );
    assert_eq!(
        pending
            .drain(11, 0, || Err(io::ErrorKind::Interrupted.into()))
            .unwrap(),
        Some(123)
    );
    assert!(
        pending
            .drain(12, 0, || Err(io::ErrorKind::BrokenPipe.into()))
            .is_err()
    );
}

#[test]
fn only_unique_index_one_sibling_of_index_zero() {
    let root = std::env::temp_dir().join(format!("ods-uvch-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let node = |name: &str, index: &str| {
        let path = root.join(name);
        fs::create_dir_all(&path).unwrap();
        fs::write(path.join("index"), index).unwrap();
        path
    };
    let video = node("first/video4", "0\n");
    node("other/video5", "1");
    node("first/video6", "2");
    assert!(sibling(&video).is_none());
    let meta = node("first/video17", "1\n");
    assert_eq!(sibling(&video), Some(meta.clone()));
    assert!(sibling(&meta).is_none());
    node("first/video18", "1");
    assert!(sibling(&video).is_none());
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn exact_once_even_across_wrap_without_late_or_far_matches() {
    let mut join = Pending::default();
    join.insert(u32::MAX, 0, Some(12));
    join.insert(u32::MAX, u32::MAX - 1, Some(99));
    join.insert(u32::MAX, 100, Some(33));
    assert_eq!(join.take(u32::MAX, 0), None);
    assert_eq!(join.take(0, 0), Some(12));
    assert_eq!(join.take(0, 0), None);
    assert_eq!(join.take(100, 0), None);
    assert_eq!(join.take(u32::MAX - 1, 0), None);
}

#[test]
fn reject_duplicate_conflicts_and_video_errors() {
    let mut join = Pending::default();
    for second in [None, Some(99)] {
        join.insert(3, 3, Some(7));
        join.insert(3, 3, second);
        assert_eq!(join.take(3, 0), None);
    }
    join.insert(4, 4, Some(0));
    assert_eq!(join.take(4, 0x40), None);
    assert_eq!(join.take(4, 0), None);
}

#[test]
fn rejects_whole_buffer_on_bad_or_conflicting_record() {
    let good = record(0x84, 7);
    for bad in [
        record(0xc4, 7),
        record(0x80, 7),
        record(0x85, 7),
        record(0x84, 8),
        vec![0; 11],
    ] {
        assert_eq!(parse_pts(&[good.clone(), bad].concat()), None);
    }
    let mut long = record(0x8c, 7);
    for end in 0..long.len() {
        assert_eq!(parse_pts(&long[..end]), None);
    }
    long[11] = 0x84;
    assert_eq!(parse_pts(&long), None);
    let mut short = good;
    short[11] = 0x8c;
    assert_eq!(parse_pts(&short), None);
}

fn record(flags: u8, pts: u32) -> Vec<u8> {
    let mut bytes = vec![0xff; 10]; // host ns and USB SOF must not become PTS
    bytes.extend([6, flags]);
    bytes.extend(pts.to_le_bytes());
    if flags & 8 != 0 {
        bytes[10] = 12;
        bytes.extend([1, 2, 3, 4, 5, 6]);
    }
    bytes
}

#[test]
fn packed_uvch_reads_only_device_pts() {
    for pts in [0, 0x12345678, u32::MAX] {
        let short = record(0x84, pts);
        let long = record(0x8e, pts);
        assert_eq!(parse_pts(&short), Some(pts));
        assert_eq!(parse_pts(&long), Some(pts));
        assert_eq!(parse_pts(&[short, long].concat()), Some(pts));
    }
}
