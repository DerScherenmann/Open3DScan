use super::*;

#[test]
fn ir1_burst_fits_without_userspace_refill() {
    // A pump descheduled just before the first full payload must have
    // enough requests for all data transfers AND the separate short EOF.
    let payload = queue::SIZE - 12;
    let full = (super::super::super::MAX_FRAME - 4) / payload;
    let mut available = read_depth(Eye::Left);
    for transfer in 0..=full {
        assert!(available > 0, "IR1 starved at transfer {transfer}");
        available -= 1;
    }
    assert_eq!(read_depth(Eye::Right), 32);
}

#[test]
fn bad_original_kept_with_timing_and_rejection() {
    let batch = records(Eye::Right, 7, 123, u32::MAX, &[9, 8], true);
    assert_eq!(
        batch.iter().map(|r| r.kind).collect::<Vec<_>>(),
        [2, 13, 12]
    );
    assert_eq!(batch[0].payload, [9, 8]);
    assert_eq!(&batch[1].payload[..4], &[2, 2, 0, 0]);
    assert_eq!(&batch[1].payload[28..], &u32::MAX.to_le_bytes());
    assert_eq!(batch[2].payload, [2, 7, 0, 0, 0, 1, 0]);
}
#[test]
fn malformed_startup_and_later_loss_are_separate() {
    let mut c = Counts::default();
    c.fault();
    c.fault();
    c.frame(false);
    c.fault();
    c.frame(true);
    assert_eq!((c.startup, c.faults, c.frames, c.rejected), (2, 1, 2, 1));
    c.fault();
    c.fault();
    assert_eq!(
        (c.first_fault_after, c.last_fault_after),
        (Some(1), Some(2))
    );
    assert_eq!(c.fault_bursts, 2);
}
#[test]
fn precision_decode_keeps_the_low_bits_and_unmodified_preview() {
    use crate::transport::raptor_bulk::precision_requested;
    let mut right = ir2::Decoder::default();
    let mut wire = vec![];
    for _ in 0..1200 {
        for _ in 0..26 {
            wire.extend([42, 0xff]);
        }
        wire.extend([42, 0x80 | 58]);
    }
    let preview = decode(Eye::Left, &wire, 0, &mut right).unwrap();
    for (mode, tag) in [
        ("JOINT", "joint-v1"),
        ("LINES", "lines-v2"),
        ("PROFILE", "profile-v3"),
    ] {
        let geometry = precision_requested(Some(mode));
        assert_eq!(geometry.unwrap().raw_tag(), tag);
        let (gray, low) =
            decode_image(Eye::Left, &wire, 0, &mut right, geometry.is_some()).unwrap();
        assert_eq!(low.expect(mode), vec![42; 480 * 1200]);
        assert_eq!(gray, preview);
    }
    assert_eq!(precision_requested(None).unwrap().raw_tag(), "profile-v3");
    for mode in [Some("LEGACY"), Some("lines"), Some("LINES "), Some("unknown")] {
        assert!(precision_requested(mode).is_none());
    }
    assert!(
        decode_image(Eye::Left, &wire, 0, &mut right, false)
            .unwrap()
            .1
            .is_none()
    );
}

#[test]
fn image_must_match_camera() {
    let mut right = ir2::Decoder::default();
    assert!(decode(Eye::Left, &[255, 216, 255, 217], 0, &mut right).is_err());
    assert!(decode(Eye::Right, &[0; 16], 0, &mut right).is_err());
}

#[test]
#[ignore = "private §19 three-slip capture; set SCAN_IR2_RAW"]
fn three_slips_restore_dark_reference_without_changing_originals() {
    use std::io::{BufReader, Read};
    let mut f =
        BufReader::new(std::fs::File::open(std::env::var_os("SCAN_IR2_RAW").unwrap()).unwrap());
    let mut header = [0; 16];
    f.read_exact(&mut header).unwrap();
    assert_eq!(&header[..8], b"RAPTRAW1");
    let mut checked = 0;
    let mut right = ir2::Decoder::default();
    let mut times = Vec::new();
    loop {
        let mut h = [0; 28];
        f.read_exact(&mut h).unwrap();
        let n = u32::from_le_bytes(h[24..].try_into().unwrap()) as usize;
        assert!(n <= 32 * 1024 * 1024);
        if h[0] == 7 {
            break;
        }
        if h[0] != 2 {
            f.seek_relative(n as i64 + 4).unwrap();
            continue;
        }
        let seq = u32::from_le_bytes(h[12..16].try_into().unwrap());
        let mut raw = vec![0; n];
        f.read_exact(&mut raw).unwrap();
        f.seek_relative(4).unwrap();
        let mut timing = [0; 60];
        f.read_exact(&mut timing).unwrap();
        f.seek_relative(4).unwrap();
        assert_eq!(timing[0], 13);
        assert_eq!(&timing[28..30], &[2, 2]);
        assert_eq!(&timing[32..36], &seq.to_le_bytes());
        let pts = u32::from_le_bytes(timing[56..].try_into().unwrap());
        let start = Instant::now();
        let gray = decode(Eye::Right, &raw, pts, &mut right).unwrap();
        times.push(start.elapsed().as_micros());
        let expected = [1321, 1464, 2538].iter().filter(|&&s| seq >= s).count();
        assert_eq!(right.pending_blocks(), expected, "IR2 #{seq}");
        if seq >= 1322 {
            if let Some(dir) = std::env::var_os("SCAN_IR2_REFERENCE_DIR") {
                let expected =
                    std::fs::read(std::path::Path::new(&dir).join(format!("jr{seq}.jpg"))).unwrap();
                assert!(
                    gray == crate::rle::decode_mjpg_gray(&expected, 1920, 1200).unwrap(),
                    "IR2 #{seq}"
                );
            }
            let mut sample: Vec<_> = gray.iter().copied().step_by(113).collect();
            let mid = sample.len() / 2;
            let median = *sample.select_nth_unstable(mid).1;
            assert!((16..=20).contains(&median), "IR2 #{seq}: median={median}");
            checked += 1;
        }
        assert_eq!(
            records(Eye::Right, seq, 0, pts, &raw, false)[0].payload,
            raw
        );
    }
    assert_eq!((times.len(), checked), (2590, 1270));
    times.sort_unstable();
    eprintln!(
        "IR2 checked={checked} p50={} p95={} us",
        times[times.len() / 2],
        times[times.len() * 95 / 100]
    );
}
