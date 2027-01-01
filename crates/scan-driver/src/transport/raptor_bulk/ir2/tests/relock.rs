use super::*;

// A real baseline JPEG using the synthetic tables in frame(). Encode each DC
// difference independently of the decoder, with a bright patch in the first row.
fn image(phase: usize, extra: usize, level: i32) -> Vec<u8> {
    let mut out = frame(BLOCKS, false);
    out.truncate(HEADER);
    let mut byte = 0u8;
    let mut used = 0;
    let mut put = |value: u32, bits: u32| {
        for shift in (0..bits).rev() {
            byte = (byte << 1) | ((value >> shift) & 1) as u8;
            used += 1;
            if used == 8 {
                out.push(byte);
                if byte == 255 {
                    out.push(0);
                }
                used = 0;
            }
        }
    };
    for i in phase..BLOCKS + phase + extra {
        let diff: i32 = match i % BLOCKS {
            0 => level,
            32 => 96,
            33 => -96,
            _ => 0,
        };
        let n = 32 - diff.unsigned_abs().leading_zeros();
        put(n, 4);
        put((diff - i32::from(diff < 0)) as u32, n);
        put(0, 8);
    }
    put(127, 7);
    out.extend_from_slice(&[255, 217]);
    out
}

#[test]
fn relock_after_two_rejects_uses_fresh_tail_not_old_bytes() {
    let mut d = Decoder::default();
    for i in 0..77 {
        d.prepare(&image(i, 1, -160), i as u32 * 20000).unwrap();
    }
    assert_eq!(d.pending_blocks(), 77);
    for i in 77..79 {
        assert!(d.decode(&[], i * 20000).is_err());
        assert_eq!(d.pending_blocks(), 0);
    }
    let current = image(77, 0, -164);
    assert!(
        d.decode(&current, 79 * 20000).is_err(),
        "missing first 77 blocks"
    );
    let actual = d.decode(&current, 80 * 20000).unwrap();
    let expected = crate::rle::decode_mjpg_gray(&image(0, 0, -164), 1920, 1200).unwrap();
    assert_eq!(d.pending_blocks(), 77);
    assert_eq!(
        actual.iter().zip(&expected).filter(|(a, b)| a != b).count(),
        0
    );
    assert_ne!(actual[32 * 8], actual[0]);
}

#[test]
fn v4l2_gap_and_lost_confirmation_require_adjacent_frames() {
    let mut d = crate::transport::raptor_ir2::V4lDecoder::default();
    d.decode(&image(0, 1, 160), 1, 20000, None).unwrap();
    // Unknown second surplus during loss, plus another in the seeding frame.
    assert!(d.decode(&image(2, 1, 162), 3, 60000, None).is_err());
    assert!(d.decode(&image(3, 0, 162), 5, 100000, None).is_err());
    let pixels = d.decode(&image(3, 0, 162), 6, 120000, None).unwrap();
    assert_eq!(d.pending_blocks(), 3);
    assert!(pixels == crate::rle::decode_mjpg_gray(&image(0, 0, 162), 1920, 1200).unwrap());
}

#[test]
fn false_edges_and_new_sessions_do_not_reuse_the_prefix() {
    let mut d = Decoder::default();
    d.decode(&image(0, 1, -160), 0).unwrap();
    d.discontinuity();
    // Out-of-window edge, then a scene without a recognizable boundary.
    assert!(d.decode(&image(12, 0, -160), 20000).is_err());
    assert!(d.decode(&image(1, 0, 0), 40000).is_err());
    assert_eq!(d.pending_blocks(), 0);
    let aligned = image(0, 0, -160);
    assert!(d.decode(&aligned, 60000).is_err());
    assert!(d.decode(&aligned, 80000).is_ok());
    assert_eq!(d.pending_blocks(), 0);
    d.decode(&image(0, 1, -160), 100000).unwrap();
    d.discontinuity();
    d.reset();
    assert!(d.decode(&aligned, 1).is_ok());
}

#[test]
fn next_surplus_during_confirmation_is_not_lost() {
    let mut d = Decoder::default();
    d.decode(&image(0, 1, -160), 0).unwrap();
    d.discontinuity();
    assert!(d.decode(&image(1, 0, -160), 40000).is_err());
    let next = d.decode(&image(1, 1, -160), 60000).unwrap();
    assert_eq!(d.pending_blocks(), 2);
    assert!(next == crate::rle::decode_mjpg_gray(&image(0, 0, -160), 1920, 1200).unwrap());
}

#[test]
fn confirmation_follows_two_unseen_and_one_observed_surplus() {
    let mut d = Decoder::default();
    d.decode(&image(0, 1, -160), 0).unwrap();
    d.discontinuity();
    assert!(d.decode(&image(3, 1, -160), 60000).is_err());
    assert!(d.decode(&image(4, 0, -160), 80000).is_ok());
    assert_eq!(d.pending_blocks(), 4);
}

#[test]
fn repeated_faults_follow_measured_bulk_schedule() {
    // Synthetic content, only the event sequence comes from the USB test.
    let mut d = Decoder::default();
    for i in 0..76 {
        d.prepare(&image(i, 1, -295), (2685 + i as u32) * 20000)
            .unwrap();
    }
    let expected = crate::rle::decode_mjpg_gray(&image(0, 0, -295), 1920, 1200).unwrap();
    let mut phase = 76;
    for seq in 2761..=2815 {
        let tick = seq * 20000;
        if matches!(seq, 2763 | 2764 | 2792 | 2793 | 2810) {
            assert!(d.decode(&[255, 216], tick).is_err());
            continue;
        }
        let extra = usize::from(matches!(seq, 2761 | 2811));
        let result = d.decode(&image(phase, extra, -295), tick);
        phase += extra;
        if matches!(seq, 2765 | 2794 | 2811) {
            assert_eq!(result.unwrap_err(), super::super::relock::HOLD);
        } else {
            assert!(result.unwrap() == expected, "seq={seq}");
        }
        assert_eq!(d.pending_blocks(), phase);
    }
    assert_eq!(phase, 78);
}

#[test]
fn live_gap_three_blocks_and_row_crossing() {
    let mut d = Decoder::default();
    for i in 0..87 {
        d.prepare(&image(i, 1, -295), i as u32 * 20000).unwrap();
    }
    let expected = crate::rle::decode_mjpg_gray(&image(0, 0, -295), 1920, 1200).unwrap();
    for i in [90, 240, 481] {
        if i == 90 {
            assert!(d.decode(&image(i, 0, -295), 90 * 20000).is_err());
        } else {
            for phase in d.pending_blocks()..i {
                let t = d.previous.unwrap() + 20000;
                d.prepare(&image(phase, 1, -295), t).unwrap();
            }
            d.discontinuity();
            assert!(d.decode(&image(i, 0, -295), i as u32 * 20000).is_err());
        }
        assert_eq!(d.pending_blocks(), i);
        assert!(
            d.decode(&image(i, 0, -295), (i as u32 + 1) * 20000)
                .unwrap()
                == expected
        );
    }
}

#[test]
fn ambiguous_tail_does_not_seed_a_join() {
    // -96 occurs at both image start and block 33 of the new row.
    let mut d = Decoder::default();
    for i in 0..40 {
        d.prepare(&image(i, 1, -96), i as u32 * 20000).unwrap();
    }
    d.discontinuity();
    for seq in 41..44 {
        assert_eq!(
            d.decode(&image(40, 0, -96), seq * 20000).unwrap_err(),
            "ambiguous IR2 restart"
        );
        assert_eq!(d.pending_blocks(), 0);
    }
}
