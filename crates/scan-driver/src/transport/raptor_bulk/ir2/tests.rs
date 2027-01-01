use super::*;
mod relock;

// Synthetic baseline tables: DC categories 0..11 have length 4; all 162 AC
// symbols have length 8 with EOB first. A flat block costs 12 zero bits.
fn frame(n: usize, lead: bool) -> Vec<u8> {
    let mut h = vec![0; HEADER];
    h[..6].copy_from_slice(&[255, 216, 255, 224, 0, 16]);
    h[20..25].copy_from_slice(&[255, 219, 0, 67, 0]);
    h[25..89].fill(3);
    h[89..102].copy_from_slice(&[255, 192, 0, 11, 8, 4, 176, 7, 128, 1, 1, 17, 0]);
    h[102..107].copy_from_slice(&[255, 196, 0, 31, 0]);
    h[110] = 12;
    for (i, s) in h[123..135].iter_mut().enumerate() {
        *s = i as u8;
    }
    h[135..140].copy_from_slice(&[255, 196, 0, 181, 16]);
    h[147] = 162;
    h[157] = 240;
    for (i, s) in h[158..318].iter_mut().enumerate() {
        *s = ((i / 10) * 16 + i % 10 + 1) as u8;
    }
    h[318..].copy_from_slice(&[255, 218, 0, 8, 1, 1, 0, 0, 63, 0]);
    let bits = n * 12 + usize::from(lead);
    h.resize(HEADER + bits.div_ceil(8), 0);
    if lead {
        h[HEADER] = 0x18;
    } // DC category 1 and amplitude +1.
    *h.last_mut().unwrap() |= (1 << ((8 - bits % 8) % 8)) - 1;
    h.extend_from_slice(&[255, 255, 217, 0, 0]);
    h
}

#[test]
fn fresh_trial_uses_only_validated_tail_blocks() {
    let raw = frame(BLOCKS, false);
    let mut trial = Decoder::trial_from_tail(&raw, 100, 63).unwrap();
    assert_eq!(trial.pending_blocks(), 63);
    assert_eq!(trial.decode(&raw, 20105).unwrap(), vec![128; 1920 * 1200]);
    assert_eq!(trial.pending_blocks(), 63);
    trial.decode(&raw, 80000).unwrap();
    assert_eq!(trial.pending_blocks(), 0);
    assert!(Decoder::trial_from_tail(&raw, 100, ROW).is_err());
    assert!(Decoder::trial_from_tail(&raw[..400], 100, 63).is_err());
    assert!(Decoder::trial_from_tail(&frame(BLOCKS + 2, false), 100, 63).is_err());
}

#[test]
fn v4l2_non_byte_aligned_carry_restores_exact_pixels() {
    // Synthetic DC category 7, amplitude +64, EOB: 19 bits, then five pad bits.
    let mut first = frame(BLOCKS, false);
    first.truncate(first.len() - 5);
    first.extend_from_slice(&[0x78, 0, 0x1f, 255, 217]);
    // -64 cancels the carried DC after exactly one block. The last flat
    // block belongs to the next image. Total entropy = BLOCKS * 12 + 7 bits.
    let mut second = frame(BLOCKS, false);
    second[HEADER] = 0x77;
    second[HEADER + 1] = 0xe0;
    second.insert(second.len() - 5, 1);

    let mut decoder = crate::transport::raptor_ir2::V4lDecoder::default();
    decoder.decode(&first, 9, 100000, None).unwrap();
    let independent = crate::rle::decode_mjpg_gray(&second, 1920, 1200).unwrap();
    assert_eq!(independent[0], 104);
    let pixels = decoder.decode(&second, 10, 120005, Some(900)).unwrap();
    assert_eq!(decoder.pending_blocks(), 1);
    // Quantizer 3: +64 * 3 / 8 = 24 gray levels above neutral.
    assert_eq!(pixels.len(), 1920 * 1200);
    for (i, &v) in pixels.iter().enumerate() {
        let bright = i / 1920 < 8 && i % 1920 < 8;
        assert_eq!(v, if bright { 152 } else { 128 }, "pixel {i}");
    }
}

#[test]
fn v4l2_carry_requires_adjacent_frames_and_consistent_clocks() {
    let mut decoder = crate::transport::raptor_ir2::V4lDecoder::default();
    let excess = frame(BLOCKS + 1, false);
    let regular = frame(BLOCKS, false);
    for (seq, time, pts, carry) in [
        (0, 120000, Some(19999), 1), // both sequence and PTS wrap
        (0, 120000, None, 1),
        (1, 120000, Some(19999), 0),
        (0, 140000, None, 0),
        (0, 120000, Some(40000), 0),
        (0, 100000, None, 0),
    ] {
        decoder.reset();
        decoder
            .decode(&excess, u32::MAX, 100000, Some(u32::MAX))
            .unwrap();
        decoder.decode(&regular, seq, time, pts).unwrap();
        assert_eq!(decoder.pending_blocks(), carry);
    }
    decoder.decode(&excess, 1, 120000, None).unwrap();
    assert!(decoder.decode(&[0; 120], 2, 140000, None).is_err());
    assert_eq!(decoder.pending_blocks(), 0);
}

#[test]
fn v4l2_double_surplus_after_single_is_bounded() {
    let mut d = crate::transport::raptor_ir2::V4lDecoder::default();
    d.decode(&frame(BLOCKS + 1, false), 1, 20000, None).unwrap();
    d.decode(&frame(BLOCKS + 2, false), 2, 40000, None).unwrap();
    assert_eq!(d.pending_blocks(), 3);
    d.decode(&frame(BLOCKS, false), 3, 60000, None).unwrap();
    assert_eq!(d.pending_blocks(), 3);
    assert!(d.decode(&frame(BLOCKS + 3, false), 4, 80000, None).is_err());
    assert_eq!(d.pending_blocks(), 0);
}

#[test]
fn cumulative_surplus_beyond_three_and_clock_wrap() {
    let mut d = Decoder::default();
    let mut pts = u32::MAX - 10000;
    let excess = frame(BLOCKS + 1, true);
    for k in 1..=12 {
        assert_eq!(d.prepare(&excess, pts), Ok(true));
        assert_eq!(d.pending_blocks(), k);
        assert_eq!(d.prefix.bits, k * 12);
        assert_eq!(
            d.jpeg[HEADER + (k - 1) * 12 / 8],
            0x18 >> ((k - 1) * 12 % 8)
        );
        pts = pts.wrapping_add(20005);
    }
    assert_eq!(d.prepare(&frame(BLOCKS, false), pts), Ok(true));
    assert_eq!(d.pending_blocks(), 12);
}

#[test]
fn stale_bits_never_cross_gaps_restarts_or_format_changes() {
    let mut d = Decoder::default();
    for delta in [0u32, 1, 40010, u32::MAX] {
        d.prepare(&frame(BLOCKS + 1, false), 100000).unwrap();
        assert!(
            !d.prepare(&frame(BLOCKS, true), 100000u32.wrapping_add(delta))
                .unwrap()
        );
        assert_eq!(d.pending_blocks(), 0);
    }
    d.prepare(&frame(BLOCKS + 1, false), 100).unwrap();
    let mut changed = frame(BLOCKS, true);
    changed[25] = 4;
    assert!(!d.prepare(&changed, 20105).unwrap());
    d.prepare(&frame(BLOCKS + 1, false), 40110).unwrap();
    d.reset();
    assert!(!d.prepare(&frame(BLOCKS, true), 60115).unwrap());
}

#[test]
fn damaged_entropy_invalidates_pending_prefix() {
    let mut d = Decoder::default();
    let mut bad = frame(BLOCKS, false);
    bad[HEADER] = 255;
    bad[HEADER + 1] = 208;
    let mut corrupt_padding = frame(BLOCKS, false);
    *corrupt_padding.last_mut().unwrap() = 1;
    for data in [
        bad,
        corrupt_padding,
        frame(BLOCKS - 1, false),
        frame(BLOCKS + 2, true),
        vec![0; 12],
    ] {
        d.prepare(&frame(BLOCKS + 1, true), 0).unwrap();
        assert!(d.decode(&data, 20005).is_err());
        assert_eq!(d.pending_blocks(), 0);
    }
}

#[test]
fn bit_join_roundtrips_all_alignments_with_ff_stuffing() {
    let src = [0x3f, 0xff, 0xff, 0xaa, 0xca, 0x33, 0xff, 0xff, 0xff];
    for start in 0..8 {
        for split in 1..=16 {
            for len in 16..=31 {
                let mut p = Prefix::default();
                p.save(&src, start, start + split, 1);
                let mut out = Vec::new();
                p.join(&[], &src, len, &mut out);
                let mut actual = vec![];
                let n = unstuff(&out, &mut actual).unwrap();
                assert_eq!(n, (split + len).next_multiple_of(8));
                for i in 0..n {
                    let j = if i < split { start + i } else { i - split };
                    let expected = i >= split + len || src[j / 8] & (128 >> (j % 8)) != 0;
                    assert_eq!(actual[i / 8] & (128 >> (i % 8)) != 0, expected);
                }
            }
        }
    }
}
