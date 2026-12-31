use super::*;

fn packet(id: u8, pts: u8, end: bool) -> Vec<u8> {
    let mut p = vec![0; if end { 16 } else { 12288 }];
    p[0] = 12;
    p[1] = 0x8c | id | if end { 2 } else { 0 };
    p[2] = pts;
    if !end {
        p[12] = pts;
    }
    p
}

fn ready() -> Ir1Assembler {
    let mut a = Ir1Assembler::default();
    assert!(a.push(&packet(1, 0, true)).unwrap().is_none());
    a
}

#[test]
fn full_size_eof_never_publishes_or_splices_the_remainder() {
    let mut a = ready();
    a.push(&packet(0, 1, false)).unwrap();
    let mut early = packet(0, 1, false);
    early[1] |= 2;
    assert_eq!(a.push(&early), Err(Fault::Framing));
    assert!(a.push(&packet(0, 1, false)).unwrap().is_none());
    assert!(a.push(&packet(0, 1, true)).unwrap().is_none());
    a.push(&packet(1, 2, false)).unwrap();
    let frame = a.push(&packet(1, 2, true)).unwrap().unwrap();
    assert_eq!(frame.len(), 12276 + 4);
    assert_eq!(frame[0], 2);
}

#[test]
fn missed_end_preserves_the_next_distinct_frame() {
    let mut a = ready();
    a.push(&packet(0, 1, false)).unwrap();
    assert_eq!(a.push(&packet(1, 2, false)), Err(Fault::MissingEnd));
    let frame = a.push(&packet(1, 2, true)).unwrap().unwrap();
    assert_eq!(frame.len(), 12280);
    assert_eq!(frame[0], 2);
}

#[test]
fn invalid_transfer_discards_until_a_trusted_boundary() {
    for corrupt in [vec![], vec![0; 12], packet(0, 2, false), {
        let mut p = packet(0, 1, false);
        p[1] |= 64;
        p
    }] {
        let mut a = ready();
        a.push(&packet(0, 1, false)).unwrap();
        assert!(a.push(&corrupt).is_err());
        assert_eq!(a.push(&packet(0, 1, true)), Ok(None));
    }
}
