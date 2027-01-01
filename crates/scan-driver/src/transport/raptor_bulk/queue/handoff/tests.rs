use super::*;
#[test]
fn held_frame_cannot_be_overwritten_and_overflow_is_visible() {
    let (mut tx, rx) = channel();
    let mut data = Vec::with_capacity(super::super::super::MAX_FRAME);
    data.extend([1, 2]);
    let ptr = data.as_ptr();
    tx.offer(Ok((&mut data, 42, 99, 0))).unwrap();
    let frame = rx.recv().unwrap().unwrap();
    assert_eq!(frame.bytes().as_ptr(), ptr);
    assert_eq!((frame.pts, frame.receipt_us), (42, 99));
    for i in 1..=SLOTS {
        data.clear();
        data.push(i as u8);
        tx.offer(Ok((&mut data, i as u32, 100, 0))).unwrap();
    }
    assert_eq!(rx.dropped(), 1);
    assert_eq!(frame.bytes(), [1, 2]);
    drop(frame);
    data.clear();
    data.push(33);
    tx.offer(Ok((&mut data, 0, 101, 0))).unwrap();
    drop(tx);
    for i in 1..SLOTS {
        assert_eq!(rx.recv().unwrap().unwrap().bytes(), [i as u8]);
    }
    assert_eq!(rx.recv().unwrap().unwrap().bytes(), [33]);
    assert!(rx.recv().is_err());
    assert_eq!(rx.dropped(), 1);
}
#[test]
fn decoder_exit_with_all_frames_still_held_is_not_overflow() {
    let (mut tx, rx) = channel();
    let mut held = Vec::new();
    let mut data = Vec::new();
    for _ in 0..SLOTS {
        tx.offer(Ok((&mut data, 0, 0, 0))).unwrap();
        held.push(rx.recv().unwrap().unwrap());
    }
    drop(rx);
    assert_eq!(
        tx.offer(Ok((&mut data, 0, 0, 0))).unwrap_err().kind(),
        io::ErrorKind::BrokenPipe
    );
}
#[test]
fn faults_and_disconnect() {
    let (mut tx, rx) = channel();
    tx.offer(Err(Fault::MissingEnd)).unwrap();
    assert!(matches!(rx.recv(), Ok(Err(Fault::MissingEnd))));
    drop(rx);
    assert_eq!(
        tx.offer(Err(Fault::Framing)).unwrap_err().kind(),
        io::ErrorKind::BrokenPipe
    );
}

#[test]
fn overflow_only_resets_at_the_first_frame_after_the_gap() {
    let (mut tx, rx) = channel();
    let mut data = Vec::new();
    for i in 0..=SLOTS {
        tx.offer(Ok((&mut data, i as u32, 0, 0))).unwrap();
    }
    tx.offer(Err(Fault::MissingEnd)).unwrap(); // fault also lost to full queue
    assert_eq!(rx.dropped(), 2);
    for i in 0..SLOTS {
        let frame = rx.recv().unwrap().unwrap();
        assert_eq!(frame.pts, i as u32);
        assert_eq!(frame.drops_before, 0);
    }
    tx.offer(Ok((&mut data, 99, 0, 0))).unwrap();
    let next = rx.recv().unwrap().unwrap();
    assert_eq!(next.drops_before, 2);
}
