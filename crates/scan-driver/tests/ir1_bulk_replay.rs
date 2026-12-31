//! Offline regression for the drop-free trace in orbbec-rle-frame.md §8.
use scan_driver::transport::{raptor_bulk::Ir1Assembler, rle::extract_gray8_from_rle};
use std::io::{BufReader, Read};
fn input(name: &str) -> impl Read {
    BufReader::new(std::fs::File::open(std::env::var_os(name).expect(name)).unwrap())
}
fn word(b: &[u8]) -> usize {
    u32::from_le_bytes(b[..4].try_into().unwrap()) as usize
}
#[test]
#[ignore = "requires private §8 IR1_PCAP and IR1_RAW files"]
fn recover_after_double_eof_without_mixing_frames() {
    let mut usb = input("IR1_PCAP");
    let mut raw = input("IR1_RAW");
    let mut header = [0; 24];
    usb.read_exact(&mut header).unwrap();
    assert_eq!(word(&header), 0xa1b2c3d4);
    assert_eq!(word(&header[20..]), 220);
    raw.read_exact(&mut header[..16]).unwrap();
    assert_eq!(&header[..8], b"RAPTRAW1");
    let mut a = Ir1Assembler::default();
    let mut packet = [0; 64 + 12288];
    let mut wire = Vec::new();
    // The first short EOF ends sequence 1, before the RAW recorder attaches.
    let mut seq = 0;
    let mut identical = 0;
    let mut rejected = Vec::new();
    let mut faults = Vec::new();
    for index in 0..177935 {
        usb.read_exact(&mut header[..16]).unwrap();
        let n = word(&header[8..]);
        assert_eq!(n, word(&header[12..]));
        let p = &mut packet[..n];
        usb.read_exact(p).unwrap();
        assert_eq!(&p[8..14], &[67, 3, 129, 2, 2, 0]);
        assert_eq!(word(&p[32..]), n - 64);
        assert_eq!(word(&p[36..]), n - 64);
        if word(&p[28..]) != 0 {
            assert!(index > 177887);
            a.reset();
            continue;
        }
        let frame = match a.push(&p[64..]) {
            Ok(v) => v,
            Err(_) => {
                faults.push(index);
                None
            }
        };
        if n != 80 {
            assert!(frame.is_none());
            continue;
        }
        seq += 1;
        if !(8..=1161).contains(&seq) {
            continue;
        }
        loop {
            let mut h = [0; 28];
            raw.read_exact(&mut h).unwrap();
            let size = word(&h[24..]);
            assert!(size <= 32 * 1024 * 1024);
            wire.resize(size + 4, 0);
            raw.read_exact(&mut wire).unwrap();
            wire.truncate(size);
            if h[0] == 1 {
                assert_eq!(word(&h[12..]), seq);
                break;
            }
        }
        if seq == 1145 {
            assert!(frame.is_none());
            continue;
        }
        let image = frame.expect("missing IR1 frame");
        assert!(image == wire, "different frame {seq}");
        identical += 1;
        if extract_gray8_from_rle(image, 1920, 1200).is_err() {
            rejected.push(seq);
        }
    }
    assert_eq!(faults, [0, 175207]);
    assert_eq!(identical, 1153);
    assert_eq!(
        rejected,
        [
            261, 305, 383, 407, 431, 635, 891, 994, 1044, 1045, 1046, 1047, 1048, 1049, 1107, 1148
        ]
    );
}