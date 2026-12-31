//! Literal historical layouts, independent of the current project writer.
use super::RaptorProject;
fn hex(s: &str) -> Vec<u8> {
    s.split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect()
}
#[test]
fn literal_legacy_v1_through_v4_preserve_unknown_details() {
    let headers = [
        "52 41 50 54 50 52 4a 31 01 00 00 00 01 00 00 00",
        "52 41 50 54 50 52 4a 31 02 00 00 00 01 00 00 00 01 00 00 00 00 00 00 00",
        "52 41 50 54 50 52 4a 31 03 00 00 00 01 00 00 00 01 00 00 00 00 00 00 00",
        "52 41 50 54 50 52 4a 31 04 00 00 00 01 00 00 00 01 00 00 00 00 00 00 00",
    ];
    // One cloud: id=1, name="a", visible, unlocked; zero transform, empty arrays.
    let node = hex("01 00 00 00 00 00 00 00 01 00 00 00 61 01 01 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00");
    let v2 = hex("00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00");
    let v3 = hex("00 00 00 00 00 00 00 00 00 00 00 00 00");
    // One v4 history row: id=1, timestamp=0, algorithm="a", calibration="",
    // no Raw, eight zero goals, zero counts and metrics. No detail flag in v4.
    let v4 = hex("01 00 00 00
 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 01 00 00 00 61 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00");
    for (i, h) in headers.iter().enumerate() {
        let mut b = hex(h);
        b.extend_from_slice(&node);
        if i >= 1 {
            b.extend_from_slice(&v2)
        }
        if i >= 2 {
            b.extend_from_slice(&v3)
        }
        if i >= 3 {
            b.extend_from_slice(&v4)
        }
        let p = RaptorProject::load(b.as_slice()).unwrap();
        assert_eq!(p.nodes.len(), 1);
        assert_eq!(p.nodes[0].name, "a");
        assert!(p.nodes[0].reconstruction.is_empty());
        if i == 3 {
            assert_eq!(p.nodes[0].iterations.len(), 1);
            assert!(p.nodes[0].iterations[0].detail.is_none());
        } else {
            assert!(p.nodes[0].iterations.is_empty())
        }
        let mut saved = Vec::new();
        p.save(&mut saved).unwrap();
        let restored = RaptorProject::load(saved.as_slice()).unwrap();
        assert_eq!(p, restored);
    }
}
