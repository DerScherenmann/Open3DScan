use super::*;
#[test]
fn never_pair_adjacent_exposures_or_reuse_duplicate() {
    let mut s = Pairs::default();
    assert_eq!(s.push(Eye::Left, 100, 10, 1), None);
    assert_eq!(s.push(Eye::Right, 20105, 11, 2), None);
    assert_eq!(s.push(Eye::Left, 20105, 20015, 3), Some([3, 2]));
    assert_eq!(s.push(Eye::Left, 20105, 20016, 4), None);
    assert_eq!(s.push(Eye::Right, 20105, 20017, 5), None);
    assert_eq!(s.discarded(), 3);
}
#[test]
fn rollover_and_delayed_other_eye() {
    let mut s = Pairs::default();
    s.push(Eye::Right, u32::MAX - 100, 100, 1);
    s.push(Eye::Right, 19904, 20100, 2);
    assert_eq!(s.push(Eye::Left, u32::MAX - 100, 120, 3), Some([3, 1]));
    assert_eq!(s.push(Eye::Left, 19904, 20122, 4), Some([4, 2]));
    assert_eq!(s.discarded(), 0);
}
#[test]
fn bounded_even_without_a_peer_and_reject_stale_equal_pts() {
    let mut s = Pairs::default();
    for i in 0..100 {
        s.push(Eye::Left, i, i64::from(i), i);
    }
    assert_eq!(s.discarded(), 96);
    assert_eq!(s.push(Eye::Right, 99, 50000, 101), None);
    assert_eq!(s.discarded(), 101);
}
