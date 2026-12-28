// Timestamps outside the displayed calendar range fall back to the full storage ID.
pub(crate) fn label(id: &str, unix: u64) -> String {
    if unix > 253_402_300_799 {
        return id.into();
    }
    let mut days = unix / 86400;
    let mut y = 1970u64;
    let mut m = 1;
    loop {
        let leap = y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400));
        let len = 365 + u64::from(leap);
        if days >= len {
            days -= len;
            y += 1;
            continue;
        }
        for n in [
            31,
            28 + u64::from(leap),
            31,
            30,
            31,
            30,
            31,
            31,
            30,
            31,
            30,
            31,
        ] {
            if days < n {
                break;
            }
            days -= n;
            m += 1;
        }
        break;
    }
    let suffix = id.get(id.len().saturating_sub(6)..).unwrap_or(id);
    format!(
        "{y:04}-{m:02}-{:02} {:02}:{:02} UTC · {suffix}",
        days + 1,
        unix / 3600 % 24,
        unix / 60 % 60
    )
}
#[test]
fn labels_include_date_and_unique_suffix() {
    assert_eq!(
        label("0123456789abcdef", 1734650000),
        "2024-12-19 23:13 UTC · abcdef"
    );
    assert_eq!(
        label("0123456789abcd00", 1709210040),
        "2024-02-29 12:34 UTC · abcd00"
    );
    assert_eq!(label("id", u64::MAX), "id");
}
