pub(super) fn rates(fast: u64, slow: u64, adaptive: u64, de: bool) -> (String, String) {
    let fps = |ms: u64| {
        let n = format!("{:.2}", 1000.0 / ms as f64);
        if de { n.replace('.', ",") } else { n }
    };
    (
        format!("{}–{} FPS", fps(slow), fps(fast)),
        format!("{} FPS", fps(adaptive)),
    )
}
#[test]
fn fps_in_ascending_order_and_localized() {
    assert_eq!(
        rates(180, 750, 1500, true),
        ("1,33–5,56 FPS".into(), "0,67 FPS".into())
    );
    assert_eq!(
        rates(120, 500, 1000, false),
        ("2.00–8.33 FPS".into(), "1.00 FPS".into())
    );
}
