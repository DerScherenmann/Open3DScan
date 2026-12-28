use super::*;
use std::os::unix::fs::symlink;

#[test]
fn rule_scope_and_order() {
    assert!(NAME < "73-seat-late.rules");
    let lines: Vec<_> = RULE.lines().filter(|l| !l.is_empty() && !l.starts_with('#')).collect();
    assert_eq!(lines.len(), 3);
    for line in lines {
        assert!(line.contains("\"2bc5\"") && line.contains("\"06a8\"") && line.contains("TAG+=\"uaccess\""));
        assert!(!line.contains("0666") && !line.contains("RUN") && !line.contains("GROUP="));
        assert_eq!(line.contains("power/control"), line.contains("USB_DEVICE") || line.contains("usb_device"));
    }
}

#[test]
fn install_is_idempotent_and_preserves_foreign_files() {
    let dir = std::env::temp_dir().join(format!("ods-setup-test-{}",std::process::id()));
    fs::create_dir(&dir).unwrap();
    let target = dir.join(NAME);
    install(&dir).unwrap();
    install(&dir).unwrap();
    assert_eq!(fs::read_to_string(&target).unwrap(), RULE);
    fs::write(&target, "local override").unwrap();
    assert!(install(&dir).is_err());
    assert_eq!(fs::read_to_string(&target).unwrap(), "local override");
    fs::remove_file(&target).unwrap();
    symlink(dir.join("victim"), &target).unwrap();
    assert!(install(&dir).is_err());
    assert!(!dir.join("victim").exists());
    fs::remove_file(&target).unwrap();
    fs::write(dir.join(LEGACY), "custom").unwrap();
    assert!(install(&dir).is_err());
    assert_eq!(fs::read_to_string(dir.join(LEGACY)).unwrap(), "custom");
    fs::write(dir.join(LEGACY), OLD).unwrap();
    install(&dir).unwrap();
    assert!(!dir.join(LEGACY).exists());
    fs::remove_dir_all(dir).unwrap();
}
