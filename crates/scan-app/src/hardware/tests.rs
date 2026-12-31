use super::*;
use super::{probe::*, installer::*};
use std::path::{Path, PathBuf};

#[test]
fn root_is_rejected_even_with_different_real_uid() {
    assert!(!normal_user(0,1000));
    assert!(!normal_user(1000,0));
    assert!(normal_user(1000,1000));
}

#[test]
fn power_policy_and_actual_state_are_distinct() {
    assert!(!power_ok("auto", "active"));
    assert!(!power_ok("on", "suspended"));
    assert!(!power_ok("?", "?"));
    assert!(power_ok("on", "active"));
}

#[test]
fn checks_are_device_specific_and_missing_nodes_are_not_success() {
    let mut device = scan_driver::usb::UsbDeviceInfo {
        vid: 0x2bc5, pid: 0x06a8, bus_num: 0, dev_num: 0,
        sysfs_dir: PathBuf::new(), speed_mbps: String::new(), manufacturer: String::new(),
        product: String::new(), serial: None, video_nodes: vec![], hid_nodes: vec![],
    };
    let report = inspect(&device).unwrap();
    assert!(!report.ready());
    assert_eq!(report.nodes.len(), 5);
    assert!(report.nodes.iter().all(|n| n.status == Access::Missing));
    device.pid += 1;
    assert!(inspect(&device).is_none());
    assert_eq!(access(Path::new("/dev/null"), true), Access::Ok);
    assert_eq!(access(Path::new("/dev/open3dscan-absent"), false), Access::Missing);
}

#[test]
fn denied_is_distinct_from_absent() {
    use std::{fs, os::unix::fs::PermissionsExt};
    let dir = std::env::temp_dir().join(format!("ods-permissions-{}",std::process::id()));
    fs::create_dir(&dir).unwrap();
    fs::set_permissions(&dir,fs::Permissions::from_mode(0o000)).unwrap();
    let status = access(&dir.join("video1"),true);
    fs::set_permissions(&dir,fs::Permissions::from_mode(0o700)).unwrap();
    fs::remove_dir(dir).unwrap();
    if unsafe {libc::geteuid()} != 0 {assert_eq!(status, Access::Denied);}
}

#[test]
fn bazzite_requires_reboot_only_for_pending_helper_not_rollback() {
    let packages = br#"["open3dscan-setup-0.1.0-1.x86_64"]"#;
    assert_eq!(deployment_action(Some(77), packages), Action::RebootRequired);
    assert_eq!(deployment_action(Some(0), packages), Action::Atomic);
    assert_eq!(deployment_action(Some(77), br#"["open3dscan-setup-extra-1.0-1.x86_64"]"#), Action::Atomic);
    assert_eq!(deployment_action(Some(77), b"[]"), Action::Atomic);
    assert_eq!(deployment_action(Some(77), b"bad output"), Action::StatusUnknown);
    assert_eq!(deployment_action(Some(1), b""), Action::StatusUnknown);
}

#[test]
fn polkit_cancellation_is_not_success() {
    assert_eq!(result_code(Some(126)), Outcome::Cancelled);
    assert_eq!(result_code(Some(127)), Outcome::Denied);
    assert_eq!(result_code(None), Outcome::Failed);
    assert_eq!(result_code(Some(4)), Outcome::Conflict);
    assert_eq!(result_code(Some(5)), Outcome::ReloadFailed);
    assert_eq!(result_code(Some(0)), Outcome::Recheck);
}
