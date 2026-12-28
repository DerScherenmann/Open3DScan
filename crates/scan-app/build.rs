mod build_version;

// Portable distributions can bundle both native helper packages. Never load
// a sibling executable or a user-supplied rules file at runtime.
fn main() {
    build_version::emit();
    println!("cargo:rerun-if-env-changed=OPEN3DSCAN_SETUP_PACKAGES");
    println!("cargo:rustc-check-cfg=cfg(bundled_setup)");
    if let Some(dir) = std::env::var_os("OPEN3DSCAN_SETUP_PACKAGES") {
        let dir = std::path::PathBuf::from(dir).canonicalize().unwrap();
        for file in ["setup.rpm", "setup.deb"] {
            let path = dir.join(file);
            assert!(path.is_file(), "missing {}", path.display());
            println!("cargo:rerun-if-changed={}", path.display());
        }
        println!("cargo:rustc-env=ODS_PACKAGE_DIR={}", dir.display());
        println!("cargo:rustc-cfg=bundled_setup");
    }
}
