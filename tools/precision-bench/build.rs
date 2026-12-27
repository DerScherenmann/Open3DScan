mod identity {
    include!("src/identity.rs");
}
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/identity.rs");
    if std::env::var_os("CARGO_FEATURE_VOXEL").is_some() {
        for file in [
            "../../crates/scan-slam/src",
            "../../crates/scan-cal/src",
            "../../crates/scan-slam/Cargo.toml",
            "../../crates/scan-cal/Cargo.toml",
            "../../Cargo.toml",
            "Cargo.lock",
        ] {
            println!("cargo:rerun-if-changed={file}");
        }
        let id = identity::fingerprint().unwrap();
        #[cfg(feature = "product")]
        {
            println!("cargo:rerun-if-changed={}", identity::FIT);
            let dir = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
            std::fs::write(dir.join("entry.rs"), "pub mod gauss;").unwrap();
            std::fs::copy(identity::FIT, dir.join("gauss.rs")).unwrap();
        }
        assert_eq!(id, identity::fingerprint().unwrap());
        println!("cargo:rustc-env=PRODUCT_SHA={id}");
    }
}
