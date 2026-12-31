use sha2::{Digest, Sha256};
use std::{fs, path::Path};
#[cfg(feature = "product")]
pub const FIT: &str = "../../crates/scan-geom/src/gauss_fit.rs";
fn collect(path: &Path, files: &mut Vec<std::path::PathBuf>) -> std::io::Result<()> {
    if path.is_dir() {
        for item in fs::read_dir(path)? {
            collect(&item?.path(), files)?
        }
    } else {
        files.push(path.to_owned())
    }
    Ok(())
}
pub fn fingerprint() -> std::io::Result<String> {
    let mut files = vec![];
    for path in [
        "../../Cargo.toml",
        "../../crates/scan-slam/Cargo.toml",
        "../../crates/scan-slam/src",
        "../../crates/scan-cal/Cargo.toml",
        "../../crates/scan-cal/src",
        "Cargo.lock",
    ] {
        collect(Path::new(path), &mut files)?
    }
    #[cfg(feature = "product")]
    collect(Path::new(FIT), &mut files)?;
    files.sort();
    let mut h = Sha256::new();
    for path in files {
        h.update(path.as_os_str().as_encoded_bytes());
        h.update(Sha256::digest(fs::read(path)?));
    }
    Ok(format!("{:x}", h.finalize()))
}
