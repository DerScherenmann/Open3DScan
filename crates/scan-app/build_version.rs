//! Identify the compiled sources, including changes not committed to Git.
use sha2::{Digest, Sha256};
use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

fn git(root: &Path, args: &[&str]) -> Option<String> {
    let output = Command::new("git")
        .current_dir(root)
        .args(args)
        .output()
        .ok()?;
    let value = String::from_utf8(output.stdout).ok()?.trim().to_owned();
    (output.status.success() && !value.is_empty()).then_some(value)
}

fn hash_tree(hash: &mut Sha256, path: &Path) {
    if path.is_dir() {
        let mut files: Vec<_> = fs::read_dir(path)
            .unwrap()
            .map(|e| e.unwrap().path())
            .collect();
        files.sort();
        for file in files {
            if !file.is_symlink()
                && !matches!(file.file_name().unwrap().to_str(), Some("target" | ".git"))
            {
                hash_tree(hash, &file);
            }
        }
    } else if matches!(
        path.extension().and_then(|s| s.to_str()),
        Some(
            "rs" | "toml"
                | "py"
                | "lock"
                | "wgsl"
                | "cpp"
                | "hpp"
                | "txt"
                | "jpg"
                | "rules"
                | "policy"
                | "sh"
                | "spec"
        )
    ) {
        let data = fs::read(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        hash.update(path.as_os_str().as_encoded_bytes());
        hash.update([0]);
        hash.update((data.len() as u64).to_le_bytes());
        hash.update(data);
    }
}

pub fn emit() {
    let root = Path::new("../..");
    println!("cargo:rerun-if-env-changed=OPEN3DSCAN_BUILD_ID");
    let mut hash = Sha256::new();
    for input in ["Cargo.toml", "Cargo.lock", "crates", "tools/udev"] {
        let path = root.join(input);
        println!("cargo:rerun-if-changed={}", path.display());
        hash_tree(&mut hash, &path);
    }
    let mut revision = String::from("–");
    // A published build has the same number in every checkout and Cargo profile.
    let number: u64 = include_str!("build-number.txt")
        .trim()
        .parse()
        .expect("build-number.txt must contain an unsigned build number");
    println!("cargo:rustc-env=ODS_BUILD_NUMBER={number}");
    if root.join(".git").exists() {
        let reference = git(root, &["symbolic-ref", "-q", "HEAD"]);
        for entry in [Some("HEAD"), reference.as_deref(), Some("packed-refs")]
            .into_iter()
            .flatten()
        {
            if let Some(path) = git(root, &["rev-parse", "--git-path", entry]) {
                let file = root.join(path);
                if file.exists() {
                    println!("cargo:rerun-if-changed={}", file.display());
                }
            }
        }
        if let Some(head) = git(root, &["rev-parse", "--verify", "HEAD"]) {
            revision = head.chars().take(10).collect();
            hash.update(head);
        }
    }
    let digest = format!("{:x}", hash.finalize());
    println!(
        "cargo:rustc-env=ODS_VERSION={}+build.{number}.s{}",
        env::var("CARGO_PKG_VERSION").unwrap(),
        &digest[..10]
    );
    println!("cargo:rustc-env=ODS_REVISION={revision}");
}
