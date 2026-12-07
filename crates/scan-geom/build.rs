use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=cpp/mesh_ops.cpp");
    println!("cargo:rerun-if-changed=cpp/mesh_ops.hpp");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    let obj_path = out_dir.join("mesh_ops.o");
    let lib_path = out_dir.join("libraptor_geom_cpp.a");

    let cxx = env::var("CXX").unwrap_or_else(|_| "g++".into());
    let status = Command::new(&cxx)
        .args(["-std=c++20", "-O2", "-fPIC", "-c", "cpp/mesh_ops.cpp", "-o"])
        .arg(&obj_path)
        .status()
        .expect("failed to invoke C++20 compiler");
    assert!(status.success(), "C++20 compilation of mesh_ops.cpp failed");

    let status = Command::new("ar")
        .args(["crs"])
        .arg(&lib_path)
        .arg(&obj_path)
        .status()
        .expect("failed to invoke ar");
    assert!(
        status.success(),
        "ar failed to archive libraptor_geom_cpp.a"
    );

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=raptor_geom_cpp");
    println!("cargo:rustc-link-lib=dylib=stdc++");
}
