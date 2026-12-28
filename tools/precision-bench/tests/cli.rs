use std::{fs, path::PathBuf, process::Command};
fn call(mode: &str) -> (i32, PathBuf) {
    let dir = std::env::temp_dir().join(format!(
        "precision-{mode}-{}-{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    let status = Command::new(env!("CARGO_BIN_EXE_precision-bench"))
        .args([mode])
        .arg(&dir)
        .status()
        .unwrap();
    (status.code().unwrap(), dir)
}
#[test]
fn rejects_offset() {
    let (s, d) = call("offset");
    assert_eq!(s, 1);
    let j: serde_json::Value =
        serde_json::from_slice(&fs::read(d.join("run.json")).unwrap()).unwrap();
    assert_eq!(j["status"], "FAIL");
    assert!(
        fs::read_to_string(d.join("metrics.csv"))
            .unwrap()
            .contains("plane,position_mm,0.000000000,0.000000000,0.020000000")
    );
}
fn check(mode: &str, s: i32, needle: &str) {
    let (status, d) = call(mode);
    assert_eq!(status, s);
    let csv = fs::read_to_string(d.join("metrics.csv")).unwrap();
    assert!(csv.contains(needle), "{needle}");
}
#[test]
fn cad_is_wrong() {
    check(
        "cad",
        1,
        "bore,diameter_mm,10.000000000,10.025000000,10.000000000,0.025000000",
    );
}
#[test]
fn local_loss() {
    check(
        "erase",
        1,
        "chamfer,width_mm,0.400000000,0.400000000,0.000000000",
    );
}
#[test]
fn reference() {
    check(
        "quick",
        0,
        "plane,rms_mm,0.000000000,0.000000000,0.000000000",
    );
}
#[test]
fn missing() {
    check(
        "drop",
        1,
        "plane,coverage,1.000000000,1.000000000,0.900000000",
    );
}
#[test]
fn wall() {
    check(
        "mix",
        1,
        "wall,width_mm,0.080000000,0.080000000,0.000000000",
    );
}
#[test]
fn locked() {
    check("unlock", 1, "lock_mm");
}
#[test]
fn incomplete() {
    assert_eq!(call("release").0, 2);
}
#[test]
fn long_series() {
    let (s, d) = call("series");
    assert_eq!(s, 0);
    let t = fs::read_to_string(d.join("series.csv")).unwrap();
    for key in [
        "slant",
        "oval",
        "step",
        "sink",
        "partial",
        "gap",
        "stripe",
        "tiny",
        "pin",
        "missing_back",
        "blind",
        "through",
        "corner",
        "groove",
        "inner",
        "outer",
        "oblique",
        "outlier",
        "hidden",
        "round_gap",
        "wave",
        "taper",
        "density",
        "shift",
        "diameter",
    ] {
        assert!(t.contains(key), "{key}");
    }
}
#[test]
fn geometry() {
    let (s, d) = call("detail");
    assert_eq!(s, 1);
    let t = fs::read_to_string(d.join("metrics.csv")).unwrap();
    for key in [
        "edge,rounding_mm",
        "corner,angle_deg",
        "bore,axis_deg",
        "bore,depth_mm",
        "plane,tilt_deg",
        "plane,scatter_mm",
    ] {
        assert!(t.contains(key), "{key}");
    }
}
#[test]
fn file_contract() {
    let (s, d) = call("quick");
    assert_eq!(s, 0);
    let run = |id: &str| {
        Command::new(env!("CARGO_BIN_EXE_precision-bench"))
            .arg("score")
            .arg(d.join(id))
            .arg(d.join("result.xyz"))
            .status()
            .unwrap()
            .code()
            .unwrap()
    };
    let orig = fs::read_to_string(d.join("output.xyz")).unwrap();
    let mut rev = String::from("# mm ABC x y z id\n");
    for row in orig.lines().skip(1).collect::<Vec<_>>().into_iter().rev() {
        rev += row;
        rev.push('\n');
    }
    fs::write(d.join("result.xyz"), rev).unwrap();
    assert_eq!(run("reordered"), 0);
    for (id, data) in [
        ("empty", ""),
        ("nan", "# mm ABC x y z id\nNaN 0 0 0"),
        ("unit", "# m ABC x y z id\n0 0 0 0"),
        ("dup", "# mm ABC x y z id\n0 0 0 0\n0 0 0 0"),
    ] {
        fs::write(d.join("result.xyz"), data).unwrap();
        assert_eq!(run(id), 2);
    }
}
#[test]
fn detection_wrong() {
    check("confused", 1, "plane,recall");
}
#[test]
fn step_pair() {
    let dir = std::env::temp_dir().join(format!("step-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let f = dir.join("sample.step");
    fs::write(&f,"SI_UNIT(.MILLI.,.METRE.);#1=CARTESIAN_POINT('',(1.,2.,3.));#2=VERTEX_POINT('',#1);#3=CARTESIAN_POINT('',(2.,3.,5.));#4=VERTEX_POINT('',#3);").unwrap();
    assert!(
        Command::new(env!("CARGO_BIN_EXE_precision-bench"))
            .arg("step")
            .arg(dir.join("report"))
            .arg(&f)
            .arg(&f)
            .status()
            .unwrap()
            .success()
    );
}
#[cfg(feature = "voxel")]
#[test]
fn voxel_failure() {
    {
        let (s, d) = call("voxel");
        assert_eq!(s, 1);
        assert!(
            fs::read_to_string(d.join("metrics.csv"))
                .unwrap()
                .lines()
                .any(|l| l.starts_with("back,coverage") && l.ends_with("FAIL"))
        );
    }
}
#[cfg(feature = "product")]
#[test]
fn precision_preserves_raw_fit_and_separates_support() {
    let (status, dir) = call("fits-precision");
    assert_eq!(status, 0);
    let run: serde_json::Value =
        serde_json::from_slice(&fs::read(dir.join("run.json")).unwrap()).unwrap();
    let held = &run["diameter"]["held"];
    assert_eq!(held["original_diameter_mm"], 10.0);
    assert_eq!(held["ist_method"], "free");
    assert_eq!(run["outlier"]["free"]["ist_method"], "robust");
    assert_eq!(run["base"]["free"]["ist_method"], "original");
    for case in ["step", "sink"] {
        let w = &run[case]["window"];
        assert_eq!(w["ist_method"], "wall_axis");
        assert_eq!(w["used"], 288);
        assert_eq!(w["axis_used"], 480);
        let mixed = &run[format!("{case}-mixed")]["window"];
        assert_eq!(mixed["ist_method"], "original");
        assert_eq!(mixed["non_wall_used"], 0);
    }
}
#[cfg(feature = "product")]
#[test]
fn real_fit() {
    {
        let (s, d) = call("fits");
        assert!(s <= 1);
        let run: serde_json::Value =
            serde_json::from_slice(&fs::read(d.join("run.json")).unwrap()).unwrap();
        let fit = &run["step"]["window"];
        assert!(fit["support_mm"].as_f64().unwrap() < fit["length_mm"].as_f64().unwrap());
        let t = fs::read_to_string(d.join("metrics.csv")).unwrap();
        assert!(
            t.contains("free")
                && t.contains("held")
                && t.contains("circle")
                && t.contains("seeded")
                && t.contains("window")
                && t.contains("step-mixed,window")
                && t.contains("sink-mixed,window")
        );
    }
}
#[test]
fn frozen_frame() {
    check(
        "transform",
        0,
        "plane,position_mm,0.000000000,0.000000000,0.000000000",
    );
    assert_eq!(call("inverse").0, 1);
}
#[test]
fn false_through() {
    check("false-through", 1, "missing_back,unknown,through,FAIL");
}
#[test]
fn no_tangential_escape() {
    check("slide", 1, "plane,displacement_mm");
}
#[test]
fn removal_hides_error() {
    let (s, d) = call("erase");
    assert_eq!(s, 1);
    let csv = fs::read_to_string(d.join("metrics.csv")).unwrap();
    let line = csv
        .lines()
        .find(|l| l.starts_with("global,rms_mm"))
        .unwrap();
    let v: Vec<_> = line.split(',').collect();
    assert!(v[6].parse::<f64>().unwrap() > v[7].parse::<f64>().unwrap());
}
#[test]
fn numbers() {
    let (s, d) = call("quick");
    assert_eq!(s, 0);
    let t = fs::read_to_string(d.join("metrics.csv")).unwrap();
    for key in [
        "bore,diameter_mm",
        "plane,tilt_deg",
        "edge,angle_deg",
        "chamfer,width_mm",
        "wall,width_mm",
    ] {
        let l = t.lines().find(|l| l.starts_with(key)).unwrap();
        assert!(l.split(',').nth(7).unwrap().parse::<f64>().unwrap().abs() <= 1e-9);
    }
}
#[test]
fn receipt() {
    let (s, d) = call("quick");
    assert_eq!(s, 0);
    let run = |id: &str| {
        Command::new(env!("CARGO_BIN_EXE_precision-bench"))
            .arg("receipt")
            .arg(d.join(id))
            .arg(d.join("receipt.json"))
            .status()
            .unwrap()
            .code()
            .unwrap()
    };
    let m: serde_json::Value =
        serde_json::from_slice(&fs::read(d.join("run.json")).unwrap()).unwrap();
    let mut j = serde_json::json!({"unit":"mm","frame":"ABC","case":"scene-v2","seed":42,"stage":"smooth","method":"control","revision":"test","input_sha256":m["input_sha256"],"output_sha256":m["output_sha256"],"requested":{},"effective":{},"rollbacks":0,"runtime_us":1});
    let write = |j: &serde_json::Value| fs::write(d.join("receipt.json"), j.to_string()).unwrap();
    write(&j);
    assert_eq!(run("valid"), 0);
    j["seed"] = serde_json::json!(43);
    write(&j);
    assert_eq!(run("invalid"), 2);
}
#[test]
fn selected_deletion() {
    let (s, d) = call("trim");
    assert_eq!(s, 1);
    let csv = fs::read_to_string(d.join("metrics.csv")).unwrap();
    let line = csv.lines().find(|l| l.starts_with("plane,rms_mm")).unwrap();
    let v: Vec<_> = line.split(',').collect();
    assert!(v[6].parse::<f64>().unwrap() > v[7].parse::<f64>().unwrap());
    assert!(
        csv.lines()
            .any(|l| l.starts_with("plane,coverage") && l.ends_with("FAIL"))
    );
}
#[test]
fn signed_sections() {
    let (s, d) = call("series");
    assert_eq!(s, 0);
    let t = fs::read_to_string(d.join("sections.csv")).unwrap();
    for key in [
        "slant,42,0",
        "step,42,0,12.000000000",
        "diameter,42,0,10.025000000",
        "gap,42,3,10.000000000",
    ] {
        assert!(t.contains(key), "{key}");
    }
}
