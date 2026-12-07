//! Replay regression suite over retained NIR stereo captures.
//!
//! The captures under `captures/` are local, gitignored evidence (see
//! `docs/hardware/nir-marker-validation-20261206.md`). Every test skips cleanly when its
//! capture or calibration is missing, so the suite stays green on machines without the
//! recordings. Golden numbers come from the validated 2026-12-06 detector state; intentional
//! detector or tracker changes must update them deliberately.
use scan_app::replay::{self, ReplayStats};
use std::{
    fs,
    path::{Path, PathBuf},
    process,
};

/// Resolve a capture's raw recording and the shared NIR calibration dump, or `None` when
/// either is absent on this machine.
fn capture_inputs(name: &str) -> Option<(PathBuf, PathBuf)> {
    let captures = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../captures");
    let raw = captures.join(name).join("stereo.raptor-raw");
    let cal_dir = captures.join("calib-nir-20261206");
    let cal_ready = cal_dir.join("prop_4026_baseline.bin").is_file()
        && cal_dir.join("prop_4027_calib_table.bin").is_file();
    (raw.is_file() && cal_ready).then_some((raw, cal_dir))
}

/// Replay one capture into a fresh temp prefix; returns stats, output prefix and map path.
fn replay_to(name: &str) -> Option<(ReplayStats, PathBuf, PathBuf)> {
    let (raw, cal_dir) = capture_inputs(name)?;
    let out = std::env::temp_dir().join(format!("raptor-replay-{name}-{}", process::id()));
    let stats = replay::run(&raw, &out, &cal_dir).expect("replay failed");
    Some((
        stats,
        PathBuf::from(format!("{}.raptor-markers", out.display())),
        out,
    ))
}

fn cleanup(out: &Path) {
    for suffix in ["", ".frames.csv", ".raptor-markers"] {
        let _ = fs::remove_file(format!("{}{suffix}", out.display()));
    }
}

fn parsed_map(path: &Path) -> Vec<Vec<String>> {
    fs::read_to_string(path)
        .expect("map file missing")
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(|l| l.split_whitespace().map(String::from).collect())
        .collect()
}

#[test]
fn stationary_capture_replays_to_validated_constellation() {
    let Some((stats, map_path, out)) = replay_to("ir-baseline-20261206") else {
        eprintln!("skipping: captures/ir-baseline-20261206 or its calibration absent");
        return;
    };
    assert_eq!(
        stats,
        ReplayStats {
            pairs: 235,
            tracked: 231,
            admitted: 20,
            final_map: 20,
        },
        "stationary replay diverged from the 2026-12-06 validated state"
    );
    let map = parsed_map(&map_path);
    assert_eq!(map.len(), 20);
    for row in &map {
        let z: f64 = row[2].parse().expect("z parses");
        assert!(
            (200.0..350.0).contains(&z),
            "marker z {z} mm outside working band"
        );
        assert!(
            row[6] == "3.00" || row[6] == "6.00",
            "non-standard diameter {}",
            row[6]
        );
    }
    cleanup(&out);
}

#[test]
#[ignore = "long replay (~80 s debug); run explicitly with --ignored"]
fn motion_capture_replays_to_validated_constellation() {
    let Some((stats, map_path, out)) = replay_to("ir-motion-20261206") else {
        eprintln!("skipping: captures/ir-motion-20261206 or its calibration absent");
        return;
    };
    assert_eq!(
        stats,
        ReplayStats {
            pairs: 1044,
            tracked: 879,
            admitted: 28,
            final_map: 28,
        },
        "motion replay diverged from the 2026-12-06 validated state"
    );
    assert_eq!(parsed_map(&map_path).len(), 28);
    cleanup(&out);
}
