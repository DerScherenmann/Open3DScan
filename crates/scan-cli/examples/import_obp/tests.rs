use super::*;
#[test]
fn manifest_order_and_families() {
    for extra in ["", "data_dir: p9_i\r\n"] {
        let manifest=format!("name: project\r\n{extra}combinations:\r\n  []\r\nsessions:\r\n  - sB_2\r\n  - sA\r\nplatform: windows");
        assert_eq!(parse(&manifest).unwrap(), ["sB_2", "sA"]);
    }
}
#[test]
fn reject_ambiguous_or_unsafe_references() {
    for id in ["../s1", "s/foo", "s..\\foo", "s:C", "s1\n  - s1", "", "x"] {
        assert!(parse(&format!(
            "name: A\ncombinations:\n  []\nsessions:\n  - {id}\nplatform: windows"
        ))
        .is_err());
    }
}
#[test]
fn combination_is_not_an_unlisted_session() {
    let m = "name: A\ncombinations:\n  - c123\nsessions:\n  []\nplatform: windows";
    assert!(parse(m).unwrap().is_empty());
}
fn fixture(name: &str) -> (PathBuf, PathBuf) {
    let dir = std::env::temp_dir().join(format!("obp-{name}-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let input = dir.join("original");
    fs::create_dir(&input).unwrap();
    let manifest = input.join("project.obp");
    fs::write(
        &manifest,
        "name: project\ncombinations:\n  []\nsessions:\n  - sMissing\n  - sTest\nplatform: windows",
    )
    .unwrap();
    for id in ["sOther", "sTest"] {
        let result = input.join(id).join("result");
        fs::create_dir_all(&result).unwrap();
        let mut file = File::create(result.join("Fused.ply")).unwrap();
        writeln!(file,"ply\nformat binary_little_endian 1.0\ncomment File generated\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nend_header").unwrap();
        for v in [1.0000001_f32, -2., 3., -0., 0.25, 0.7] {
            file.write_all(&v.to_le_bytes()).unwrap();
        }
    }
    (manifest, dir.join("test.raptor-proj"))
}
#[test]
fn selected_native_cloud_round_trip() {
    let (m, out) = fixture("native");
    import(&m, &out, "fused", &["sTest".into()]).unwrap();
    let p = RaptorProject::load(File::open(&out).unwrap()).unwrap();
    assert_eq!(p.nodes.len(), 1);
    let n = &p.nodes[0];
    assert_eq!(n.id, 2);
    assert!(n.name.contains("sTest"));
    assert_eq!(n.positions, [[1.0000001, -2., 3.]]);
    assert_eq!(n.normals, [[-0., 0.25, 0.7]]);
    assert!(n.reconstruction.is_empty());
    fs::remove_dir_all(out.parent().unwrap()).unwrap();
}
#[test]
fn no_partial_or_implicit_selection() {
    let (m, out) = fixture("selection");
    for ids in [
        vec![],
        vec!["sOther".into()],
        vec!["sTest".into(), "sTest".into()],
    ] {
        assert!(import(&m, &out, "fused", &ids).is_err());
        assert!(!out.exists());
    }
    fs::remove_dir_all(out.parent().unwrap()).unwrap();
}
#[test]
fn original_tree_and_existing_files_are_read_only() {
    let (m, out) = fixture("safe");
    let ids = ["sTest".into()];
    fs::write(&out, "keep").unwrap();
    assert!(import(&m, &out, "fused", &ids).is_err());
    assert_eq!(fs::read(&out).unwrap(), b"keep");
    assert!(import(&m, &m.with_extension("raptor-proj"), "fused", &ids).is_err());
    fs::remove_dir_all(out.parent().unwrap()).unwrap();
}
#[cfg(unix)]
#[test]
fn no_symlink_or_other_result_fallback() {
    let (m, out) = fixture("links");
    let ids = ["sTest".into()];
    assert!(import(&m, &out, "optimization", &ids).is_err());
    let dir = m.parent().unwrap().join("sTest/result");
    std::os::unix::fs::symlink(dir.join("Fused.ply"), dir.join("Optimization.ply")).unwrap();
    assert!(import(&m, &out, "optimization", &ids).is_err());
    assert!(!out.exists());
    fs::remove_dir_all(out.parent().unwrap()).unwrap();
}
#[test]
fn list_reports_only_referenced_sessions_and_invalid_results() {
    let (m, out) = fixture("list");
    let mut text = vec![];
    fs::write(
        m.parent().unwrap().join("sTest/result/Optimization.ply"),
        b"ply\n",
    )
    .unwrap();
    list(&m, &mut text).unwrap();
    let text = String::from_utf8(text).unwrap();
    assert!(text.contains("sMissing") && text.contains("Fused.ply: fehlt"));
    assert!(
        text.contains("sTest")
            && text.contains("Fused.ply: 1")
            && text.contains("Optimization.ply: Fehler")
    );
    assert!(!text.contains("sOther"));
    fs::remove_dir_all(out.parent().unwrap()).unwrap();
}
