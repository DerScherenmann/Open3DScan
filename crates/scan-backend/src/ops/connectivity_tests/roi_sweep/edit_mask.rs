//! Isolate mask transfer on the W3 extraction without touching scan data.
use super::*;
use std::io::Read;

#[test]
#[ignore = "requires private project, W3 output and fresh SCAN_MASK_OUTPUT"]
fn private_mask_attribution() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_CONNECTIVITY_PROJECT").unwrap();
    let input = std::path::PathBuf::from(std::env::var_os("SCAN_ROI_OUTPUT").unwrap());
    let output = std::path::PathBuf::from(std::env::var_os("SCAN_MASK_OUTPUT").unwrap());
    std::fs::create_dir(&output).unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.into()),
    )
    .unwrap();
    let id = SceneNodeId(1);
    let base = store.sources_for(id);
    let t = store.timelines[&id].lock().unwrap();
    assert_eq!(
        (t.path(t.cursor).unwrap().len(), t.voxel, base.len()),
        (3854, 0.5, 1)
    );
    let (w, n, faces) = t.thresholds();
    let original = base[0]
        .volume
        .lock()
        .unwrap()
        .extract_mesh_filtered(w, n, faces)
        .vertices;
    // Query once: the production owner test depends on position and pitch only.
    let mut points = Vec::<[f32; 3]>::new();
    let mut ranges = Vec::new();
    for fold in 0..5 {
        let name = format!("{fold}.xyz");
        let start = points.len();
        for line in std::fs::read_to_string(input.join(&name)).unwrap().lines() {
            let p: Vec<_> = line
                .split_whitespace()
                .map(|x| x.parse::<f32>().unwrap())
                .collect();
            points.push(p.try_into().unwrap());
        }
        ranges.push((name, start..points.len()));
        for band in 2..=4 {
            let name = format!("{fold}_0.25_{band}_1.dat");
            let mut reader =
                std::io::BufReader::new(std::fs::File::open(input.join(&name)).unwrap());
            let mut header = [0; 8];
            reader.read_exact(&mut header).unwrap();
            let count = u64::from_le_bytes(header);
            assert!((1..=1_000_000).contains(&count));
            let start = points.len();
            for _ in 0..count {
                points.push(std::array::from_fn(|_| {
                    let mut b = [0; 4];
                    reader.read_exact(&mut b).unwrap();
                    f32::from_le_bytes(b)
                }));
            }
            ranges.push((name, start..points.len()));
        }
    }
    assert!(points.iter().flatten().all(|v| v.is_finite()));
    let mut cloud = PointCloudBuffer {
        positions: points.clone(),
        point_spacing_mm: 0.25,
        ..Default::default()
    };
    let indices = crate::live::history::transfer_edits(
        &mut cloud,
        original.clone(),
        &base[0].support,
        t.voxel,
    )
    .unwrap()
    .unwrap();
    let mut class = vec![0u8; points.len()];
    for i in indices {
        class[i] = 1;
    }
    let orig: Vec<_> = original.into_iter().map(|p| p.map(f64::from)).collect();
    let grid = scan_slam::tracker::SpatialPointGrid::build(&orig, 0.5);
    // 1 retained, 0 owner deleted, 2 no owner within the lookup radius.
    for (p, c) in points.into_iter().zip(&mut class) {
        if *c == 0 && grid.nearest_within(&orig, p.map(f64::from), 0.25).is_none() {
            *c = 2;
        }
    }
    for (name, range) in ranges {
        let mut f = std::fs::File::create_new(output.join(format!("{name}.mask"))).unwrap();
        f.write_all(&class[range]).unwrap();
    }
}
