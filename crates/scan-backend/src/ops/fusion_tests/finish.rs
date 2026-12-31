use super::*;
use scan_io::derived::{DerivedReader, DerivedRecord, Registration};

#[test]
#[ignore = "SCAN_FINISH_DERV: private registered seven-line archive"]
fn private_finish_reuses_measured_result() {
    let input = std::fs::File::open(std::env::var_os("SCAN_FINISH_DERV").unwrap()).unwrap();
    let mut reader = DerivedReader::open(std::io::BufReader::new(input)).unwrap();
    let mut journal = None;
    let mut absent = 0;
    let mut count = 0;
    let mut calibration = None;
    while let Some((DerivedRecord::Frame(frame), laser)) = reader.next_observed().unwrap() {
        let evidence = laser.unwrap();
        let hash = evidence.calibration_sha256;
        assert_ne!(hash, [0; 32]);
        assert_eq!(*calibration.get_or_insert(hash), hash);
        if evidence.registration == Registration::Unavailable {
            absent += 1;
            continue;
        }
        let log = journal.get_or_insert_with(|| Timeline::new(0.25, 2., hash, NoiseFilter::Off));
        let a = frame.pose.map(f64::from);
        let pose = Pose3 {
            r: std::array::from_fn(|i| [a[i], a[i + 3], a[i + 6]]),
            t: [a[9], a[10], a[11]],
        };
        let mut points = Vec::new();
        let mut rays = Vec::new();
        for local in frame.points {
            let p = pose.transform_point(local.map(f64::from));
            let ray: [f64; 3] = std::array::from_fn(|i| p[i] - pose.t[i]);
            let length = ray.iter().map(|x| x * x).sum::<f64>().sqrt();
            assert!(length.is_finite() && length > 0.);
            points.push(p);
            rays.push(ray.map(|x| x / length));
        }
        assert_eq!(points.len(), evidence.samples.len());
        count += points.len();
        log.push(frame.timestamp_us, false, points, rays, None, vec![], Some(Box::new(LaserDetail {
            pose: a,
            ids: evidence.samples.iter().map(|s| s.plane_index).collect(),
            marker_rms_mm: None,
        })));
    }
    let mut journal = journal.unwrap();
    let (mut s, mut a, mut r) = fixture(2);
    r.cursor = journal.cursor;
    let volume = journal.rebuild(r.cursor).unwrap();
    let base = volume.extract_mesh(1.);
    let cloud = Arc::make_mut(s.clouds.get_mut(&r.source).unwrap());
    cloud.positions = base.vertices;
    cloud.normals = base.normals;
    a.scene[0].vertex_count = cloud.positions.len();
    a.scene[0].bounds_mm = compute_bounds(&cloud.positions);
    journal.geometry = crate::live::history::geometry(cloud);
    s.timelines.insert(r.source, Arc::new(Mutex::new(journal)));
    s.volumes.insert(r.source, Arc::new(Mutex::new(volume)));
    let original = s.clouds[&r.source].clone();
    r.local_normals = true;
    r.v2 = Some(scan_api::FusionV2 {
        supported: true,
        isolated: false,
        outliers: false,
        ..Default::default()
    });
    let start = std::time::Instant::now();
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let preview = a.fusion_preview.clone().unwrap();
    let elapsed = start.elapsed();
    assert_eq!(preview.frames, r.cursor);
    assert!(!preview.cloud.positions.is_empty());
    assert_eq!((preview.isolated_removed, preview.outliers_removed), (0, 0));
    let start = std::time::Instant::now();
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let apply = start.elapsed();
    let id = a.active_node.unwrap();
    assert_ne!(id, r.source);
    assert!(Arc::ptr_eq(&original, &s.clouds[&r.source]));
    assert!(Arc::ptr_eq(&preview.cloud, &s.clouds[&id]));
    assert!(s.meshes.is_empty() && s.pending_fusion.is_none());
    eprintln!("FINISH frames={} unavailable={absent} samples={count} live={} final={} replay={elapsed:?} apply={apply:?}",
        r.cursor, original.positions.len(), preview.cloud.positions.len());
}
