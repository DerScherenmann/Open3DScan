use super::*;

const CLOUD: SceneNodeId = SceneNodeId(1);
const MESH: SceneNodeId = SceneNodeId(2);
const SECTION: SceneNodeId = SceneNodeId(3);

fn export(target: SceneNodeId, format: ExportFormat, marked: bool, x: f32) -> Vec<u8> {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    // One real vertex lies inside the marker footprint; another marker is off the object.
    let positions = vec![[x, 0., 0.], [10., 0., 0.], [0., 10., 0.], [0., 0., 10.]];
    if marked {
        state.markers = [[0., 0., 0.], [901., 902., 903.]]
            .map(|position_mm| DetectedMarker {
                image_uv: [0.5; 2],
                position_mm,
                normal: [0., 0., 1.],
                curvature: [0.; 3],
                distance_mm: 250.,
                diameter_mm: 6.,
                visible: true,
            })
            .to_vec();
        state.device.detected_markers = state.markers.len();
    }
    store.clouds.insert(
        CLOUD,
        Arc::new(PointCloudBuffer {
            positions: positions.clone(),
            colors_rgba: vec![[255, 255, 255, 255]; 4],
            markers: state.markers.clone(),
            ..Default::default()
        }),
    );
    store.meshes.insert(
        MESH,
        Arc::new(MeshBuffer {
            positions,
            indices: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
            ..Default::default()
        }),
    );
    store
        .cross_sections
        .insert(SECTION, vec![[x.into(), 0.], [10., 10.]]);
    file(&mut store, &mut state, target, format)
}

fn file(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    target: SceneNodeId,
    format: ExportFormat,
) -> Vec<u8> {
    let path = std::env::temp_dir().join(format!(
        "geometry-{}-{}-{format:?}",
        std::process::id(),
        scan_driver::monotonic_us()
    ));
    handle_project_cmd(
        store,
        state,
        &mut Vec::new(),
        ProjectCmd::ExportNode {
            target,
            format,
            path: path.clone(),
        },
    )
    .unwrap();
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    if format == ExportFormat::StepSolid {
        // FILE_NAME contains the wall-clock timestamp, not geometry.
        return std::str::from_utf8(&bytes)
            .unwrap()
            .lines()
            .filter(|line| !line.starts_with("FILE_NAME("))
            .collect::<Vec<_>>()
            .join("\n")
            .into_bytes();
    }
    bytes
}

// A detached reflective layer with a continuous, separately sampled backing plane.
fn layers(diameter: f32) -> PointCloudBuffer {
    let mut cloud = PointCloudBuffer::default();
    cloud.markers.push(DetectedMarker {
        position_mm: [40., 20., -10.],
        normal: [1., 0., 0.],
        diameter_mm: diameter,
        curvature: [0.; 3],
        distance_mm: 250.,
        image_uv: [0.5; 2],
        visible: false,
    });
    for i in -14..=14 {
        for j in -14..=14 {
            let y = 20. + i as f32 * diameter / 24.;
            let z = -10. + j as f32 * diameter / 24.;
            if i * i + j * j <= 140 {
                cloud.positions.push([40., y, z]);
                cloud.normals.push([1., 0., 0.]);
                cloud.colors_rgba.push([255; 4]);
            }
            cloud.positions.push([39.65, y, z]);
            cloud.normals.push([0.999, 0.01, 0.]);
            cloud
                .colors_rgba
                .push([(i + 14) as u8, (j + 14) as u8, 33, 255]);
        }
    }
    cloud
}

fn cloud_file(cloud: &PointCloudBuffer, format: ExportFormat) -> Vec<u8> {
    let mut store = SceneStore::new();
    store.clouds.insert(CLOUD, Arc::new(cloud.clone()));
    let bytes = file(&mut store, &mut AppStateSnapshot::default(), CLOUD, format);
    assert_eq!(store.clouds[&CLOUD].positions, cloud.positions);
    assert_eq!(store.clouds[&CLOUD].markers, cloud.markers);
    bytes
}

#[test]
fn dxf_uses_xy_for_clouds_but_preserves_section_coordinates() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    store.clouds.insert(
        CLOUD,
        Arc::new(PointCloudBuffer {
            positions: vec![[3., 5., 7.]],
            ..Default::default()
        }),
    );
    let dxf = |store: &mut SceneStore, state: &mut AppStateSnapshot| {
        String::from_utf8(file(store, state, CLOUD, ExportFormat::DxfCrossSection)).unwrap()
    };
    assert!(dxf(&mut store, &mut state).contains("10\n3.000000\n20\n5.000000\n"));
    store.cross_sections.insert(CLOUD, vec![[-5., 7.]]);
    assert!(dxf(&mut store, &mut state).contains("10\n-5.000000\n20\n7.000000\n"));
}

#[test]
fn cloud_files_exclude_only_detached_disc_and_keep_backing_attributes() {
    for diameter in [3., 6.] {
        let cloud = layers(diameter);
        let mut backing = PointCloudBuffer::default();
        for (i, &p) in cloud.positions.iter().enumerate() {
            if p[0] != 40. {
                backing.positions.push(p);
                backing.normals.push(cloud.normals[i]);
                backing.colors_rgba.push(cloud.colors_rgba[i]);
            }
        }
        for format in [ExportFormat::Ply, ExportFormat::DxfCrossSection] {
            let expected = cloud_file(&backing, format);
            let actual = cloud_file(&cloud, format);
            assert_eq!(actual.len(), expected.len(), "{diameter} mm {format:?}");
            assert!(
                actual == expected,
                "{diameter} mm {format:?} attributes or order"
            );
        }
    }
}

#[test]
fn ambiguous_layers_are_exported_intact() {
    fn unchanged(mut cloud: PointCloudBuffer) {
        let actual = cloud_file(&cloud, ExportFormat::Ply);
        cloud.markers.clear();
        assert!(actual == cloud_file(&cloud, ExportFormat::Ply));
    }
    let mut invalid = layers(6.);
    invalid.markers[0].normal = [0.; 3];
    unchanged(invalid);
    let mut edge = layers(6.);
    let center = edge
        .positions
        .iter()
        .position(|&p| p == [40., 20., -10.])
        .unwrap();
    edge.normals[center] = [0., 1., 0.];
    unchanged(edge);
    let mut unknown = layers(6.);
    unknown.markers[0].diameter_mm = 8.;
    unchanged(unknown);
    for extra in [[40., 23.2, -10.], [39.84, 20., -10.]] {
        // Tangential continuation or a bridge to the underlying surface.
        let mut joined = layers(6.);
        joined.positions.push(extra);
        joined.normals.push([1., 0., 0.]);
        joined.colors_rgba.push([255; 4]);
        unchanged(joined);
    }
    let mut bare = layers(6.);
    bare.normals.clear();
    bare.colors_rgba.clear();
    bare.positions.retain(|p| p[0] == 40.);
    unchanged(bare.clone()); // only object
    bare.positions.push([100., 100., 100.]);
    unchanged(bare); // isolated disc, but no backing evidence
    let mut flat = layers(6.);
    for p in &mut flat.positions {
        p[0] = 40.;
    }
    unchanged(flat);
    let mut missing_center = layers(6.);
    missing_center
        .positions
        .retain(|p| p[0] == 40. || (p[1] - 20.).hypot(p[2] + 10.) > 1.5);
    missing_center.normals.clear();
    missing_center.colors_rgba.clear();
    unchanged(missing_center);
}

#[test]
fn geometry_files_ignore_tracking_overlays_but_preserve_samples_inside_marker_footprints() {
    use ExportFormat::*;
    for (target, format) in [
        (CLOUD, Ply),
        (CLOUD, DxfCrossSection),
        (SECTION, DxfCrossSection),
        (MESH, Ply),
        (MESH, Stl),
        (MESH, Obj),
        (MESH, Glb),
        (MESH, StepSolid),
    ] {
        let clean = export(target, format, false, 0.25);
        let marked = export(target, format, true, 0.25);
        assert_eq!(clean, marked, "overlay changed {target:?} {format:?}");
        // Positive control: moving a real sample within the disc must change the file.
        assert_ne!(
            marked,
            export(target, format, true, 0.5),
            "sample lost in {target:?} {format:?}"
        );
    }
}
