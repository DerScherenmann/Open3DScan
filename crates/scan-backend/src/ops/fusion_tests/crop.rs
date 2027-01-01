use super::*;

fn crop(s: &mut SceneStore, a: &mut AppStateSnapshot, target: SceneNodeId) {
    let indices = s.clouds[&target]
        .positions
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] > 1. || (p[0].abs() < 0.3 && p[1].abs() < 0.3))
        .map(|(i, _)| i as u32)
        .collect();
    for edit in [
        EditCmd::SelectPoints {
            target,
            indices,
            additive: false,
            deselect: false,
        },
        EditCmd::DeleteSelectedPoints,
    ] {
        handle_edit_cmd(s, a, &mut vec![], edit).unwrap();
    }
}

fn open_mesh(s: &mut SceneStore, a: &mut AppStateSnapshot, source: SceneNodeId) -> Arc<MeshBuffer> {
    cmd(
        s,
        a,
        MeshCmd::PartMesh {
            source,
            goals: MeshGoals {
                edge_sharpness: 1.,
                surface_smoothness: 0.,
                roundness: 0.,
                burr_suppression: 0.,
                contour_closing: 0.,
                simplification: 0.,
                ..MeshGoals::METROLOGY
            },
            topology: scan_api::MeshOutputTopology::Triangles,
            method: scan_api::ReconstructionMethod::SurfaceNets,
            max_perimeter_mm: 0.,
            solid: false,
            main_only: false,
        },
    );
    s.meshes[&a.active_node.unwrap()].clone()
}

#[test]
fn ultra_crop_cannot_unlock_a_finer_grid_or_exceed_the_ram_cap() {
    let (mut s, mut a, mut r) = fixture(1);
    // The preview and remaining owners are small; one original observation
    // outside the cut still puts this scan above the 800 mm threshold.
    Arc::get_mut(&mut s.timelines[&r.source].lock().unwrap().frames[0])
        .unwrap()
        .points[0][0] = 900.;
    crop(&mut s, &mut a, r.source);
    r.revision = s.clouds[&r.source].revision;
    r.voxel = 0.1;
    r.v2 = Some(scan_api::FusionV2 {
        ultra: true,
        ..Default::default()
    });
    let error = fusion::preview(&mut s, &mut a, r, Default::default()).unwrap_err();
    assert!(error.contains("200 µm") || error.contains("RAM"), "{error}");
    assert!(a.fusion_preview.is_none());
    a.device.fusion_ram_auto = false;
    a.device.fusion_ram_mb = 132;
    r.voxel = 0.2;
    let error = fusion::preview(&mut s, &mut a, r, Default::default()).unwrap_err();
    assert!(error.contains("RAM"), "{error}");
    assert!(a.fusion_preview.is_none());
}

#[test]
fn cropped_scan_mesh_does_not_restore_neighbors() {
    let (mut s, mut a, r) = fixture(2);
    crop(&mut s, &mut a, r.source);
    let result = open_mesh(&mut s, &mut a, r.source);
    assert!(!result.indices.is_empty());
    assert!(result.positions.iter().all(|p| p[0] <= 1.));
    assert!(
        result
            .positions
            .iter()
            .all(|p| p[0].abs() >= 0.3 || p[1].abs() >= 0.3)
    );
}

#[test]
fn cropped_replay_and_second_cut_mesh_without_implicit_repair() {
    let (mut s, mut a, mut r) = fixture(2);
    crop(&mut s, &mut a, r.source);
    r.revision = s.clouds[&r.source].revision;
    r.voxel = 0.2;
    r.raster = 0.4;
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let id = a.active_node.unwrap();
    assert!(s.clouds[&id].positions.iter().all(|p| p[0] < 1.25));
    handle_edit_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        EditCmd::RemoveFloorPlane {
            target: id,
            plane_normal: [0., 1., 0.],
            plane_d: 2.,
            distance_mm: 0.1,
            remove_below: true,
        },
    )
    .unwrap();
    let raw =
        fusion::raw_model(&s.merged_sources[&id][0], fusion::recipe(&s, id).unwrap()).unwrap();
    let result = open_mesh(&mut s, &mut a, id);
    assert!(result.positions.iter().all(|p| p[0] < 1.25 && p[1] > -2.5));
    assert!(result.positions.len() > s.clouds[&id].positions.len());
    assert!(raw.indices == result.indices, "unexpected topology change");
    assert!(
        raw.positions == result.positions,
        "unexpected vertex motion"
    );
    let iteration = &s.iterations[&a.active_node.unwrap()][0];
    let detail = iteration.detail.as_ref().unwrap();
    let params = scan_io::variant_codec::Parameters::decode(&detail.parameters).unwrap();
    assert_eq!(params.requested_repair.artifact_extra_iterations, 0);
    let effective = a.mesh_report.as_ref().unwrap().effective_recipe.unwrap();
    assert_eq!(effective.spike_max_pull_mm, 0.);
    assert_eq!(effective.hole_fill_max_perimeter_mm, 0.);
    assert!(a.parametric.last().unwrap().fusion.is_none());
}
