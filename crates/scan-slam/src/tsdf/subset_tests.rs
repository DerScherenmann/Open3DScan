use super::*;

#[test]
fn subset_for_support_sparse_index_and_exact_voxels() {
    let mut full = TsdfVolume::new(1.0);
    let measured = Voxel {
        sdf: -0.125,
        weight: 9.5,
        residual_ema: 0.03125,
        rgb: [11.0, 22.0, 33.0],
        last_seen: 123,
        obs_frames: 7,
        view_mask: 0x135,
        synthetic: true,
        reserved: 0,
    };
    full.frame_counter = 123;
    full.insert_voxel([-8, -8, -8], measured);
    full.insert_voxel([-1, -1, -1], measured); // Same chunk, beyond the halo.
    full.insert_voxel([80, 80, 80], measured);
    for i in 0..4096 {
        full.insert_voxel([1000 + i * 8, 0, 0], measured);
    }
    let support = [[-7.5; 3], [80.5; 3], [-7.5; 3]];
    let (local, visited) = full.subset_for_support_indexed(&support);
    assert_eq!(visited, 16); // Two disjoint 2x2x2 chunk neighborhoods, duplicate deduped.
    assert_eq!(local.chunks.len(), 2);
    assert_eq!(local.voxel_count(), 2);
    assert_eq!(local.dirty_chunks.len(), 2);
    assert!(visited * 100 < full.chunks.len());
    assert!(local.get_voxel([-1; 3]).is_none());
    for key in [[-8; 3], [80; 3]] {
        assert_eq!(
            format!("{:?}", local.get_voxel(key).unwrap()),
            format!("{measured:?}")
        );
    }
    let (empty, visited) =
        full.subset_for_support_indexed(&[[f32::NAN; 3], [f32::INFINITY; 3], [f32::MAX; 3]]);
    assert_eq!(visited, 0);
    assert_eq!(empty.voxel_count(), 0);
}

#[test]
fn subset_for_support_retains_two_voxel_metric_evidence_outside_mask() {
    let mut full = TsdfVolume::new(0.125);
    full.set_metric_noise(true);
    let support = [[0.0625; 3]];
    // Key x=3 is inside radius .4, but its only confirming neighbor is
    // two voxels farther out, outside the edit mask. Both cross chunk zero.
    let weak = Voxel {
        sdf: 0.1,
        weight: 1.0,
        obs_frames: 1,
        last_seen: 10,
        ..Voxel::default()
    };
    full.insert_voxel([-3, 0, 0], weak);
    full.insert_voxel(
        [-5, 0, 0],
        Voxel {
            obs_frames: 2,
            ..weak
        },
    );
    let local = full.subset_for_support(&support);
    assert!(full.supported([-3, 0, 0], weak, 2.0, 2));
    assert!(local.supported([-3, 0, 0], weak, 2.0, 2));
    assert!(local.build_edit_mask(&support, 0.4).is_removed([-5, 0, 0]));
    assert!(local.get_voxel([-5, 0, 0]).is_some());
}

fn snapshot(v: &TsdfVolume) -> Vec<u8> {
    let mut bytes = Vec::new();
    v.write_snapshot(&mut bytes).unwrap();
    bytes
}

#[test]
fn subset_for_support_matches_masked_full_mesh_and_preserves_source() {
    for vs in [0.02, 0.125, 1.0] {
        let mut full = TsdfVolume::new(vs);
        full.frame_counter = 37;
        full.set_metric_noise(true);
        // Two separate patches spanning negative and positive chunk boundaries.
        for origin in [-8, 80] {
            for z in -4i32..=4 {
                for y in -12i32..=12 {
                    for x in origin - 12..=origin + 12 {
                        full.insert_voxel(
                            [x, y, z],
                            Voxel {
                                sdf: (z as f32 * 0.2 + 0.07).clamp(-1.0, 1.0),
                                weight: 5.0 + x.rem_euclid(3) as f32,
                                residual_ema: 0.015,
                                rgb: [13.0, 99.0, 201.0],
                                obs_frames: if x.rem_euclid(3) == 0 { 1 } else { 4 },
                                last_seen: 37,
                                view_mask: 0x55,
                                synthetic: false,
                                reserved: 0,
                            },
                        );
                    }
                }
            }
        }
        for x in 0..500 {
            full.insert_voxel(
                [1000 + x * 8, 0, 0],
                Voxel {
                    weight: 2.0,
                    obs_frames: 2,
                    ..Voxel::default()
                },
            );
        }
        full.mark_all_chunks_dirty();
        let before = snapshot(&full);
        let support = [[-8.0 * vs, 0.0, 0.0], [80.0 * vs, 0.0, 0.0]];
        let local = full.subset_for_support(&support);
        let (_, visited) = full.subset_for_support_indexed(&support);
        assert!(
            visited < full.chunks.len(),
            "indexed lookups {visited}, full chunks {}",
            full.chunks.len()
        );
        eprintln!(
            "subset_for_support vs={vs}: source={} visited={visited} copied={} voxels={}/{}",
            full.chunks.len(),
            local.chunks.len(),
            local.voxel_count(),
            full.voxel_count()
        );
        assert!(local.metric_noise_enabled());
        assert_eq!(local.frame_counter, full.frame_counter);
        assert_eq!(local.trunc_dist_mm, full.trunc_dist_mm);
        assert!(local.voxel_count() < full.voxel_count());
        assert!(local.chunks.len() < full.chunks.len());
        assert!(local.get_voxel([1000, 0, 0]).is_none());
        let radius = (vs * 1.6).max(0.4);
        let full_mask = full.build_edit_mask(&support, radius);
        let local_mask = local.build_edit_mask(&support, radius);
        for method in [SurfaceMethod::SurfaceNets, SurfaceMethod::DualContouring] {
            for topology in [MeshTopology::Triangles, MeshTopology::Quads] {
                let a = full.extract_mesh_opts(&ExtractOptions {
                    edit_mask: Some(&full_mask),
                    min_obs_frames: 2,
                    method,
                    topology,
                    ..ExtractOptions::default()
                });
                let b = local.extract_mesh_opts(&ExtractOptions {
                    edit_mask: Some(&local_mask),
                    min_obs_frames: 2,
                    method,
                    topology,
                    ..ExtractOptions::default()
                });
                assert!(!a.vertices.is_empty());
                assert_eq!(a.vertices, b.vertices);
                assert_eq!(a.normals, b.normals);
                assert_eq!(a.colors, b.colors);
                assert_eq!(a.quality, b.quality);
                assert_eq!(a.stats, b.stats);
                assert_eq!(a.indices, b.indices);
                assert_eq!(a.quads, b.quads);
                for p in &a.vertices {
                    let p = p.map(f64::from);
                    assert_eq!(
                        full.sample_world_signed_mm(p),
                        local.sample_world_signed_mm(p)
                    );
                }
            }
        }
        let bytes = snapshot(&local);
        let restored = TsdfVolume::read_snapshot(bytes.as_slice()).unwrap();
        assert_eq!(snapshot(&restored), bytes);
        assert_eq!(restored.voxel_count(), local.voxel_count());
        assert_eq!(snapshot(&full), before);
        let empty = full.subset_for_support(&[]);
        assert_eq!(empty.voxel_count(), 0);
        assert!(empty.chunks.is_empty());
        assert!(empty.dirty_chunks.is_empty());
        assert!(empty.metric_noise_enabled());
    }
}
