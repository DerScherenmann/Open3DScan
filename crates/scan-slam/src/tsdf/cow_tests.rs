use super::*;

fn snapshot(volume: &TsdfVolume) -> Vec<u8> {
    let mut bytes = Vec::new();
    volume.write_snapshot(&mut bytes).unwrap();
    bytes
}

fn shared(a: &TsdfVolume, b: &TsdfVolume) -> usize {
    a.chunks
        .iter()
        .filter(|(k, c)| {
            b.chunks
                .get(*k)
                .is_some_and(|other| std::ptr::eq(c.as_ref(), other.as_ref()))
        })
        .count()
}

#[test]
fn continuation_shares_payload_until_first_write() {
    let mut source = TsdfVolume::new(1.0);
    let samples: Vec<_> = (-64..64)
        .map(|i| [(i * CHUNK_SIZE) as f32, 0., 0., 0.25])
        .collect();
    source.integrate_samples(&samples);
    let bytes = snapshot(&source);
    let mut independent = TsdfVolume::read_snapshot(&bytes[..]).unwrap();
    let mut branch = source.clone();
    assert_eq!(snapshot(&branch), bytes);
    let before = shared(&source, &branch);
    assert_eq!(before, 128);
    for volume in [&mut branch, &mut independent] {
        volume.take_dirty_chunks();
        volume.integrate_samples(&[[-1., 0., 0., 0.5], [-8., 0., 0., -0.5], [0., 0., 0., 2.]]);
    }
    let after = shared(&source, &branch);
    let size = std::mem::size_of::<[Voxel; CHUNK_VOXELS]>();
    eprintln!(
        "shared chunks {before} -> {after}; shared payload {} -> {} bytes",
        before * size,
        after * size
    );
    assert_eq!(after, 127);
    assert_eq!(snapshot(&branch), snapshot(&independent));
    assert_eq!(snapshot(&source), bytes);
}

#[test]
fn cleanup_and_union_only_detach_modified_blocks() {
    let mut source = TsdfVolume::new(1.0);
    source.integrate_samples(&[[0., 0., 0., 0.25], [8., 0., 0., 0.25]]);
    Arc::make_mut(source.chunks.get_mut(&[0, 0, 0]).unwrap())[0].synthetic = true;
    let bytes = snapshot(&source);
    let mut branch = source.union_subsets(&source).unwrap();
    assert_eq!(shared(&source, &branch), 2);
    branch.clear_stale_synthetic_voxels([8.5, 0.5, 0.5], 2., None);
    assert_eq!(shared(&source, &branch), 2);
    branch.clear_stale_synthetic_voxels([0.5; 3], 2., None);
    assert_eq!(shared(&source, &branch), 1);
    assert_eq!(branch.voxel_count, 1);
    assert_eq!(branch.prune_noise_voxels(2., 0), 1);
    assert_eq!(snapshot(&source), bytes);
}
