use super::*;

#[cfg(target_os = "linux")]
#[test]
fn cold_blocks_are_private_and_lossless() {
    let dir = std::env::temp_dir().join(format!("cold-blocks-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let limit = (2 * size_of::<[Voxel; CHUNK_VOXELS]>()) as u64;
    let _guard = crate::ssd::test_workspace(&dir, limit);
    let mut source = TsdfVolume::new(1.0);
    source.integrate_colored_samples(
        &[[0., 0., 0., -0.0], [8., 0., 0., 0.25]],
        Some(&[[42, 1, 2], [5, 6, 7]]),
    );
    source.take_dirty_chunks();
    let bytes = snapshot(&source);
    let original = source.clone();
    source.spill_cold();
    assert!(source.chunks.values().all(|c| c.is_mapped()));
    assert!(crate::ssd::reserve(1).is_none());
    assert!(
        !original
            .chunks
            .values()
            .any(|c| c.retains_inline_allocation())
    );
    drop(original);
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 0);
    if let Ok(maps) = std::fs::read_to_string("/proc/self/maps") {
        let addr = source.chunks[&[0; 3]].as_ptr() as usize;
        let line = maps
            .lines()
            .find(|line| {
                let (lo, hi) = line
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .split_once('-')
                    .unwrap();
                (usize::from_str_radix(lo, 16).unwrap()..usize::from_str_radix(hi, 16).unwrap())
                    .contains(&addr)
            })
            .unwrap();
        assert!(
            line.contains(" r--") && line.contains("(deleted)"),
            "{line}"
        );
    }
    let mut branch = source.clone();
    branch.integrate_samples(&[[0., 0., 0., 0.125]]);
    assert_eq!(shared(&source, &branch), 1);
    assert!(branch.has_dirty_chunks());
    assert_eq!(snapshot(&source), bytes);
    drop(source);
    assert!(crate::ssd::reserve(1).is_none());
    drop(branch);
    // is_mapped() observes publication, not the writer dropping its last Arc.
    // Require the full quota back, but allow that batch to finish unwinding.
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while crate::ssd::reserve(limit).is_none() {
        assert!(std::time::Instant::now() < deadline, "cold batch retained SSD quota");
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    std::fs::remove_dir(dir).unwrap();
}

#[cfg(target_os = "linux")]
#[test]
fn cold_blocks_retry_after_io_error_and_quota_denial() {
    let dir = std::env::temp_dir().join(format!("cold-retry-{}", std::process::id()));
    let mut v = TsdfVolume::new(1.0);
    v.integrate_samples(&[[0., 0., 0., -0.125]]);
    let bytes = snapshot(&v);
    {
        let _guard = crate::ssd::test_workspace(&dir, 1);
        v.spill_cold();
        assert!(!v.chunks[&[0; 3]].is_mapped());
    }
    let _guard = crate::ssd::test_workspace(&dir, 1 << 20);
    v.spill_cold(); // non-existent directory
    assert!(!v.chunks[&[0; 3]].is_mapped());
    assert_eq!(snapshot(&v), bytes);
    std::fs::create_dir(&dir).unwrap();
    v.spill_cold();
    assert!(v.chunks[&[0; 3]].is_mapped());
    assert_eq!(snapshot(&v), bytes);
    std::fs::remove_dir(dir).unwrap();
}

#[cfg(target_os = "linux")]
#[test]
fn cold_blocks_only_evict_idle_after_integration() {
    let dir = std::env::temp_dir().join(format!("cold-idle-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = crate::ssd::test_workspace(&dir, 128 << 20);
    let mut v = TsdfVolume::new(1.0);
    let samples: Vec<_> = (0..1025)
        .map(|i| [(i * CHUNK_SIZE) as f32, 0., 0., 0.25])
        .collect();
    v.integrate_samples(&samples);
    assert!(!v.chunks[&[1, 0, 0]].is_mapped());
    for _ in 0..16 {
        v.integrate_samples(&samples[..1]);
    }
    assert!(!v.chunks[&[0; 3]].is_mapped());
    assert_eq!(v.chunks.values().filter(|c| c.is_mapped()).count(), 1024);
    assert_eq!(v.voxel_count(), samples.len());
    std::fs::remove_dir(dir).unwrap();
}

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
    source
        .chunks
        .get_mut(&[0, 0, 0])
        .unwrap()
        .write(source.frame_counter)[0]
        .synthetic = true;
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
