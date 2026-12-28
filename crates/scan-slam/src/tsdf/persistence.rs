//! Versioned, lossless snapshots. No derived surface or floating-point re-fusion.
use super::*;
use std::io::{self, Read, Write};

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}
fn bytes<const N: usize>(r: &mut impl Read) -> io::Result<[u8; N]> {
    let mut b = [0; N];
    r.read_exact(&mut b)?;
    Ok(b)
}
fn u32le(r: &mut impl Read) -> io::Result<u32> {
    Ok(u32::from_le_bytes(bytes(r)?))
}
fn f32le(r: &mut impl Read) -> io::Result<f32> {
    Ok(f32::from_le_bytes(bytes(r)?))
}
fn key(r: &mut impl Read) -> io::Result<[i32; 3]> {
    Ok([
        i32::from_le_bytes(bytes(r)?),
        i32::from_le_bytes(bytes(r)?),
        i32::from_le_bytes(bytes(r)?),
    ])
}

impl TsdfVolume {
    /// Write every allocated voxel and quality field, frame clock and dirty state.
    /// Keys are sorted, so unchanged volumes produce byte-identical snapshots.
    pub fn write_snapshot(&self, mut w: impl Write) -> io::Result<()> {
        w.write_all(b"TSDFRAW1")?;
        w.write_all(&self.voxel_size_mm.to_le_bytes())?;
        w.write_all(&self.trunc_dist_mm.to_le_bytes())?;
        w.write_all(&self.frame_counter.to_le_bytes())?;
        w.write_all(&(self.voxel_count as u64).to_le_bytes())?;
        w.write_all(&(self.chunks.len() as u32).to_le_bytes())?;
        let mut keys: Vec<_> = self.chunks.keys().copied().collect();
        keys.sort_unstable();
        for k in keys {
            for v in k {
                w.write_all(&v.to_le_bytes())?;
            }
            for v in self.chunks[&k].iter() {
                for f in [
                    v.sdf,
                    v.weight,
                    v.residual_ema,
                    v.rgb[0],
                    v.rgb[1],
                    v.rgb[2],
                ] {
                    w.write_all(&f.to_le_bytes())?;
                }
                w.write_all(&v.last_seen.to_le_bytes())?;
                w.write_all(&v.obs_frames.to_le_bytes())?;
                w.write_all(&v.view_mask.to_le_bytes())?;
                w.write_all(&[u8::from(v.synthetic)])?;
            }
        }
        let mut dirty: Vec<_> = self.dirty_chunks.iter().copied().collect();
        dirty.sort_unstable();
        w.write_all(&(dirty.len() as u32).to_le_bytes())?;
        for k in dirty {
            for v in k {
                w.write_all(&v.to_le_bytes())?;
            }
        }
        Ok(())
    }

    /// Restore the original grid without integrating derived cloud points.
    pub fn read_snapshot(mut r: impl Read) -> io::Result<Self> {
        if &bytes::<8>(&mut r)? != b"TSDFRAW1" {
            return Err(invalid("unsupported TSDF snapshot"));
        }
        let voxel = f32le(&mut r)?;
        let trunc = f32le(&mut r)?;
        if !voxel.is_finite() || voxel < 0.02 || !trunc.is_finite() || trunc <= 0.0 {
            return Err(invalid("invalid TSDF dimensions"));
        }
        let mut volume = Self::new(voxel);
        volume.trunc_dist_mm = trunc;
        volume.frame_counter = u32le(&mut r)?;
        let count = u64::from_le_bytes(bytes(&mut r)?);
        let chunks = u32le(&mut r)?;
        if count > u64::from(chunks) * CHUNK_VOXELS as u64 {
            return Err(invalid("invalid TSDF voxel count"));
        }
        volume.voxel_count = usize::try_from(count).map_err(|_| invalid("TSDF too large"))?;
        let mut observed = 0u64;
        for _ in 0..chunks {
            let k = key(&mut r)?;
            let mut chunk = [Voxel::default(); CHUNK_VOXELS];
            for v in chunk.iter_mut() {
                v.sdf = f32le(&mut r)?;
                v.weight = f32le(&mut r)?;
                v.residual_ema = f32le(&mut r)?;
                v.rgb = [f32le(&mut r)?, f32le(&mut r)?, f32le(&mut r)?];
                v.last_seen = u32le(&mut r)?;
                v.obs_frames = u16::from_le_bytes(bytes(&mut r)?);
                v.view_mask = u32le(&mut r)?;
                let flag = bytes::<1>(&mut r)?[0];
                if flag > 1
                    || ![
                        v.sdf,
                        v.weight,
                        v.residual_ema,
                        v.rgb[0],
                        v.rgb[1],
                        v.rgb[2],
                    ]
                    .iter()
                    .all(|f| f.is_finite())
                {
                    return Err(invalid("invalid TSDF voxel"));
                }
                if v.weight < 0.0 || v.residual_ema < 0.0 || !(-1.0..=1.0).contains(&v.sdf) {
                    return Err(invalid("invalid TSDF voxel range"));
                }
                observed += u64::from(v.weight > 0.0);
                v.synthetic = flag != 0;
            }
            if volume.chunks.insert(k, Chunk::new(chunk)).is_some() {
                return Err(invalid("duplicate TSDF chunk"));
            }
        }
        if observed != count {
            return Err(invalid("inconsistent TSDF voxel count"));
        }
        let dirty = u32le(&mut r)?;
        for _ in 0..dirty {
            let k = key(&mut r)?;
            // Dirty extraction chunks also include unallocated neighbors of an
            // updated voxel, and chunks removed by pruning. Preserve them too.
            if !volume.dirty_chunks.insert(k) {
                return Err(invalid("duplicate dirty TSDF chunk"));
            }
        }
        Ok(volume)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snapshot(volume: &TsdfVolume) -> Vec<u8> {
        let mut bytes = Vec::new();
        volume.write_snapshot(&mut bytes).unwrap();
        bytes
    }

    #[test]
    fn snapshot_preserves_all_fields_and_unallocated_dirty_neighbors() {
        let mut volume = TsdfVolume::new(0.125);
        volume.trunc_dist_mm = 0.75;
        volume.frame_counter = 123;
        volume.insert_voxel(
            [0, 0, 0],
            Voxel {
                sdf: -0.375,
                weight: 7.25,
                residual_ema: 0.125,
                rgb: [13.5, 88.25, 255.0],
                last_seen: 121,
                obs_frames: 17,
                view_mask: 0x80000005,
                synthetic: true,
                reserved: 0,
            },
        );
        // Surface extraction invalidates neighboring chunks even when they have
        // no allocated voxels. Those keys are valid dirty state, not corruption.
        volume.mark_voxel_dirty([0, 0, 0]);
        let original = snapshot(&volume);
        let restored = TsdfVolume::read_snapshot(original.as_slice()).unwrap();
        assert_eq!(snapshot(&restored), original);
        assert_eq!(restored.voxel_count(), 1);
        assert_eq!(restored.dirty_chunks, volume.dirty_chunks);
    }

    #[test]
    fn snapshot_rejects_inconsistent_observed_voxel_count() {
        let mut volume = TsdfVolume::new(1.0);
        volume.insert_voxel(
            [1, 2, 3],
            Voxel {
                weight: 1.0,
                ..Voxel::default()
            },
        );
        let mut data = snapshot(&volume);
        // Header: magic, voxel size, truncation, frame clock, observed count.
        data[20..28].copy_from_slice(&0u64.to_le_bytes());
        assert!(TsdfVolume::read_snapshot(data.as_slice()).is_err());
    }

    #[test]
    fn snapshot_rejects_truncation_and_invalid_voxel_values() {
        let mut volume = TsdfVolume::new(1.0);
        volume.insert_voxel(
            [1, 2, 3],
            Voxel {
                weight: 1.0,
                ..Voxel::default()
            },
        );
        let data = snapshot(&volume);
        for len in [0, 8, 24, data.len() - 1] {
            assert!(TsdfVolume::read_snapshot(&data[..len]).is_err());
        }
        let mut invalid = volume.clone();
        invalid.voxel_mut([1, 2, 3]).weight = -1.0;
        assert!(TsdfVolume::read_snapshot(snapshot(&invalid).as_slice()).is_err());
    }
}
