use super::*;
use std::io::{self, Read, Write};
use scan_io::project::{PACKED_SOURCE_MAGIC, PACKED_SOURCE_LIMIT, RAW_SOURCE_LIMIT};

const MAX_EXPANDED: u64 = 16 * 1024 * 1024 * 1024;

fn invalid(s: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, s)
}
fn bytes<const N: usize>(r: &mut impl Read) -> io::Result<[u8; N]> {
    let mut b = [0; N];
    r.read_exact(&mut b)?;
    Ok(b)
}

pub(crate) fn encode_sources(sources: &[TsdfSource]) -> io::Result<Vec<u8>> {
    if sources.is_empty() {
        return Ok(Vec::new());
    }
    let mut out = Vec::new();
    write_sources(sources, &mut out)?;
    Ok(out)
}

/// Avoid a second multi-GiB raw buffer for sparse high-resolution scans.
pub(crate) fn freeze_sources(sources: &[TsdfSource]) -> io::Result<Vec<u8>> {
    let estimate = sources.iter().fold(0usize, |n, s| {
        n.saturating_add(s.volume.lock().unwrap_or_else(|e|e.into_inner()).chunk_bytes())
            .saturating_add(s.support.len().saturating_mul(24))
    });
    if estimate < RAW_SOURCE_LIMIT / 2 {
        return encode_sources(sources);
    }
    compress_sources(sources)
}

fn compress_sources(sources: &[TsdfSource]) -> io::Result<Vec<u8>> {
    let mut header = PACKED_SOURCE_MAGIC.to_vec();
    header.extend_from_slice(&0u64.to_le_bytes());
    let mut z = flate2::write::ZlibEncoder::new(header, flate2::Compression::fast());
    let mut writer = io::BufWriter::with_capacity(128 * 1024, &mut z);
    write_sources(sources, &mut writer)?;
    writer.flush()?;
    drop(writer);
    let len = z.total_in();
    let mut out = z.finish()?;
    if len > MAX_EXPANDED || out.len() > PACKED_SOURCE_LIMIT {
        return Err(io::Error::other(format!("TSDF archive too large: {len} bytes, {} compressed", out.len())));
    }
    out[8..16].copy_from_slice(&len.to_le_bytes());
    Ok(out)
}

fn write_sources(sources: &[TsdfSource], mut out: impl Write) -> io::Result<()> {
    out.write_all(b"SCNSRC01")?;
    write_bindings(sources, None, out)
}

/// A point-cloud branch usually needs different support and pose but shares
/// its TSDF. After timeline seek the old volume must be stored independently.
pub(crate) fn write_original_sources(
    sources: &[TsdfSource], current: &[TsdfSource], out: impl Write,
) -> io::Result<()> {
    write_bindings(sources, Some(current), out)
}

// SCNSRC01 provenance tags: 0 unknown/import, 1 original, 2 smoothing v1.
// A new tag (not an optional trailer) makes old readers fail closed.
impl Smoothing {
    fn validate(&self) -> io::Result<()> {
        let f = self.recipe;
        if self.source.0 == 0 || self.parent_origin.0 == 0 || self.input_sha256 == [0; 32]
            || ![f.flat, f.round, f.edge, f.detail, f.anchor].iter().all(|v| (0.0..=1.).contains(v))
            || !(0.001..=1.).contains(&f.limit_mm)
        {
            return Err(invalid("invalid smoothing provenance"));
        }
        Ok(())
    }

    fn write(&self, out: &mut impl Write) -> io::Result<()> {
        self.validate()?;
        for id in [self.source.0, self.revision, self.parent_origin.0] {
            out.write_all(&id.to_le_bytes())?;
        }
        out.write_all(&self.input_sha256)?;
        let f = self.recipe;
        for value in [f.flat, f.round, f.edge, f.detail, f.anchor, f.limit_mm] {
            out.write_all(&value.to_le_bytes())?;
        }
        Ok(())
    }

    fn read(r: &mut impl Read) -> io::Result<Self> {
        let record = Self {
            source: SceneNodeId(u64::from_le_bytes(bytes(r)?)),
            revision: u64::from_le_bytes(bytes(r)?),
            parent_origin: SceneNodeId(u64::from_le_bytes(bytes(r)?)),
            input_sha256: bytes(r)?,
            recipe: scan_api::FusionRecipe {
                flat: f32::from_le_bytes(bytes(r)?),
                round: f32::from_le_bytes(bytes(r)?),
                edge: f32::from_le_bytes(bytes(r)?),
                detail: f32::from_le_bytes(bytes(r)?),
                anchor: f32::from_le_bytes(bytes(r)?),
                limit_mm: f32::from_le_bytes(bytes(r)?),
            },
        };
        record.validate()?;
        Ok(record)
    }
}

fn write_bindings(sources: &[TsdfSource], current: Option<&[TsdfSource]>, mut out: impl Write) -> io::Result<()> {
    out.write_all(&(sources.len() as u32).to_le_bytes())?;
    for s in sources {
        if s.support.len() != s.owners.len() {
            return Err(invalid("source support length mismatch"));
        }
        out.write_all(&s.origin.0.to_le_bytes())?;
        match (s.original, s.smoothing) {
            (true, Some(_)) => return Err(invalid("original field with smoothing history")),
            (false, Some(history)) => {
                out.write_all(&[2])?;
                history.write(&mut out)?;
            }
            (_, None) => out.write_all(&[u8::from(s.original)])?,
        }
        for f in s.pose.r.iter().flatten().chain(&s.pose.t) {
            out.write_all(&f.to_le_bytes())?;
        }
        out.write_all(&(s.support.len() as u64).to_le_bytes())?;
        for (p, owner) in s.support.iter().zip(&s.owners) {
            for f in p.iter().chain(owner) {
                out.write_all(&f.to_le_bytes())?;
            }
        }
        let volume = s.volume.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(current) = current {
            let shared = current.iter().position(|c| c.origin == s.origin && Arc::ptr_eq(&c.volume, &s.volume));
            out.write_all(&[u8::from(volume.metric_noise_enabled())])?;
            out.write_all(&shared.map_or(u64::MAX, |i| i as u64).to_le_bytes())?;
            if shared.is_some() {
                continue;
            }
        }
        volume.write_snapshot(&mut out)?;
    }
    Ok(())
}

pub(crate) fn decode_sources(data: &[u8]) -> io::Result<Vec<TsdfSource>> {
    if data.is_empty() {
        return Ok(Vec::new());
    }
    if let Some(mut payload) = data.strip_prefix(PACKED_SOURCE_MAGIC) {
        let len = u64::from_le_bytes(bytes(&mut payload)?);
        if len > MAX_EXPANDED || data.len() > PACKED_SOURCE_LIMIT {
            return Err(invalid("oversize compressed TSDF snapshot"));
        }
        let mut reader = io::BufReader::new(flate2::bufread::ZlibDecoder::new(payload));
        let sources = read_sources((&mut reader).take(len))?;
        if reader.read(&mut [0])? != 0 || !reader.get_ref().get_ref().is_empty() {
            return Err(invalid("trailing compressed TSDF data"));
        }
        return Ok(sources);
    }
    read_sources(data.take(data.len() as u64))
}

fn read_sources(mut r: io::Take<impl Read>) -> io::Result<Vec<TsdfSource>> {
    if &bytes::<8>(&mut r)? != b"SCNSRC01" {
        return Err(invalid("unsupported reconstruction payload"));
    }
    read_bindings(r, None)
}

pub(crate) fn read_original_sources(data: &[u8], current: &[TsdfSource]) -> io::Result<Vec<TsdfSource>> {
    read_bindings(data.take(data.len() as u64), Some(current))
}

fn read_bindings(mut r: io::Take<impl Read>, current: Option<&[TsdfSource]>) -> io::Result<Vec<TsdfSource>> {
    let count = u32::from_le_bytes(bytes(&mut r)?);
    let mut sources = Vec::new();
    for _ in 0..count {
        let origin = SceneNodeId(u64::from_le_bytes(bytes(&mut r)?));
        let (original, smoothing) = match bytes::<1>(&mut r)?[0] {
            0 => (false, None),
            1 => (true, None),
            2 => (false, Some(Smoothing::read(&mut r)?)),
            _ => return Err(invalid("invalid source provenance")),
        };
        let mut pose = Pose3::identity();
        for f in pose.r.iter_mut().flatten().chain(&mut pose.t) {
            *f = f64::from_le_bytes(bytes(&mut r)?);
            if !f.is_finite() {
                return Err(invalid("invalid source pose"));
            }
        }
        // inverse() assumes SE(3), not a general affine matrix.
        for i in 0..3 {
            for j in 0..3 {
                let dot: f64 = (0..3).map(|k| pose.r[i][k] * pose.r[j][k]).sum();
                if (dot - if i == j { 1.0 } else { 0.0 }).abs() > 1e-5 {
                    return Err(invalid("non-rigid source pose"));
                }
            }
        }
        let r0 = pose.r[0];
        let r1 = pose.r[1];
        let r2 = pose.r[2];
        let det = r0[0] * (r1[1] * r2[2] - r1[2] * r2[1]) - r0[1] * (r1[0] * r2[2] - r1[2] * r2[0])
            + r0[2] * (r1[0] * r2[1] - r1[1] * r2[0]);
        if (det - 1.0).abs() > 1e-5 {
            return Err(invalid("improper source rotation"));
        }
        let n = u64::from_le_bytes(bytes(&mut r)?);
        if n > r.limit() / 24 {
            return Err(invalid("truncated source support"));
        }
        let mut support = Vec::new();
        let mut owners = Vec::new();
        for _ in 0..n {
            let mut p = [0.0; 3];
            let mut owner = [0.0; 3];
            for f in p.iter_mut().chain(&mut owner) {
                *f = f32::from_le_bytes(bytes(&mut r)?);
                if !f.is_finite() {
                    return Err(invalid("invalid source support"));
                }
            }
            support.push(p);
            owners.push(owner);
        }
        let volume = if let Some(current) = current {
            let noise = bytes::<1>(&mut r)?[0];
            if noise > 1 { return Err(invalid("invalid source noise policy")); }
            let index = u64::from_le_bytes(bytes(&mut r)?);
            let volume = if index == u64::MAX {
                Arc::new(Mutex::new(TsdfVolume::read_snapshot(&mut r)?))
            } else {
                usize::try_from(index).ok().and_then(|i| current.get(i))
                    .filter(|s| s.origin == origin && s.original == original && s.smoothing == smoothing)
                    .ok_or_else(|| invalid("invalid source reference"))?.volume.clone()
            };
            volume.lock().unwrap().set_metric_noise(noise == 1);
            volume
        } else {
            Arc::new(Mutex::new(TsdfVolume::read_snapshot(&mut r)?))
        };
        sources.push(TsdfSource {
            origin,
            original,
            smoothing,
            pose,
            support,
            owners,
            volume,
        });
    }
    if r.limit() != 0 {
        return Err(invalid("trailing reconstruction data"));
    }
    Ok(sources)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sha2::{Digest, Sha256};

    #[test]
    fn reconstruction_roundtrips_retained_volume_snapshot_and_source_metadata() {
        let mut volume = TsdfVolume::new(1.0);
        let points = [[1.0, 2.0, 3.0]];
        let normals = [[0.0, 0.0, 1.0]];
        volume.integrate_points(&points, &normals, None, &Pose3::identity());
        let voxel_count = volume.voxel_count();
        let mut pose = Pose3::identity();
        pose.t = [4.0, 5.0, 6.0];
        let source = TsdfSource {
            origin: SceneNodeId(41),
            volume: Arc::new(Mutex::new(volume)),
            pose,
            support: vec![[1.0, 2.0, 3.0]],
            owners: vec![[5.0, 7.0, 9.0]],
            original: true,
            smoothing: None,
        };

        let raw = encode_sources(std::slice::from_ref(&source)).unwrap();
        let packed = compress_sources(&[source]).unwrap();
        let restored = decode_sources(&packed).unwrap();
        assert_eq!(encode_sources(&restored).unwrap(), raw);
        let mut invalid_length = packed.clone();
        invalid_length[8..16].copy_from_slice(&u64::MAX.to_le_bytes());
        assert!(decode_sources(&invalid_length).is_err());
        let mut trailing = packed;
        trailing.push(0);
        assert!(decode_sources(&trailing).is_err());
        assert_eq!(restored.len(), 1);
        let restored = &restored[0];
        assert_eq!(restored.origin, SceneNodeId(41));
        assert!(restored.original);
        assert_eq!(restored.pose.t, [4.0, 5.0, 6.0]);
        assert_eq!(restored.support, vec![[1.0, 2.0, 3.0]]);
        assert_eq!(restored.owners, vec![[5.0, 7.0, 9.0]]);
        assert_eq!(
            restored
                .volume
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .voxel_count(),
            voxel_count
        );
    }

    #[test]
    fn reconstruction_rejects_reflections_as_nonrigid_scan_poses() {
        let mut pose = Pose3::identity();
        pose.r[0][0] = -1.0;
        let source = TsdfSource {
            origin: SceneNodeId(1),
            volume: Arc::new(Mutex::new(TsdfVolume::new(1.0))),
            pose,
            support: vec![],
            owners: vec![],
            original: true,
            smoothing: None,
        };
        let bytes = encode_sources(&[source]).unwrap();
        assert!(
            decode_sources(&bytes).is_err(),
            "reflection is not an SE(3) scan alignment"
        );
    }

    #[test]
    fn frozen_snapshot_is_independent_of_later_volume_pose_and_support_mutation() {
        let volume = Arc::new(Mutex::new(TsdfVolume::new(1.0)));
        let mut source = TsdfSource {
            origin: SceneNodeId(7),
            volume: volume.clone(),
            pose: Pose3::identity(),
            support: vec![[1.0, 2.0, 3.0]],
            owners: vec![[1.0, 2.0, 3.0]],
            original: true,
            smoothing: None,
        };
        volume.lock().unwrap().integrate_points(
            &[[1.0, 2.0, 3.0]],
            &[[0.0, 0.0, 1.0]],
            None,
            &Pose3::identity(),
        );
        let frozen = encode_sources(&[source.clone()]).unwrap();
        let frozen_hash: [u8; 32] = Sha256::digest(&frozen).into();
        source.pose.t = [99.0, 98.0, 97.0];
        source.support.clear();
        source.owners.clear();
        volume.lock().unwrap().integrate_points(
            &[[8.0, 9.0, 10.0]],
            &[[0.0, 1.0, 0.0]],
            None,
            &Pose3::identity(),
        );
        let decoded = decode_sources(&frozen).unwrap();
        assert_eq!(Sha256::digest(&frozen).as_slice(), frozen_hash);
        assert_eq!(decoded[0].pose.t, [0.0, 0.0, 0.0]);
        assert_eq!(decoded[0].support, vec![[1.0, 2.0, 3.0]]);
        assert_ne!(
            decoded[0].volume.lock().unwrap().voxel_count(),
            volume.lock().unwrap().voxel_count()
        );
    }
}
