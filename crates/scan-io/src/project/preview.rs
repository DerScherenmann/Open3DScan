//! Bounded thumbnail input, not a validator. Never unpack a reconstruction, an
//! iteration archive, color keyframes or external dependencies to browse a file.
use super::{PROJECT_MAGIC, PROJECT_VERSION, ProjectNodeKind, read_u32, read_u64};
use std::io::{self, Read, Seek, SeekFrom};

pub struct Sample {
    pub positions: Vec<[f32; 3]>,
    pub count: usize,
    pub kind: ProjectNodeKind,
}

fn skip(r: &mut impl Seek, n: u64) -> io::Result<()> {
    r.seek(SeekFrom::Current(
        n.try_into().map_err(|_| io::ErrorKind::InvalidData)?,
    ))?;
    Ok(())
}
fn array(r: &mut (impl Read + Seek), bytes: u64) -> io::Result<()> {
    let n = read_u32(r)?;
    skip(r, u64::from(n) * bytes)
}
fn flag(r: &mut impl Read) -> io::Result<bool> {
    let mut b = [0];
    r.read_exact(&mut b)?;
    Ok(b[0] != 0)
}

/// Prefer a visible scan over a derived mesh (which may contain only markers).
/// Break ties using the active node, falling back to stored geometry.
/// Stop at the first iteration archive rather than parsing a second history codec.
pub fn sample(mut r: impl Read + Seek) -> io::Result<Option<Sample>> {
    let end = r.seek(SeekFrom::End(0))?;
    r.rewind()?;
    let mut magic = [0; 8];
    r.read_exact(&mut magic)?;
    let version = read_u32(&mut r)?;
    if &magic != PROJECT_MAGIC || !(1..=PROJECT_VERSION).contains(&version) {
        return Err(io::ErrorKind::InvalidData.into());
    }
    let nodes = read_u32(&mut r)?;
    let active = if version >= 2 { read_u64(&mut r)? } else { 0 };
    let mut best = None;
    for i in 0..nodes.min(64) {
        let id = read_u64(&mut r)?;
        array(&mut r, 1)?; // name
        let mut flags = [0; 4];
        r.read_exact(&mut flags)?;
        let kind = ProjectNodeKind::from_u8(flags[0]).ok_or(io::ErrorKind::InvalidData)?;
        skip(&mut r, 64)?; // local coordinates suffice for one part
        let count = u64::from(read_u32(&mut r)?);
        let offset = r.stream_position()?;
        if count * 12 > end.saturating_sub(offset) || offset > end {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
        if count > 0 && matches!(kind, ProjectNodeKind::PointCloud | ProjectNodeKind::Mesh) {
            let rank = (
                flags[1] != 0,
                kind == ProjectNodeKind::PointCloud,
                id == active,
            );
            if best.is_none_or(|(prev, _, _, _)| rank > prev) {
                best = Some((rank, offset, count, kind));
            }
            if rank == (true, true, true) {
                break;
            }
        }
        if i + 1 == nodes {
            break;
        }
        skip(&mut r, count * 12)?;
        for stride in [12, 3, 12] {
            array(&mut r, stride)?;
        } // normals, colors, faces
        if version >= 2 {
            array(&mut r, 8)?; // UV
            skip(&mut r, 4)?;
            array(&mut r, 29)?; // markers
            if flag(&mut r)? {
                array(&mut r, 4)?;
            }
            array(&mut r, 16)?;
        }
        if version >= 3 {
            let bytes = read_u64(&mut r)?;
            skip(&mut r, bytes)?;
            if flag(&mut r)? {
                array(&mut r, 4)?;
            }
            array(&mut r, 16)?;
        }
        if version >= 4 && read_u32(&mut r)? != 0 {
            break;
        }
    }
    let Some((_, offset, count, kind)) = best else {
        return Ok(None);
    };
    // Spread short contiguous reads across spatially ordered files. At most
    // 768 KiB of vertex input, independent of total point count.
    let mut positions = Vec::with_capacity(count.min(65536) as usize);
    // More spatial coverage for very large scans, where a single block
    // often describes just one line. Keep small reads sequential otherwise.
    let stride = if count > 1_000_000 { 16 } else { 64 };
    let blocks = count.min(65536).div_ceil(stride);
    let mut block = [0; 64 * 12];
    r.seek(SeekFrom::Start(offset))?;
    for i in 0..blocks {
        if count > 65536 {
            let first = i * (count - stride) / (blocks - 1);
            r.seek(SeekFrom::Start(offset + 12 * first))?;
        }
        let bytes = &mut block[..((count - stride * i).min(stride) * 12) as usize];
        r.read_exact(bytes)?;
        for xyz in bytes.as_chunks::<12>().0 {
            let p: [f32; 3] = std::array::from_fn(|j| {
                f32::from_le_bytes(xyz[4 * j..4 * j + 4].try_into().unwrap())
            });
            if p.iter().all(|v| v.is_finite()) {
                positions.push(p);
            }
        }
    }
    Ok((!positions.is_empty()).then_some(Sample {
        positions,
        count: count as usize,
        kind,
    }))
}
