//! Versioned outer envelope for the opaque reconstruction field. Legacy fields
//! pass through unchanged. No editable IDs, file paths or recursive projects.
use super::*;
use sha2::{Digest, Sha256};
use std::io::{self, Error, ErrorKind, Read};

const MAGIC: &[u8; 8] = b"SCNBASE1";
const HEADER: usize = MAGIC.len() + 32;

fn invalid() -> Error {
    Error::new(ErrorKind::InvalidData, "Invalid original cloud")
}

fn read<const N: usize>(data: &mut &[u8]) -> io::Result<[u8; N]> {
    let mut bytes = [0; N];
    data.read_exact(&mut bytes)?;
    Ok(bytes)
}

fn number(data: &mut &[u8]) -> io::Result<f32> {
    Ok(f32::from_le_bytes(read(data)?))
}

fn vector<const N: usize>(data: &mut &[u8]) -> io::Result<[f32; N]> {
    let mut result = [0.; N];
    for value in &mut result {
        *value = number(data)?;
    }
    Ok(result)
}

fn length(data: &mut &[u8]) -> io::Result<usize> {
    usize::try_from(u64::from_le_bytes(read(data)?)).map_err(|_| invalid())
}

fn flag(data: &mut &[u8]) -> io::Result<bool> {
    match read(data)? {
        [0] => Ok(false),
        [1] => Ok(true),
        _ => Err(invalid()),
    }
}

impl Original {
    pub(in crate::ops) fn encode(
        &self,
        id: SceneNodeId,
        current: &[TsdfSource],
        working: &[u8],
        same: bool,
    ) -> io::Result<Vec<u8>> {
        let c = &self.cloud;
        let count = c.positions.len();
        let normals = !c.normals.is_empty();
        let colors = !c.colors_rgba.is_empty();
        if count == 0
            || !c.point_spacing_mm.is_finite()
            || c.point_spacing_mm < 0.
            || !self.transform.iter().flatten().all(|f| f.is_finite())
            || (normals && c.normals.len() != count)
            || (colors && c.colors_rgba.len() != count)
            || c.quality.as_ref().is_some_and(|q| q.len() != count)
            || c.deviation_mm.as_ref().is_some_and(|d| d.len() != count)
        {
            return Err(invalid());
        }
        let mut out = if same { b"SCNSAME1" } else { MAGIC }.to_vec();
        out.resize(HEADER, 0);
        out.extend(id.0.to_le_bytes());
        out.extend((working.len() as u64).to_le_bytes());
        out.extend_from_slice(working);
        out.extend(
            [
                self.from_scan,
                normals,
                colors,
                c.quality.is_some(),
                c.deviation_mm.is_some(),
            ]
            .map(u8::from),
        );
        for f in self.transform.iter().flatten().chain([&c.point_spacing_mm]) {
            out.extend(f.to_le_bytes());
        }
        out.extend((count as u64).to_le_bytes());
        for (i, p) in c.positions.iter().enumerate() {
            for f in p {
                out.extend(f.to_le_bytes());
            }
            if normals {
                for f in c.normals[i] {
                    out.extend(f.to_le_bytes());
                }
            }
            if colors {
                out.extend(c.colors_rgba[i]);
            }
            if let Some(q) = &c.quality {
                out.extend(q[i].to_le_bytes());
            }
            if let Some(d) = &c.deviation_mm {
                out.extend(d[i].to_le_bytes());
            }
        }
        out.extend((c.markers.len() as u64).to_le_bytes());
        for m in &c.markers {
            for f in m
                .image_uv
                .iter()
                .chain(&m.position_mm)
                .chain(&m.normal)
                .chain(&m.curvature)
                .chain([&m.distance_mm, &m.diameter_mm])
            {
                out.extend(f.to_le_bytes());
            }
            out.push(u8::from(m.visible));
        }
        sources::write_original_sources(&self.sources, current, &mut out)?;
        let mut hasher = Sha256::new();
        if same {
            hasher.update(b"SCNSAME1");
        }
        let hash = hasher.chain_update(&out[HEADER..]).finalize();
        out[MAGIC.len()..HEADER].copy_from_slice(&hash);
        Ok(out)
    }

    pub(in crate::ops) fn split(
        id: SceneNodeId,
        data: &[u8],
    ) -> io::Result<(&[u8], Option<&[u8]>)> {
        let mut hasher = Sha256::new();
        let mut body = if let Some(body) = data.strip_prefix(b"SCNSAME1") {
            hasher.update(b"SCNSAME1");
            body
        } else if let Some(body) = data.strip_prefix(MAGIC) {
            body
        } else {
            return Ok((data, None));
        };
        let digest = read::<32>(&mut body)?;
        if hasher.chain_update(body).finalize()[..] != digest
            || u64::from_le_bytes(read(&mut body)?) != id.0
        {
            return Err(invalid());
        }
        let n = length(&mut body)?;
        let (working, original) = body.split_at_checked(n).ok_or_else(invalid)?;
        Ok((working, Some(original)))
    }

    pub(in crate::ops) fn decode(
        mut data: &[u8],
        current: &[TsdfSource],
        revision: u64,
    ) -> io::Result<Self> {
        let from_scan = flag(&mut data)?;
        let normals = flag(&mut data)?;
        let colors = flag(&mut data)?;
        let quality = flag(&mut data)?;
        let deviation = flag(&mut data)?;
        let mut transform = [[0.; 4]; 4];
        for row in &mut transform {
            *row = vector(&mut data)?;
        }
        let spacing = number(&mut data)?;
        let count = length(&mut data)?;
        let stride = 12
            + 12 * normals as usize
            + 4 * (colors as usize + quality as usize + deviation as usize);
        if count == 0
            || count > data.len() / stride
            || !spacing.is_finite()
            || spacing < 0.
            || !transform.iter().flatten().all(|f| f.is_finite())
        {
            return Err(invalid());
        }
        let mut c = PointCloudBuffer {
            positions: Vec::with_capacity(count),
            normals: Vec::with_capacity(if normals { count } else { 0 }),
            colors_rgba: Vec::with_capacity(if colors { count } else { 0 }),
            quality: quality.then(|| Vec::with_capacity(count)),
            deviation_mm: deviation.then(|| Vec::with_capacity(count)),
            point_spacing_mm: spacing,
            revision,
            ..Default::default()
        };
        for _ in 0..count {
            c.positions.push(vector(&mut data)?);
            if normals {
                c.normals.push(vector(&mut data)?);
            }
            if colors {
                c.colors_rgba.push(read(&mut data)?);
            }
            if let Some(q) = &mut c.quality {
                q.push(number(&mut data)?);
            }
            if let Some(d) = &mut c.deviation_mm {
                d.push(number(&mut data)?);
            }
        }
        for _ in 0..length(&mut data)? {
            c.markers.push(DetectedMarker {
                image_uv: vector(&mut data)?,
                position_mm: vector(&mut data)?,
                normal: vector(&mut data)?,
                curvature: vector(&mut data)?,
                distance_mm: number(&mut data)?,
                diameter_mm: number(&mut data)?,
                visible: flag(&mut data)?,
            });
        }
        let sources = sources::read_original_sources(data, current)?;
        Ok(Self {
            bounds: compute_bounds(&c.positions),
            cloud: Arc::new(c),
            transform,
            from_scan,
            implicit_owner: None,
            sources: Arc::new(sources),
        })
    }
}
