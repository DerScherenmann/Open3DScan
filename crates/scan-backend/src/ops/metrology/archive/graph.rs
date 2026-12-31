//! Versioned graph within the existing bounded, checksummed measurement trailer.
//! A legacy report starts with a node ID, never the reserved u64::MAX.
use super::{MAX_CYLINDER_BYTES, Report, SceneNodeId, decode, encode, take};
use scan_api::{
    AppStateSnapshot, AxisConstraint::*, DatumId, DatumPlane, DatumProvenance, FreeCylinderFit,
};
use std::collections::HashSet;

const MAGIC: &[u8] = b"\xff\xff\xff\xff\xff\xff\xff\xffDAT2";

pub(crate) fn encode_graph(s: &AppStateSnapshot) -> Result<Vec<u8>, String> {
    let base = encode(&s.cylinder_measurements)?;
    if s.datum_high_water == 0
        && s.cylinder_measurements
            .iter()
            .all(|r| r.axis_constraint.is_none() && !r.needs_recompute)
    {
        return Ok(base);
    }
    let mut out = MAGIC.to_vec();
    out.extend(s.datum_high_water.to_le_bytes());
    out.extend((s.datums.len() as u32).to_le_bytes());
    for d in &s.datums {
        if out.len() + d.name.len() + 180 + 4 * d.used.len() > MAX_CYLINDER_BYTES {
            return Err("Messarchiv zu groß".into());
        }
        for v in [d.id.0, d.node.0, d.source_revision, d.geometry_revision] {
            out.extend(v.to_le_bytes());
        }
        out.extend(d.geometry_sha256);
        out.push(d.needs_recompute as u8);
        for v in d.point.into_iter().chain(d.normal) {
            out.extend(v.to_le_bytes());
        }
        match d.provenance {
            DatumProvenance::Manual => out.push(0),
            DatumProvenance::FittedFromSeed { seed_mm } => {
                out.push(1);
                for v in seed_mm {
                    out.extend(v.to_le_bytes());
                }
            }
        }
        out.extend((d.name.len() as u32).to_le_bytes());
        out.extend(d.name.as_bytes());
        out.extend(d.rms_mm.to_le_bytes());
        out.extend((d.used.len() as u32).to_le_bytes());
        for i in d.used.iter() {
            out.extend(i.to_le_bytes());
        }
    }
    out.extend((base.len() as u32).to_le_bytes());
    if out.len() + base.len() > MAX_CYLINDER_BYTES {
        return Err("Messarchiv zu groß".into());
    }
    out.extend(base);
    for r in &s.cylinder_measurements {
        out.push(r.needs_recompute as u8);
        match r.axis_constraint {
            None => {
                out.push(0);
                continue;
            }
            Some(PerpendicularToDatum(id)) => {
                out.push(1);
                out.extend(id.0.to_le_bytes());
            }
            Some(WorldAxis(axis)) => out.extend([3, axis]),
            Some(ParallelToMeasurement { report_index }) => {
                out.push(2);
                out.extend((report_index as u64).to_le_bytes());
            }
        }
        let f = r.free_fit.ok_or("Freier Vergleich fehlt")?;
        for v in f
            .center_mm
            .into_iter()
            .chain(f.axis)
            .chain([f.radius_mm, f.rms_mm])
        {
            out.extend(v.to_le_bytes());
        }
    }
    if out.len() > MAX_CYLINDER_BYTES {
        return Err("Messarchiv zu groß".into());
    }
    Ok(out)
}

fn integer(data: &mut &[u8]) -> Result<u64, String> {
    Ok(u64::from_le_bytes(take(data)?))
}
fn count(data: &mut &[u8]) -> Result<usize, String> {
    Ok(u32::from_le_bytes(take(data)?) as usize)
}
fn flag(data: &mut &[u8]) -> Result<bool, String> {
    match take(data)? {
        [0] => Ok(false),
        [1] => Ok(true),
        _ => Err("Ungültiges Flag".into()),
    }
}
fn real(data: &mut &[u8]) -> Result<f64, String> {
    let v = f64::from_le_bytes(take(data)?);
    if !v.is_finite() {
        return Err("Ungültige Koordinate".into());
    }
    Ok(v)
}
fn vec3(data: &mut &[u8]) -> Result<[f64; 3], String> {
    Ok([real(data)?, real(data)?, real(data)?])
}
fn unit(data: &mut &[u8]) -> Result<[f64; 3], String> {
    let a = vec3(data)?;
    if (a[0].hypot(a[1]).hypot(a[2]) - 1.).abs() > 1e-6 {
        return Err("Ungültige Richtung".into());
    }
    Ok(a)
}
fn block<'a>(data: &mut &'a [u8]) -> Result<&'a [u8], String> {
    let n = count(data)?;
    let (a, b) = data.split_at_checked(n).ok_or("Messarchiv unvollständig")?;
    *data = b;
    Ok(a)
}

type Graph = (u64, Vec<DatumPlane>, Vec<Report>);
pub(crate) fn decode_graph(bytes: &[u8]) -> Result<Graph, String> {
    let Some(mut data) = bytes.strip_prefix(MAGIC) else {
        return Ok((0, vec![], decode(bytes)?));
    };
    let high = integer(&mut data)?;
    let mut datums = vec![];
    let mut ids = HashSet::new();
    let mut names = HashSet::new();
    for _ in 0..count(&mut data)? {
        let id = DatumId(integer(&mut data)?);
        let node = SceneNodeId(integer(&mut data)?);
        let source_revision = integer(&mut data)?;
        let geometry_revision = integer(&mut data)?;
        if id.0 == 0 || id.0 > high || !ids.insert(id) || geometry_revision == 0 {
            return Err("Ungültige Ebenen-ID oder Revision".into());
        }
        let geometry_sha256 = take(&mut data)?;
        let needs_recompute = flag(&mut data)?;
        let point = vec3(&mut data)?;
        let normal = unit(&mut data)?;
        let provenance = if flag(&mut data)? {
            let mut seed_mm = [0.; 3];
            for v in &mut seed_mm {
                *v = f32::from_le_bytes(take(&mut data)?);
                if !v.is_finite() {
                    return Err("Ungültiger Startpunkt".into());
                }
            }
            DatumProvenance::FittedFromSeed { seed_mm }
        } else {
            DatumProvenance::Manual
        };
        let name = std::str::from_utf8(block(&mut data)?).map_err(|e| e.to_string())?;
        super::super::validate_name(name)?;
        if !names.insert(name.trim()) {
            return Err("Doppelter Ebenenname".into());
        }
        let rms_mm = real(&mut data)?;
        let n = count(&mut data)?;
        if rms_mm < 0. || n > data.len() / 4 {
            return Err("Ungültige Ebenenstützung".into());
        }
        let used: Vec<_> = (0..n)
            .map(|_| take(&mut data).map(u32::from_le_bytes))
            .collect::<Result<_, _>>()?;
        if used.windows(2).any(|p| p[0] >= p[1]) {
            return Err("Ungültige Punktreihenfolge".into());
        }
        datums.push(DatumPlane {
            used: used.into(),
            rms_mm,
            id,
            node,
            source_revision,
            geometry_revision,
            geometry_sha256,
            needs_recompute,
            point,
            normal,
            provenance,
            name: name.into(),
        });
    }
    let mut reports = decode(block(&mut data)?)?;
    for (i, r) in reports.iter_mut().enumerate() {
        r.needs_recompute = flag(&mut data)?;
        r.axis_constraint = Some(match take(&mut data)? {
            [0] => continue,
            [1] => {
                let id = DatumId(integer(&mut data)?);
                if id.0 == 0 || id.0 > high || (!ids.contains(&id) && !r.needs_recompute) {
                    return Err("Ungültiger Ebenenverweis".into());
                }
                PerpendicularToDatum(id)
            }
            [2] => {
                let j = integer(&mut data)?;
                if j >= i as u64 {
                    return Err("Zyklischer oder fehlender Achsverweis".into());
                }
                ParallelToMeasurement {
                    report_index: j as usize,
                }
            }
            [3] => match take(&mut data)? {
                [axis @ 0..=2] => WorldAxis(axis),
                _ => return Err("Ungültige Weltachse".into()),
            },
            _ => return Err("Unbekannte Achsbindung".into()),
        });
        let f = FreeCylinderFit {
            center_mm: vec3(&mut data)?,
            axis: unit(&mut data)?,
            radius_mm: real(&mut data)?,
            rms_mm: real(&mut data)?,
        };
        if f.radius_mm <= 0. || f.rms_mm < 0. {
            return Err("Ungültiger Vergleichsfit".into());
        }
        r.free_fit = Some(f);
    }
    if !data.is_empty() {
        return Err("Überzählige Messdaten".into());
    }
    Ok((high, datums, reports))
}
