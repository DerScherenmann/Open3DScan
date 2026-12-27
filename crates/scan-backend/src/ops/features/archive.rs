//! Versioned prefix. Label arrays remain binary; legacy measurement payload follows unchanged.
use super::*;
use scan_io::project::{MAX_CYLINDER_BYTES, ProjectNode, ProjectNodeKind};

const MAGIC: &[u8] = b"FEATMAP1";
type Model = (V, V, f64, f64);
type Binding = (u64, u64, u64, [f32;4]);
type Header = (Vec<(u64,[u8;32],Vec<Model>)>, Vec<Binding>);
type Data = (Vec<Arc<FeatureMap>>, Vec<FeatureMesh>);

pub(in crate::ops) fn encode(s: &AppStateSnapshot, legacy: Vec<u8>) -> Result<Vec<u8>,String> {
    if s.feature_maps.is_empty() { return Ok(legacy); }
    let mut header: Header = Default::default();
    for map in &s.feature_maps {
        let models = map.regions.iter().map(|f| match f.shape {
            FeatureShape::Plane { point, normal } => (point, normal, 0., f.rms_mm),
            FeatureShape::Cylinder { point, axis, radius } => (point, axis, radius, f.rms_mm),
        }).collect();
        header.0.push((map.source.0,map.hash,models));
    }
    for binding in &s.feature_meshes {
        let r = binding.recipe;
        header.1.push((binding.result.0,r.source.0,r.disabled,[r.plane_strength,r.cylinder_strength,r.limit_mm,r.import_mm]));
    }
    let bytes = serde_json::to_vec(&header).map_err(|e| e.to_string())?;
    if bytes.len()+12+legacy.len()+s.feature_maps.iter().map(|m| m.labels.len()).sum::<usize>() > MAX_CYLINDER_BYTES {
        return Err("Feature-Archiv zu groß".into());
    }
    let mut out = MAGIC.to_vec();
    out.extend((bytes.len() as u32).to_le_bytes());
    out.extend(bytes);
    for map in &s.feature_maps { out.extend_from_slice(&map.labels); }
    out.extend(legacy);
    Ok(out)
}

pub(in crate::ops) fn decode<'a>(data: &'a [u8], nodes: &[ProjectNode], aliases: &std::collections::HashMap<SceneNodeId, Arc<scan_api::PointCloudBuffer>>) -> Result<(Data,&'a [u8]),String> {
    let err = "Ungültige Feature-Zuordnung";
    let Some(rest) = data.strip_prefix(MAGIC) else { return Ok((Data::default(),data)); };
    let (len, rest) = rest.split_first_chunk().ok_or(err)?;
    let (header, mut bytes) = rest.split_at_checked(u32::from_le_bytes(*len) as usize).ok_or(err)?;
    let (maps, bindings): Header = serde_json::from_slice(header).map_err(|e| e.to_string())?;
    let mut output = Data::default();
    for (id,hash,models) in maps {
        let source = SceneNodeId(id);
        let cloud = nodes.iter().find(|n| n.id == id && matches!(n.kind, ProjectNodeKind::PointCloud)).ok_or(err)?;
        let (positions, normals) = aliases.get(&source).map_or((&cloud.positions, &cloud.normals), |c| (&c.positions, &c.normals));
        if !(1..=64).contains(&models.len()) || output.0.iter().any(|m| m.source == source)
            || geometry_hash(positions,normals) != hash { return Err(err.into()); }
        let (labels, tail) = bytes.split_at_checked(positions.len()).ok_or(err)?;
        bytes = tail;
        let mut counts = vec![0; models.len()+1];
        for &l in labels { *counts.get_mut(l as usize).ok_or(err)? += 1; }
        let mut regions = vec![];
        for ((point,axis,radius,rms_mm),count) in models.into_iter().zip(counts.into_iter().skip(1)) {
            if count < 30 || (dot(axis,axis)-1.).abs()>1e-6 || radius < 0. || rms_mm < 0. { return Err(err.into()); }
            let shape = if radius == 0. { FeatureShape::Plane {point, normal: axis} }
                else { FeatureShape::Cylinder {point, axis, radius} };
            regions.push(FeatureRegion {shape,count,rms_mm});
        }
        output.0.push(Arc::new(FeatureMap { source, hash, regions, labels: labels.into() }));
    }
    for (id,src,disabled,[plane_strength,cylinder_strength,limit_mm,import_mm]) in bindings {
        let result = SceneNodeId(id);
        if !nodes.iter().any(|n| n.id == id && matches!(n.kind, ProjectNodeKind::Mesh))
            || output.1.iter().any(|m| m.result == result) { return Err(err.into()); }
        let map = output.0.iter().find(|m| m.source.0 == src).ok_or(err)?;
        let recipe = FeatureRecipe {disabled,plane_strength,cylinder_strength,limit_mm,import_mm,..FeatureRecipe::new(map)};
        validate(map,recipe)?;
        output.1.push(FeatureMesh {recipe,result});
    }
    Ok((output,bytes))
}
