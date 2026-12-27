//! Shared construction of a single hole patch, without modifying its rim.
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, PartialEq)]
pub struct Rim {
    /// Canonical winding for the new faces, opposite the adjacent surface.
    pub vertices: Vec<u32>,
    pub perimeter_mm: f64,
}

#[derive(Debug, PartialEq)]
pub struct Patch {
    /// If present, triangles refer to it at index `positions.len()`.
    pub center: Option<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
}

fn edges(face: &[u32]) -> impl Iterator<Item = (u32, u32)> + '_ {
    face.iter()
        .copied()
        .zip(face.iter().copied().cycle().skip(1))
}
fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Count actual face edges (quad diagonals are not boundaries). Never guess paths
/// through branching or non-manifold vertices. Output order is deterministic.
pub fn boundary_rims(positions: &[[f32; 3]], tris: &[[u32; 3]], quads: &[[u32; 4]]) -> Vec<Rim> {
    let mut all = Vec::new();
    for face in tris
        .iter()
        .map(|f| f.as_slice())
        .chain(quads.iter().map(|f| f.as_slice()))
    {
        if face
            .iter()
            .enumerate()
            .any(|(i, v)| *v as usize >= positions.len() || face[..i].contains(v))
        {
            return vec![];
        }
        all.extend(edges(face).map(|(a, b)| (key(a, b), a < b)));
    }
    all.sort_unstable_by_key(|e| e.0);
    let mut next = BTreeMap::new();
    let mut incoming = BTreeSet::new();
    let mut blocked = BTreeSet::new();
    for group in all.chunk_by(|a, b| a.0 == b.0) {
        let ((lo, hi), forward) = group[0];
        if group.len() == 1 {
            let (a, b) = if forward { (hi, lo) } else { (lo, hi) };
            if next.insert(a, b).is_some() {
                blocked.insert(a);
            }
            if !incoming.insert(b) {
                blocked.insert(b);
            }
        } else if group.len() != 2 || forward == group[1].1 {
            blocked.extend([lo, hi]);
        }
    }
    let mut rims = Vec::new();
    while let Some((&start, _)) = next.first_key_value() {
        let mut ring = Vec::new();
        let mut v = start;
        while let Some(n) = next.remove(&v) {
            ring.push(v);
            v = n;
        }
        if v != start || ring.len() < 3 || ring.iter().any(|v| blocked.contains(v)) {
            continue;
        }
        let mut perimeter = 0.0;
        for (a, b) in edges(&ring) {
            let d = sub(
                positions[a as usize].map(f64::from),
                positions[b as usize].map(f64::from),
            );
            perimeter += dot(d, d).sqrt();
        }
        if perimeter.is_finite() && perimeter > 0.0 {
            rims.push(Rim {
                vertices: ring,
                perimeter_mm: perimeter,
            });
        }
    }
    rims
}

fn turn(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
}

/// Project a simple rim for triangulation; retain the exact 3D boundary. Positive
/// follow strength uses a bounded offset from the neighbouring tangent planes.
pub fn preview(
    positions: &[[f32; 3]],
    normals: &[[f32; 3]],
    rim: &Rim,
    follow: f32,
) -> Result<Patch, &'static str> {
    let ids = &rim.vertices;
    if !(0.0..=1.0).contains(&follow) || !(3..=1024).contains(&ids.len()) {
        return Err("Ungültiger oder zu komplexer Lochrand (maximal 1024 Kanten).");
    }
    let points: Vec<_> = ids
        .iter()
        .map(|&id| positions.get(id as usize).map(|p| p.map(f64::from)))
        .collect::<Option<_>>()
        .ok_or("Lochrand ist nicht mehr verfügbar.")?;
    let count = points.len();
    let center = std::array::from_fn(|k| points.iter().map(|p| p[k]).sum::<f64>() / count as f64);
    let rel: Vec<_> = points.iter().map(|&p| sub(p, center)).collect();
    let mut area = [0.0; 3];
    for i in 0..count {
        let c = cross(rel[i], rel[(i + 1) % count]);
        for k in 0..3 {
            area[k] += c[k];
        }
    }
    let axis = (0..3)
        .max_by(|&a, &b| area[a].abs().total_cmp(&area[b].abs()))
        .unwrap();
    let eps = (rim.perimeter_mm * 1e-6).powi(2).max(1e-14);
    if !area[axis].is_finite() || area[axis].abs() <= eps {
        return Err("Der Lochrand lässt sich nicht eindeutig projizieren.");
    }
    let sign = area[axis].signum();
    let xy: Vec<_> = rel
        .iter()
        .map(|p| [p[(axis + 1) % 3], p[(axis + 2) % 3]])
        .collect();
    // Reject self-crossing or touching projections before ear clipping.
    for i in 0..count {
        let a = xy[i];
        let b = xy[(i + 1) % count];
        if (b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) <= eps {
            return Err("Lochrand überlappt in der Projektion.");
        }
        for j in i + 2..count {
            if i == 0 && j == count - 1 {
                continue;
            }
            let c = xy[j];
            let d = xy[(j + 1) % count];
            let on = |p: [f64; 2], u: [f64; 2], v: [f64; 2]| {
                turn(u, v, p).abs() <= eps
                    && (0..2).all(|k| {
                        p[k] >= u[k].min(v[k]) - eps.sqrt() && p[k] <= u[k].max(v[k]) + eps.sqrt()
                    })
            };
            let crosses = |u, v, p, q| turn(u, v, p) * turn(u, v, q) < 0.0;
            if (crosses(a, b, c, d) && crosses(c, d, a, b))
                || on(a, c, d)
                || on(b, c, d)
                || on(c, a, b)
                || on(d, a, b)
            {
                return Err("Lochrand überschneidet sich in der Projektion.");
            }
        }
    }
    if follow > 0.0 {
        if (0..count).any(|i| sign * turn(xy[i], xy[(i + 1) % count], [0.0; 2]) <= eps) {
            return Err("Für diesen Rand bitte ohne Krümmung füllen.");
        }
        let (mut sum, mut weight) = (0.0, 0.0);
        for (&id, delta) in ids.iter().zip(&rel) {
            if let Some(n) = normals.get(id as usize) {
                let n = n.map(f64::from);
                let w = n[axis].abs();
                if w > 0.25 {
                    sum += dot(n, *delta) * n[axis].signum();
                    weight += w;
                }
            }
        }
        if weight <= 0.0 || !sum.is_finite() {
            return Err("Keine brauchbaren Randnormalen für die Krümmung.");
        }
        let cap = rim.perimeter_mm / (8.0 * std::f64::consts::PI);
        let offset = (sum / weight).clamp(-cap, cap) * f64::from(follow);
        let index = u32::try_from(positions.len()).map_err(|_| "Netz ist zu groß.")?;
        // Move only along the omitted axis: the projected fan cannot invert.
        let mut center = center.map(|c| c as f32);
        center[axis] += offset as f32;
        if !center.iter().all(|c| c.is_finite()) {
            return Err("Füllpunkt ist ungültig.");
        }
        return Ok(Patch {
            center: Some(center),
            triangles: edges(ids).map(|(a, b)| [a, b, index]).collect(),
        });
    }
    let mut remaining: Vec<usize> = (0..count).collect();
    let mut triangles = Vec::with_capacity(count - 2);
    while remaining.len() >= 3 {
        let len = remaining.len();
        let Some((i, [a, b, c])) = (0..len).find_map(|i| {
            let a = remaining[(i + len - 1) % len];
            let b = remaining[i];
            let c = remaining[(i + 1) % len];
            if sign * turn(xy[a], xy[b], xy[c]) <= eps {
                return None;
            }
            if remaining.iter().any(|&p| {
                p != a
                    && p != b
                    && p != c
                    && [(a, b), (b, c), (c, a)]
                        .into_iter()
                        .all(|(u, v)| sign * turn(xy[u], xy[v], xy[p]) >= -eps)
            }) {
                return None;
            }
            Some((i, [a, b, c]))
        }) else {
            return Err("Lochrand ist nicht zuverlässig triangulierbar.");
        };
        triangles.push([ids[a], ids[b], ids[c]]);
        remaining.remove(i);
    }
    Ok(Patch {
        center: None,
        triangles,
    })
}

/// Reject diagonals that already belong to the mesh and duplicate existing faces.
pub fn compatible(rim: &Rim, patch: &Patch, tris: &[[u32; 3]], quads: &[[u32; 4]]) -> bool {
    // A fan created by `preview` connects only verified boundary edges to a
    // newly allocated vertex, so none of its faces or spokes already exist.
    if patch.center.is_some() {
        return true;
    }
    let border: BTreeSet<_> = edges(&rim.vertices).map(|(a, b)| key(a, b)).collect();
    let diagonals: BTreeSet<_> = patch
        .triangles
        .iter()
        .flat_map(|t| edges(t))
        .map(|(a, b)| key(a, b))
        .filter(|e| !border.contains(e))
        .collect();
    let faces: BTreeSet<_> = patch
        .triangles
        .iter()
        .map(|&t| {
            let mut sorted = t;
            sorted.sort_unstable();
            sorted
        })
        .collect();
    let duplicate = |mut t: [u32; 3]| {
        t.sort_unstable();
        faces.contains(&t)
    };
    !tris.iter().copied().any(duplicate)
        && !quads
            .iter()
            .any(|q| (0..4).any(|i| duplicate([q[i], q[(i + 1) % 4], q[(i + 2) % 4]])))
        && !tris
            .iter()
            .map(|f| f.as_slice())
            .chain(quads.iter().map(|f| f.as_slice()))
            .flat_map(edges)
            .any(|(a, b)| diagonals.contains(&key(a, b)))
}
