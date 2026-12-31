//! Explicit offline scalar-field operations. No automatic filtering of observations.
use std::collections::HashMap;

#[test]
fn patch_interpolates_missing_heights_without_moving_the_rim() {
    let rim = [Some(1.), Some(3.), None, None];
    let faces = [[0, 1, 2], [1, 3, 2]];
    let z = patch_heights(&rim, &faces).unwrap();
    assert_eq!(&z[..2], &[1., 3.]);
    assert!((z[2] - 2.2).abs() < 1e-8 && (z[3] - 2.6).abs() < 1e-8);
    assert!(patch_heights(&[Some(0.), None, None, None], &[[1, 2, 3]]).is_err());
    assert!(patch_heights(&rim, &[[1, 2, 4]]).is_err());
}

/// Experimental marker repair on an explicitly supplied patch triangulation.
/// Only `None` heights are inferred. Output is a separate field, not evidence.
pub fn patch_heights(
    heights: &[Option<f64>],
    faces: &[[u32; 3]],
) -> Result<Vec<f64>, &'static str> {
    if heights.is_empty() || heights.iter().flatten().any(|z| !z.is_finite()) {
        return Err("invalid patch heights");
    }
    let mut neighbors = vec![Vec::new(); heights.len()];
    for &[a, b, c] in faces {
        if a == b || b == c || c == a || a.max(b).max(c) as usize >= heights.len() {
            return Err("invalid patch triangle");
        }
        for (i, j) in [(a, b), (b, c), (c, a)] {
            neighbors[i as usize].push(j as usize);
            neighbors[j as usize].push(i as usize);
        }
    }
    for row in &mut neighbors {
        row.sort_unstable();
        row.dedup();
    }
    // Flood from known heights: do not solve an unanchored component as zero.
    let mut seen: Vec<_> = heights.iter().map(Option::is_some).collect();
    let mut queue: Vec<_> = (0..heights.len()).filter(|&i| seen[i]).collect();
    let fixed = queue.len();
    let mut z: Vec<_> = heights.iter().map(|x| x.unwrap_or_default()).collect();
    let mut cursor = 0;
    while cursor < queue.len() {
        let i = queue[cursor];
        for &j in &neighbors[i] {
            if !seen[j] {
                seen[j] = true;
                z[j] = z[i];
                queue.push(j);
            }
        }
        cursor += 1;
    }
    if queue.len() != heights.len() {
        return Err("missing patch boundary");
    }
    // The anchored graph Laplacian is positive definite on free vertices.
    // Conjugate gradients keep the boundary direction identically zero.
    let free = &queue[fixed..];
    let apply = |input: &[f64], output: &mut [f64]| {
        for &i in free {
            let row = &neighbors[i];
            output[i] = row.iter().map(|&j| input[i] - input[j]).sum();
        }
    };
    let dot = |a: &[f64], b: &[f64]| free.iter().map(|&i| a[i] * b[i]).sum::<f64>();
    let mut r = vec![0.; z.len()];
    apply(&z, &mut r);
    for &i in free {
        r[i] = -r[i];
    }
    let mut direction = r.clone();
    let mut product = vec![0.; z.len()];
    let mut norm2 = dot(&r, &r);
    for _ in 0..5000 {
        if norm2 < 1e-20 {
            return Ok(z);
        }
        apply(&direction, &mut product);
        let alpha = norm2 / dot(&direction, &product);
        if !alpha.is_finite() || alpha <= 0. {
            return Err("patch solver breakdown");
        }
        for &i in free {
            z[i] += alpha * direction[i];
            r[i] -= alpha * product[i];
            if !z[i].is_finite() {
                return Err("patch solver overflow");
            }
        }
        let next = dot(&r, &r);
        for &i in free {
            direction[i] = r[i] + (next / norm2) * direction[i];
        }
        norm2 = next;
    }
    Err("patch solver did not converge")
}

fn validate(scores: &[f32], faces: &[[u32; 3]]) -> Result<(), &'static str> {
    if scores.len() > u32::MAX as usize || !scores.iter().all(|s| s.is_finite()) {
        return Err("invalid scalar field");
    }
    for &[a, b, c] in faces {
        if a == b || b == c || c == a || a.max(b).max(c) as usize >= scores.len() {
            return Err("invalid triangle");
        }
    }
    Ok(())
}

/// Jacobi iterations on scalar values only. Each face contributes both other
/// corners; the current value contributes once, including at isolated vertices.
pub fn diffuse(scores: &[f32], faces: &[[u32; 3]], passes: u8) -> Result<Vec<f32>, &'static str> {
    validate(scores, faces)?;
    let mut field = scores.to_vec();
    let mut count = vec![1.; scores.len()];
    for &i in faces.iter().flatten() {
        count[i as usize] += 2.;
    }
    let mut sum = vec![0_f64; scores.len()];
    for _ in 0..passes {
        for (s, &value) in sum.iter_mut().zip(&field) {
            *s = value as f64;
        }
        for face in faces {
            let [a, b, c] = face.map(|i| i as usize);
            let [x, y, z] = [a, b, c].map(|i| field[i] as f64);
            sum[a] += y + z;
            sum[b] += z + x;
            sum[c] += x + y;
        }
        for ((value, s), n) in field.iter_mut().zip(&sum).zip(&count) {
            *value = (s / n) as f32;
        }
    }
    Ok(field)
}

#[derive(Default)]
pub struct ClippedMesh {
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<[u32; 3]>,
    /// Original vertex [i,i] or source edge [i,j] for each interpolated vertex.
    pub origins: Vec<[u32; 2]>,
}

/// Retain the closed superlevel set as a separate mesh, sharing edge crossings.
pub fn clip(
    points: &[[f32; 3]],
    faces: &[[u32; 3]],
    field: &[f32],
    level: f32,
) -> Result<ClippedMesh, &'static str> {
    validate(field, faces)?;
    if !level.is_finite()
        || points.len() != field.len()
        || !points.iter().flatten().all(|x| x.is_finite())
    {
        return Err("invalid mesh or level");
    }
    let mut out = ClippedMesh::default();
    let mut original = vec![None; points.len()];
    let mut cuts = HashMap::new();
    for face in faces {
        let mut polygon = [[0; 2]; 4];
        let mut n = 0;
        let mut entering = 0;
        for i in 0..3 {
            let (a, b) = (face[i], face[(i + 1) % 3]);
            let (x, y) = (field[a as usize], field[b as usize]);
            if x >= level {
                polygon[n] = [a, a];
                n += 1;
            }
            if x.min(y) < level && x.max(y) > level {
                if x < level {
                    entering = n;
                }
                polygon[n] = [a.min(b), a.max(b)];
                n += 1;
            }
        }
        if n < 3 {
            continue;
        }
        // Anchor quads at the crossing into the retained half-space. Cyclic
        // permutations of the input triangle must not change its diagonal.
        if n == 4 {
            polygon.rotate_left(entering);
        }
        let mut ids = [0; 4];
        for (slot, &edge @ [a, b]) in ids.iter_mut().zip(&polygon[..n]) {
            let (i, j) = (a as usize, b as usize);
            let entry = if i == j {
                &mut original[i]
            } else {
                cuts.entry(edge).or_insert(None)
            };
            if entry.is_none() {
                let p = if i == j {
                    points[i]
                } else {
                    let t = (level as f64 - field[i] as f64) / (field[j] as f64 - field[i] as f64);
                    std::array::from_fn(|k| {
                        ((1. - t) * points[i][k] as f64 + t * points[j][k] as f64) as f32
                    })
                };
                *entry = Some(u32::try_from(out.vertices.len()).map_err(|_| "mesh too large")?);
                out.vertices.push(p);
                out.origins.push(edge);
            }
            *slot = entry.unwrap();
        }
        for i in 2..n {
            out.faces.push([ids[0], ids[i - 1], ids[i]]);
        }
    }
    Ok(out)
}

/// Size of each triangle's edge-connected component. No faces are removed.
pub fn face_counts(faces: &[[u32; 3]]) -> Vec<usize> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut parent: Vec<_> = (0..faces.len()).collect();
    let mut sizes = vec![1; faces.len()];
    let mut owner = HashMap::new();
    for (i, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let j = *owner.entry((u.min(v), u.max(v))).or_insert(i);
            let mut x = root(&mut parent, i);
            let mut y = root(&mut parent, j);
            if x != y {
                if sizes[x] < sizes[y] {
                    std::mem::swap(&mut x, &mut y);
                }
                parent[y] = x;
                sizes[x] += sizes[y];
            }
        }
    }
    for i in 0..parent.len() {
        parent[i] = root(&mut parent, i);
    }
    parent.into_iter().map(|i| sizes[i]).collect()
}
