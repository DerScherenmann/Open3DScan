//! A solid here is one embedded, outward oriented, closed 2-manifold.
//! No hull, component deletion or invented back wall for partial scans.
use crate::hole_patch::{boundary_rims, preview};
type Point = [f32; 3];
type Face = [u32; 3];
type V = [f64; 3];
fn sub(a: V, b: V) -> V {
    std::array::from_fn(|k| a[k] - b[k])
}
fn cross([a, b, c]: V, [x, y, z]: V) -> V {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
fn points(p: &[Point], t: Face) -> [V; 3] {
    t.map(|i| p[i as usize].map(f64::from))
}
fn normal([a, b, c]: [V; 3]) -> V {
    cross(sub(b, a), sub(c, a))
}

pub struct Report {
    pub volume_mm3: f64,
    pub filled: usize,
}

/// A bounded one-ring bevel, not a CAD fillet radius. Only crease vertices
/// move. Pin rims and ambiguous edges so that the gap threshold stays stable.
pub fn round_creases(mesh: &mut crate::RepairMesh, strength: f32, budget: f32) {
    if strength <= 0. || budget <= 0. {
        return;
    }
    let p = &mut mesh.positions;
    let mut edges = Vec::new();
    for (i, f) in mesh
        .tri_faces
        .iter()
        .map(|t| t.as_slice())
        .chain(mesh.quad_faces.iter().map(|q| q.as_slice()))
        .enumerate()
    {
        for k in 0..f.len() {
            let (a, b) = (f[k], f[(k + 1) % f.len()]);
            edges.push(([a.min(b), a.max(b)], i as u32));
        }
    }
    edges.sort_unstable_by_key(|e| e.0);
    let face_normal = |i: u32| {
        let i = i as usize;
        let tri = mesh.tri_faces.get(i).copied().unwrap_or_else(|| {
            let [a, b, _, d] = mesh.quad_faces[i - mesh.tri_faces.len()];
            [a, b, d]
        });
        normal(points(p, tri))
    };
    // Surface Nets can distribute a right angle over several adjacent faces.
    // Keep shallow changes flat, but include corners split into four turns.
    let crease_cos = 20_f64.to_radians().cos();
    let mut sums = vec![([0.; 3], 0u32, false, false); p.len()];
    for group in edges.chunk_by(|a, b| a.0 == b.0) {
        let [a, b] = group[0].0.map(|x| x as usize);
        let crease = group.len() == 2 && {
            let n = face_normal(group[0].1);
            let m = face_normal(group[1].1);
            dot(n, m) < crease_cos * norm(n) * norm(m)
        };
        for (i, j) in [(a, b), (b, a)] {
            let (sum, count, sharp, pin) = &mut sums[i];
            *pin |= group.len() != 2;
            *sharp |= crease;
            *count += 1;
            for (k, v) in sum.iter_mut().enumerate() {
                *v += p[j][k] - p[i][k];
            }
        }
    }
    for (i, (d, n, sharp, pin)) in sums.into_iter().enumerate() {
        if pin || !sharp {
            continue;
        }
        let q = mesh.quality.get(i).map_or(0., |q| q.quality.clamp(0., 1.));
        let distance = norm(d.map(f64::from)) as f32;
        let factor = strength.clamp(0., 1.)
            * (1. - 0.5 * q)
            * (0.55 / n as f32).min(budget / distance.max(1e-12));
        for (v, x) in p[i].iter_mut().zip(d) {
            *v += factor * x;
        }
    }
}

// Opposite half-edges permit linear-time traversal of faces and vertex links.
// First pass also accepts boundaries so inconsistent input winding can be fixed
// *before* looking for holes. The final pass never accepts boundaries.
fn winding(p: &[Point], t: &[Face], open: bool) -> Result<Vec<bool>, String> {
    if t.is_empty() || t.len() > u32::MAX as usize / 3 || p.iter().flatten().any(|x| !x.is_finite())
    {
        return Err("Solid: ungültige Geometrie".into());
    }
    let mut edges = Vec::with_capacity(t.len() * 3);
    for (i, &f) in t.iter().enumerate() {
        if f.iter().any(|&v| v as usize >= p.len()) {
            return Err("Solid: ungültiger Index".into());
        }
        let xyz = points(p, f);
        let scale = (0..3)
            .map(|k| norm(sub(xyz[k], xyz[(k + 1) % 3])))
            .fold(0., f64::max);
        if norm(normal(xyz)) <= 1e-7 * scale {
            return Err("Solid: entartete Dreiecke".into());
        }
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            edges.push(([a.min(b), a.max(b)], (3 * i + k) as u32));
        }
    }
    edges.sort_unstable_by_key(|e| e.0);
    let mut twin = vec![u32::MAX; edges.len()];
    let mut boundary = 0;
    for pair in edges.chunk_by(|a, b| a.0 == b.0) {
        match pair {
            [(_, i), (_, j)] => {
                twin[*i as usize] = *j;
                twin[*j as usize] = *i;
            }
            [_] => boundary += 1,
            _ => {
                return Err(
                    "Kein Solid: Mehrfachkante. Überlagerungen vor dem Vernetzen entfernen.".into(),
                );
            }
        }
    }
    drop(edges);
    if !open && boundary > 0 {
        return Err(format!(
            "Kein Solid: {boundary} offene Kanten. Lücken prüfen, Umfang erhöhen oder nachscannen."
        ));
    }
    let mut flips = vec![false; t.len()];
    let mut visited = vec![false; t.len()];
    let mut stack = vec![0];
    visited[0] = true;
    while let Some(i) = stack.pop() {
        for k in 0..3 {
            let other = twin[3 * i + k];
            if other == u32::MAX {
                continue;
            }
            let j = other as usize / 3;
            let flip = flips[i] ^ (t[i][k] == t[j][other as usize % 3]);
            if !visited[j] {
                visited[j] = true;
                flips[j] = flip;
                stack.push(j);
            } else if flips[j] != flip {
                return Err("Kein Solid: Fläche nicht orientierbar".into());
            }
        }
    }
    if visited.contains(&false) {
        return Err("Kein einzelner Solid: getrennte Flächen. Inseln entfernen oder Teile einzeln vernetzen.".into());
    }
    if !open {
        if flips.contains(&true) {
            return Err("Solid: inkonsistente Orientierung".into());
        }
        let mut seen = vec![false; p.len()];
        let mut corners = vec![false; twin.len()];
        for start in 0..corners.len() {
            if corners[start] {
                continue;
            }
            let v = t[start / 3][start % 3] as usize;
            if seen[v] {
                return Err("Kein Solid: geteilte Ecke ohne zusammenhängenden Fächer".into());
            }
            seen[v] = true;
            let mut h = start;
            loop {
                corners[h] = true;
                let j = twin[h] as usize;
                h = j - j % 3 + (j + 1) % 3;
                if h == start {
                    break;
                }
            }
        }
    }
    Ok(flips)
}

// Separating axes for two triangles (including in-plane axes for coplanar
// triangles). For a shared vertex, only a contact at that vertex is allowed:
// any longer intersection must meet at least one of the opposite edges.
fn separated(a: [V; 3], b: [V; 3]) -> bool {
    let edges = |[x, y, z]: [V; 3]| [sub(y, x), sub(z, y), sub(x, z)];
    let (ea, eb) = (edges(a), edges(b));
    let (na, nb) = (normal(a), normal(b));
    let test = |axis: V| {
        let x = a.map(|v| dot(sub(v, a[0]), axis));
        let y = b.map(|v| dot(sub(v, a[0]), axis));
        let tol = 1e-10 * norm(axis);
        let min = |v: V| v[0].min(v[1]).min(v[2]);
        let max = |v: V| v[0].max(v[1]).max(v[2]);
        max(x) + tol < min(y) || max(y) + tol < min(x)
    };
    test(na)
        || test(nb)
        || ea.iter().any(|&u| eb.iter().any(|&v| test(cross(u, v))))
        || ea
            .into_iter()
            .chain(eb)
            .any(|e| test(cross(e, na)) || test(cross(e, nb)))
}
fn conflict(p: &[Point], a: Face, b: Face) -> bool {
    let (x, y) = (points(p, a), points(p, b));
    let common = a.map(|v| b.contains(&v));
    match common.iter().filter(|&&v| v).count() {
        0 => !separated(x, y),
        1 => {
            let opposite = |f: Face, g: Face| {
                let i = f.iter().position(|v| g.contains(v)).unwrap();
                let u = points(p, f);
                [u[(i + 1) % 3], u[(i + 2) % 3], u[(i + 2) % 3]]
            };
            !separated(opposite(a, b), y) || !separated(opposite(b, a), x)
        }
        2 => {
            let (n, m) = (normal(x), normal(y));
            dot(n, m) < 0. && norm(cross(n, m)) <= 1e-10 * norm(n) * norm(m)
        }
        _ => true,
    }
}

// Median BVH, no all-pairs scan or dense grid for large engineering parts.
struct Tree {
    lo: Point,
    hi: Point,
    children: Option<Box<[Tree; 2]>>,
    start: usize,
    len: usize,
}
impl Tree {
    fn build(p: &[Point], t: &[Face], ids: &mut [usize], start: usize) -> Self {
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for &i in ids.iter() {
            for v in t[i] {
                for k in 0..3 {
                    let x = p[v as usize][k];
                    lo[k] = lo[k].min(x);
                    hi[k] = hi[k].max(x);
                }
            }
        }
        let len = ids.len();
        let children = if len > 8 {
            let k = (0..3)
                .max_by(|&a, &b| (hi[a] - lo[a]).total_cmp(&(hi[b] - lo[b])))
                .unwrap();
            let mid = len / 2;
            let sum = |i: usize| t[i].iter().map(|&v| p[v as usize][k]).sum::<f32>();
            ids.select_nth_unstable_by(mid, |&a, &b| sum(a).total_cmp(&sum(b)));
            let (left, right) = ids.split_at_mut(mid);
            Some(Box::new([
                Self::build(p, t, left, start),
                Self::build(p, t, right, start + mid),
            ]))
        } else {
            None
        };
        Self {
            lo,
            hi,
            children,
            start,
            len,
        }
    }
    fn hits(&self, lo: Point, hi: Point, ids: &[usize], test: &impl Fn(usize) -> bool) -> bool {
        if (0..3).any(|k| hi[k] < self.lo[k] || lo[k] > self.hi[k]) {
            return false;
        }
        if let Some(pair) = &self.children {
            pair.iter().any(|child| child.hits(lo, hi, ids, test))
        } else {
            ids[self.start..self.start + self.len]
                .iter()
                .copied()
                .any(test)
        }
    }
}
/// Query the BVH once per new face. On a complete audit only check earlier
/// neighbors; in batch mode mark both sides of a patch-patch collision.
fn contacts(p: &[Point], t: &[Face], first: usize, mut bad: Option<&mut [bool]>) -> bool {
    if first >= t.len() {
        return false;
    }
    let mut ids: Vec<_> = (0..t.len()).collect();
    let tree = Tree::build(p, t, &mut ids, 0);
    (first..t.len()).any(|i| {
        let [a, b, c] = t[i].map(|v| p[v as usize]);
        let lo = std::array::from_fn(|k| a[k].min(b[k]).min(c[k]));
        let hi = std::array::from_fn(|k| a[k].max(b[k]).max(c[k]));
        let hit = tree.hits(lo, hi, &ids, &|j| {
            (j < i || (bad.is_some() && j > i))
                && !(0..3).any(|k| {
                    t[j].iter().all(|&v| p[v as usize][k] < lo[k])
                        || t[j].iter().all(|&v| p[v as usize][k] > hi[k])
                })
                && conflict(p, t[i], t[j])
        });
        if let Some(flags) = bad.as_deref_mut() {
            flags[i - first] = hit;
            false
        } else {
            hit
        }
    })
}

/// One conflict flag per appended triangle, including contact with older faces.
pub fn patch_conflicts(p: &[Point], t: &[Face], first: usize) -> Vec<bool> {
    let mut bad = vec![false; t.len().saturating_sub(first)];
    if t.iter().flatten().any(|&v| v as usize >= p.len()) {
        bad.fill(true);
        return bad;
    }
    contacts(p, t, first, Some(&mut bad));
    bad
}
fn signed(p: &[Point], t: &[Face]) -> f64 {
    let origin = p[t[0][0] as usize].map(f64::from);
    t.iter()
        .map(|&f| {
            let [a, b, c] = points(p, f).map(|x| sub(x, origin));
            dot(a, cross(b, c))
        })
        .sum::<f64>()
        / 6.
}
/// Verify, but never repair on export. Return the enclosed volume in mm³.
pub fn validate(p: &[Point], t: &[Face]) -> Result<f64, String> {
    winding(p, t, false)?;
    let v = signed(p, t);
    if !v.is_finite() || v <= 1e-12 {
        return Err("Kein Solid: kein positives Volumen".into());
    }
    if contacts(p, t, 0, None) {
        return Err("Kein Solid: Selbstüberschneidung oder überlappende Flächen".into());
    }
    Ok(v)
}
/// Reject structural defects that a position-only repair cannot address.
pub fn preflight(p: &[Point], t: &[Face]) -> Result<(), String> {
    winding(p, t, true).map(drop)
}

/// Transactional: change neither measured vertex positions nor the input on failure.
pub fn close(p: &[Point], t: &mut Vec<Face>, limit: f32) -> Result<Report, String> {
    if !limit.is_finite() || limit < 0. {
        return Err("Ungültiger Lochumfang".into());
    }
    let flips = winding(p, t, true)?;
    let mut candidate = t.clone();
    for (f, flip) in candidate.iter_mut().zip(flips) {
        if flip {
            f.swap(0, 1);
        }
    }
    let mut filled = 0;
    if limit > 0. {
        let rims = boundary_rims(p, &candidate, &[]);
        for rim in rims {
            if rim.perimeter_mm > limit as f64 {
                return Err(format!(
                    "Kein Solid: Randumfang {:.2} mm über Grenzwert {limit:.2} mm. Öffnung prüfen.",
                    rim.perimeter_mm
                ));
            }
            // Final winding and intersection checks detect reused diagonals
            // and duplicate faces in one pass, rather than rescanning per rim.
            let patch = preview(p, &[], &rim, 0.).map_err(|e| format!("Kein Solid: {e}"))?;
            candidate.extend(patch.triangles);
            filled += 1;
        }
    }
    if signed(p, &candidate) < 0. {
        for f in &mut candidate {
            f.swap(0, 1);
        }
    }
    let volume_mm3 = validate(p, &candidate)?;
    *t = candidate;
    Ok(Report { volume_mm3, filled })
}
